use alloc::vec::Vec;

use super::LoadLaw;
use super::circuit::Circuit;
use super::linear::Eliminated;
use super::loose::Loose;
use super::volts::{Volts, entry};
use crate::error::SystemsError;

/// Share of a voltage under which a step counts as none: a voltage written as one number
/// would not show it.
const SETTLED: f64 = 4.0 * f64::EPSILON;

/// Share of a voltage under which steps that have stopped getting smaller are taken
/// as rounding, once the currents add up. Where they do not, the voltages are on
/// their way past the least that a load can hold at, and the steps grow again.
const STALLED: f64 = 1.0e-6;

/// Share of a step inside which limits reached after the first count as reached
/// with it.
const TOGETHER: f64 = 1.0e-12;

/// Share of the top voltage under which a step has moved nothing.
const STILL: f64 = 1.0e-9;

/// Band about a limit, as a share of the voltages compared there, inside which an
/// element keeps the state it has: the rounding of voltages kept as two numbers.
const FINEST_BAND: f64 = f64::EPSILON * f64::EPSILON;

/// How many times wider the band gets with each step that moves nothing after every
/// element could have switched.
const WIDER: f64 = 256.0;

/// The widest band: far under what a host reads, far above the rounding of one number.
const WIDEST_BAND: f64 = 1.0e-12;

/// Which kind of element reached a limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    /// A one-way link.
    Tie,
    /// A terminal.
    Source,
    /// A load.
    Sink,
}

/// A limit that an element reaches within a step.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Crossing {
    /// Share of the step at which it is reached.
    at: f64,
    /// Kind of the element.
    kind: Kind,
    /// Place of the element among those of its kind.
    index: usize,
    /// Change of the voltage of its bus bar that took it there, V; for a terminal.
    rise_v: f64,
}

/// Where the voltages go next.
struct Heading {
    /// Change of every voltage over the whole step, V.
    step: Vec<f64>,
    /// What the end of the step is.
    end: End,
}

/// What the end of a step is when no element reaches a limit before it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum End {
    /// Bus bars that nothing feeds at 0 V.
    Grounded,
    /// A point on the way.
    OnTheWay,
    /// The nearest to the solution of the present states that the equations give.
    Solution,
}

/// What a descent keeps from one step to the next.
struct Course {
    /// Largest share of the slopes of the constant-power loads the next step may use.
    share: f64,
    /// Steps in a row that moved nothing.
    still: u32,
    /// Size of the last whole step in the present states, without end before the first.
    last: f64,
    /// Band about a limit inside which an element keeps its state.
    band: f64,
    /// The equations of the present states, for as long as they stay the same.
    kept: Option<Eliminated>,
}

/// How a descent ended.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum Descent {
    /// At voltages that every element agrees with.
    Settled,
    /// At the first loads, by their places, whose bus bars came under the least
    /// voltage they hold at.
    Shed(Vec<usize>),
}

impl Circuit {
    /// The voltages every descent starts from, with every element in the state it
    /// has there: each live bus bar at the top voltage, each one-way link conducting.
    ///
    /// At these voltages no terminal gives current, so no bus bar has current to
    /// spare: the solution lies at or below them on every bus bar.
    pub(super) fn start(&mut self) -> Volts {
        let top_v = self.top_v;
        for tie in &mut self.ties {
            tie.conducting = true;
        }
        for source in self.sources.iter_mut().filter(|source| source.fed) {
            source.start(top_v);
        }
        let volts = self.live.iter();
        Volts::new(volts.map(|&live| if live { top_v } else { 0.0 }).collect())
    }

    /// Follows the voltages down from `volts` until every element agrees with them
    /// or a load can no longer hold.
    ///
    /// Each step heads for the solution of the linear network of the present states
    /// and stops at the first limit any element reaches on the way; only what reached
    /// its limit there changes state. Steps that reach no limit are taken again from
    /// where they lead until they no longer move the voltages. The descent has
    /// settled when the state of every element agrees with the voltages it stands at.
    pub(super) fn descend(
        &mut self,
        volts: &mut Volts,
        sweeps: &mut u32,
    ) -> Result<Descent, SystemsError> {
        let budget = self.steps;
        let still_v = STILL * self.top_v;
        let mut course = Course {
            share: 1.0,
            still: 0,
            last: f64::INFINITY,
            band: FINEST_BAND,
            kept: None,
        };
        for _ in 0..budget {
            let heading = self.heading(volts, &mut course, sweeps)?;
            let crossings = if self.is_rounding(&course, &heading) {
                Vec::new()
            } else {
                self.crossings(volts, &heading.step, course.band)
            };
            let first_at = crossings.iter().map(|crossing| crossing.at);
            if let Some(first_at) = first_at.reduce(f64::min) {
                let moved_v = volts.move_by(&heading.step, first_at);
                self.pass(&mut course, moved_v <= still_v);
                // After two steps that moved nothing, the elements at this corner
                // are switched one at a time, lowest place first, so that they
                // cannot switch each other back for ever.
                let shed = self.switch_first(&crossings, first_at, course.still > 1);
                if !shed.is_empty() {
                    return Ok(Descent::Shed(shed));
                }
                continue;
            }
            volts.move_by(&heading.step, 1.0);
            course.share = 1.0;
            if heading.end == End::Grounded {
                self.ground(volts, &heading.step);
            }
            if heading.end != End::Solution {
                continue;
            }
            let size = step_size(&heading.step, volts);
            let is_stalled = size >= course.last && size <= STALLED;
            if size <= SETTLED || (is_stalled && self.is_met(volts)) {
                let wrong = self.disagreeing(volts, course.band);
                if wrong.is_empty() && !self.release_unfed(volts) {
                    return Ok(Descent::Settled);
                }
                self.pass(&mut course, true);
                let shed = self.switch_first(&wrong, 0.0, course.still > 1);
                if !shed.is_empty() {
                    return Ok(Descent::Shed(shed));
                }
                continue;
            }
            course.last = size;
        }
        Err(SystemsError::Rejected {
            detail: alloc::format!("the network did not settle in {budget} steps"),
        })
    }

    /// Whether the step of `heading` only takes away what rounding left of the whole step
    /// before it, in the same states: every such step of a linear network, and with
    /// constant-power loads one that moves nothing.
    ///
    /// A closed contactor makes a current of amperes out of the last digit of a
    /// voltage. Until that is taken away the elements beside it seem to pass their
    /// limits to and fro, so none is judged before the voltages are at rest.
    fn is_rounding(&self, course: &Course, heading: &Heading) -> bool {
        let still_v = STILL * self.top_v;
        heading.end == End::Solution
            && course.last.is_finite()
            && (!self.is_curved() || heading.step.iter().all(|change| change.abs() <= still_v))
    }

    /// Notes in `course` that an element is about to switch, after a step that moved
    /// nothing where `is_still` holds.
    ///
    /// While nothing moves, every element may have to switch before the states agree
    /// with each other. When still nothing has moved after that, rounding switches one
    /// of them to and fro, and the band in which elements keep their state is widened
    /// until it covers the rounding.
    fn pass(&self, course: &mut Course, is_still: bool) {
        course.kept = None;
        course.last = f64::INFINITY;
        if is_still {
            course.still = course.still.saturating_add(1);
            let elements = self.ties.len().saturating_add(self.sources.len());
            if usize::try_from(course.still).is_ok_and(|still| still > elements) {
                course.band = (WIDER * course.band).min(WIDEST_BAND);
            }
        } else {
            course.still = 0;
            course.share = 1.0;
        }
    }

    /// Whether a constant-power load draws, so that the equations are not linear
    /// even between two limits.
    fn is_curved(&self) -> bool {
        let mut drawing = self.sinks.iter().filter(|sink| sink.draws());
        drawing.any(|sink| matches!(sink.law, LoadLaw::Power { .. }))
    }

    /// Where the voltages go next: the bus bars that nothing holds first, and when
    /// none of them moves, all the others towards the solution of a linear solve.
    fn heading(
        &self,
        volts: &Volts,
        course: &mut Course,
        sweeps: &mut u32,
    ) -> Result<Heading, SystemsError> {
        let (group, held) = self.groups();
        match self.loose_step(volts, &group, &held) {
            Some(Loose::Leak(step)) => {
                let end = End::Grounded;
                return Ok(Heading { step, end });
            }
            Some(Loose::Drift(step)) => {
                let end = End::OnTheWay;
                return Ok(Heading { step, end });
            }
            None => {}
        }
        let (fall_v, is_last) = if let Some(kept) = &course.kept {
            (kept.fall_v(&self.missing_a(volts)), true)
        } else {
            let fall = self.fall(volts, &held, course.share, sweeps)?;
            course.share = fall.share;
            if !self.is_curved() {
                course.kept = Some(fall.equations);
            }
            (fall.fall_v, fall.is_last)
        };
        let most_v = fall_v.iter().fold(0.0, |most: f64, v| most.max(v.abs()));
        let far_v = self.far_v();
        let (share, end) = if most_v > far_v {
            (far_v / most_v, End::OnTheWay)
        } else if is_last {
            (1.0, End::Solution)
        } else {
            (1.0, End::OnTheWay)
        };
        let step = fall_v.iter().map(|fall_v| -share * fall_v).collect();
        Ok(Heading { step, end })
    }

    /// Every limit reached within `step` from `volts`: links, then terminals, then
    /// loads, each kind in the order of the network.
    fn crossings(&self, volts: &Volts, step: &[f64], band: f64) -> Vec<Crossing> {
        let mut crossings = Vec::new();
        let mut reached = |kind: Kind, index: usize, at: Option<f64>, rise_v: f64| {
            crossings.extend(at.map(|at| Crossing {
                at,
                kind,
                index,
                rise_v,
            }));
        };
        for (index, tie) in self.ties.iter().enumerate() {
            reached(Kind::Tie, index, tie.crossing(volts, step, band), 0.0);
        }
        for (index, source) in self.sources.iter().enumerate() {
            let at = source.crossing(volts, step, band);
            reached(Kind::Source, index, at, entry(step, source.node));
        }
        for (index, sink) in self.sinks.iter().enumerate() {
            reached(Kind::Sink, index, sink.crossing(volts, step), 0.0);
        }
        crossings
    }

    /// The links and terminals whose state does not agree with the voltages `volts` and
    /// the loads that cannot hold at them, each as a limit it has reached.
    fn disagreeing(&self, volts: &Volts, band: f64) -> Vec<Crossing> {
        let at = 0.0;
        let mut wrong = Vec::new();
        for (index, tie) in self.ties.iter().enumerate() {
            if tie.is_wrong(volts, band) {
                wrong.push(Crossing {
                    at,
                    kind: Kind::Tie,
                    index,
                    rise_v: 0.0,
                });
            }
        }
        for (index, source) in self.sources.iter().enumerate() {
            wrong.extend(source.over(volts, band).map(|rise_v| Crossing {
                at,
                kind: Kind::Source,
                index,
                rise_v,
            }));
        }
        for (index, _) in self
            .sinks
            .iter()
            .enumerate()
            .filter(|(_, sink)| sink.is_under(volts))
        {
            wrong.push(Crossing {
                at,
                kind: Kind::Sink,
                index,
                rise_v: 0.0,
            });
        }
        wrong
    }

    /// Takes the elements that reached their limits first, at the share `first_at`
    /// of a step, over those limits, or only the first of them when `one_only`
    /// holds. When loads are among them nothing is switched and their places are
    /// returned.
    fn switch_first(
        &mut self,
        crossings: &[Crossing],
        first_at: f64,
        one_only: bool,
    ) -> Vec<usize> {
        let first = crossings
            .iter()
            .filter(|crossing| crossing.at <= first_at + TOGETHER);
        let loads = first.clone().filter(|crossing| crossing.kind == Kind::Sink);
        let shed: Vec<usize> = loads.map(|crossing| crossing.index).collect();
        if !shed.is_empty() {
            return shed;
        }
        let count = if one_only { 1 } else { crossings.len() };
        for crossing in first.take(count) {
            match crossing.kind {
                Kind::Tie => {
                    if let Some(tie) = self.ties.get_mut(crossing.index) {
                        tie.conducting = !tie.conducting;
                    }
                }
                Kind::Source => {
                    if let Some(source) = self.sources.get_mut(crossing.index) {
                        source.switch(crossing.rise_v);
                    }
                }
                Kind::Sink => {}
            }
        }
        shed
    }

    /// Puts every bus bar that `step` took down at 0 V.
    fn ground(&self, volts: &mut Volts, step: &[f64]) {
        for (node, _) in step.iter().enumerate().filter(|&(_, &change)| change < 0.0) {
            volts.ground(node);
        }
    }
}

/// Largest change of `step` as a share of the voltage it leads to, counting a volt
/// for a bus bar near zero.
fn step_size(step: &[f64], volts: &Volts) -> f64 {
    let shares = step.iter().zip(volts.rounded());
    shares.fold(0.0, |most: f64, (change, to)| {
        most.max(change.abs() / (1.0 + to.abs()))
    })
}
