use alloc::vec::Vec;

use super::LoadLaw;
use super::circuit::Circuit;
use super::device::volt;
use crate::error::SystemsError;

/// Share of a voltage under which a step counts as none.
const SETTLED: f64 = 1.0e-12;

/// Share of a voltage under which steps that have stopped getting smaller are taken
/// as rounding. The result is checked against Kirchhoff's law before it is given.
const STALLED: f64 = 1.0e-6;

/// Share of a step inside which limits reached after the first count as reached
/// with it.
const TOGETHER: f64 = 1.0e-12;

/// Share of a step under which the step has not moved the voltages.
const ZERO_STEP: f64 = 1.0e-9;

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
}

/// Where the voltages go next.
struct Heading {
    /// Change of every voltage over the whole step, V.
    step: Vec<f64>,
    /// The voltages at the end of the step when it came from a linear solve.
    target: Option<Vec<f64>>,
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
    pub(super) fn start(&mut self) -> Vec<f64> {
        let top_v = self.top_v;
        for tie in &mut self.ties {
            tie.conducting = true;
        }
        for source in self.sources.iter_mut().filter(|source| source.fed) {
            source.start(top_v);
        }
        let volts = self.live.iter();
        volts.map(|&live| if live { top_v } else { 0.0 }).collect()
    }

    /// Follows the voltages down from `volts` until every element agrees with them
    /// or a load can no longer hold.
    ///
    /// Each step writes the linear network of the present states, heads for its
    /// solution, and stops at the first limit any element reaches on the way; only
    /// what reached its limit there changes state. A step that reaches no limit
    /// ends the descent, or, with constant-power loads, is taken again about the
    /// new voltages until it no longer moves them.
    pub(super) fn descend(
        &mut self,
        volts: &mut Vec<f64>,
        sweeps: &mut u32,
    ) -> Result<Descent, SystemsError> {
        let budget = self.steps;
        let mut zero_steps: u32 = 0;
        let mut last = f64::INFINITY;
        let mut plain = false;
        for _ in 0..budget {
            self.release_floating(volts);
            let heading = self.heading(volts, &mut plain, sweeps)?;
            let crossings = self.crossings(volts, &heading.step);
            if let Some(first_at) = crossings
                .iter()
                .map(|crossing| crossing.at)
                .reduce(f64::min)
            {
                move_by(volts, &heading.step, first_at);
                zero_steps = if first_at <= ZERO_STEP {
                    zero_steps.saturating_add(1)
                } else {
                    0
                };
                // After two steps that moved nothing, the elements at this corner
                // are switched one at a time, lowest place first, so that they
                // cannot switch each other back for ever.
                let shed = self.switch_first(&crossings, first_at, &heading.step, zero_steps > 1);
                if !shed.is_empty() {
                    return Ok(Descent::Shed(shed));
                }
                continue;
            }
            zero_steps = 0;
            let Some(target) = heading.target else {
                move_by(volts, &heading.step, 1.0);
                continue;
            };
            let size = step_size(&heading.step, &target);
            *volts = target;
            if !self.is_curved() || size <= SETTLED || (size >= last && size <= STALLED) {
                if self.release_floating(volts) {
                    continue;
                }
                return Ok(Descent::Settled);
            }
            last = size;
            plain = false;
        }
        Err(SystemsError::Rejected {
            detail: alloc::format!("the network did not settle in {budget} steps"),
        })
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
        volts: &[f64],
        plain: &mut bool,
        sweeps: &mut u32,
    ) -> Result<Heading, SystemsError> {
        let (group, held) = self.groups();
        if let Some(step) = self.loose_step(volts, &group, &held) {
            return Ok(Heading { step, target: None });
        }
        let target = self.target(volts, &held, plain)?;
        *sweeps = sweeps.saturating_add(1);
        let step = target.iter().zip(volts).map(|(to, from)| to - from);
        Ok(Heading {
            step: step.collect(),
            target: Some(target),
        })
    }

    /// Every limit reached within `step` from `volts`: links, then terminals, then
    /// loads, each kind in the order of the network.
    fn crossings(&self, volts: &[f64], step: &[f64]) -> Vec<Crossing> {
        let reached =
            |kind: Kind, index: usize, at: Option<f64>| at.map(|at| Crossing { at, kind, index });
        let ties = self.ties.iter().enumerate();
        let sources = self.sources.iter().enumerate();
        let sinks = self.sinks.iter().enumerate();
        ties.filter_map(|(index, tie)| reached(Kind::Tie, index, tie.crossing(volts, step)))
            .chain(sources.filter_map(|(index, source)| {
                reached(Kind::Source, index, source.crossing(volts, step))
            }))
            .chain(
                sinks.filter_map(|(index, sink)| {
                    reached(Kind::Sink, index, sink.crossing(volts, step))
                }),
            )
            .collect()
    }

    /// Takes the elements that reached their limits first, at the share `first_at`
    /// of `step`, over those limits, or only the first of them when `one_only`
    /// holds. When loads are among them nothing is switched and their places are
    /// returned.
    fn switch_first(
        &mut self,
        crossings: &[Crossing],
        first_at: f64,
        step: &[f64],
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
                        source.switch(volt(step, source.node));
                    }
                }
                Kind::Sink => {}
            }
        }
        shed
    }
}

/// Moves `volts` by the share `share` of `step`.
fn move_by(volts: &mut [f64], step: &[f64], share: f64) {
    for (volt, change) in volts.iter_mut().zip(step) {
        *volt += share * change;
    }
}

/// Largest change of `step` as a share of the voltage it leads to, counting a volt
/// for a bus bar near zero.
fn step_size(step: &[f64], target: &[f64]) -> f64 {
    let shares = step.iter().zip(target);
    shares.fold(0.0, |most: f64, (change, to)| {
        most.max(change.abs() / (1.0 + to.abs()))
    })
}
