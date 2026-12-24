use alloc::vec::Vec;

use super::LoadLaw;
use super::circuit::Circuit;
use super::device::SourceMode;
use super::linear::{Eliminated, NodalSystem};
use super::solve::may_be_left;
use super::volts::{Volts, add, entry};
use crate::error::SystemsError;

/// Share of the currents that make up a sum within which the sum is rounding.
const ROUNDING: f64 = 8.0 * f64::EPSILON;

/// Most tries by which the largest share of the slopes is sought.
const TRIES: u32 = 64;

/// How far each try goes from the largest share known to be possible towards the
/// smallest known not to be, as a part of the way. The upper end closes in on the
/// limit much faster than the lower one, so the tries stay close to it.
const NEARER: f64 = 0.9375;

/// A step of the bus bars that something holds.
pub(super) struct Fall {
    /// How far each bus bar falls, V.
    pub(super) fall_v: Vec<f64>,
    /// Share of the slopes of the constant-power loads it was found with; 1.0 is
    /// Newton's step.
    pub(super) share: f64,
    /// Whether nothing nearer to the solution can be found from where it starts: it is
    /// Newton's step, or no larger share of the slopes gives a longer one.
    pub(super) is_last: bool,
    /// The equations it was found by.
    pub(super) equations: Eliminated,
}

impl Circuit {
    /// Current missing at each bus bar at the voltages `volts` with every element in
    /// its present state, A: what leaves it less what comes. A figure within the
    /// rounding of the currents it is made of is nothing.
    pub(super) fn missing_a(&self, volts: &Volts) -> Vec<f64> {
        let (mut missing_a, size_a) = self.sums_a(volts);
        for (missing, size) in missing_a.iter_mut().zip(&size_a) {
            if missing.abs() <= ROUNDING * size {
                *missing = 0.0;
            }
        }
        missing_a
    }

    /// Whether the currents at `volts` with every element in its present state add up
    /// at each bus bar as closely as those of a result have to.
    ///
    /// The states need not agree with the voltages: this tells that nothing more can
    /// be found with them, and only then can it be judged which of them are wrong.
    pub(super) fn is_met(&self, volts: &Volts) -> bool {
        let (missing_a, size_a) = self.sums_a(volts);
        missing_a
            .iter()
            .zip(&size_a)
            .all(|(&missing, &size)| may_be_left(missing, size))
    }

    /// Current missing at each bus bar at the voltages `volts` with every element in
    /// its present state, and the size of all the currents it is made of, A.
    fn sums_a(&self, volts: &Volts) -> (Vec<f64>, Vec<f64>) {
        let mut missing_a = alloc::vec![0.0; self.nodes];
        let mut size_a = alloc::vec![0.0; self.nodes];
        let mut leaves = |node: usize, current: f64| {
            add(&mut missing_a, node, current);
            add(&mut size_a, node, current.abs());
        };
        for tie in self.ties.iter().filter(|tie| tie.passes()) {
            let current = tie.siemens * volts.across(tie.from, tie.to);
            leaves(tie.from, current);
            leaves(tie.to, -current);
        }
        for source in self.sources.iter().filter(|source| source.fed) {
            leaves(source.node, -source.written_a(volts));
        }
        for sink in &self.sinks {
            leaves(sink.node, sink.current_a(volts));
        }
        (missing_a, size_a)
    }

    /// The conductances of the present states: ties that pass, resistances and
    /// terminals as a voltage behind a resistance.
    fn conductances(&self) -> NodalSystem {
        let mut system = NodalSystem::new(self.nodes);
        for tie in self.ties.iter().filter(|tie| tie.passes()) {
            system.add_between(tie.from, tie.to, tie.siemens);
        }
        for sink in self.sinks.iter().filter(|sink| sink.draws()) {
            if let LoadLaw::Resistance { ohm } = sink.law {
                system.add_to_reference(sink.node, 1.0 / (ohm + sink.feeder_ohm));
            }
        }
        for source in self.sources.iter().filter(|source| source.fed) {
            if source.mode == SourceMode::Thevenin {
                system.add_to_reference(source.node, source.siemens);
            }
        }
        system
    }

    /// The step of the bus bars marked in `held` towards the solution of the present
    /// states, with no more than the share `most` of the slopes of the constant-power
    /// loads.
    ///
    /// With all of the slopes this is Newton's step. Newton's matrix is positive
    /// definite at every voltage above a solution. Where it is not, the loads ask for
    /// more than the present states can hold: as the voltages fall, the loads draw
    /// more by more than the network brings. The slopes are then taken with the
    /// largest share `s` at which the matrix `G - s·D` is still positive definite,
    /// found by trying. What is missing after the step `y` is `(1 - s)·D·y` or more,
    /// because the current of such a load rises ever faster as its voltage falls, so
    /// no bus bar gets current to spare and no solution is passed. The nearer the
    /// share comes to its limit the longer is the step, along the one direction in
    /// which all the loads run away together, and it is made so long that an element
    /// reaches a limit.
    ///
    /// `most` is under one where a step has just reached a limit without moving
    /// anything: an element at its limit is judged by the same share in both of its
    /// states, or it could be sent to and fro between them.
    pub(super) fn fall(
        &self,
        volts: &Volts,
        held: &[bool],
        most: f64,
        sweeps: &mut u32,
    ) -> Result<Fall, SystemsError> {
        let missing_a = self.missing_a(volts);
        let conductances = self.conductances();
        let slopes = self.slopes(volts);
        let mut solve = |share: f64| {
            *sweeps = sweeps.saturating_add(1);
            let mut system = conductances.clone();
            for &(node, siemens) in &slopes {
                system.add_to_reference(node, -share * siemens);
            }
            system.eliminate(held).map(|equations| Fall {
                fall_v: equations.fall_v(&missing_a),
                share,
                is_last: share >= 1.0,
                equations,
            })
        };
        if let Some(fall) = solve(most) {
            return Ok(fall);
        }
        let far_v = self.far_v();
        let mut best = solve(0.0).ok_or_else(lost)?;
        let mut high = most;
        for _ in 0..TRIES {
            if best.fall_v.iter().any(|fall_v| fall_v.abs() >= far_v) {
                return Ok(best);
            }
            high = high.min(best.share + room_of_share(&best.fall_v, &missing_a, &slopes));
            let share = best.share + NEARER * (high - best.share);
            if share <= best.share {
                break;
            }
            match solve(share) {
                Some(fall) => best = fall,
                None => high = share,
            }
        }
        Ok(Fall {
            is_last: true,
            ..best
        })
    }

    /// The fall of the current of each constant-power load with the voltage of its bus
    /// bar at `volts`, S, with the node of the bus bar.
    fn slopes(&self, volts: &Volts) -> Vec<(usize, f64)> {
        let sinks = self.sinks.iter().filter(|sink| sink.draws());
        sinks
            .filter_map(|sink| Some((sink.node, sink.slope(volts)?)))
            .collect()
    }
}

/// How much larger than the share `s` that the step `fall_v` was found with the share
/// of the slopes can be at the most: `y·F / y·D·y` for the step `y` with
/// `(G - s·D)·y = F`, because `y·(G - r·D)·y` is above zero wherever `G - r·D` is
/// positive definite.
fn room_of_share(fall_v: &[f64], missing_a: &[f64], slopes: &[(usize, f64)]) -> f64 {
    let given = fall_v.iter().zip(missing_a);
    let given: f64 = given.map(|(fall_v, missing)| fall_v * missing).sum();
    let drawn = slopes.iter().map(|&(node, siemens)| {
        let fall_v = entry(fall_v, node);
        siemens * fall_v * fall_v
    });
    let room = given / drawn.sum::<f64>();
    if room >= 0.0 { room } else { f64::INFINITY }
}

/// The error for a network whose equations the arithmetic cannot solve.
fn lost() -> SystemsError {
    SystemsError::Rejected {
        detail: alloc::string::String::from(
            "the network cannot be solved: its conductances are out of the range of the arithmetic",
        ),
    }
}
