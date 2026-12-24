use alloc::vec::Vec;

use super::LoadLaw;
use super::circuit::Circuit;
use super::device::{SourceMode, power_point, volt};
use super::linear::NodalSystem;
use crate::error::SystemsError;

/// Top voltages by which a constant-power load is sent down in one step when nothing
/// holds it: farther than the least voltage it holds at.
const COLLAPSE_TOPS: f64 = 2.0;

impl Circuit {
    /// Writes the equations of the present states: ties, then resistances and
    /// constant currents, then terminals, then constant-power loads, each kind in
    /// the order of the network. True as second when a tangent was written.
    ///
    /// A constant-power load is its current at `volts`, and with `tangents` also the
    /// fall of that current with the voltage of its bus bar: Newton's tangent.
    fn assemble(&self, volts: &[f64], tangents: bool) -> (NodalSystem, bool) {
        let mut system = NodalSystem::new(self.nodes);
        for tie in self.ties.iter().filter(|tie| tie.passes()) {
            system.add_between(tie.from, tie.to, tie.siemens);
        }
        for sink in self.sinks.iter().filter(|sink| sink.draws()) {
            match sink.law {
                LoadLaw::Resistance { ohm } => {
                    system.add_to_reference(sink.node, 1.0 / (ohm + sink.feeder_ohm));
                }
                LoadLaw::Current { ampere, .. } => system.add_injection(sink.node, -ampere),
                LoadLaw::Power { .. } => {}
            }
        }
        for source in self.sources.iter().filter(|source| source.fed) {
            match source.mode {
                SourceMode::Thevenin => {
                    system.add_to_reference(source.node, source.siemens);
                    system.add_injection(source.node, source.siemens * source.open_circuit_v);
                }
                SourceMode::Limited => system.add_injection(source.node, source.limit_a),
                SourceMode::Blocked => {}
            }
        }
        let mut sloped = false;
        for sink in self.sinks.iter().filter(|sink| sink.draws()) {
            let LoadLaw::Power { watt, .. } = sink.law else {
                continue;
            };
            let bus_v = volt(volts, sink.node);
            let (current, root) = power_point(watt, sink.feeder_ohm, bus_v);
            if tangents && root > 0.0 {
                let slope = current / root;
                system.add_falling(sink.node, slope);
                system.add_injection(sink.node, -(current + slope * bus_v));
                sloped = true;
            } else {
                system.add_injection(sink.node, -current);
            }
        }
        (system, sloped)
    }

    /// The voltages the linear network of the present states has, for the bus bars
    /// marked in `held`.
    ///
    /// The tangents of constant-power loads take conductance off the bus bars. When
    /// they take so much that the matrix is no longer positive definite, the present
    /// states have no solution further down, and the way to the next limit is found
    /// with the loads written as their currents alone, `plain`: that matrix is
    /// positive definite whatever the loads. It is kept until a whole step has been
    /// taken, so that a link at its limit is judged by one matrix on both sides of it.
    pub(super) fn target(
        &self,
        volts: &[f64],
        held: &[bool],
        plain: &mut bool,
    ) -> Result<Vec<f64>, SystemsError> {
        if !*plain {
            let (system, sloped) = self.assemble(volts, true);
            if let Some(target) = system.solve(held, volts) {
                return Ok(target);
            }
            if !sloped {
                return Err(lost());
            }
            *plain = true;
        }
        let (system, _) = self.assemble(volts, false);
        let missing_a = system.missing_a(volts);
        let target = system.solve(held, volts).ok_or_else(lost)?;
        let reach = self.plain_reach(volts, held, &target, &missing_a);
        let ends = volts.iter().zip(&target);
        Ok(ends.map(|(from, to)| from + reach * (to - from)).collect())
    }

    /// How many times the plain step from `volts` to `target` may be taken at once
    /// without passing the solution; one at least.
    ///
    /// The step takes away the current `missing_a` that is missing at each bus bar,
    /// and brings back what the constant-power loads draw more at the lower voltage:
    /// their slope times the fall, or more, since their current rises ever faster.
    /// The solution is not passed while no bus bar has current to spare. Where the
    /// loads bring back all that was missing, that is so however far the step goes,
    /// and it is taken so far that one of them comes under its least voltage. Without
    /// this the descent would creep where the loads almost hold.
    fn plain_reach(&self, volts: &[f64], held: &[bool], target: &[f64], missing_a: &[f64]) -> f64 {
        let mut back_a = alloc::vec![0.0; self.nodes];
        let mut most_v: f64 = 0.0;
        for sink in self.sinks.iter().filter(|sink| sink.draws()) {
            let LoadLaw::Power { watt, .. } = sink.law else {
                continue;
            };
            let bus_v = volt(volts, sink.node);
            let fall_v = bus_v - volt(target, sink.node);
            let (current, root) = power_point(watt, sink.feeder_ohm, bus_v);
            if let Some(slot) = back_a.get_mut(sink.node)
                && root > 0.0
            {
                *slot += current / root * fall_v;
            }
            most_v = most_v.max(fall_v);
        }
        let far = COLLAPSE_TOPS * self.top_v / most_v;
        let bus_bars = missing_a.iter().zip(&back_a).zip(held);
        let reach = bus_bars
            .filter(|&((&missing, &back), &is_held)| is_held && missing > back)
            .map(|((missing, back), _)| missing / (missing - back))
            .fold(far, f64::min);
        if reach.is_finite() {
            reach.max(1.0)
        } else {
            1.0
        }
    }
}

/// The error for a network whose equations the arithmetic cannot solve.
fn lost() -> SystemsError {
    SystemsError::Rejected {
        detail: alloc::string::String::from(
            "the network cannot be solved: its conductances are out of the range of the arithmetic",
        ),
    }
}
