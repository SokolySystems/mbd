use alloc::vec::Vec;

use super::LoadLaw;
use super::circuit::Circuit;
use super::device::{SourceMode, power_point, volt};
use super::linear::NodalSystem;
use crate::error::SystemsError;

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
    /// The tangents of constant-power loads take conductance off the diagonal. When
    /// they take so much that the matrix is no longer positive definite, the loads
    /// are written as their currents alone, `plain`, until a whole step has been
    /// taken: that matrix is positive definite whatever the loads.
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
        system.solve(held, volts).ok_or_else(lost)
    }
}

/// The error for a network whose equations the arithmetic cannot solve.
fn lost() -> SystemsError {
    SystemsError::Rejected {
        detail: alloc::string::String::from(
            "the network cannot be solved: its conductances lie too far apart for the arithmetic",
        ),
    }
}
