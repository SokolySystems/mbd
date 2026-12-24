use alloc::string::String;
use alloc::vec::Vec;

use super::circuit::Circuit;
use super::path::Descent;
use super::volts::{Volts, add};
use super::{ElectricalNetwork, NetworkLoad, NetworkSolution, SourceTerminal};
use crate::error::SystemsError;

/// Share of the currents that meet at a bus bar which may be left over there.
const KIRCHHOFF_SHARE: f64 = 1.0e-9;

/// Current that may be left over at a bus bar whatever meets there, A: a picoampere,
/// far under any current a host reads and far above the rounding of a network whose
/// conductances the arithmetic can tell apart.
const KIRCHHOFF_FLOOR_A: f64 = 1.0e-12;

/// Share of a voltage by which a bus bar may stand outside a bound it has.
const BOUND_SHARE: f64 = 1.0e-9;

/// The currents and powers at the voltages a solve found.
struct Figures {
    /// Current of every branch of the network, A.
    branch_a: Vec<f64>,
    /// Current each terminal gives, A, in the order the terminals were given.
    terminal_a: Vec<f64>,
    /// Power each load takes, W, in the order the loads were given.
    load_w: Vec<f64>,
}

/// Solves `network` for one instant; the scheme is told in the documentation of the
/// network module. `steps` replaces the number of steps a descent may take.
pub(super) fn solve(
    network: &mut ElectricalNetwork,
    terminals: &[SourceTerminal],
    loads: &[NetworkLoad],
    steps: Option<usize>,
) -> Result<NetworkSolution, SystemsError> {
    let mut circuit = Circuit::build(network, terminals, loads)?;
    if let Some(steps) = steps {
        circuit.steps = steps;
    }
    let mut sweeps: u32 = 0;
    let (mut volts, shed) = circuit.shed_until_it_holds(&mut sweeps)?;
    circuit.take_back(&mut volts, &shed, &mut sweeps)?;
    let figures = circuit.figures(&volts, network.branches.len());
    circuit.check(network, &volts, &figures)?;
    for ((_, state), &current) in network.branches.iter_mut().zip(&figures.branch_a) {
        state.current_a = current;
    }
    Ok(NetworkSolution {
        bus_voltage_v: network
            .buses
            .iter()
            .copied()
            .zip(volts.rounded().iter().copied())
            .collect(),
        branch_current_a: network
            .branches
            .iter()
            .map(|(spec, state)| (spec.id, state.current_a))
            .collect(),
        terminal_current_a: figures.terminal_a,
        load_power_w: figures.load_w,
        sweeps,
        settled: true,
    })
}

impl Circuit {
    /// Descends from the top until a set of loads holds, and returns the voltages
    /// with the places of the loads shed on the way, in the order they went.
    ///
    /// The voltages of a descent stand at or above the solution with the loads it
    /// carries, so a load whose bus bar comes under the least voltage it holds at
    /// cannot hold beside them. It is shed, and the descent starts again from the
    /// top with one load fewer at least: there are no more descents than loads and
    /// one.
    fn shed_until_it_holds(
        &mut self,
        sweeps: &mut u32,
    ) -> Result<(Volts, Vec<usize>), SystemsError> {
        let mut shed = Vec::new();
        for _ in 0..=self.sinks.len() {
            let mut volts = self.start();
            match self.descend(&mut volts, sweeps)? {
                Descent::Settled => return Ok((volts, shed)),
                Descent::Shed(places) => {
                    for place in places {
                        if let Some(sink) = self.sinks.get_mut(place) {
                            sink.on = false;
                        }
                        shed.push(place);
                    }
                }
            }
        }
        Err(SystemsError::Rejected {
            detail: String::from("the network did not settle: loads were left to shed"),
        })
    }

    /// Tries every load of `shed` again, the last shed first, and keeps each that
    /// holds beside the loads already on.
    ///
    /// A load shed early may have gone only because of loads that went after it.
    /// Each is put back on at the voltages found and the descent goes on from
    /// there; when it ends with a load under its least voltage, the trial is undone.
    /// What is left is a set of loads that holds and to which none of the shed loads
    /// can be added alone.
    fn take_back(
        &mut self,
        volts: &mut Volts,
        shed: &[usize],
        sweeps: &mut u32,
    ) -> Result<(), SystemsError> {
        for &place in shed.iter().rev() {
            let Some(sink) = self.sinks.get(place) else {
                continue;
            };
            if volts.at(sink.node) < sink.critical_v {
                continue;
            }
            let before = self.clone();
            if let Some(sink) = self.sinks.get_mut(place) {
                sink.on = true;
            }
            let mut trial = volts.clone();
            match self.descend(&mut trial, sweeps)? {
                Descent::Settled => *volts = trial,
                Descent::Shed(_) => *self = before,
            }
        }
        Ok(())
    }

    /// The current of every branch and terminal and the power of every load at
    /// `volts`, each from the law of its element alone, whatever state the element
    /// was written in.
    fn figures(&self, volts: &Volts, branches: usize) -> Figures {
        let mut figures = Figures {
            branch_a: alloc::vec![0.0; branches],
            terminal_a: alloc::vec![0.0; self.sources.len()],
            load_w: alloc::vec![0.0; self.sinks.len()],
        };
        for tie in &self.ties {
            put(&mut figures.branch_a, tie.branch, tie.current_a(volts));
        }
        for source in &self.sources {
            let current = source.current_a(volts);
            put(&mut figures.branch_a, source.branch, 0.0 - current);
            put(&mut figures.terminal_a, source.place, current);
        }
        for sink in &self.sinks {
            put(&mut figures.branch_a, sink.branch, sink.current_a(volts));
            put(&mut figures.load_w, sink.place, sink.power_w(volts));
        }
        figures
    }

    /// Refuses figures that cannot be: one that is not finite, a bus bar outside
    /// zero to the top voltage, a load held under its least voltage, and currents
    /// that do not add up to nothing at a bus bar.
    fn check(
        &self,
        network: &ElectricalNetwork,
        volts: &Volts,
        figures: &Figures,
    ) -> Result<(), SystemsError> {
        let all = volts
            .rounded()
            .iter()
            .chain(&figures.branch_a)
            .chain(&figures.terminal_a)
            .chain(&figures.load_w);
        if !all.into_iter().all(|value| value.is_finite()) {
            return Err(refused(String::from("a figure is not finite")));
        }
        let slack_v = BOUND_SHARE * self.top_v;
        for (node, &bus_v) in volts.rounded().iter().enumerate() {
            let top_v = if self.is_live(node) { self.top_v } else { 0.0 };
            if bus_v < -slack_v || bus_v > top_v + slack_v {
                let bus = network.buses.get(node).map_or(0, |id| id.0);
                return Err(refused(alloc::format!(
                    "bus {bus} at {bus_v} V stands outside 0 V to {top_v} V"
                )));
            }
        }
        for sink in self.sinks.iter().filter(|sink| sink.draws()) {
            if volts.at(sink.node) < sink.critical_v * (1.0 - BOUND_SHARE) {
                return Err(refused(String::from(
                    "a load is held under its least voltage",
                )));
            }
        }
        self.check_kirchhoff(network, volts)
    }

    /// Refuses voltages at which the currents of the elements leave more over at a
    /// bus bar than [`may_be_left`] allows.
    fn check_kirchhoff(
        &self,
        network: &ElectricalNetwork,
        volts: &Volts,
    ) -> Result<(), SystemsError> {
        let mut left_a = alloc::vec![0.0; self.nodes];
        let mut size_a = alloc::vec![0.0; self.nodes];
        for tie in &self.ties {
            let current = tie.current_a(volts);
            add(&mut left_a, tie.from, -current);
            add(&mut left_a, tie.to, current);
            add(&mut size_a, tie.from, current.abs());
            add(&mut size_a, tie.to, current.abs());
        }
        for source in &self.sources {
            let current = source.current_a(volts);
            add(&mut left_a, source.node, current);
            add(&mut size_a, source.node, current.abs());
        }
        for sink in &self.sinks {
            let current = sink.current_a(volts);
            add(&mut left_a, sink.node, -current);
            add(&mut size_a, sink.node, current.abs());
        }
        for (node, (&left, &size)) in left_a.iter().zip(&size_a).enumerate() {
            if !may_be_left(left, size) {
                let bus = network.buses.get(node).map_or(0, |id| id.0);
                return Err(refused(alloc::format!(
                    "{left} A are left over at bus {bus}"
                )));
            }
        }
        Ok(())
    }
}

/// Whether the current `left_a` may be left over at a bus bar where currents of the size
/// `size_a` meet: no more than [`KIRCHHOFF_SHARE`] of them and [`KIRCHHOFF_FLOOR_A`].
pub(super) fn may_be_left(left_a: f64, size_a: f64) -> bool {
    left_a.abs() <= KIRCHHOFF_SHARE * size_a + KIRCHHOFF_FLOOR_A
}

/// The error for a solve whose result cannot be.
fn refused(what: String) -> SystemsError {
    SystemsError::Rejected {
        detail: alloc::format!("the network did not settle: {what}"),
    }
}

/// Writes `value` to the entry `index` of `values`.
fn put(values: &mut [f64], index: usize, value: f64) {
    if let Some(slot) = values.get_mut(index) {
        *slot = value;
    }
}
