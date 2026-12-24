use alloc::string::String;
use alloc::vec::Vec;

use super::device::{Change, Sink, Source, SourceMode, Tie};
use super::linear::NodalSystem;
use super::{
    BranchId, BranchKind, ElectricalNetwork, NetworkLoad, NetworkSolution, SourceTerminal,
};
use crate::error::SystemsError;

/// Share of the conductances that hold the bus bars to the reference which the falling
/// currents of all constant-power loads may cancel between them.
///
/// With `G` the matrix of the ties, terminals and resistances and `g_i` the conductance
/// between bus bar `i` and the reference, `x_i^2 <= x'Gx / g_i` for every `x`. Slopes
/// `s_i` with `sum(s_i / g_i) <= share` therefore leave `x'(G - diag(s))x >= (1 -
/// share) x'Gx`: the matrix stays positive definite and the sweeps keep coming down on
/// the solution.
const SLOPE_SHARE: f64 = 0.5;

/// A feeder as the terminal or the load on it finds it.
struct Feeder {
    /// Place of the branch in the network.
    branch: usize,
    /// Node of its bus bar.
    node: usize,
    /// Resistance of the feeder, ohm.
    ohm: f64,
    /// Whether it is closed.
    closed: bool,
}

/// The network of one solve: every tie, terminal and load in the state of the present
/// sweep.
#[derive(Debug, Clone, PartialEq)]
struct Circuit {
    nodes: usize,
    ties: Vec<Tie>,
    sources: Vec<Source>,
    sinks: Vec<Sink>,
}

/// Solves `network` for one instant; the scheme is told in the documentation of the
/// network module.
pub(super) fn solve(
    network: &mut ElectricalNetwork,
    terminals: &[SourceTerminal],
    loads: &[NetworkLoad],
) -> Result<NetworkSolution, SystemsError> {
    let mut circuit = Circuit::build(network, terminals, loads)?;
    let mut volts = alloc::vec![0.0; circuit.nodes];
    let mut sweeps: u8 = 0;
    let mut settled = false;
    while sweeps < ElectricalNetwork::MAX_SWEEPS {
        volts = circuit.assemble().solve();
        sweeps = sweeps.saturating_add(1);
        if sweeps == ElectricalNetwork::MAX_SWEEPS {
            // The last sweep is only asked whether it would change anything, so that
            // the report is made of the states its equations were written with.
            settled = !circuit.clone().advance(&volts);
        } else if !circuit.advance(&volts) {
            settled = true;
            break;
        }
    }
    circuit.report(network, &volts, sweeps, settled)
}

impl Circuit {
    /// Checks the terminals and loads, finds their feeders and bus bars, and leaves
    /// out all that is open or dead.
    fn build(
        network: &ElectricalNetwork,
        terminals: &[SourceTerminal],
        loads: &[NetworkLoad],
    ) -> Result<Self, SystemsError> {
        let nodes = network.buses.len();
        let mut taken = alloc::vec![false; network.branches.len()];
        let mut sources = Vec::with_capacity(terminals.len());
        for terminal in terminals {
            sources.push(source_of(network, terminal, &mut taken)?);
        }
        let mut sinks = Vec::with_capacity(loads.len());
        for load in loads {
            sinks.push(sink_of(network, load, &mut taken)?);
        }
        let mut ties = closed_ties(network)?;
        let live = live_nodes(nodes, &sources, &ties);
        ties.retain(|tie| is_live(&live, tie.from));
        let mut top_v: f64 = 0.0;
        for source in &mut sources {
            source.fed = source.fed && is_live(&live, source.node);
            if source.fed {
                top_v = top_v.max(source.open_circuit_v);
            }
        }
        for sink in &mut sinks {
            sink.fed = sink.fed && is_live(&live, sink.node);
            sink.start(top_v);
        }
        Ok(Self {
            nodes,
            ties,
            sources,
            sinks,
        })
    }

    /// Writes the equations of the present sweep: ties, then resistances and constant
    /// currents, then terminals, then constant-power loads, each kind in the order
    /// given.
    fn assemble(&mut self) -> NodalSystem {
        let mut system = NodalSystem::new(self.nodes);
        let mut hold_s = alloc::vec![0.0; self.nodes];
        for tie in &self.ties {
            tie.stamp(&mut system);
        }
        for sink in &self.sinks {
            let held_s = sink.stamp_plain(&mut system);
            add(&mut hold_s, sink.node, held_s);
        }
        for source in &mut self.sources {
            let held_s = source.stamp(&mut system);
            add(&mut hold_s, source.node, held_s);
        }
        spread_hold(&self.ties, &mut hold_s);
        let mut share = SLOPE_SHARE;
        for sink in &mut self.sinks {
            let node_hold_s = hold_s.get(sink.node).copied().unwrap_or(0.0);
            sink.stamp_power(&mut system, node_hold_s, &mut share);
        }
        system
    }

    /// Moves every link, terminal and load to the state the voltages call for, in
    /// that order; true when anything changed.
    fn advance(&mut self, volts: &[f64]) -> bool {
        let mut switched = false;
        let mut moved = false;
        for tie in &mut self.ties {
            switched |= tie.update(volts) == Change::Mode;
        }
        for source in &mut self.sources {
            match source.update(volts) {
                Change::Mode => switched = true,
                Change::Point => moved = true,
                Change::None => {}
            }
        }
        let may_shed = !switched;
        for sink in &mut self.sinks {
            match sink.update(volts, may_shed) {
                Change::Mode => switched = true,
                Change::Point => moved = true,
                Change::None => {}
            }
        }
        switched || moved
    }

    /// Reads the currents and powers off the voltages, refuses a result that is not
    /// finite, and writes the branch currents to the network.
    fn report(
        &self,
        network: &mut ElectricalNetwork,
        volts: &[f64],
        sweeps: u8,
        settled: bool,
    ) -> Result<NetworkSolution, SystemsError> {
        let mut branch_a = alloc::vec![0.0; network.branches.len()];
        for tie in &self.ties {
            put(&mut branch_a, tie.branch, tie.current_a(volts));
        }
        let mut terminal_current_a = Vec::with_capacity(self.sources.len());
        for source in &self.sources {
            let current = source.current_a(volts);
            put(&mut branch_a, source.branch, 0.0 - current);
            terminal_current_a.push(current);
        }
        let mut load_power_w = Vec::with_capacity(self.sinks.len());
        for sink in &self.sinks {
            put(&mut branch_a, sink.branch, sink.current_a(volts));
            load_power_w.push(sink.power_w(volts));
        }
        let finite = volts
            .iter()
            .chain(&branch_a)
            .chain(&terminal_current_a)
            .chain(&load_power_w)
            .all(|value| value.is_finite());
        if !finite {
            return Err(SystemsError::Rejected {
                detail: String::from("the network solve did not stay finite"),
            });
        }
        for ((_, state), &current) in network.branches.iter_mut().zip(&branch_a) {
            state.current_a = current;
        }
        Ok(NetworkSolution {
            bus_voltage_v: network
                .buses
                .iter()
                .copied()
                .zip(volts.iter().copied())
                .collect(),
            branch_current_a: network
                .branches
                .iter()
                .map(|(spec, state)| (spec.id, state.current_a))
                .collect(),
            terminal_current_a,
            load_power_w,
            sweeps,
            settled,
        })
    }
}

/// The terminal with its feeder, as a voltage behind the two resistances in series.
/// One that can neither give nor take current is left out of the solve.
fn source_of(
    network: &ElectricalNetwork,
    terminal: &SourceTerminal,
    taken: &mut [bool],
) -> Result<Source, SystemsError> {
    terminal.validate()?;
    let feeder = feeder_of(network, terminal.branch, taken)?;
    let ohm = terminal.resistance_ohm + feeder.ohm;
    if ohm <= 0.0 {
        return Err(SystemsError::InvalidParameter {
            field: "terminal.resistance_ohm",
            value: ohm,
        });
    }
    // A terminal that neither gives nor takes current is as good as off its bus bar.
    let inert = terminal.limit_a <= 0.0 && !terminal.accepts_current;
    Ok(Source {
        branch: feeder.branch,
        node: feeder.node,
        fed: feeder.closed && !inert,
        open_circuit_v: terminal.open_circuit_v,
        siemens: 1.0 / ohm,
        limit_a: terminal.limit_a,
        accepts: terminal.accepts_current,
        mode: SourceMode::Thevenin,
        held_v: 0.0,
        chord_s: 0.0,
    })
}

/// The load with its feeder; refuses a load that names the feeder of another bus bar.
fn sink_of(
    network: &ElectricalNetwork,
    load: &NetworkLoad,
    taken: &mut [bool],
) -> Result<Sink, SystemsError> {
    load.law.validate()?;
    let feeder = feeder_of(network, load.branch, taken)?;
    if network.buses.get(feeder.node) != Some(&load.bus) {
        return Err(SystemsError::InvalidConfig {
            detail: alloc::format!(
                "load on bus {} names feeder {} of another bus",
                load.bus.0,
                load.branch.0
            ),
        });
    }
    Ok(Sink {
        branch: feeder.branch,
        node: feeder.node,
        fed: feeder.closed,
        feeder_ohm: feeder.ohm,
        law: load.law,
        shed: false,
        held_v: 0.0,
        held_a: 0.0,
        slope_s: 0.0,
    })
}

/// Finds the feeder `id` and takes it for one terminal or load; refuses a branch the
/// network does not have, a tie, and a feeder already taken.
fn feeder_of(
    network: &ElectricalNetwork,
    id: BranchId,
    taken: &mut [bool],
) -> Result<Feeder, SystemsError> {
    let branch = network.branch_index(id)?;
    let Some((spec, state)) = network.branches.get(branch) else {
        return Err(super::unknown_branch(id));
    };
    if !spec.is_feeder() {
        return Err(SystemsError::InvalidConfig {
            detail: alloc::format!(
                "branch {} ties two bus bars and carries no terminal or load",
                id.0
            ),
        });
    }
    match taken.get_mut(branch) {
        Some(slot) if !*slot => *slot = true,
        _ => {
            return Err(SystemsError::InvalidConfig {
                detail: alloc::format!("feeder {} carries more than one terminal or load", id.0),
            });
        }
    }
    Ok(Feeder {
        branch,
        node: network.bus_index(spec.from)?,
        ohm: spec.resistance_ohm,
        closed: state.closed,
    })
}

/// Every closed tie, conducting.
fn closed_ties(network: &ElectricalNetwork) -> Result<Vec<Tie>, SystemsError> {
    let mut ties = Vec::new();
    for (branch, (spec, state)) in network.branches.iter().enumerate() {
        if spec.is_feeder() || !state.closed {
            continue;
        }
        ties.push(Tie {
            branch,
            from: network.bus_index(spec.from)?,
            to: network.bus_index(spec.to)?,
            siemens: 1.0 / spec.resistance_ohm,
            one_way: spec.kind == BranchKind::OneWay,
            conducting: true,
        });
    }
    Ok(ties)
}

/// Which nodes a terminal that can give current reaches through `ties`, a one-way
/// link passed from `from` to `to` alone.
fn live_nodes(nodes: usize, sources: &[Source], ties: &[Tie]) -> Vec<bool> {
    let mut live = alloc::vec![false; nodes];
    for source in sources {
        if source.fed && source.open_circuit_v > 0.0 && source.limit_a > 0.0 {
            mark(&mut live, source.node);
        }
    }
    for _ in 0..nodes {
        let mut grew = false;
        for tie in ties {
            let from_live = is_live(&live, tie.from);
            let to_live = is_live(&live, tie.to);
            if from_live && !to_live {
                mark(&mut live, tie.to);
                grew = true;
            } else if to_live && !from_live && !tie.one_way {
                mark(&mut live, tie.from);
                grew = true;
            }
        }
        if !grew {
            break;
        }
    }
    live
}

/// Raises what holds each node to the reference to the best it has through one path
/// of conducting ties.
///
/// `hold_s` comes in as the conductance each node has to the reference by itself. A
/// path of ties to another node's conductance is a part of the network, and a part
/// conducts no better than the whole, so every figure stays a lower bound of the
/// conductance between its node and the reference.
fn spread_hold(ties: &[Tie], hold_s: &mut [f64]) {
    for _ in 0..hold_s.len() {
        let mut grew = false;
        for tie in ties {
            if !tie.conducting {
                continue;
            }
            let from_s = hold_s.get(tie.from).copied().unwrap_or(0.0);
            let to_s = hold_s.get(tie.to).copied().unwrap_or(0.0);
            let through_to_s = in_series(tie.siemens, to_s);
            let through_from_s = in_series(tie.siemens, from_s);
            if through_to_s > from_s {
                put(hold_s, tie.from, through_to_s);
                grew = true;
            }
            if through_from_s > to_s {
                put(hold_s, tie.to, through_from_s);
                grew = true;
            }
        }
        if !grew {
            break;
        }
    }
}

/// Conductance of two conductances in series, S.
fn in_series(first_s: f64, second_s: f64) -> f64 {
    let sum_s = first_s + second_s;
    if sum_s > 0.0 {
        first_s * (second_s / sum_s)
    } else {
        0.0
    }
}

/// Whether `node` is live.
fn is_live(live: &[bool], node: usize) -> bool {
    live.get(node).copied().unwrap_or(false)
}

/// Makes `node` live.
fn mark(live: &mut [bool], node: usize) {
    if let Some(slot) = live.get_mut(node) {
        *slot = true;
    }
}

/// Adds `value` to the entry `index` of `values`.
fn add(values: &mut [f64], index: usize, value: f64) {
    if let Some(slot) = values.get_mut(index) {
        *slot += value;
    }
}

/// Writes `value` to the entry `index` of `values`.
fn put(values: &mut [f64], index: usize, value: f64) {
    if let Some(slot) = values.get_mut(index) {
        *slot = value;
    }
}
