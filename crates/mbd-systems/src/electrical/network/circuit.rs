use alloc::vec::Vec;

use super::device::{Sink, Source, SourceMode, Tie, critical_v, load_band_v};
use super::{BranchId, BranchKind, ElectricalNetwork, NetworkLoad, SourceTerminal};
use crate::error::SystemsError;

/// Steps a descent may take in a network of any size.
///
/// Every step but the last few takes one element over a limit, and an element goes
/// over each of its limits once on the way down, so the steps grow with the number
/// of elements. Random networks of up to 30 elements needed a fifth of them at most.
const STEPS_BASE: usize = 64;

/// Steps a descent may take for each tie, terminal and load of the network.
const STEPS_EACH: usize = 16;

/// Top voltages that a bus bar is sent up or down by in one step at the most.
const FAR_TOPS: f64 = 2.0;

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

/// The network of one solve: every closed tie, every terminal and every load, with
/// the state each is written in.
///
/// Terminals and loads stand in the order of their feeders in the network, so that
/// the order in which the host lists them changes no bit of the result.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Circuit {
    /// Number of bus bars.
    pub(super) nodes: usize,
    /// Which bus bars a terminal that gives current reaches.
    pub(super) live: Vec<bool>,
    /// Highest voltage with no current of the terminals that give current, V. No bus
    /// bar stands above it.
    pub(super) top_v: f64,
    /// The closed ties between live bus bars.
    pub(super) ties: Vec<Tie>,
    /// The terminals.
    pub(super) sources: Vec<Source>,
    /// The loads.
    pub(super) sinks: Vec<Sink>,
    /// Most steps one descent may take.
    pub(super) steps: usize,
}

impl Circuit {
    /// Checks the terminals and loads, finds their feeders and bus bars, and leaves
    /// out all that is open or dead.
    pub(super) fn build(
        network: &ElectricalNetwork,
        terminals: &[SourceTerminal],
        loads: &[NetworkLoad],
    ) -> Result<Self, SystemsError> {
        let nodes = network.buses.len();
        let mut taken = alloc::vec![false; network.branches.len()];
        let mut sources = Vec::with_capacity(terminals.len());
        for (place, terminal) in terminals.iter().enumerate() {
            sources.push(source_of(network, terminal, place, &mut taken)?);
        }
        let mut sinks = Vec::with_capacity(loads.len());
        for (place, load) in loads.iter().enumerate() {
            sinks.push(sink_of(network, load, place, &mut taken)?);
        }
        sources.sort_by_key(|source| source.branch);
        sinks.sort_by_key(|sink| sink.branch);
        let mut ties = closed_ties(network)?;
        let live = live_nodes(nodes, &sources, &ties);
        ties.retain(|tie| is_live(&live, tie.from));
        let mut top_v: f64 = 0.0;
        for source in &mut sources {
            source.fed = source.fed && is_live(&live, source.node);
            if source.fed && source.gives() {
                top_v = top_v.max(source.open_circuit_v);
            }
        }
        for sink in &mut sinks {
            sink.fed = sink.fed && is_live(&live, sink.node);
            // A load that cannot hold with its bus bar at the top holds nowhere.
            sink.on = sink.critical_v <= top_v + load_band_v(sink.critical_v, top_v);
        }
        let elements = ties
            .len()
            .saturating_add(sources.len())
            .saturating_add(sinks.len());
        Ok(Self {
            nodes,
            live,
            top_v,
            ties,
            sources,
            sinks,
            steps: STEPS_BASE.saturating_add(STEPS_EACH.saturating_mul(elements)),
        })
    }

    /// Farther than any limit lies from any voltage a bus bar can have, V.
    pub(super) fn far_v(&self) -> f64 {
        FAR_TOPS * self.top_v
    }

    /// Whether `node` is live.
    pub(super) fn is_live(&self, node: usize) -> bool {
        is_live(&self.live, node)
    }
}

/// The terminal with its feeder, as a voltage behind the two resistances in series.
/// One that can neither give nor take current is left out of the solve.
fn source_of(
    network: &ElectricalNetwork,
    terminal: &SourceTerminal,
    place: usize,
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
        place,
        node: feeder.node,
        fed: feeder.closed && !inert,
        open_circuit_v: terminal.open_circuit_v,
        siemens: 1.0 / ohm,
        limit_a: terminal.limit_a,
        accepts: terminal.accepts_current,
        mode: SourceMode::Thevenin,
    })
}

/// The load with its feeder; refuses a load that names the feeder of another bus bar.
fn sink_of(
    network: &ElectricalNetwork,
    load: &NetworkLoad,
    place: usize,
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
        place,
        node: feeder.node,
        fed: feeder.closed,
        feeder_ohm: feeder.ohm,
        law: load.law,
        on: true,
        critical_v: critical_v(load.law, feeder.ohm),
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
        if source.fed && source.open_circuit_v > 0.0 && source.gives() {
            mark(&mut live, source.node);
        }
    }
    spread(&mut live, ties, |_| true);
    live
}

/// Marks every node that a marked node reaches through those of `ties` that `passes`
/// lets through, a one-way link passed from `from` to `to` alone.
pub(super) fn spread(marked: &mut [bool], ties: &[Tie], passes: impl Fn(&Tie) -> bool) {
    for _ in 0..marked.len() {
        let mut grew = false;
        for tie in ties.iter().filter(|tie| passes(tie)) {
            let from_marked = is_live(marked, tie.from);
            let to_marked = is_live(marked, tie.to);
            if from_marked && !to_marked {
                mark(marked, tie.to);
                grew = true;
            } else if to_marked && !from_marked && !tie.one_way {
                mark(marked, tie.from);
                grew = true;
            }
        }
        if !grew {
            break;
        }
    }
}

/// Whether `node` is marked in `marks`.
pub(super) fn is_live(marks: &[bool], node: usize) -> bool {
    marks.get(node).copied().unwrap_or(false)
}

/// Marks `node` in `marks`.
pub(super) fn mark(marks: &mut [bool], node: usize) {
    if let Some(slot) = marks.get_mut(node) {
        *slot = true;
    }
}
