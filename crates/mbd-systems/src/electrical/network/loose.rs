use alloc::vec::Vec;

use super::circuit::{Circuit, is_live, mark, spread};
use super::device::{SourceMode, Tie, band, volt};

/// Share of the currents fixed on a group of bus bars under which what they leave
/// over counts as nothing.
const NET_FLOOR: f64 = 1.0e-12;

/// Top voltages by which a group of bus bars that nothing holds is sent up or down
/// in one step: farther than any limit lies.
const FAR_TOPS: f64 = 2.0;

impl Circuit {
    /// Blocks every one-way link that leads away from bus bars with nothing on them
    /// and still stands without current; true when it blocked one.
    ///
    /// A bus bar is firm when a terminal that holds or drives it or a load that
    /// draws hangs on it, or when a firm bus bar reaches it through ties that pass.
    /// The others float. A one-way link out of them has no current to carry, and
    /// while it counts as conducting it would hold them up at the voltage of its far
    /// end. Blocked, it lets them come down to whatever feeds them.
    pub(super) fn release_floating(&mut self, volts: &[f64]) -> bool {
        let mut firm = alloc::vec![false; self.nodes];
        for source in self.sources.iter().filter(|source| source.fed) {
            let grips = match source.mode {
                SourceMode::Thevenin => true,
                SourceMode::Limited => source.gives(),
                SourceMode::Blocked => false,
            };
            if grips {
                mark(&mut firm, source.node);
            }
        }
        for sink in self.sinks.iter().filter(|sink| sink.draws()) {
            mark(&mut firm, sink.node);
        }
        spread(&mut firm, &self.ties, Tie::passes);
        let mut changed = false;
        for tie in &mut self.ties {
            let leads_away = tie.one_way
                && tie.conducting
                && !is_live(&firm, tie.from)
                && is_live(&firm, tie.to);
            let from_v = volt(volts, tie.from);
            let to_v = volt(volts, tie.to);
            if leads_away && from_v - to_v <= band(from_v, to_v) {
                tie.conducting = false;
                changed = true;
            }
        }
        changed
    }

    /// The group of every bus bar, named by the highest bus bar it is joined to
    /// through ties that pass, and whether something holds that group to the
    /// reference: a terminal as a voltage behind a resistance, or a resistance.
    pub(super) fn groups(&self) -> (Vec<usize>, Vec<bool>) {
        let mut group: Vec<usize> = (0..self.nodes).collect();
        for _ in 0..self.nodes {
            let mut changed = false;
            for tie in self.ties.iter().filter(|tie| tie.passes()) {
                let from = place(&group, tie.from);
                let to = place(&group, tie.to);
                let high = from.max(to);
                if from != to {
                    put(&mut group, tie.from, high);
                    put(&mut group, tie.to, high);
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        let mut holds = alloc::vec![false; self.nodes];
        for source in self.sources.iter().filter(|source| source.fed) {
            if source.mode == SourceMode::Thevenin {
                mark(&mut holds, place(&group, source.node));
            }
        }
        for sink in self.sinks.iter().filter(|sink| sink.draws()) {
            if sink.is_resistance() {
                mark(&mut holds, place(&group, sink.node));
            }
        }
        let held = group.iter().map(|&name| is_live(&holds, name)).collect();
        (group, held)
    }

    /// The step of the bus bars that nothing holds, or `None` when none of them
    /// moves.
    ///
    /// Nothing ties the voltage of such a group to its currents: they are fixed.
    /// With nothing left over between what its terminals at their limit give and
    /// what its loads take, the group leaks down towards zero until a link into it
    /// conducts. With current left over it rises, and with current missing it falls,
    /// until an element on it reaches a limit. Groups that leak go first.
    pub(super) fn loose_step(
        &self,
        volts: &[f64],
        group: &[usize],
        held: &[bool],
    ) -> Option<Vec<f64>> {
        let mut left_a = alloc::vec![0.0; self.nodes];
        let mut size_a = alloc::vec![0.0; self.nodes];
        for source in self.sources.iter().filter(|source| source.fed) {
            if source.mode == SourceMode::Limited {
                let name = place(group, source.node);
                add(&mut left_a, name, source.limit_a);
                add(&mut size_a, name, source.limit_a);
            }
        }
        for sink in self.sinks.iter().filter(|sink| !sink.is_resistance()) {
            let current = sink.current_a(volts);
            let name = place(group, sink.node);
            add(&mut left_a, name, -current);
            add(&mut size_a, name, current);
        }
        let far_v = FAR_TOPS * self.top_v;
        let mut leak = alloc::vec![0.0; self.nodes];
        let mut drift = alloc::vec![0.0; self.nodes];
        let mut leaks = false;
        let mut drifts = false;
        for (node, _) in held.iter().enumerate().filter(|&(_, &is_held)| !is_held) {
            let name = place(group, node);
            let left = volt(&left_a, name);
            if left.abs() <= NET_FLOOR * volt(&size_a, name) {
                let bus_v = volt(volts, node);
                if bus_v > 0.0 {
                    put(&mut leak, node, -bus_v);
                    leaks = true;
                }
            } else {
                put(&mut drift, node, if left > 0.0 { far_v } else { -far_v });
                drifts = true;
            }
        }
        if leaks {
            Some(leak)
        } else if drifts {
            Some(drift)
        } else {
            None
        }
    }
}

/// Entry `index` of `names`, or `index` itself outside them.
fn place(names: &[usize], index: usize) -> usize {
    names.get(index).copied().unwrap_or(index)
}

/// Adds `value` to the entry `index` of `values`.
fn add(values: &mut [f64], index: usize, value: f64) {
    if let Some(slot) = values.get_mut(index) {
        *slot += value;
    }
}

/// Writes `value` to the entry `index` of `values`.
fn put<T>(values: &mut [T], index: usize, value: T) {
    if let Some(slot) = values.get_mut(index) {
        *slot = value;
    }
}
