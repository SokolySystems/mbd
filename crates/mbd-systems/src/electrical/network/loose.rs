use alloc::vec::Vec;

use super::circuit::{Circuit, is_live, mark, spread};
use super::device::{SourceMode, Tie};
use super::volts::{Volts, add, entry};

/// Share of the currents fixed on a group of bus bars under which what they leave
/// over counts as nothing.
const NET_FLOOR: f64 = 1.0e-12;

impl Circuit {
    /// Lets go of bus bars on which nothing gives current: blocks every one-way link
    /// that leads away from them and takes the terminals there that can only take
    /// current out of the equations; true when it changed one. The voltages are those
    /// at which the present states have come to rest.
    ///
    /// A bus bar is fed when a terminal on it gives current or when a fed bus bar
    /// reaches it through ties that pass. All the others can only take, and all that
    /// joins them to the fed ones are one-way links leading away from them: by
    /// Kirchhoff's law these can carry nothing but what is taken, backwards. That
    /// holds however little it is, and it needs no comparison of voltages. While such
    /// a link counts as conducting it holds its bus bars up at the voltage of its far
    /// end. Blocked, it lets them come down to whatever feeds them. In the same way a
    /// terminal that can only take, such as a motor that turns, has nothing to take
    /// there but what rounding left, and would hold them up at its own voltage.
    ///
    /// A terminal that accepts no current and is not blocked gives, if only nothing.
    /// One that accepts current takes when its bus bar stands above it. Where no
    /// terminal joined to it gives, there is nothing to take: it stands at its own
    /// voltage but for rounding, and holds its bus bar there like one that gives.
    pub(super) fn release_unfed(&mut self, volts: &Volts) -> bool {
        let (group, _) = self.groups();
        let mut given = alloc::vec![false; self.nodes];
        let mut fed = alloc::vec![false; self.nodes];
        let giving = || self.sources.iter().filter(|source| source.may_give());
        for source in giving().filter(|source| source.is_above(volts)) {
            mark(&mut given, place(&group, source.node));
        }
        for source in giving() {
            let is_idle = !is_live(&given, place(&group, source.node));
            if source.is_above(volts) || !source.accepts || is_idle {
                mark(&mut fed, source.node);
            }
        }
        spread(&mut fed, &self.ties, Tie::passes);
        let mut changed = false;
        for tie in self.ties.iter_mut().filter(|tie| tie.one_way) {
            if tie.conducting && !is_live(&fed, tie.from) && is_live(&fed, tie.to) {
                tie.conducting = false;
                changed = true;
            }
        }
        let taking = self.sources.iter_mut().filter(|source| source.only_takes());
        for source in taking.filter(|source| !is_live(&fed, source.node)) {
            source.mode = SourceMode::Limited;
            changed = true;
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
        volts: &Volts,
        group: &[usize],
        held: &[bool],
    ) -> Option<Loose> {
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
        let far_v = self.far_v();
        let mut leak = alloc::vec![0.0; self.nodes];
        let mut drift = alloc::vec![0.0; self.nodes];
        let mut leaks = false;
        let mut drifts = false;
        for (node, _) in held.iter().enumerate().filter(|&(_, &is_held)| !is_held) {
            let name = place(group, node);
            let left = entry(&left_a, name);
            if left.abs() <= NET_FLOOR * entry(&size_a, name) {
                let bus_v = volts.at(node);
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
            Some(Loose::Leak(leak))
        } else {
            drifts.then_some(Loose::Drift(drift))
        }
    }
}

/// A step of the bus bars that nothing holds.
pub(super) enum Loose {
    /// Down to zero, with nothing left over on them.
    Leak(Vec<f64>),
    /// Far up or down with the current left over on them.
    Drift(Vec<f64>),
}

/// Entry `index` of `names`, or `index` itself outside them.
fn place(names: &[usize], index: usize) -> usize {
    names.get(index).copied().unwrap_or(index)
}

/// Writes `value` to the entry `index` of `values`.
fn put<T>(values: &mut [T], index: usize, value: T) {
    if let Some(slot) = values.get_mut(index) {
        *slot = value;
    }
}
