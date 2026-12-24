use alloc::vec::Vec;

use super::volts::{add, entry};

/// The conductances of one linear solve, kept as the network they stand for: the one
/// between every two bus bars and the one from each to the reference.
///
/// The diagonal of the usual matrix is the sum of the conductances of its bus bar.
/// It is never written: a small conductance to the reference would be rounded away
/// beside the large one of a closed contactor.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct NodalSystem {
    /// Conductance between two bus bars, S; the same both ways, 0.0 from one to
    /// itself.
    between: Vec<Vec<f64>>,
    /// Conductance of each bus bar to the reference less the slopes of the falling
    /// currents on it, S.
    ground: Vec<f64>,
}

impl NodalSystem {
    /// The conductances of `size` bus bars with nothing joined.
    pub(super) fn new(size: usize) -> Self {
        Self {
            between: (0..size).map(|_| alloc::vec![0.0; size]).collect(),
            ground: alloc::vec![0.0; size],
        }
    }

    /// Writes a conductance of `siemens` between `node` and the reference.
    pub(super) fn add_to_reference(&mut self, node: usize, siemens: f64) {
        add(&mut self.ground, node, siemens);
    }

    /// Writes a conductance of `siemens` between the nodes `from` and `to`.
    pub(super) fn add_between(&mut self, from: usize, to: usize, siemens: f64) {
        for (row, column) in [(from, to), (to, from)] {
            if let Some(row) = self.between.get_mut(row) {
                add(row, column, siemens);
            }
        }
    }

    /// Takes the bus bars marked in `held` out of the network one after another, every
    /// other bus bar being joined to none of them. `None` when a pivot is gone.
    ///
    /// This is Gaussian elimination in the order of the bus bars, done on the
    /// network: a bus bar is taken out, and what it joined is joined directly, by
    /// conductances that carry the same currents. Conductances are only ever added,
    /// so none is lost beside a larger one. The pivot of a bus bar is all that is
    /// left on it when its turn comes. One at or under zero tells that the matrix is
    /// not positive definite, which only the falling currents of constant-power loads
    /// can bring about; one that is no number, that the conductances are out of the
    /// range of the arithmetic.
    pub(super) fn eliminate(mut self, held: &[bool]) -> Option<Eliminated> {
        let mut pivots = alloc::vec![0.0; held.len()];
        for (k, _) in held.iter().enumerate().filter(|&(_, &is_held)| is_held) {
            let onward: f64 = onward(&self.between, k).map(|(_, siemens)| siemens).sum();
            let pivot = entry(&self.ground, k) + onward;
            if !pivot.is_finite() || pivot <= 0.0 {
                return None;
            }
            if let Some(slot) = pivots.get_mut(k) {
                *slot = pivot;
            }
            self.take_out(k, pivot);
        }
        Some(Eliminated {
            between: self.between,
            pivots,
        })
    }

    /// Takes the bus bar `k` with the pivot `pivot` out of the network: each bus bar
    /// after it gets its share of what stood on `k`.
    fn take_out(&mut self, k: usize, pivot: f64) {
        let joined: Vec<(usize, f64)> = onward(&self.between, k)
            .filter(|&(_, siemens)| siemens > 0.0)
            .collect();
        let ground = entry(&self.ground, k);
        for &(i, siemens) in &joined {
            let share = siemens / pivot;
            add(&mut self.ground, i, share * ground);
            if let Some(row) = self.between.get_mut(i) {
                for &(j, other) in joined.iter().filter(|&&(j, _)| j != i) {
                    add(row, j, share * other);
                }
            }
        }
    }
}

/// A network with every bus bar taken out, ready to be solved for any currents.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Eliminated {
    /// From each bus bar to those after it, the conductance that joined them when it
    /// was taken out, S.
    between: Vec<Vec<f64>>,
    /// All that was left on each bus bar when it was taken out, S; 0.0 for one that
    /// is not held.
    pivots: Vec<f64>,
}

impl Eliminated {
    /// How far every bus bar has to fall for the currents `missing_a` that are missing
    /// on them, V; 0.0 for a bus bar that is not held.
    pub(super) fn fall_v(&self, missing_a: &[f64]) -> Vec<f64> {
        let mut missing_a = missing_a.to_vec();
        for (k, &pivot) in self.pivots.iter().enumerate() {
            if pivot > 0.0 {
                let share = entry(&missing_a, k) / pivot;
                for (i, siemens) in onward(&self.between, k) {
                    add(&mut missing_a, i, siemens * share);
                }
            }
        }
        let mut fall_v = alloc::vec![0.0; self.pivots.len()];
        for (k, &pivot) in self.pivots.iter().enumerate().rev() {
            if pivot > 0.0 {
                let through = onward(&self.between, k);
                let all = through.fold(entry(&missing_a, k), |sum, (j, siemens)| {
                    sum + siemens * entry(&fall_v, j)
                });
                add(&mut fall_v, k, all / pivot);
            }
        }
        fall_v
    }
}

/// The bus bars after `k` in the order and the conductance from `k` to each.
fn onward(between: &[Vec<f64>], k: usize) -> impl Iterator<Item = (usize, f64)> {
    let row = between.get(k).into_iter().flatten().copied();
    row.enumerate().skip(k.saturating_add(1))
}
