use alloc::vec::Vec;

/// Share of the currents that make up a sum within which the sum is rounding.
const ROUNDING: f64 = 1.0e-14;

/// The nodal equations of one linear solve, kept as the network they stand for: the
/// conductance between every two bus bars, the one from each to the reference, and
/// the current injected into each.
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
    /// Current injected into each bus bar, A.
    injected: Vec<f64>,
}

impl NodalSystem {
    /// The equations of `size` bus bars with nothing joined and nothing injected.
    pub(super) fn new(size: usize) -> Self {
        Self {
            between: (0..size).map(|_| alloc::vec![0.0; size]).collect(),
            ground: alloc::vec![0.0; size],
            injected: alloc::vec![0.0; size],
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

    /// Writes a current out of `node` that falls by `siemens` for each volt the node
    /// rises: the opposite of a conductance to the reference.
    pub(super) fn add_falling(&mut self, node: usize, siemens: f64) {
        add(&mut self.ground, node, -siemens);
    }

    /// Adds `ampere` to the current injected into `node`.
    pub(super) fn add_injection(&mut self, node: usize, ampere: f64) {
        add(&mut self.injected, node, ampere);
    }

    /// Solves for the voltages of the bus bars marked in `held`; every other bus bar
    /// keeps the voltage it has in `volts` and is joined to none of them. `None` when
    /// a pivot is gone.
    ///
    /// This is Gaussian elimination in the order of the bus bars, done on the
    /// network: a bus bar is taken out, and what it joined is joined directly, by
    /// conductances that carry the same currents. Conductances are only ever added,
    /// so none is lost beside a larger one. The pivot of a bus bar is all that is
    /// left on it when its turn comes. One at or under zero tells that the matrix is
    /// not positive definite, which only the falling currents of constant-power loads
    /// can bring about; one that is no number, that the conductances are out of the
    /// range of the arithmetic.
    pub(super) fn solve(mut self, held: &[bool], volts: &[f64]) -> Option<Vec<f64>> {
        let mut pivots = alloc::vec![0.0; held.len()];
        for (k, _) in held.iter().enumerate().filter(|&(_, &is_held)| is_held) {
            let onward: f64 = self.onward(k).map(|(_, siemens)| siemens).sum();
            let pivot = entry(&self.ground, k) + onward;
            if !pivot.is_finite() || pivot <= 0.0 {
                return None;
            }
            if let Some(slot) = pivots.get_mut(k) {
                *slot = pivot;
            }
            self.take_out(k, pivot);
        }
        let mut solved = volts.to_vec();
        for (k, &pivot) in pivots.iter().enumerate().rev() {
            // A bus bar that is not held has no pivot.
            if pivot > 0.0 {
                let through = self.onward(k);
                let fed = through.fold(entry(&self.injected, k), |sum, (j, siemens)| {
                    sum + siemens * entry(&solved, j)
                });
                *solved.get_mut(k)? = fed / pivot;
            }
        }
        Some(solved)
    }

    /// Current missing at each bus bar at the voltages `volts`, A: what leaves it less
    /// what comes. A figure within the rounding of the currents it is made of is
    /// nothing.
    pub(super) fn missing_a(&self, volts: &[f64]) -> Vec<f64> {
        let ground = self.ground.iter().zip(&self.injected);
        let rows = ground.zip(&self.between).zip(volts);
        rows.map(|(((&ground, &injected), row), &bus_v)| {
            let mut missing = ground * bus_v - injected;
            let mut size = (ground * bus_v).abs() + injected.abs();
            for (&siemens, &other_v) in row.iter().zip(volts) {
                missing += siemens * (bus_v - other_v);
                size += siemens * (bus_v.abs() + other_v.abs());
            }
            if missing.abs() <= ROUNDING * size {
                0.0
            } else {
                missing
            }
        })
        .collect()
    }

    /// The bus bars after `k` in the order and the conductance from `k` to each.
    fn onward(&self, k: usize) -> impl Iterator<Item = (usize, f64)> {
        let row = self.between.get(k).into_iter().flatten().copied();
        row.enumerate().skip(k.saturating_add(1))
    }

    /// Takes the bus bar `k` with the pivot `pivot` out of the network: each bus bar
    /// after it gets its share of what stood on `k`.
    fn take_out(&mut self, k: usize, pivot: f64) {
        let joined: Vec<(usize, f64)> = self
            .onward(k)
            .filter(|&(_, siemens)| siemens > 0.0)
            .collect();
        let ground = entry(&self.ground, k);
        let injected = entry(&self.injected, k);
        for &(i, siemens) in &joined {
            let share = siemens / pivot;
            add(&mut self.ground, i, share * ground);
            add(&mut self.injected, i, share * injected);
            if let Some(row) = self.between.get_mut(i) {
                for &(j, other) in joined.iter().filter(|&&(j, _)| j != i) {
                    add(row, j, share * other);
                }
            }
        }
    }
}

/// Entry `index` of `values`, 0.0 outside them.
fn entry(values: &[f64], index: usize) -> f64 {
    values.get(index).copied().unwrap_or(0.0)
}

/// Adds `value` to the entry `index` of `values`.
fn add(values: &mut [f64], index: usize, value: f64) {
    if let Some(slot) = values.get_mut(index) {
        *slot += value;
    }
}
