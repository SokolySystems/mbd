use alloc::vec::Vec;

/// Share of the conductance a bus bar had on its own diagonal under which its pivot
/// counts as gone.
///
/// Rounding leaves about `1e-16` of the conductances of a group of bus bars that
/// nothing holds to the reference on the last pivot of that group; a pivot that means
/// something stands far above this floor.
const PIVOT_FLOOR: f64 = 1.0e-12;

/// The nodal equations `G·v = i` of one sweep: a dense matrix of conductances, one row
/// for each bus bar, with the injected currents as its last column.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct NodalSystem {
    size: usize,
    rows: Vec<Vec<f64>>,
}

impl NodalSystem {
    /// The equations of `size` bus bars with nothing joined and nothing injected.
    pub(super) fn new(size: usize) -> Self {
        let width = size.saturating_add(1);
        Self {
            size,
            rows: (0..size).map(|_| alloc::vec![0.0; width]).collect(),
        }
    }

    /// Adds `siemens` to the entry of `row` and `column`.
    pub(super) fn add_conductance(&mut self, row: usize, column: usize, siemens: f64) {
        if column < self.size
            && let Some(slot) = self.rows.get_mut(row).and_then(|r| r.get_mut(column))
        {
            *slot += siemens;
        }
    }

    /// Adds `ampere` to the current injected into `node`.
    pub(super) fn add_injection(&mut self, node: usize, ampere: f64) {
        let last = self.size;
        if let Some(slot) = self.rows.get_mut(node).and_then(|r| r.get_mut(last)) {
            *slot += ampere;
        }
    }

    /// Conductance written on the diagonal of `node` so far, S.
    pub(super) fn diagonal(&self, node: usize) -> f64 {
        self.entry(node, node)
    }

    /// Solves for the voltages by Gaussian elimination with partial pivoting.
    ///
    /// A bus bar whose pivot is gone, because nothing holds it to the reference, reads
    /// 0 V. The work is fixed by the size, and no voltage comes from a division by
    /// zero.
    pub(super) fn solve(mut self) -> Vec<f64> {
        let size = self.size;
        let mut own: Vec<f64> = (0..size).map(|k| self.entry(k, k).abs()).collect();
        for k in 0..size {
            let mut best = k;
            let mut best_size = self.entry(k, k).abs();
            for row in k.saturating_add(1)..size {
                let candidate = self.entry(row, k).abs();
                if candidate > best_size {
                    best = row;
                    best_size = candidate;
                }
            }
            if best != k {
                self.rows.swap(k, best);
                own.swap(k, best);
            }
            let floor = PIVOT_FLOOR * own.get(k).copied().unwrap_or(0.0);
            if best_size.is_nan() || best_size <= floor {
                self.pin_to_zero(k);
            }
            self.eliminate_below(k);
        }
        self.back_substitute()
    }

    /// Entry of `row` and `column`, 0.0 outside the matrix.
    fn entry(&self, row: usize, column: usize) -> f64 {
        self.rows
            .get(row)
            .and_then(|r| r.get(column))
            .copied()
            .unwrap_or(0.0)
    }

    /// Replaces the equation in row `node` by `v = 0`.
    fn pin_to_zero(&mut self, node: usize) {
        if let Some(row) = self.rows.get_mut(node) {
            for (column, slot) in row.iter_mut().enumerate() {
                *slot = if column == node { 1.0 } else { 0.0 };
            }
        }
    }

    /// Clears column `k` in the rows below row `k`.
    fn eliminate_below(&mut self, k: usize) {
        let cut = k.saturating_add(1).min(self.rows.len());
        let (upper, lower) = self.rows.split_at_mut(cut);
        let Some(pivot_row) = upper.last() else {
            return;
        };
        let pivot = pivot_row.get(k).copied().unwrap_or(0.0);
        if pivot == 0.0 {
            return;
        }
        for row in lower.iter_mut() {
            let lead = row.get(k).copied().unwrap_or(0.0);
            if lead == 0.0 {
                continue;
            }
            let factor = lead / pivot;
            for (slot, &above) in row.iter_mut().zip(pivot_row.iter()).skip(k) {
                *slot -= factor * above;
            }
        }
    }

    /// Reads the voltages off the eliminated rows, last bus bar first.
    fn back_substitute(&self) -> Vec<f64> {
        let size = self.size;
        let mut volts = alloc::vec![0.0; size];
        for k in (0..size).rev() {
            let Some(row) = self.rows.get(k) else {
                continue;
            };
            let known = row
                .iter()
                .zip(volts.iter())
                .skip(k.saturating_add(1))
                .fold(0.0, |sum, (siemens, volt)| sum + siemens * volt);
            let injected = row.get(size).copied().unwrap_or(0.0);
            let pivot = row.get(k).copied().unwrap_or(0.0);
            if pivot != 0.0
                && let Some(slot) = volts.get_mut(k)
            {
                *slot = (injected - known) / pivot;
            }
        }
        volts
    }
}
