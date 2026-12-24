use alloc::vec::Vec;

/// Share of the conductance written on a bus bar's own diagonal under which its pivot
/// counts as gone.
///
/// Elimination takes from each diagonal what the bus bars before it already carry.
/// What is left is the conductance that holds the bus bar from there on. When it is
/// this small a share of what was written, rounding has eaten it, and no voltage
/// read off it means anything.
const PIVOT_FLOOR: f64 = 1.0e-12;

/// The nodal equations `G·v = i` of one linear solve: a dense matrix of conductances,
/// one row for each bus bar, with the injected currents as its last column.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct NodalSystem {
    size: usize,
    rows: Vec<Vec<f64>>,
    /// Conductance written on each diagonal, S, before any slope was taken off it.
    own: Vec<f64>,
}

impl NodalSystem {
    /// The equations of `size` bus bars with nothing joined and nothing injected.
    pub(super) fn new(size: usize) -> Self {
        let width = size.saturating_add(1);
        Self {
            size,
            rows: (0..size).map(|_| alloc::vec![0.0; width]).collect(),
            own: alloc::vec![0.0; size],
        }
    }

    /// Adds `siemens` to the entry of `row` and `column`.
    fn add(&mut self, row: usize, column: usize, siemens: f64) {
        if column < self.size
            && let Some(slot) = self.rows.get_mut(row).and_then(|r| r.get_mut(column))
        {
            *slot += siemens;
        }
    }

    /// Writes a conductance of `siemens` between `node` and the reference.
    pub(super) fn add_to_reference(&mut self, node: usize, siemens: f64) {
        self.add(node, node, siemens);
        if let Some(slot) = self.own.get_mut(node) {
            *slot += siemens;
        }
    }

    /// Writes a conductance of `siemens` between the nodes `from` and `to`.
    pub(super) fn add_between(&mut self, from: usize, to: usize, siemens: f64) {
        self.add_to_reference(from, siemens);
        self.add_to_reference(to, siemens);
        self.add(from, to, -siemens);
        self.add(to, from, -siemens);
    }

    /// Writes a current out of `node` that falls by `siemens` for each volt the node
    /// rises: the opposite of a conductance to the reference.
    pub(super) fn add_falling(&mut self, node: usize, siemens: f64) {
        self.add(node, node, -siemens);
    }

    /// Adds `ampere` to the current injected into `node`.
    pub(super) fn add_injection(&mut self, node: usize, ampere: f64) {
        let last = self.size;
        if let Some(slot) = self.rows.get_mut(node).and_then(|r| r.get_mut(last)) {
            *slot += ampere;
        }
    }

    /// Solves for the voltages of the bus bars marked in `held`; every other bus bar
    /// keeps the voltage it has in `volts`. `None` when a pivot is gone.
    ///
    /// The rows are eliminated in their own order without pivoting. The matrix of a
    /// network of conductances is symmetric with nothing positive off its diagonal,
    /// and elimination in any order keeps it so; every pivot is then the conductance
    /// left between its bus bar and the reference. A pivot at or under zero tells
    /// that the matrix is not positive definite, which only the falling currents of
    /// constant-power loads can bring about.
    pub(super) fn solve(mut self, held: &[bool], volts: &[f64]) -> Option<Vec<f64>> {
        for (k, _) in held.iter().enumerate().filter(|&(_, &is_held)| is_held) {
            let pivot = self.entry(k, k);
            let floor = PIVOT_FLOOR * self.own.get(k).copied().unwrap_or(0.0);
            if pivot.is_nan() || pivot <= floor {
                return None;
            }
            self.eliminate_below(k);
        }
        let mut solved = volts.to_vec();
        for (k, _) in held
            .iter()
            .enumerate()
            .rev()
            .filter(|&(_, &is_held)| is_held)
        {
            let row = self.rows.get(k)?;
            let known = row
                .iter()
                .zip(solved.iter())
                .skip(k.saturating_add(1))
                .fold(0.0, |sum, (siemens, volt)| sum + siemens * volt);
            let injected = row.get(self.size).copied()?;
            let pivot = row.get(k).copied()?;
            *solved.get_mut(k)? = (injected - known) / pivot;
        }
        Some(solved)
    }

    /// Entry of `row` and `column`, 0.0 outside the matrix.
    fn entry(&self, row: usize, column: usize) -> f64 {
        self.rows
            .get(row)
            .and_then(|r| r.get(column))
            .copied()
            .unwrap_or(0.0)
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
}
