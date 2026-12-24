use alloc::vec::Vec;

/// The voltages of the bus bars, each kept as a number and what the number rounds off.
///
/// Two bus bars joined by a closed contactor stand microvolts apart, and what a load of
/// a milliampere loses in the contactor is less than the last digit of a voltage. The
/// current between them, and with it whether a one-way link conducts, is a difference
/// of the two voltages, so both keep the digits that a single number would lose.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Volts {
    /// The voltage of each bus bar as one number, V.
    high: Vec<f64>,
    /// What is missing in it, V: less than its last digit.
    low: Vec<f64>,
}

impl Volts {
    /// The voltages `high`, exactly.
    pub(super) fn new(high: Vec<f64>) -> Self {
        let low = alloc::vec![0.0; high.len()];
        Self { high, low }
    }

    /// The voltages, each as one number.
    pub(super) fn rounded(&self) -> &[f64] {
        &self.high
    }

    /// Voltage of `node`, 0.0 for a node the network does not have.
    pub(super) fn at(&self, node: usize) -> f64 {
        entry(&self.high, node)
    }

    /// How far `from` stands above `to`, V.
    pub(super) fn across(&self, from: usize, to: usize) -> f64 {
        (entry(&self.high, from) - entry(&self.high, to))
            + (entry(&self.low, from) - entry(&self.low, to))
    }

    /// How far `node` stands under the voltage `level_v`, V.
    pub(super) fn under(&self, level_v: f64, node: usize) -> f64 {
        (level_v - entry(&self.high, node)) - entry(&self.low, node)
    }

    /// Moves every voltage by the share `share` of its change in `step` and returns
    /// the largest change, V.
    pub(super) fn move_by(&mut self, step: &[f64], share: f64) -> f64 {
        let mut most_v: f64 = 0.0;
        for ((high, low), change) in self.high.iter_mut().zip(&mut self.low).zip(step) {
            let change = share * change;
            most_v = most_v.max(change.abs());
            // The sum and what its rounding took from it, then both put together again.
            let sum = *high + change;
            let taken = sum - *high;
            let rest = (*high - (sum - taken)) + (change - taken) + *low;
            *high = sum + rest;
            *low = rest - (*high - sum);
        }
        most_v
    }

    /// Puts `node` at 0 V.
    pub(super) fn ground(&mut self, node: usize) {
        for values in [&mut self.high, &mut self.low] {
            if let Some(slot) = values.get_mut(node) {
                *slot = 0.0;
            }
        }
    }
}

/// Entry `index` of `values`, 0.0 outside them.
pub(super) fn entry(values: &[f64], index: usize) -> f64 {
    values.get(index).copied().unwrap_or(0.0)
}

/// Adds `value` to the entry `index` of `values`.
pub(super) fn add(values: &mut [f64], index: usize, value: f64) {
    if let Some(slot) = values.get_mut(index) {
        *slot += value;
    }
}
