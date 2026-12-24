use super::LoadLaw;

/// Share of the two figures compared inside which an element keeps the state it has,
/// so that rounding at a limit cannot switch it to and fro.
const BAND: f64 = 1.0e-12;

/// Bands above its own voltage at which a terminal that only takes current grips
/// again. It lets go one band above, where it still takes next to nothing, so the two
/// stand two bands apart.
const GRIP_BANDS: f64 = 3.0;

/// Width of the band about a limit between the figures `first` and `second`.
pub(super) fn band(first: f64, second: f64) -> f64 {
    BAND * (first.abs() + second.abs())
}

/// Voltage of `node`, 0.0 for a node the network does not have.
pub(super) fn volt(volts: &[f64], node: usize) -> f64 {
    volts.get(node).copied().unwrap_or(0.0)
}

/// Share of a step at which a figure reaches its limit, when it stands `gap` from the
/// limit and closes on it by `rate` over the whole step; `None` when it does not
/// reach it within the step.
fn reach(gap: f64, rate: f64) -> Option<f64> {
    if rate > 0.0 {
        let at = gap / rate;
        (at <= 1.0).then_some(at.max(0.0))
    } else {
        None
    }
}

/// A closed tie between two live bus bars.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Tie {
    /// Place of its branch in the network.
    pub(super) branch: usize,
    /// Node current comes from when it is positive.
    pub(super) from: usize,
    /// Node current goes to when it is positive.
    pub(super) to: usize,
    /// Conductance of the closed tie, S.
    pub(super) siemens: f64,
    /// Whether it passes current from `from` to `to` alone.
    pub(super) one_way: bool,
    /// Whether a one-way link is written as conducting.
    pub(super) conducting: bool,
}

impl Tie {
    /// Whether the tie is written into the equations.
    pub(super) fn passes(&self) -> bool {
        !self.one_way || self.conducting
    }

    /// Current from `from` to `to` at the voltages `volts`, A: Ohm's law, and for a
    /// one-way link nothing backwards.
    pub(super) fn current_a(&self, volts: &[f64]) -> f64 {
        let current = self.siemens * (volt(volts, self.from) - volt(volts, self.to));
        if self.one_way {
            current.max(0.0)
        } else {
            current
        }
    }

    /// Share of the step `step` from `volts` at which a one-way link reaches the end
    /// of its state: a conducting one no current, a blocked one a `from` above its
    /// `to`.
    pub(super) fn crossing(&self, volts: &[f64], step: &[f64]) -> Option<f64> {
        if !self.one_way {
            return None;
        }
        let from_v = volt(volts, self.from);
        let to_v = volt(volts, self.to);
        let across_v = from_v - to_v;
        let rise_v = volt(step, self.from) - volt(step, self.to);
        let band_v = band(from_v, to_v);
        if self.conducting {
            reach(across_v + band_v, -rise_v)
        } else {
            reach(band_v - across_v, rise_v)
        }
    }
}

/// How a terminal is written into the equations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum SourceMode {
    /// Its voltage behind its resistance.
    Thevenin,
    /// A source of its limit current.
    Limited,
    /// Nothing: it does not accept current and its bus bar stands above it.
    Blocked,
}

/// A terminal with its feeder, as the solve sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Source {
    /// Place of its feeder in the network.
    pub(super) branch: usize,
    /// Place of the terminal among the terminals given.
    pub(super) place: usize,
    /// Node of its bus bar.
    pub(super) node: usize,
    /// Whether its feeder is closed and its bus bar live.
    pub(super) fed: bool,
    /// Voltage with no current, V.
    pub(super) open_circuit_v: f64,
    /// Conductance of the terminal and its feeder in series, S.
    pub(super) siemens: f64,
    /// Most current it gives, A.
    pub(super) limit_a: f64,
    /// Whether current may enter it.
    pub(super) accepts: bool,
    /// How it is written now.
    pub(super) mode: SourceMode,
}

impl Source {
    /// Bus-bar voltage at which it gives just its limit, V; no voltage is that low
    /// for a terminal without limit.
    fn knee_v(&self) -> f64 {
        if self.limit_a.is_finite() {
            self.open_circuit_v - self.limit_a / self.siemens
        } else {
            f64::NEG_INFINITY
        }
    }

    /// Whether it can give current at all.
    pub(super) fn gives(&self) -> bool {
        self.limit_a > 0.0
    }

    /// Puts it in the state it has with its bus bar at `top_v`.
    pub(super) fn start(&mut self, top_v: f64) {
        let band_v = band(self.open_circuit_v, top_v);
        self.mode = if !self.accepts && top_v > self.open_circuit_v + band_v {
            SourceMode::Blocked
        } else if top_v < self.knee_v() - band_v {
            SourceMode::Limited
        } else {
            SourceMode::Thevenin
        };
    }

    /// Current it gives its bus bar at the voltages `volts`, A: its voltage behind
    /// its resistance, no more than its limit, and nothing inwards unless it accepts
    /// current.
    pub(super) fn current_a(&self, volts: &[f64]) -> f64 {
        if !self.fed {
            return 0.0;
        }
        let current = self.siemens * (self.open_circuit_v - volt(volts, self.node));
        let current = current.min(self.limit_a);
        if self.accepts {
            current
        } else {
            current.max(0.0)
        }
    }

    /// Share of the step `step` from `volts` at which it reaches the end of its
    /// state.
    pub(super) fn crossing(&self, volts: &[f64], step: &[f64]) -> Option<f64> {
        if !self.fed {
            return None;
        }
        let bus_v = volt(volts, self.node);
        let rise_v = volt(step, self.node);
        let band_v = band(self.open_circuit_v, bus_v);
        let knee_v = self.knee_v();
        match self.mode {
            SourceMode::Blocked => reach(bus_v - self.open_circuit_v + band_v, -rise_v),
            SourceMode::Thevenin if rise_v > 0.0 => {
                if self.accepts {
                    None
                } else {
                    reach(self.open_circuit_v + band_v - bus_v, rise_v)
                }
            }
            SourceMode::Thevenin => {
                // One that gives nothing lets go as soon as it takes nothing.
                let edge_v = if self.gives() {
                    knee_v - band_v
                } else {
                    knee_v + band_v
                };
                reach(bus_v - edge_v, -rise_v)
            }
            SourceMode::Limited => {
                let edge_v = if self.gives() {
                    knee_v + band_v
                } else {
                    knee_v + GRIP_BANDS * band_v
                };
                reach(edge_v - bus_v, rise_v)
            }
        }
    }

    /// Takes it over the limit it reached while its bus bar moved by `rise_v`.
    pub(super) fn switch(&mut self, rise_v: f64) {
        self.mode = match self.mode {
            SourceMode::Blocked | SourceMode::Limited => SourceMode::Thevenin,
            SourceMode::Thevenin if rise_v < 0.0 => SourceMode::Limited,
            SourceMode::Thevenin => SourceMode::Blocked,
        };
    }
}

/// A load with its feeder, as the solve sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Sink {
    /// Place of its feeder in the network.
    pub(super) branch: usize,
    /// Place of the load among the loads given.
    pub(super) place: usize,
    /// Node of its bus bar.
    pub(super) node: usize,
    /// Whether its feeder is closed and its bus bar live.
    pub(super) fed: bool,
    /// Resistance of its feeder, ohm.
    pub(super) feeder_ohm: f64,
    /// How it draws.
    pub(super) law: LoadLaw,
    /// Whether it is taken as drawing; a load that cannot hold is not.
    pub(super) on: bool,
    /// Least voltage of its bus bar at which it holds, V.
    pub(super) critical_v: f64,
}

impl Sink {
    /// Whether it takes current.
    pub(super) fn draws(&self) -> bool {
        self.fed && self.on
    }

    /// Whether it is a resistance, which holds at every voltage.
    pub(super) fn is_resistance(&self) -> bool {
        matches!(self.law, LoadLaw::Resistance { .. })
    }

    /// Current it takes from its bus bar at the voltages `volts`, A.
    pub(super) fn current_a(&self, volts: &[f64]) -> f64 {
        if !self.draws() {
            return 0.0;
        }
        let bus_v = volt(volts, self.node);
        match self.law {
            LoadLaw::Resistance { ohm } => bus_v / (ohm + self.feeder_ohm),
            LoadLaw::Current { ampere, .. } => ampere,
            LoadLaw::Power { watt, .. } => power_point(watt, self.feeder_ohm, bus_v).0,
        }
    }

    /// Power it takes at its own end of its feeder, W.
    pub(super) fn power_w(&self, volts: &[f64]) -> f64 {
        let current = self.current_a(volts);
        (volt(volts, self.node) - current * self.feeder_ohm) * current
    }

    /// Share of the step `step` from `volts` at which its bus bar comes under the
    /// least voltage it holds at; 0.0 when it stands under it already.
    pub(super) fn crossing(&self, volts: &[f64], step: &[f64]) -> Option<f64> {
        if !self.draws() || self.is_resistance() {
            return None;
        }
        let bus_v = volt(volts, self.node);
        let band_v = band(self.critical_v, bus_v);
        if bus_v < self.critical_v - band_v {
            return Some(0.0);
        }
        reach(bus_v - self.critical_v + band_v, -volt(step, self.node))
    }
}

/// Least voltage of the bus bar at which a load of `law` behind a feeder of
/// `feeder_ohm` holds, V.
///
/// A constant current `I` leaves `V − R·I` at the load, which must not be under
/// `least_v`. A constant power `P` with the voltage `u` at the load asks `V = u +
/// R·P/u` of the bus bar. That is least at `u = √(R·P)`, and the load works above
/// it, so the bus bar may come down to `least_v + R·P/least_v` when `least_v` is the
/// higher of the two and to `2·√(R·P)` when it is not.
pub(super) fn critical_v(law: LoadLaw, feeder_ohm: f64) -> f64 {
    match law {
        LoadLaw::Resistance { .. } => f64::NEG_INFINITY,
        LoadLaw::Current { ampere, least_v } => least_v + ampere * feeder_ohm,
        LoadLaw::Power { watt, least_v } => {
            let loss = feeder_ohm * watt;
            if least_v * least_v >= loss {
                least_v + loss / least_v
            } else {
                2.0 * libm::sqrt(loss)
            }
        }
    }
}

/// Current of a constant-power load and the square root in its formula, at the bus-bar
/// voltage `bus_v`.
///
/// Behind a feeder of resistance `R` a load of power `P` takes the current `I` with
/// `R·I² − V·I + P = 0`: `I = 2P / (V + √(V² − 4RP))`, and `dI/dV = −I / √(V² − 4RP)`.
/// Where the root does not exist it is taken as zero, which is the current at the
/// lowest voltage the load can hold at.
pub(super) fn power_point(watt: f64, feeder_ohm: f64, bus_v: f64) -> (f64, f64) {
    let under_root = (bus_v * bus_v - 4.0 * feeder_ohm * watt).max(0.0);
    let root = libm::sqrt(under_root);
    let sum = bus_v + root;
    if sum > 0.0 {
        (2.0 * watt / sum, root)
    } else {
        (0.0, root)
    }
}
