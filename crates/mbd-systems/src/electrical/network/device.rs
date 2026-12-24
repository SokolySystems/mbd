use super::LoadLaw;
use super::volts::{Volts, entry};

/// Share of the voltages compared by which a load may stand under its least voltage,
/// so that one that needs just what it gets holds.
const LOAD_BAND: f64 = 1.0e-12;

/// Share of its limit by which a terminal may be asked for more before it stands at
/// the limit, so that one that is asked for just its limit gives it.
const LIMIT_BAND: f64 = 1.0e-12;

/// Share of two falls within which their difference is rounding.
const FALL_ROUNDING: f64 = 8.0 * f64::EPSILON;

/// Bands above its own voltage at which a terminal that only takes current grips
/// again. It lets go one band above, where it still takes next to nothing, so the two
/// stand two bands apart.
const GRIP_BANDS: f64 = 3.0;

/// Width of the band about the least voltage of a load that needs `critical_v` on a
/// bus bar at `bus_v`.
pub(super) fn load_band_v(critical_v: f64, bus_v: f64) -> f64 {
    LOAD_BAND * (critical_v.abs() + bus_v.abs())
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

/// How far the state of an element reaches from where its voltages stand, V: under
/// zero where the state does not agree with them.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Room {
    /// How far the voltage that switches it may fall.
    falling_v: f64,
    /// How far it may rise.
    rising_v: f64,
}

impl Room {
    /// Share of a step that raises the voltage by `rise_v` at which the state ends.
    fn crossing(self, rise_v: f64) -> Option<f64> {
        reach(self.falling_v, -rise_v).or_else(|| reach(self.rising_v, rise_v))
    }

    /// Which way the voltage has gone over a limit of the state, as a rise of one
    /// volt up or down; `None` where the state agrees with it.
    fn over(self) -> Option<f64> {
        if self.falling_v < 0.0 {
            Some(-1.0)
        } else if self.rising_v < 0.0 {
            Some(1.0)
        } else {
            None
        }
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
    pub(super) fn current_a(&self, volts: &Volts) -> f64 {
        let current = self.siemens * volts.across(self.from, self.to);
        if self.one_way {
            current.max(0.0)
        } else {
            current
        }
    }

    /// Room of the voltage across a one-way link: a conducting one ends at no current,
    /// a blocked one with its `from` above its `to`. A link both ways has no states.
    fn room(&self, volts: &Volts, band: f64) -> Room {
        let across_v = volts.across(self.from, self.to);
        let band_v = band * (volts.at(self.from).abs() + volts.at(self.to).abs());
        let mut room = Room {
            falling_v: f64::INFINITY,
            rising_v: f64::INFINITY,
        };
        if self.one_way && self.conducting {
            room.falling_v = across_v + band_v;
        } else if self.one_way {
            room.rising_v = band_v - across_v;
        }
        room
    }

    /// Share of the step `step` from `volts` at which a one-way link reaches the end
    /// of its state.
    pub(super) fn crossing(&self, volts: &Volts, step: &[f64], band: f64) -> Option<f64> {
        let (from_v, to_v) = (entry(step, self.from), entry(step, self.to));
        let rise_v = from_v - to_v;
        // Two bus bars that move together stay as they stand.
        if rise_v.abs() <= FALL_ROUNDING * (from_v.abs() + to_v.abs()) {
            return None;
        }
        self.room(volts, band).crossing(rise_v)
    }

    /// Whether the voltages `volts` do not agree with its state.
    pub(super) fn is_wrong(&self, volts: &Volts, band: f64) -> bool {
        self.room(volts, band).over().is_some()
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
    /// What it loses inside when it gives just its limit, V; without end for a
    /// terminal without limit.
    fn limit_drop_v(&self) -> f64 {
        self.limit_a / self.siemens
    }

    /// Whether it can give current at all.
    pub(super) fn gives(&self) -> bool {
        self.limit_a > 0.0
    }

    /// Whether it may be giving current in its state: it can, and it is not blocked.
    pub(super) fn may_give(&self) -> bool {
        self.fed && self.gives() && self.mode != SourceMode::Blocked
    }

    /// Whether it is written as holding its bus bar though it can only take current.
    pub(super) fn only_takes(&self) -> bool {
        self.fed && !self.gives() && self.mode == SourceMode::Thevenin
    }

    /// Whether its bus bar stands under its own voltage.
    pub(super) fn is_above(&self, volts: &Volts) -> bool {
        volts.under(self.open_circuit_v, self.node) > 0.0
    }

    /// Puts it in the state it has with its bus bar at `top_v`.
    pub(super) fn start(&mut self, top_v: f64) {
        let drop_v = self.open_circuit_v - top_v;
        self.mode = if !self.accepts && drop_v < 0.0 {
            SourceMode::Blocked
        } else if drop_v > self.limit_drop_v() {
            SourceMode::Limited
        } else {
            SourceMode::Thevenin
        };
    }

    /// Current it gives its bus bar at the voltages `volts` in the state it is written
    /// in, A.
    pub(super) fn written_a(&self, volts: &Volts) -> f64 {
        match self.mode {
            SourceMode::Thevenin => self.siemens * volts.under(self.open_circuit_v, self.node),
            SourceMode::Limited => self.limit_a,
            SourceMode::Blocked => 0.0,
        }
    }

    /// Current it gives its bus bar at the voltages `volts`, A: its voltage behind
    /// its resistance, no more than its limit, and nothing inwards unless it accepts
    /// current.
    pub(super) fn current_a(&self, volts: &Volts) -> f64 {
        if !self.fed {
            return 0.0;
        }
        let current = self.siemens * volts.under(self.open_circuit_v, self.node);
        let current = current.min(self.limit_a);
        if self.accepts {
            current
        } else {
            current.max(0.0)
        }
    }

    /// Room of the voltage of its bus bar in its state.
    fn room(&self, volts: &Volts, band: f64) -> Room {
        let drop_v = volts.under(self.open_circuit_v, self.node);
        let band_v = band * (self.open_circuit_v + volts.at(self.node).abs());
        let limit_v = self.limit_drop_v();
        let mut room = Room {
            falling_v: f64::INFINITY,
            rising_v: f64::INFINITY,
        };
        match self.mode {
            SourceMode::Blocked => room.falling_v = band_v - drop_v,
            SourceMode::Thevenin => {
                // One that gives nothing lets go as soon as it takes nothing.
                room.falling_v = if self.gives() {
                    limit_v * (1.0 + LIMIT_BAND) - drop_v + band_v
                } else {
                    -drop_v - band_v
                };
                if !self.accepts {
                    room.rising_v = drop_v + band_v;
                }
            }
            SourceMode::Limited => {
                room.rising_v = if self.gives() {
                    drop_v - limit_v + band_v
                } else {
                    drop_v + GRIP_BANDS * band_v
                };
            }
        }
        room
    }

    /// Share of the step `step` from `volts` at which it reaches the end of its
    /// state.
    pub(super) fn crossing(&self, volts: &Volts, step: &[f64], band: f64) -> Option<f64> {
        if self.fed {
            self.room(volts, band).crossing(entry(step, self.node))
        } else {
            None
        }
    }

    /// Which way its bus bar at `volts` has left its state, as a rise of one volt up
    /// or down; `None` where the two agree.
    pub(super) fn over(&self, volts: &Volts, band: f64) -> Option<f64> {
        if self.fed {
            self.room(volts, band).over()
        } else {
            None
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
    pub(super) fn current_a(&self, volts: &Volts) -> f64 {
        if !self.draws() {
            return 0.0;
        }
        match self.law {
            LoadLaw::Resistance { ohm } => volts.at(self.node) / (ohm + self.feeder_ohm),
            LoadLaw::Current { ampere, .. } => ampere,
            LoadLaw::Power { watt, .. } => self.power_point(watt, volts).0,
        }
    }

    /// Fall of the current of a constant-power load for each volt its bus bar rises
    /// at `volts`, S; `None` for a load of another law.
    pub(super) fn slope(&self, volts: &Volts) -> Option<f64> {
        let LoadLaw::Power { watt, .. } = self.law else {
            return None;
        };
        let (current, root_v) = self.power_point(watt, volts);
        (root_v > 0.0).then_some(current / root_v)
    }

    /// Current of a constant-power load of `watt` at the voltages `volts` and the
    /// square root in its formula.
    ///
    /// Behind a feeder of resistance `R` a load of power `P` takes the current `I` with
    /// `R·I² − V·I + P = 0`: `I = 2P / (V + √(V² − 4RP))`, and `dI/dV = −I / √(V² − 4RP)`.
    /// The root is that of `(V − 2√(RP))·(V + 2√(RP))`, which keeps its digits where
    /// it is small. Where it does not exist it is taken as zero, which is the current
    /// at the lowest voltage the load can hold at.
    fn power_point(&self, watt: f64, volts: &Volts) -> (f64, f64) {
        let bus_v = volts.at(self.node);
        let lowest_v = 2.0 * libm::sqrt(self.feeder_ohm * watt);
        let above_v = -volts.under(lowest_v, self.node);
        let root_v = libm::sqrt((above_v * (bus_v + lowest_v)).max(0.0));
        let sum_v = bus_v + root_v;
        if sum_v > 0.0 {
            (2.0 * watt / sum_v, root_v)
        } else {
            (0.0, root_v)
        }
    }

    /// Power it takes at its own end of its feeder, W.
    pub(super) fn power_w(&self, volts: &Volts) -> f64 {
        let current = self.current_a(volts);
        (volts.at(self.node) - current * self.feeder_ohm) * current
    }

    /// How far its bus bar stands above the least voltage it holds at, with the band
    /// about it, V.
    fn above_v(&self, volts: &Volts) -> f64 {
        let above_v = -volts.under(self.critical_v, self.node);
        above_v + load_band_v(self.critical_v, volts.at(self.node))
    }

    /// Whether it is taken as drawing with its bus bar under the least voltage it holds
    /// at.
    pub(super) fn is_under(&self, volts: &Volts) -> bool {
        self.draws() && !self.is_resistance() && self.above_v(volts) < 0.0
    }

    /// Share of the step `step` from `volts` at which its bus bar comes under the
    /// least voltage it holds at; 0.0 when it stands under it already.
    pub(super) fn crossing(&self, volts: &Volts, step: &[f64]) -> Option<f64> {
        if !self.draws() || self.is_resistance() {
            return None;
        }
        if self.is_under(volts) {
            return Some(0.0);
        }
        reach(self.above_v(volts), -entry(step, self.node))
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
