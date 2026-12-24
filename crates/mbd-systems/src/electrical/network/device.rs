use super::LoadLaw;
use super::linear::NodalSystem;

/// Share of the voltages compared inside which a link or a terminal keeps the state
/// it has, so that rounding at a boundary cannot switch it to and fro.
const BAND: f64 = 1.0e-9;

/// Share of a voltage under which a move of an operating point counts as none.
const SETTLED: f64 = 1.0e-12;

/// Conductance a terminal at its limit keeps to the reference, as a share of
/// `limit_a / open_circuit_v`.
const CHORD_OF_LIMIT: f64 = 1.0e-6;

/// Conductance a terminal at its limit keeps to the reference, as a share of the
/// conductance already on its bus bar.
const CHORD_OF_BUS: f64 = 1.0e-9;

/// What an update did to a link, a terminal or a load.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Change {
    /// Nothing.
    None,
    /// The point it is linearised about moved.
    Point,
    /// It went over to another state.
    Mode,
}

/// Voltage of `node`, 0.0 for a node the network does not have.
fn volt(volts: &[f64], node: usize) -> f64 {
    volts.get(node).copied().unwrap_or(0.0)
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
    /// Whether it passes current in this sweep; a two-way link always does.
    pub(super) conducting: bool,
}

impl Tie {
    /// Writes the tie into the equations.
    pub(super) fn stamp(&self, system: &mut NodalSystem) {
        if !self.conducting {
            return;
        }
        system.add_conductance(self.from, self.from, self.siemens);
        system.add_conductance(self.to, self.to, self.siemens);
        system.add_conductance(self.from, self.to, -self.siemens);
        system.add_conductance(self.to, self.from, -self.siemens);
    }

    /// Current from `from` to `to`, A.
    pub(super) fn current_a(&self, volts: &[f64]) -> f64 {
        if !self.conducting {
            return 0.0;
        }
        let current = self.siemens * (volt(volts, self.from) - volt(volts, self.to));
        if self.one_way {
            current.max(0.0)
        } else {
            current
        }
    }

    /// Blocks a one-way link that would carry current backwards and lets a blocked
    /// one conduct when its `from` stands above its `to`.
    pub(super) fn update(&mut self, volts: &[f64]) -> Change {
        if !self.one_way {
            return Change::None;
        }
        let from_v = volt(volts, self.from);
        let to_v = volt(volts, self.to);
        let band = BAND * (from_v.abs() + to_v.abs());
        let conducts = if self.conducting {
            from_v >= to_v - band
        } else {
            from_v > to_v + band
        };
        if conducts == self.conducting {
            return Change::None;
        }
        self.conducting = conducts;
        Change::Mode
    }
}

/// How a terminal is written into the equations of a sweep.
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
    /// How it is written in this sweep.
    pub(super) mode: SourceMode,
    /// Voltage of its bus bar that the limit current is written about, V.
    pub(super) held_v: f64,
    /// Conductance to the reference it was written with at its limit, S.
    pub(super) chord_s: f64,
}

impl Source {
    /// Writes the terminal into the equations and returns the conductance with which
    /// it holds its bus bar to the reference, S.
    ///
    /// At its limit it is a source of `limit_a` about the voltage found last, with a
    /// conductance so small that it does not show in a settled solution but still
    /// tells the solve which way the voltage runs when nothing else holds the bus bar.
    pub(super) fn stamp(&mut self, system: &mut NodalSystem) -> f64 {
        if !self.fed {
            return 0.0;
        }
        match self.mode {
            SourceMode::Thevenin => {
                system.add_conductance(self.node, self.node, self.siemens);
                system.add_injection(self.node, self.siemens * self.open_circuit_v);
                self.siemens
            }
            SourceMode::Limited => {
                let of_limit = if self.open_circuit_v > 0.0 {
                    CHORD_OF_LIMIT * self.limit_a / self.open_circuit_v
                } else {
                    0.0
                };
                self.chord_s = of_limit.max(CHORD_OF_BUS * system.diagonal(self.node));
                system.add_conductance(self.node, self.node, self.chord_s);
                system.add_injection(self.node, self.limit_a + self.chord_s * self.held_v);
                self.chord_s
            }
            SourceMode::Blocked => 0.0,
        }
    }

    /// Current it gives its bus bar, A, as it was written into the equations.
    pub(super) fn current_a(&self, volts: &[f64]) -> f64 {
        if !self.fed {
            return 0.0;
        }
        let bus_v = volt(volts, self.node);
        match self.mode {
            SourceMode::Thevenin => {
                let current = self.siemens * (self.open_circuit_v - bus_v);
                if self.accepts {
                    current
                } else {
                    current.max(0.0)
                }
            }
            SourceMode::Limited => self.limit_a + self.chord_s * (self.held_v - bus_v),
            SourceMode::Blocked => 0.0,
        }
    }

    /// Moves the terminal to the state the voltage of its bus bar calls for.
    pub(super) fn update(&mut self, volts: &[f64]) -> Change {
        if !self.fed {
            return Change::None;
        }
        let bus_v = volt(volts, self.node);
        let band = BAND * (self.open_circuit_v.abs() + bus_v.abs());
        match self.mode {
            SourceMode::Thevenin => {
                let current = self.siemens * (self.open_circuit_v - bus_v);
                if self.open_circuit_v > 0.0 && current > self.limit_a * (1.0 + BAND) {
                    self.mode = SourceMode::Limited;
                    self.held_v = bus_v;
                    Change::Mode
                } else if !self.accepts && bus_v > self.open_circuit_v + band {
                    self.mode = SourceMode::Blocked;
                    Change::Mode
                } else {
                    Change::None
                }
            }
            SourceMode::Limited => {
                let knee_v = self.open_circuit_v - self.limit_a / self.siemens;
                if bus_v > knee_v + band {
                    self.mode = SourceMode::Thevenin;
                    Change::Mode
                } else if (bus_v - self.held_v).abs() > SETTLED * (1.0 + bus_v.abs()) {
                    self.held_v = bus_v;
                    Change::Point
                } else {
                    Change::None
                }
            }
            SourceMode::Blocked => {
                if bus_v < self.open_circuit_v - band {
                    self.mode = SourceMode::Thevenin;
                    Change::Mode
                } else {
                    Change::None
                }
            }
        }
    }
}

/// A load with its feeder, as the solve sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Sink {
    /// Place of its feeder in the network.
    pub(super) branch: usize,
    /// Node of its bus bar.
    pub(super) node: usize,
    /// Whether its feeder is closed and its bus bar live.
    pub(super) fed: bool,
    /// Resistance of its feeder, ohm.
    pub(super) feeder_ohm: f64,
    /// How it draws.
    pub(super) law: LoadLaw,
    /// Whether it was left with less than its least voltage in this solve.
    pub(super) shed: bool,
    /// Bus-bar voltage a constant-power load is written about, V.
    pub(super) held_v: f64,
    /// Current of a constant-power load at `held_v`, A.
    pub(super) held_a: f64,
    /// Fall of that current for each volt the bus bar rises, S, as written.
    pub(super) slope_s: f64,
}

impl Sink {
    /// Takes a constant-power load at `top_v`, a voltage no bus bar exceeds, and sheds
    /// one that cannot hold even there.
    pub(super) fn start(&mut self, top_v: f64) {
        if self.fed
            && let LoadLaw::Power { watt, least_v } = self.law
        {
            self.held_v = top_v;
            self.shed = power_point(watt, least_v, self.feeder_ohm, top_v).is_none();
        }
    }

    /// Writes a resistance or a constant current into the equations and returns the
    /// conductance with which it holds its bus bar to the reference, S.
    pub(super) fn stamp_plain(&self, system: &mut NodalSystem) -> f64 {
        if !self.draws() {
            return 0.0;
        }
        match self.law {
            LoadLaw::Resistance { ohm } => {
                let siemens = 1.0 / (ohm + self.feeder_ohm);
                system.add_conductance(self.node, self.node, siemens);
                siemens
            }
            LoadLaw::Current { ampere, .. } => {
                system.add_injection(self.node, -ampere);
                0.0
            }
            LoadLaw::Power { .. } => 0.0,
        }
    }

    /// Writes a constant-power load into the equations as its current at `held_v` and
    /// the fall of that current with the voltage.
    ///
    /// `hold_s` is a lower bound of the conductance between its bus bar and the
    /// reference, and `share` what is left of the share of such conductances that the
    /// loads may cancel between them; the fall written is the tangent, or what the
    /// share still allows when that is less, and is taken from the share.
    pub(super) fn stamp_power(&mut self, system: &mut NodalSystem, hold_s: f64, share: &mut f64) {
        if !self.draws() {
            return;
        }
        let LoadLaw::Power { watt, least_v } = self.law else {
            return;
        };
        let Some((current, root)) = power_point(watt, least_v, self.feeder_ohm, self.held_v) else {
            self.held_a = 0.0;
            self.slope_s = 0.0;
            return;
        };
        let most = *share * hold_s;
        let slope = if root > 0.0 {
            (current / root).min(most)
        } else {
            most
        };
        if hold_s > 0.0 {
            *share = (*share - slope / hold_s).max(0.0);
        }
        self.held_a = current;
        self.slope_s = slope;
        system.add_conductance(self.node, self.node, -slope);
        system.add_injection(self.node, -(current + slope * self.held_v));
    }

    /// Current it takes from its bus bar, A, as it was written into the equations.
    pub(super) fn current_a(&self, volts: &[f64]) -> f64 {
        if !self.draws() {
            return 0.0;
        }
        let bus_v = volt(volts, self.node);
        match self.law {
            LoadLaw::Resistance { ohm } => bus_v / (ohm + self.feeder_ohm),
            LoadLaw::Current { ampere, .. } => ampere,
            LoadLaw::Power { .. } => self.held_a - self.slope_s * (bus_v - self.held_v),
        }
    }

    /// Power it takes at its own end of its feeder, W.
    pub(super) fn power_w(&self, volts: &[f64]) -> f64 {
        let current = self.current_a(volts);
        (volt(volts, self.node) - current * self.feeder_ohm) * current
    }

    /// Sheds a load left with less than its least voltage, when `may_shed` holds, and
    /// takes a constant-power load anew at the voltage found.
    pub(super) fn update(&mut self, volts: &[f64], may_shed: bool) -> Change {
        if !self.draws() {
            return Change::None;
        }
        let bus_v = volt(volts, self.node);
        let holds = match self.law {
            LoadLaw::Resistance { .. } => return Change::None,
            LoadLaw::Current { ampere, least_v } => bus_v - ampere * self.feeder_ohm >= least_v,
            LoadLaw::Power { watt, least_v } => {
                power_point(watt, least_v, self.feeder_ohm, bus_v).is_some()
            }
        };
        if !holds {
            if may_shed {
                self.shed = true;
                return Change::Mode;
            }
            return Change::None;
        }
        let is_power = matches!(self.law, LoadLaw::Power { .. });
        if is_power && (bus_v - self.held_v).abs() > SETTLED * (1.0 + bus_v.abs()) {
            self.held_v = bus_v;
            return Change::Point;
        }
        Change::None
    }

    /// Whether it takes current in this sweep.
    fn draws(&self) -> bool {
        self.fed && !self.shed
    }
}

/// Current of a constant-power load and the square root in its formula, at the bus-bar
/// voltage `bus_v`; `None` when the load cannot hold there.
///
/// Behind a feeder of resistance `R` a load of power `P` takes the current `I` with
/// `R·I² − V·I + P = 0`: `I = 2P / (V + √(V² − 4RP))`, and `dI/dV = −I / √(V² − 4RP)`.
/// It cannot hold when the bus bar is not above zero, when the root does not exist, or
/// when what is left at the load, `V − R·I`, is under `least_v`.
fn power_point(watt: f64, least_v: f64, feeder_ohm: f64, bus_v: f64) -> Option<(f64, f64)> {
    if bus_v.is_nan() || bus_v <= 0.0 {
        return None;
    }
    let under_root = bus_v * bus_v - 4.0 * feeder_ohm * watt;
    if under_root.is_nan() || under_root < 0.0 {
        return None;
    }
    let root = libm::sqrt(under_root);
    let current = 2.0 * watt / (bus_v + root);
    if bus_v - current * feeder_ohm < least_v {
        return None;
    }
    Some((current, root))
}
