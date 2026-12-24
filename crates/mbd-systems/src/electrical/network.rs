//! A direct-current network with voltages: bus bars, what ties them, what feeds them
//! and what hangs on them.
//!
//! An [`ElectricalNetwork`] holds bus bars and branches. A branch between two bus bars
//! is a tie: a [`BranchKind::Link`] passes current both ways, a [`BranchKind::OneWay`]
//! from `from` to `to` alone. A branch whose two ends are the same bus bar is a feeder
//! ([`BranchSpec::feeder`]): the switched or protected link between that bus bar and
//! one terminal or one load. Sources and consumers are not kept by the network. The
//! host gives them to [`ElectricalNetwork::solve`] at every instant, sources as
//! [`SourceTerminal`]s (a voltage behind a resistance) and consumers as [`NetworkLoad`]s. The
//! network keeps no charge and no speed, and a solve reads nothing that a former solve
//! left, so the solution is a pure function of the bus bars, the branches, their
//! switches, the terminals and the loads.
//!
//! # How a solve goes
//!
//! Nodal analysis: the unknowns are the bus-bar voltages, with one equation of
//! Kirchhoff's current law for each. One-way links, current limits and loads that are
//! not plain resistances make the equations nonlinear, so they are solved as a bounded
//! run of linear solves in a fixed order:
//!
//! 1. Reach. A bus bar is live when a terminal that can give current hangs on it by a
//!    closed feeder, or when a live bus bar reaches it through closed ties, a one-way
//!    link being passable from `from` to `to` alone. Every other bus bar is dead: it
//!    reads 0 V, and nothing on it or joined to it carries current.
//! 2. Start. Every one-way link between live bus bars conducts, every terminal is its
//!    voltage behind its resistance (one that neither gives nor takes current is left
//!    out), and every load draws. A constant-power load is taken at the highest
//!    open-circuit voltage of the network, which no bus bar exceeds, so the voltages
//!    of the sweeps come down on the solution from above.
//! 3. Sweep, at most [`ElectricalNetwork::MAX_SWEEPS`] times. The equations of all bus
//!    bars are written in the order the bus bars were added and solved by Gaussian
//!    elimination with partial pivoting on a dense matrix. Then, in this order:
//!    - a one-way link that would carry current backwards blocks, and a blocked one
//!      whose `from` stands above its `to` conducts again;
//!    - a terminal asked for more than `limit_a` becomes a source of that current, and
//!      turns back when its bus bar rises above the voltage at which it gives
//!      `limit_a`; one that does not accept current blocks while its bus bar stands
//!      above it;
//!    - if no link and no terminal changed, a constant-current or constant-power load
//!      left with less than its least voltage is shed, and stays shed for the rest of
//!      the solve;
//!    - a constant-power load still drawing is taken again at the voltage found:
//!      Newton's tangent, made shallower where the tangents of all such loads would
//!      together cancel more than half of what holds their bus bars to the reference,
//!      so that the matrix stays positive definite.
//!
//!    A sweep that changes nothing ends the solve.
//! 4. Report. Voltages and currents are those of the last linear solve, so they obey
//!    Kirchhoff's current law for the states that solve was written with.
//!    [`NetworkSolution::settled`] tells whether the last sweep changed nothing.
//!
//! The work of a solve is bounded by that many eliminations of a matrix as large as
//! the number of bus bars, and the same input gives the same bits.

use alloc::vec::Vec;

use mbd_core::ComponentId;

use crate::error::{SystemsError, check_non_negative, check_positive};

mod device;
mod linear;
mod solve;

/// A bus bar of a direct-current network.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BusId(pub u16);

/// A switched or protected link between two bus bars, or between a bus bar and a
/// terminal or a load.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BranchId(pub u16);

/// A source or sink as its bus bar sees it at one instant: a voltage behind a
/// resistance.
///
/// Current leaves it into the bus bar when the bus bar is below `open_circuit_v`, and
/// enters it when the bus bar is above and `accepts_current` holds (a battery on
/// charge, a motor).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SourceTerminal {
    /// The feeder that joins it to its bus bar.
    pub branch: BranchId,
    /// Voltage it shows with no current, V; never negative.
    pub open_circuit_v: f64,
    /// Resistance the voltage stands behind, ohm. It may be zero when the feeder has
    /// resistance: the two in series must be above zero.
    pub resistance_ohm: f64,
    /// Most current it gives, A; asked for more, its voltage falls as far as it must.
    /// [`SourceTerminal::NO_LIMIT_A`] for a terminal with no limit, 0.0 for one that gives
    /// nothing and can only take.
    pub limit_a: f64,
    /// Whether current may enter it.
    pub accepts_current: bool,
}

impl SourceTerminal {
    /// The `limit_a` of a terminal that has no current limit.
    pub const NO_LIMIT_A: f64 = f64::INFINITY;

    /// Refuses a voltage or a resistance that is not finite or is below zero, and a
    /// limit that is not a number or is below zero.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_non_negative("terminal.open_circuit_v", self.open_circuit_v)?;
        check_non_negative("terminal.resistance_ohm", self.resistance_ohm)?;
        if self.limit_a.is_nan() || self.limit_a < 0.0 {
            return Err(SystemsError::InvalidParameter {
                field: "terminal.limit_a",
                value: self.limit_a,
            });
        }
        Ok(())
    }
}

/// How a consumer draws.
///
/// The voltages are those at the consumer itself, past the resistance of its feeder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LoadLaw {
    /// A resistance: lamps, heaters.
    Resistance {
        /// Resistance of the consumer, ohm; above zero.
        ohm: f64,
    },
    /// A constant power: regulated electronics. It takes nothing below `least_v`.
    Power {
        /// Power it takes, W.
        watt: f64,
        /// Voltage below which it is gone, V; above zero.
        least_v: f64,
    },
    /// A constant current. It takes nothing below `least_v`.
    Current {
        /// Current it takes, A.
        ampere: f64,
        /// Voltage below which it is gone, V; above zero.
        least_v: f64,
    },
}

impl LoadLaw {
    /// Refuses figures that are not finite, a resistance or a least voltage that is
    /// not above zero, and a power or a current below zero.
    pub fn validate(&self) -> Result<(), SystemsError> {
        match *self {
            Self::Resistance { ohm } => {
                check_positive("load.ohm", ohm)?;
            }
            Self::Power { watt, least_v } => {
                check_non_negative("load.watt", watt)?;
                check_positive("load.least_v", least_v)?;
            }
            Self::Current { ampere, least_v } => {
                check_non_negative("load.ampere", ampere)?;
                check_positive("load.least_v", least_v)?;
            }
        }
        Ok(())
    }
}

/// A consumer on a bus bar at one instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NetworkLoad {
    /// Component the consumer belongs to.
    pub component: ComponentId,
    /// Bus bar it hangs on.
    pub bus: BusId,
    /// The feeder that joins it to that bus bar.
    pub branch: BranchId,
    /// How it draws.
    pub law: LoadLaw,
}

/// Which way a branch passes current.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BranchKind {
    /// Both ways.
    Link,
    /// From `from` to `to` alone, as through a diode or a reverse-current relay.
    OneWay,
}

/// A branch of an [`ElectricalNetwork`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BranchSpec {
    /// Identifier of the branch.
    pub id: BranchId,
    /// Bus bar at one end.
    pub from: BusId,
    /// Bus bar at the other end; the same bus bar as `from` for a feeder.
    pub to: BusId,
    /// Resistance of the closed branch, ohm: above zero for a tie, zero or more for a
    /// feeder.
    pub resistance_ohm: f64,
    /// Which way it passes current; a feeder is a [`BranchKind::Link`].
    pub kind: BranchKind,
}

impl BranchSpec {
    /// A feeder: the link between `bus` and one terminal or one load.
    pub const fn feeder(id: BranchId, bus: BusId, resistance_ohm: f64) -> Self {
        Self {
            id,
            from: bus,
            to: bus,
            resistance_ohm,
            kind: BranchKind::Link,
        }
    }

    /// Whether both ends are the same bus bar, so that the branch joins that bus bar
    /// to a terminal or a load and not to another bus bar.
    pub fn is_feeder(&self) -> bool {
        self.from == self.to
    }

    /// Refuses a resistance that is not finite, a tie without resistance, a feeder
    /// with a resistance below zero and a one-way feeder.
    pub fn validate(&self) -> Result<(), SystemsError> {
        if !self.is_feeder() {
            check_positive("branch.resistance_ohm", self.resistance_ohm)?;
            return Ok(());
        }
        check_non_negative("branch.resistance_ohm", self.resistance_ohm)?;
        if self.kind == BranchKind::OneWay {
            return Err(SystemsError::InvalidConfig {
                detail: alloc::format!(
                    "feeder {} is one-way; a terminal that takes no current says so itself",
                    self.id.0
                ),
            });
        }
        Ok(())
    }
}

/// Switch and last current of a branch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BranchState {
    /// Whether the branch is closed.
    pub closed: bool,
    /// Current the last solve found, A: from `from` to `to` in a tie, from the bus bar
    /// to the terminal or load in a feeder. 0.0 in an open branch.
    pub current_a: f64,
}

/// What [`ElectricalNetwork::solve`] found for one instant.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct NetworkSolution {
    /// Voltage of every bus bar in the order they were added, V; 0.0 for a bus bar
    /// nothing feeds.
    pub bus_voltage_v: Vec<(BusId, f64)>,
    /// Current of every branch in the order they were added, A, with the sign of
    /// [`BranchState::current_a`].
    pub branch_current_a: Vec<(BranchId, f64)>,
    /// Current each terminal gives its bus bar, A, in the order the terminals were
    /// given; negative when it takes current.
    pub terminal_current_a: Vec<f64>,
    /// Power each load takes at its own end of its feeder, W, in the order the loads
    /// were given.
    pub load_power_w: Vec<f64>,
    /// Linear solves made.
    pub sweeps: u8,
    /// Whether the last sweep changed no link, terminal or load. When false the
    /// network was still moving after [`ElectricalNetwork::MAX_SWEEPS`] sweeps and the
    /// figures are those of its last linear solve.
    pub settled: bool,
}

impl NetworkSolution {
    /// Voltage of `bus`, V, or `None` for a bus bar the network does not have.
    pub fn voltage_v(&self, bus: BusId) -> Option<f64> {
        self.bus_voltage_v
            .iter()
            .find(|(id, _)| *id == bus)
            .map(|&(_, volt)| volt)
    }

    /// Current of `branch`, A, or `None` for a branch the network does not have.
    pub fn current_a(&self, branch: BranchId) -> Option<f64> {
        self.branch_current_a
            .iter()
            .find(|(id, _)| *id == branch)
            .map(|&(_, ampere)| ampere)
    }
}

/// Bus bars and the branches between and off them.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ElectricalNetwork {
    buses: Vec<BusId>,
    branches: Vec<(BranchSpec, BranchState)>,
}

impl ElectricalNetwork {
    /// Most linear solves one [`ElectricalNetwork::solve`] makes.
    pub const MAX_SWEEPS: u8 = 8;

    /// Creates a network with no bus bars.
    pub fn new() -> Self {
        Self::default()
    }

    /// The bus bars in the order they were added.
    pub fn buses(&self) -> &[BusId] {
        &self.buses
    }

    /// The branches and their states in the order they were added.
    pub fn branches(&self) -> &[(BranchSpec, BranchState)] {
        &self.branches
    }

    /// Adds a bus bar.
    pub fn add_bus(&mut self, id: BusId) -> Result<(), SystemsError> {
        if self.buses.contains(&id) {
            return Err(SystemsError::DuplicateId {
                kind: "electrical bus",
                id: alloc::format!("{}", id.0),
            });
        }
        self.buses.push(id);
        Ok(())
    }

    /// Adds a branch between bus bars already added, open or closed.
    pub fn add_branch(&mut self, spec: BranchSpec, closed: bool) -> Result<(), SystemsError> {
        spec.validate()?;
        if self
            .branches
            .iter()
            .any(|(existing, _)| existing.id == spec.id)
        {
            return Err(SystemsError::DuplicateId {
                kind: "electrical branch",
                id: alloc::format!("{}", spec.id.0),
            });
        }
        self.bus_index(spec.from)?;
        self.bus_index(spec.to)?;
        self.branches.push((
            spec,
            BranchState {
                closed,
                current_a: 0.0,
            },
        ));
        Ok(())
    }

    /// Opens or closes a branch. An opened branch carries no current from then on.
    pub fn set_closed(&mut self, branch: BranchId, closed: bool) -> Result<(), SystemsError> {
        let index = self.branch_index(branch)?;
        if let Some((_, state)) = self.branches.get_mut(index) {
            state.closed = closed;
            if !closed {
                state.current_a = 0.0;
            }
        }
        Ok(())
    }

    /// Switch and last current of `branch`.
    pub fn branch_state(&self, branch: BranchId) -> Result<BranchState, SystemsError> {
        let index = self.branch_index(branch)?;
        self.branches
            .get(index)
            .map(|&(_, state)| state)
            .ok_or_else(|| unknown_branch(branch))
    }

    /// Solves every island of joined bus bars for this instant.
    ///
    /// Each terminal and each load names its own feeder, and a feeder carries one of
    /// them. One-way links, current limits and loads that are not resistances are
    /// settled by at most [`ElectricalNetwork::MAX_SWEEPS`] linear solves in a fixed
    /// order, so the work is bounded and the same input gives the same bits. The
    /// currents found are also written to the branch states. Nothing is changed when
    /// the input is refused.
    pub fn solve(
        &mut self,
        terminals: &[SourceTerminal],
        loads: &[NetworkLoad],
    ) -> Result<NetworkSolution, SystemsError> {
        solve::solve(self, terminals, loads)
    }

    /// Place of `bus` among the bus bars.
    fn bus_index(&self, bus: BusId) -> Result<usize, SystemsError> {
        self.buses
            .iter()
            .position(|&id| id == bus)
            .ok_or_else(|| SystemsError::UnknownId {
                kind: "electrical bus",
                id: alloc::format!("{}", bus.0),
            })
    }

    /// Place of `branch` among the branches.
    fn branch_index(&self, branch: BranchId) -> Result<usize, SystemsError> {
        self.branches
            .iter()
            .position(|(spec, _)| spec.id == branch)
            .ok_or_else(|| unknown_branch(branch))
    }
}

/// The error for a branch the network does not have.
fn unknown_branch(branch: BranchId) -> SystemsError {
    SystemsError::UnknownId {
        kind: "electrical branch",
        id: alloc::format!("{}", branch.0),
    }
}
