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
//! Kirchhoff's current law for each. One-way links, current limits and terminals that
//! take no current make the equations linear only in pieces, and constant-power loads
//! bend them. A solve follows the voltages down one path from above:
//!
//! 1. Reach. A bus bar is live when a terminal that can give current hangs on it by a
//!    closed feeder, or when a live bus bar reaches it through closed ties, a one-way
//!    link being passable from `from` to `to` alone. Every other bus bar is dead: it
//!    reads 0 V, and nothing on it or joined to it carries current.
//! 2. Start. Every live bus bar is put at the highest voltage with no current among
//!    the terminals that can give current. No terminal gives current there, so no bus
//!    bar has current to spare, and the solution lies at or below these voltages on
//!    every bus bar. Every one-way link counts as conducting. A terminal that neither
//!    gives nor takes current is left out.
//! 3. Descend. Each step writes the linear network of the states the elements are in,
//!    a constant-power load as its current and Newton's tangent at the present
//!    voltages, and solves it by Gaussian elimination for the fall that the current
//!    missing at each bus bar asks for, the bus bars in the order they were added. The
//!    voltages then move along a straight line, but only as far as the first limit
//!    that any element reaches on the way: a one-way link at no current, a terminal at
//!    its limit current or at no current. Only what reached its limit changes state,
//!    and the next step starts there. A step that reaches no limit ends the descent;
//!    with constant-power loads it is taken again until it no longer moves the
//!    voltages. What rounding left of a step is taken away before any element is
//!    judged. Where the loads ask for more than the present states can hold there
//!    is no such solution. The tangents are then taken with the largest share of their
//!    slope that still leaves one: such a step passes no solution, and it leads all
//!    the bus bars together the way the loads run away, down to the next limit. Bus
//!    bars that nothing holds, with no terminal under its limit and no resistance on
//!    them, are moved before the others: they rise or fall with the current left over
//!    on them until an element reaches a limit, and with none left over they come down
//!    until a link feeds them or they reach 0 V. A one-way link that leads away from
//!    bus bars on which nothing gives current does not conduct, however small the load
//!    there is, and a terminal that can only take current does not hold them up.
//! 4. Shed. A constant-current or constant-power load holds only while its bus bar
//!    stands at or above the voltage that leaves it its least voltage past its feeder.
//!    The voltages of a descent stand at or above the solution, so the first load
//!    whose bus bar comes under that voltage cannot hold beside the others. It is
//!    shed, and the descent starts again from the top. When a set of loads holds,
//!    every load shed on the way is tried once more beside it, the last shed first,
//!    and stays on if it holds: an early one may have gone only because of loads that
//!    went after it. The loads left on are a set that holds after each shed load has
//!    been tried again alone beside them; in another order of the bus bars or on a
//!    switching boundary, a shed load may still join (on the first attempt too).
//!    Terminals and loads are taken in the order of their feeders in the network, so
//!    the order of the two lists changes nothing; of loads that go at the same voltage,
//!    the one on the later feeder is tried first.
//! 5. Report. Currents and powers are read off the voltages found by the law of each
//!    element alone. They are then checked: every figure finite, every bus bar between
//!    0 V and the voltage of the start (within 10⁻⁹ of the start voltage), no held
//!    load more than 10⁻⁹ below its least bus-bar voltage, and at every bus bar no
//!    more current left over than a picoampere and one part in 10⁹ of the currents
//!    that meet there. A result that fails a check is an error. So is a descent that
//!    takes more than 64 steps and 16 for each closed tie, terminal and load, and a
//!    conductance out of the range of the arithmetic.
//! 6. Retry. Meant to break an exact load-to-limit balance, any rejection on the first
//!    attempt runs once more from the top with each finite positive `limit_a` replaced
//!    by `limit_a * (1.0 + 1.0e-9)` when that product is finite (overflow leaves that
//!    limit unchanged), checked by the same rules against the raised limits. The retry
//!    counts only if every fed load (closed feeder on a live bus bar) is still on at
//!    its end; otherwise, or if the retry fails, the first error stands and the
//!    network is unchanged. A retried terminal current may exceed its original
//!    `limit_a` by about one part in 10⁹ (rounding can put the ratio slightly above
//!    1 + 10⁻⁹), so a host comparing a current with a limit must allow for it. Every
//!    network that settles on the first attempt is untouched.
//!
//! # What is solved
//!
//! The voltages are kept to twice the digits of one number, so that the current of a
//! tie can be read off the difference of two of them. The solve covers networks up to
//! 800 V with mixtures of ties, feeders and terminals from 10⁻¹² to 10¹² ohm and
//! loads from nothing to a thousand amperes, but it does not promise that every such
//! network settles: a solve may still refuse a network where a resistance lies outside
//! 10⁻¹² to 10¹² ohm, where the currents miss the bounds above, or where an unsettled
//! circuit is not resolved by raising finite current limits. As a load goes to
//! nothing, the voltages go to those without it.
//!
//! The check bounds bus-bar current balance (10⁻¹² A plus 10⁻⁹ of meeting currents),
//! not bus voltage directly. Beside a very high resistance (around 10⁴ ohm and above)
//! or a source whose limit is far below that allowance (such as attoamperes, where a
//! saturated source adds no conductance), a bus-bar voltage can be wrong by volts
//! while passing every check, on the first attempt or a retry.
//!
//! The order in which bus bars or ties are added can also change which loads stay on
//! or which equilibrium is reached when a network sits on a boundary or admits a range
//! of equilibria.
//!
//! How near constant-power loads are to the most their network can carry is no reason
//! to refuse it: they hold or one of them is shed. The voltages reported are rounded
//! to one number each. The current of a tie of micro-ohms is that of its branch, not
//! their difference over its resistance.
//!
//! A solve therefore ends for every input, with a settled solution or with an error
//! and the network unchanged, and the same input gives the same bits.

use alloc::vec::Vec;

use mbd_core::ComponentId;

use crate::error::{SystemsError, check_non_negative, check_positive};

mod circuit;
mod device;
mod equations;
mod linear;
mod loose;
mod path;
mod solve;
mod volts;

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
    /// nothing and can only take. On a retried solve (see the module docs) a finite
    /// positive limit is raised to `limit_a * (1.0 + 1.0e-9)` when finite, so a reported
    /// current may exceed `limit_a` by about one part in 10⁹ (subject to floating-point
    /// rounding); a host comparing currents to limits must allow for it.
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
    /// feeder. A solve may refuse a tie of less than 10⁻¹² ohm.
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
    /// Linear solves made, the trials for a step past what the loads leave included.
    pub sweeps: u32,
    /// Whether every link, terminal and load agrees with the voltages reported.
    /// Always true: a solve that cannot bring them to agree is an error and gives
    /// no solution.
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
    /// them. The solution returned is settled: every one-way link, current limit
    /// (raised on a retry; see the module) and load agrees with its voltages, and the
    /// currents at every bus bar add up to nothing within a picoampere and one part in
    /// 10⁹ of them. The currents found are also written to the branch states. A network
    /// that cannot be brought to that within the bounded work of a solve is refused
    /// with [`SystemsError::Rejected`]; see the module for the networks that are solved.
    /// Nothing is changed when the input or the network is refused, and the same input
    /// gives the same bits.
    pub fn solve(
        &mut self,
        terminals: &[SourceTerminal],
        loads: &[NetworkLoad],
    ) -> Result<NetworkSolution, SystemsError> {
        solve::solve(self, terminals, loads, None)
    }

    /// [`ElectricalNetwork::solve`] with `steps` as the most steps a descent may
    /// take, so that a test can see a solve run out of them.
    #[cfg(test)]
    pub(crate) fn solve_within(
        &mut self,
        terminals: &[SourceTerminal],
        loads: &[NetworkLoad],
        steps: usize,
    ) -> Result<NetworkSolution, SystemsError> {
        solve::solve(self, terminals, loads, Some(steps))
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
