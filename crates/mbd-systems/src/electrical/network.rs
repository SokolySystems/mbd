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
//! 1. Reach. A bus bar is live when a closed feeder joins it to a terminal with
//!    positive `open_circuit_v` and positive `limit_a`, or when a live bus bar reaches
//!    it through closed ties (a one-way link is passable from `from` to `to` alone).
//!    Every other bus bar is dead: it reads 0 V, and nothing on it carries current.
//! 2. Start. Every live bus bar starts at the highest `open_circuit_v` among fed
//!    terminals that can give current, with closed one-way links conducting. A
//!    terminal that neither gives nor takes current is left out.
//! 3. Descend. Unheld groups of bus bars with no voltage reference (no terminal in
//!    voltage mode and no resistive load) move first: groups with no net current leak
//!    to 0 V, others drift toward limits. Otherwise each step solves the linear
//!    equations of the present states (constant-power loads by current and Newton
//!    tangent, bus bars in added order). When the Newton matrix is not positive
//!    definite, the tangents are scaled down until it is. The search looks for a large
//!    share and ends early at one whose step already reaches twice the start voltage.
//!    Crossings within 10⁻¹² of the step are grouped together, with loads handled
//!    before supplies; after two steps that move nothing, supplies and links switch one
//!    at a time. A step with no crossing continues when clamped to twice the start
//!    voltage, when not yet settled, or when state disagreements or unfed-group
//!    corrections apply (a one-way link leaving an unfed group is blocked, and a
//!    take-only terminal there is removed from the equations).
//! 4. Shed. A constant-current or constant-power load holds down to a band of 10⁻¹² of
//!    cutoff and bus voltage together below its bus-bar cutoff. One whose cutoff lies
//!    above the start voltage by more than that band starts off. During descent, loads
//!    that reach the lower edge of the band (those within 10⁻¹² of the step together,
//!    before supply switches) are shed and the descent restarts from the top. When a
//!    descent settles, shed loads are walked in reverse (last shed first; later feeder
//!    first within a group). Any load whose bus bar stands below its cutoff at that
//!    moment is skipped; each remaining load is tried alone beside the held set and
//!    kept if that descent settles without shedding. Terminals and loads are sorted by
//!    feeder order in the network, so caller list order changes nothing; bus-bar or tie
//!    order can still affect which loads stay on at a boundary.
//! 5. Report. Currents and powers are read from each element's law at the voltages
//!    found and checked: every figure finite, every bus bar between 0 V and the start
//!    voltage (within 10⁻⁹ of the start voltage), no drawing load more than 10⁻⁹ below
//!    its bus-bar cutoff, and at every bus bar no more current left over than 10⁻¹² A
//!    plus 10⁻⁹ of the currents that meet there (magnitudes added). That bounds the
//!    balance of a bus bar and does not say that a load is on: what feeds a drawing
//!    load may fall short by as much, beside the raise of the limits. Each descent is
//!    bounded by 64 steps plus 16 for each retained closed tie (after ties from dead
//!    bus bars are removed), each terminal, and each load; `sweeps` counts linear
//!    eliminations tried across the solve, excluding cached substitutions and
//!    unheld-group moves. A conductance out of arithmetic range or a failed check is an
//!    error.
//! 6. Retry. Meant to break an exact load-to-limit balance, a rejected first attempt
//!    runs once more from the top when at least one terminal has a finite positive
//!    `limit_a` whose product `limit_a * (1.0 + 1.0e-9)` is finite (overflow leaves
//!    that limit unchanged; if none can be raised finitely, the first error returns
//!    at once). The retry is checked by the same rules against the raised limits and
//!    counts only if every fed load (closed feeder on a live bus bar) stays on and
//!    every drawing load has nonnegative power and load-end voltage (bus voltage less
//!    current times feeder resistance) at least (1 − 10⁻⁹) of its `least_v`, where it
//!    has one, both as computed (see the rounding below).
//!    Otherwise, or if the retry fails, the first error stands and the network is
//!    unchanged. A retried terminal current may exceed its original `limit_a` by
//!    about one part in 10⁹ (rounding can put the ratio slightly above 1 + 10⁻⁹), so
//!    a host comparing a current with a limit must allow for it. First-attempt
//!    successes are untouched.
//!
//! # What is solved
//!
//! Voltages are kept to twice the digits of one number so tie currents can be read
//! from voltage differences, and are rounded to one number each on output. The
//! solve covers networks up to 800 V with mixtures of ties, feeders and terminals
//! from 10⁻¹² to 10¹² ohm and loads from nothing to a thousand amperes, without
//! promising that every such network settles.
//!
//! The check bounds bus-bar current balance (10⁻¹² A plus 10⁻⁹ of meeting currents),
//! not bus voltage directly. Beside a very high resistance (around 10⁴ ohm and above)
//! or a source whose limit is far below that allowance (such as attoamperes, where a
//! saturated source adds no conductance), a bus-bar voltage can be wrong by volts
//! while passing every check, on the first attempt or a retry.
//!
//! The voltage at a load is the small difference of two large numbers when its feeder
//! takes nearly the whole bus voltage. It is then good to a few units in the last place
//! of the bus voltage, about 10⁻¹⁴ V at 28 V, and its power to that times its current:
//! a load can read 0 W while current flows, or stand under its `least_v` by as much. A
//! demand so small that its current leaves the range of a number draws nothing or a
//! wrong amount. This holds for a first attempt and for a retry.
//!
//! The order in which bus bars or ties are added can change which loads stay on or
//! which equilibrium is reached on a boundary or across a range of equilibria. The
//! current of a tie of micro-ohms is that of its branch, not the voltage difference
//! divided by resistance.
//!
//! A solve ends for every input, with a settled solution or with an error and the
//! network unchanged, and the same input gives the same bits.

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
/// Cutoffs are judged at the bus bar (within 10⁻⁹ of the bus-bar cutoff voltage), so
/// behind a feeder that drops nearly the whole bus voltage a first-attempt solve can
/// hold a load slightly under `least_v`, even at a negative load voltage and negative
/// power. A retried solve also checks load-end voltage (`>= least_v * (1 - 10⁻⁹)`)
/// and nonnegative power, as computed: the module says how far rounding can reach.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LoadLaw {
    /// A resistance: lamps, heaters.
    Resistance {
        /// Resistance of the consumer, ohm; above zero.
        ohm: f64,
    },
    /// A constant power: regulated electronics. It takes nothing once shed.
    Power {
        /// Power it takes, W.
        watt: f64,
        /// Voltage at the consumer below which it is gone, V; above zero (checked at
        /// the bus bar on the first attempt, and also at the load end on a retry).
        least_v: f64,
    },
    /// A constant current. It takes nothing once shed.
    Current {
        /// Current it takes, A.
        ampere: f64,
        /// Voltage at the consumer below which it is gone, V; above zero (checked at
        /// the bus bar on the first attempt, and also at the load end on a retry).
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
    /// Always true: a solve that cannot settle within its checked bounds returns an
    /// error instead.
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
    /// them. On the first attempt, cutoffs are judged at the bus bar within 10⁻⁹ (so
    /// behind a feeder dropping nearly the whole bus voltage a held load can sit
    /// slightly under `least_v`, even at a negative voltage and negative power). On a
    /// retry, finite positive current limits are raised (see the module), every fed
    /// load must stay on, and every drawing load must have nonnegative power and, where
    /// it has a `least_v`, a computed load-end voltage of `(1 - 10⁻⁹)` of it. Currents
    /// at every bus bar add up to nothing within 10⁻¹² A plus 10⁻⁹ of them, and are
    /// written to the branch states. A network that cannot settle within those bounds
    /// is refused with [`SystemsError::Rejected`]. Nothing is changed when the input or
    /// the network is refused, and the same input gives the same bits.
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
