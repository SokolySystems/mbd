//! What opens and closes the branches of a direct-current network: thermal circuit
//! breakers and contactors.
//!
//! Neither knows the network. A host reads the current of a breaker's branch from the
//! last solution, steps the breaker with it, and writes `closed` back with
//! `ElectricalNetwork::set_closed` before the next solve; it steps a contactor with the
//! voltage that stands on its coil and does the same.

use super::network::BranchId;
use crate::error::{
    SystemsError, check_finite, check_non_negative, check_positive, check_unit_interval,
};

/// A thermal circuit breaker on one branch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BreakerSpec {
    /// The branch it opens.
    pub branch: BranchId,
    /// Current it carries for ever without tripping, A.
    pub rating_a: f64,
    /// Time in which a cold breaker left without current would lose a heat of one, s.
    /// At `n` times the rating a cold breaker trips after `heat_time_s / (n² − 1)`.
    pub heat_time_s: f64,
}

impl BreakerSpec {
    /// Refuses a rating or a heat time that is not finite and above zero.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("breaker.rating_a", self.rating_a)?;
        check_positive("breaker.heat_time_s", self.heat_time_s)?;
        Ok(())
    }
}

/// Switch and heat of a breaker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BreakerState {
    /// Whether it passes current.
    pub closed: bool,
    /// Whether it opened by itself and has not been reset since.
    pub tripped: bool,
    /// Heat of its element, from 0.0 (cold) to 1.0, at which it trips.
    pub heat: f64,
}

impl Default for BreakerState {
    /// A cold breaker pushed in.
    fn default() -> Self {
        Self {
            closed: true,
            tripped: false,
            heat: 0.0,
        }
    }
}

/// Heats or cools a breaker for `dt_s` with `current_a` in its branch; true when it
/// trips in this step.
///
/// The heat moves by `dt_s / heat_time_s · ((current_a / rating_a)² − 1)`: up above
/// the rating, down below it, and never under zero. At 1.0 a closed breaker opens and
/// stays out until [`reset_breaker`]. An open breaker carries nothing, whatever `current_a`
/// says, and cools. A short far above the rating trips it in one step.
///
/// Only an overload leaves heat: after an hour just under its rating a breaker trips no
/// sooner than a cold one.
pub fn step_breaker(
    spec: &BreakerSpec,
    state: &mut BreakerState,
    current_a: f64,
    dt_s: f64,
) -> Result<bool, SystemsError> {
    spec.validate()?;
    check_unit_interval("breaker.heat", state.heat)?;
    check_finite("breaker.current_a", current_a)?;
    check_non_negative("breaker.dt_s", dt_s)?;
    if state.tripped {
        state.closed = false;
    }
    if dt_s <= 0.0 {
        return Ok(false);
    }
    let over = if state.closed {
        current_a / spec.rating_a
    } else {
        0.0
    };
    let heat = state.heat + dt_s / spec.heat_time_s * (over * over - 1.0);
    if heat.is_nan() {
        // Only a step or a current too large for the arithmetic comes to this.
        return Err(SystemsError::InvalidParameter {
            field: "breaker.current_a",
            value: current_a,
        });
    }
    state.heat = heat.clamp(0.0, 1.0);
    if state.closed && state.heat >= 1.0 {
        state.closed = false;
        state.tripped = true;
        return Ok(true);
    }
    Ok(false)
}

/// Pulls a breaker out by hand. It keeps its heat and is not tripped by this.
pub fn pull_breaker(state: &mut BreakerState) {
    state.closed = false;
}

/// Pushes a breaker in by hand, tripped or pulled. It keeps its heat, so one reset
/// onto the overload that tripped it trips again at once.
pub fn reset_breaker(state: &mut BreakerState) {
    state.closed = true;
    state.tripped = false;
}

/// A contactor or relay on one branch, closed by a coil.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactorSpec {
    /// The branch it closes.
    pub branch: BranchId,
    /// Least coil voltage that closes it, V.
    pub pull_in_v: f64,
    /// Coil voltage below which a closed one falls out, V; no more than `pull_in_v`.
    pub drop_out_v: f64,
}

impl ContactorSpec {
    /// Refuses voltages that are not finite, a pull-in voltage that is not above zero
    /// and a drop-out voltage below zero or above the pull-in voltage.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("contactor.pull_in_v", self.pull_in_v)?;
        check_non_negative("contactor.drop_out_v", self.drop_out_v)?;
        if self.drop_out_v > self.pull_in_v {
            return Err(SystemsError::InvalidParameter {
                field: "contactor.drop_out_v",
                value: self.drop_out_v,
            });
        }
        Ok(())
    }
}

/// Position of a contactor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ContactorState {
    /// Whether it is closed.
    pub closed: bool,
}

/// Moves a contactor to where its coil holds it.
///
/// Without the command it is open. With it, an open contactor closes when `coil_v`
/// reaches `pull_in_v`, and a closed one stays closed until `coil_v` falls below
/// `drop_out_v`: it holds through a sag that would not have closed it, and a flat
/// battery cannot close its own relay.
///
/// With its coil on the bus bar it loads, a contactor can chatter, as a real one does:
/// closed, it pulls the coil below `drop_out_v`; open, the voltage comes back and
/// closes it again. It moves at most once in each call, so it chatters at the rate of
/// the calls. A host that wants another rate calls this no more often than the
/// contactor can move, or takes the command away when it falls out.
pub fn step_contactor(
    spec: &ContactorSpec,
    state: &mut ContactorState,
    coil_v: f64,
    commanded: bool,
) -> Result<(), SystemsError> {
    spec.validate()?;
    check_finite("contactor.coil_v", coil_v)?;
    let holds = if state.closed {
        coil_v >= spec.drop_out_v
    } else {
        coil_v >= spec.pull_in_v
    };
    state.closed = commanded && holds;
    Ok(())
}
