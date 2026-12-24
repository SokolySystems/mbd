//! A battery with a terminal voltage: an open-circuit voltage that follows its charge
//! behind an internal resistance that rises as the charge falls and as it gets cold.
//!
//! It stands beside a direct-current network and is stepped around the solve. Before
//! it, [`battery_terminal`] gives the network the battery as a [`SourceTerminal`]; after it,
//! [`step_battery_circuit`] takes the current the network found, counts the charge in
//! ampere-hours and warms the battery by `I²R` against a cooling conductance to the
//! ambient. The temperature is the battery's own state, so an overheat shows without a
//! thermal network; with one, the heat of the output is a load on it.

use mbd_airdata::PiecewiseLinear;
use mbd_core::{ComponentId, FaultState};

use super::network::{BranchId, SourceTerminal};
use crate::error::{SystemsError, check_finite, check_non_negative, check_positive};

const SECONDS_PER_HOUR: f64 = 3600.0;

/// Temperature at and above which the internal resistance is what its table says, K
/// (25 °C).
pub const BATTERY_REFERENCE_TEMPERATURE_K: f64 = 298.15;

/// A battery as a circuit element.
///
/// The two tables are read by the share of charge, `charge_ah / capacity_ah` from 0 to
/// 1, and hold their end values outside their points.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryCircuitSpec {
    /// Component the battery belongs to.
    pub component: ComponentId,
    /// Charge of the full battery, A·h.
    pub capacity_ah: f64,
    /// Voltage with no current against the share of charge, V; never negative.
    pub open_circuit_v: PiecewiseLinear,
    /// Internal resistance at [`BATTERY_REFERENCE_TEMPERATURE_K`] against the share of
    /// charge, ohm; above zero at every point.
    pub resistance_ohm: PiecewiseLinear,
    /// Rise of the internal resistance, as a share of its table value, for each kelvin
    /// the battery is below [`BATTERY_REFERENCE_TEMPERATURE_K`], 1/K.
    pub cold_resistance_per_k: f64,
    /// Share of the charging current that is stored, above 0 and up to 1.
    pub charge_efficiency: f64,
    /// Heat capacity of the battery, J/K.
    pub heat_capacity_j_k: f64,
}

impl BatteryCircuitSpec {
    /// Refuses figures and table points that are not finite or are out of their
    /// physical range.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("battery_circuit.capacity_ah", self.capacity_ah)?;
        for &(_, volt) in self.open_circuit_v.points() {
            check_non_negative("battery_circuit.open_circuit_v", volt)?;
        }
        for &(_, ohm) in self.resistance_ohm.points() {
            check_positive("battery_circuit.resistance_ohm", ohm)?;
        }
        check_non_negative(
            "battery_circuit.cold_resistance_per_k",
            self.cold_resistance_per_k,
        )?;
        if !self.charge_efficiency.is_finite()
            || self.charge_efficiency <= 0.0
            || self.charge_efficiency > 1.0
        {
            return Err(SystemsError::InvalidParameter {
                field: "battery_circuit.charge_efficiency",
                value: self.charge_efficiency,
            });
        }
        check_positive("battery_circuit.heat_capacity_j_k", self.heat_capacity_j_k)?;
        Ok(())
    }
}

/// What a battery carries from one step to the next.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryCircuitState {
    /// Charge it holds, A·h, from zero to the capacity.
    pub charge_ah: f64,
    /// Temperature of the battery, K.
    pub temperature_k: f64,
    /// Fault of the battery. `StuckOff` and `Jammed` open it: it gives and takes
    /// nothing. `ShortCircuit` shorts it inside: it shows no voltage, loads its bus
    /// bar through its internal resistance and burns its own charge as heat.
    /// `Degraded` divides the internal resistance by its efficiency, and opens the
    /// battery at an efficiency of zero. The other faults leave it as it is.
    pub fault: FaultState,
}

impl BatteryCircuitState {
    /// A full battery without fault at `temperature_k`.
    pub fn full(spec: &BatteryCircuitSpec, temperature_k: f64) -> Self {
        Self {
            charge_ah: spec.capacity_ah,
            temperature_k,
            fault: FaultState::Nominal,
        }
    }

    /// Share of charge, from 0.0 to 1.0.
    pub fn state_of_charge(&self, spec: &BatteryCircuitSpec) -> f64 {
        if spec.capacity_ah > 0.0 {
            (self.charge_ah / spec.capacity_ah).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    /// Refuses a charge below zero or above the capacity of `spec`, a temperature that
    /// is not above zero, and a fault with figures out of range.
    pub fn validate(&self, spec: &BatteryCircuitSpec) -> Result<(), SystemsError> {
        check_non_negative("battery_circuit.charge_ah", self.charge_ah)?;
        if self.charge_ah > spec.capacity_ah {
            return Err(SystemsError::InvalidParameter {
                field: "battery_circuit.charge_ah",
                value: self.charge_ah,
            });
        }
        check_positive("battery_circuit.temperature_k", self.temperature_k)?;
        self.fault.validate()?;
        Ok(())
    }
}

/// What a battery did in one step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryCircuitOutput {
    /// Voltage at its posts with the current of the step, V, from the charge and the
    /// temperature it had when the step began: what [`battery_terminal`] gave the
    /// network for the same instant.
    pub terminal_v: f64,
    /// Heat made inside the battery, W.
    pub heat_w: f64,
}

/// The battery as its bus bar sees it now, on the feeder `branch`.
///
/// A battery with charge has no current limit and accepts current. An empty one gives
/// nothing and can only take. An open one neither gives nor takes, and one shorted
/// inside is a resistance to the reference.
pub fn battery_terminal(
    spec: &BatteryCircuitSpec,
    state: &BatteryCircuitState,
    branch: BranchId,
) -> Result<SourceTerminal, SystemsError> {
    spec.validate()?;
    state.validate(spec)?;
    let resistance_ohm = internal_resistance_ohm(spec, state);
    if is_open(state.fault) {
        return Ok(SourceTerminal {
            branch,
            open_circuit_v: 0.0,
            resistance_ohm,
            limit_a: 0.0,
            accepts_current: false,
        });
    }
    if is_shorted(state.fault) {
        return Ok(SourceTerminal {
            branch,
            open_circuit_v: 0.0,
            resistance_ohm,
            limit_a: 0.0,
            accepts_current: true,
        });
    }
    Ok(SourceTerminal {
        branch,
        open_circuit_v: spec.open_circuit_v.eval(state.state_of_charge(spec)),
        resistance_ohm,
        limit_a: if state.charge_ah > 0.0 {
            SourceTerminal::NO_LIMIT_A
        } else {
            0.0
        },
        accepts_current: true,
    })
}

/// Takes the current the network found, positive out of the battery's positive post,
/// for `dt_s`.
///
/// The charge falls by `current_a · dt_s / 3600` on discharge and rises by the
/// charging current times `charge_efficiency`, between zero and the capacity. The heat
/// is `current_a² · R` with the resistance of the beginning of the step, and the
/// temperature follows `C · dT/dt = heat − cooling_w_k · (T − ambient_k)`, the loss
/// taken at the temperature of the end of the step so that any `dt_s` is stable.
pub fn step_battery_circuit(
    spec: &BatteryCircuitSpec,
    state: &mut BatteryCircuitState,
    current_a: f64,
    ambient_k: f64,
    cooling_w_k: f64,
    dt_s: f64,
) -> Result<BatteryCircuitOutput, SystemsError> {
    spec.validate()?;
    state.validate(spec)?;
    check_finite("battery_circuit.current_a", current_a)?;
    check_positive("battery_circuit.ambient_k", ambient_k)?;
    check_non_negative("battery_circuit.cooling_w_k", cooling_w_k)?;
    check_non_negative("battery_circuit.dt_s", dt_s)?;

    let ohm = internal_resistance_ohm(spec, state);
    let source_v = spec.open_circuit_v.eval(state.state_of_charge(spec));
    // Current through the cells, and what the posts show.
    let (cell_a, terminal_v, heat_w) = if is_open(state.fault) {
        (0.0, 0.0, 0.0)
    } else if is_shorted(state.fault) {
        let inside_a = if state.charge_ah > 0.0 {
            source_v / ohm
        } else {
            0.0
        };
        (
            inside_a,
            0.0,
            (inside_a * inside_a + current_a * current_a) * ohm,
        )
    } else {
        (
            current_a,
            source_v - current_a * ohm,
            current_a * current_a * ohm,
        )
    };

    let drawn_ah = cell_a * dt_s / SECONDS_PER_HOUR;
    let stored_ah = if drawn_ah >= 0.0 {
        -drawn_ah
    } else {
        -drawn_ah * spec.charge_efficiency
    };
    let charge_ah = (state.charge_ah + stored_ah).clamp(0.0, spec.capacity_ah);
    let net_w = heat_w - cooling_w_k * (state.temperature_k - ambient_k);
    let temperature_k =
        state.temperature_k + dt_s * net_w / (spec.heat_capacity_j_k + dt_s * cooling_w_k);
    let finite = charge_ah.is_finite()
        && temperature_k.is_finite()
        && terminal_v.is_finite()
        && heat_w.is_finite();
    if !finite {
        // Only a current or a step too large for the arithmetic comes to this.
        return Err(SystemsError::InvalidParameter {
            field: "battery_circuit.current_a",
            value: current_a,
        });
    }
    state.charge_ah = charge_ah;
    state.temperature_k = temperature_k;
    Ok(BatteryCircuitOutput { terminal_v, heat_w })
}

/// Internal resistance now, ohm: the table value at the share of charge, raised for
/// each kelvin below the reference and divided by the efficiency of a degraded
/// battery.
fn internal_resistance_ohm(spec: &BatteryCircuitSpec, state: &BatteryCircuitState) -> f64 {
    let cold_k = (BATTERY_REFERENCE_TEMPERATURE_K - state.temperature_k).max(0.0);
    let ohm = spec.resistance_ohm.eval(state.state_of_charge(spec))
        * (1.0 + spec.cold_resistance_per_k * cold_k);
    match state.fault {
        FaultState::Degraded { efficiency } if efficiency > 0.0 => ohm / efficiency,
        _ => ohm,
    }
}

/// Whether the fault leaves the battery open inside.
fn is_open(fault: FaultState) -> bool {
    matches!(fault, FaultState::StuckOff | FaultState::Jammed)
        || matches!(fault, FaultState::Degraded { efficiency } if efficiency <= 0.0)
}

/// Whether the fault shorts the battery inside.
fn is_shorted(fault: FaultState) -> bool {
    matches!(fault, FaultState::ShortCircuit)
}
