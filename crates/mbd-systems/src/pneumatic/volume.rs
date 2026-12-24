//! A rigid volume of ideal gas with constant specific heats.
//!
//! State: the mass `m` and the temperature `T` of the gas. With the volume `V`, the gas
//! constant `R`, the ratio of specific heats `γ`, `c_v = R / (γ − 1)` and `c_p = γ c_v`:
//!
//! ```text
//! p V = m R T                                              gas law
//! dm/dt = Σ ṁ_i − ṁ_out                                    mass
//! d(m c_v T)/dt = c_p (Σ ṁ_i T_i − ṁ_out T) + Q            energy, constant volume
//! ```
//!
//! Each inflow `ṁ_i` brings the enthalpy of its own temperature `T_i`; the outflow takes
//! the enthalpy of the volume's temperature; `Q` is the heat given to the gas. No work is
//! done on a rigid wall. One step of length `dt` takes every rate as constant and the
//! outflow at the temperature the volume has when the step begins:
//!
//! ```text
//! m' = m + dt (Σ ṁ_i − ṁ_out)
//! T' = T + dt (γ (Σ ṁ_i T_i − ṁ_out T) − (Σ ṁ_i − ṁ_out) T + Q / c_v) / m'
//! ```
//!
//! which is the energy equation written for the rise of temperature: multiplied out,
//! `m' c_v T' = m c_v T + dt (c_p (Σ ṁ_i T_i − ṁ_out T) + Q)`, so the energy the step
//! adds is the energy that crossed the boundary, to rounding. Written this way a volume
//! whose inflow and outflow are equal and at its own temperature keeps its state bit for
//! bit. Two limits follow from the same lines: an adiabatic outflow cools the gas along
//! `T ∝ m^(γ − 1)`, and an empty volume filled from a supply at `T_s` ends at `γ T_s`.

use mbd_core::AmbientGas;

use super::ideal_gas;
use crate::error::{SystemsError, check_finite, check_non_negative, check_positive};

/// Lowest temperature a gas volume may have, K.
///
/// The model has no meaning near it; the limit only keeps a step that is too long for its
/// volume from leaving a temperature that is zero, negative or not a number.
pub const GAS_TEMPERATURE_FLOOR_K: f64 = 1.0;

/// Highest temperature a gas volume may have, K.
///
/// The model has no meaning near it; the limit only keeps heat given to a nearly empty
/// volume from leaving a temperature that is not finite.
pub const GAS_TEMPERATURE_CEILING_K: f64 = 1.0e4;

/// A rigid volume that holds gas: a bottle, a manifold, a compartment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GasVolumeSpec {
    /// Volume, m³.
    pub volume_m3: f64,
}

impl GasVolumeSpec {
    /// Refuses a volume that is not finite and positive.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("gas_volume.volume_m3", self.volume_m3)?;
        Ok(())
    }
}

/// The gas a volume holds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GasVolumeState {
    /// Mass of gas, kg; zero for an empty volume.
    pub mass_kg: f64,
    /// Temperature of the gas, K. An empty volume keeps the temperature it last had.
    pub temperature_k: f64,
}

impl GasVolumeState {
    /// The state of a volume filled to `pressure_pa` at `temperature_k`, by the gas law.
    pub fn at_pressure(
        spec: &GasVolumeSpec,
        pressure_pa: f64,
        temperature_k: f64,
        gas_constant_j_kg_k: f64,
    ) -> Result<Self, SystemsError> {
        spec.validate()?;
        check_non_negative("gas_volume.pressure_pa", pressure_pa)?;
        check_temperature(temperature_k)?;
        check_positive("gas_volume.gas_constant_j_kg_k", gas_constant_j_kg_k)?;
        let mass_kg = check_finite(
            "gas_volume.mass_kg",
            pressure_pa * spec.volume_m3 / (gas_constant_j_kg_k * temperature_k),
        )?;
        Ok(Self {
            mass_kg,
            temperature_k,
        })
    }

    /// Refuses a mass that is negative or not finite, and a temperature outside
    /// [`GAS_TEMPERATURE_FLOOR_K`] to [`GAS_TEMPERATURE_CEILING_K`].
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_non_negative("gas_volume.mass_kg", self.mass_kg)?;
        check_temperature(self.temperature_k)?;
        Ok(())
    }
}

/// What one step of a gas volume did.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GasVolumeStepOutput {
    /// Outflow that left over the step, kg/s: the outflow asked for, or less when the
    /// volume ran empty. A host that shares one outflow among several openings, or passes
    /// it on to another volume, uses this figure and not the one it asked for.
    pub outflow_kg_s: f64,
    /// True when the outflow asked for more gas than there was: the volume gave what it
    /// held and what entered during the step, and is now empty.
    pub outflow_limited: bool,
    /// True when the temperature was held at [`GAS_TEMPERATURE_FLOOR_K`] or
    /// [`GAS_TEMPERATURE_CEILING_K`]: the step was too long for the gas the volume holds,
    /// and the energy of this step is not kept.
    pub temperature_limited: bool,
}

/// Pressure of the gas in a volume by the ideal gas law, Pa: `p = m R T / V`.
pub fn gas_pressure_pa(
    spec: &GasVolumeSpec,
    state: &GasVolumeState,
    gas_constant_j_kg_k: f64,
) -> Result<f64, SystemsError> {
    spec.validate()?;
    state.validate()?;
    check_positive("gas_volume.gas_constant_j_kg_k", gas_constant_j_kg_k)?;
    check_finite(
        "gas_volume.pressure_pa",
        state.mass_kg * gas_constant_j_kg_k * state.temperature_k / spec.volume_m3,
    )
}

/// The most gas a volume can give in one step, kg.
///
/// Every kilogram that leaves takes the enthalpy `c_p T` with it, and the volume holds
/// the energy `c_v T` for every kilogram, so a step cannot take all the gas: the energy
/// runs out first. The most a step can take is what leaves the rest of the gas at
/// [`GAS_TEMPERATURE_FLOOR_K`], `T_f`:
///
/// ```text
/// c_v m T − c_p Δm T = c_v (m − Δm) T_f     so     Δm = m (T − T_f) / (γ T − T_f)
/// ```
///
/// which is just under `m / γ`, five sevenths of the gas for air. It is nothing for an
/// empty volume and for one at the floor temperature.
///
/// The limit is a mass and not a rate: it does not depend on the length of the step. It
/// does not count what enters the volume during the step either, so a host can ask
/// every volume of a set for its limit before it steps any of them, and cut the flows
/// that would take more: see the recipe in the [module text](crate::pneumatic).
pub fn gas_outflow_limit_kg(state: &GasVolumeState, gas: &AmbientGas) -> Result<f64, SystemsError> {
    state.validate()?;
    let (_, heat_ratio) = ideal_gas(gas)?;
    check_finite(
        "gas_volume.outflow_limit_kg",
        outflow_limit_kg(state, heat_ratio),
    )
}

/// `m (T − T_f) / (γ T − T_f)` for a state that passed its validation and `γ > 1`: the
/// divisor is then at least `(γ − 1) T_f`.
fn outflow_limit_kg(state: &GasVolumeState, heat_ratio: f64) -> f64 {
    state.mass_kg * (state.temperature_k - GAS_TEMPERATURE_FLOOR_K)
        / (heat_ratio * state.temperature_k - GAS_TEMPERATURE_FLOOR_K)
}

/// Advances a gas volume by `dt_s`, keeping mass and energy.
///
/// `inflows` are the flows that enter, each `(kg/s, K)` with the temperature it arrives
/// at; `outflow_kg_s` is the sum of what leaves, at the temperature the volume has when
/// the step begins; `heat_w` is the heat given to the gas (negative when it is taken).
/// With `c_v = R / (γ − 1)` of `gas`:
///
/// ```text
/// m' = m + dt (Σ ṁ_i − ṁ_out)
/// T' = T + dt (γ (Σ ṁ_i T_i − ṁ_out T) − (Σ ṁ_i − ṁ_out) T + Q / c_v) / m'
/// ```
///
/// The mass never goes below zero: an outflow that asks for more than the volume holds
/// and receives in the step takes that much, leaves the volume empty at the temperature
/// it had, and the result says so. Heat given to an empty volume is not kept. A step of
/// zero length changes nothing.
///
/// The step is explicit: it is good while the mass that leaves in one step is well below
/// `1 / γ` of the mass held. Beyond that the temperature is held inside its limits and
/// the result says so.
///
/// Nothing is changed when the input is refused.
pub fn step_gas_volume(
    spec: &GasVolumeSpec,
    state: &mut GasVolumeState,
    inflows: &[(f64, f64)],
    outflow_kg_s: f64,
    heat_w: f64,
    gas: &AmbientGas,
    dt_s: f64,
) -> Result<GasVolumeStepOutput, SystemsError> {
    spec.validate()?;
    state.validate()?;
    let (gas_constant_j_kg_k, heat_ratio) = ideal_gas(gas)?;
    check_non_negative("gas_volume.outflow_kg_s", outflow_kg_s)?;
    check_finite("gas_volume.heat_w", heat_w)?;
    check_non_negative("gas_volume.dt_s", dt_s)?;
    let (inflow_kg_s, inflow_kg_k_s) = sum_inflows(inflows)?;
    if dt_s == 0.0 {
        return Ok(GasVolumeStepOutput {
            outflow_kg_s,
            outflow_limited: false,
            temperature_limited: false,
        });
    }

    let net_kg_s = inflow_kg_s - outflow_kg_s;
    let mass_kg = check_finite("gas_volume.mass_kg", state.mass_kg + dt_s * net_kg_s)?;
    if mass_kg <= 0.0 {
        let available_kg_s = state.mass_kg / dt_s + inflow_kg_s;
        state.mass_kg = 0.0;
        return Ok(GasVolumeStepOutput {
            outflow_kg_s: outflow_kg_s.min(available_kg_s),
            outflow_limited: outflow_kg_s > available_kg_s,
            temperature_limited: false,
        });
    }

    let specific_heat_v_j_kg_k = gas_constant_j_kg_k / (heat_ratio - 1.0);
    let enthalpy_kg_k_s = inflow_kg_k_s - outflow_kg_s * state.temperature_k;
    let heating_kg_k_s = heat_ratio * enthalpy_kg_k_s - net_kg_s * state.temperature_k
        + heat_w / specific_heat_v_j_kg_k;
    let (temperature_k, temperature_limited) =
        limit_temperature(state.temperature_k + dt_s * heating_kg_k_s / mass_kg);
    state.mass_kg = mass_kg;
    state.temperature_k = temperature_k;
    Ok(GasVolumeStepOutput {
        outflow_kg_s,
        outflow_limited: false,
        temperature_limited,
    })
}

/// Total inflow, kg/s, and the sum of each inflow times its temperature, kg·K/s.
fn sum_inflows(inflows: &[(f64, f64)]) -> Result<(f64, f64), SystemsError> {
    let mut inflow_kg_s = 0.0;
    let mut inflow_kg_k_s = 0.0;
    for &(flow_kg_s, temperature_k) in inflows {
        check_non_negative("gas_volume.inflow_kg_s", flow_kg_s)?;
        check_positive("gas_volume.inflow_temperature_k", temperature_k)?;
        inflow_kg_s += flow_kg_s;
        inflow_kg_k_s += flow_kg_s * temperature_k;
    }
    check_finite("gas_volume.inflow_kg_s", inflow_kg_s)?;
    check_finite("gas_volume.inflow_temperature_k", inflow_kg_k_s)?;
    Ok((inflow_kg_s, inflow_kg_k_s))
}

/// Refuses a temperature that is not a number or lies outside the limits of the model.
fn check_temperature(temperature_k: f64) -> Result<f64, SystemsError> {
    if (GAS_TEMPERATURE_FLOOR_K..=GAS_TEMPERATURE_CEILING_K).contains(&temperature_k) {
        Ok(temperature_k)
    } else {
        Err(SystemsError::InvalidParameter {
            field: "gas_volume.temperature_k",
            value: temperature_k,
        })
    }
}

/// Holds a temperature inside the limits of the model; the flag tells that it had to.
fn limit_temperature(temperature_k: f64) -> (f64, bool) {
    if temperature_k > GAS_TEMPERATURE_CEILING_K {
        (GAS_TEMPERATURE_CEILING_K, true)
    } else if temperature_k >= GAS_TEMPERATURE_FLOOR_K {
        (temperature_k, false)
    } else {
        (GAS_TEMPERATURE_FLOOR_K, true)
    }
}
