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
//!
//! The outflow of a step leaves at the temperature the step begins with, so a step
//! cannot take all the gas: every kilogram takes `c_p T` with it and the volume holds
//! `c_v T` for each. [`gas_outflow_limit_kg`] is the most one step takes. An outflow
//! beyond it is cut there, so the account above holds for every outflow a caller asks
//! for.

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
    /// Outflow that left over the step, kg/s: the outflow asked for, or less when it was
    /// cut short. A host that shares one outflow among several openings, or passes it on
    /// to another volume, uses this figure and not the one it asked for.
    pub outflow_kg_s: f64,
    /// True when the outflow asked for more gas than [`gas_outflow_limit_kg`] allows: the
    /// volume gave that much and no more. The mass and the energy of the step are kept
    /// all the same, with `outflow_kg_s` as what left.
    pub outflow_limited: bool,
    /// True when the energy of this step is not kept. Either the heat or the inflows of
    /// the step would have taken the temperature outside [`GAS_TEMPERATURE_FLOOR_K`] to
    /// [`GAS_TEMPERATURE_CEILING_K`], where it is held; or heat was given to, or taken
    /// from, a volume with no gas in it. An outflow alone never sets it.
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
/// [`step_gas_volume`] holds to the same limit: it cuts an outflow that asks for more,
/// and says so.
pub fn gas_outflow_limit_kg(state: &GasVolumeState, gas: &AmbientGas) -> Result<f64, SystemsError> {
    state.validate()?;
    let (_, heat_ratio) = ideal_gas(gas)?;
    Ok(outflow_limit_kg(state, heat_ratio))
}

/// `m (T − T_f) / (γ T − T_f)` for a state that passed its validation and `γ > 1`. The
/// divisor is then at least `(γ − 1) T_f`, and the share of the mass is worked out
/// first: it lies between 0 and `1 / γ`, so the product is finite and below the mass.
fn outflow_limit_kg(state: &GasVolumeState, heat_ratio: f64) -> f64 {
    let share = (state.temperature_k - GAS_TEMPERATURE_FLOOR_K)
        / (heat_ratio * state.temperature_k - GAS_TEMPERATURE_FLOOR_K);
    state.mass_kg * share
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
/// A step gives no more gas than [`gas_outflow_limit_kg`] allows, whatever enters in
/// the same step. An outflow that asks for more is cut to that limit, which leaves the
/// rest of the gas at [`GAS_TEMPERATURE_FLOOR_K`], and the result says so and tells
/// what left. Cut short or not, the mass and the energy the gas gains are the mass and
/// the energy that crossed the boundary, with the outflow of the result.
///
/// Heat can break that account, and the result says when it does. Heat that would take
/// the temperature outside [`GAS_TEMPERATURE_FLOOR_K`] to [`GAS_TEMPERATURE_CEILING_K`]
/// leaves it held at that limit, and so does an inflow given at a temperature far
/// outside them. Heat given to a volume that holds no gas and receives none is not
/// kept. A step of zero length changes nothing.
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

    // The gas the rest of the step starts from. An outflow within the limit leaves at
    // the temperature of the volume, in the balance below. One beyond the limit is cut
    // to it and taken first: by the definition of the limit that leaves the rest of the
    // gas at the floor temperature, to which the inflows and the heat are then added.
    let limit_kg = outflow_limit_kg(state, heat_ratio);
    let outflow_limited = dt_s * outflow_kg_s > limit_kg;
    let (held_kg, held_k, leaving_kg_s, given_kg_s) = if outflow_limited {
        let rest_kg = state.mass_kg - limit_kg;
        (rest_kg, GAS_TEMPERATURE_FLOOR_K, 0.0, limit_kg / dt_s)
    } else {
        let held_k = state.temperature_k;
        (state.mass_kg, held_k, outflow_kg_s, outflow_kg_s)
    };

    let net_kg_s = inflow_kg_s - leaving_kg_s;
    let mass_kg = check_finite("gas_volume.mass_kg", held_kg + dt_s * net_kg_s)?;
    if mass_kg <= 0.0 {
        // No gas was held and none came in: there is nothing for the heat to warm.
        state.mass_kg = 0.0;
        return Ok(GasVolumeStepOutput {
            outflow_kg_s: given_kg_s,
            outflow_limited,
            temperature_limited: heat_w != 0.0,
        });
    }

    let specific_heat_v_j_kg_k = gas_constant_j_kg_k / (heat_ratio - 1.0);
    let enthalpy_kg_k_s = inflow_kg_k_s - leaving_kg_s * held_k;
    let heating_kg_k_s =
        heat_ratio * enthalpy_kg_k_s - net_kg_s * held_k + heat_w / specific_heat_v_j_kg_k;
    // Only heat that is taken, or an inflow colder than the model allows, can carry the
    // gas below the floor.
    let can_fall =
        heat_w < 0.0 || heat_ratio * inflow_kg_k_s < inflow_kg_s * GAS_TEMPERATURE_FLOOR_K;
    let (temperature_k, temperature_limited) =
        limit_temperature(held_k + dt_s * heating_kg_k_s / mass_kg, can_fall);
    state.mass_kg = mass_kg;
    state.temperature_k = temperature_k;
    Ok(GasVolumeStepOutput {
        outflow_kg_s: given_kg_s,
        outflow_limited,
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

/// Holds a temperature inside the limits of the model; the flag tells that the energy
/// of the step was not kept for it.
///
/// `can_fall` tells whether the heat and the inflows of the step can carry the gas
/// below the floor at all. When they cannot, an outflow within its limit leaves the gas
/// at or above the floor, so a figure a hair below it is the rounding of that limit and
/// not lost energy.
fn limit_temperature(temperature_k: f64, can_fall: bool) -> (f64, bool) {
    if temperature_k > GAS_TEMPERATURE_CEILING_K {
        (GAS_TEMPERATURE_CEILING_K, true)
    } else if temperature_k >= GAS_TEMPERATURE_FLOOR_K {
        (temperature_k, false)
    } else {
        (
            GAS_TEMPERATURE_FLOOR_K,
            can_fall || !temperature_k.is_finite(),
        )
    }
}
