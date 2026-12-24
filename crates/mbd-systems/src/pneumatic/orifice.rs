//! Mass flow of a gas through an orifice or a valve: the isentropic nozzle.
//!
//! With the area `A`, the discharge coefficient `C_d`, the upstream pressure `p_u` and
//! temperature `T_u`, the downstream pressure `p_d`, the gas constant `R`, the ratio of
//! specific heats `γ` and the pressure ratio `r = p_d / p_u`:
//!
//! ```text
//! r* = (2 / (γ + 1))^(γ / (γ − 1))                               critical ratio
//!
//! r <= r*   ṁ = C_d A p_u √(γ / (R T_u)) (2 / (γ + 1))^((γ + 1) / (2 (γ − 1)))     choked
//! r >  r*   ṁ = C_d A p_u √(2 γ / ((γ − 1) R T_u) (r^(2/γ) − r^((γ + 1)/γ)))       subcritical
//! r =  1    ṁ = 0
//! ```
//!
//! The two branches meet at `r*` with the same value and the same (zero) slope. The
//! bracket of the subcritical branch is worked out as `r^(2/γ) (1 − r^((γ − 1)/γ))`, the
//! same number with less cancellation near `r = 1`.
//!
//! Near `r = 1` the flow goes as the square root of the pressure difference, so its
//! slope there has no bound. Two volumes joined by an orifice and stepped explicitly
//! therefore do not settle on one pressure exactly: they hunt about it by a difference
//! that falls with the square of the step.

use mbd_core::AmbientGas;

use super::ideal_gas;
use crate::error::{
    SystemsError, check_finite, check_non_negative, check_positive, check_unit_interval,
};

/// An orifice, or a valve at one opening.
///
/// A valve that moves is an orifice whose area the host sets each step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrificeSpec {
    /// Flow area, m²; zero for a shut valve.
    pub area_m2: f64,
    /// Discharge coefficient, 0 to 1: the share of the ideal nozzle flow that passes.
    pub discharge: f64,
}

impl OrificeSpec {
    /// Refuses an area that is negative or not finite, and a discharge coefficient
    /// outside 0 to 1.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_non_negative("orifice.area_m2", self.area_m2)?;
        check_unit_interval("orifice.discharge", self.discharge)?;
        Ok(())
    }
}

/// The pressure ratio, downstream over upstream, at and below which an orifice is
/// choked: `(2 / (γ + 1))^(γ / (γ − 1))`, about 0.53 for air.
pub fn critical_pressure_ratio(gas: &AmbientGas) -> Result<f64, SystemsError> {
    let (_, heat_ratio) = ideal_gas(gas)?;
    check_finite("orifice.critical_ratio", critical_ratio(heat_ratio))
}

/// Mass flow through an orifice from the upstream side to the downstream side, kg/s.
///
/// Compressible flow of an ideal gas through an isentropic nozzle of area `C_d A`:
/// choked when `downstream_pa / upstream_pa` is at or below
/// [`critical_pressure_ratio`], where the flow no longer depends on the downstream
/// pressure, and subcritical above it; zero when the two pressures are equal or the
/// area is zero.
///
/// ```text
/// choked        ṁ = C_d A p_u √(γ / (R T_u)) (2 / (γ + 1))^((γ + 1) / (2 (γ − 1)))
/// subcritical   ṁ = C_d A p_u √(2 γ / ((γ − 1) R T_u) (r^(2/γ) − r^((γ + 1)/γ)))
/// ```
///
/// When `downstream_pa` is the higher of the two the flow goes backwards and the result
/// is negative. The gas then comes from the downstream side, whose temperature this
/// function is not told: it works the size of the reverse flow out with `upstream_k`,
/// which is right only when both sides are at one temperature. Taking the downstream
/// state as the source is the caller's business; [`orifice_flow_between_kg_s`] does it
/// from the pressure and temperature of both sides.
pub fn orifice_flow_kg_s(
    spec: &OrificeSpec,
    upstream_pa: f64,
    upstream_k: f64,
    downstream_pa: f64,
    gas: &AmbientGas,
) -> Result<f64, SystemsError> {
    spec.validate()?;
    check_non_negative("orifice.upstream_pa", upstream_pa)?;
    check_positive("orifice.upstream_k", upstream_k)?;
    check_non_negative("orifice.downstream_pa", downstream_pa)?;
    let (gas_constant_j_kg_k, heat_ratio) = ideal_gas(gas)?;
    let source_k_j_kg = gas_constant_j_kg_k * upstream_k;
    let flow_kg_s = if upstream_pa > downstream_pa {
        nozzle_flow_kg_s(spec, upstream_pa, downstream_pa, source_k_j_kg, heat_ratio)
    } else if downstream_pa > upstream_pa {
        -nozzle_flow_kg_s(spec, downstream_pa, upstream_pa, source_k_j_kg, heat_ratio)
    } else {
        0.0
    };
    check_finite("orifice.flow_kg_s", flow_kg_s)
}

/// Mass flow through an orifice between two sides `a` and `b`, kg/s, positive from `a`
/// to `b`.
///
/// The side with the higher pressure is the source and its temperature is the one the
/// flow is worked out with; see [`orifice_flow_kg_s`] for the law. A positive result
/// leaves `a` at `a_k`, a negative one leaves `b` at `b_k`: that is the temperature to
/// give the flow where it enters the other side.
pub fn orifice_flow_between_kg_s(
    spec: &OrificeSpec,
    a_pa: f64,
    a_k: f64,
    b_pa: f64,
    b_k: f64,
    gas: &AmbientGas,
) -> Result<f64, SystemsError> {
    check_positive("orifice.a_k", a_k)?;
    check_positive("orifice.b_k", b_k)?;
    if b_pa > a_pa {
        Ok(-orifice_flow_kg_s(spec, b_pa, b_k, a_pa, gas)?)
    } else {
        orifice_flow_kg_s(spec, a_pa, a_k, b_pa, gas)
    }
}

/// Flow from `high_pa` down to `low_pa`, kg/s, for `high_pa > low_pa >= 0` and a source
/// of gas constant times temperature `source_k_j_kg`.
fn nozzle_flow_kg_s(
    spec: &OrificeSpec,
    high_pa: f64,
    low_pa: f64,
    source_k_j_kg: f64,
    heat_ratio: f64,
) -> f64 {
    let ratio = low_pa / high_pa;
    let flow_function = if ratio <= critical_ratio(heat_ratio) {
        choked_flow_function(heat_ratio)
    } else {
        subcritical_flow_function(ratio, heat_ratio)
    };
    spec.discharge * spec.area_m2 * high_pa * flow_function / libm::sqrt(source_k_j_kg)
}

/// `(2 / (γ + 1))^(γ / (γ − 1))`.
fn critical_ratio(heat_ratio: f64) -> f64 {
    libm::pow(2.0 / (heat_ratio + 1.0), heat_ratio / (heat_ratio - 1.0))
}

/// `√γ (2 / (γ + 1))^((γ + 1) / (2 (γ − 1)))`: the flow function of a choked nozzle.
fn choked_flow_function(heat_ratio: f64) -> f64 {
    libm::sqrt(heat_ratio)
        * libm::pow(
            2.0 / (heat_ratio + 1.0),
            (heat_ratio + 1.0) / (2.0 * (heat_ratio - 1.0)),
        )
}

/// `√(2 γ / (γ − 1) r^(2/γ) (1 − r^((γ − 1)/γ)))`: the flow function below choking.
fn subcritical_flow_function(ratio: f64, heat_ratio: f64) -> f64 {
    let head = (1.0 - libm::pow(ratio, (heat_ratio - 1.0) / heat_ratio)).max(0.0);
    libm::sqrt(2.0 * heat_ratio / (heat_ratio - 1.0) * libm::pow(ratio, 2.0 / heat_ratio) * head)
}
