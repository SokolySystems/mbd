//! Air under pressure: gas volumes, orifices and valves, and pressure regulators.
//!
//! These are the parts a manifold fed by several sources, a pressurised compartment with
//! outflow valves and a leak, a storage bottle, an inflatable boot or a blow-down bottle
//! are made of. The parts do not know each other; a host wires them, each step, in the
//! four steps of this recipe:
//!
#![doc = concat!("```\n", include_str!("pneumatic/recipe.rs"), "```")]
//!
//! A host lists the flows of its orifices with `orifice_flows`, adds one `Flow` for each
//! regulator, each leak to the outside and each supply from outside
//! ([`regulator_flow_kg_s`] and [`orifice_flow_kg_s`] give them), and calls
//! `step_volumes`. The tests of this crate compile and run the recipe as it stands here.
//!
//! Every flow enters one volume with the temperature it left another at, and no volume
//! gives more than [`gas_outflow_limit_kg`] allows, so a set keeps its mass and its
//! energy to rounding in every step, whatever its shape and whether a flow was cut
//! short or not. What crosses the outer boundary of the set is in the list of flows.
//!
//! The gas is an ideal gas with constant specific heats. Its kind is given by an
//! [`AmbientGas`](mbd_core::AmbientGas): the composition of that description gives the gas
//! constant and the ratio of specific heats, the latter at the temperature the description
//! itself has, so describe the gas near the temperature the system works at. The pressure
//! and density of the description are not read.
//!
//! The volumes are stepped explicitly. A step is good while the mass that passes through
//! a volume in one step is a small share of the mass it holds; a host with a small
//! volume between large openings takes shorter steps.

use mbd_core::AmbientGas;

use crate::error::{SystemsError, check_finite, check_positive};

mod orifice;
mod regulator;
mod volume;

#[cfg(test)]
mod tests;

pub use orifice::{
    OrificeSpec, critical_pressure_ratio, orifice_flow_between_kg_s, orifice_flow_kg_s,
};
pub use regulator::{RegulatorSpec, regulator_flow_kg_s};
pub use volume::{
    GAS_TEMPERATURE_CEILING_K, GAS_TEMPERATURE_FLOOR_K, GasVolumeSpec, GasVolumeState,
    GasVolumeStepOutput, gas_outflow_limit_kg, gas_pressure_pa, step_gas_volume,
};

/// Gas constant, J/(kg·K), and ratio of specific heats of `gas`, in that order.
///
/// Refuses a description with no gas in it: a vacuum has neither.
fn ideal_gas(gas: &AmbientGas) -> Result<(f64, f64), SystemsError> {
    let gas_constant_j_kg_k = check_positive(
        "pneumatic.gas_constant_j_kg_k",
        gas.specific_gas_constant_j_kg_k(),
    )?;
    let heat_ratio = check_finite("pneumatic.heat_ratio", gas.adiabatic_index())?;
    if heat_ratio <= 1.0 {
        return Err(SystemsError::InvalidParameter {
            field: "pneumatic.heat_ratio",
            value: heat_ratio,
        });
    }
    Ok((gas_constant_j_kg_k, heat_ratio))
}
