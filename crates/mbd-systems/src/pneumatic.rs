//! Air under pressure: gas volumes, orifices and valves, and pressure regulators.
//!
//! These are the parts a manifold fed by several sources, a pressurised compartment with
//! outflow valves and a leak, a storage bottle, an inflatable boot or a blow-down bottle
//! are made of. The parts do not know each other; a host wires them, each step:
//!
//! 1. read the pressure of every volume with [`gas_pressure_pa`];
//! 2. work out the flow of every orifice, valve and regulator from those pressures with
//!    [`orifice_flow_kg_s`], [`orifice_flow_between_kg_s`] and [`regulator_flow_kg_s`];
//! 3. step every volume with [`step_gas_volume`], giving it the flows that enter it, each
//!    with the temperature of the volume it left, and the sum of the flows that leave it.
//!
//! What leaves one volume at its temperature enters the next with that temperature, so
//! mass and energy are kept over the whole set whatever its shape.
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
    GasVolumeStepOutput, gas_pressure_pa, step_gas_volume,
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
