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
//! [`mbd_core::AmbientGas`]: the composition of that description gives the gas
//! constant and the ratio of specific heats, the latter at the temperature the description
//! itself has, so describe the gas near the temperature the system works at. The pressure
//! and density of the description are not read.
//!
//! # The step
//!
//! The volumes are stepped explicitly: the flows of a step are worked out from the
//! pressures it begins with and held for the whole of it. What that costs is known.
//!
//! A volume gives at most [`gas_outflow_limit_kg`] in one step, a little under `1 / γ`
//! of its gas, however long the step is. The recipe cuts a flow that asks for more and
//! says so. The set keeps its account then, but it is stepped too slowly to follow that
//! volume.
//!
//! An orifice whose two sides come to one pressure hunts about it. The flow goes as
//! the square root of the pressure difference, which answers a small difference with a
//! large flow, so a step carries the difference past zero and the next carries it back.
//! The two sides end [`orifice_hunt_pa`] apart, now one way and now the other, and the
//! flow turns round in every step. No step is short enough to end this, but the hunt
//! goes with the square of the step: the step that keeps it at a pressure `δ` is
//! `dt √(δ / hunt)`. How little gas moves in a step is no measure of it. Twenty litres
//! at 300 kPa and 450 K behind an orifice of 5 cm² with a discharge of 0.8, stepped at
//! 1/60 s, move 2 % of their gas in a step and hunt by 4.2 kPa. Openings between the
//! same two sides hunt as one with the sum of their `C_d A`: two such orifices hunt four
//! times as far as one.
//!
//! A volume that passes a flow comes to rest where what enters it is what leaves it,
//! if the step is short enough. A flow `ṁ` of gas at the temperature `T` raises the
//! pressure of a volume `V` by `dt γ R T ṁ / V` in a step where it enters, and lowers
//! it by as much where it leaves. So one step multiplies a small departure of the
//! pressure `p` of the volume from its rest by
//!
//! ```text
//! 1 − S        S = (dt γ R / V) Σ T |∂ṁ / ∂p|
//! ```
//!
//! summed over the flows of the volume that depend on its pressure. An orifice with
//! the difference `Δ` across it adds `√(hunt / Δ)` to `S`, with [`orifice_hunt_pa`]
//! worked out for this volume alone and `Δ` small against the pressure; a flow that
//! does not depend on `p` adds nothing. While the far sides of the orifices are held,
//! the departure dies away when `S < 2`, without passing the rest when `S <= 1`, and
//! grows when `S > 2`: the volume then hunts although it has a flow to pass.
//!
//! That is so while the volume can give what leaves it at rest. All that leaves in one
//! step, a draw that `S` does not see included, has to stay within
//! [`gas_outflow_limit_kg`]. If it does not, every step cuts it short and says so, and
//! the volume settles at another pressure, above the rest, with its account kept. Small
//! differences across the outlets leave this far away. A choked outlet does not: what
//! passes it in one step is `S / γ` of the gas, so the limit, just under `1 / γ`, is met
//! just under `S = 1`. Behind outlets with a large difference the rule is `S < 1`.
//!
//! A regulator is such a flow of the volume it feeds while it is in its band or held
//! back by its supply. Its `|∂ṁ / ∂p|` is `full_flow / band` and its `T` is that of the
//! gas it passes, `T_u` of the supply side, so it adds
//!
//! ```text
//! dt γ R T_u full_flow / (V band)
//! ```
//!
//! to `S`: the band of [`RegulatorSpec::band_pa`] is the one that makes this term 1.
//!
//! Where the far sides are volumes that move as well, the departures work on each
//! other and `S < 2` for each is not enough. A flow through an orifice with a small
//! difference across it depends on that difference alone, so it answers the pressure
//! of the far side as it answers that of the near side, with the sign turned. The
//! pressures of the set then follow `1 − dt J`, where `J` is the diagonal of the
//! `γ R / V` times a symmetric matrix that has, in the row of a volume,
//! `Σ T |∂ṁ / ∂p|` on the diagonal and the terms of that sum, negated, at the volumes
//! its flows go to. The eigenvalues of such a `J` are real and not negative, and none
//! is above the greatest sum of the sizes of a row, which is at most twice the
//! greatest `S / dt`. So `S < 1` for every volume is enough. No more can be promised:
//! two equal volumes joined by one orifice hunt as soon as `S` is above 1.
//!
//! A regulator that draws on a volume of the set answers both sides alike, as an orifice
//! does, while its supply holds it back. In its band it answers the fed side only. The
//! rule of `S < 1` still holds when the regulator is the only connection between what
//! lies on its two sides. Where the set has another way between them, this account
//! promises nothing.
//!
//! This is the account to first order: small departures, and the temperatures of the
//! gas taken as they are.

use mbd_core::AmbientGas;

use crate::error::{SystemsError, check_finite, check_positive};

mod orifice;
mod regulator;
mod volume;

#[cfg(test)]
mod tests;

pub use orifice::{
    OrificeSpec, critical_pressure_ratio, orifice_flow_between_kg_s, orifice_flow_kg_s,
    orifice_hunt_pa,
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
