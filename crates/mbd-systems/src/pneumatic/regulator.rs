//! A pressure regulator: a valve that opens as the pressure downstream of it falls
//! below a set pressure.
//!
//! The law is proportional, with no state. With the set pressure `p_set`, the band `b`,
//! the full flow `ṁ_full`, the upstream pressure `p_u` and the downstream pressure `p_d`:
//!
//! ```text
//! opening = clamp((p_set − p_d) / b, 0, 1)      shut at the set pressure, wide open one band below
//! supply  = clamp((p_u − p_d) / b, 0, 1)        nothing passes against the pressure
//! ṁ = ṁ_full · min(opening, supply)
//! ```
//!
//! Against a steady demand `ṁ_d` no greater than the full flow, and with at least one
//! band of pressure across it, the regulator settles where it passes the demand:
//! `p_d = p_set − b · ṁ_d / ṁ_full`, inside one band below the set pressure. A demand
//! above the full flow is not met and the downstream pressure falls. A volume stepped
//! explicitly comes to that rest only with a band that is wide enough for the step: see
//! [`RegulatorSpec::band_pa`].

use crate::error::{SystemsError, check_non_negative, check_positive};

/// A pressure regulator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RegulatorSpec {
    /// Pressure it holds downstream when nothing is drawn, Pa.
    pub set_pa: f64,
    /// Flow it passes when wide open, kg/s.
    pub full_flow_kg_s: f64,
    /// Proportional band, Pa: the fall of the downstream pressure below `set_pa` that
    /// opens it fully, and the pressure across it that it needs to pass its full flow.
    ///
    /// The band is what keeps a regulator and the volume it feeds from passing the set
    /// pressure and from chattering between shut and wide open. One step `dt` at full
    /// flow raises the pressure of a volume `V` by `dt · γ R T_u · full_flow / V`, where
    /// `T_u` is the temperature of the gas the regulator passes: that of its supply, not
    /// that of the volume. With a band at least that wide the regulator, as the only
    /// thing that feeds the volume, never takes it from below the set pressure to above
    /// it. With less than half of it the pair does not settle while gas is drawn; with
    /// nothing drawn it can stop above the set pressure and stay there.
    pub band_pa: f64,
}

impl RegulatorSpec {
    /// Refuses a set pressure or a band that is not finite and positive, and a full
    /// flow that is negative or not finite.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("regulator.set_pa", self.set_pa)?;
        check_non_negative("regulator.full_flow_kg_s", self.full_flow_kg_s)?;
        check_positive("regulator.band_pa", self.band_pa)?;
        Ok(())
    }
}

/// Mass flow a regulator passes from its upstream side to its downstream side, kg/s.
///
/// Zero when the downstream pressure is at or above the set pressure, and zero when
/// the upstream pressure is at or below the downstream pressure: a regulator passes
/// nothing backwards. In between it rises in proportion over `band_pa` up to
/// `full_flow_kg_s` and stays there. It is never negative.
pub fn regulator_flow_kg_s(
    spec: &RegulatorSpec,
    upstream_pa: f64,
    downstream_pa: f64,
) -> Result<f64, SystemsError> {
    spec.validate()?;
    check_non_negative("regulator.upstream_pa", upstream_pa)?;
    check_non_negative("regulator.downstream_pa", downstream_pa)?;
    let opening = ((spec.set_pa - downstream_pa) / spec.band_pa).clamp(0.0, 1.0);
    let supply = ((upstream_pa - downstream_pa) / spec.band_pa).clamp(0.0, 1.0);
    Ok(spec.full_flow_kg_s * opening.min(supply))
}
