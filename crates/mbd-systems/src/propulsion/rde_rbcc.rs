use glam::DVec3;
use mbd_core::{AmbientGas, ComponentId, FaultState, ThermalLoad, WrenchAtSite};

use crate::error::{
    SystemsError, check_non_negative, check_positive, check_unit_interval, check_vec_finite,
    normalize_axis,
};
use crate::fluid::{FluidNetwork, TankId};

mod cycle;
mod inlet;
#[cfg(test)]
mod tests;

pub use cycle::{RdeCycleEval, evaluate_rde_rbcc_point};
use inlet::step_inlet_isolator;

/// Propulsive operating mode of a combined-cycle Rotating Detonation Engine (RDE).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RdeOperatingMode {
    /// Combustor inactive (`thrust == 0`).
    Off,
    /// Low-Mach ejector-ramjet / RDE mode assisted by embedded primary rocket ejectors.
    EjectorRde,
    /// Pure airbreathing supersonic/hypersonic Rotating Detonation Engine mode.
    AirbreathingRde,
    /// High-altitude / exo-atmospheric closed-cycle LOX-fed Rotating Detonation Rocket mode.
    PureRocketRde,
    /// Aerodynamic inlet unstart triggered by isolator shock-train expulsion or distortion.
    Unstarted,
}

/// Geometry and aerodynamic limits of the supersonic forebody inlet and constant-area isolator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InletIsolatorSpec {
    /// Inlet cowl geometric capture area in $\text{m}^2$.
    pub capture_area_m2: f64,
    /// Design on-shock cruise Mach number of the mixed/external-compression inlet.
    pub design_mach: f64,
    /// Minimum freestream Mach number required for self-starting the supersonic diffuser.
    pub min_start_mach: f64,
    /// Isolator duct length-to-height ratio $L/H$ governing shock-train pressure rise.
    pub isolator_length_to_height: f64,
    /// Maximum angle-of-attack / sideslip distortion tolerance before separation, rad.
    pub aoa_distortion_limit_rad: f64,
    /// Additive subcritical spillage drag multiplier on uncaptured streamtube impulse.
    pub spillage_drag_coeff: f64,
    /// Asymmetric moment lever arm in `site` local axes produced during inlet unstart, m.
    pub unstart_moment_arm_m: DVec3,
}

impl InletIsolatorSpec {
    /// Validates inlet and isolator geometric bounds.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("rde.inlet.capture_area_m2", self.capture_area_m2)?;
        check_positive("rde.inlet.design_mach", self.design_mach)?;
        check_positive("rde.inlet.min_start_mach", self.min_start_mach)?;
        check_positive(
            "rde.inlet.isolator_length_to_height",
            self.isolator_length_to_height,
        )?;
        check_positive(
            "rde.inlet.aoa_distortion_limit_rad",
            self.aoa_distortion_limit_rad,
        )?;
        check_non_negative("rde.inlet.spillage_drag_coeff", self.spillage_drag_coeff)?;
        check_vec_finite("rde.inlet.unstart_moment_arm_m", self.unstart_moment_arm_m)?;
        Ok(())
    }
}

/// Thermochemical, pressure-gain, nozzle, and regenerative-cooling parameters of an RDE combustor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RdeCombustorSpec {
    /// Annular detonation channel cross-sectional area in $\text{m}^2$.
    pub annulus_area_m2: f64,
    /// Single-Expansion Ramp Nozzle (SERN) geometric exit-to-throat/annulus area ratio.
    pub nozzle_area_ratio: f64,
    /// Kaemming–Paxson Equivalent Available Pressure (EAP) gain coefficient (`>= 0`).
    pub eap_gain_coeff: f64,
    /// Detonation heat-release combustion efficiency in `(0, 1]`.
    pub combustion_efficiency: f64,
    /// CFD-calibratable multiplier on Waltrup–Billig isolator backpressure margin (`> 0`).
    pub isolator_unstart_factor: f64,
    /// Internal combustor+nozzle wet heat-transfer area cooled by fuel jacket, $\text{m}^2$.
    pub wall_area_m2: f64,
    /// Effective wall heat-transfer Stanton number (CFD-calibratable, typically `1e-3..8e-3`).
    pub wall_stanton: f64,
    /// Maximum allowable regeneratively heated fuel injection temperature, K.
    pub max_regen_fuel_temp_k: f64,
    /// Fraction of gross nozzle thrust coupled vertically as SERN afterbody lift (`[-0.5, 0.5]`).
    pub sern_lift_fraction: f64,
    /// Longitudinal pitching moment lever arm for SERN afterbody normal force, m.
    pub sern_pitch_arm_m: f64,
    /// Embedded rocket-ejector sea-level thrust for `EjectorRde` low-Mach acceleration, N.
    pub ejector_rocket_thrust_n: f64,
    /// Vacuum specific impulse in `PureRocketRde` (closed-cycle detonation rocket) mode, s.
    pub rocket_isp_vac_s: f64,
    /// Sea-level specific impulse in `PureRocketRde` mode, s.
    pub rocket_isp_sl_s: f64,
    /// Stoichiometric/operating oxidizer-to-fuel mass ratio for `PureRocketRde` mode.
    pub rocket_o_f_ratio: f64,
}

impl RdeCombustorSpec {
    /// Validates RDE combustor, cooling, and rocket-mode bounds.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("rde.combustor.annulus_area_m2", self.annulus_area_m2)?;
        check_positive("rde.combustor.nozzle_area_ratio", self.nozzle_area_ratio)?;
        check_non_negative("rde.combustor.eap_gain_coeff", self.eap_gain_coeff)?;
        check_positive(
            "rde.combustor.combustion_efficiency",
            self.combustion_efficiency,
        )?;
        check_unit_interval(
            "rde.combustor.combustion_efficiency",
            self.combustion_efficiency,
        )?;
        check_positive(
            "rde.combustor.isolator_unstart_factor",
            self.isolator_unstart_factor,
        )?;
        check_non_negative("rde.combustor.wall_area_m2", self.wall_area_m2)?;
        check_non_negative("rde.combustor.wall_stanton", self.wall_stanton)?;
        check_positive(
            "rde.combustor.max_regen_fuel_temp_k",
            self.max_regen_fuel_temp_k,
        )?;
        check_non_negative(
            "rde.combustor.ejector_rocket_thrust_n",
            self.ejector_rocket_thrust_n,
        )?;
        check_positive("rde.combustor.rocket_isp_vac_s", self.rocket_isp_vac_s)?;
        check_positive("rde.combustor.rocket_isp_sl_s", self.rocket_isp_sl_s)?;
        check_positive("rde.combustor.rocket_o_f_ratio", self.rocket_o_f_ratio)?;
        Ok(())
    }
}

/// Complete specification of a multi-mode RBCC / Rotating Detonation Engine unit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RdeRbccSpec {
    /// Structural mounting component receiving thrust wrench and residual wall heat.
    pub site: ComponentId,
    /// Engine thrust center location in `site` local axes, m.
    pub mount_offset_local_m: DVec3,
    /// Unit forward thrust direction in `site` local axes.
    pub thrust_axis_local: DVec3,
    /// Forebody inlet and isolator specification.
    pub inlet: InletIsolatorSpec,
    /// Annular RDE combustor, SERN nozzle, cooling jacket, and rocket parameters.
    pub combustor: RdeCombustorSpec,
    /// Primary fuel tank (`LiquidHydrogen` or `LiquidMethane`).
    pub fuel_tank: TankId,
    /// Oxidizer tank (`LiquidOxygen`) used in `EjectorRde` and `PureRocketRde` modes.
    pub oxidizer_tank: Option<TankId>,
    /// Minimum freestream oxidizer mass fraction for airbreathing detonation.
    pub min_oxidizer_mass_fraction: f64,
    /// First-order fuel-valve / throttle response time constant, s.
    pub spool_tau_s: f64,
}

impl RdeRbccSpec {
    /// Validates full RBCC/RDE specification.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_vec_finite("rde.mount_offset_local_m", self.mount_offset_local_m)?;
        normalize_axis("rde.thrust_axis_local", self.thrust_axis_local)?;
        self.inlet.validate()?;
        self.combustor.validate()?;
        check_unit_interval(
            "rde.min_oxidizer_mass_fraction",
            self.min_oxidizer_mass_fraction,
        )?;
        check_non_negative("rde.spool_tau_s", self.spool_tau_s)?;
        Ok(())
    }
}

/// Dynamic runtime state of an [`RdeRbccSpec`] propulsion unit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RdeRbccState {
    /// Commanded engine mode (`Off`, `EjectorRde`, `AirbreathingRde`, `PureRocketRde`).
    pub commanded_mode: RdeOperatingMode,
    /// Actual realized mode (may drop to `Unstarted` when isolator margin collapses).
    pub active_mode: RdeOperatingMode,
    /// Normalized fuel/throttle command `[0.0, 1.5]` (`1.0` = stoichiometric design point).
    pub equivalence_cmd: f64,
    /// Actual filtered fuel equivalence / throttle state.
    pub actual_equivalence: f64,
    /// Dimensionless isolator shock-train upstream advance `[0.0, 1.2]` (`>= 1.0` => unstarted).
    pub shock_train_position_frac: f64,
    /// Active regenerative fuel-jacket exit temperature, K.
    pub regen_fuel_temp_k: f64,
    /// Injected hardware/valve fault state.
    pub fault: FaultState,
}

impl Default for RdeRbccState {
    fn default() -> Self {
        Self {
            commanded_mode: RdeOperatingMode::Off,
            active_mode: RdeOperatingMode::Off,
            equivalence_cmd: 0.0,
            actual_equivalence: 0.0,
            shock_train_position_frac: 0.0,
            regen_fuel_temp_k: 300.0,
            fault: FaultState::Nominal,
        }
    }
}

/// Freestream and flight-condition inputs for stepping [`step_rde_rbcc`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RdeRbccStepInput {
    /// Time step duration, s.
    pub dt_s: f64,
    /// Undisturbed external atmospheric gas state.
    pub ambient: AmbientGas,
    /// True airspeed magnitude, m/s.
    pub true_airspeed_m_s: f64,
    /// Angle of attack relative to forebody inlet ramp, rad.
    pub angle_of_attack_rad: f64,
    /// Emergency propellant shutoff valve flag.
    pub fuel_cutoff: bool,
}

/// Realized thrust, spillage drag, EAP, cooling load, and fuel/oxidizer consumption.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RdeRbccStepOutput {
    /// Net aero-propulsive wrench (installed thrust minus spillage, SERN lift, unstart torque).
    pub wrench_local: WrenchAtSite,
    /// Active operating mode on this step (`Unstarted` if shock train breached inlet lip).
    pub active_mode: RdeOperatingMode,
    /// Realized net installed axial thrust, N.
    pub net_thrust_n: f64,
    /// Subcritical inlet spillage drag magnitude, N.
    pub spillage_drag_n: f64,
    /// Effective Specific Impulse based on onboard propellant consumption, s.
    pub effective_isp_s: f64,
    /// Kaemming–Paxson Equivalent Available Pressure gain ratio $p_{t,\text{EAP}} / p_{t,3}$.
    pub eap_gain_ratio: f64,
    /// Combustor-to-inlet backpressure ratio normalized by Waltrup–Billig isolator capacity.
    pub isolator_backpressure_ratio: f64,
    /// Convective wall heat load into the RDE + nozzle liner prior to fuel cooling, W.
    pub wall_heat_flux_w: f64,
    /// Heat absorbed regeneratively by cryogenic propellant, W.
    pub regen_cooling_absorbed_w: f64,
    /// Residual unabsorbed heat transferred to `spec.site`.
    pub thermal_load: ThermalLoad,
    /// Mass of fuel withdrawn from `spec.fuel_tank`, kg.
    pub fuel_consumed_kg: f64,
    /// Mass of oxidizer withdrawn from `spec.oxidizer_tank`, kg.
    pub oxidizer_consumed_kg: f64,
}

/// Advances the coupled inlet–isolator–RDE RBCC engine and regenerative fuel cooling over `dt_s`.
pub fn step_rde_rbcc(
    spec: &RdeRbccSpec,
    state: &mut RdeRbccState,
    fluids: &mut FluidNetwork,
    input: RdeRbccStepInput,
) -> Result<RdeRbccStepOutput, SystemsError> {
    validate_step_inputs(spec, state, &input)?;
    let req_mode = resolved_command_mode(spec, state, &input);
    let target_eq = faulted_equivalence_cmd(state, input.fuel_cutoff);
    advance_spool(spec, state, input.dt_s, target_eq);

    let mach = if input.ambient.sound_speed_m_s > 1.0e-6 {
        input.true_airspeed_m_s / input.ambient.sound_speed_m_s
    } else {
        0.0
    };
    state.active_mode = step_inlet_isolator(
        spec,
        state,
        &input,
        mach,
        req_mode,
        state.actual_equivalence,
    )
    .effective_mode;

    let fuel_species = tank_species(fluids, spec.fuel_tank);
    let eval = evaluate_rde_rbcc_point(
        spec,
        fuel_species,
        input.ambient,
        mach,
        input.angle_of_attack_rad,
        state.active_mode,
        state.actual_equivalence,
    )?;

    let (fuel_consumed_kg, oxidizer_consumed_kg) = withdraw_propellants(
        spec,
        fluids,
        input.dt_s,
        eval.fuel_flow_kg_s,
        eval.ox_flow_kg_s,
    )?;
    let scale = flow_scale(
        input.dt_s,
        eval.fuel_flow_kg_s,
        eval.ox_flow_kg_s,
        fuel_consumed_kg,
        oxidizer_consumed_kg,
    );
    if scale < 0.05
        && matches!(
            state.active_mode,
            RdeOperatingMode::AirbreathingRde
                | RdeOperatingMode::EjectorRde
                | RdeOperatingMode::PureRocketRde
        )
    {
        state.active_mode = RdeOperatingMode::Off;
    }
    state.regen_fuel_temp_k = eval.regen_fuel_exit_temp_k;
    Ok(assemble_step_output(
        spec,
        state,
        &eval,
        scale,
        fuel_consumed_kg,
        oxidizer_consumed_kg,
    ))
}

fn validate_step_inputs(
    spec: &RdeRbccSpec,
    state: &RdeRbccState,
    input: &RdeRbccStepInput,
) -> Result<(), SystemsError> {
    spec.validate()?;
    state.fault.validate()?;
    input.ambient.validate()?;
    check_non_negative("rde.dt_s", input.dt_s)?;
    check_non_negative("rde.true_airspeed_m_s", input.true_airspeed_m_s)?;
    Ok(())
}

fn assemble_step_output(
    spec: &RdeRbccSpec,
    state: &RdeRbccState,
    eval: &RdeCycleEval,
    scale: f64,
    fuel_consumed_kg: f64,
    oxidizer_consumed_kg: f64,
) -> RdeRbccStepOutput {
    let net_thrust_n = eval.gross_thrust_n * scale - eval.spillage_drag_n;
    let torque = if state.active_mode == RdeOperatingMode::Unstarted {
        spec.inlet.unstart_moment_arm_m * eval.spillage_drag_n
    } else {
        DVec3::new(
            0.0,
            eval.sern_normal_force_n * spec.combustor.sern_pitch_arm_m * scale,
            0.0,
        )
    };
    let prop_rate = (eval.fuel_flow_kg_s + eval.ox_flow_kg_s) * scale;
    let effective_isp_s = if prop_rate > 1.0e-9 && net_thrust_n > 0.0 {
        net_thrust_n / (prop_rate * 9.806_65)
    } else {
        0.0
    };
    let dir = spec.thrust_axis_local.normalize_or(DVec3::X);
    let eap_scale = scale.max(f64::from(u8::from(
        state.active_mode == RdeOperatingMode::Unstarted,
    )));
    RdeRbccStepOutput {
        wrench_local: WrenchAtSite {
            site: spec.site,
            point_local_m: spec.mount_offset_local_m,
            force_local_n: dir * net_thrust_n + DVec3::NEG_Z * (eval.sern_normal_force_n * scale),
            torque_local_nm: torque,
        },
        active_mode: state.active_mode,
        net_thrust_n,
        spillage_drag_n: eval.spillage_drag_n,
        effective_isp_s,
        eap_gain_ratio: eval.eap_gain_ratio * eap_scale,
        isolator_backpressure_ratio: eval.isolator_backpressure_ratio,
        wall_heat_flux_w: eval.wall_heat_flux_w * scale,
        regen_cooling_absorbed_w: eval.regen_cooling_absorbed_w * scale,
        thermal_load: ThermalLoad {
            component: spec.site,
            heat_rate_w: (eval.wall_heat_flux_w - eval.regen_cooling_absorbed_w).max(0.0) * scale,
        },
        fuel_consumed_kg,
        oxidizer_consumed_kg,
    }
}

fn resolved_command_mode(
    spec: &RdeRbccSpec,
    state: &RdeRbccState,
    input: &RdeRbccStepInput,
) -> RdeOperatingMode {
    if input.fuel_cutoff || matches!(state.fault, FaultState::StuckOff | FaultState::Jammed) {
        return RdeOperatingMode::Off;
    }
    if matches!(state.commanded_mode, RdeOperatingMode::AirbreathingRde)
        && (input.ambient.is_vacuum()
            || input.ambient.oxidizer_mass_fraction() < spec.min_oxidizer_mass_fraction)
    {
        return if spec.oxidizer_tank.is_some() {
            RdeOperatingMode::PureRocketRde
        } else {
            RdeOperatingMode::Off
        };
    }
    state.commanded_mode
}

fn faulted_equivalence_cmd(state: &RdeRbccState, fuel_cutoff: bool) -> f64 {
    if fuel_cutoff {
        return 0.0;
    }
    match state.fault {
        FaultState::StuckOff | FaultState::Jammed => 0.0,
        FaultState::StuckOn { fraction } => fraction.clamp(0.0, 1.5),
        FaultState::ShortCircuit => 1.2,
        FaultState::Degraded { efficiency } => state.equivalence_cmd.clamp(0.0, 1.5) * efficiency,
        _ => state.equivalence_cmd.clamp(0.0, 1.5),
    }
}

fn advance_spool(spec: &RdeRbccSpec, state: &mut RdeRbccState, dt_s: f64, target_eq: f64) {
    if dt_s <= 0.0 {
        return;
    }
    if spec.spool_tau_s <= 1.0e-6 {
        state.actual_equivalence = target_eq;
    } else {
        let alpha = 1.0 - libm::exp(-dt_s / spec.spool_tau_s);
        state.actual_equivalence += (target_eq - state.actual_equivalence) * alpha;
    }
}

fn tank_species(fluids: &FluidNetwork, id: TankId) -> crate::fluid::FluidSpecies {
    fluids
        .tanks()
        .iter()
        .find(|(spec, _)| spec.id == id)
        .map_or(crate::fluid::FluidSpecies::LiquidHydrogen, |(spec, _)| {
            spec.species
        })
}

fn withdraw_propellants(
    spec: &RdeRbccSpec,
    fluids: &mut FluidNetwork,
    dt_s: f64,
    fuel_rate: f64,
    ox_rate: f64,
) -> Result<(f64, f64), SystemsError> {
    if dt_s <= 0.0 {
        return Ok((0.0, 0.0));
    }
    let fuel_consumed = if fuel_rate > 0.0 {
        fluids.withdraw_propellant(spec.fuel_tank, fuel_rate * dt_s)?
    } else {
        0.0
    };
    let ox_consumed = if ox_rate > 0.0 {
        if let Some(ox_tank) = spec.oxidizer_tank {
            fluids.withdraw_propellant(ox_tank, ox_rate * dt_s)?
        } else {
            0.0
        }
    } else {
        0.0
    };
    Ok((fuel_consumed, ox_consumed))
}

fn flow_scale(dt_s: f64, fuel_rate: f64, ox_rate: f64, fuel_got: f64, ox_got: f64) -> f64 {
    if dt_s <= 0.0 {
        return 1.0;
    }
    let sf = if fuel_rate > 1.0e-9 {
        (fuel_got / (fuel_rate * dt_s)).clamp(0.0, 1.0)
    } else {
        1.0
    };
    let so = if ox_rate > 1.0e-9 {
        (ox_got / (ox_rate * dt_s)).clamp(0.0, 1.0)
    } else {
        1.0
    };
    sf.min(so)
}
