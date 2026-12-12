use mbd_core::{AmbientGas, GasSpecies, UNIVERSAL_GAS_CONSTANT_J_MOL_K};

use crate::error::SystemsError;
use crate::fluid::FluidSpecies;

use super::inlet::predicted_backpressure_load;
use super::{RdeOperatingMode, RdeRbccSpec};

const STANDARD_GRAVITY_M_S2: f64 = 9.806_65;
const SEA_LEVEL_PRESSURE_PA: f64 = 101_325.0;

/// Steady cycle evaluation outputs used both at runtime and during vehicle conceptual synthesis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RdeCycleEval {
    /// Net axial thrust (gross nozzle thrust minus subcritical spillage), N.
    pub net_thrust_n: f64,
    /// Gross axial nozzle thrust prior to spillage subtraction, N.
    pub gross_thrust_n: f64,
    /// Subcritical inlet spillage drag, N.
    pub spillage_drag_n: f64,
    /// SERN afterbody normal lift force (+up), N.
    pub sern_normal_force_n: f64,
    /// Captured atmospheric air mass flow rate, kg/s.
    pub captured_air_flow_kg_s: f64,
    /// Onboard fuel mass flow rate, kg/s.
    pub fuel_flow_kg_s: f64,
    /// Onboard liquid-oxidizer mass flow rate, kg/s.
    pub ox_flow_kg_s: f64,
    /// Effective Specific Impulse (thrust / total propellant weight flow), s.
    pub effective_isp_s: f64,
    /// Kaemming–Paxson Equivalent Available Pressure gain ratio $p_{t,\text{EAP}} / p_{t,3}$.
    pub eap_gain_ratio: f64,
    /// Isolator backpressure ratio relative to Waltrup–Billig limit.
    pub isolator_backpressure_ratio: f64,
    /// Combustor + nozzle convective wall heat rate prior to cooling, W.
    pub wall_heat_flux_w: f64,
    /// Heat flux absorbed by cryogenic fuel jacket, W.
    pub regen_cooling_absorbed_w: f64,
    /// Heated fuel temperature entering the RDE micro-injectors, K.
    pub regen_fuel_exit_temp_k: f64,
    /// Nozzle exit total temperature $T_{t,5}$ in K.
    pub combustor_total_temp_k: f64,
}

/// Evaluates the steady aero-thermo-propulsive operating point of an [`RdeRbccSpec`]
/// using `mbd-core` NASA-7 fuel heat release, Kaemming–Paxson EAP, and SERN expansion.
pub fn evaluate_rde_rbcc_point(
    spec: &RdeRbccSpec,
    fuel_species: FluidSpecies,
    ambient: AmbientGas,
    mach: f64,
    aoa_rad: f64,
    mode: RdeOperatingMode,
    equivalence: f64,
) -> Result<RdeCycleEval, SystemsError> {
    spec.validate()?;
    ambient.validate()?;
    if matches!(mode, RdeOperatingMode::Off) || equivalence <= 1.0e-6 {
        return Ok(zero_eval());
    }
    if matches!(mode, RdeOperatingMode::PureRocketRde) {
        return Ok(evaluate_pure_rocket_rde(
            spec,
            fuel_species,
            ambient,
            equivalence,
        ));
    }

    let bp_ratio = predicted_backpressure_load(spec, mach, aoa_rad, equivalence);
    if matches!(mode, RdeOperatingMode::Unstarted) {
        return Ok(evaluate_unstarted_inlet(spec, ambient, mach, bp_ratio));
    }

    let air_props = inlet_captured_stream(spec, ambient, mach, aoa_rad, bp_ratio);
    Ok(evaluate_airbreathing_cycle(
        spec,
        fuel_species,
        ambient,
        mach,
        mode,
        equivalence,
        bp_ratio,
        &air_props,
    ))
}

#[allow(clippy::too_many_arguments)]
fn evaluate_airbreathing_cycle(
    spec: &RdeRbccSpec,
    fuel_species: FluidSpecies,
    ambient: AmbientGas,
    mach: f64,
    mode: RdeOperatingMode,
    equivalence: f64,
    bp_ratio: f64,
    air_props: &CapturedAir,
) -> RdeCycleEval {
    let (fuel_sp, stoich_f_a, fuel_cp_j_kg_k, fuel_tin_k) = fuel_thermochem(fuel_species);
    let heat_of_rxn_j_kg = reaction_heating_value_j_kg(fuel_sp);

    let fuel_air_ratio = stoich_f_a * equivalence.clamp(0.0, 1.5);
    let mdot_fuel_air = air_props.mdot_air_kg_s * fuel_air_ratio;
    let cp_mix = ambient.adiabatic_index() / (ambient.adiabatic_index() - 1.0).max(0.15)
        * ambient.specific_gas_constant_j_kg_k().max(250.0);
    let dt_comb = (spec.combustor.combustion_efficiency
        * fuel_air_ratio.min(stoich_f_a * 1.1)
        * heat_of_rxn_j_kg)
        / ((1.0 + fuel_air_ratio) * cp_mix * 1.25);
    let tt4 = (air_props.tt3 + dt_comb).min(3_900.0);

    let q_ratio = ((tt4 / air_props.tt3.max(200.0)) - 1.0).max(0.0);
    let eap_gain_ratio =
        (1.0 + spec.combustor.eap_gain_coeff * q_ratio / (1.0 + 0.18 * q_ratio)).max(1.0);
    let pt_eap = air_props.pt3 * eap_gain_ratio;

    let (gross_air_thrust, exit_vel) = sern_nozzle_thrust(
        spec,
        air_props.mdot_air_kg_s + mdot_fuel_air,
        pt_eap,
        tt4,
        ambient,
        mach * ambient.sound_speed_m_s,
    );
    let (ej_thrust, ej_fuel, ej_ox) = ejector_contribution(spec, mode, equivalence);
    let fuel_flow_kg_s = mdot_fuel_air + ej_fuel;
    let total_gross = gross_air_thrust + ej_thrust;
    let net_thrust_n = total_gross - air_props.spillage_drag_n;
    let wall_heat_flux_w = wall_convective_heat_rate(
        spec,
        air_props.mdot_air_kg_s + mdot_fuel_air,
        tt4,
        exit_vel,
        cp_mix,
    );
    let max_fuel_sink = fuel_flow_kg_s
        * fuel_cp_j_kg_k
        * (spec.combustor.max_regen_fuel_temp_k - fuel_tin_k).max(0.0);
    let regen_cooling_absorbed_w = wall_heat_flux_w.min(max_fuel_sink);
    let regen_fuel_exit_temp_k = if fuel_flow_kg_s > 1.0e-7 {
        fuel_tin_k + regen_cooling_absorbed_w / (fuel_flow_kg_s * fuel_cp_j_kg_k)
    } else {
        fuel_tin_k
    };
    let prop_rate = fuel_flow_kg_s + ej_ox;
    let effective_isp_s = if prop_rate > 1.0e-9 && net_thrust_n > 0.0 {
        net_thrust_n / (prop_rate * STANDARD_GRAVITY_M_S2)
    } else {
        0.0
    };

    RdeCycleEval {
        net_thrust_n,
        gross_thrust_n: total_gross,
        spillage_drag_n: air_props.spillage_drag_n,
        sern_normal_force_n: total_gross * spec.combustor.sern_lift_fraction,
        captured_air_flow_kg_s: air_props.mdot_air_kg_s,
        fuel_flow_kg_s,
        ox_flow_kg_s: ej_ox,
        effective_isp_s,
        eap_gain_ratio,
        isolator_backpressure_ratio: bp_ratio,
        wall_heat_flux_w,
        regen_cooling_absorbed_w,
        regen_fuel_exit_temp_k,
        combustor_total_temp_k: tt4,
    }
}

fn ejector_contribution(
    spec: &RdeRbccSpec,
    mode: RdeOperatingMode,
    equivalence: f64,
) -> (f64, f64, f64) {
    if !matches!(mode, RdeOperatingMode::EjectorRde) {
        return (0.0, 0.0, 0.0);
    }
    let f_ej = spec.combustor.ejector_rocket_thrust_n * equivalence.clamp(0.0, 1.0);
    let isp = spec.combustor.rocket_isp_vac_s;
    let m_tot = f_ej / (isp * STANDARD_GRAVITY_M_S2);
    let of = spec.combustor.rocket_o_f_ratio;
    (f_ej, m_tot / (1.0 + of), m_tot * of / (1.0 + of))
}

struct CapturedAir {
    mdot_air_kg_s: f64,
    pt3: f64,
    tt3: f64,
    spillage_drag_n: f64,
}

fn inlet_captured_stream(
    spec: &RdeRbccSpec,
    ambient: AmbientGas,
    mach: f64,
    aoa_rad: f64,
    bp_ratio: f64,
) -> CapturedAir {
    let g = ambient.adiabatic_index().clamp(1.15, 1.66);
    let isen_t = 1.0 + 0.5 * (g - 1.0) * mach * mach;
    let tt3 = ambient.temperature_k * isen_t;
    let pt_inf = ambient.pressure_pa * libm::pow(isen_t, g / (g - 1.0));
    let pi_d = if mach <= 1.0 {
        0.97
    } else if mach <= spec.inlet.design_mach {
        (1.0 - 0.045 * libm::pow(mach - 1.0, 1.25)).clamp(0.18, 0.98)
    } else {
        (0.95 * libm::pow(spec.inlet.design_mach / mach, 0.65)).clamp(0.10, 0.90)
    };
    let aoa_factor = libm::cos(aoa_rad).max(0.2);
    let mass_capture_ratio = if mach >= spec.inlet.design_mach {
        1.0 * aoa_factor
    } else {
        (0.35 + 0.65 * (mach / spec.inlet.design_mach).clamp(0.0, 1.0)) * aoa_factor
    };
    let v_inf = mach * ambient.sound_speed_m_s;
    let mdot_air_kg_s =
        ambient.density_kg_m3 * v_inf * spec.inlet.capture_area_m2 * mass_capture_ratio;
    let spill_frac = (1.0 - mass_capture_ratio).max(0.0) + 0.08 * (bp_ratio - 0.7).max(0.0);
    let q_inf = 0.5 * ambient.density_kg_m3 * v_inf * v_inf;
    let spillage_drag_n =
        spec.inlet.spillage_drag_coeff * q_inf * spec.inlet.capture_area_m2 * spill_frac;
    CapturedAir {
        mdot_air_kg_s,
        pt3: pt_inf * pi_d,
        tt3,
        spillage_drag_n,
    }
}

fn sern_nozzle_thrust(
    _spec: &RdeRbccSpec,
    mdot_total: f64,
    pt_eap: f64,
    tt4: f64,
    ambient: AmbientGas,
    v_inf: f64,
) -> (f64, f64) {
    if mdot_total <= 1.0e-9 || pt_eap <= ambient.pressure_pa {
        return (0.0, v_inf);
    }
    let g_noz = 1.26;
    let r_mix = ambient.specific_gas_constant_j_kg_k().max(287.0);
    let cp_noz = g_noz * r_mix / (g_noz - 1.0);
    let pr = (pt_eap / ambient.pressure_pa.max(10.0)).min(250.0);
    let eta_noz = 0.94;
    let v_exit = libm::sqrt(
        2.0 * eta_noz * cp_noz * tt4 * (1.0 - libm::pow(pr, -(g_noz - 1.0) / g_noz)).max(0.0),
    );
    let thrust = (mdot_total * (v_exit - v_inf)).max(0.0);
    (thrust, v_exit)
}

fn evaluate_pure_rocket_rde(
    spec: &RdeRbccSpec,
    fuel_species: FluidSpecies,
    ambient: AmbientGas,
    equivalence: f64,
) -> RdeCycleEval {
    let p_ratio = (ambient.pressure_pa / SEA_LEVEL_PRESSURE_PA).clamp(0.0, 1.0);
    let isp = spec.combustor.rocket_isp_vac_s
        - p_ratio * (spec.combustor.rocket_isp_vac_s - spec.combustor.rocket_isp_sl_s);
    let thrust_ref = if spec.combustor.ejector_rocket_thrust_n > 0.0 {
        spec.combustor.ejector_rocket_thrust_n * 2.5
    } else {
        spec.combustor.annulus_area_m2 * 1.2e6
    };
    let gross = thrust_ref * equivalence.clamp(0.0, 1.2) * (isp / spec.combustor.rocket_isp_vac_s);
    let mdot_tot = gross / (isp * STANDARD_GRAVITY_M_S2);
    let of = spec.combustor.rocket_o_f_ratio;
    let mdot_f = mdot_tot / (1.0 + of);
    let mdot_ox = mdot_tot * of / (1.0 + of);
    let (_, _, fuel_cp, tin) = fuel_thermochem(fuel_species);
    let wall_q = gross * isp * 0.035;
    let absorbed =
        wall_q.min(mdot_f * fuel_cp * (spec.combustor.max_regen_fuel_temp_k - tin).max(0.0));
    RdeCycleEval {
        net_thrust_n: gross,
        gross_thrust_n: gross,
        spillage_drag_n: 0.0,
        sern_normal_force_n: gross * spec.combustor.sern_lift_fraction,
        captured_air_flow_kg_s: 0.0,
        fuel_flow_kg_s: mdot_f,
        ox_flow_kg_s: mdot_ox,
        effective_isp_s: isp,
        eap_gain_ratio: 1.0 + 0.08 * spec.combustor.eap_gain_coeff,
        isolator_backpressure_ratio: 0.0,
        wall_heat_flux_w: wall_q,
        regen_cooling_absorbed_w: absorbed,
        regen_fuel_exit_temp_k: if mdot_f > 1.0e-7 {
            tin + absorbed / (mdot_f * fuel_cp)
        } else {
            tin
        },
        combustor_total_temp_k: 3_400.0,
    }
}

fn evaluate_unstarted_inlet(
    spec: &RdeRbccSpec,
    ambient: AmbientGas,
    mach: f64,
    bp_ratio: f64,
) -> RdeCycleEval {
    let v_inf = mach * ambient.sound_speed_m_s;
    let q_inf = 0.5 * ambient.density_kg_m3 * v_inf * v_inf;
    let spill =
        (spec.inlet.spillage_drag_coeff.max(0.5)) * q_inf * spec.inlet.capture_area_m2 * 0.9;
    RdeCycleEval {
        net_thrust_n: -spill,
        gross_thrust_n: 0.0,
        spillage_drag_n: spill,
        sern_normal_force_n: 0.0,
        captured_air_flow_kg_s: 0.0,
        fuel_flow_kg_s: 0.0,
        ox_flow_kg_s: 0.0,
        effective_isp_s: 0.0,
        eap_gain_ratio: 1.0,
        isolator_backpressure_ratio: bp_ratio,
        wall_heat_flux_w: 0.0,
        regen_cooling_absorbed_w: 0.0,
        regen_fuel_exit_temp_k: 300.0,
        combustor_total_temp_k: ambient.temperature_k,
    }
}

fn wall_convective_heat_rate(
    spec: &RdeRbccSpec,
    mdot_core: f64,
    tt4: f64,
    _v_exit: f64,
    cp_mix: f64,
) -> f64 {
    if spec.combustor.wall_area_m2 <= 0.0 || spec.combustor.wall_stanton <= 0.0 {
        return 0.0;
    }
    let g_flux = mdot_core / spec.combustor.annulus_area_m2.max(1.0e-4);
    let t_wall_hot = 900.0;
    spec.combustor.wall_stanton
        * g_flux
        * cp_mix
        * (tt4 - t_wall_hot).max(0.0)
        * spec.combustor.wall_area_m2
}

fn fuel_thermochem(species: FluidSpecies) -> (GasSpecies, f64, f64, f64) {
    match species {
        FluidSpecies::LiquidMethane => (GasSpecies::CH4, 0.058_2, 3_500.0, 120.0),
        _ => (GasSpecies::H2, 0.029_1, 14_300.0, 35.0),
    }
}

fn reaction_heating_value_j_kg(fuel: GasSpecies) -> f64 {
    let r_u = UNIVERSAL_GAS_CONSTANT_J_MOL_K;
    let m_fuel = fuel.molar_mass_kg_mol().max(1.0e-6);
    let hf_fuel = fuel.standard_formation_enthalpy_j_mol();
    let hf_h2o = GasSpecies::H2O.standard_formation_enthalpy_j_mol();
    let hf_co2 = GasSpecies::CO2.standard_formation_enthalpy_j_mol();
    let dh_mol = match fuel {
        GasSpecies::CH4 => hf_fuel - (hf_co2 + 2.0 * hf_h2o),
        _ => hf_fuel - hf_h2o,
    };
    let floor = if dh_mol > 1.0e3 {
        dh_mol / m_fuel
    } else {
        1.2e8
    };
    floor.max(10.0 * r_u / m_fuel)
}

fn zero_eval() -> RdeCycleEval {
    RdeCycleEval {
        net_thrust_n: 0.0,
        gross_thrust_n: 0.0,
        spillage_drag_n: 0.0,
        sern_normal_force_n: 0.0,
        captured_air_flow_kg_s: 0.0,
        fuel_flow_kg_s: 0.0,
        ox_flow_kg_s: 0.0,
        effective_isp_s: 0.0,
        eap_gain_ratio: 1.0,
        isolator_backpressure_ratio: 0.0,
        wall_heat_flux_w: 0.0,
        regen_cooling_absorbed_w: 0.0,
        regen_fuel_exit_temp_k: 300.0,
        combustor_total_temp_k: 300.0,
    }
}
