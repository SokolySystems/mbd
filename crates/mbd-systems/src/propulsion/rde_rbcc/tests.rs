use glam::DVec3;
use mbd_core::{AmbientGas, ComponentId, GasComposition};

use crate::fluid::{
    FeedRegime, FluidNetwork, FluidSpecies, TankGeometry, TankId, TankSpec, TankState,
};
use crate::propulsion::{
    InletIsolatorSpec, RdeCombustorSpec, RdeOperatingMode, RdeRbccSpec, RdeRbccState,
    RdeRbccStepInput, step_rde_rbcc,
};

fn test_rde_setup() -> (RdeRbccSpec, FluidNetwork) {
    let fuel_tank = TankId(1);
    let ox_tank = TankId(2);
    let mut fluids = FluidNetwork::new();
    fluids
        .add_tank(
            TankSpec {
                id: fuel_tank,
                component: ComponentId(0),
                center_local_m: DVec3::ZERO,
                geometry: TankGeometry::Sphere { radius_m: 2.5 },
                species: FluidSpecies::LiquidHydrogen,
                fluid_density_kg_m3: FluidSpecies::LiquidHydrogen.nominal_density_kg_m3(),
                capacity_mass_kg: 4_000.0,
                minimum_unusable_kg: 20.0,
                feed_regime: FeedRegime::BladderOrDiaphragm,
                slosh: None,
                passive_heat_leak_w: 0.0,
            },
            TankState::nominal(4_000.0, 2.0e5, 21.0),
        )
        .unwrap();
    fluids
        .add_tank(
            TankSpec {
                id: ox_tank,
                component: ComponentId(0),
                center_local_m: DVec3::ZERO,
                geometry: TankGeometry::Sphere { radius_m: 1.5 },
                species: FluidSpecies::LiquidOxygen,
                fluid_density_kg_m3: FluidSpecies::LiquidOxygen.nominal_density_kg_m3(),
                capacity_mass_kg: 12_000.0,
                minimum_unusable_kg: 50.0,
                feed_regime: FeedRegime::BladderOrDiaphragm,
                slosh: None,
                passive_heat_leak_w: 0.0,
            },
            TankState::nominal(12_000.0, 2.5e5, 91.0),
        )
        .unwrap();

    let spec = RdeRbccSpec {
        site: ComponentId(0),
        mount_offset_local_m: DVec3::new(-4.0, 0.0, 0.2),
        thrust_axis_local: DVec3::X,
        inlet: InletIsolatorSpec {
            capture_area_m2: 0.85,
            design_mach: 5.0,
            min_start_mach: 1.6,
            isolator_length_to_height: 9.0,
            aoa_distortion_limit_rad: 0.22,
            spillage_drag_coeff: 0.45,
            unstart_moment_arm_m: DVec3::new(0.0, 3.5, -1.2),
        },
        combustor: RdeCombustorSpec {
            annulus_area_m2: 0.16,
            nozzle_area_ratio: 6.0,
            eap_gain_coeff: 0.35,
            combustion_efficiency: 0.94,
            isolator_unstart_factor: 1.0,
            wall_area_m2: 3.2,
            wall_stanton: 2.8e-3,
            max_regen_fuel_temp_k: 950.0,
            sern_lift_fraction: 0.08,
            sern_pitch_arm_m: 4.5,
            ejector_rocket_thrust_n: 85_000.0,
            rocket_isp_vac_s: 430.0,
            rocket_isp_sl_s: 365.0,
            rocket_o_f_ratio: 6.0,
        },
        fuel_tank,
        oxidizer_tank: Some(ox_tank),
        min_oxidizer_mass_fraction: 0.10,
        spool_tau_s: 0.0,
    };
    (spec, fluids)
}

#[test]
fn airbreathing_rde_produces_positive_eap_gain_and_regenerative_cooling() {
    let (spec, mut fluids) = test_rde_setup();
    let mut state = RdeRbccState {
        commanded_mode: RdeOperatingMode::AirbreathingRde,
        active_mode: RdeOperatingMode::AirbreathingRde,
        equivalence_cmd: 0.75,
        actual_equivalence: 0.75,
        ..RdeRbccState::default()
    };
    let air_25km =
        AmbientGas::from_state_and_composition(2_511.0, 221.5, GasComposition::earth_dry_air())
            .unwrap();
    let v_m4 = 4.0 * air_25km.sound_speed_m_s;
    let out = step_rde_rbcc(
        &spec,
        &mut state,
        &mut fluids,
        RdeRbccStepInput {
            dt_s: 0.1,
            ambient: air_25km,
            true_airspeed_m_s: v_m4,
            angle_of_attack_rad: 0.04,
            fuel_cutoff: false,
        },
    )
    .unwrap();
    assert_eq!(out.active_mode, RdeOperatingMode::AirbreathingRde);
    assert!(out.eap_gain_ratio > 1.08, "eap={}", out.eap_gain_ratio);
    assert!(out.net_thrust_n > 20_000.0, "thrust={}", out.net_thrust_n);
    assert!(out.effective_isp_s > 1_800.0, "isp={}", out.effective_isp_s);
    assert!(out.regen_cooling_absorbed_w > 0.0);
    assert!(out.fuel_consumed_kg > 0.0);
    assert_eq!(out.oxidizer_consumed_kg, 0.0);
}

#[test]
fn overfueled_rde_triggers_isolator_unstart_and_recovers_with_hysteresis() {
    let (spec, mut fluids) = test_rde_setup();
    let mut state = RdeRbccState {
        commanded_mode: RdeOperatingMode::AirbreathingRde,
        active_mode: RdeOperatingMode::AirbreathingRde,
        equivalence_cmd: 1.5,
        actual_equivalence: 1.5,
        ..RdeRbccState::default()
    };
    let air =
        AmbientGas::from_state_and_composition(4_000.0, 220.0, GasComposition::earth_dry_air())
            .unwrap();
    let v = 3.5 * air.sound_speed_m_s;
    let mut unstarted = false;
    let mut unstart_torque_norm = 0.0;
    for _ in 0..20 {
        let out = step_rde_rbcc(
            &spec,
            &mut state,
            &mut fluids,
            RdeRbccStepInput {
                dt_s: 0.05,
                ambient: air,
                true_airspeed_m_s: v,
                angle_of_attack_rad: 0.05,
                fuel_cutoff: false,
            },
        )
        .unwrap();
        if out.active_mode == RdeOperatingMode::Unstarted {
            unstarted = true;
            unstart_torque_norm = out.wrench_local.torque_local_nm.length();
            break;
        }
    }
    assert!(unstarted, "expected isolator unstart at high equivalence");
    assert!(
        unstart_torque_norm > 100.0,
        "expected asymmetric unstart torque"
    );

    state.equivalence_cmd = 0.35;
    let mut restarted = false;
    for _ in 0..25 {
        let out = step_rde_rbcc(
            &spec,
            &mut state,
            &mut fluids,
            RdeRbccStepInput {
                dt_s: 0.05,
                ambient: air,
                true_airspeed_m_s: v,
                angle_of_attack_rad: 0.02,
                fuel_cutoff: false,
            },
        )
        .unwrap();
        if out.active_mode == RdeOperatingMode::AirbreathingRde {
            restarted = true;
            break;
        }
    }
    assert!(restarted, "expected isolator restart after throttling down");
}

#[test]
fn rbcc_transitions_from_ejector_to_pure_rocket_in_vacuum() {
    let (spec, mut fluids) = test_rde_setup();
    let mut state = RdeRbccState {
        commanded_mode: RdeOperatingMode::EjectorRde,
        active_mode: RdeOperatingMode::EjectorRde,
        equivalence_cmd: 0.9,
        actual_equivalence: 0.9,
        ..RdeRbccState::default()
    };
    let sl = AmbientGas::earth_air(101_325.0, 288.15).unwrap();
    let out_ej = step_rde_rbcc(
        &spec,
        &mut state,
        &mut fluids,
        RdeRbccStepInput {
            dt_s: 0.1,
            ambient: sl,
            true_airspeed_m_s: 150.0,
            angle_of_attack_rad: 0.05,
            fuel_cutoff: false,
        },
    )
    .unwrap();
    assert_eq!(out_ej.active_mode, RdeOperatingMode::EjectorRde);
    assert!(out_ej.net_thrust_n > 60_000.0);
    assert!(out_ej.oxidizer_consumed_kg > 0.0);

    state.commanded_mode = RdeOperatingMode::AirbreathingRde;
    let out_vac = step_rde_rbcc(
        &spec,
        &mut state,
        &mut fluids,
        RdeRbccStepInput {
            dt_s: 0.1,
            ambient: AmbientGas::VACUUM,
            true_airspeed_m_s: 3_500.0,
            angle_of_attack_rad: 0.0,
            fuel_cutoff: false,
        },
    )
    .unwrap();
    assert_eq!(out_vac.active_mode, RdeOperatingMode::PureRocketRde);
    assert!(out_vac.net_thrust_n > 150_000.0);
    assert!(out_vac.oxidizer_consumed_kg > out_vac.fuel_consumed_kg);
}
