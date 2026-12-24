use super::{KEPT, air, balanced_step, close, helium};
use crate::pneumatic::{
    GAS_TEMPERATURE_FLOOR_K, GasVolumeSpec, GasVolumeState, OrificeSpec, gas_outflow_limit_kg,
    gas_pressure_pa, orifice_flow_between_kg_s,
};

#[test]
fn a_volume_asked_for_all_its_gas_keeps_the_energy_of_the_pair() {
    // One litre at 300 kPa and fifty litres at 10 kPa, both at 300 K, joined by an
    // orifice of area times discharge 8 cm²; one step of 1/30 s. The orifice law asks
    // the small volume for 0.56 kg/s, five times the gas it holds. What the small
    // volume says it gave is what the large one is given.
    let gas = air();
    let r = gas.specific_gas_constant_j_kg_k();
    let small = GasVolumeSpec { volume_m3: 0.001 };
    let large = GasVolumeSpec { volume_m3: 0.05 };
    let orifice = OrificeSpec {
        area_m2: 1.0e-3,
        discharge: 0.8,
    };
    let mut a = GasVolumeState::at_pressure(&small, 3.0e5, 300.0, r).unwrap();
    let mut b = GasVolumeState::at_pressure(&large, 1.0e4, 300.0, r).unwrap();
    let mass_kg = a.mass_kg + b.mass_kg;
    let energy_kg_k = a.mass_kg * a.temperature_k + b.mass_kg * b.temperature_k;
    let limit_kg = gas_outflow_limit_kg(&a, &gas).unwrap();
    let dt_s = 1.0 / 30.0;

    let a_pa = gas_pressure_pa(&small, &a, r).unwrap();
    let b_pa = gas_pressure_pa(&large, &b, r).unwrap();
    let asked_kg_s = orifice_flow_between_kg_s(&orifice, a_pa, 300.0, b_pa, 300.0, &gas).unwrap();
    assert!(dt_s * asked_kg_s > 5.0 * a.mass_kg);
    let out = balanced_step(&small, &mut a, &[], asked_kg_s, 0.0, &gas, dt_s);
    balanced_step(
        &large,
        &mut b,
        &[(out.outflow_kg_s, 300.0)],
        0.0,
        0.0,
        &gas,
        dt_s,
    );

    // The flow was cut short at the limit of the small volume, and the result says so.
    assert!(out.outflow_limited && !out.temperature_limited);
    assert!(close(dt_s * out.outflow_kg_s, limit_kg, 1e-15));
    assert_eq!(a.temperature_k, GAS_TEMPERATURE_FLOOR_K);
    // The pair holds the mass and the energy it held, to the share KEPT.
    let mass_ratio = (a.mass_kg + b.mass_kg) / mass_kg;
    let energy_ratio = (a.mass_kg * a.temperature_k + b.mass_kg * b.temperature_k) / energy_kg_k;
    assert!(
        (mass_ratio - 1.0).abs() <= KEPT && (energy_ratio - 1.0).abs() <= KEPT,
        "mass x {mass_ratio}, energy x {energy_ratio}"
    );
}

#[test]
fn an_outflow_just_inside_the_limit_passes_whole_and_one_just_outside_is_cut() {
    // Air at 300 K, helium at 80 K, and air a little above the floor temperature; steps
    // from a millisecond to ten seconds.
    let spec = GasVolumeSpec { volume_m3: 0.3 };
    for (gas, mass_kg, temperature_k) in [
        (air(), 0.7, 300.0),
        (helium(), 0.04, 80.0),
        (air(), 2.5, 1.5),
    ] {
        let start = GasVolumeState {
            mass_kg,
            temperature_k,
        };
        let limit_kg = gas_outflow_limit_kg(&start, &gas).unwrap();
        for dt_s in [0.001, 1.0 / 30.0, 0.5, 10.0] {
            // A millionth inside the limit: the outflow passes whole and the gas that
            // stays is still above the floor.
            let inside_kg_s = (1.0 - 1e-6) * limit_kg / dt_s;
            let mut state = start;
            let out = balanced_step(&spec, &mut state, &[], inside_kg_s, 0.0, &gas, dt_s);
            assert!(!out.outflow_limited && !out.temperature_limited);
            assert_eq!(out.outflow_kg_s, inside_kg_s);
            assert!(state.temperature_k > GAS_TEMPERATURE_FLOOR_K);

            // A millionth outside it: cut to the limit, and the result says so. The gas
            // that stays is at the floor.
            let outside_kg_s = (1.0 + 1e-6) * limit_kg / dt_s;
            let mut state = start;
            let out = balanced_step(&spec, &mut state, &[], outside_kg_s, 0.0, &gas, dt_s);
            assert!(out.outflow_limited && !out.temperature_limited);
            assert!(close(dt_s * out.outflow_kg_s, limit_kg, 1e-15));
            assert!(close(state.mass_kg, mass_kg - limit_kg, 1e-14));
            assert_eq!(state.temperature_k, GAS_TEMPERATURE_FLOOR_K);

            // Asked for ten times the gas it holds, it gives the same and no more.
            let mut drained = start;
            let far = balanced_step(
                &spec,
                &mut drained,
                &[],
                10.0 * mass_kg / dt_s,
                0.0,
                &gas,
                dt_s,
            );
            assert_eq!(far, out);
            assert_eq!(drained, state);
        }
    }
}

#[test]
fn an_outflow_at_the_limit_is_not_flagged_for_the_rounding_of_the_limit() {
    // Asked for the limit itself, the volume gives it and nothing is cut short. The gas
    // that stays is at the floor to rounding, on one side of it or the other; neither
    // is a step whose energy is not kept. A step of a power of two makes `dt · ṁ` the
    // limit to the bit.
    let gas = air();
    let spec = GasVolumeSpec { volume_m3: 1.0 };
    for i in 0..200 {
        let start = GasVolumeState {
            mass_kg: 0.25 + 0.013 * f64::from(i),
            temperature_k: 220.0 + 1.7 * f64::from(i),
        };
        let limit_kg = gas_outflow_limit_kg(&start, &gas).unwrap();
        let mut state = start;
        let out = balanced_step(&spec, &mut state, &[], limit_kg / 0.5, 0.0, &gas, 0.5);
        assert!(!out.outflow_limited && !out.temperature_limited);
        assert_eq!(0.5 * out.outflow_kg_s, limit_kg);
        assert!((state.temperature_k - GAS_TEMPERATURE_FLOOR_K).abs() < 1e-9);
        assert!(state.temperature_k >= GAS_TEMPERATURE_FLOOR_K);
    }
}

#[test]
fn what_enters_during_a_step_does_not_raise_the_limit() {
    // The limit of a volume is what it holds as the step begins, whatever comes in: a
    // host can then cut the flows of a whole set before it steps any volume.
    let gas = air();
    let gamma = gas.adiabatic_index();
    let spec = GasVolumeSpec { volume_m3: 1.0 };

    // An empty volume that is filled and drawn on in one step gives nothing in that
    // step, and what came in is all there: 0.0625 kg at γ times its 320 K.
    let mut state = GasVolumeState {
        mass_kg: 0.0,
        temperature_k: 300.0,
    };
    let out = balanced_step(&spec, &mut state, &[(0.125, 320.0)], 2.0, 0.0, &gas, 0.5);
    assert!(out.outflow_limited && !out.temperature_limited);
    assert_eq!(out.outflow_kg_s, 0.0);
    assert_eq!(state.mass_kg, 0.0625);
    assert!(close(state.temperature_k, gamma * 320.0, 1e-14));

    // A volume that holds gas gives its limit, and what comes in mixes with what
    // stays: the rest at the floor temperature and 0.0625 kg bringing γ · 320 K each.
    let start = GasVolumeState {
        mass_kg: 0.25,
        temperature_k: 300.0,
    };
    let limit_kg = gas_outflow_limit_kg(&start, &gas).unwrap();
    let mut state = start;
    let out = balanced_step(&spec, &mut state, &[(0.125, 320.0)], 2.0, 0.0, &gas, 0.5);
    assert!(out.outflow_limited && !out.temperature_limited);
    assert!(close(0.5 * out.outflow_kg_s, limit_kg, 1e-15));
    let rest_kg = 0.25 - limit_kg;
    assert!(close(state.mass_kg, rest_kg + 0.0625, 1e-14));
    let mixed_k = (rest_kg * GAS_TEMPERATURE_FLOOR_K + gamma * 0.0625 * 320.0) / (rest_kg + 0.0625);
    assert!(close(state.temperature_k, mixed_k, 1e-13));
}
