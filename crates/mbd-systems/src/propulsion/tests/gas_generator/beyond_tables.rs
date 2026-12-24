use super::{INLET_K, nothing_given, small_core, table};
use crate::propulsion::{
    GasGeneratorSpec, GasGeneratorState, GasGeneratorStepInput, GasGeneratorStepOutput,
    step_gas_generator,
};

/// Step of these runs, s.
const DT_S: f64 = 1.0 / 60.0;
/// Steps in two minutes.
const TWO_MINUTES: u32 = 7_200;

/// The small core at the last point of its tables, 3000 rad/s, with a full manifold.
fn at_the_last_point(lit: bool) -> GasGeneratorState {
    GasGeneratorState {
        speed_rad_s: 3000.0,
        lit,
        manifold_kg: small_core().manifold_kg,
        ..GasGeneratorState::at_rest(INLET_K)
    }
}

/// Takes `steps` steps, at least one, under one input. Returns the report of the last
/// and the highest speed any of them ended at, rad/s.
fn advance(
    spec: &GasGeneratorSpec,
    state: &mut GasGeneratorState,
    input: &GasGeneratorStepInput,
    steps: u32,
) -> (GasGeneratorStepOutput, f64) {
    let mut report = step_gas_generator(spec, state, input, DT_S).unwrap();
    let mut top_rad_s = state.speed_rad_s;
    for _ in 1..steps {
        report = step_gas_generator(spec, state, input, DT_S).unwrap();
        top_rad_s = top_rad_s.max(state.speed_rad_s);
    }
    (report, top_rad_s)
}

#[test]
fn more_fuel_than_the_last_point_needs_settles_the_rotor_a_little_above_it() {
    let spec = small_core();
    let mut state = at_the_last_point(true);
    // The last point, full speed, holds on 0.12 kg/s. This is 0.13 kg/s.
    let input = GasGeneratorStepInput {
        fuel_kg_s: 0.13,
        ..nothing_given()
    };
    let (report, top_rad_s) = advance(&spec, &mut state, &input, TWO_MINUTES);

    // Above the last point the sustaining fuel goes on along its last segment, 0.18 kg/s
    // per unit of speed fraction, and meets 0.13 kg/s at 1 + 0.01 / 0.18 of full speed.
    // The rotor comes to that speed from below and holds it.
    let settled = 1.0 + 0.01 / 0.18;
    let speed_fraction = state.speed_rad_s / spec.full_speed_rad_s;
    assert!(
        (speed_fraction - settled).abs() < 1e-9,
        "speed fraction {speed_fraction} after two minutes, gas {} K",
        report.gas_k
    );
    assert!(top_rad_s <= settled * spec.full_speed_rad_s + 1e-6);
    assert!(report.lit);
    assert!(report.acceleration_rad_s2.abs() < 1e-6);

    // The drag goes on with its 70 N·m per unit of speed fraction, and the turbine
    // meets it.
    let drag_nm = 50.0 + 70.0 * (0.01 / 0.18);
    assert!((report.drag_torque_nm - drag_nm).abs() < 1e-6);
    assert!((report.turbine_torque_nm - drag_nm).abs() < 1e-6);
    // The air holds the 2.5 of its last point, so the gas stands
    // 400 K * (0.13 / 0.03) / 2.5 above the inlet.
    let gas_k = INLET_K + 400.0 * (0.13 / 0.03) / 2.5;
    assert!(
        (report.gas_k - gas_k).abs() < 1e-9,
        "gas {} K",
        report.gas_k
    );

    // Back on the fuel that holds the last point, the rotor comes back to it.
    let input = GasGeneratorStepInput {
        fuel_kg_s: 0.12,
        ..nothing_given()
    };
    advance(&spec, &mut state, &input, TWO_MINUTES);
    assert!(
        (state.speed_rad_s - 3000.0).abs() < 1e-6,
        "speed {} rad/s on the fuel of the last point",
        state.speed_rad_s
    );
}

#[test]
fn more_torque_than_the_last_point_drags_settles_where_the_drag_meets_it() {
    let spec = small_core();
    let mut state = at_the_last_point(false);
    // No fuel and no flame: 60 N·m on the shaft against the 50 N·m the last point drags.
    let input = GasGeneratorStepInput {
        shaft_torque_nm: 60.0,
        ..nothing_given()
    };
    let (report, top_rad_s) = advance(&spec, &mut state, &input, TWO_MINUTES);

    // The drag goes on with its 70 N·m per unit of speed fraction and meets 60 N·m at
    // 1 + 10 / 70 of full speed.
    let settled = 1.0 + 10.0 / 70.0;
    let speed_fraction = state.speed_rad_s / spec.full_speed_rad_s;
    assert!(
        (speed_fraction - settled).abs() < 1e-9,
        "speed fraction {speed_fraction} after two minutes"
    );
    assert!(top_rad_s <= settled * spec.full_speed_rad_s + 1e-6);
    assert!((report.drag_torque_nm - 60.0).abs() < 1e-6);
    assert_eq!(report.turbine_torque_nm, 0.0);
    assert!(report.acceleration_rad_s2.abs() < 1e-6);
}

#[test]
fn below_its_first_point_a_table_holds_its_first_value() {
    // Tables that start at a quarter and at half of full speed. Lines through their
    // first two points would reach rest at -5 N·m of drag, at -0.06 kg/s of sustaining
    // fuel and at -0.5 of the idle air.
    let mut spec = small_core();
    spec.drag_nm = table(&[(0.25, 5.0), (0.5, 15.0), (1.0, 50.0)]);
    spec.sustain_fuel_kg_s = table(&[(0.5, 0.03), (1.0, 0.12)]);
    spec.air_fraction = table(&[(0.5, 1.0), (1.0, 2.5)]);

    // At rest the drag is the 5 N·m of the first point: 4 N·m on the shaft turn nothing.
    let mut state = GasGeneratorState::at_rest(INLET_K);
    let input = GasGeneratorStepInput {
        shaft_torque_nm: 4.0,
        ..nothing_given()
    };
    let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    assert_eq!(report.drag_torque_nm, 5.0);
    assert_eq!(report.acceleration_rad_s2, 0.0);
    assert_eq!(state.speed_rad_s, 0.0);

    // At a tenth of full speed, lit, the 0.03 kg/s of the first point hold the speed
    // against that drag, in the idle air of the first point: 400 K above the inlet.
    let mut state = GasGeneratorState {
        speed_rad_s: 300.0,
        lit: true,
        manifold_kg: spec.manifold_kg,
        ..GasGeneratorState::at_rest(INLET_K)
    };
    let input = GasGeneratorStepInput {
        fuel_kg_s: 0.03,
        ..nothing_given()
    };
    let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    assert_eq!(report.turbine_torque_nm, 5.0);
    assert_eq!(state.speed_rad_s, 300.0);
    assert_eq!(report.gas_k, INLET_K + 400.0);
}

#[test]
fn however_much_fuel_is_given_the_rotor_settles() {
    let spec = small_core();
    let mut state = at_the_last_point(true);
    // 1 kg/s, more than eight times what the last point holds on.
    let input = GasGeneratorStepInput {
        fuel_kg_s: 1.0,
        ..nothing_given()
    };
    let (report, top_rad_s) = advance(&spec, &mut state, &input, TWO_MINUTES);

    // Above its last point the air holds the 2.5 of that point, which burn
    // 0.12 * 2.5 = 0.3 kg/s; the rest pools. The sustaining fuel goes on rising and
    // meets 0.3 kg/s at 1 + 0.18 / 0.18 = 2 times full speed. There the rotor settles,
    // with the gas at the 400 K * 0.12 / 0.03 = 1600 K above the inlet of the air limit.
    let speed_fraction = state.speed_rad_s / spec.full_speed_rad_s;
    assert!(
        (speed_fraction - 2.0).abs() < 1e-9,
        "speed fraction {speed_fraction} after two minutes, {} at the most, gas {} K",
        top_rad_s / spec.full_speed_rad_s,
        report.gas_k
    );
    assert!(top_rad_s <= 2.0 * spec.full_speed_rad_s + 1e-6);
    assert!((report.burnt_fuel_kg_s - 0.3).abs() < 1e-12);
    assert!(report.fuel_pooled);
    assert!((report.gas_k - (INLET_K + 1600.0)).abs() < 1e-9);
    assert!(report.acceleration_rad_s2.abs() < 1e-6);
}

#[test]
fn the_flattest_tables_accepted_still_bound_the_rotor() {
    // Drag and sustaining fuel that end as flat as `validate` lets them: over their last
    // segment they rise half as steeply as a line from rest to their last point.
    let mut spec = small_core();
    spec.drag_nm = table(&[(0.0, 1.0), (0.5, 36.0), (1.0, 48.0)]);
    spec.sustain_fuel_kg_s = table(&[(0.0, 0.01), (0.5, 0.093_75), (1.0, 0.125)]);
    assert!(spec.validate().is_ok());

    // Twice what the last point takes, as fuel, as torque and as half of each, goes to
    // 2 * 2 - 1 = 3 times the speed of the last point and no further; three times, which
    // the air here only allows as torque, to 5 times. The rotor closes in with a time
    // constant of 12.5 s; it is given ten minutes.
    for (fuel_kg_s, shaft_torque_nm, bound) in [
        (0.25, 0.0, 3.0),
        (0.0, 96.0, 3.0),
        (0.125, 48.0, 3.0),
        (0.0, 144.0, 5.0),
    ] {
        let mut state = at_the_last_point(true);
        let input = GasGeneratorStepInput {
            fuel_kg_s,
            shaft_torque_nm,
            ..nothing_given()
        };
        let (report, top_rad_s) = advance(&spec, &mut state, &input, 5 * TWO_MINUTES);
        let speed_fraction = state.speed_rad_s / spec.full_speed_rad_s;
        assert!(
            (speed_fraction - bound).abs() < 1e-9,
            "{fuel_kg_s} kg/s and {shaft_torque_nm} N·m: speed fraction {speed_fraction}"
        );
        assert!(top_rad_s <= bound * spec.full_speed_rad_s + 1e-6);
        assert!(report.acceleration_rad_s2.abs() < 1e-6);
    }

    // Steeper tables settle lower: the small core on two and a half times the fuel of its
    // last point at 2 times that speed, where the flattest would let it go to 4.
    let spec = small_core();
    let mut state = at_the_last_point(true);
    let input = GasGeneratorStepInput {
        fuel_kg_s: 0.3,
        ..nothing_given()
    };
    advance(&spec, &mut state, &input, TWO_MINUTES);
    assert!((state.speed_rad_s / spec.full_speed_rad_s - 2.0).abs() < 1e-9);
}

#[test]
fn a_load_does_not_lower_the_bound_on_the_speed() {
    // Drag as the square of the speed, 50 N·m at the last point, sustaining fuel as flat
    // as is accepted, twice its last value burnt, and a load of 45 N·m on the shaft.
    let mut spec = small_core();
    spec.drag_nm = table(&[(0.0, 0.0), (0.5, 12.5), (0.9, 40.5), (1.0, 50.0)]);
    spec.sustain_fuel_kg_s = table(&[(0.0, 0.01), (0.5, 0.093_75), (1.0, 0.125)]);
    let mut state = at_the_last_point(true);
    let input = GasGeneratorStepInput {
        fuel_kg_s: 0.25,
        shaft_torque_nm: -45.0,
        ..nothing_given()
    };
    let (report, top_rad_s) = advance(&spec, &mut state, &input, 5 * TWO_MINUTES);

    // At 1 + x times full speed the drag is 50 + 95 x and the turbine gives 2 / (1 + x / 2)
    // of it. What is over carries the load where 47.5 x² - 47.5 x - 5 = 0, x = 1.096.
    let settled = 1.0 + 0.5 * (1.0 + (1.0_f64 + 20.0 / 47.5).sqrt());
    let speed_fraction = state.speed_rad_s / spec.full_speed_rad_s;
    assert!((speed_fraction - settled).abs() < 1e-9, "{speed_fraction}");
    assert!(report.acceleration_rad_s2.abs() < 1e-6);
    // With the load taken off, r would be 2 - 45 / 50 = 1.1 and the bound 1.2. It is
    // 2 * 2 - 1 = 3, from the fuel alone.
    assert!(speed_fraction > 1.2 && top_rad_s < 3.0 * spec.full_speed_rad_s);
}
