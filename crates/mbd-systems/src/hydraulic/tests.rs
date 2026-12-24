use super::{
    ActuatorDemand, ActuatorSpec, ActuatorState, HydraulicPumpSpec, OpenCentreInput,
    OpenCentreOutput, OpenCentreSpec, OpenCentreState, step_open_centre,
};
use crate::error::SystemsError;

mod accumulator;
mod pump;
mod sharing;

/// Duration of a step, s.
const DT_S: f64 = 0.125;
/// Shaft speed of a pump at work, rad/s.
const SPEED_RAD_S: f64 = 400.0;
/// Internal leak of a worn pump, m³/s per Pa: 1.0e-5 m³/s at 10 MPa.
const LEAK_M3_S_PA: f64 = 1.0e-12;

/// Relief at 20 MPa, idle at 0.5 MPa, 4 litres in the reservoir.
fn circuit() -> OpenCentreSpec {
    OpenCentreSpec {
        relief_pa: 2.0e7,
        idle_pa: 5.0e5,
        reservoir_m3: 0.004,
    }
}

/// 1 cm³ per radian: 4.0e-4 m³/s at 400 rad/s before any leak.
fn pump(leak_m3_s_pa: f64) -> HydraulicPumpSpec {
    HydraulicPumpSpec {
        displacement_m3_rad: 1.0e-6,
        leak_m3_s_pa,
    }
}

/// 20 cm² over 0.25 m: 5.0e-4 m³ from one end to the other.
fn actuator(id: u16) -> ActuatorSpec {
    ActuatorSpec {
        id,
        area_m2: 0.002,
        stroke_m: 0.25,
    }
}

fn at(position: f64) -> ActuatorState {
    ActuatorState { position }
}

fn extend(id: u16, load_n: f64) -> ActuatorDemand {
    ActuatorDemand {
        id,
        direction: 1,
        load_n,
    }
}

fn input<'a>(speeds_rad_s: &'a [f64], demands: &'a [ActuatorDemand]) -> OpenCentreInput<'a> {
    OpenCentreInput {
        pump_speed_rad_s: speeds_rad_s,
        demands,
        leak_m3_s: 0.0,
        dt_s: DT_S,
    }
}

/// One step of `circuit` with every pump at `SPEED_RAD_S` and a full reservoir.
fn step(
    pumps: &[HydraulicPumpSpec],
    actuators: &[ActuatorSpec],
    positions: &mut [ActuatorState],
    demands: &[ActuatorDemand],
) -> OpenCentreOutput {
    let spec = circuit();
    let mut state = OpenCentreState::full(&spec);
    let speeds = vec![SPEED_RAD_S; pumps.len()];
    let given = input(&speeds, demands);
    step_open_centre(&spec, pumps, actuators, &mut state, positions, &given).unwrap()
}

fn close(actual: f64, expected: f64) -> bool {
    (actual - expected).abs() <= 1.0e-12 * expected.abs()
}

/// What a result was refused for: the field of a bad number, or the kind of refusal.
fn refusal<T>(result: Result<T, SystemsError>) -> &'static str {
    match result {
        Ok(_) => "none",
        Err(SystemsError::InvalidParameter { field, .. }) => field,
        Err(SystemsError::InvalidConfig { .. }) => "config",
        Err(SystemsError::DuplicateId { .. }) => "duplicate",
        Err(SystemsError::UnknownId { .. }) => "unknown",
        Err(_) => "other",
    }
}

#[test]
fn circuit_idles_at_low_pressure_while_nothing_is_selected() {
    let pumps = [pump(LEAK_M3_S_PA)];
    let actuators = [actuator(1)];
    let mut positions = [at(0.5)];

    let out = step(&pumps, &actuators, &mut positions, &[]);
    assert!(!out.loaded);
    assert_eq!(out.pressure_pa, 5.0e5);
    // 1.0e-6 * 400 - 1.0e-12 * 5.0e5 = 4.0e-4 - 5.0e-7 = 3.995e-4 m³/s.
    assert!(close(out.pump_flow_m3_s[0], 3.995e-4));
    assert_eq!(out.fluid_m3, 0.004);
    assert_eq!(positions[0].position, 0.5);

    // A demand that asks for no motion leaves the bypass open, whatever its load.
    let hold = [ActuatorDemand {
        id: 1,
        direction: 0,
        load_n: 5.0e4,
    }];
    let out = step(&pumps, &actuators, &mut positions, &hold);
    assert!(!out.loaded);
    assert_eq!(out.pressure_pa, 5.0e5);
    assert_eq!(positions[0].position, 0.5);

    // Pumps at rest circulate nothing and hold no pressure.
    let spec = circuit();
    let mut state = OpenCentreState::full(&spec);
    let rest = input(&[0.0], &[]);
    let out = step_open_centre(&spec, &pumps, &actuators, &mut state, &mut positions, &rest);
    let out = out.unwrap();
    assert_eq!(out.pressure_pa, 0.0);
    assert_eq!(out.pump_flow_m3_s[0], 0.0);
}

#[test]
fn light_or_helping_load_leaves_the_circuit_at_its_idle_pressure() {
    // One worn pump and an actuator at half its stroke. With nothing selected the
    // circuit idles at 0.5 MPa and the shaft carries 1.0e-6 m³/rad * 0.5 MPa = 0.5 N·m.
    let pumps = [pump(LEAK_M3_S_PA)];
    let actuators = [actuator(1)];
    let mut positions = [at(0.5)];
    let idle = step(&pumps, &actuators, &mut positions, &[]);
    assert_eq!(idle.pressure_pa, 5.0e5);

    // Selected with no load, with 10 kN that helps the motion, and with 500 N, which
    // by itself needs 500 N / 0.002 m² = 0.25 MPa: the fluid still circulates through
    // the lines, so the pressure is the idle pressure in all three.
    let selected = [0.0, -1.0e4, 5.0e2].map(|load_n| {
        let mut positions = [at(0.5)];
        let out = step(&pumps, &actuators, &mut positions, &[extend(1, load_n)]);
        assert!(out.loaded);
        (out, positions[0].position)
    });
    let pressures_pa = selected.each_ref().map(|(out, _)| out.pressure_pa);
    assert_eq!(pressures_pa, [5.0e5, 5.0e5, 5.0e5]);
    for (out, position) in selected {
        let torque_nm = pumps[0].shaft_torque_nm(SPEED_RAD_S, out.pressure_pa);
        assert!(close(torque_nm, 0.5));
        // The pump gives its idle flow, 3.995e-4 m³/s, and the actuator travels
        // 0.125 s * 3.995e-4 m³/s / 5.0e-4 m³ = 0.099875 of its stroke.
        assert!(close(out.pump_flow_m3_s[0], 3.995e-4));
        assert!(close(position, 0.599875));
    }

    // A load that needs more than the idle pressure sets it: 2 kN / 0.002 m² = 1 MPa.
    let mut positions = [at(0.5)];
    let out = step(&pumps, &actuators, &mut positions, &[extend(1, 2.0e3)]);
    assert!(close(out.pressure_pa, 1.0e6));

    // Pumps that hold less than the idle pressure give what they hold: a leak of
    // 1.0e-9 m³/s per Pa takes all of 4.0e-4 m³/s at 0.4 MPa.
    // Nothing is left to move even an actuator without a load.
    let weak = [pump(1.0e-9)];
    let mut positions = [at(0.5)];
    let out = step(&weak, &actuators, &mut positions, &[extend(1, 0.0)]);
    assert!(close(out.pressure_pa, 4.0e5));
    assert!(out.pump_flow_m3_s[0] < 1.0e-18);
    assert!((positions[0].position - 0.5).abs() < 1.0e-15);
}

#[test]
fn actuator_travel_time_follows_from_area_stroke_and_pump_flow() {
    // No leak and no load: 4.0e-4 m³/s into 0.002 m² * 0.25 m = 5.0e-4 m³ takes
    // 1.25 s, ten steps of 0.125 s, a tenth of the stroke in each. With no load to
    // move, the circuit stays at the 0.5 MPa it takes to circulate.
    let pumps = [pump(0.0)];
    let actuators = [actuator(1)];
    let mut positions = [at(0.0)];
    let demands = [extend(1, 0.0)];
    for _ in 0..9 {
        let out = step(&pumps, &actuators, &mut positions, &demands);
        assert!(out.loaded);
        assert_eq!(out.pressure_pa, 5.0e5);
        assert!(close(out.pump_flow_m3_s[0], 4.0e-4));
    }
    assert!(close(positions[0].position, 0.9));
    assert!(positions[0].position < 1.0);
    step(&pumps, &actuators, &mut positions, &demands);
    assert!(close(positions[0].position, 1.0));

    // It stops at the end of its stroke; still selected, it dead-heads the pump.
    step(&pumps, &actuators, &mut positions, &demands);
    assert_eq!(positions[0].position, 1.0);
    let out = step(&pumps, &actuators, &mut positions, &demands);
    assert_eq!(positions[0].position, 1.0);
    assert_eq!(out.pressure_pa, 2.0e7);

    // Against 20 kN the circuit needs 20 kN / 0.002 m² = 10 MPa, where the worn pump
    // gives 4.0e-4 - 1.0e-12 * 1.0e7 = 3.9e-4 m³/s: four steps travel
    // 4 * 0.125 s * 3.9e-4 m³/s / 5.0e-4 m³ = 0.39 of the stroke.
    let worn = [pump(LEAK_M3_S_PA)];
    let mut positions = [at(0.0)];
    let demands = [extend(1, 2.0e4)];
    for _ in 0..4 {
        let out = step(&worn, &actuators, &mut positions, &demands);
        assert!(close(out.pressure_pa, 1.0e7));
        assert!(close(out.pump_flow_m3_s[0], 3.9e-4));
    }
    assert!(close(positions[0].position, 0.39));
}

#[test]
fn two_pumps_move_an_actuator_twice_as_fast_as_one() {
    let actuators = [actuator(1)];
    let demands = [extend(1, 2.0e4)];

    // One worn pump travels 0.39 of the stroke in four steps (see above).
    let one = [pump(LEAK_M3_S_PA)];
    let mut alone = [at(0.0)];
    for _ in 0..4 {
        step(&one, &actuators, &mut alone, &demands);
    }

    // Two of them give 2 * 3.9e-4 m³/s at the same 10 MPa: the same travel in two.
    let two = [pump(LEAK_M3_S_PA), pump(LEAK_M3_S_PA)];
    let mut together = [at(0.0)];
    for _ in 0..2 {
        let out = step(&two, &actuators, &mut together, &demands);
        assert!(close(out.pressure_pa, 1.0e7));
        assert!(close(out.pump_flow_m3_s[0], 3.9e-4));
        assert!(close(out.pump_flow_m3_s[1], 3.9e-4));
    }
    assert!(close(alone[0].position, 0.39));
    assert!(close(together[0].position, 0.39));

    // The other way, from the far end: 1 - 0.39 = 0.61.
    let retract = [ActuatorDemand {
        id: 1,
        direction: -1,
        load_n: 2.0e4,
    }];
    let mut back = [at(1.0)];
    for _ in 0..2 {
        step(&two, &actuators, &mut back, &retract);
    }
    assert!(close(back[0].position, 0.61));
}

#[test]
fn stalled_actuator_holds_the_circuit_at_relief_pressure() {
    // 50 kN on 0.002 m² would need 25 MPa; the relief valve opens at 20 MPa.
    let pumps = [pump(LEAK_M3_S_PA)];
    let actuators = [actuator(1)];
    let mut positions = [at(0.5)];
    let out = step(&pumps, &actuators, &mut positions, &[extend(1, 5.0e4)]);
    assert!(out.loaded);
    assert_eq!(out.pressure_pa, 2.0e7);
    assert_eq!(positions[0].position, 0.5);
    // The pump goes on delivering over the relief valve: 4.0e-4 - 1.0e-12 * 2.0e7.
    assert!(close(out.pump_flow_m3_s[0], 3.8e-4));
    // Its shaft carries 1.0e-6 m³/rad * 20 MPa = 20 N·m.
    let torque_nm = pumps[0].shaft_torque_nm(SPEED_RAD_S, out.pressure_pa);
    assert!(close(torque_nm, 20.0));

    // A pump whose leak takes all it displaces at 4.0e-4 / 1.0e-10 = 4 MPa cannot reach
    // the relief setting: the circuit stalls there and nothing flows.
    let weak = [pump(1.0e-10)];
    let out = step(&weak, &actuators, &mut positions, &[extend(1, 5.0e4)]);
    assert!(close(out.pressure_pa, 4.0e6));
    assert!(out.pump_flow_m3_s[0] < 1.0e-15);
    assert_eq!(positions[0].position, 0.5);
}

#[test]
fn selected_actuators_share_the_flow_equally() {
    let pumps = [pump(0.0)];
    let actuators = [actuator(1), actuator(2)];
    let both = [extend(1, 0.0), extend(2, 0.0)];

    // 5.0e-5 m³ in the step, half to each: 2.5e-5 / 5.0e-4 = 0.05 of the stroke.
    let mut positions = [at(0.0), at(0.0)];
    step(&pumps, &actuators, &mut positions, &both);
    assert!(close(positions[0].position, 0.05));
    assert!(close(positions[1].position, 0.05));

    // The first has 0.04 of its stroke left: it takes 2.0e-5 m³ of its half and
    // stops, and the second has the other 3.0e-5 m³, 0.06 of its stroke.
    let mut positions = [at(0.96), at(0.0)];
    step(&pumps, &actuators, &mut positions, &both);
    assert_eq!(positions[0].position, 1.0);
    assert!(close(positions[1].position, 0.06));

    // The demands may come in any order.
    let reversed = [extend(2, 0.0), extend(1, 0.0)];
    let mut again = [at(0.96), at(0.0)];
    step(&pumps, &actuators, &mut again, &reversed);
    assert_eq!(again[0].position.to_bits(), positions[0].position.to_bits());
    assert_eq!(again[1].position.to_bits(), positions[1].position.to_bits());

    // The heavier load sets the pressure for both: 30 kN / 0.002 m² = 15 MPa.
    let mut positions = [at(0.0), at(0.0)];
    let out = step(
        &pumps,
        &actuators,
        &mut positions,
        &[extend(1, 1.0e4), extend(2, 3.0e4)],
    );
    assert!(close(out.pressure_pa, 1.5e7));
}

#[test]
fn leak_empties_the_reservoir_and_the_pumps_then_deliver_nothing() {
    let spec = circuit();
    let pumps = [pump(LEAK_M3_S_PA)];
    let actuators = [actuator(1)];
    let mut positions = [at(0.25)];
    let mut state = OpenCentreState::full(&spec);
    // 0.001 m³/s for 0.5 s takes 0.0005 m³ a step: the 0.004 m³ are gone in eight.
    let leaking = OpenCentreInput {
        leak_m3_s: 0.001,
        dt_s: 0.5,
        ..input(&[SPEED_RAD_S], &[])
    };
    for _ in 0..4 {
        let out = step_open_centre(
            &spec,
            &pumps,
            &actuators,
            &mut state,
            &mut positions,
            &leaking,
        )
        .unwrap();
        assert_eq!(out.pressure_pa, 5.0e5);
    }
    assert!(close(state.fluid_m3, 0.002));
    for _ in 0..6 {
        step_open_centre(
            &spec,
            &pumps,
            &actuators,
            &mut state,
            &mut positions,
            &leaking,
        )
        .unwrap();
    }
    assert_eq!(state.fluid_m3, 0.0);

    // Dry: no flow and no pressure, and a selected actuator stays where it is.
    let demands = [extend(1, 0.0)];
    let dry = input(&[SPEED_RAD_S], &demands);
    let out = step_open_centre(&spec, &pumps, &actuators, &mut state, &mut positions, &dry);
    let out = out.unwrap();
    assert!(out.loaded);
    assert_eq!(out.pressure_pa, 0.0);
    assert_eq!(out.pump_flow_m3_s[0], 0.0);
    assert_eq!(out.fluid_m3, 0.0);
    assert_eq!(positions[0].position, 0.25);
}

/// A run that moves two actuators against loads, then holds, with a slow leak.
fn trace() -> Vec<u64> {
    let spec = circuit();
    let pumps = [pump(LEAK_M3_S_PA), pump(3.0e-12)];
    let actuators = [actuator(1), actuator(2)];
    let mut positions = [at(0.1), at(0.7)];
    let mut state = OpenCentreState::full(&spec);
    let demands = [extend(2, 7.0e3), extend(1, 1.3e4)];
    let mut bits = Vec::new();
    for tick in 0..30 {
        let moving: &[ActuatorDemand] = if tick < 20 { &demands } else { &[] };
        let stepping = OpenCentreInput {
            leak_m3_s: 1.0e-5,
            ..input(&[SPEED_RAD_S, 310.0], moving)
        };
        let out = step_open_centre(
            &spec,
            &pumps,
            &actuators,
            &mut state,
            &mut positions,
            &stepping,
        )
        .unwrap();
        bits.push(out.pressure_pa.to_bits());
        bits.push(out.fluid_m3.to_bits());
        bits.extend(out.pump_flow_m3_s.iter().map(|flow| flow.to_bits()));
        bits.extend(positions.iter().map(|state| state.position.to_bits()));
    }
    bits
}

#[test]
fn same_input_twice_gives_the_same_bits() {
    assert_eq!(trace(), trace());
}

#[test]
fn bad_circuit_input_is_refused() {
    let spec = circuit();
    let pumps = [pump(LEAK_M3_S_PA)];
    let actuators = [actuator(1)];
    let mut positions = [at(0.5)];
    let mut state = OpenCentreState::full(&spec);
    let check = |given: &OpenCentreInput<'_>| {
        let mut positions = [at(0.5)];
        let mut state = OpenCentreState::full(&spec);
        let out = step_open_centre(&spec, &pumps, &actuators, &mut state, &mut positions, given);
        refusal(out)
    };

    assert_eq!(check(&input(&[SPEED_RAD_S], &[])), "none");
    assert_eq!(check(&input(&[-1.0], &[])), "open_centre.pump_speed_rad_s");
    assert_eq!(check(&input(&[SPEED_RAD_S, SPEED_RAD_S], &[])), "config");
    let nan_load = [extend(1, f64::NAN)];
    assert_eq!(
        check(&input(&[SPEED_RAD_S], &nan_load)),
        "actuator_demand.load_n"
    );
    let sideways = [ActuatorDemand {
        id: 1,
        direction: 2,
        load_n: 0.0,
    }];
    assert_eq!(
        check(&input(&[SPEED_RAD_S], &sideways)),
        "actuator_demand.direction"
    );
    assert_eq!(check(&input(&[SPEED_RAD_S], &[extend(9, 0.0)])), "unknown");
    let twice = [extend(1, 0.0), extend(1, 0.0)];
    assert_eq!(check(&input(&[SPEED_RAD_S], &twice)), "duplicate");
    let backwards = OpenCentreInput {
        dt_s: -DT_S,
        ..input(&[SPEED_RAD_S], &[])
    };
    assert_eq!(check(&backwards), "open_centre.dt_s");
    let gaining = OpenCentreInput {
        leak_m3_s: -1.0e-6,
        ..input(&[SPEED_RAD_S], &[])
    };
    assert_eq!(check(&gaining), "open_centre.leak_m3_s");

    // A bad circuit, a bad state and bad actuators.
    let good = input(&[SPEED_RAD_S], &[]);
    let inverted = OpenCentreSpec {
        idle_pa: 3.0e7,
        ..spec
    };
    let out = step_open_centre(
        &inverted,
        &pumps,
        &actuators,
        &mut state,
        &mut positions,
        &good,
    );
    assert_eq!(refusal(out), "config");
    let mut overfull = OpenCentreState { fluid_m3: 0.005 };
    let out = step_open_centre(
        &spec,
        &pumps,
        &actuators,
        &mut overfull,
        &mut positions,
        &good,
    );
    assert_eq!(refusal(out), "open_centre.fluid_m3");
    let same = [actuator(1), actuator(1)];
    let mut pair = [at(0.5), at(0.5)];
    let out = step_open_centre(&spec, &pumps, &same, &mut state, &mut pair, &good);
    assert_eq!(refusal(out), "duplicate");
    let out = step_open_centre(&spec, &pumps, &actuators, &mut state, &mut pair, &good);
    assert_eq!(refusal(out), "config");
    let mut beyond = [at(1.5)];
    let out = step_open_centre(&spec, &pumps, &actuators, &mut state, &mut beyond, &good);
    assert_eq!(refusal(out), "actuator.position");
}
