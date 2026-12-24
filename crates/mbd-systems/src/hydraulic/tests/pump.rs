//! What a pump asks of its shaft, whether it delivers into the circuit or not.

use super::{LEAK_M3_S_PA, SPEED_RAD_S, actuator, at, circuit, close, extend, input, pump};
use crate::hydraulic::{HydraulicPumpSpec, OpenCentreOutput, OpenCentreState, step_open_centre};

/// One step with one pump at work holding the circuit at the relief setting, 20 MPa,
/// against an actuator that 50 kN keeps from moving, and `second` on the same circuit
/// at `second_rad_s`.
fn stalled_with(second: HydraulicPumpSpec, second_rad_s: f64) -> OpenCentreOutput {
    let spec = circuit();
    let pumps = [pump(LEAK_M3_S_PA), second];
    let mut state = OpenCentreState::full(&spec);
    let mut positions = [at(0.5)];
    let demands = [extend(1, 5.0e4)];
    let speeds = [SPEED_RAD_S, second_rad_s];
    let given = input(&speeds, &demands);
    let out = step_open_centre(
        &spec,
        &pumps,
        &[actuator(1)],
        &mut state,
        &mut positions,
        &given,
    );
    out.unwrap()
}

#[test]
fn pump_that_delivers_nothing_asks_its_shaft_only_for_what_it_holds() {
    // A second pump at rest delivers nothing and asks nothing of its shaft, while
    // the pump at work carries 1.0e-6 m³/rad * 20 MPa = 20 N·m.
    let resting = pump(LEAK_M3_S_PA);
    let out = stalled_with(resting, 0.0);
    assert_eq!(out.pressure_pa, 2.0e7);
    assert_eq!(out.pump_flow_m3_s[1], 0.0);
    let at_work_nm = pump(LEAK_M3_S_PA).shaft_torque_nm(SPEED_RAD_S, out.pressure_pa);
    assert!(close(at_work_nm, 20.0));
    let resting_nm = resting.shaft_torque_nm(0.0, out.pressure_pa);

    // A second pump at 50 rad/s with a leak of 1.0e-11 m³/s per Pa holds no more
    // than 1.0e-6 * 50 / 1.0e-11 = 5 MPa, where its leak takes all it displaces. It
    // delivers nothing into 20 MPa and carries 1.0e-6 m³/rad * 5 MPa = 5 N·m.
    let slow = pump(1.0e-11);
    let out = stalled_with(slow, 50.0);
    assert_eq!(out.pressure_pa, 2.0e7);
    assert_eq!(out.pump_flow_m3_s[1], 0.0);
    let slow_nm = slow.shaft_torque_nm(50.0, out.pressure_pa);

    assert!(
        resting_nm == 0.0 && close(slow_nm, 5.0),
        "the pump at rest asks {resting_nm} N·m and the slow one {slow_nm} N·m"
    );
}

#[test]
fn shaft_torque_follows_the_pressure_the_pump_holds() {
    // A leak of 1.0e-11 m³/s per Pa takes all of 4.0e-4 m³/s at 40 MPa. Up to there
    // the pump holds the circuit and carries 1 N·m for each MPa of it; beyond, it
    // stays at the 40 N·m of its own 40 MPa.
    let worn = pump(1.0e-11);
    assert_eq!(worn.shaft_torque_nm(SPEED_RAD_S, 0.0), 0.0);
    assert!(close(worn.shaft_torque_nm(SPEED_RAD_S, 2.0e7), 20.0));
    assert!(close(worn.shaft_torque_nm(SPEED_RAD_S, 4.0e7), 40.0));
    assert!(close(worn.shaft_torque_nm(SPEED_RAD_S, 6.0e7), 40.0));
    // At half the speed it holds half the pressure: 20 MPa, 20 N·m.
    assert!(close(worn.shaft_torque_nm(0.5 * SPEED_RAD_S, 6.0e7), 20.0));

    // A pump with no leak holds any pressure as soon as it turns, and none at rest.
    let tight = pump(0.0);
    assert!(close(tight.shaft_torque_nm(1.0, 6.0e7), 60.0));
    assert_eq!(tight.shaft_torque_nm(0.0, 6.0e7), 0.0);

    // What the shaft gives is never less than what the fluid takes away:
    // torque * speed against pressure * flow, the difference being the leak's.
    for pressure_pa in [5.0e5, 2.0e7, 4.0e7, 6.0e7] {
        let shaft_w = worn.shaft_torque_nm(SPEED_RAD_S, pressure_pa) * SPEED_RAD_S;
        let fluid_w = pressure_pa * worn.flow_m3_s(SPEED_RAD_S, pressure_pa);
        assert!(shaft_w >= fluid_w);
    }
}
