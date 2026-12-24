//! Gas-charged accumulator: the polytropic law, its limits, and how many brake
//! applications one charge gives.

use super::{close, refusal};
use crate::hydraulic::{
    AccumulatorSpec, AccumulatorState, accumulator_pressure_pa, polytropic_pressure_pa,
    step_accumulator,
};

#[test]
fn accumulator_pressure_follows_the_polytropic_law() {
    // One litre of gas pre-charged to 6 MPa, compressed without exchange of heat.
    let spec = AccumulatorSpec {
        gas_volume_m3: 0.001,
        precharge_pa: 6.0e6,
        polytropic: 1.4,
    };
    // p = 6 MPa * (0.001 / (0.001 - oil))^1.4:
    //   empty             (1)^1.4   = 1         6 000 000 Pa
    //   a quarter litre   (4/3)^1.4 = 1.49594   8 975 641.163569596 Pa
    //   half a litre      (2)^1.4   = 2.63902  15 834 094.92927473 Pa
    let fills = [
        (0.0, 6.0e6),
        (0.00025, 8975641.163569596),
        (0.0005, 15834094.92927473),
    ];
    for (oil_m3, expected_pa) in fills {
        let state = AccumulatorState { oil_m3 };
        let pressure_pa = accumulator_pressure_pa(&spec, &state);
        assert!(close(pressure_pa, expected_pa));
        // The other way round, to the accuracy of two powers.
        assert!((spec.oil_at_pressure_m3(pressure_pa) - oil_m3).abs() < 1.0e-15);
    }

    // The law by itself: half the volume at constant temperature doubles the pressure.
    assert!(close(
        polytropic_pressure_pa(1.0e5, 0.002, 0.001, 1.0),
        2.0e5
    ));
    assert_eq!(polytropic_pressure_pa(1.0e5, 0.002, 0.0, 1.0), 0.0);
}

#[test]
fn accumulator_takes_no_more_than_its_volume_and_gives_no_more_than_it_holds() {
    let spec = AccumulatorSpec {
        gas_volume_m3: 0.001,
        precharge_pa: 6.0e6,
        polytropic: 1.4,
    };
    // Within its limits it takes what it is given.
    let mut state = AccumulatorState { oil_m3: 0.0002 };
    assert_eq!(
        step_accumulator(&spec, &mut state, 0.0004, 0.5).unwrap(),
        0.0004
    );
    assert!(close(state.oil_m3, 0.0004));

    // It holds 0.00099 m³ at most. From 0.0009 m³, 0.001 m³/s for 0.5 s would bring
    // 0.0005 m³ more: it takes 0.00009 m³, a flow of 0.00018 m³/s.
    let mut state = AccumulatorState { oil_m3: 0.0009 };
    let taken_m3_s = step_accumulator(&spec, &mut state, 0.001, 0.5).unwrap();
    assert!((taken_m3_s - 0.00018).abs() < 1.0e-15);
    assert_eq!(state.oil_m3, spec.oil_capacity_m3());
    assert!(close(spec.oil_capacity_m3(), 0.00099));
    assert_eq!(
        step_accumulator(&spec, &mut state, 0.001, 0.5).unwrap(),
        0.0
    );
    // Full, the gas is at a hundredth of its volume and the pressure is still finite.
    assert!(accumulator_pressure_pa(&spec, &state).is_finite());

    // From 0.0001 m³ it gives 0.0001 m³ when asked for 0.0005 m³: -0.0002 m³/s.
    let mut state = AccumulatorState { oil_m3: 0.0001 };
    let given_m3_s = step_accumulator(&spec, &mut state, -0.001, 0.5).unwrap();
    assert!(close(given_m3_s, -0.0002));
    assert_eq!(state.oil_m3, 0.0);
    assert_eq!(
        step_accumulator(&spec, &mut state, -0.001, 0.5).unwrap(),
        0.0
    );
    assert_eq!(accumulator_pressure_pa(&spec, &state), 6.0e6);
}

#[test]
fn brake_applications_from_one_charge_match_the_closed_form() {
    // 1/1024 m³ of gas pre-charged to 5 MPa and charged with oil to 20 MPa, discharged
    // slowly, so at constant temperature. Each application takes 3/65536 m³ (about
    // 46 cm³), and the brakes want 7.5 MPa or more left after it.
    let gas_volume_m3 = 1.0 / 1024.0;
    let per_application_m3 = 3.0 / 65536.0;
    let (precharge_pa, charged_pa, least_pa) = (5.0e6, 2.0e7, 7.5e6);
    let spec = AccumulatorSpec {
        gas_volume_m3,
        precharge_pa,
        polytropic: 1.0,
    };
    let mut state = AccumulatorState {
        oil_m3: spec.oil_at_pressure_m3(charged_pa),
    };
    // At 20 MPa the gas fills 5/20 of its volume, so the oil fills three quarters.
    assert!(close(state.oil_m3, 0.75 * gas_volume_m3));

    // The gas fills 5/7.5 of its volume at 7.5 MPa. The oil between the two is
    // (2/3 - 1/4) = 5/12 of the gas volume, and (5/12) / (3/64) = 8.9 applications.
    let usable_m3 = gas_volume_m3 * (precharge_pa / least_pa - precharge_pa / charged_pa);
    let expected = (usable_m3 / per_application_m3).floor();
    assert_eq!(expected, 8.0);

    let mut applications = 0.0;
    loop {
        let mut next = state;
        let given_m3_s = step_accumulator(&spec, &mut next, -per_application_m3 / 0.5, 0.5);
        assert_eq!(given_m3_s.unwrap(), -per_application_m3 / 0.5);
        if accumulator_pressure_pa(&spec, &next) < least_pa {
            break;
        }
        state = next;
        applications += 1.0;
    }
    assert_eq!(applications, expected);
    // After the eighth the gas fills 40/64 of its volume: 5 MPa * 64/40 = 8 MPa.
    assert!(close(accumulator_pressure_pa(&spec, &state), 8.0e6));
}

#[test]
fn bad_accumulator_input_is_refused() {
    let spec = AccumulatorSpec {
        gas_volume_m3: 0.001,
        precharge_pa: 6.0e6,
        polytropic: 1.4,
    };
    let mut state = AccumulatorState { oil_m3: 0.0002 };
    let out = step_accumulator(&spec, &mut state, f64::NAN, 0.5);
    assert_eq!(refusal(out), "accumulator.flow_in_m3_s");
    let out = step_accumulator(&spec, &mut state, 0.0001, -0.5);
    assert_eq!(refusal(out), "accumulator.dt_s");
    let squeezed = AccumulatorSpec {
        polytropic: 0.5,
        ..spec
    };
    let out = step_accumulator(&squeezed, &mut state, 0.0001, 0.5);
    assert_eq!(refusal(out), "accumulator.polytropic");
    assert_eq!(accumulator_pressure_pa(&squeezed, &state), 0.0);
    let mut overfull = AccumulatorState { oil_m3: 0.001 };
    let out = step_accumulator(&spec, &mut overfull, 0.0, 0.5);
    assert_eq!(refusal(out), "accumulator.oil_m3");
    // Nothing was taken or given by a refused step, and no time moves no oil.
    assert_eq!(state.oil_m3, 0.0002);
    assert_eq!(
        step_accumulator(&spec, &mut state, 0.0001, 0.0).unwrap(),
        0.0
    );
    assert_eq!(state.oil_m3, 0.0002);
}
