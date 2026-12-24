//! Gas-charged accumulator: the polytropic law, its limits, how many brake
//! applications one charge gives, and what it shows when it has run empty.

use super::{close, refusal};
use crate::hydraulic::{
    AccumulatorSpec, AccumulatorState, accumulator_gas_pressure_pa, accumulator_pressure_pa,
    polytropic_pressure_pa, step_accumulator,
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
        let gas_pa = accumulator_gas_pressure_pa(&spec, &state);
        assert!(close(gas_pa, expected_pa));
        // The other way round, to the accuracy of two powers.
        assert!((spec.oil_at_pressure_m3(gas_pa) - oil_m3).abs() < 1.0e-15);
        // The oil is at the pressure of the gas, while there is oil.
        let oil_side_pa = accumulator_pressure_pa(&spec, &state);
        assert_eq!(oil_side_pa, if oil_m3 > 0.0 { gas_pa } else { 0.0 });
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
    // Empty, the gas is back at its pre-charge and the oil side has no pressure.
    assert_eq!(accumulator_gas_pressure_pa(&spec, &state), 6.0e6);
    assert_eq!(accumulator_pressure_pa(&spec, &state), 0.0);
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
fn empty_accumulator_shows_no_pressure_on_its_oil_side() {
    // One litre of gas pre-charged to 6 MPa, compressed without exchange of heat.
    let spec = AccumulatorSpec {
        gas_volume_m3: 0.001,
        precharge_pa: 6.0e6,
        polytropic: 1.4,
    };
    // With oil in it the oil side carries the pressure of the gas,
    // 6 MPa * (0.001 / (0.001 - oil))^1.4: a tenth of a litre gives (10/9)^1.4, and
    // one cubic millimetre is 8.4 Pa above the pre-charge. With no oil the gas rests
    // on its stop and the oil side carries nothing.
    let fills = [
        (1.0e-4, 6953632.543404219),
        (1.0e-9, 6000008.400010079),
        (0.0, 0.0),
    ];
    for (oil_m3, expected_pa) in fills {
        let shown_pa = accumulator_pressure_pa(&spec, &AccumulatorState { oil_m3 });
        assert!(
            close(shown_pa, expected_pa),
            "oil side shows {shown_pa} Pa, not {expected_pa} Pa"
        );
    }
    // The gas keeps its pre-charge, which oil has to exceed to enter again.
    let empty = AccumulatorState { oil_m3: 0.0 };
    assert_eq!(accumulator_gas_pressure_pa(&spec, &empty), 6.0e6);
    assert_eq!(spec.oil_at_pressure_m3(6.0e6), 0.0);

    // Oil pumped into the empty accumulator brings the pressure back at once.
    let mut state = empty;
    let taken_m3_s = step_accumulator(&spec, &mut state, 2.0e-4, 0.5).unwrap();
    assert_eq!(taken_m3_s, 2.0e-4);
    assert!(close(
        accumulator_pressure_pa(&spec, &state),
        6953632.543404219
    ));
}

#[test]
fn pressure_and_oil_agree_at_every_fill_from_full_to_empty() {
    let spec = AccumulatorSpec {
        gas_volume_m3: 0.001,
        precharge_pa: 6.0e6,
        polytropic: 1.4,
    };
    // Thirty-three fills, from all the accumulator takes down to none in equal parts.
    let mut above_pa = f64::INFINITY;
    for part in (0..=32).rev() {
        let oil_m3 = spec.oil_capacity_m3() * f64::from(part) / 32.0;
        let state = AccumulatorState { oil_m3 };
        let pressure_pa = accumulator_pressure_pa(&spec, &state);
        // Less oil, less pressure, all the way down.
        assert!(pressure_pa < above_pa);
        above_pa = pressure_pa;
        // The oil that belongs to this pressure is the oil that is there.
        assert!((spec.oil_at_pressure_m3(pressure_pa) - oil_m3).abs() < 1.0e-15);
        // There is pressure where there is oil to draw, and only there.
        assert_eq!(
            pressure_pa > 0.0,
            oil_m3 > 0.0,
            "{pressure_pa} Pa with {oil_m3} m³ of oil"
        );
        if oil_m3 > 0.0 {
            assert!(pressure_pa > spec.precharge_pa);
        }

        // Asked for 0.1 litre more than it holds, it gives what it holds, and then
        // has neither oil nor pressure.
        let mut drawn = state;
        let given_m3_s = step_accumulator(&spec, &mut drawn, -(oil_m3 + 1.0e-4) / 0.5, 0.5);
        assert_eq!(given_m3_s.unwrap(), -oil_m3 / 0.5);
        assert_eq!(drawn.oil_m3, 0.0);
        assert_eq!(accumulator_pressure_pa(&spec, &drawn), 0.0);
    }
}

#[test]
fn brake_supply_that_is_not_recharged_runs_empty_and_shows_it() {
    // 1/1024 m³ of gas pre-charged to 5 MPa, charged with oil to 20 MPa and then left
    // to itself: it holds 48/65536 m³ of oil. Each application takes 5/65536 m³ (about
    // 76 cm³) in half a second, at constant temperature.
    let spec = AccumulatorSpec {
        gas_volume_m3: 1.0 / 1024.0,
        precharge_pa: 5.0e6,
        polytropic: 1.0,
    };
    let mut state = AccumulatorState {
        oil_m3: spec.oil_at_pressure_m3(2.0e7),
    };
    let asked_m3_s = -(5.0 / 65536.0) / 0.5;

    // Nine applications are given in full and leave 3/65536 m³: the gas fills 61/64
    // of its volume, at 5 MPa * 64/61.
    for _ in 0..9 {
        let given_m3_s = step_accumulator(&spec, &mut state, asked_m3_s, 0.5).unwrap();
        assert_eq!(given_m3_s, asked_m3_s);
    }
    assert!(close(state.oil_m3, 3.0 / 65536.0));
    assert!(close(
        accumulator_pressure_pa(&spec, &state),
        5.0e6 * 64.0 / 61.0
    ));

    // The tenth gets the 3/65536 m³ that are left, less than it asked for, and the
    // oil side has no pressure after it.
    let given_m3_s = step_accumulator(&spec, &mut state, asked_m3_s, 0.5).unwrap();
    assert!(close(given_m3_s, -(3.0 / 65536.0) / 0.5));
    assert!(given_m3_s > asked_m3_s);
    assert_eq!(state.oil_m3, 0.0);
    assert_eq!(accumulator_pressure_pa(&spec, &state), 0.0);
    assert_eq!(accumulator_gas_pressure_pa(&spec, &state), 5.0e6);

    // Every later application gets nothing.
    let given_m3_s = step_accumulator(&spec, &mut state, asked_m3_s, 0.5).unwrap();
    assert_eq!(given_m3_s, 0.0);
    assert_eq!(accumulator_pressure_pa(&spec, &state), 0.0);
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
    assert_eq!(accumulator_gas_pressure_pa(&squeezed, &state), 0.0);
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
