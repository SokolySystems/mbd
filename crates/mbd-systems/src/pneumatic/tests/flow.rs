use super::{air, close, helium};
use crate::error::SystemsError;
use crate::pneumatic::{
    OrificeSpec, RegulatorSpec, critical_pressure_ratio, orifice_flow_between_kg_s,
    orifice_flow_kg_s, regulator_flow_kg_s,
};

/// A square centimetre of opening that passes eight tenths of the ideal flow.
const ORIFICE: OrificeSpec = OrificeSpec {
    area_m2: 1.0e-4,
    discharge: 0.8,
};

#[test]
fn choked_flow_matches_the_hand_worked_figure() {
    // Helium, γ = 5/3, R = 2077.264 394 J/(kg·K); 500 kPa and 300 K upstream, 100 kPa
    // downstream. The ratio 0.2 is below the critical ratio (3/4)^2.5 = 0.487 139, so
    // the orifice is choked:
    //   (2/(γ+1))^((γ+1)/(2(γ−1))) = (3/4)^2 = 0.5625
    //   C_d A p_u = 0.8 · 1e-4 · 5e5 = 40 N
    //   √(R T) = √(2077.264 394 · 300) = 789.417 075 m/s
    //   ṁ = 40 · √(5/3) · 0.5625 / 789.417 075 = 0.036 795 980 247 628 53 kg/s
    let gas = helium();
    assert!(close(
        critical_pressure_ratio(&gas).unwrap(),
        0.48713928962874675,
        1e-14
    ));
    let flow = orifice_flow_kg_s(&ORIFICE, 5.0e5, 300.0, 1.0e5, &gas).unwrap();
    assert!(close(flow, 0.03679598024762853, 1e-12));

    // Choked, the flow does not know the downstream pressure.
    let to_vacuum = orifice_flow_kg_s(&ORIFICE, 5.0e5, 300.0, 0.0, &gas).unwrap();
    assert_eq!(to_vacuum.to_bits(), flow.to_bits());
}

#[test]
fn subcritical_flow_matches_the_hand_worked_figure() {
    // The same orifice and gas with 400 kPa downstream: r = 0.8, above the critical
    // ratio, so the flow is subcritical:
    //   r^(2/γ) − r^((γ+1)/γ) = 0.8^1.2 − 0.8^1.6
    //                         = 0.765 081 999 832 − 0.699 751 727 324 = 0.065 330 272 508
    //   2γ/(γ−1) = 5
    //   ṁ = 40 · √(5 · 0.065 330 272 508) / 789.417 075 = 0.028 959 810 286 197 17 kg/s
    let gas = helium();
    let flow = orifice_flow_kg_s(&ORIFICE, 5.0e5, 300.0, 4.0e5, &gas).unwrap();
    assert!(close(flow, 0.028959810286197166, 1e-12));
}

#[test]
fn flow_in_air_follows_the_nozzle_formulas() {
    let gas = air();
    let r = gas.specific_gas_constant_j_kg_k();
    let g = gas.adiabatic_index();
    let (p_up, t_up) = (3.0e5, 450.0);
    let scale = 0.8 * 1.0e-4 * p_up;

    // Choked: ṁ = C_d A p_u √(γ/(R T)) (2/(γ+1))^((γ+1)/(2(γ−1))).
    let choked = scale
        * libm::sqrt(g / (r * t_up))
        * libm::pow(2.0 / (g + 1.0), (g + 1.0) / (2.0 * (g - 1.0)));
    let flow = orifice_flow_kg_s(&ORIFICE, p_up, t_up, 1.0e5, &gas).unwrap();
    assert!(close(flow, choked, 1e-12));

    // Subcritical: ṁ = C_d A p_u √(2γ/((γ−1) R T) (r^(2/γ) − r^((γ+1)/γ))).
    for ratio in [0.6, 0.75, 0.9, 0.99] {
        let bracket = libm::pow(ratio, 2.0 / g) - libm::pow(ratio, (g + 1.0) / g);
        let expected = scale * libm::sqrt(2.0 * g / ((g - 1.0) * r * t_up) * bracket);
        let flow = orifice_flow_kg_s(&ORIFICE, p_up, t_up, ratio * p_up, &gas).unwrap();
        assert!(close(flow, expected, 1e-11));
        assert!(flow > 0.0);
        assert!(flow < choked);
    }

    // The flow goes with the area, the discharge coefficient and the upstream pressure,
    // and against the square root of the upstream temperature.
    let half = OrificeSpec {
        area_m2: 0.5e-4,
        discharge: 0.4,
    };
    let quarter = orifice_flow_kg_s(&half, p_up, t_up, 1.0e5, &gas).unwrap();
    assert!(close(quarter, 0.25 * flow, 1e-14));
    let doubled = orifice_flow_kg_s(&ORIFICE, 2.0 * p_up, t_up, 1.0e5, &gas).unwrap();
    assert!(close(doubled, 2.0 * flow, 1e-14));
    let hot = orifice_flow_kg_s(&ORIFICE, p_up, 4.0 * t_up, 1.0e5, &gas).unwrap();
    assert!(close(hot, 0.5 * flow, 1e-14));
}

#[test]
fn flow_is_continuous_across_the_critical_ratio() {
    let gas = air();
    let critical = critical_pressure_ratio(&gas).unwrap();
    // About 0.528 for air.
    assert!((critical - 0.528).abs() < 0.005);
    let p_up = 5.0e5;
    let choked = orifice_flow_kg_s(&ORIFICE, p_up, 300.0, 1.0e5, &gas).unwrap();

    // Just below the critical ratio the orifice is still choked: the same bits.
    let below =
        orifice_flow_kg_s(&ORIFICE, p_up, 300.0, p_up * critical * (1.0 - 1e-6), &gas).unwrap();
    assert_eq!(below.to_bits(), choked.to_bits());

    // Just above it the subcritical branch gives the same flow. The flow function has
    // its greatest value at the critical ratio, so stepping the ratio up by the share ε
    // lowers the flow only by about 0.6 ε²: 6e-13 for ε = 1e-6 and 6e-7 for ε = 1e-3.
    let above =
        orifice_flow_kg_s(&ORIFICE, p_up, 300.0, p_up * critical * (1.0 + 1e-6), &gas).unwrap();
    assert!(close(above, choked, 1e-10));
    let further =
        orifice_flow_kg_s(&ORIFICE, p_up, 300.0, p_up * critical * (1.0 + 1e-3), &gas).unwrap();
    assert!(further < choked);
    assert!(close(further, choked, 1e-6));
}

#[test]
fn no_pressure_difference_no_flow() {
    let gas = air();
    assert_eq!(
        orifice_flow_kg_s(&ORIFICE, 2.0e5, 300.0, 2.0e5, &gas).unwrap(),
        0.0
    );
    assert_eq!(
        orifice_flow_kg_s(&ORIFICE, 0.0, 300.0, 0.0, &gas).unwrap(),
        0.0
    );
    assert_eq!(
        orifice_flow_between_kg_s(&ORIFICE, 2.0e5, 300.0, 2.0e5, 400.0, &gas).unwrap(),
        0.0
    );

    // A shut valve passes nothing whatever the pressures.
    let shut = OrificeSpec {
        area_m2: 0.0,
        discharge: 0.8,
    };
    assert_eq!(
        orifice_flow_kg_s(&shut, 5.0e5, 300.0, 1.0e5, &gas).unwrap(),
        0.0
    );

    // The flow falls to nothing as the pressures meet.
    let mut last = orifice_flow_kg_s(&ORIFICE, 2.0e5, 300.0, 1.0e5, &gas).unwrap();
    for ratio in [0.9, 0.99, 0.999, 0.9999] {
        let flow = orifice_flow_kg_s(&ORIFICE, 2.0e5, 300.0, ratio * 2.0e5, &gas).unwrap();
        assert!(flow > 0.0);
        assert!(flow < last);
        last = flow;
    }
}

#[test]
fn reverse_flow_is_negative_and_the_helper_takes_the_higher_side_as_the_source() {
    let gas = air();
    let forward = orifice_flow_kg_s(&ORIFICE, 5.0e5, 300.0, 1.0e5, &gas).unwrap();
    assert!(forward > 0.0);

    // Downstream higher: the same flow the other way, with the one temperature given.
    let reverse = orifice_flow_kg_s(&ORIFICE, 1.0e5, 300.0, 5.0e5, &gas).unwrap();
    assert_eq!(reverse, -forward);

    // The helper is told both temperatures and works with that of the higher side:
    // from a to b when a is higher, and back with the temperature of b when b is.
    let a_to_b = orifice_flow_between_kg_s(&ORIFICE, 5.0e5, 400.0, 1.0e5, 250.0, &gas).unwrap();
    let from_hot = orifice_flow_kg_s(&ORIFICE, 5.0e5, 400.0, 1.0e5, &gas).unwrap();
    assert_eq!(a_to_b, from_hot);
    let b_to_a = orifice_flow_between_kg_s(&ORIFICE, 1.0e5, 250.0, 5.0e5, 400.0, &gas).unwrap();
    assert_eq!(b_to_a, -from_hot);

    // Hotter gas is thinner: the flow from the hot side is less by √(300/400).
    assert!(close(from_hot, forward * libm::sqrt(0.75), 1e-14));
}

#[test]
fn regulator_follows_its_proportional_law() {
    // Set at 200 kPa with a band of 10 kPa and a full flow of 0.2 kg/s.
    let spec = RegulatorSpec {
        set_pa: 2.0e5,
        full_flow_kg_s: 0.2,
        band_pa: 1.0e4,
    };
    let supply_pa = 8.0e5;
    // At and above the set pressure: shut.
    assert_eq!(regulator_flow_kg_s(&spec, supply_pa, 2.0e5).unwrap(), 0.0);
    assert_eq!(regulator_flow_kg_s(&spec, supply_pa, 2.5e5).unwrap(), 0.0);
    // A quarter and a half of the band below it: a quarter and a half of the full flow.
    assert_eq!(
        regulator_flow_kg_s(&spec, supply_pa, 1.975e5).unwrap(),
        0.05
    );
    assert_eq!(regulator_flow_kg_s(&spec, supply_pa, 1.95e5).unwrap(), 0.1);
    // One band below it and anywhere further down: the full flow and no more.
    assert_eq!(regulator_flow_kg_s(&spec, supply_pa, 1.9e5).unwrap(), 0.2);
    assert_eq!(regulator_flow_kg_s(&spec, supply_pa, 0.5e5).unwrap(), 0.2);
    assert_eq!(regulator_flow_kg_s(&spec, supply_pa, 0.0).unwrap(), 0.2);

    // With less than one band of pressure across it the supply is what limits: half
    // open at 195 kPa downstream, a quarter of a band across, a quarter of the flow.
    assert_eq!(regulator_flow_kg_s(&spec, 1.975e5, 1.95e5).unwrap(), 0.05);
    // Upstream at or below downstream: nothing, and never a flow backwards.
    assert_eq!(regulator_flow_kg_s(&spec, 1.5e5, 1.5e5).unwrap(), 0.0);
    assert_eq!(regulator_flow_kg_s(&spec, 1.0e5, 1.5e5).unwrap(), 0.0);
    assert_eq!(regulator_flow_kg_s(&spec, 0.0, 1.9e5).unwrap(), 0.0);
}

#[test]
fn bad_flow_input_is_refused() {
    let gas = air();
    for (area_m2, discharge) in [
        (-1.0e-4, 0.8),
        (f64::NAN, 0.8),
        (1.0e-4, 1.5),
        (1.0e-4, -0.1),
    ] {
        let bad = OrificeSpec { area_m2, discharge };
        assert!(bad.validate().is_err());
        assert!(orifice_flow_kg_s(&bad, 5.0e5, 300.0, 1.0e5, &gas).is_err());
    }
    assert!(orifice_flow_kg_s(&ORIFICE, -1.0, 300.0, 1.0e5, &gas).is_err());
    assert!(orifice_flow_kg_s(&ORIFICE, f64::NAN, 300.0, 1.0e5, &gas).is_err());
    assert!(orifice_flow_kg_s(&ORIFICE, 5.0e5, 0.0, 1.0e5, &gas).is_err());
    assert!(orifice_flow_kg_s(&ORIFICE, 5.0e5, f64::INFINITY, 1.0e5, &gas).is_err());
    assert!(orifice_flow_kg_s(&ORIFICE, 5.0e5, 300.0, -1.0, &gas).is_err());
    assert!(orifice_flow_kg_s(&ORIFICE, 5.0e5, 300.0, f64::NAN, &gas).is_err());
    assert!(orifice_flow_between_kg_s(&ORIFICE, 5.0e5, 300.0, 1.0e5, 0.0, &gas).is_err());
    assert!(orifice_flow_between_kg_s(&ORIFICE, 5.0e5, -3.0, 1.0e5, 300.0, &gas).is_err());
    assert!(orifice_flow_between_kg_s(&ORIFICE, f64::NAN, 300.0, 1.0e5, 300.0, &gas).is_err());
    assert!(orifice_flow_between_kg_s(&ORIFICE, 5.0e5, 300.0, f64::NAN, 300.0, &gas).is_err());

    // A vacuum is not a gas.
    let vacuum = mbd_core::AmbientGas::VACUUM;
    let err = orifice_flow_kg_s(&ORIFICE, 5.0e5, 300.0, 1.0e5, &vacuum);
    assert!(matches!(
        err,
        Err(SystemsError::InvalidParameter {
            field: "pneumatic.gas_constant_j_kg_k",
            ..
        })
    ));
    assert!(critical_pressure_ratio(&vacuum).is_err());

    let good = RegulatorSpec {
        set_pa: 2.0e5,
        full_flow_kg_s: 0.2,
        band_pa: 1.0e4,
    };
    for bad in [
        RegulatorSpec {
            set_pa: 0.0,
            ..good
        },
        RegulatorSpec {
            set_pa: f64::NAN,
            ..good
        },
        RegulatorSpec {
            full_flow_kg_s: -0.2,
            ..good
        },
        RegulatorSpec {
            band_pa: 0.0,
            ..good
        },
        RegulatorSpec {
            band_pa: f64::INFINITY,
            ..good
        },
    ] {
        assert!(bad.validate().is_err());
        assert!(regulator_flow_kg_s(&bad, 8.0e5, 1.9e5).is_err());
    }
    assert!(regulator_flow_kg_s(&good, -1.0, 1.9e5).is_err());
    assert!(regulator_flow_kg_s(&good, f64::NAN, 1.9e5).is_err());
    assert!(regulator_flow_kg_s(&good, 8.0e5, -1.0).is_err());
    assert!(regulator_flow_kg_s(&good, 8.0e5, f64::NAN).is_err());
}
