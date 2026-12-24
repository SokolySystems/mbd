mod band;
mod flow;
mod hunt;
mod limits;
mod network;
mod settle;

use mbd_core::{AmbientGas, GasComposition, GasSpecies};

use super::{
    GAS_TEMPERATURE_CEILING_K, GAS_TEMPERATURE_FLOOR_K, GasVolumeSpec, GasVolumeState,
    GasVolumeStepOutput, gas_outflow_limit_kg, gas_pressure_pa, step_gas_volume,
};
use crate::error::SystemsError;

/// Share of the mass and of the energy in play within which every step of these tests
/// keeps its account. One step rounds at about 1e-16.
const KEPT: f64 = 1e-12;

/// Dry air, described at 300 K.
fn air() -> AmbientGas {
    AmbientGas::earth_air(101_325.0, 300.0).unwrap()
}

/// Helium, described at 300 K: one atom, so the ratio of specific heats is 5/3 and the
/// gas constant is 8.314 462 618 / 0.004 002 602 = 2077.264 394 J/(kg·K).
fn helium() -> AmbientGas {
    let composition = GasComposition::from_mole_fractions(&[(GasSpecies::He, 1.0)]).unwrap();
    AmbientGas::from_state_and_composition(101_325.0, 300.0, composition).unwrap()
}

/// True when `value` is within the share `tolerance` of `expected`.
fn close(value: f64, expected: f64, tolerance: f64) -> bool {
    (value - expected).abs() <= tolerance * expected.abs()
}

/// Steps a volume and checks the account of the step, which every test that moves gas
/// goes through.
///
/// The mass the gas gained is the mass that entered less the mass the result says left.
/// The energy it gained is the enthalpy `c_p ṁ T` of what entered, less that of what
/// left at the temperature the volume had, plus the heat; it is checked over `c_v`, in
/// kg·K, and not at all when the result says the energy of the step was not kept. Both
/// hold to the share `KEPT` of what the volume held and received.
fn balanced_step(
    spec: &GasVolumeSpec,
    state: &mut GasVolumeState,
    inflows: &[(f64, f64)],
    outflow_kg_s: f64,
    heat_w: f64,
    gas: &AmbientGas,
    dt_s: f64,
) -> GasVolumeStepOutput {
    let before = *state;
    let out = step_gas_volume(spec, state, inflows, outflow_kg_s, heat_w, gas, dt_s).unwrap();
    let gamma = gas.adiabatic_index();
    let heat_kg_k = dt_s * heat_w * (gamma - 1.0) / gas.specific_gas_constant_j_kg_k();
    let entered_kg: f64 = inflows.iter().map(|f| dt_s * f.0).sum();
    let entered_kg_k: f64 = inflows.iter().map(|f| gamma * dt_s * f.0 * f.1).sum();
    let left_kg = dt_s * out.outflow_kg_s;
    let left_kg_k = gamma * left_kg * before.temperature_k;

    let in_play_kg = before.mass_kg + entered_kg;
    let mass_error_kg = state.mass_kg - (in_play_kg - left_kg);
    assert!(
        mass_error_kg.abs() <= KEPT * in_play_kg,
        "mass off by {mass_error_kg} kg of {in_play_kg} kg"
    );
    if !out.temperature_limited {
        let in_play_kg_k = before.mass_kg * before.temperature_k + entered_kg_k + heat_kg_k.abs();
        let held_kg_k = state.mass_kg * state.temperature_k;
        let energy_error_kg_k = held_kg_k
            - (before.mass_kg * before.temperature_k + entered_kg_k - left_kg_k + heat_kg_k);
        assert!(
            energy_error_kg_k.abs() <= KEPT * in_play_kg_k,
            "energy over c_v off by {energy_error_kg_k} kg·K of {in_play_kg_k} kg·K"
        );
    }
    out
}

#[test]
fn pressure_follows_the_gas_law() {
    // p = m R T / V = 3 kg · 287 J/(kg·K) · 300 K / 2 m³ = 129 150 Pa; every figure is a
    // whole number, so the arithmetic is exact.
    let spec = GasVolumeSpec { volume_m3: 2.0 };
    let state = GasVolumeState {
        mass_kg: 3.0,
        temperature_k: 300.0,
    };
    assert_eq!(gas_pressure_pa(&spec, &state, 287.0).unwrap(), 129_150.0);

    // Twice the mass in the same volume: twice the pressure. Twice the volume: half.
    let doubled = GasVolumeState {
        mass_kg: 6.0,
        ..state
    };
    assert_eq!(gas_pressure_pa(&spec, &doubled, 287.0).unwrap(), 258_300.0);
    let wide = GasVolumeSpec { volume_m3: 4.0 };
    assert_eq!(gas_pressure_pa(&wide, &state, 287.0).unwrap(), 64_575.0);

    // An empty volume has no pressure.
    let empty = GasVolumeState {
        mass_kg: 0.0,
        ..state
    };
    assert_eq!(gas_pressure_pa(&spec, &empty, 287.0).unwrap(), 0.0);

    // Filling to a pressure is the same law read the other way: m = p V / (R T) = 3 kg.
    let filled = GasVolumeState::at_pressure(&spec, 129_150.0, 300.0, 287.0).unwrap();
    assert_eq!(filled.mass_kg, 3.0);
    assert_eq!(filled.temperature_k, 300.0);

    // With the gas constant of a real gas the pressure is the density times R T.
    let r = air().specific_gas_constant_j_kg_k();
    let chamber = GasVolumeSpec { volume_m3: 0.75 };
    let held = GasVolumeState {
        mass_kg: 1.2,
        temperature_k: 288.0,
    };
    let pressure_pa = gas_pressure_pa(&chamber, &held, r).unwrap();
    assert!(close(pressure_pa, (1.2 / 0.75) * r * 288.0, 1e-14));
}

#[test]
fn the_most_a_volume_can_give_leaves_the_rest_at_the_floor_temperature() {
    // Helium, γ = 5/3; 4.99 kg at 300 K; the floor is 1 K.
    //   Δm = m (T − T_f) / (γ T − T_f) = 4.99 · 299 / 499 = 2.99 kg
    // The energy, over c_v: 4.99 · 300 = 1497 kg·K held, γ · 2.99 · 300 = 1495 kg·K
    // taken, 2 kg·K left with the 2 kg that stay: 1 K.
    let gas = helium();
    let gamma = gas.adiabatic_index();
    let held = GasVolumeState {
        mass_kg: 4.99,
        temperature_k: 300.0,
    };
    let limit_kg = gas_outflow_limit_kg(&held, &gas).unwrap();
    assert!(close(limit_kg, 2.99, 1e-14));
    let left_kg_k = 4.99 * 300.0 - gamma * limit_kg * 300.0;
    assert!(close(
        left_kg_k / (4.99 - limit_kg),
        GAS_TEMPERATURE_FLOOR_K,
        1e-12
    ));

    // Just under 1/γ of the gas, and in proportion to it.
    assert!(limit_kg < 4.99 / gamma);
    assert!(limit_kg > 0.998 * 4.99 / gamma);
    let twice = GasVolumeState {
        mass_kg: 9.98,
        ..held
    };
    assert!(close(
        gas_outflow_limit_kg(&twice, &gas).unwrap(),
        5.98,
        1e-14
    ));

    // Nothing from an empty volume, and nothing from one at the floor temperature.
    let empty = GasVolumeState {
        mass_kg: 0.0,
        ..held
    };
    assert_eq!(gas_outflow_limit_kg(&empty, &gas).unwrap(), 0.0);
    let coldest = GasVolumeState {
        temperature_k: GAS_TEMPERATURE_FLOOR_K,
        ..held
    };
    assert_eq!(gas_outflow_limit_kg(&coldest, &gas).unwrap(), 0.0);

    // A state that is not one, and a vacuum, are refused.
    for (mass_kg, temperature_k) in [(-1.0, 300.0), (f64::NAN, 300.0), (1.0, 0.5), (1.0, 2.0e4)] {
        let bad = GasVolumeState {
            mass_kg,
            temperature_k,
        };
        assert!(gas_outflow_limit_kg(&bad, &gas).is_err());
    }
    assert!(gas_outflow_limit_kg(&held, &AmbientGas::VACUUM).is_err());
}

#[test]
fn equal_inflow_and_outflow_at_the_same_temperature_keep_the_state_to_the_bit() {
    let spec = GasVolumeSpec { volume_m3: 0.9 };
    let start = GasVolumeState {
        mass_kg: 1.7,
        temperature_k: 293.15,
    };
    let mut state = start;
    for _ in 0..1000 {
        let out = balanced_step(&spec, &mut state, &[(0.3, 293.15)], 0.3, 0.0, &air(), 0.02);
        assert_eq!(out.outflow_kg_s, 0.3);
        assert!(!out.outflow_limited && !out.temperature_limited);
    }
    assert_eq!(state.mass_kg.to_bits(), start.mass_kg.to_bits());
    assert_eq!(state.temperature_k.to_bits(), start.temperature_k.to_bits());
}

#[test]
fn a_step_keeps_mass_and_energy() {
    // Helium: γ = 5/3, c_v = 1.5 R = 3115.896 591 J/(kg·K), c_p = 2.5 R.
    // Start: 2 kg at 310 K. In: 0.4 kg/s at 500 K and 0.1 kg/s at 250 K. Out: 0.3 kg/s.
    // Heat: 1500 W. Step: 0.05 s.
    //   m' = 2 + 0.05 · (0.4 + 0.1 − 0.3) = 2.01 kg
    //   Σ ṁ_i T_i − ṁ_out T = 200 + 25 − 93 = 132 kg·K/s
    //   m' T' = m T + dt (γ · 132 + Q / c_v)
    //         = 620 + 0.05 · (220 + 1500 / 3115.896 591) = 631.024 070 118 442 4 kg·K
    //   T' = 631.024 070 118 442 4 / 2.01 = 313.942 323 442 011 2 K
    let gas = helium();
    let spec = GasVolumeSpec { volume_m3: 1.0 };
    let mut state = GasVolumeState {
        mass_kg: 2.0,
        temperature_k: 310.0,
    };
    let inflows = [(0.4, 500.0), (0.1, 250.0)];
    let out = balanced_step(&spec, &mut state, &inflows, 0.3, 1500.0, &gas, 0.05);
    assert_eq!(out.outflow_kg_s, 0.3);
    assert!(!out.outflow_limited && !out.temperature_limited);
    assert!(close(state.mass_kg, 2.01, 1e-15));
    assert!(close(state.temperature_k, 313.9423234420112, 1e-13));

    // The energy the gas gained is the energy that crossed the boundary:
    // c_v (m' T' − m T) = dt (c_p (Σ ṁ_i T_i − ṁ_out T) + Q).
    let r = gas.specific_gas_constant_j_kg_k();
    let gamma = gas.adiabatic_index();
    let cv = r / (gamma - 1.0);
    let gained_j = cv * (state.mass_kg * state.temperature_k - 2.0 * 310.0);
    let crossed_j = 0.05 * (gamma * cv * 132.0 + 1500.0);
    assert!(close(gained_j, crossed_j, 1e-12));
}

#[test]
fn filling_an_empty_volume_ends_at_gamma_times_the_supply_temperature() {
    // All the energy of the gas in the volume is the enthalpy that came in:
    // c_v m T = c_p m T_s, so T = γ T_s whatever the mass, and it stays there.
    let gas = air();
    let hot_k = gas.adiabatic_index() * 300.0;
    let spec = GasVolumeSpec { volume_m3: 0.5 };
    let mut state = GasVolumeState {
        mass_kg: 0.0,
        temperature_k: 250.0,
    };
    balanced_step(&spec, &mut state, &[(0.1, 300.0)], 0.0, 0.0, &gas, 0.1);
    assert!(close(state.mass_kg, 0.01, 1e-14));
    assert!(close(state.temperature_k, hot_k, 1e-13));
    for _ in 0..50 {
        balanced_step(&spec, &mut state, &[(0.1, 300.0)], 0.0, 0.0, &gas, 0.1);
    }
    assert!(close(state.mass_kg, 0.51, 1e-13));
    assert!(close(state.temperature_k, hot_k, 1e-12));
}

#[test]
fn an_outflow_takes_no_more_than_the_volume_can_give() {
    let gas = air();
    let spec = GasVolumeSpec { volume_m3: 1.0 };
    let start = GasVolumeState {
        mass_kg: 0.25,
        temperature_k: 300.0,
    };
    let limit_kg = gas_outflow_limit_kg(&start, &gas).unwrap();

    // 0.25 kg held and 0.125 kg/s coming in for 0.5 s. Asked for 2 kg/s, the volume
    // gives its limit, five sevenths of what it held and nothing of what comes in, and
    // says so. The rest of its gas and all that came in stay.
    let mut state = start;
    let out = balanced_step(&spec, &mut state, &[(0.125, 320.0)], 2.0, 0.0, &gas, 0.5);
    assert!(close(out.outflow_kg_s, limit_kg / 0.5, 1e-15));
    assert!(out.outflow_limited);
    assert!(close(state.mass_kg, 0.3125 - limit_kg, 1e-14));

    // Asked for exactly its limit, it gives it and nothing was cut short.
    let mut state = start;
    let asked_kg_s = limit_kg / 0.5;
    let out = balanced_step(
        &spec,
        &mut state,
        &[(0.125, 320.0)],
        asked_kg_s,
        0.0,
        &gas,
        0.5,
    );
    assert_eq!(out.outflow_kg_s, asked_kg_s);
    assert!(!out.outflow_limited);
    assert!(close(state.mass_kg, 0.3125 - limit_kg, 1e-14));

    // An empty volume gives nothing, and heat given to no gas is not kept: the result
    // says that the energy of such a step is not.
    let mut state = GasVolumeState {
        mass_kg: 0.0,
        temperature_k: 300.0,
    };
    let out = balanced_step(&spec, &mut state, &[], 1.0, 500.0, &gas, 0.5);
    assert_eq!(out.outflow_kg_s, 0.0);
    assert!(out.outflow_limited && out.temperature_limited);
    let out = balanced_step(&spec, &mut state, &[], 0.0, 500.0, &gas, 0.5);
    assert_eq!(out.outflow_kg_s, 0.0);
    assert!(!out.outflow_limited && out.temperature_limited);
    let out = balanced_step(&spec, &mut state, &[], 0.0, 0.0, &gas, 0.5);
    assert!(!out.outflow_limited && !out.temperature_limited);
    assert_eq!(state.mass_kg, 0.0);
    assert_eq!(state.temperature_k, 300.0);

    // Drawn at a fixed 0.3 kg/s in steps of 0.1 s, 1 kg meets the draw for 32 steps.
    // The 33rd asks for more than the thin, cold gas that is left can give and is cut
    // short; the hundredth of the gas that then stays is at the floor temperature and
    // gives nothing more. The mass is never negative, and what was given and what
    // stays add up to what was held.
    let mut state = GasVolumeState {
        mass_kg: 1.0,
        temperature_k: 300.0,
    };
    let mut given_kg = 0.0;
    for step in 0..40 {
        let out = balanced_step(&spec, &mut state, &[], 0.3, 0.0, &gas, 0.1);
        given_kg += out.outflow_kg_s * 0.1;
        assert!(state.mass_kg >= 0.0);
        assert!(state.temperature_k >= GAS_TEMPERATURE_FLOOR_K);
        assert_eq!(out.outflow_limited, step >= 32);
        assert!(step <= 32 || out.outflow_kg_s == 0.0);
    }
    assert!(state.mass_kg > 0.011 && state.mass_kg < 0.012);
    assert_eq!(state.temperature_k, GAS_TEMPERATURE_FLOOR_K);
    assert!(close(given_kg + state.mass_kg, 1.0, 1e-12));
}

#[test]
fn a_step_too_long_for_its_gas_holds_the_temperature_inside_its_limits() {
    // A milligram of gas and a megawatt for a second: the energy balance would put the
    // temperature far outside anything a gas volume can have.
    let gas = air();
    let spec = GasVolumeSpec { volume_m3: 1.0 };
    let start = GasVolumeState {
        mass_kg: 1.0e-6,
        temperature_k: 300.0,
    };
    let mut heated = start;
    let out = balanced_step(&spec, &mut heated, &[], 0.0, 1.0e6, &gas, 1.0);
    assert!(out.temperature_limited);
    assert_eq!(heated.temperature_k, GAS_TEMPERATURE_CEILING_K);
    assert_eq!(heated.mass_kg, 1.0e-6);

    let mut cooled = start;
    let out = balanced_step(&spec, &mut cooled, &[], 0.0, -1.0e6, &gas, 1.0);
    assert!(out.temperature_limited);
    assert_eq!(cooled.temperature_k, GAS_TEMPERATURE_FLOOR_K);

    // An outflow of nine tenths of the gas in one step is more than the volume can
    // give, a little under 1/γ of its gas: the outflow is cut to that, the result says
    // so, and the energy of the step is kept. What stays is at the floor temperature.
    let mut drained = GasVolumeState {
        mass_kg: 1.0,
        temperature_k: 300.0,
    };
    let limit_kg = gas_outflow_limit_kg(&drained, &gas).unwrap();
    let out = balanced_step(&spec, &mut drained, &[], 0.9, 0.0, &gas, 1.0);
    assert!(out.outflow_limited && !out.temperature_limited);
    assert!(close(out.outflow_kg_s, limit_kg, 1e-15));
    assert!(close(drained.mass_kg, 1.0 - limit_kg, 1e-12));
    assert_eq!(drained.temperature_k, GAS_TEMPERATURE_FLOOR_K);
}

#[test]
fn a_step_of_zero_length_changes_nothing() {
    let spec = GasVolumeSpec { volume_m3: 1.0 };
    let start = GasVolumeState {
        mass_kg: 0.4,
        temperature_k: 280.0,
    };
    let mut state = start;
    let out = balanced_step(&spec, &mut state, &[(0.2, 400.0)], 0.7, 900.0, &air(), 0.0);
    assert_eq!(state, start);
    assert_eq!(out.outflow_kg_s, 0.7);
    assert!(!out.outflow_limited && !out.temperature_limited);
}

#[test]
fn bad_volume_input_is_refused() {
    let gas = air();
    let spec = GasVolumeSpec { volume_m3: 1.0 };
    let good = GasVolumeState {
        mass_kg: 1.0,
        temperature_k: 300.0,
    };
    for volume_m3 in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let bad = GasVolumeSpec { volume_m3 };
        assert!(bad.validate().is_err());
        assert!(gas_pressure_pa(&bad, &good, 287.0).is_err());
        assert!(GasVolumeState::at_pressure(&bad, 1.0e5, 300.0, 287.0).is_err());
    }
    for (mass_kg, temperature_k) in [
        (-1.0, 300.0),
        (f64::NAN, 300.0),
        (1.0, 0.0),
        (1.0, -5.0),
        (1.0, f64::NAN),
        (1.0, 2.0e4),
    ] {
        let bad = GasVolumeState {
            mass_kg,
            temperature_k,
        };
        assert!(bad.validate().is_err());
        assert!(gas_pressure_pa(&spec, &bad, 287.0).is_err());
        let mut state = bad;
        assert!(step_gas_volume(&spec, &mut state, &[], 0.0, 0.0, &gas, 0.1).is_err());
    }
    for gas_constant in [0.0, -287.0, f64::NAN] {
        assert!(gas_pressure_pa(&spec, &good, gas_constant).is_err());
        assert!(GasVolumeState::at_pressure(&spec, 1.0e5, 300.0, gas_constant).is_err());
    }
    assert!(GasVolumeState::at_pressure(&spec, -1.0, 300.0, 287.0).is_err());
    assert!(GasVolumeState::at_pressure(&spec, 1.0e5, 0.0, 287.0).is_err());

    // A refused step names what was wrong and leaves the state as it was.
    let mut state = good;
    let err = step_gas_volume(&spec, &mut state, &[(-0.1, 300.0)], 0.0, 0.0, &gas, 0.1);
    assert!(matches!(
        err,
        Err(SystemsError::InvalidParameter {
            field: "gas_volume.inflow_kg_s",
            ..
        })
    ));
    assert!(step_gas_volume(&spec, &mut state, &[(0.1, 0.0)], 0.0, 0.0, &gas, 0.1).is_err());
    assert!(step_gas_volume(&spec, &mut state, &[(f64::NAN, 300.0)], 0.0, 0.0, &gas, 0.1).is_err());
    assert!(step_gas_volume(&spec, &mut state, &[], -0.1, 0.0, &gas, 0.1).is_err());
    assert!(step_gas_volume(&spec, &mut state, &[], 0.0, f64::NAN, &gas, 0.1).is_err());
    assert!(step_gas_volume(&spec, &mut state, &[], 0.0, 0.0, &gas, -0.1).is_err());
    assert!(step_gas_volume(&spec, &mut state, &[], 0.0, 0.0, &gas, f64::NAN).is_err());
    // A vacuum is not a gas: it has no gas constant.
    let vacuum = AmbientGas::VACUUM;
    assert!(step_gas_volume(&spec, &mut state, &[], 0.0, 0.0, &vacuum, 0.1).is_err());
    assert_eq!(state, good);
}
