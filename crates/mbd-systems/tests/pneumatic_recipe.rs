//! The recipe of the `pneumatic` module text, run as it stands there: the file that
//! text shows is the file compiled here, so the text and the code cannot part.
//!
//! Every test checks the account of the whole set at every step: the mass `Σ m` and,
//! with one `c_v` for all the gas, the energy `c_v Σ m T`. What the set gained in a
//! step is what crossed its outer boundary in that step, to the share `KEPT` of what it
//! holds.

#![cfg(test)]

include!("../src/pneumatic/recipe.rs");

/// Share of the mass and of the energy of a set within which every step keeps them.
/// One step rounds at about 1e-16.
const KEPT: f64 = 1e-12;

/// A set of `N` volumes joined by `M` orifices.
type Set<const N: usize, const M: usize> = (
    [GasVolumeSpec; N],
    [GasVolumeState; N],
    [(usize, usize, OrificeSpec); M],
);

/// Dry air, described at 300 K.
fn air() -> AmbientGas {
    AmbientGas::earth_air(101_325.0, 300.0).unwrap()
}

/// Mass, kg, and energy over `c_v`, kg·K, of a set.
fn account(states: &[GasVolumeState]) -> (f64, f64) {
    let mass_kg = states.iter().map(|s| s.mass_kg).sum();
    let energy_kg_k = states.iter().map(|s| s.mass_kg * s.temperature_k).sum();
    (mass_kg, energy_kg_k)
}

/// Fails unless the set holds the mass and the energy `expected`, to the share `KEPT`.
fn assert_account(states: &[GasVolumeState], expected: (f64, f64)) {
    let (mass_kg, energy_kg_k) = account(states);
    assert!(
        (mass_kg / expected.0 - 1.0).abs() <= KEPT
            && (energy_kg_k / expected.1 - 1.0).abs() <= KEPT,
        "mass x {}, energy x {}",
        mass_kg / expected.0,
        energy_kg_k / expected.1
    );
}

/// One step of a set that has nothing but the orifices between its volumes; true when
/// a flow was cut short.
fn step_closed<const N: usize, const M: usize>(set: &mut Set<N, M>, dt_s: f64) -> bool {
    let gas = air();
    let mut flows = orifice_flows(&set.0, &set.1, &set.2, &gas).unwrap();
    step_volumes(&set.0, &mut set.1, &mut flows, &gas, dt_s).unwrap()
}

/// One litre at 300 kPa and fifty litres at 10 kPa, both at 300 K, joined by an orifice
/// of 10 cm² that passes eight tenths of the ideal flow.
fn small_into_large() -> Set<2, 1> {
    let r = air().specific_gas_constant_j_kg_k();
    let specs = [
        GasVolumeSpec { volume_m3: 0.001 },
        GasVolumeSpec { volume_m3: 0.05 },
    ];
    let states = [
        GasVolumeState::at_pressure(&specs[0], 3.0e5, 300.0, r).unwrap(),
        GasVolumeState::at_pressure(&specs[1], 1.0e4, 300.0, r).unwrap(),
    ];
    let orifice = OrificeSpec {
        area_m2: 1.0e-3,
        discharge: 0.8,
    };
    (specs, states, [(0, 1, orifice)])
}

#[test]
fn a_volume_asked_for_more_than_it_can_give_is_cut_short_and_the_pair_keeps_its_account() {
    // In a step of 1/30 s the orifice law asks the small volume for 0.56 kg/s, which is
    // 18.7 g; it holds 3.5 g and can give five sevenths of that.
    let gas = air();
    let mut set = small_into_large();
    let start = account(&set.1);
    let held_kg = set.1[0].mass_kg;
    let limit_kg = gas_outflow_limit_kg(&set.1[0], &gas).unwrap();
    let dt_s = 1.0 / 30.0;

    let mut flows = orifice_flows(&set.0, &set.1, &set.2, &gas).unwrap();
    assert_eq!((flows[0].from, flows[0].to), (Some(0), Some(1)));
    assert!(dt_s * flows[0].kg_s > 5.0 * held_kg);
    assert!(limit_kg > 0.71 * held_kg && limit_kg < 0.72 * held_kg);

    // The flow is cut to what the small volume can give, and the caller sees it: in
    // the result and in the flow itself.
    let cut_short = step_volumes(&set.0, &mut set.1, &mut flows, &gas, dt_s).unwrap();
    assert!(cut_short);
    assert!((dt_s * flows[0].kg_s / limit_kg - 1.0).abs() <= KEPT);
    assert_account(&set.1, start);
    // The small volume gave its limit and no more, and what it keeps is at the floor.
    assert!(((held_kg - set.1[0].mass_kg) / limit_kg - 1.0).abs() <= KEPT);
    assert!((set.1[0].temperature_k - mbd_systems::GAS_TEMPERATURE_FLOOR_K).abs() <= 1e-9);

    // The step is far too long for this pair, so it goes on being cut short; the
    // account holds all the same.
    for _ in 0..300 {
        step_closed(&mut set, dt_s);
        assert_account(&set.1, start);
    }
}

/// Forty litres at 500 kPa and 320 K, two litres at 150 kPa and 290 K and thirty litres
/// at 100 kPa and 300 K in a ring: every volume is joined to the two others.
fn ring() -> Set<3, 3> {
    let r = air().specific_gas_constant_j_kg_k();
    let specs = [
        GasVolumeSpec { volume_m3: 0.04 },
        GasVolumeSpec { volume_m3: 0.002 },
        GasVolumeSpec { volume_m3: 0.03 },
    ];
    let states = [
        GasVolumeState::at_pressure(&specs[0], 5.0e5, 320.0, r).unwrap(),
        GasVolumeState::at_pressure(&specs[1], 1.5e5, 290.0, r).unwrap(),
        GasVolumeState::at_pressure(&specs[2], 1.0e5, 300.0, r).unwrap(),
    ];
    let wide = OrificeSpec {
        area_m2: 7.5e-4,
        discharge: 0.8,
    };
    let narrow = OrificeSpec {
        area_m2: 2.0e-5,
        discharge: 0.7,
    };
    let orifices = [(0, 1, narrow), (1, 2, wide), (2, 0, narrow)];
    (specs, states, orifices)
}

#[test]
fn a_ring_of_volumes_keeps_its_account_and_needs_no_order() {
    // The small volume in the middle takes gas from the first and gives gas to the
    // third in the same step, and through the wide orifice it is asked for more than it
    // can give. 600 steps of 1/30 s.
    let mut set = ring();
    let start = account(&set.1);
    let dt_s = 1.0 / 30.0;

    // The same ring with its volumes and its orifices listed the other way round.
    let (specs, states, orifices) = set;
    let mut turned: Set<3, 3> = (
        [specs[2], specs[1], specs[0]],
        [states[2], states[1], states[0]],
        [
            (0, 2, orifices[2].2),
            (0, 1, orifices[1].2),
            (2, 1, orifices[0].2),
        ],
    );

    for step in 0..600 {
        let cut_short = step_closed(&mut set, dt_s);
        let turned_cut = step_closed(&mut turned, dt_s);
        assert_account(&set.1, start);
        assert_account(&turned.1, start);
        assert_eq!(cut_short, turned_cut);
        // The first step, at the least, is cut short.
        assert!(step > 0 || cut_short);
        // No volume gives or takes more than two flows, and a sum of two terms does not
        // depend on their order: the two listings agree to the bit.
        for (state, other) in set.1.iter().zip(turned.1.iter().rev()) {
            assert_eq!(state.mass_kg.to_bits(), other.mass_kg.to_bits());
            assert_eq!(state.temperature_k.to_bits(), other.temperature_k.to_bits());
        }
    }
}

#[test]
fn a_set_with_a_supply_a_regulator_and_a_leak_keeps_its_account() {
    // Half a cubic metre at 150 kPa and 300 K is fed from a supply at 800 kPa and 450 K
    // through a regulator set at 200 kPa, and gives to twenty litres at 120 kPa and
    // 280 K through an orifice; the small volume leaks to the outside at 100 kPa.
    // 2000 steps of 10 ms. In every step the set gains what the supply gave less what
    // the leak took: the mass, and the enthalpy c_p ṁ T, which over c_v is γ ṁ T.
    let gas = air();
    let (r, gamma) = (gas.specific_gas_constant_j_kg_k(), gas.adiabatic_index());
    let specs = [
        GasVolumeSpec { volume_m3: 0.5 },
        GasVolumeSpec { volume_m3: 0.02 },
    ];
    let mut states = [
        GasVolumeState::at_pressure(&specs[0], 1.5e5, 300.0, r).unwrap(),
        GasVolumeState::at_pressure(&specs[1], 1.2e5, 280.0, r).unwrap(),
    ];
    let between = OrificeSpec {
        area_m2: 1.0e-4,
        discharge: 0.8,
    };
    let leak = OrificeSpec {
        area_m2: 2.0e-5,
        discharge: 0.6,
    };
    let regulator = mbd_systems::RegulatorSpec {
        set_pa: 2.0e5,
        full_flow_kg_s: 0.2,
        band_pa: 1.0e4,
    };
    let (supply_pa, supply_k, outside_pa, dt_s) = (8.0e5, 450.0, 1.0e5, 0.01);

    let (mut supplied_kg, mut leaked_kg) = (0.0, 0.0);
    for _ in 0..2000 {
        let before = account(&states);
        let fed_pa = gas_pressure_pa(&specs[0], &states[0], r).unwrap();
        let small_pa = gas_pressure_pa(&specs[1], &states[1], r).unwrap();
        let small_k = states[1].temperature_k;

        let mut flows = orifice_flows(&specs, &states, &[(0, 1, between)], &gas).unwrap();
        flows.push(Flow {
            from: None,
            to: Some(0),
            kg_s: mbd_systems::regulator_flow_kg_s(&regulator, supply_pa, fed_pa).unwrap(),
            temperature_k: supply_k,
        });
        flows.push(Flow {
            from: Some(1),
            to: None,
            kg_s: mbd_systems::orifice_flow_kg_s(&leak, small_pa, small_k, outside_pa, &gas)
                .unwrap(),
            temperature_k: small_k,
        });
        assert!(flows[2].kg_s > 0.0);
        let cut_short = step_volumes(&specs, &mut states, &mut flows, &gas, dt_s).unwrap();
        assert!(!cut_short);

        let (entered_kg, left_kg) = (dt_s * flows[1].kg_s, dt_s * flows[2].kg_s);
        let crossed_kg_k = gamma * (entered_kg * supply_k - left_kg * small_k);
        assert_account(
            &states,
            (before.0 + entered_kg - left_kg, before.1 + crossed_kg_k),
        );
        supplied_kg += entered_kg;
        leaked_kg += left_kg;
    }

    // The regulator filled the large volume into its band and now passes what leaks.
    let fed_pa = gas_pressure_pa(&specs[0], &states[0], r).unwrap();
    assert!(fed_pa > regulator.set_pa - regulator.band_pa && fed_pa < regulator.set_pa);
    assert!(supplied_kg > leaked_kg && leaked_kg > 0.0);
}

#[test]
fn the_same_set_stepped_twice_gives_the_same_bits() {
    let run = || {
        let mut set = ring();
        for _ in 0..200 {
            step_closed(&mut set, 1.0 / 30.0);
        }
        set.1
            .map(|s| [s.mass_kg.to_bits(), s.temperature_k.to_bits()])
    };
    assert_eq!(run(), run());
}
