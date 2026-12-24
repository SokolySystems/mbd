//! The step rule of a regulator's band. The volume of these tests is half a cubic metre
//! fed from a supply at 550 K, with a full flow of 0.2 kg/s and steps of 10 ms.

use super::{air, balanced_step, close};
use crate::pneumatic::{
    GasVolumeSpec, GasVolumeState, OrificeSpec, RegulatorSpec, gas_pressure_pa,
    orifice_flow_between_kg_s, orifice_hunt_pa, regulator_flow_kg_s,
};

const VOLUME: GasVolumeSpec = GasVolumeSpec { volume_m3: 0.5 };
/// Temperature of the gas the regulator passes, K.
const SUPPLY_K: f64 = 550.0;
const FULL_KG_S: f64 = 0.2;
const SET_PA: f64 = 2.0e5;
const DT_S: f64 = 0.01;

/// The band of the rule, Pa: what one step at full flow adds to the pressure,
/// `dt γ R T_u full_flow / V`, with the temperature of the supply.
fn rule_pa() -> f64 {
    let gas = air();
    DT_S * gas.adiabatic_index() * gas.specific_gas_constant_j_kg_k() * SUPPLY_K * FULL_KG_S
        / VOLUME.volume_m3
}

/// The volume, fed by a regulator of band `band_pa` from a supply at `supply_pa`.
struct Fed {
    regulator: RegulatorSpec,
    supply_pa: f64,
    state: GasVolumeState,
}

impl Fed {
    fn new(band_pa: f64, supply_pa: f64, start_pa: f64, start_k: f64) -> Self {
        let r = air().specific_gas_constant_j_kg_k();
        Self {
            regulator: RegulatorSpec {
                set_pa: SET_PA,
                full_flow_kg_s: FULL_KG_S,
                band_pa,
            },
            supply_pa,
            state: GasVolumeState::at_pressure(&VOLUME, start_pa, start_k, r).unwrap(),
        }
    }

    fn pressure_pa(&self) -> f64 {
        let r = air().specific_gas_constant_j_kg_k();
        gas_pressure_pa(&VOLUME, &self.state, r).unwrap()
    }

    /// One step against a draw; returns what the regulator passed, kg/s.
    fn step(&mut self, draw_kg_s: f64) -> f64 {
        let flow =
            regulator_flow_kg_s(&self.regulator, self.supply_pa, self.pressure_pa()).unwrap();
        let inflows = [(flow, SUPPLY_K)];
        let out = balanced_step(
            &VOLUME,
            &mut self.state,
            &inflows,
            draw_kg_s,
            0.0,
            &air(),
            DT_S,
        );
        assert!(!out.outflow_limited && !out.temperature_limited);
        flow
    }
}

#[test]
fn a_regulator_with_the_band_of_the_rule_does_not_overshoot() {
    // The volume is at 250 K, one band below the pressure the regulator fills it to.
    // With the temperature of the supply the rule gives 884 Pa; with that of the volume
    // it would give 402 Pa, and one step would end 482 Pa above the set pressure.
    assert!(close(rule_pa(), 884.2, 1.0e-3));
    // The set pressure itself, and a supply below it that holds the regulator back:
    // the same band and the same rule.
    for (supply_pa, filled_to_pa) in [(8.0e5, SET_PA), (1.9e5, 1.9e5)] {
        for (share, past) in [(0.98, true), (1.0, false), (1.02, false)] {
            let band_pa = share * rule_pa();
            let mut fed = Fed::new(band_pa, supply_pa, filled_to_pa - band_pa, 250.0);
            fed.step(0.0);
            let over_pa = fed.pressure_pa() - filled_to_pa;
            assert_eq!(over_pa > 1.0e-6, past, "share {share}: {over_pa} Pa");
            // One step at full flow adds the figure of the rule.
            assert!(close(band_pa + over_pa, rule_pa(), 1.0e-9));
            for _ in 0..200 {
                fed.step(0.0);
                assert_eq!(fed.pressure_pa() > filled_to_pa + 1.0e-6, past);
            }
        }
    }
}

#[test]
fn a_regulator_against_a_draw_settles_with_more_than_half_the_band_and_not_with_less() {
    // Half the full flow is drawn, so the volume rests half a band below the set
    // pressure, at the temperature of the supply. It begins a millionth of its mass off
    // that rest.
    for (share, settles) in [(1.02, true), (0.98, false)] {
        let band_pa = share * 0.5 * rule_pa();
        let rest_pa = SET_PA - 0.5 * band_pa;
        let mut fed = Fed::new(band_pa, 8.0e5, rest_pa, SUPPLY_K);
        fed.state.mass_kg *= 1.0 + 1.0e-6;
        let (mut lowest_kg_s, mut highest_kg_s) = (f64::INFINITY, f64::NEG_INFINITY);
        for step in 0..6000 {
            let flow = fed.step(0.5 * FULL_KG_S);
            if step >= 5800 {
                lowest_kg_s = lowest_kg_s.min(flow);
                highest_kg_s = highest_kg_s.max(flow);
            }
        }
        if settles {
            assert!(highest_kg_s - lowest_kg_s < 1.0e-9);
            assert!((fed.pressure_pa() - rest_pa).abs() < 1.0e-3);
        } else {
            assert!(highest_kg_s - lowest_kg_s > 0.5 * FULL_KG_S);
        }
    }
}

#[test]
fn a_regulator_that_passes_its_set_pressure_with_nothing_drawn_stays_past_it() {
    // A band under half that of the rule. Nothing passes back through a regulator, so
    // the volume does not come down again.
    let band_pa = 0.4 * rule_pa();
    let mut fed = Fed::new(band_pa, 8.0e5, SET_PA - band_pa, SUPPLY_K);
    assert_eq!(fed.step(0.0), FULL_KG_S);
    let past_pa = fed.pressure_pa();
    assert!(close(past_pa - SET_PA, 0.6 * rule_pa(), 1.0e-9));
    for _ in 0..100 {
        assert_eq!(fed.step(0.0), 0.0);
        assert_eq!(fed.pressure_pa().to_bits(), past_pa.to_bits());
    }
}

#[test]
fn a_regulator_between_two_moving_volumes_settles_with_every_sum_below_one() {
    // A second volume like the first is fed from a source at 800 kPa through an opening
    // and supplies the regulator, which is all that joins the two. Half the full flow
    // is drawn from the fed volume. The opening is sized for a sum just below 1 in the
    // supplying volume, and the band gives the fed one a sum just below 1 too.
    let gas = air();
    let r = gas.specific_gas_constant_j_kg_k();
    let (source_pa, draw_kg_s) = (8.0e5, 0.5 * FULL_KG_S);
    let opening = OrificeSpec {
        area_m2: 2.6e-3,
        discharge: 0.8,
    };
    let regulator = RegulatorSpec {
        set_pa: SET_PA,
        full_flow_kg_s: FULL_KG_S,
        band_pa: 1.02 * rule_pa(),
    };
    let at = |pressure_pa| GasVolumeState::at_pressure(&VOLUME, pressure_pa, SUPPLY_K, r).unwrap();
    let pressure_pa = |state: &GasVolumeState| gas_pressure_pa(&VOLUME, state, r).unwrap();
    let step = |up: &mut GasVolumeState, down: &mut GasVolumeState, dt_s: f64| {
        let (up_pa, up_k, down_pa) = (pressure_pa(up), up.temperature_k, pressure_pa(down));
        let fed = orifice_flow_between_kg_s(&opening, source_pa, SUPPLY_K, up_pa, up_k, &gas);
        let fed = fed.unwrap();
        assert!(fed >= 0.0);
        let passed = regulator_flow_kg_s(&regulator, up_pa, down_pa).unwrap();
        balanced_step(&VOLUME, up, &[(fed, SUPPLY_K)], passed, 0.0, &gas, dt_s);
        balanced_step(&VOLUME, down, &[(passed, up_k)], draw_kg_s, 0.0, &gas, dt_s);
    };

    // The rest, found at a step far inside the rule.
    let (mut up, mut down) = (at(source_pa - 250.0), at(SET_PA - 0.5 * regulator.band_pa));
    for _ in 0..60_000 {
        step(&mut up, &mut down, 1.0e-3);
    }
    let rest = (pressure_pa(&up), pressure_pa(&down));
    let hunt_pa = orifice_hunt_pa(&opening, source_pa, SUPPLY_K, &VOLUME, None, &gas, DT_S);
    let sum = libm::sqrt(hunt_pa.unwrap() / (source_pa - rest.0));
    assert!(sum > 0.95 && sum < 1.0, "sum {sum}");

    up.mass_kg *= 1.0 + 1.0e-4;
    down.mass_kg *= 1.0 - 1.0e-4;
    for _ in 0..6000 {
        step(&mut up, &mut down, DT_S);
    }
    assert!((pressure_pa(&up) - rest.0).abs() < 1.0e-2);
    assert!((pressure_pa(&down) - rest.1).abs() < 1.0e-2);
}
