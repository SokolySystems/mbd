use mbd_core::AmbientGas;

use super::{air, balanced_step, close};
use crate::error::SystemsError;
use crate::pneumatic::{
    GasVolumeSpec, GasVolumeState, OrificeSpec, gas_pressure_pa, orifice_flow_between_kg_s,
    orifice_hunt_pa,
};

/// Pressure of the source, Pa.
pub(super) const SOURCE_PA: f64 = 3.0e5;
/// Temperature of the source, K.
pub(super) const SOURCE_K: f64 = 450.0;
/// An opening of 5 cm² that passes eight tenths of the ideal flow.
pub(super) const VALVE: OrificeSpec = OrificeSpec {
    area_m2: 5.0e-4,
    discharge: 0.8,
};
/// Twenty litres of duct.
pub(super) const DUCT: GasVolumeSpec = GasVolumeSpec { volume_m3: 0.02 };
/// Steps at the end of a run that `Seen` tells of.
pub(super) const WATCHED: u32 = 200;

/// What the duct did over the last `WATCHED` steps of a run.
pub(super) struct Seen {
    /// Lowest and highest pressure of the duct, Pa.
    pub(super) pressure_pa: (f64, f64),
    /// Times the flow through the valve turned round from one step to the next.
    pub(super) turns: u32,
    /// Greatest share of the gas of the duct that passed the valve in one step.
    pub(super) share: f64,
}

/// The duct, joined to the source by the valve. It can give a steady draw and, when
/// `drain` is given, has a second orifice to a side held at the pressure named there.
pub(super) struct Duct {
    pub(super) state: GasVolumeState,
    pub(super) draw_kg_s: f64,
    pub(super) drain: Option<(OrificeSpec, f64)>,
    pub(super) gas: AmbientGas,
}

impl Duct {
    /// The duct at `pressure_pa` and the temperature of the source.
    pub(super) fn at(pressure_pa: f64) -> Self {
        let gas = air();
        let r = gas.specific_gas_constant_j_kg_k();
        let state = GasVolumeState::at_pressure(&DUCT, pressure_pa, SOURCE_K, r).unwrap();
        Self {
            state,
            draw_kg_s: 0.0,
            drain: None,
            gas,
        }
    }

    pub(super) fn pressure_pa(&self) -> f64 {
        let r = self.gas.specific_gas_constant_j_kg_k();
        gas_pressure_pa(&DUCT, &self.state, r).unwrap()
    }

    /// One step of `dt_s`; returns the flow through the valve, positive into the duct.
    pub(super) fn step(&mut self, dt_s: f64) -> f64 {
        let (own_pa, own_k) = (self.pressure_pa(), self.state.temperature_k);
        let fed = orifice_flow_between_kg_s(&VALVE, SOURCE_PA, SOURCE_K, own_pa, own_k, &self.gas)
            .unwrap();
        // What the held side of the drain gives back comes at the source temperature.
        let drained = self.drain.map_or(0.0, |(orifice, held_pa)| {
            orifice_flow_between_kg_s(&orifice, own_pa, own_k, held_pa, SOURCE_K, &self.gas)
                .unwrap()
        });
        let inflows = [(fed.max(0.0), SOURCE_K), ((-drained).max(0.0), SOURCE_K)];
        let outflow_kg_s = self.draw_kg_s + (-fed).max(0.0) + drained.max(0.0);
        let out = balanced_step(
            &DUCT,
            &mut self.state,
            &inflows,
            outflow_kg_s,
            0.0,
            &self.gas,
            dt_s,
        );
        assert!(!out.outflow_limited && !out.temperature_limited);
        fed
    }

    /// Runs `steps` steps of `dt_s` and tells what the last `WATCHED` of them did.
    pub(super) fn run(&mut self, dt_s: f64, steps: u32) -> Seen {
        let mut seen = Seen {
            pressure_pa: (f64::INFINITY, f64::NEG_INFINITY),
            turns: 0,
            share: 0.0,
        };
        let mut last_fed = 0.0;
        for step in 0..steps {
            let held_kg = self.state.mass_kg;
            let fed = self.step(dt_s);
            if step + WATCHED >= steps {
                let pressure_pa = self.pressure_pa();
                seen.pressure_pa.0 = seen.pressure_pa.0.min(pressure_pa);
                seen.pressure_pa.1 = seen.pressure_pa.1.max(pressure_pa);
                seen.turns += u32::from(fed * last_fed < 0.0);
                seen.share = seen.share.max(fed.abs() * dt_s / held_kg);
            }
            last_fed = fed;
        }
        seen
    }
}

/// The hunt of the valve between the source and the duct at a step of `dt_s`, Pa.
pub(super) fn valve_hunt_pa(dt_s: f64) -> f64 {
    orifice_hunt_pa(&VALVE, SOURCE_PA, SOURCE_K, &DUCT, None, &air(), dt_s).unwrap()
}

#[test]
fn a_duct_on_a_steady_source_hunts_by_the_figure_though_little_gas_moves() {
    // Twenty litres at 290 kPa and 450 K are joined to a source at 300 kPa and 450 K
    // and nothing is drawn: the duct fills and should come to rest at 300 kPa. Stepped
    // at 1/60 s for 60 s it does not. The figure is
    // (γ² / 2) p R T (C_d A dt / V)² = 0.98 · 3e5 · 287 · 450 · (4e-4 / 60 / 0.02)²
    // = 4.22 kPa.
    let gamma = air().adiabatic_index();
    let dt_s = 1.0 / 60.0;
    let hunt_pa = valve_hunt_pa(dt_s);
    assert!(close(hunt_pa, 4220.0, 1.0e-3));

    let mut duct = Duct::at(2.9e5);
    let seen = duct.run(dt_s, 3600);
    // The flow turns round in every step, for good.
    assert_eq!(seen.turns, WATCHED);
    // The pressure swings by the figure to either side of the source. The figure is
    // right to about its own share of the pressure; twice that is allowed here.
    let allowed = 2.0 * hunt_pa / SOURCE_PA;
    assert!(close(SOURCE_PA - seen.pressure_pa.0, hunt_pa, allowed));
    assert!(close(seen.pressure_pa.1 - SOURCE_PA, hunt_pa, allowed));
    // And the gas that goes to and fro is 2 % of what the duct holds: a small share of
    // gas moved per step does not show that a step is short enough.
    assert!(close(
        seen.share,
        2.0 / gamma * hunt_pa / SOURCE_PA,
        allowed
    ));
    assert!(seen.share > 0.019 && seen.share < 0.021);

    // The hunt goes with the square of the step: a quarter at half the step, four
    // times at twice the step.
    for (dt_s, steps, times) in [(1.0 / 120.0, 7200, 0.25), (1.0 / 30.0, 1800, 4.0)] {
        let hunt_here_pa = valve_hunt_pa(dt_s);
        assert!(close(hunt_here_pa, times * hunt_pa, 1.0e-12));
        let seen = Duct::at(2.9e5).run(dt_s, steps);
        let allowed = 2.0 * hunt_here_pa / SOURCE_PA;
        assert_eq!(seen.turns, WATCHED);
        assert!(close(SOURCE_PA - seen.pressure_pa.0, hunt_here_pa, allowed));
        assert!(close(seen.pressure_pa.1 - SOURCE_PA, hunt_here_pa, allowed));
    }
}

#[test]
fn the_hunt_is_inside_a_pressure_just_below_the_step_the_figure_gives_and_outside_just_above() {
    // The step that keeps the hunt of the duct at 300 Pa is dt √(300 Pa / hunt) for any
    // step dt: 4.44 ms. Two hundredths below it the duct stays within 300 Pa of the
    // source, two hundredths above it does not.
    let within_pa = 300.0;
    let dt_s = (1.0 / 60.0) * (within_pa / valve_hunt_pa(1.0 / 60.0)).sqrt();
    assert!(close(dt_s, 4.443e-3, 1.0e-3));
    assert!(close(valve_hunt_pa(dt_s), within_pa, 1.0e-12));

    let inside = Duct::at(2.9e5).run(0.98 * dt_s, 6000);
    assert_eq!(inside.turns, WATCHED);
    assert!(SOURCE_PA - inside.pressure_pa.0 < within_pa);
    assert!(inside.pressure_pa.1 - SOURCE_PA < within_pa);
    assert!(valve_hunt_pa(0.98 * dt_s) < within_pa);

    let outside = Duct::at(2.9e5).run(1.02 * dt_s, 6000);
    assert_eq!(outside.turns, WATCHED);
    assert!(SOURCE_PA - outside.pressure_pa.0 > within_pa);
    assert!(outside.pressure_pa.1 - SOURCE_PA > within_pa);
    assert!(valve_hunt_pa(1.02 * dt_s) > within_pa);
}

#[test]
fn two_volumes_joined_by_an_orifice_hunt_by_the_figure_for_the_pair() {
    // Thirty litres at 205 kPa and sixty litres at 195 kPa, both at 300 K, joined by an
    // orifice of 1 cm² and left alone for 40 s in steps of 10 ms. Both pressures move,
    // so the figure is worked out with both volumes: 27 Pa, nine times that of the
    // large volume alone.
    let gas = air();
    let r = gas.specific_gas_constant_j_kg_k();
    let (spec_a, spec_b) = (
        GasVolumeSpec { volume_m3: 0.03 },
        GasVolumeSpec { volume_m3: 0.06 },
    );
    let orifice = OrificeSpec {
        area_m2: 1.0e-4,
        discharge: 0.8,
    };
    let dt_s = 0.01;
    let mut a = GasVolumeState::at_pressure(&spec_a, 2.05e5, 300.0, r).unwrap();
    let mut b = GasVolumeState::at_pressure(&spec_b, 1.95e5, 300.0, r).unwrap();

    let (mut lowest_pa, mut highest_pa) = (f64::INFINITY, f64::NEG_INFINITY);
    for step in 0..4000 {
        let a_pa = gas_pressure_pa(&spec_a, &a, r).unwrap();
        let b_pa = gas_pressure_pa(&spec_b, &b, r).unwrap();
        let (a_k, b_k) = (a.temperature_k, b.temperature_k);
        let flow = orifice_flow_between_kg_s(&orifice, a_pa, a_k, b_pa, b_k, &gas).unwrap();
        let (to_b, to_a) = (flow.max(0.0), (-flow).max(0.0));
        balanced_step(&spec_a, &mut a, &[(to_a, b_k)], to_b, 0.0, &gas, dt_s);
        balanced_step(&spec_b, &mut b, &[(to_b, a_k)], to_a, 0.0, &gas, dt_s);
        if step + WATCHED >= 4000 {
            let difference_pa =
                gas_pressure_pa(&spec_a, &a, r).unwrap() - gas_pressure_pa(&spec_b, &b, r).unwrap();
            lowest_pa = lowest_pa.min(difference_pa);
            highest_pa = highest_pa.max(difference_pa);
        }
    }

    // The two volumes end at different temperatures, and the hunt goes with the
    // temperature of the gas that moves: the swing lies between the two figures.
    let met_pa = gas_pressure_pa(&spec_a, &a, r).unwrap();
    let hunt_pa = |temperature_k: f64, other: Option<&GasVolumeSpec>| {
        orifice_hunt_pa(&orifice, met_pa, temperature_k, &spec_b, other, &gas, dt_s).unwrap()
    };
    let cooler_k = a.temperature_k.min(b.temperature_k);
    let hotter_k = a.temperature_k.max(b.temperature_k);
    let (cooler_pa, hotter_pa) = (
        hunt_pa(cooler_k, Some(&spec_a)),
        hunt_pa(hotter_k, Some(&spec_a)),
    );
    assert!(cooler_pa > 26.0 && hotter_pa < 28.0);
    for swing_pa in [-lowest_pa, highest_pa] {
        assert!(swing_pa > 0.999 * cooler_pa && swing_pa < 1.001 * hotter_pa);
    }
    // 1 / 0.03 + 1 / 0.06 is three times 1 / 0.06.
    assert!(close(hotter_pa, 9.0 * hunt_pa(hotter_k, None), 1.0e-12));
}

#[test]
fn the_hunt_figure_follows_its_law_and_refuses_what_is_outside_it() {
    let gas = air();
    let (r, gamma) = (gas.specific_gas_constant_j_kg_k(), gas.adiabatic_index());
    let hunt_pa = |orifice: &OrificeSpec, pressure_pa: f64, temperature_k: f64, dt_s: f64| {
        orifice_hunt_pa(orifice, pressure_pa, temperature_k, &DUCT, None, &gas, dt_s)
    };
    // (γ² / 2) p R T (C_d A dt / V)², written out.
    let swept = 0.8 * 5.0e-4 * 0.01 / 0.02;
    let by_hand_pa = 0.5 * gamma * gamma * 2.0e5 * r * 300.0 * swept * swept;
    let base_pa = hunt_pa(&VALVE, 2.0e5, 300.0, 0.01).unwrap();
    assert!(close(base_pa, by_hand_pa, 1.0e-12));
    // In proportion to the pressure and to the temperature, and to the square of the
    // area and of the step.
    assert!(close(
        hunt_pa(&VALVE, 4.0e5, 300.0, 0.01).unwrap(),
        2.0 * base_pa,
        1.0e-12
    ));
    assert!(close(
        hunt_pa(&VALVE, 2.0e5, 600.0, 0.01).unwrap(),
        2.0 * base_pa,
        1.0e-12
    ));
    assert!(close(
        hunt_pa(&VALVE, 2.0e5, 300.0, 0.03).unwrap(),
        9.0 * base_pa,
        1.0e-12
    ));
    let wide = OrificeSpec {
        area_m2: 2.0 * VALVE.area_m2,
        ..VALVE
    };
    assert!(close(
        hunt_pa(&wide, 2.0e5, 300.0, 0.01).unwrap(),
        4.0 * base_pa,
        1.0e-12
    ));
    // A second volume of the same size doubles 1 / V_a + 1 / V_b.
    let pair_pa = orifice_hunt_pa(&VALVE, 2.0e5, 300.0, &DUCT, Some(&DUCT), &gas, 0.01).unwrap();
    assert!(close(pair_pa, 4.0 * base_pa, 1.0e-12));
    // No step, no opening or no gas: no hunt.
    let shut = OrificeSpec {
        area_m2: 0.0,
        ..VALVE
    };
    assert_eq!(hunt_pa(&VALVE, 2.0e5, 300.0, 0.0).unwrap(), 0.0);
    assert_eq!(hunt_pa(&shut, 2.0e5, 300.0, 0.01).unwrap(), 0.0);
    assert_eq!(hunt_pa(&VALVE, 0.0, 300.0, 0.01).unwrap(), 0.0);

    let refused = |result: Result<f64, SystemsError>, expected: &str| match result {
        Err(SystemsError::InvalidParameter { field, .. }) => assert_eq!(field, expected),
        other => panic!("{other:?}"),
    };
    refused(hunt_pa(&VALVE, -1.0, 300.0, 0.01), "orifice.pressure_pa");
    refused(
        hunt_pa(&VALVE, f64::NAN, 300.0, 0.01),
        "orifice.pressure_pa",
    );
    refused(hunt_pa(&VALVE, 2.0e5, 0.0, 0.01), "orifice.temperature_k");
    refused(hunt_pa(&VALVE, 2.0e5, 300.0, -0.01), "orifice.dt_s");
    refused(hunt_pa(&VALVE, 2.0e5, 300.0, f64::INFINITY), "orifice.dt_s");
    let none = GasVolumeSpec { volume_m3: 0.0 };
    refused(
        orifice_hunt_pa(&VALVE, 2.0e5, 300.0, &none, None, &gas, 0.01),
        "gas_volume.volume_m3",
    );
    refused(
        orifice_hunt_pa(&VALVE, 2.0e5, 300.0, &DUCT, Some(&none), &gas, 0.01),
        "gas_volume.volume_m3",
    );
    // A figure too large for a number is refused too.
    refused(
        hunt_pa(&VALVE, 1.0e300, 1.0e300, 1.0e300),
        "orifice.hunt_pa",
    );
}

#[test]
fn two_openings_between_the_same_sides_hunt_as_one_of_their_summed_area() {
    // A second valve like the first, to a side held at the pressure of the source: the
    // duct hunts four times as far as with one.
    let dt_s = 1.0 / 240.0;
    let hunt_pa = 4.0 * valve_hunt_pa(dt_s);
    let mut duct = Duct::at(2.9e5);
    duct.drain = Some((VALVE, SOURCE_PA));
    let seen = duct.run(dt_s, 7200);
    let allowed = 2.0 * hunt_pa / SOURCE_PA;
    assert!(close(SOURCE_PA - seen.pressure_pa.0, hunt_pa, allowed));
    assert!(close(seen.pressure_pa.1 - SOURCE_PA, hunt_pa, allowed));
}
