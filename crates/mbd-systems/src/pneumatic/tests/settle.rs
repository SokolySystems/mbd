use super::hunt::{DUCT, Duct, SOURCE_K, SOURCE_PA, VALVE, WATCHED, valve_hunt_pa};
use super::{air, balanced_step, close};
use crate::pneumatic::{
    GasVolumeSpec, GasVolumeState, OrificeSpec, gas_pressure_pa, orifice_flow_between_kg_s,
    orifice_hunt_pa,
};

/// The flow the valve passes with 300 Pa across it by `C_d A √(2 ρ Δ)`, kg/s: 15 g/s.
fn through_kg_s() -> f64 {
    let density_kg_m3 = SOURCE_PA / (air().specific_gas_constant_j_kg_k() * SOURCE_K);
    VALVE.discharge * VALVE.area_m2 * (2.0 * density_kg_m3 * 300.0).sqrt()
}

/// The duct at rest with what it gives away: stepped far inside the rule until its
/// pressure no longer moves.
fn at_rest(draw_kg_s: f64, drain: Option<(OrificeSpec, f64)>) -> Duct {
    let mut duct = Duct::at(SOURCE_PA - 1000.0);
    duct.draw_kg_s = draw_kg_s;
    duct.drain = drain;
    let seen = duct.run(1.0e-3, 60_000);
    assert!(seen.pressure_pa.1 - seen.pressure_pa.0 < 1.0e-6);
    duct
}

/// The sum `S` of the rule for the duct as it stands, at a step of `dt_s`: `√(hunt / Δ)`
/// for the valve and the same for the drain, each with its own gas and its own
/// difference.
fn sum(duct: &Duct, dt_s: f64) -> f64 {
    let (own_pa, own_k) = (duct.pressure_pa(), duct.state.temperature_k);
    let mut sum = (valve_hunt_pa(dt_s) / (SOURCE_PA - own_pa)).sqrt();
    if let Some((orifice, held_pa)) = duct.drain {
        let hunt_pa =
            orifice_hunt_pa(&orifice, own_pa, own_k, &DUCT, None, &duct.gas, dt_s).unwrap();
        sum += (hunt_pa / (own_pa - held_pa)).sqrt();
    }
    sum
}

/// The step at which the sum of the rule is `wanted` for the duct as it stands, s. The
/// sum goes with the step.
fn step_for(duct: &Duct, wanted: f64) -> f64 {
    1.0e-3 * wanted / sum(duct, 1.0e-3)
}

/// Takes the duct a millionth of its pressure off its rest, runs it for `steps` steps
/// at the step that makes the sum of the rule `wanted`, and tells what it saw.
fn disturbed(rest: &Duct, wanted: f64, steps: u32) -> super::hunt::Seen {
    let mut duct = Duct {
        state: rest.state,
        draw_kg_s: rest.draw_kg_s,
        drain: rest.drain,
        gas: rest.gas,
    };
    let dt_s = step_for(rest, wanted);
    duct.state.mass_kg *= 1.0 + 1.0e-6;
    duct.run(dt_s, steps)
}

#[test]
fn one_step_multiplies_a_small_departure_by_one_less_the_sum() {
    // The duct gives 15 g/s to a steady draw and takes it from the source with 300 Pa
    // across the valve. Moved 0.3 Pa off that rest and stepped once, it is left
    // (1 − S) times as far off: on the same side below S = 1, on the other side above,
    // and further off than it was above S = 2.
    let rest = at_rest(through_kg_s(), None);
    let rest_pa = rest.pressure_pa();
    let across_pa = SOURCE_PA - rest_pa;
    assert!(close(across_pa, 300.0, 2.0e-3));
    // The sum is for a difference that is small against the pressure, and is right to
    // about that share of itself: a thousandth here. Twice that is allowed.
    let allowed = 2.0 * across_pa / SOURCE_PA;
    for wanted in [0.5, 0.98, 1.02, 1.5, 1.98, 2.02] {
        let seen = disturbed(&rest, wanted, 1);
        let factor = (seen.pressure_pa.0 - rest_pa) / (1.0e-6 * rest_pa);
        assert!(
            (factor - (1.0 - wanted)).abs() < allowed * wanted,
            "sum {wanted}: factor {factor}"
        );
        assert_eq!(factor > 0.0, wanted < 1.0);
        assert_eq!(factor.abs() < 1.0, wanted < 2.0);
    }
}

#[test]
fn a_duct_that_passes_a_flow_settles_just_inside_a_sum_of_two_and_hunts_just_outside() {
    // The same duct and draw. With the sum two hundredths below 2 the departure dies
    // away and the duct is back at its rest; two hundredths above 2 it grows until the
    // valve passes gas both ways, although the duct has 15 g/s to pass.
    let rest = at_rest(through_kg_s(), None);
    let rest_pa = rest.pressure_pa();
    let across_pa = SOURCE_PA - rest_pa;
    // For one orifice a sum of 2 is a hunt of four times the difference across it.
    let dt_s = step_for(&rest, 2.0);
    assert!(close(valve_hunt_pa(dt_s), 4.0 * across_pa, 1.0e-12));
    assert!(close(dt_s, 8.89e-3, 1.0e-3));

    let inside = disturbed(&rest, 1.96, 6000);
    assert_eq!(inside.turns, 0);
    assert!((inside.pressure_pa.0 - rest_pa).abs() < 1.0e-6);
    assert!((inside.pressure_pa.1 - rest_pa).abs() < 1.0e-6);

    let outside = disturbed(&rest, 2.04, 6000);
    assert_eq!(outside.turns, WATCHED);
    assert!(outside.pressure_pa.1 > SOURCE_PA);
    assert!(outside.pressure_pa.1 - outside.pressure_pa.0 > 4.0 * across_pa);
}

#[test]
fn the_orifices_of_one_volume_add_up_in_the_sum() {
    // The duct between the source at 300 kPa and a side held at 298 kPa, joined to
    // each by the same opening and with no draw: it rests near 299 kPa with 27 g/s
    // passing. Each orifice alone gives a term near 1 at the step where the two give
    // 2, so either alone would be far inside the rule there; together they are at it.
    let rest = at_rest(0.0, Some((VALVE, 2.98e5)));
    let rest_pa = rest.pressure_pa();
    assert!(close(rest_pa, 2.99e5, 1.0e-4));
    let dt_s = step_for(&rest, 2.0);
    let of_the_valve = (valve_hunt_pa(dt_s) / (SOURCE_PA - rest_pa)).sqrt();
    assert!(of_the_valve > 0.99 && of_the_valve < 1.01);
    assert!(close(sum(&rest, dt_s), 2.0, 1.0e-12));

    let inside = disturbed(&rest, 1.96, 6000);
    assert_eq!(inside.turns, 0);
    assert!((inside.pressure_pa.0 - rest_pa).abs() < 1.0e-6);
    assert!((inside.pressure_pa.1 - rest_pa).abs() < 1.0e-6);

    let outside = disturbed(&rest, 2.04, 6000);
    assert_eq!(outside.turns, WATCHED);
    assert!(outside.pressure_pa.1 > SOURCE_PA && outside.pressure_pa.0 < 2.98e5);
}

/// Two ducts of twenty litres joined by the valve. 15 g/s enter the first at the
/// source temperature and 15 g/s are drawn from the second, so the valve has 15 g/s to
/// pass, which takes 300 Pa. Returns the lowest and the highest difference between
/// their pressures over the last `WATCHED` of 12 000 steps of `dt_s`.
fn pair_passing_a_flow(dt_s: f64) -> (f64, f64) {
    let gas = air();
    let r = gas.specific_gas_constant_j_kg_k();
    let through = through_kg_s();
    let mut a = GasVolumeState::at_pressure(&DUCT, SOURCE_PA + 450.0, SOURCE_K, r).unwrap();
    let mut b = GasVolumeState::at_pressure(&DUCT, SOURCE_PA, SOURCE_K, r).unwrap();
    let (mut lowest_pa, mut highest_pa) = (f64::INFINITY, f64::NEG_INFINITY);
    for step in 0..12_000 {
        let a_pa = gas_pressure_pa(&DUCT, &a, r).unwrap();
        let b_pa = gas_pressure_pa(&DUCT, &b, r).unwrap();
        let (a_k, b_k) = (a.temperature_k, b.temperature_k);
        let flow = orifice_flow_between_kg_s(&VALVE, a_pa, a_k, b_pa, b_k, &gas).unwrap();
        let (to_b, to_a) = (flow.max(0.0), (-flow).max(0.0));
        let into_a = [(through, SOURCE_K), (to_a, b_k)];
        balanced_step(&DUCT, &mut a, &into_a, to_b, 0.0, &gas, dt_s);
        balanced_step(
            &DUCT,
            &mut b,
            &[(to_b, a_k)],
            through + to_a,
            0.0,
            &gas,
            dt_s,
        );
        if step + WATCHED >= 12_000 {
            let difference_pa =
                gas_pressure_pa(&DUCT, &a, r).unwrap() - gas_pressure_pa(&DUCT, &b, r).unwrap();
            lowest_pa = lowest_pa.min(difference_pa);
            highest_pa = highest_pa.max(difference_pa);
        }
    }
    (lowest_pa, highest_pa)
}

#[test]
fn two_volumes_that_both_move_settle_just_inside_a_sum_of_one_and_hunt_just_outside() {
    // Neither side of the valve is held here, and a sum below 2 for each duct is not
    // enough: the two are equal, a departure of the one is the opposite departure of
    // the other, and the valve answers it twice over. The step at which the sum of
    // each duct is 1 is the one at which the hunt of the valve, for one duct alone, is
    // the 300 Pa across it: 4.44 ms.
    let dt_s = 1.0e-3 * (300.0 / valve_hunt_pa(1.0e-3)).sqrt();
    assert!(close(dt_s, 4.443e-3, 1.0e-3));

    let (lowest_pa, highest_pa) = pair_passing_a_flow(0.98 * dt_s);
    assert!(close(lowest_pa, 300.0, 2.0e-3));
    assert!(highest_pa - lowest_pa < 1.0e-6);

    let (lowest_pa, highest_pa) = pair_passing_a_flow(1.02 * dt_s);
    assert!(lowest_pa < 0.0 && highest_pa > 1200.0);
}

/// Three volumes in a row between the source and a side held at 296 kPa: forty, five
/// and twenty litres, joined by four orifices of 5, 4, 6 and 3 cm².
struct Row {
    states: [GasVolumeState; 3],
}

impl Row {
    const VOLUMES: [GasVolumeSpec; 3] = [
        GasVolumeSpec { volume_m3: 0.04 },
        GasVolumeSpec { volume_m3: 0.005 },
        GasVolumeSpec { volume_m3: 0.02 },
    ];
    const AREAS_M2: [f64; 4] = [5.0e-4, 4.0e-4, 6.0e-4, 3.0e-4];
    const HELD_PA: f64 = 2.96e5;

    /// Pressure, Pa, and temperature, K, at the five places of the row: the source,
    /// the three volumes and the held side.
    fn places(&self) -> [(f64, f64); 5] {
        let r = air().specific_gas_constant_j_kg_k();
        let mut places = [(SOURCE_PA, SOURCE_K); 5];
        for (place, (spec, state)) in places[1..4]
            .iter_mut()
            .zip(Self::VOLUMES.iter().zip(&self.states))
        {
            *place = (
                gas_pressure_pa(spec, state, r).unwrap(),
                state.temperature_k,
            );
        }
        places[4].0 = Self::HELD_PA;
        places
    }

    /// The flow through each orifice, kg/s, positive away from the source, and the sum
    /// `S` of each volume at a step of `dt_s`.
    fn flows_and_sums(&self, dt_s: f64) -> ([f64; 4], [f64; 3]) {
        let (gas, places) = (air(), self.places());
        let mut flows = [0.0; 4];
        let mut sums = [0.0; 3];
        for (i, area_m2) in Self::AREAS_M2.into_iter().enumerate() {
            let orifice = OrificeSpec {
                area_m2,
                discharge: 0.8,
            };
            let ((up_pa, up_k), (down_pa, down_k)) = (places[i], places[i + 1]);
            flows[i] =
                orifice_flow_between_kg_s(&orifice, up_pa, up_k, down_pa, down_k, &gas).unwrap();
            // The gas that moves is that of the higher side; each volume the orifice
            // touches gets the term worked out for that volume alone.
            let (moving_pa, moving_k) = if flows[i] >= 0.0 {
                places[i]
            } else {
                places[i + 1]
            };
            for volume in [i.wrapping_sub(1), i] {
                if let Some(spec) = Self::VOLUMES.get(volume) {
                    let hunt_pa =
                        orifice_hunt_pa(&orifice, moving_pa, moving_k, spec, None, &gas, dt_s);
                    sums[volume] += (hunt_pa.unwrap() / (up_pa - down_pa).abs()).sqrt();
                }
            }
        }
        (flows, sums)
    }

    fn step(&mut self, dt_s: f64) {
        let (gas, places) = (air(), self.places());
        let (flows, _) = self.flows_and_sums(dt_s);
        for (i, (spec, state)) in Self::VOLUMES.iter().zip(&mut self.states).enumerate() {
            let (from_left, from_right) = (flows[i], -flows[i + 1]);
            let inflows = [
                (from_left.max(0.0), places[i].1),
                (from_right.max(0.0), places[i + 2].1),
            ];
            let outflow_kg_s = (-from_left).max(0.0) + (-from_right).max(0.0);
            let out = balanced_step(spec, state, &inflows, outflow_kg_s, 0.0, &gas, dt_s);
            assert!(!out.outflow_limited && !out.temperature_limited);
        }
    }
}

#[test]
fn a_row_of_volumes_that_all_move_settles_with_every_sum_below_one() {
    let r = air().specific_gas_constant_j_kg_k();
    let at = |pressure_pa: f64| {
        Row::VOLUMES
            .map(|spec| GasVolumeState::at_pressure(&spec, pressure_pa, SOURCE_K, r).unwrap())
    };
    // The rest of the row. All its gas comes from the source, so at rest it is at the
    // temperature of the source; the pressures are found by stepping far inside the
    // rule and setting the temperatures back after every step.
    let mut row = Row { states: at(2.98e5) };
    for _ in 0..4000 {
        row.step(2.0e-4);
        let places = row.places();
        for (i, state) in row.states.iter_mut().enumerate() {
            *state = GasVolumeState::at_pressure(&Row::VOLUMES[i], places[i + 1].0, SOURCE_K, r)
                .unwrap();
        }
    }
    let rest = row.places();
    let (flows, sums) = row.flows_and_sums(2.0e-4);
    assert!(flows.iter().all(|flow| close(*flow, flows[0], 1.0e-9)));

    // The step at which the greatest sum, that of the small volume in the middle, is
    // two hundredths below 1.
    assert!(sums[1] > sums[0] && sums[1] > sums[2]);
    let dt_s = 2.0e-4 * 0.98 / sums[1];
    let (_, sums) = row.flows_and_sums(dt_s);
    assert!(close(sums[1], 0.98, 1.0e-12));

    // Each volume is taken a ten-thousandth of its gas off its rest, about 30 Pa, the
    // middle one the other way, and the row is stepped 4000 times.
    for (state, off) in row.states.iter_mut().zip([1.0e-4, -1.0e-4, 1.0e-4]) {
        state.mass_kg *= 1.0 + off;
    }
    let mut last = row.places();
    for step in 0..4000 {
        row.step(dt_s);
        let places = row.places();
        if step >= 3800 {
            // No pressure moves by a millionth of a pascal in a step any more.
            assert!(
                places
                    .iter()
                    .zip(&last)
                    .all(|(now, then)| (now.0 - then.0).abs() < 1.0e-6)
            );
        }
        last = places;
    }
    // The row is back at its rest. What is left is the slow return of the temperatures
    // to that of the source, which the disturbance moved by a hundredth of a kelvin.
    for (place, rest) in last.iter().zip(&rest) {
        assert!((place.0 - rest.0).abs() < 0.1, "{place:?} {rest:?}");
    }
}

#[test]
fn behind_a_choked_outlet_the_rest_is_lost_as_soon_as_a_step_asks_for_more_than_the_limit() {
    // One litre is fed 0.1 kg/s at 450 K and empties through a choked opening to a side
    // held at 50 kPa. The opening is the one that passes the feed at 300 kPa, which is
    // the rest: 1.75 cm². The flow goes as the pressure, so
    // S = dt γ R T ṁ / (V p) = dt · 1.4 · 287 · 450 · 0.1 / (0.001 · 3e5) = dt / 16.6 ms.
    const FEED_KG_S: f64 = 0.1;
    const REST_PA: f64 = 3.0e5;
    const HELD_PA: f64 = 5.0e4;
    let litre = GasVolumeSpec { volume_m3: 1.0e-3 };
    let gas = air();
    let (r, gamma) = (gas.specific_gas_constant_j_kg_k(), gas.adiabatic_index());
    let square_metre = OrificeSpec {
        area_m2: 1.0,
        discharge: 1.0,
    };
    let flow = |orifice: &OrificeSpec, state: &GasVolumeState| {
        let pa = gas_pressure_pa(&litre, state, r).unwrap();
        orifice_flow_between_kg_s(orifice, pa, state.temperature_k, HELD_PA, SOURCE_K, &gas)
            .unwrap()
    };
    let at_rest = GasVolumeState::at_pressure(&litre, REST_PA, SOURCE_K, r).unwrap();
    let outlet = OrificeSpec {
        area_m2: FEED_KG_S / flow(&square_metre, &at_rest),
        discharge: 1.0,
    };
    assert!(close(outlet.area_m2, 1.75e-4, 2.0e-3));

    // Started 1 % off, after ten seconds: the pressure, and whether the step was cut.
    let settles = |s: f64| {
        let dt_s = s * litre.volume_m3 * REST_PA / (gamma * r * SOURCE_K * FEED_KG_S);
        let mut state = GasVolumeState::at_pressure(&litre, 1.01 * REST_PA, SOURCE_K, r).unwrap();
        let mut cut = false;
        for _ in 0..600 {
            let given = flow(&outlet, &state);
            let fed = [(FEED_KG_S, SOURCE_K)];
            cut = balanced_step(&litre, &mut state, &fed, given, 0.0, &gas, dt_s).outflow_limited;
        }
        (gas_pressure_pa(&litre, &state, r).unwrap(), cut)
    };
    let (kept_pa, cut) = settles(0.98);
    assert!(close(kept_pa, REST_PA, 1.0e-6) && !cut, "{kept_pa}");
    // The volume fills until the limit, m / γ, is what enters in a step: at S times the
    // rest.
    let (lost_pa, cut) = settles(1.2);
    assert!(close(lost_pa, 1.2 * REST_PA, 2.0e-3) && cut, "{lost_pa}");
}
