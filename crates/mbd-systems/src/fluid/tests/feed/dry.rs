//! A tank that runs dry in a step is empty afterwards, to the bit: a trace that rounding
//! left in it would let its pump show pressure on a line that no fuel comes through.

use super::books::step_checked;
use super::{
    DEAD_V, DT_S, LIVE_V, TANK_A, TANK_B, ask, boost_pump, close, feed, line, mass, network,
    system, tank,
};
use crate::fluid::{FeedAvailability, FeedDemand, FeedInput, FeedSystemSpec, FluidNetwork};

/// The pressure the engines here draw their ends down to, Pa.
const LEAST_PA: f64 = 20_000.0;
/// How many amounts of fuel are tried.
const TRIES: u32 = 3000;

/// An engine on `line` that asks `kg_s` and draws its end down to [`LEAST_PA`].
fn draws(line: u16, kg_s: f64) -> FeedDemand {
    FeedDemand {
        least_inlet_abs_pa: LEAST_PA,
        ..ask(line, kg_s)
    }
}

/// An amount of fuel for each try, kg: 0.2 g to 0.46 kg, none a round figure.
fn little_kg(number: u32) -> f64 {
    1.0e-4 + 1.537e-4 * f64::from(number)
}

#[test]
fn tank_that_runs_dry_holds_nothing_and_its_pump_shows_no_pressure() {
    for number in 0..TRIES {
        // The tank's own 100 kPa push 1 kg/s through the line, half a kilogram in the
        // step and more than there is. With the pump on it is more still.
        for bus_v in [DEAD_V, LIVE_V] {
            let mut net = network(&[(TANK_A, little_kg(number)), (TANK_B, 400.0)]);
            let bus_v = [bus_v, DEAD_V];
            let out = feed(&mut net, &[draws(1, 2.0)], bus_v, false).unwrap();
            assert_eq!(mass(&net, TANK_A), 0.0, "try {number}");
            assert_eq!(out[0].pressure_pa, LEAST_PA, "try {number}");
            assert!(close(out[0].delivered_kg_s * DT_S, little_kg(number)));

            // The engine asks for nothing more and its valve stays open: the pump runs
            // in an empty tank and holds no pressure on the line.
            let out = feed(&mut net, &[draws(1, 0.0)], [LIVE_V, DEAD_V], false).unwrap();
            assert_eq!(out[0].pressure_pa, LEAST_PA, "try {number}");
        }
    }
}

#[test]
fn tank_that_runs_dry_beside_one_that_goes_on_holds_nothing() {
    // The crossfeed is open. Tank B is full, tank A holds little, and the engines ask
    // more than both can push. Both pumps run, or only one of them.
    for number in 0..TRIES {
        for bus_v in [[LIVE_V, LIVE_V], [LIVE_V, DEAD_V], [DEAD_V, DEAD_V]] {
            for short in [TANK_A, TANK_B] {
                let full = if short == TANK_A { TANK_B } else { TANK_A };
                let mut net = network(&[(short, little_kg(number)), (full, 400.0)]);
                let live = if short == TANK_A {
                    bus_v
                } else {
                    [bus_v[1], bus_v[0]]
                };
                let asks = [draws(1, 2.0), draws(2, 1.9)];
                feed(&mut net, &asks, live, true).unwrap();
                assert_eq!(mass(&net, short), 0.0, "try {number}, {short:?} short");
            }
        }
    }
}

#[test]
fn tank_that_runs_dry_above_one_too_low_to_feed_holds_nothing() {
    // Tank A's pump lifts its fuel over the 130 kPa the engines draw down to; tank B is
    // full and stands at 100 kPa, too low to give any.
    for number in 0..TRIES {
        let mut net = network(&[(TANK_A, little_kg(number)), (TANK_B, 400.0)]);
        let asks = [1, 2].map(|line| FeedDemand {
            least_inlet_abs_pa: 130_000.0,
            ..ask(line, 2.0)
        });
        feed(&mut net, &asks, [LIVE_V, DEAD_V], true).unwrap();
        assert_eq!(mass(&net, TANK_A), 0.0, "try {number}");
        assert_eq!(mass(&net, TANK_B), 400.0, "try {number}");
    }
}

#[test]
fn tank_that_runs_dry_past_the_rated_flow_of_its_pump_holds_nothing() {
    // Both tanks stand at 100 kPa and so does the junction: the engines ask 20 kg/s each
    // through lines without loss. Tank A gives what its pump does, 2 kg/s, and then as
    // much as tank B until it is dry; the two amounts must add up to all it holds.
    let mut spec = system();
    for line in &mut spec.lines {
        line.loss_pa_per_kg_s2 = 0.0;
    }
    let input = FeedInput {
        demands: &[draws(1, 20.0), draws(2, 20.0)],
        boost_bus_v: &[LIVE_V, DEAD_V],
        jet_motive_kg_s: &[0.0; 2],
        crossfeed_open: &[true],
        dt_s: 0.04,
    };
    for number in 0..TRIES {
        let mut net = network(&[(TANK_A, 0.07 + little_kg(number)), (TANK_B, 400.0)]);
        let out = step_checked(&spec, &mut net, &input).unwrap();
        assert_eq!(mass(&net, TANK_A), 0.0, "try {number}");
        assert_eq!(out[0].delivered_kg_s, 20.0, "try {number}");
        assert_eq!(out[0].pressure_pa, 100_000.0, "try {number}");
    }
}

#[test]
fn tank_that_runs_dry_down_to_its_unusable_fuel_is_depleted() {
    // What can be taken is the mass less the unusable fuel, which rounds; the tank must
    // not be left with that last bit to give.
    let spec = FeedSystemSpec {
        lines: vec![line(1, TANK_A)],
        boost_pumps: vec![boost_pump(TANK_A)],
        ..FeedSystemSpec::default()
    };
    let input = FeedInput {
        demands: &[draws(1, 2.0)],
        boost_bus_v: &[LIVE_V],
        jet_motive_kg_s: &[],
        crossfeed_open: &[],
        dt_s: DT_S,
    };
    for number in 0..TRIES {
        let mut net = FluidNetwork::new();
        let (mut spec_a, state) = tank(TANK_A, 0.013 + little_kg(number));
        spec_a.minimum_unusable_kg = 0.013;
        net.add_tank(spec_a, state).unwrap();
        step_checked(&spec, &mut net, &input).unwrap();
        let left_kg = net.usable_propellant_kg(TANK_A).unwrap();
        assert_eq!(left_kg, 0.0, "try {number}");
        let state = net.tank_state(TANK_A).unwrap();
        assert_eq!(state.availability, FeedAvailability::Depleted);
        assert!(close(state.mass_kg, 0.013), "try {number}");
    }
}
