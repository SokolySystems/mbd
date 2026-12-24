//! Fuel feed: closed-form pressures, pumps, how a crossfeed divides the flow,
//! conservation of the tank masses, limits and refusals.

use glam::DVec3;
use mbd_core::ComponentId;

use crate::error::SystemsError;
use crate::fluid::{
    BoostPumpSpec, CrossfeedSpec, FeedAvailability, FeedDemand, FeedInput, FeedLineOutput,
    FeedLineSpec, FeedRegime, FeedSystemSpec, FluidNetwork, FluidSpecies, JetPumpSpec,
    TankGeometry, TankId, TankSpec, TankState, step_feed,
};

mod books;
mod carry;
mod copy;
mod division;
mod dry;
mod inlet;
mod order;
mod sweep;

const TANK_A: TankId = TankId(1);
const TANK_B: TankId = TankId(2);
const TANK_C: TankId = TankId(3);
/// Pressure in every tank, Pa.
const HEAD_PA: f64 = 100_000.0;
/// Duration of a step, s.
const DT_S: f64 = 0.5;
/// Voltage of a live bus, V.
const LIVE_V: f64 = 28.0;
/// Voltage of a dead bus, V.
const DEAD_V: f64 = 0.0;
/// What a line gives when it gives nothing.
const NOTHING: FeedLineOutput = FeedLineOutput {
    pressure_pa: 0.0,
    delivered_kg_s: 0.0,
};

fn tank(id: TankId, mass_kg: f64) -> (TankSpec, TankState) {
    let spec = TankSpec {
        id,
        component: ComponentId(0),
        center_local_m: DVec3::ZERO,
        geometry: TankGeometry::Box {
            half_extents_m: DVec3::new(1.0, 0.5, 0.25),
        },
        species: FluidSpecies::JetA1,
        fluid_density_kg_m3: 800.0,
        capacity_mass_kg: 1000.0,
        minimum_unusable_kg: 0.0,
        feed_regime: FeedRegime::HeaderTank,
        slosh: None,
        passive_heat_leak_w: 0.0,
    };
    (spec, TankState::nominal(mass_kg, HEAD_PA, 288.0))
}

fn network(masses_kg: &[(TankId, f64)]) -> FluidNetwork {
    let mut net = FluidNetwork::new();
    for &(id, mass_kg) in masses_kg {
        let (spec, state) = tank(id, mass_kg);
        net.add_tank(spec, state).unwrap();
    }
    net
}

/// A line that loses 80 kPa per (kg/s)²: 20 kPa at 0.5 kg/s, 5 kPa at 0.25 kg/s.
fn line(id: u16, tank: TankId) -> FeedLineSpec {
    FeedLineSpec {
        id,
        tank,
        loss_pa_per_kg_s2: 80_000.0,
    }
}

/// A pump that adds 200 kPa at no flow and nothing at 2 kg/s, from 18 V up.
fn boost_pump(tank: TankId) -> BoostPumpSpec {
    BoostPumpSpec {
        component: ComponentId(0),
        tank,
        shutoff_pa: 200_000.0,
        rated_kg_s: 2.0,
        least_v: 18.0,
        draw_a: 8.0,
    }
}

/// A pump that adds 400 kPa per kg/s of motive flow, 150 kPa at most.
fn jet_pump(tank: TankId) -> JetPumpSpec {
    JetPumpSpec {
        tank,
        motive_gain: 400_000.0,
        shutoff_pa: 150_000.0,
    }
}

/// Line 1 from tank A and line 2 from tank B, a boost pump and a jet pump in each
/// tank, and a crossfeed between the lines.
fn system() -> FeedSystemSpec {
    FeedSystemSpec {
        lines: vec![line(1, TANK_A), line(2, TANK_B)],
        boost_pumps: vec![boost_pump(TANK_A), boost_pump(TANK_B)],
        jet_pumps: vec![jet_pump(TANK_A), jet_pump(TANK_B)],
        crossfeeds: vec![CrossfeedSpec {
            line_a: 1,
            line_b: 2,
        }],
    }
}

fn ask(line: u16, kg_s: f64) -> FeedDemand {
    FeedDemand {
        line,
        kg_s,
        shutoff_open: true,
        least_inlet_abs_pa: 0.0,
    }
}

fn feed_with(
    spec: &FeedSystemSpec,
    net: &mut FluidNetwork,
    demands: &[FeedDemand],
    bus_v: [f64; 2],
    motive_kg_s: [f64; 2],
    crossfeed_open: bool,
) -> Result<Vec<FeedLineOutput>, SystemsError> {
    let input = FeedInput {
        demands,
        boost_bus_v: &bus_v,
        jet_motive_kg_s: &motive_kg_s,
        crossfeed_open: &[crossfeed_open],
        dt_s: DT_S,
    };
    books::step_checked(spec, net, &input)
}

/// One step of `system` with no motive flow.
fn feed(
    net: &mut FluidNetwork,
    demands: &[FeedDemand],
    bus_v: [f64; 2],
    crossfeed_open: bool,
) -> Result<Vec<FeedLineOutput>, SystemsError> {
    feed_with(&system(), net, demands, bus_v, [0.0; 2], crossfeed_open)
}

fn mass(net: &FluidNetwork, tank: TankId) -> f64 {
    net.tank_state(tank).unwrap().mass_kg
}

fn close(actual: f64, expected: f64) -> bool {
    (actual - expected).abs() <= 1.0e-12 * expected.abs()
}

#[test]
fn line_pressure_is_tank_head_plus_pump_head_less_square_law_loss() {
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);

    // No pump: 100 kPa - 80 kPa * 0.5² = 80 kPa.
    let out = feed(&mut net, &[ask(1, 0.5)], [DEAD_V; 2], false).unwrap();
    assert!(close(out[0].pressure_pa, 80_000.0));
    assert_eq!(out[0].delivered_kg_s, 0.5);
    // No demand names line 2, so its shut-off valve is closed.
    assert_eq!(out[1], NOTHING);

    // Pump running: 200 kPa * (1 - (0.5 / 2)²) = 187.5 kPa more, 267.5 kPa.
    let out = feed(&mut net, &[ask(1, 0.5)], [LIVE_V, DEAD_V], false).unwrap();
    assert!(close(out[0].pressure_pa, 267_500.0));
    assert_eq!(out[0].delivered_kg_s, 0.5);

    // Two steps of 0.5 kg/s for 0.5 s took 0.5 kg from tank A and none from tank B.
    assert!(close(mass(&net, TANK_A), 399.5));
    assert_eq!(mass(&net, TANK_B), 400.0);

    // An open valve that asks no flow sees the shut-off pressure on top of the tank's.
    let out = feed(&mut net, &[ask(1, 0.0)], [LIVE_V, DEAD_V], false).unwrap();
    assert!(close(out[0].pressure_pa, 300_000.0));
    assert_eq!(out[0].delivered_kg_s, 0.0);
    assert!(close(mass(&net, TANK_A), 399.5));
}

#[test]
fn boost_pump_on_a_dead_bus_adds_nothing() {
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let pump = boost_pump(TANK_A);

    // Half a volt under its least voltage the line has the tank's head alone.
    let out = feed(&mut net, &[ask(1, 0.5)], [17.5, DEAD_V], false).unwrap();
    assert!(close(out[0].pressure_pa, 80_000.0));
    assert!(!pump.runs(17.5));
    assert_eq!(pump.current_a(17.5), 0.0);
    assert_eq!(pump.head_pa(DEAD_V, 0.0), 0.0);

    // At its least voltage it runs and draws its current.
    let out = feed(&mut net, &[ask(1, 0.5)], [18.0, DEAD_V], false).unwrap();
    assert!(close(out[0].pressure_pa, 267_500.0));
    assert!(pump.runs(18.0));
    assert_eq!(pump.current_a(18.0), 8.0);

    // Its head falls to nothing at its rated flow: 200 kPa * (1 - (1 / 2)²) = 150 kPa.
    assert!(close(pump.head_pa(LIVE_V, 1.0), 150_000.0));
    assert_eq!(pump.head_pa(LIVE_V, 2.0), 0.0);
    assert_eq!(pump.head_pa(LIVE_V, 3.0), 0.0);
}

#[test]
fn jet_pump_adds_in_proportion_to_motive_flow_up_to_its_shutoff() {
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let spec = system();
    let asks = [ask(1, 0.5)];

    // No motive flow: 100 kPa - 20 kPa = 80 kPa.
    let out = feed_with(&spec, &mut net, &asks, [DEAD_V; 2], [0.0; 2], false).unwrap();
    assert!(close(out[0].pressure_pa, 80_000.0));

    // 0.25 kg/s of motive flow: 400 kPa * 0.25 = 100 kPa more, 180 kPa.
    let out = feed_with(&spec, &mut net, &asks, [DEAD_V; 2], [0.25, 0.0], false).unwrap();
    assert!(close(out[0].pressure_pa, 180_000.0));

    // 0.5 kg/s would give 200 kPa; the pump stops at 150 kPa, 230 kPa at the engine.
    let out = feed_with(&spec, &mut net, &asks, [DEAD_V; 2], [0.5, 0.0], false).unwrap();
    assert!(close(out[0].pressure_pa, 230_000.0));

    // With the boost pump running too the better of the two counts: 187.5 kPa, not 100.
    let out = feed_with(&spec, &mut net, &asks, [LIVE_V, DEAD_V], [0.25, 0.0], false).unwrap();
    assert!(close(out[0].pressure_pa, 267_500.0));

    // The motive flow comes back to the tank: four steps took 4 * 0.25 kg and no more.
    assert!(close(mass(&net, TANK_A), 399.0));
}

#[test]
fn open_crossfeed_with_one_pump_dead_feeds_both_lines_from_the_live_side() {
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let demands = [ask(1, 0.5), ask(2, 0.25)];

    let out = feed(&mut net, &demands, [LIVE_V, DEAD_V], true).unwrap();
    assert_eq!(out[0].delivered_kg_s, 0.5);
    assert_eq!(out[1].delivered_kg_s, 0.25);
    // Tank A stands at 300 kPa with no flow and tank B at 100 kPa, so A gives all of
    // the 0.75 kg/s. Its pump adds 200 kPa * (1 - (0.75 / 2)²) = 171.875 kPa there.
    // Line 1: 271.875 kPa - 20 kPa. Line 2: 271.875 kPa - 80 kPa * 0.25² = 266.875 kPa.
    assert!(close(out[0].pressure_pa, 251_875.0));
    assert!(close(out[1].pressure_pa, 266_875.0));
    // 0.75 kg/s for 0.5 s left tank A alone: the masses fall by what was delivered.
    assert!(close(mass(&net, TANK_A), 399.625));
    assert_eq!(mass(&net, TANK_B), 400.0);
    let delivered_kg = (out[0].delivered_kg_s + out[1].delivered_kg_s) * DT_S;
    assert!((800.0 - net.total_fluid_mass_kg() - delivered_kg).abs() < 1.0e-12);

    // Crossfeed closed: line 2 is back on its own tank and its dead pump, 95 kPa.
    let out = feed(&mut net, &demands, [LIVE_V, DEAD_V], false).unwrap();
    assert!(close(out[0].pressure_pa, 267_500.0));
    assert!(close(out[1].pressure_pa, 95_000.0));
    assert!(close(mass(&net, TANK_A), 399.375));
    assert!(close(mass(&net, TANK_B), 399.875));
}

#[test]
fn open_crossfeed_between_tanks_at_the_same_pressure_shares_equally() {
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);

    // Both pumps dead: the 0.375 kg asked in the step comes half from each tank,
    // although the lines ask different flows.
    let out = feed(&mut net, &[ask(1, 0.5), ask(2, 0.25)], [DEAD_V; 2], true).unwrap();
    assert_eq!(out[0].delivered_kg_s, 0.5);
    assert_eq!(out[1].delivered_kg_s, 0.25);
    assert!(close(out[0].pressure_pa, 80_000.0));
    assert!(close(out[1].pressure_pa, 95_000.0));
    assert!(close(mass(&net, TANK_A), 399.8125));
    assert!(close(mass(&net, TANK_B), 399.8125));

    // One engine shut down: the other still draws on both tanks through the crossfeed.
    let one_engine = [
        ask(1, 0.5),
        FeedDemand {
            line: 2,
            kg_s: 0.25,
            shutoff_open: false,
            least_inlet_abs_pa: 0.0,
        },
    ];
    let out = feed(&mut net, &one_engine, [DEAD_V; 2], true).unwrap();
    assert_eq!(out[0].delivered_kg_s, 0.5);
    assert_eq!(out[1], NOTHING);
    assert!(close(mass(&net, TANK_A), 399.6875));
    assert!(close(mass(&net, TANK_B), 399.6875));
}

#[test]
fn crossfeeds_in_a_chain_join_all_their_lines() {
    // Three lines in a row, the crossfeeds listed from the far end, one pump in tank C.
    let spec = FeedSystemSpec {
        lines: vec![line(1, TANK_A), line(2, TANK_B), line(3, TANK_C)],
        boost_pumps: vec![boost_pump(TANK_C)],
        jet_pumps: Vec::new(),
        crossfeeds: vec![
            CrossfeedSpec {
                line_a: 2,
                line_b: 3,
            },
            CrossfeedSpec {
                line_a: 1,
                line_b: 2,
            },
        ],
    };
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0), (TANK_C, 400.0)]);
    let demands = [ask(1, 0.25), ask(2, 0.25), ask(3, 0.5)];
    let input = FeedInput {
        demands: &demands,
        boost_bus_v: &[LIVE_V],
        jet_motive_kg_s: &[],
        crossfeed_open: &[true, true],
        dt_s: DT_S,
    };
    let out = books::step_checked(&spec, &mut net, &input).unwrap();

    // Tank C alone gives the 1 kg/s: its pump adds 200 kPa * (1 - (1 / 2)²) = 150 kPa.
    assert_eq!(mass(&net, TANK_A), 400.0);
    assert_eq!(mass(&net, TANK_B), 400.0);
    assert!(close(mass(&net, TANK_C), 399.5));
    assert!(close(out[0].pressure_pa, 245_000.0));
    assert!(close(out[1].pressure_pa, 245_000.0));
    assert!(close(out[2].pressure_pa, 230_000.0));
}

#[test]
fn closed_shutoff_valve_delivers_nothing() {
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let demands = [
        FeedDemand {
            line: 1,
            kg_s: 0.5,
            shutoff_open: false,
            least_inlet_abs_pa: 0.0,
        },
        ask(2, 0.5),
    ];
    let out = feed(&mut net, &demands, [LIVE_V; 2], false).unwrap();
    assert_eq!(out[0], NOTHING);
    assert_eq!(mass(&net, TANK_A), 400.0);
    assert_eq!(out[1].delivered_kg_s, 0.5);
    assert!(close(out[1].pressure_pa, 267_500.0));
}

#[test]
fn empty_or_uncovered_tank_delivers_nothing_and_never_goes_negative() {
    // 0.1 kg left and 0.25 kg asked in the step: the line gives the 0.1 kg, 0.2 kg/s,
    // and the tank is empty. The engine is short, so no pressure is left at it.
    let mut net = network(&[(TANK_A, 0.1), (TANK_B, 400.0)]);
    let out = feed(&mut net, &[ask(1, 0.5)], [DEAD_V; 2], false).unwrap();
    assert!(close(out[0].delivered_kg_s, 0.2));
    assert_eq!(out[0].pressure_pa, 0.0);
    assert_eq!(mass(&net, TANK_A), 0.0);

    // From then on it gives nothing, pump or no pump, and stays at zero.
    for _ in 0..3 {
        let out = feed(&mut net, &[ask(1, 0.5)], [LIVE_V, DEAD_V], false).unwrap();
        assert_eq!(out[0], NOTHING);
        assert_eq!(mass(&net, TANK_A), 0.0);
    }

    // With the crossfeed open the other tank feeds both lines.
    let out = feed(&mut net, &[ask(1, 0.5), ask(2, 0.25)], [DEAD_V; 2], true).unwrap();
    assert_eq!(out[0].delivered_kg_s, 0.5);
    assert_eq!(out[1].delivered_kg_s, 0.25);
    assert_eq!(mass(&net, TANK_A), 0.0);
    assert!(close(mass(&net, TANK_B), 399.625));

    // A tank whose outlet is uncovered gives nothing although it holds fuel.
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    net.tank_state_mut(TANK_A).unwrap().availability = FeedAvailability::UnportedOrUnsettled;
    let out = feed(&mut net, &[ask(1, 0.5)], [LIVE_V, DEAD_V], false).unwrap();
    assert_eq!(out[0], NOTHING);
    assert_eq!(mass(&net, TANK_A), 400.0);
}

/// A run in which tank A runs dry and tank B takes over through the crossfeed.
fn trace() -> Vec<u64> {
    let mut net = network(&[(TANK_A, 3.0), (TANK_B, 400.0)]);
    let spec = system();
    let asks = [ask(1, 0.37), ask(2, 0.21)];
    let bus_v = [LIVE_V, DEAD_V];
    let mut bits = Vec::new();
    for step in 0..40 {
        let out = feed_with(&spec, &mut net, &asks, bus_v, [0.0, 0.13], step >= 10).unwrap();
        for line in &out {
            bits.push(line.pressure_pa.to_bits());
            bits.push(line.delivered_kg_s.to_bits());
        }
        bits.push(mass(&net, TANK_A).to_bits());
        bits.push(mass(&net, TANK_B).to_bits());
    }
    assert_eq!(mass(&net, TANK_A), 0.0);
    bits
}

#[test]
fn same_input_twice_gives_the_same_bits() {
    assert_eq!(trace(), trace());
}

/// What a result was refused for: the field of a bad number, or the kind of refusal.
fn refusal<T>(result: Result<T, SystemsError>) -> &'static str {
    match result {
        Ok(_) => "none",
        Err(SystemsError::InvalidParameter { field, .. }) => field,
        Err(SystemsError::InvalidConfig { .. }) => "config",
        Err(SystemsError::DuplicateId { .. }) => "duplicate",
        Err(SystemsError::UnknownId { .. }) => "unknown",
        Err(SystemsError::SpeciesMismatch { .. }) => "species",
        Err(_) => "other",
    }
}

#[test]
fn bad_step_input_is_refused_and_takes_nothing() {
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let spec = system();
    let good = [ask(1, 0.5)];
    let live = [LIVE_V; 2];

    let out = feed(&mut net, &[ask(1, f64::NAN)], live, false);
    assert_eq!(refusal(out), "feed_demand.kg_s");
    let out = feed(&mut net, &[ask(1, -0.5)], live, false);
    assert_eq!(refusal(out), "feed_demand.kg_s");
    let out = feed(&mut net, &[ask(9, 0.5)], live, false);
    assert_eq!(refusal(out), "unknown");
    let out = feed(&mut net, &[ask(1, 0.5), ask(1, 0.25)], live, false);
    assert_eq!(refusal(out), "duplicate");
    let out = feed(&mut net, &good, [f64::INFINITY, LIVE_V], false);
    assert_eq!(refusal(out), "feed.boost_bus_v");
    let out = feed_with(&spec, &mut net, &good, live, [-0.25, 0.0], false);
    assert_eq!(refusal(out), "feed.jet_motive_kg_s");

    // One voltage for two pumps, and a step of negative duration.
    let mut input = FeedInput {
        demands: &good,
        boost_bus_v: &[LIVE_V],
        jet_motive_kg_s: &[0.0; 2],
        crossfeed_open: &[false],
        dt_s: DT_S,
    };
    assert_eq!(refusal(step_feed(&spec, &mut net, &input)), "config");
    input.boost_bus_v = &[LIVE_V; 2];
    input.dt_s = -DT_S;
    assert_eq!(refusal(step_feed(&spec, &mut net, &input)), "feed.dt_s");

    // A tank pressure that is not a number.
    net.tank_state_mut(TANK_B).unwrap().pressure_pa = f64::NAN;
    let out = feed(&mut net, &good, live, false);
    assert_eq!(refusal(out), "feed.tank_pressure_pa");

    assert_eq!(mass(&net, TANK_A), 400.0);
    assert_eq!(mass(&net, TANK_B), 400.0);
}

#[test]
fn bad_arrangement_is_refused() {
    let mut twice = system();
    twice.lines[1].id = 1;
    assert_eq!(refusal(twice.validate()), "duplicate");

    let mut lossless = system();
    lossless.lines[0].loss_pa_per_kg_s2 = -1.0;
    assert_eq!(refusal(lossless.validate()), "feed_line.loss_pa_per_kg_s2");

    let mut flowless = system();
    flowless.boost_pumps[0].rated_kg_s = 0.0;
    assert_eq!(refusal(flowless.validate()), "boost_pump.rated_kg_s");

    let mut looped = system();
    looped.crossfeeds[0].line_b = 1;
    assert_eq!(refusal(looped.validate()), "config");

    let mut dangling = system();
    dangling.crossfeeds[0].line_b = 7;
    assert_eq!(refusal(dangling.validate()), "unknown");

    // A line from a tank the network does not have passes `validate` but not a step.
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let mut stray = system();
    stray.lines[0].tank = TankId(77);
    assert_eq!(refusal(stray.validate()), "none");
    let out = feed_with(&stray, &mut net, &[], [LIVE_V; 2], [0.0; 2], false);
    assert_eq!(refusal(out), "unknown");

    // A crossfeed may not join tanks that hold different fluids.
    let mut mixed = network(&[(TANK_A, 400.0)]);
    let (mut water, state) = tank(TANK_B, 400.0);
    water.species = FluidSpecies::Water;
    mixed.add_tank(water, state).unwrap();
    let out = feed(&mut mixed, &[], [LIVE_V; 2], false);
    assert_eq!(refusal(out), "species");
}
