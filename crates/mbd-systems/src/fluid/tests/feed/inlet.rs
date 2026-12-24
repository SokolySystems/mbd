//! The least pressure at an engine: what the fuel is pushed against, and where an engine
//! that is short of it stands.

use super::books::step_checked;
use super::{
    DEAD_V, DT_S, LIVE_V, TANK_A, TANK_B, ask, close, feed, feed_with, line, mass, network,
    refusal, system,
};
use crate::fluid::{
    FeedDemand, FeedInput, FeedLineOutput, FeedLineSpec, FeedSystemSpec, TankId, step_feed,
};

/// An engine on `line` that asks `kg_s` and draws its end down to `least_pa`.
fn ask_down_to(line: u16, kg_s: f64, least_pa: f64) -> FeedDemand {
    FeedDemand {
        least_inlet_abs_pa: least_pa,
        ..ask(line, kg_s)
    }
}

/// A line that loses nothing.
fn free(id: u16, tank: TankId) -> FeedLineSpec {
    FeedLineSpec {
        loss_pa_per_kg_s2: 0.0,
        ..line(id, tank)
    }
}

/// One step of `lines`, all from tank A with `fuel_kg` in it at 100 kPa and no pump:
/// what they give, and what is left in the tank.
fn from_one_tank(
    lines: Vec<FeedLineSpec>,
    demands: &[FeedDemand],
    fuel_kg: f64,
) -> (Vec<FeedLineOutput>, f64) {
    let spec = FeedSystemSpec {
        lines,
        ..FeedSystemSpec::default()
    };
    let input = FeedInput {
        demands,
        boost_bus_v: &[],
        jet_motive_kg_s: &[],
        crossfeed_open: &[],
        dt_s: DT_S,
    };
    let mut net = network(&[(TANK_A, fuel_kg)]);
    let out = step_checked(&spec, &mut net, &input).unwrap();
    (out, mass(&net, TANK_A))
}

#[test]
fn fuel_is_pushed_against_the_least_pressure_at_the_engine() {
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    // 100 kPa in the tank against 20 kPa: 80 kPa push sqrt(80 / 80) = 1 kg/s through the
    // line, however much more is asked, and the engine stands at its 20 kPa.
    let out = feed(
        &mut net,
        &[ask_down_to(1, 2.0, 20_000.0)],
        [DEAD_V; 2],
        false,
    )
    .unwrap();
    let got_kg_s = out[0].delivered_kg_s;
    assert!(close(got_kg_s, 1.0), "{got_kg_s} kg/s delivered");
    assert_eq!(out[0].pressure_pa, 20_000.0);
    assert!(close(mass(&net, TANK_A), 400.0 - 0.5));

    // An engine that gets what it asks stands where the line leaves it, whatever it
    // could draw down to: 100 kPa - 80 kPa * 0.5² = 80 kPa.
    let out = feed(
        &mut net,
        &[ask_down_to(1, 0.5, 20_000.0)],
        [DEAD_V; 2],
        false,
    )
    .unwrap();
    assert_eq!(out[0].delivered_kg_s, 0.5);
    assert!(
        close(out[0].pressure_pa, 80_000.0),
        "{} Pa",
        out[0].pressure_pa
    );
}

#[test]
fn a_least_pressure_above_the_tanks_gives_no_flow_and_none_backward() {
    // 100 kPa in the tanks and an engine that does not go below 130 kPa: nothing
    // comes, and nothing goes back: it stands at the 100 kPa of the junction. The other
    // engine on the junction gets its fuel.
    let demands = [ask_down_to(1, 0.5, 130_000.0), ask(2, 0.5)];
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let out = feed(&mut net, &demands, [DEAD_V; 2], true).unwrap();
    assert_eq!(out[0].delivered_kg_s, 0.0);
    assert_eq!(out[0].pressure_pa, 100_000.0);
    assert_eq!(out[1].delivered_kg_s, 0.5);
    assert!(close(out[1].pressure_pa, 80_000.0));
    let left_kg = mass(&net, TANK_A) + mass(&net, TANK_B);
    assert!(close(left_kg, 800.0 - 0.25));

    // A line without loss is no way back either.
    let (out, left_kg) = from_one_tank(vec![free(1, TANK_A)], &demands[..1], 400.0);
    assert_eq!(out[0].delivered_kg_s, 0.0);
    assert_eq!(out[0].pressure_pa, 100_000.0);
    assert_eq!(left_kg, 400.0);

    // The pump lifts the junction above it, and the fuel comes: the flow q with
    // 100 kPa + 200 kPa * (1 - q²/4) - 130 kPa = 80 kPa * q², q = sqrt(170 / 130).
    let out = feed(
        &mut net,
        &[ask_down_to(1, 2.0, 130_000.0)],
        [LIVE_V, DEAD_V],
        false,
    )
    .unwrap();
    let got_kg_s = out[0].delivered_kg_s;
    assert!(
        close(got_kg_s, (170.0_f64 / 130.0).sqrt()),
        "{got_kg_s} kg/s delivered"
    );
}

#[test]
fn an_engine_behind_a_shut_valve_or_an_empty_tank_stands_at_its_least_pressure() {
    let shut = FeedDemand {
        shutoff_open: false,
        ..ask_down_to(1, 0.5, 20_000.0)
    };
    let starved = FeedLineOutput {
        pressure_pa: 20_000.0,
        delivered_kg_s: 0.0,
    };
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 0.0)]);
    let demands = [shut, ask_down_to(2, 0.5, 20_000.0)];
    let out = feed(&mut net, &demands, [LIVE_V; 2], false).unwrap();
    assert_eq!(out, [starved, starved]);
    assert_eq!(mass(&net, TANK_A), 400.0);
}

#[test]
fn lines_without_loss_share_what_is_left_at_the_least_pressure_of_their_engines() {
    // 0.125 kg for the 0.375 kg that two engines ask in the step: a third to each.
    let lines = vec![free(1, TANK_A), free(2, TANK_A)];
    let demands = [
        ask_down_to(1, 0.5, 20_000.0),
        ask_down_to(2, 0.25, 20_000.0),
    ];
    let (out, left_kg) = from_one_tank(lines, &demands, 0.125);
    assert!(close(out[0].delivered_kg_s, 0.5 / 3.0));
    assert!(close(out[1].delivered_kg_s, 0.25 / 3.0));
    assert_eq!(out[0].pressure_pa, 20_000.0);
    assert_eq!(out[1].pressure_pa, 20_000.0);
    assert!(left_kg.abs() < 1.0e-15);
}

#[test]
fn a_line_with_loss_goes_first_where_one_without_holds_the_junction() {
    // Line 2 loses nothing and its engine draws down to 80 kPa, so the junction stands
    // there while the tank cannot give all. Line 1 then has 80 kPa against nothing and
    // carries sqrt(80 / 80) = 1 kg/s, 0.5 kg in the step; line 2 gets the other 0.25 kg
    // of the 0.75 kg there are, half of what its engine asks.
    let lines = vec![line(1, TANK_A), free(2, TANK_A)];
    let demands = [ask(1, 2.0), ask_down_to(2, 1.0, 80_000.0)];
    let (out, left_kg) = from_one_tank(lines.clone(), &demands, 0.75);
    assert!(
        close(out[0].delivered_kg_s, 1.0),
        "{}",
        out[0].delivered_kg_s
    );
    assert_eq!(out[0].pressure_pa, 0.0);
    assert!(
        close(out[1].delivered_kg_s, 0.5),
        "{}",
        out[1].delivered_kg_s
    );
    assert_eq!(out[1].pressure_pa, 80_000.0);
    assert!(left_kg.abs() < 1.0e-15);

    // With 0.4 kg line 1 can carry more than there is: the junction falls below the
    // 80 kPa, and line 2 gets nothing. 0.8 kg/s are pushed by 80 kPa * 0.8² = 51.2 kPa,
    // and that is all the pressure there is at line 2.
    let (out, _) = from_one_tank(lines, &demands, 0.4);
    assert!(
        close(out[0].delivered_kg_s, 0.8),
        "{}",
        out[0].delivered_kg_s
    );
    assert_eq!(out[1].delivered_kg_s, 0.0);
    assert!(close(out[1].pressure_pa, 51_200.0), "{:?}", out[1]);
}

#[test]
fn a_least_pressure_that_is_no_pressure_is_refused_before_a_tank_is_touched() {
    for wrong in [-1.0, f64::NAN, f64::INFINITY] {
        let demands = [ask(2, 0.5), ask_down_to(1, 0.5, wrong)];
        let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
        let input = FeedInput {
            demands: &demands,
            boost_bus_v: &[LIVE_V; 2],
            jet_motive_kg_s: &[0.0; 2],
            crossfeed_open: &[false],
            dt_s: DT_S,
        };
        let out = step_feed(&system(), &mut net, &input);
        assert_eq!(refusal(out), "feed_demand.least_inlet_abs_pa");
        assert_eq!(mass(&net, TANK_B), 400.0);
    }
}

/// The flow at which `boost_pump` on a tank at 100 kPa has fallen to 130 kPa, kg/s:
/// 100 kPa + 200 kPa * (1 - (q / 2)²) = 130 kPa.
fn pumped_against_130_kpa() -> f64 {
    2.0 * (1.0_f64 - 30.0 / 200.0).sqrt()
}

#[test]
fn a_line_without_loss_gets_no_more_than_the_pump_gives_at_the_least_pressure() {
    // Tank A at 100 kPa with its pump on, and an engine that asks 3 kg/s down to
    // 130 kPa. With a loss of 1 Pa per (kg/s)² the flow q is where 100 kPa + 200 kPa *
    // (1 - q²/4) - 130 kPa = 1 Pa * q². Without that loss it is hardly more.
    for loss_pa_per_kg_s2 in [0.0, 1.0] {
        let mut spec = system();
        spec.lines[0].loss_pa_per_kg_s2 = loss_pa_per_kg_s2;
        let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
        let demands = [ask_down_to(1, 3.0, 130_000.0)];
        let bus_v = [LIVE_V, DEAD_V];
        let out = feed_with(&spec, &mut net, &demands, bus_v, [0.0; 2], false).unwrap();
        let expected_kg_s = (170_000.0 / (50_000.0 + loss_pa_per_kg_s2)).sqrt();
        let got_kg_s = out[0].delivered_kg_s;
        assert!(
            (got_kg_s - expected_kg_s).abs() < 1.0e-10,
            "{got_kg_s} kg/s delivered of {expected_kg_s}"
        );
        assert_eq!(out[0].pressure_pa, 130_000.0);
        let gone_kg = 400.0 - mass(&net, TANK_A);
        assert!((gone_kg - got_kg_s * DT_S).abs() < 1.0e-12);
    }
}

#[test]
fn two_pumped_tanks_give_alike_to_lines_without_loss() {
    // Two such tanks and engines with the crossfeed open: each pump gives its 1.84 kg/s
    // against the 130 kPa, and each engine gets half of the two.
    let mut spec = system();
    for line in &mut spec.lines {
        line.loss_pa_per_kg_s2 = 0.0;
    }
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let demands = [1, 2].map(|line| ask_down_to(line, 3.0, 130_000.0));
    let out = feed_with(&spec, &mut net, &demands, [LIVE_V; 2], [0.0; 2], true).unwrap();
    for (engine, tank) in out.iter().zip([TANK_A, TANK_B]) {
        assert!(
            close(engine.delivered_kg_s, pumped_against_130_kpa()),
            "{engine:?}"
        );
        assert_eq!(engine.pressure_pa, 130_000.0);
        let from_tank_kg_s = (400.0 - mass(&net, tank)) / DT_S;
        assert!(
            (from_tank_kg_s - pumped_against_130_kpa()).abs() < 1.0e-12,
            "{from_tank_kg_s} kg/s from {tank:?}"
        );
    }
}

#[test]
fn of_lines_without_loss_the_engine_with_the_lower_least_pressure_goes_first() {
    // Both engines ask 1.5 kg/s of one pumped tank, one of them down to a pascal less.
    // The pump gives 1.84 kg/s there: the first gets all it asks and the other the rest.
    let mut spec = system();
    spec.lines = vec![free(1, TANK_A), free(2, TANK_A)];
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let demands = [
        ask_down_to(1, 1.5, 130_000.0),
        ask_down_to(2, 1.5, 129_999.0),
    ];
    let bus_v = [LIVE_V, DEAD_V];
    let out = feed_with(&spec, &mut net, &demands, bus_v, [0.0; 2], false).unwrap();
    assert_eq!(out[1].delivered_kg_s, 1.5);
    assert_eq!(out[1].pressure_pa, 130_000.0);
    let rest_kg_s = pumped_against_130_kpa() - 1.5;
    assert!(
        (out[0].delivered_kg_s - rest_kg_s).abs() < 1.0e-12,
        "{out:?}"
    );
    assert_eq!(out[0].pressure_pa, 130_000.0);
}

#[test]
fn a_starved_engine_is_shown_no_more_than_its_junction_has() {
    // Tanks open to the thin air of 40 000 ft, 19 kPa, and an engine that draws its end
    // down to 35 kPa. With the pumps off nothing pushes fuel to it, and what it is shown
    // is the 19 kPa there are, whether it asks for fuel, asks for none, or is shut off.
    let shut = FeedDemand {
        shutoff_open: false,
        ..ask_down_to(1, 0.5, 35_000.0)
    };
    let asking = ask_down_to(1, 0.5, 35_000.0);
    let idle = ask_down_to(1, 0.0, 35_000.0);
    let thin_air = FeedLineOutput {
        pressure_pa: 19_000.0,
        delivered_kg_s: 0.0,
    };
    // The same with the tanks full and with nothing in them: that a tank has run dry
    // does not raise the pressure at the engine.
    for fuel_kg in [400.0, 0.0] {
        let mut net = network(&[(TANK_A, fuel_kg), (TANK_B, fuel_kg)]);
        for tank in [TANK_A, TANK_B] {
            net.tank_state_mut(tank).unwrap().pressure_pa = 19_000.0;
        }
        for demand in [asking, idle, shut] {
            for open in [false, true] {
                let out = feed(&mut net, &[demand], [DEAD_V; 2], open).unwrap();
                assert_eq!(out[0], thin_air, "{demand:?} of {fuel_kg} kg");
            }
        }
    }

    // With its pump on the engine gets its fuel: 19 kPa + 200 kPa * (1 - (0.5 / 2)²)
    // less 80 kPa * 0.5² is 186.5 kPa. Behind its shut valve it stands at its 35 kPa.
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    net.tank_state_mut(TANK_A).unwrap().pressure_pa = 19_000.0;
    let out = feed(&mut net, &[asking], [LIVE_V, DEAD_V], false).unwrap();
    assert_eq!(out[0].delivered_kg_s, 0.5);
    assert!(close(out[0].pressure_pa, 186_500.0), "{out:?}");
    let out = feed(&mut net, &[shut], [LIVE_V, DEAD_V], false).unwrap();
    assert_eq!(out[0].pressure_pa, 35_000.0);
}

#[test]
fn an_engine_that_no_tank_can_feed_is_shown_its_least_pressure_whatever_it_asks() {
    // Both tanks are empty, at 100 kPa, and the pump in one of them runs.
    let mut net = network(&[(TANK_A, 0.0), (TANK_B, 0.0)]);
    for (kg_s, shutoff_open) in [(0.5, true), (0.0, true), (0.5, false), (0.0, false)] {
        let demand = FeedDemand {
            shutoff_open,
            ..ask_down_to(1, kg_s, 20_000.0)
        };
        let out = feed(&mut net, &[demand], [LIVE_V, DEAD_V], true).unwrap();
        assert_eq!(out[0].pressure_pa, 20_000.0, "{demand:?}");
        assert_eq!(out[0].delivered_kg_s, 0.0);
    }
}
