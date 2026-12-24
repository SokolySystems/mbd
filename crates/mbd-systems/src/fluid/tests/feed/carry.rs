//! What a line carries: no more than the pressure of its junction pushes through it.

use glam::DVec3;
use mbd_core::PowerRailState;

use super::books::step_checked;
use super::{
    DEAD_V, DT_S, LIVE_V, NOTHING, TANK_A, TANK_B, ask, boost_pump, close, feed, mass, network,
};
use crate::fluid::{FeedInput, FeedLineSpec, FeedSystemSpec, TransferLineSpec, TransferLineState};

#[test]
fn line_carries_no_more_than_the_tank_pressure_pushes() {
    // No pump runs, the tank stands at 100 kPa and one engine asks 2 kg/s.
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let out = feed(&mut net, &[ask(1, 2.0)], [DEAD_V; 2], false).unwrap();
    // The line loses 80 kPa per (kg/s)²: the 100 kPa are gone at sqrt(100 / 80) kg/s,
    // 1.118 kg/s, and no more comes through.
    let most_kg_s = 1.25_f64.sqrt();
    let got_kg_s = out[0].delivered_kg_s;
    assert!(close(got_kg_s, most_kg_s), "{got_kg_s} kg/s delivered");
    assert_eq!(out[0].pressure_pa, 0.0);
    assert!(close(mass(&net, TANK_A), 400.0 - most_kg_s * DT_S));
}

#[test]
fn engine_is_starved_by_switching_its_pump_off() {
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);

    // Pump running and 1.5 kg/s asked: 100 kPa + 200 kPa * (1 - (1.5 / 2)²) = 187.5 kPa
    // at the tank, and 187.5 kPa - 80 kPa * 1.5² = 7.5 kPa left at the engine.
    let out = feed(&mut net, &[ask(1, 1.5)], [LIVE_V, DEAD_V], false).unwrap();
    assert_eq!(out[0].delivered_kg_s, 1.5);
    assert!(
        close(out[0].pressure_pa, 7_500.0),
        "{} Pa",
        out[0].pressure_pa
    );

    // Pump off: the tank's 100 kPa push 1.118 kg/s, and the engine is short.
    let out = feed(&mut net, &[ask(1, 1.5)], [DEAD_V; 2], false).unwrap();
    let got_kg_s = out[0].delivered_kg_s;
    assert!(
        close(got_kg_s, 1.25_f64.sqrt()),
        "{got_kg_s} kg/s delivered"
    );
    assert_eq!(out[0].pressure_pa, 0.0);

    // Pump running and 2 kg/s asked: the pressure at the engine is gone at the flow q
    // with 100 kPa + 200 kPa * (1 - q²/4) = 80 kPa * q², q = sqrt(300 / 130) = 1.519.
    let out = feed(&mut net, &[ask(1, 2.0)], [LIVE_V, DEAD_V], false).unwrap();
    let got_kg_s = out[0].delivered_kg_s;
    assert!(
        close(got_kg_s, (300.0_f64 / 130.0).sqrt()),
        "{got_kg_s} kg/s delivered"
    );
    assert_eq!(out[0].pressure_pa, 0.0);
}

#[test]
fn beyond_the_rated_flow_of_its_pump_a_tank_pushes_with_its_own_pressure() {
    // One line that loses 10 kPa per (kg/s)², from a tank at 100 kPa whose pump adds
    // nothing from 2 kg/s on.
    let spec = FeedSystemSpec {
        lines: vec![FeedLineSpec {
            id: 1,
            tank: TANK_A,
            loss_pa_per_kg_s2: 10_000.0,
        }],
        boost_pumps: vec![boost_pump(TANK_A)],
        ..FeedSystemSpec::default()
    };
    let mut net = network(&[(TANK_A, 400.0)]);
    let mut input = FeedInput {
        demands: &[ask(1, 2.5)],
        boost_bus_v: &[LIVE_V],
        jet_motive_kg_s: &[],
        crossfeed_open: &[],
        dt_s: DT_S,
    };
    // 2.5 kg/s is past the pump: 100 kPa - 10 kPa * 2.5² = 37.5 kPa at the engine.
    let out = step_checked(&spec, &mut net, &input).unwrap();
    assert_eq!(out[0].delivered_kg_s, 2.5);
    assert_eq!(out[0].pressure_pa, 37_500.0);
    assert_eq!(mass(&net, TANK_A), 398.75);

    // 5 kg/s asked: the 100 kPa are gone at sqrt(100 / 10) = 3.162 kg/s.
    let more = [ask(1, 5.0)];
    input.demands = &more;
    let out = step_checked(&spec, &mut net, &input).unwrap();
    assert!(
        close(out[0].delivered_kg_s, 10.0_f64.sqrt()),
        "{:?}",
        out[0]
    );
    assert_eq!(out[0].pressure_pa, 0.0);
}

#[test]
fn engine_starved_by_a_trickle_into_its_empty_tank_never_shows_pressure() {
    // An empty tank that a transfer line brings 0.1 kg/s, and an engine that asks
    // 0.5 kg/s of it. Thirty steps a second, the tanks stepped after each feed step.
    let (tree, _, _) = super::super::make_two_node_tree();
    let dt_s = 1.0 / 30.0;
    let mut net = network(&[(TANK_A, 0.0), (TANK_B, 400.0)]);
    let transfer = TransferLineSpec {
        id: 1,
        from_tank: TANK_B,
        to_tank: TANK_A,
        max_flow_rate_kg_s: 1.0,
        power_w_per_kg_s: 0.0,
        bidirectional: false,
        requires_attachment: false,
        priority: 0,
    };
    let running = TransferLineState {
        commanded_rate_kg_s: 0.1,
        ..TransferLineState::default()
    };
    net.add_transfer_line(transfer, running).unwrap();
    let spec = FeedSystemSpec {
        lines: vec![super::line(1, TANK_A)],
        ..FeedSystemSpec::default()
    };
    let input = FeedInput {
        demands: &[ask(1, 0.5)],
        boost_bus_v: &[],
        jet_motive_kg_s: &[],
        crossfeed_open: &[],
        dt_s,
    };
    let mut burned_kg = 0.0;
    for step in 0..300 {
        let out = step_checked(&spec, &mut net, &input).unwrap();
        // The engine never gets the 0.5 kg/s, and it never sees a pressure.
        assert!(out[0].delivered_kg_s < 0.5, "step {step}: {:?}", out[0]);
        assert_eq!(out[0].pressure_pa, 0.0, "step {step}");
        burned_kg += out[0].delivered_kg_s * dt_s;
        let rail = |_| PowerRailState::nominal(28.0);
        net.step(dt_s, &tree, |_| DVec3::new(0.0, 0.0, 9.81), |_| None, rail)
            .unwrap();
    }
    // It burned what the transfer line brought in 10 s, less what is still in the tank.
    assert!(
        (burned_kg + mass(&net, TANK_A) - 1.0).abs() < 1.0e-12,
        "{burned_kg} kg"
    );
}

#[test]
fn lines_without_loss_share_what_is_left_by_what_they_ask() {
    // Two lines that lose nothing, on one tank at 100 kPa.
    let lossless = |id| FeedLineSpec {
        id,
        tank: TANK_A,
        loss_pa_per_kg_s2: 0.0,
    };
    let spec = FeedSystemSpec {
        lines: vec![lossless(1), lossless(2)],
        ..FeedSystemSpec::default()
    };
    let input = FeedInput {
        demands: &[ask(1, 0.75), ask(2, 0.25)],
        boost_bus_v: &[],
        jet_motive_kg_s: &[],
        crossfeed_open: &[],
        dt_s: DT_S,
    };
    // With fuel enough each engine gets what it asks at the tank's pressure.
    let mut net = network(&[(TANK_A, 400.0)]);
    let out = step_checked(&spec, &mut net, &input).unwrap();
    assert_eq!(out[0].delivered_kg_s, 0.75);
    assert_eq!(out[1].delivered_kg_s, 0.25);
    assert_eq!(out[0].pressure_pa, 100_000.0);
    assert_eq!(out[1].pressure_pa, 100_000.0);
    assert_eq!(mass(&net, TANK_A), 399.5);

    // With 0.125 kg left of the 0.5 kg asked in the step, a quarter of it: no pressure
    // holds a line without loss back, so each engine gets a quarter of what it asks.
    let mut net = network(&[(TANK_A, 0.125)]);
    let out = step_checked(&spec, &mut net, &input).unwrap();
    assert_eq!(out[0].delivered_kg_s, 0.1875);
    assert_eq!(out[1].delivered_kg_s, 0.0625);
    assert_eq!(out[0].pressure_pa, 0.0);
    assert_eq!(out[1].pressure_pa, 0.0);
    assert_eq!(mass(&net, TANK_A), 0.0);
    assert_eq!(step_checked(&spec, &mut net, &input).unwrap(), [NOTHING; 2]);
}
