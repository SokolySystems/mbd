//! How the tanks on one junction divide what its lines carry.

use glam::DVec3;
use mbd_core::PowerRailState;

use super::books::step_checked;
use super::{
    DEAD_V, DT_S, TANK_A, TANK_B, TANK_C, ask, close, feed_with, line, mass, network, system,
};
use crate::fluid::{CrossfeedSpec, FeedInput, FeedSystemSpec, TransferLineSpec, TransferLineState};

/// `system` with line 2 from tank B listed before line 1 from tank A.
fn system_listed_from_b() -> FeedSystemSpec {
    let mut spec = system();
    spec.lines.reverse();
    spec
}

#[test]
fn tank_that_runs_short_leaves_the_rest_to_the_other_at_its_pressure() {
    // Tank A holds 400 kg and tank B 0.01 kg at the same pressure, no pump runs, the
    // crossfeed is open and each engine asks 0.5 kg/s: 0.5 kg in the step.
    for spec in [system(), system_listed_from_b()] {
        let mut net = network(&[(TANK_A, 400.0), (TANK_B, 0.01)]);
        let asks = [ask(1, 0.5), ask(2, 0.5)];
        let out = feed_with(&spec, &mut net, &asks, [DEAD_V; 2], [0.0; 2], true).unwrap();
        // B gives its 0.01 kg and A the other 0.49 kg: both engines get all they ask.
        for engine in &out {
            assert_eq!(
                engine.delivered_kg_s, 0.5,
                "lines from {:?}",
                spec.lines[0].tank
            );
            assert!(close(engine.pressure_pa, 80_000.0));
        }
        assert_eq!(mass(&net, TANK_B), 0.0);
        assert!(close(mass(&net, TANK_A), 399.51));
    }
}

#[test]
fn three_tanks_at_one_pressure_give_equal_shares_as_far_as_each_holds_fuel() {
    // Three lines joined in a row, no pump, and 0.9 kg/s asked: 0.45 kg in the step.
    let spec = FeedSystemSpec {
        lines: vec![line(1, TANK_A), line(2, TANK_B), line(3, TANK_C)],
        crossfeeds: vec![
            CrossfeedSpec {
                line_a: 1,
                line_b: 2,
            },
            CrossfeedSpec {
                line_a: 2,
                line_b: 3,
            },
        ],
        ..FeedSystemSpec::default()
    };
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 0.01), (TANK_C, 0.2)]);
    let input = FeedInput {
        demands: &[ask(1, 0.25), ask(2, 0.25), ask(3, 0.4)],
        boost_bus_v: &[],
        jet_motive_kg_s: &[],
        crossfeed_open: &[true, true],
        dt_s: DT_S,
    };
    let out = step_checked(&spec, &mut net, &input).unwrap();
    // A third each would be 0.15 kg. B holds 0.01 kg, which leaves 0.22 kg each for the
    // others; C holds 0.2 kg, which leaves 0.24 kg for A.
    assert_eq!(out[0].delivered_kg_s, 0.25);
    assert_eq!(out[1].delivered_kg_s, 0.25);
    assert_eq!(out[2].delivered_kg_s, 0.4);
    assert_eq!(mass(&net, TANK_B), 0.0);
    assert_eq!(mass(&net, TANK_C), 0.0);
    assert!(close(mass(&net, TANK_A), 399.76));
}

#[test]
fn trickle_into_an_empty_tank_does_not_hold_back_the_full_one() {
    // As above, and a transfer line brings tank B 0.1 kg/s from a third tank. Thirty
    // steps a second for 100 s, the tanks stepped after each feed step.
    let (tree, _, _) = super::super::make_two_node_tree();
    let dt_s = 1.0 / 30.0;
    for spec in [system(), system_listed_from_b()] {
        let mut net = network(&[(TANK_A, 400.0), (TANK_B, 0.01), (TANK_C, 400.0)]);
        let transfer = TransferLineSpec {
            id: 1,
            from_tank: TANK_C,
            to_tank: TANK_B,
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
        let input = FeedInput {
            demands: &[ask(1, 0.5), ask(2, 0.5)],
            boost_bus_v: &[DEAD_V; 2],
            jet_motive_kg_s: &[0.0; 2],
            crossfeed_open: &[true],
            dt_s,
        };
        for step in 0..3000 {
            let out = step_checked(&spec, &mut net, &input).unwrap();
            let total_kg_s = out[0].delivered_kg_s + out[1].delivered_kg_s;
            assert_eq!(
                total_kg_s, 1.0,
                "step {step}, lines from {:?}",
                spec.lines[0].tank
            );
            let rail = |_| PowerRailState::nominal(28.0);
            net.step(dt_s, &tree, |_| DVec3::new(0.0, 0.0, 9.81), |_| None, rail)
                .unwrap();
        }
        // The engines burned 100 kg, 10 kg of it brought by the transfer line.
        let left_kg = mass(&net, TANK_A) + mass(&net, TANK_B);
        assert!((left_kg - 310.01).abs() < 1.0e-9, "{left_kg} kg left");
    }
}
