//! How the tanks on one junction divide what its lines carry.

use glam::DVec3;
use mbd_core::PowerRailState;

use super::books::step_checked;
use super::{
    DEAD_V, DT_S, LIVE_V, NOTHING, TANK_A, TANK_B, TANK_C, ask, boost_pump, close, feed, feed_with,
    line, mass, network, system,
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

#[test]
fn pascal_between_two_pumped_tanks_barely_moves_the_division() {
    // Both pumps run, the crossfeed is open, tank A stands at 100 000 Pa and tank B at
    // 99 999 Pa.
    for each_kg_s in [0.25, 0.5, 1.0] {
        let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
        net.tank_state_mut(TANK_B).unwrap().pressure_pa = 99_999.0;
        let asks = [ask(1, each_kg_s), ask(2, each_kg_s)];
        let out = feed(&mut net, &asks, [LIVE_V; 2], true).unwrap();

        // Both tanks feed one junction, so with flows a from A and b from B
        // 100 000 + 200 000 (1 - a²/4) = 99 999 + 200 000 (1 - b²/4): a² - b² is
        // 1 / 50 000, and a + b is what the engines ask.
        let apart_kg_s = 1.0 / (50_000.0 * 2.0 * each_kg_s);
        let from_a_kg_s = each_kg_s + apart_kg_s / 2.0;
        let from_b_kg_s = each_kg_s - apart_kg_s / 2.0;
        let junction_pa = 100_000.0 + 200_000.0 * (1.0 - from_a_kg_s * from_a_kg_s / 4.0);
        let loss_pa = 80_000.0 * each_kg_s * each_kg_s;
        // With the tanks at one pressure each would give half: 300 kPa - 50 kPa * each².
        let level_pa = 300_000.0 - 50_000.0 * each_kg_s * each_kg_s;
        for engine in &out {
            assert_eq!(engine.delivered_kg_s, each_kg_s);
            let shown_pa = engine.pressure_pa;
            assert!(close(shown_pa, junction_pa - loss_pa), "{shown_pa} Pa");
            assert!((shown_pa + loss_pa - level_pa).abs() < 1.0, "{shown_pa} Pa");
        }
        // A tank mass near 400 kg holds thirteen places, so twelve can be asked.
        let from_a_kg = 400.0 - mass(&net, TANK_A);
        let from_b_kg = 400.0 - mass(&net, TANK_B);
        assert!(
            (from_a_kg - from_a_kg_s * DT_S).abs() < 1.0e-12,
            "{from_a_kg} kg from A"
        );
        assert!(
            (from_b_kg - from_b_kg_s * DT_S).abs() < 1.0e-12,
            "{from_b_kg} kg from B"
        );
    }
}

#[test]
fn pumped_tank_and_a_higher_tank_without_pump_meet_on_the_pump_curve() {
    // Tank A at 100 kPa with its pump running reaches 300 kPa at no flow. Tank B has no
    // pump and stands at 250 kPa. The crossfeed is open.
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    net.tank_state_mut(TANK_B).unwrap().pressure_pa = 250_000.0;

    // 0.5 kg/s asked: A alone holds 100 kPa + 200 kPa * (1 - (0.5 / 2)²) = 287.5 kPa,
    // above B, which gives nothing. Each line loses 80 kPa * 0.25² = 5 kPa.
    let out = feed(
        &mut net,
        &[ask(1, 0.25), ask(2, 0.25)],
        [LIVE_V, DEAD_V],
        true,
    )
    .unwrap();
    assert!(
        close(out[0].pressure_pa, 282_500.0),
        "{} Pa",
        out[0].pressure_pa
    );
    assert!(
        close(out[1].pressure_pa, 282_500.0),
        "{} Pa",
        out[1].pressure_pa
    );
    assert!(close(mass(&net, TANK_A), 399.75));
    assert_eq!(mass(&net, TANK_B), 400.0);

    // 2 kg/s asked: A's pump has fallen to B's 250 kPa at 1 kg/s, since 100 kPa +
    // 200 kPa * (1 - (1 / 2)²) = 250 kPa, and B gives the other 1 kg/s at its pressure.
    // Each line loses 80 kPa * 1² = 80 kPa.
    let out = feed(
        &mut net,
        &[ask(1, 1.0), ask(2, 1.0)],
        [LIVE_V, DEAD_V],
        true,
    )
    .unwrap();
    assert_eq!(out[0].pressure_pa, 170_000.0);
    assert_eq!(out[1].pressure_pa, 170_000.0);
    assert!((mass(&net, TANK_A) - 399.25).abs() < 1.0e-12);
    assert!((mass(&net, TANK_B) - 399.5).abs() < 1.0e-12);
}

#[test]
fn tank_that_runs_dry_within_the_step_does_not_set_the_pressure() {
    // Tank A holds 0.01 kg behind a running pump, tank B is full and its pump is dead.
    let mut net = network(&[(TANK_A, 0.01), (TANK_B, 400.0)]);
    let out = feed(
        &mut net,
        &[ask(1, 0.5), ask(2, 0.5)],
        [LIVE_V, DEAD_V],
        true,
    )
    .unwrap();
    // A gives its 0.01 kg, B the other 0.49 kg, and the junction stands at B's 100 kPa.
    for engine in &out {
        assert_eq!(engine.delivered_kg_s, 0.5);
        assert!(
            close(engine.pressure_pa, 80_000.0),
            "{} Pa",
            engine.pressure_pa
        );
    }
    assert_eq!(mass(&net, TANK_A), 0.0);
    assert!(close(mass(&net, TANK_B), 399.51));

    // Empty, A stands idle behind the 300 kPa of its pump, and B's 100 kPa still set
    // the pressure.
    let asks = [ask(1, 0.5), ask(2, 0.5)];
    let out = feed(&mut net, &asks, [LIVE_V, DEAD_V], true).unwrap();
    assert_eq!(out[0].pressure_pa, 80_000.0);
    assert_eq!(out[1].pressure_pa, 80_000.0);
    assert_eq!(mass(&net, TANK_A), 0.0);
}

#[test]
fn motive_flow_of_a_jet_pump_is_not_moved_by_the_feed() {
    // The crossfeed is open and the pump in tank A holds the junction at 287.5 kPa.
    // The jet pump in tank B passes 0.05 kg/s and adds 20 kPa to B's 100 kPa, so B
    // gives nothing: the engine that works that jet pump is fed from A.
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let asks = [ask(1, 0.25), ask(2, 0.25)];
    let motive_kg_s = [0.0, 0.05];
    let out = feed_with(
        &system(),
        &mut net,
        &asks,
        [LIVE_V, DEAD_V],
        motive_kg_s,
        true,
    );
    let out = out.unwrap();
    assert!(
        close(out[1].pressure_pa, 282_500.0),
        "{} Pa",
        out[1].pressure_pa
    );
    // A loses what the engines burn and no more, and B gains nothing: moving the motive
    // fuel that came out of A and ends in B is left to the caller.
    assert!(close(mass(&net, TANK_A), 399.75));
    assert_eq!(mass(&net, TANK_B), 400.0);
}

#[test]
fn lines_on_one_tank_share_what_it_has_left() {
    // One tank with 0.1 kg left, two lines on it and no crossfeed; each engine asks
    // 0.5 kg/s. The lines are listed in either order.
    for ids in [[1, 2], [2, 1]] {
        let spec = FeedSystemSpec {
            lines: vec![line(ids[0], TANK_A), line(ids[1], TANK_A)],
            ..FeedSystemSpec::default()
        };
        let mut net = network(&[(TANK_A, 0.1)]);
        let input = FeedInput {
            demands: &[ask(1, 0.5), ask(2, 0.5)],
            boost_bus_v: &[],
            jet_motive_kg_s: &[],
            crossfeed_open: &[],
            dt_s: DT_S,
        };
        let out = step_checked(&spec, &mut net, &input).unwrap();
        // The 0.1 kg is 0.2 kg/s over the step: 0.1 kg/s for each line. Both engines
        // are short, so no pressure is left at either.
        assert!(close(out[0].delivered_kg_s, 0.1), "{out:?}");
        assert!(close(out[1].delivered_kg_s, 0.1), "{out:?}");
        assert_eq!(out[0], out[1]);
        assert_eq!(out[0].pressure_pa, 0.0);
        assert_eq!(mass(&net, TANK_A), 0.0);

        // Nothing is left: neither line gets fuel, and neither shows a pressure.
        let out = step_checked(&spec, &mut net, &input).unwrap();
        assert_eq!(out, [NOTHING; 2]);
    }
}

#[test]
fn lines_joined_through_a_tank_and_a_crossfeed_are_fed_as_one() {
    // Line 1 from tank A, whose pump runs; lines 2 and 3 from tank B, which has none.
    // The crossfeed joins lines 1 and 2, and line 3 meets line 2 at tank B.
    let spec = FeedSystemSpec {
        lines: vec![line(3, TANK_B), line(2, TANK_B), line(1, TANK_A)],
        boost_pumps: vec![boost_pump(TANK_A)],
        crossfeeds: vec![CrossfeedSpec {
            line_a: 1,
            line_b: 2,
        }],
        ..FeedSystemSpec::default()
    };
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    let mut input = FeedInput {
        demands: &[ask(1, 0.25), ask(2, 0.25), ask(3, 0.25)],
        boost_bus_v: &[LIVE_V],
        jet_motive_kg_s: &[],
        crossfeed_open: &[true],
        dt_s: DT_S,
    };
    let out = step_checked(&spec, &mut net, &input).unwrap();
    // Tank A stands higher and gives the 0.75 kg/s alone, at 100 kPa + 200 kPa *
    // (1 - (0.75 / 2)²) = 271.875 kPa. Each line loses 80 kPa * 0.25² = 5 kPa.
    for engine in &out {
        assert_eq!(engine.delivered_kg_s, 0.25);
        assert!(close(engine.pressure_pa, 266_875.0), "{engine:?}");
    }
    assert!(close(mass(&net, TANK_A), 399.625));
    assert_eq!(mass(&net, TANK_B), 400.0);

    // Crossfeed closed: lines 2 and 3 are back on tank B's 100 kPa, 95 kPa at the
    // engine, and line 1 has tank A alone: 100 kPa + 200 kPa * (1 - (0.25 / 2)²) - 5 kPa.
    input.crossfeed_open = &[false];
    let out = step_checked(&spec, &mut net, &input).unwrap();
    assert!(close(out[0].pressure_pa, 95_000.0));
    assert!(close(out[1].pressure_pa, 95_000.0));
    assert!(close(out[2].pressure_pa, 291_875.0));
    assert!(close(mass(&net, TANK_A), 399.5));
    assert!(close(mass(&net, TANK_B), 399.75));
}
