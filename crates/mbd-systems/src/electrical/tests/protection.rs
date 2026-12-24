use crate::electrical::{
    BranchId, BranchKind, BranchSpec, BreakerSpec, BreakerState, BusId, ContactorSpec,
    ContactorState, ElectricalNetwork, SourceTerminal, pull_breaker, reset_breaker, step_breaker,
    step_contactor,
};
use crate::error::SystemsError;

/// A breaker of 10 A whose heat time of 32 s makes every figure below exact in binary.
fn breaker() -> BreakerSpec {
    BreakerSpec {
        branch: BranchId(1),
        rating_a: 10.0,
        heat_time_s: 32.0,
    }
}

/// A contactor that pulls in at 18 V and falls out below 8 V.
fn contactor() -> ContactorSpec {
    ContactorSpec {
        branch: BranchId(2),
        pull_in_v: 18.0,
        drop_out_v: 8.0,
    }
}

#[test]
fn new_breaker_is_closed_and_cold() {
    let state = BreakerState::default();
    assert!(state.closed);
    assert!(!state.tripped);
    assert_eq!(state.heat, 0.0);
}

#[test]
fn breaker_carries_its_rating_for_ever() {
    let spec = breaker();
    for current_a in [10.0, 4.0, 0.0] {
        let mut state = BreakerState::default();
        for _ in 0..1000 {
            // At the rating the heat moves by (1 - 1) = 0; below it, it would fall and
            // is held at zero.
            assert!(!step_breaker(&spec, &mut state, current_a, 0.5).unwrap());
        }
        assert_eq!(state.heat, 0.0);
        assert!(state.closed);
    }
}

#[test]
fn overloaded_breaker_trips_at_its_closed_form_time() {
    let spec = breaker();
    let mut state = BreakerState::default();
    // 30 A on 10 A is three times the rating: the heat rises by (9 - 1) / 32 s = 0.25
    // each second, 0.125 each half second, and a cold breaker trips after
    // 32 s / 8 = 4 s, on the eighth step.
    for step in 1..8 {
        assert!(!step_breaker(&spec, &mut state, 30.0, 0.5).unwrap());
        assert_eq!(state.heat, 0.125 * f64::from(step));
        assert!(state.closed);
    }
    assert!(step_breaker(&spec, &mut state, 30.0, 0.5).unwrap());
    assert_eq!(state.heat, 1.0);
    assert!(!state.closed);
    assert!(state.tripped);
}

#[test]
fn tripped_breaker_stays_out_cools_and_trips_again_when_reset_hot() {
    let spec = breaker();
    let mut state = BreakerState {
        closed: false,
        tripped: true,
        heat: 1.0,
    };
    // Open, it carries nothing whatever the host says, and cools by 1 / 32 s:
    // 0.25 in 8 s.
    for _ in 0..16 {
        assert!(!step_breaker(&spec, &mut state, 30.0, 0.5).unwrap());
        assert!(!state.closed);
        assert!(state.tripped);
    }
    assert_eq!(state.heat, 0.75);
    reset_breaker(&mut state);
    assert!(state.closed);
    assert!(!state.tripped);
    assert_eq!(state.heat, 0.75);
    // Back on the same overload it has only 0.25 to go: two half seconds.
    assert!(!step_breaker(&spec, &mut state, 30.0, 0.5).unwrap());
    assert_eq!(state.heat, 0.875);
    assert!(step_breaker(&spec, &mut state, 30.0, 0.5).unwrap());
    assert!(state.tripped);
}

#[test]
fn tripped_breaker_cannot_be_held_closed() {
    let spec = breaker();
    // A host that writes `closed` without a reset does not bring it back.
    let mut state = BreakerState {
        closed: true,
        tripped: true,
        heat: 0.5,
    };
    assert!(!step_breaker(&spec, &mut state, 5.0, 0.5).unwrap());
    assert!(!state.closed);
    assert!(state.tripped);
}

#[test]
fn pulled_breaker_is_open_without_being_tripped() {
    let spec = breaker();
    let mut state = BreakerState::default();
    pull_breaker(&mut state);
    assert!(!state.closed);
    assert!(!state.tripped);
    // Pulled, it does not heat.
    assert!(!step_breaker(&spec, &mut state, 30.0, 0.5).unwrap());
    assert_eq!(state.heat, 0.0);
    reset_breaker(&mut state);
    assert!(state.closed);
}

#[test]
fn breaker_cools_under_its_rating_and_not_below_cold() {
    let spec = breaker();
    let mut state = BreakerState {
        heat: 0.5,
        ..BreakerState::default()
    };
    // 5 A is half the rating: the heat moves by 4 s / 32 s * (0.25 - 1) = -0.09375.
    assert!(!step_breaker(&spec, &mut state, 5.0, 4.0).unwrap());
    assert_eq!(state.heat, 0.40625);
    assert!(!step_breaker(&spec, &mut state, 5.0, 1000.0).unwrap());
    assert_eq!(state.heat, 0.0);
}

#[test]
fn short_trips_a_breaker_in_one_step_whatever_its_sign() {
    let spec = breaker();
    // The largest current there is still only trips it: the heat stays a number.
    for current_a in [1000.0, -1000.0, f64::MAX] {
        let mut state = BreakerState::default();
        assert!(step_breaker(&spec, &mut state, current_a, 0.5).unwrap());
        assert_eq!(state.heat, 1.0);
        assert!(state.tripped);
    }
}

#[test]
fn breaker_step_without_length_changes_nothing() {
    let spec = breaker();
    let mut state = BreakerState {
        heat: 0.5,
        ..BreakerState::default()
    };
    let before = state;
    assert!(!step_breaker(&spec, &mut state, 1000.0, 0.0).unwrap());
    assert_eq!(state, before);
}

#[test]
fn breaker_gives_the_same_bits_twice() {
    let spec = breaker();
    let run = || {
        let mut state = BreakerState::default();
        let mut heats = Vec::new();
        for step in 0..40 {
            let current_a = 3.0 + 0.7 * f64::from(step);
            step_breaker(&spec, &mut state, current_a, 0.3).unwrap();
            heats.push(state.heat.to_bits());
        }
        (heats, state)
    };
    assert_eq!(run(), run());
}

#[test]
fn breaker_refuses_bad_input_and_changes_nothing() {
    let good = breaker();
    let mut state = BreakerState {
        heat: 0.5,
        ..BreakerState::default()
    };
    let before = state;
    let refused = |result: Result<bool, SystemsError>| {
        matches!(result, Err(SystemsError::InvalidParameter { .. }))
    };
    for rating_a in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let spec = BreakerSpec { rating_a, ..good };
        assert!(refused(step_breaker(&spec, &mut state, 5.0, 0.5)));
    }
    for heat_time_s in [0.0, -1.0, f64::NAN] {
        let spec = BreakerSpec {
            heat_time_s,
            ..good
        };
        assert!(refused(step_breaker(&spec, &mut state, 5.0, 0.5)));
    }
    for current_a in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(refused(step_breaker(&good, &mut state, current_a, 0.5)));
    }
    for dt_s in [-0.5, f64::NAN, f64::INFINITY] {
        assert!(refused(step_breaker(&good, &mut state, 5.0, dt_s)));
    }
    assert_eq!(state, before);
    for heat in [-0.1, 1.1, f64::NAN] {
        let mut odd = BreakerState { heat, ..before };
        assert!(refused(step_breaker(&good, &mut odd, 5.0, 0.5)));
    }
}

#[test]
fn contactor_pulls_in_holds_through_a_sag_and_drops_out() {
    let spec = contactor();
    let mut state = ContactorState::default();
    assert!(!state.closed);
    // Just under the pull-in voltage it stays open; at it, it closes.
    step_contactor(&spec, &mut state, 17.9, true).unwrap();
    assert!(!state.closed);
    step_contactor(&spec, &mut state, 18.0, true).unwrap();
    assert!(state.closed);
    // Closed, it holds down to the drop-out voltage, far under what closed it.
    for coil_v in [12.0, 8.0] {
        step_contactor(&spec, &mut state, coil_v, true).unwrap();
        assert!(state.closed);
    }
    step_contactor(&spec, &mut state, 7.9, true).unwrap();
    assert!(!state.closed);
    // Once out, the voltage that held it does not bring it back.
    step_contactor(&spec, &mut state, 12.0, true).unwrap();
    assert!(!state.closed);
}

#[test]
fn contactor_without_its_command_is_open() {
    let spec = contactor();
    let mut state = ContactorState { closed: true };
    step_contactor(&spec, &mut state, 28.0, false).unwrap();
    assert!(!state.closed);
    step_contactor(&spec, &mut state, 28.0, false).unwrap();
    assert!(!state.closed);
}

#[test]
fn contactor_with_equal_voltages_has_no_hysteresis() {
    let spec = ContactorSpec {
        drop_out_v: 18.0,
        ..contactor()
    };
    let mut state = ContactorState::default();
    step_contactor(&spec, &mut state, 18.0, true).unwrap();
    assert!(state.closed);
    step_contactor(&spec, &mut state, 17.9, true).unwrap();
    assert!(!state.closed);
}

#[test]
fn contactor_refuses_bad_input_and_changes_nothing() {
    let good = contactor();
    let mut state = ContactorState { closed: true };
    let refused = |result: Result<(), SystemsError>| {
        matches!(result, Err(SystemsError::InvalidParameter { .. }))
    };
    for (pull_in_v, drop_out_v) in [
        (0.0, 0.0),
        (f64::NAN, 8.0),
        (18.0, -1.0),
        (18.0, 18.5),
        (18.0, f64::NAN),
    ] {
        let spec = ContactorSpec {
            pull_in_v,
            drop_out_v,
            ..good
        };
        assert!(refused(step_contactor(&spec, &mut state, 28.0, false)));
    }
    for coil_v in [f64::NAN, f64::INFINITY] {
        assert!(refused(step_contactor(&good, &mut state, coil_v, false)));
    }
    assert!(state.closed);
}

/// Eight steps of a contactor of 0.005 ohm with its coil on the bus bar it loads,
/// 20 V behind 0.05 ohm, and an armature of 0.025 ohm at rest behind it: the voltage
/// of the coil and whether the contactor is closed after each.
fn weak_start(drop_out_v: f64) -> Vec<(f64, bool)> {
    let spec = ContactorSpec {
        drop_out_v,
        ..contactor()
    };
    let mut net = ElectricalNetwork::new();
    net.add_bus(BusId(1)).unwrap();
    net.add_bus(BusId(2)).unwrap();
    let tie = BranchSpec {
        id: spec.branch,
        from: BusId(1),
        to: BusId(2),
        resistance_ohm: 0.005,
        kind: BranchKind::Link,
    };
    net.add_branch(tie, false).unwrap();
    for (branch, bus) in [(3, 1), (4, 2)] {
        net.add_branch(BranchSpec::feeder(BranchId(branch), BusId(bus), 0.0), true)
            .unwrap();
    }
    let source = SourceTerminal {
        branch: BranchId(3),
        open_circuit_v: 20.0,
        resistance_ohm: 0.05,
        limit_a: SourceTerminal::NO_LIMIT_A,
        accepts_current: true,
    };
    let armature = SourceTerminal {
        branch: BranchId(4),
        open_circuit_v: 0.0,
        resistance_ohm: 0.025,
        limit_a: 0.0,
        accepts_current: true,
    };
    let mut state = ContactorState::default();
    let mut seen = Vec::new();
    for _ in 0..8 {
        let solution = net.solve(&[source, armature], &[]).unwrap();
        let coil_v = solution.voltage_v(BusId(1)).unwrap();
        step_contactor(&spec, &mut state, coil_v, true).unwrap();
        net.set_closed(spec.branch, state.closed).unwrap();
        seen.push((coil_v, state.closed));
    }
    seen
}

#[test]
fn contactor_that_starves_its_own_coil_chatters_once_in_each_step() {
    // Open, the coil has 20 V and pulls in at 18 V. Closed, 20 V round 0.08 ohm leave
    // 7.5 V on it, below the 8 V at which it falls out.
    for (step, (coil_v, closed)) in weak_start(8.0).into_iter().enumerate() {
        let (expected_v, expected) = if step % 2 == 0 {
            (20.0, true)
        } else {
            (7.5, false)
        };
        assert!((coil_v - expected_v).abs() < 1e-12, "{coil_v} V");
        assert_eq!(closed, expected);
    }
    // One that falls out below 7 V holds at the same 7.5 V.
    assert!(weak_start(7.0).into_iter().all(|(_, closed)| closed));
}
