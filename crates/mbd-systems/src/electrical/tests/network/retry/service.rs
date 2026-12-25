use super::*;

/// Branches, terminals and load of the unheld balanced network used as base fixture.
fn unheld_fixture() -> (Vec<BranchSpec>, Vec<SourceTerminal>, Vec<NetworkLoad>) {
    let branches = vec![
        tie(1, 1, 2, 0.002, BranchKind::Link),
        tie(2, 2, 3, 0.02, BranchKind::OneWay),
        tie(3, 3, 1, 0.02, BranchKind::OneWay),
        feeder(4, 1, 0.0),
        feeder(5, 3, 0.0),
        feeder(6, 1, 0.0),
        feeder(7, 3, 0.01),
    ];
    let motor = SourceTerminal {
        limit_a: 0.0,
        ..source(5, 24.0, 0.025)
    };
    let terminals = vec![
        limited(4, 28.5, 0.01, 100.0),
        motor,
        limited(6, 24.0, 0.05, SourceTerminal::NO_LIMIT_A),
    ];
    let loads = vec![consumer(
        3,
        7,
        LoadLaw::Current {
            ampere: 100.0,
            least_v: 18.0,
        },
    )];
    (branches, terminals, loads)
}

/// Asserts that `net` matches `before` bit-for-bit across all branch states.
#[track_caller]
fn assert_network_unchanged(net: &ElectricalNetwork, before: &ElectricalNetwork) {
    assert_eq!(net, before);
    for ((spec, state), (old_spec, old_state)) in net.branches().iter().zip(before.branches()) {
        assert_eq!(spec, old_spec);
        assert_eq!(state.closed, old_state.closed);
        assert_eq!(state.current_a.to_bits(), old_state.current_a.to_bits());
    }
}

#[test]
fn retry_dropping_fed_standby_load_returns_first_error_unchanged() {
    let (mut branches, mut terminals, mut loads) = unheld_fixture();
    branches.extend([
        feeder(8, 4, 0.0),
        feeder(9, 4, 0.0),
        feeder(10, 4, 0.0),
        tie(11, 3, 4, 0.001, BranchKind::OneWay),
    ]);
    terminals.extend([
        limited(8, 30.0, 0.01, 25.0),
        limited(9, 25.000_000_000_005, 0.0001, SourceTerminal::NO_LIMIT_A),
    ]);
    loads.push(consumer(
        4,
        10,
        LoadLaw::Current {
            ampere: 25.000_000_03,
            least_v: 25.0,
        },
    ));
    let mut net = network(&[1, 2, 3, 4], &branches);
    let mut seed_loads = loads.clone();
    seed_loads[0].law = LoadLaw::Current {
        ampere: 50.0,
        least_v: 18.0,
    };
    seed_loads[1].law = LoadLaw::Current {
        ampere: 10.0,
        least_v: 25.0,
    };
    let seeded = net.solve(&terminals, &seed_loads).unwrap();
    assert!(seeded.load_power_w.iter().all(|&p| p > 0.0));
    assert!(
        net.branches()
            .iter()
            .any(|(_, state)| state.current_a != 0.0)
    );
    let before = net.clone();
    let err = net.solve(&terminals, &loads).unwrap_err();
    assert_eq!(
        err,
        SystemsError::Rejected {
            detail: String::from("the network did not settle in 240 steps"),
        }
    );
    assert_network_unchanged(&net, &before);
}

#[test]
fn retry_dropping_fed_priority_loads_returns_first_error_unchanged() {
    let (mut branches, mut terminals, mut loads) = unheld_fixture();
    branches.extend([
        feeder(8, 4, 0.0),
        feeder(9, 4, 0.0),
        feeder(10, 4, 0.0),
        feeder(11, 4, 0.0),
    ]);
    terminals.push(limited(8, 28.0, 0.01, 25.0));
    loads.extend([
        consumer(
            4,
            9,
            LoadLaw::Current {
                ampere: 5.0,
                least_v: 18.0,
            },
        ),
        consumer(
            4,
            10,
            LoadLaw::Current {
                ampere: 5.0,
                least_v: 18.0,
            },
        ),
        consumer(
            4,
            11,
            LoadLaw::Current {
                ampere: 25.000_000_012_5,
                least_v: 16.0,
            },
        ),
    ]);
    let mut net = network(&[1, 2, 3, 4], &branches);
    let mut seed_loads = loads.clone();
    seed_loads[0].law = LoadLaw::Current {
        ampere: 50.0,
        least_v: 18.0,
    };
    seed_loads[3].law = LoadLaw::Current {
        ampere: 5.0,
        least_v: 16.0,
    };
    let seeded = net.solve(&terminals, &seed_loads).unwrap();
    assert!(seeded.load_power_w.iter().all(|&p| p > 0.0));
    assert!(
        net.branches()
            .iter()
            .any(|(_, state)| state.current_a != 0.0)
    );
    let before = net.clone();
    let err = net.solve(&terminals, &loads).unwrap_err();
    assert_eq!(
        err,
        SystemsError::Rejected {
            detail: String::from("the network did not settle in 240 steps"),
        }
    );
    assert_network_unchanged(&net, &before);
}

#[test]
fn retry_succeeds_when_off_loads_sit_on_dead_bus_bar() {
    let (mut branches, terminals, mut loads) = unheld_fixture();
    branches.extend([feeder(8, 4, 0.0), feeder(9, 4, 0.0)]);
    loads.extend([
        consumer(
            4,
            8,
            LoadLaw::Current {
                ampere: 5.0,
                least_v: 18.0,
            },
        ),
        consumer(
            4,
            9,
            LoadLaw::Current {
                ampere: 5.0,
                least_v: 30.0,
            },
        ),
    ]);
    let mut net = network(&[1, 2, 3, 4], &branches);
    let solution = net.solve(&terminals, &loads).unwrap();
    assert!(solution.settled);
    assert_eq!(volt(&solution, 4), 0.0);
    assert_close(solution.load_power_w[0], 2300.0, 1e-5);
    assert_eq!(solution.load_power_w[1], 0.0);
    assert_eq!(solution.load_power_w[2], 0.0);
    assert_kirchhoff(&net);
}

#[test]
fn retry_succeeds_when_off_loads_sit_behind_open_feeders() {
    let (mut branches, terminals, mut loads) = unheld_fixture();
    branches.extend([feeder(8, 1, 0.0), feeder(9, 1, 0.0)]);
    loads.extend([
        consumer(
            1,
            8,
            LoadLaw::Current {
                ampere: 5.0,
                least_v: 18.0,
            },
        ),
        consumer(
            1,
            9,
            LoadLaw::Current {
                ampere: 5.0,
                least_v: 30.0,
            },
        ),
    ]);
    let mut net = network(&[1, 2, 3], &branches);
    net.set_closed(BranchId(8), false).unwrap();
    net.set_closed(BranchId(9), false).unwrap();
    let solution = net.solve(&terminals, &loads).unwrap();
    assert!(solution.settled);
    assert_close(solution.load_power_w[0], 2300.0, 1e-5);
    assert_eq!(solution.load_power_w[1], 0.0);
    assert_eq!(solution.load_power_w[2], 0.0);
    assert_kirchhoff(&net);
}

/// Builds `U` plus separate bus 4 carrying a 26 V, 1 ohm, 25 A generator and a 1 A load.
fn load_end_case(
    feeder_ohm: f64,
    least_v: f64,
) -> (ElectricalNetwork, Vec<SourceTerminal>, Vec<NetworkLoad>) {
    let (mut branches, mut terminals, mut loads) = unheld_fixture();
    branches.extend([feeder(8, 4, 0.0), feeder(9, 4, feeder_ohm)]);
    terminals.push(limited(8, 26.0, 1.0, 25.0));
    loads.push(consumer(
        4,
        9,
        LoadLaw::Current {
            ampere: 1.0,
            least_v,
        },
    ));
    (network(&[1, 2, 3, 4], &branches), terminals, loads)
}

#[test]
fn retry_below_cutoff_at_load_end_returns_first_error_unchanged() {
    for (feeder_ohm, least_v) in [
        (25.000_000_000_01, 1e-12),
        (25.0, 1e-12),
        (24.999_999_000_01, 1e-6),
    ] {
        let (mut net, terminals, loads) = load_end_case(feeder_ohm, least_v);
        let mut seed_loads = loads.clone();
        seed_loads[0].law = LoadLaw::Current {
            ampere: 50.0,
            least_v: 18.0,
        };
        seed_loads[1].law = LoadLaw::Current {
            ampere: 0.5,
            least_v,
        };
        let seeded = net.solve(&terminals, &seed_loads).unwrap();
        assert!(seeded.load_power_w.iter().all(|&p| p > 0.0));
        assert!(
            net.branches()
                .iter()
                .any(|(_, state)| state.current_a != 0.0)
        );
        let before = net.clone();
        let err = net.solve(&terminals, &loads).unwrap_err();
        assert_eq!(
            err,
            SystemsError::Rejected {
                detail: String::from("the network did not settle in 208 steps"),
            }
        );
        assert_network_unchanged(&net, &before);
    }
}

#[test]
fn retry_control_at_load_end_still_succeeds() {
    let (mut net, terminals, loads) = load_end_case(24.0, 1.0);
    let solution = net.solve(&terminals, &loads).unwrap();
    assert!(solution.settled);
    assert_close(volt(&solution, 4), 25.0, 1e-9);
    assert_close(solution.load_power_w[0], 2300.0, 1e-5);
    assert_close(solution.load_power_w[1], 1.0, 1e-9);
    assert_kirchhoff(&net);
}

#[test]
fn retry_succeeds_with_fed_zero_demand_load_beside_ring() {
    let (branches, terminals, loads) = super::one_way_ring(100.0, 100.0);
    let mut br = branches.to_vec();
    br.extend([feeder(9, 1, 0.0), feeder(10, 1, 0.0)]);
    let mut lds = loads.to_vec();
    lds.extend([
        consumer(
            1,
            9,
            LoadLaw::Current {
                ampere: 0.0,
                least_v: 10.0,
            },
        ),
        consumer(
            1,
            10,
            LoadLaw::Power {
                watt: 0.0,
                least_v: 10.0,
            },
        ),
    ]);
    let mut net = network(&[1, 2, 3, 4], &br);
    let solution = net.solve(&terminals, &lds).unwrap();
    assert!(solution.settled);
    assert_close(volt(&solution, 1), 25.0, 1e-5);
    assert_close(solution.load_power_w[0], 2500.0, 1e-5);
    assert_eq!(solution.load_power_w[1], 0.0);
    assert_eq!(solution.load_power_w[2], 0.0);
    assert_kirchhoff(&net);
}
