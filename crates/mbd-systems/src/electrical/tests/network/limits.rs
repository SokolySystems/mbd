use super::*;

/// Two generators of 28.5 V and 28 V behind 0.002 ohm with the limits `limit_a`, each
/// on its own bus bar and through a one-way link of 0.005 ohm to bus 3.
fn two_generators(limit_a: [f64; 2]) -> (ElectricalNetwork, [SourceTerminal; 2]) {
    let net = network(
        &[1, 2, 3],
        &[
            feeder(1, 1, 0.0),
            feeder(2, 2, 0.0),
            tie(4, 1, 3, 0.005, BranchKind::OneWay),
            tie(5, 2, 3, 0.005, BranchKind::OneWay),
            feeder(6, 3, 0.0),
            feeder(7, 3, 0.0),
        ],
    );
    let terminals = [
        limited(1, 28.5, 0.002, limit_a[0]),
        limited(2, 28.0, 0.002, limit_a[1]),
    ];
    (net, terminals)
}

fn drawing(ampere: f64) -> LoadLaw {
    LoadLaw::Current {
        ampere,
        least_v: 10.0,
    }
}

#[test]
fn second_generator_carries_what_the_first_at_its_limit_leaves() {
    let (mut net, terminals) = two_generators([100.0, 300.0]);
    let loads = [consumer(3, 6, drawing(150.0))];
    let solution = net.solve(&terminals, &loads).unwrap();
    // The higher one gives its 100 A and the other the 50 A that are missing:
    // 28 V less 0.1 V in the machine and 0.25 V in its link.
    assert_eq!(solution.terminal_current_a[0], 100.0);
    assert_close(solution.terminal_current_a[1], 50.0, 1e-9);
    assert_close(volt(&solution, 2), 27.9, 1e-12);
    assert_close(volt(&solution, 3), 27.65, 1e-12);
    // The first is pulled down to where its link carries the 100 A.
    assert_close(volt(&solution, 1), 28.15, 1e-12);
}

#[test]
fn two_generators_at_their_limits_leave_the_rest_to_a_battery() {
    let (mut net, [first, second]) = two_generators([100.0, 80.0]);
    let battery = source(7, 24.0, 0.02);
    let loads = [consumer(3, 6, drawing(230.0))];
    let solution = net.solve(&[first, second, battery], &loads).unwrap();
    // 230 A less 100 A and 80 A leave 50 A for the battery on bus 3: 23 V, and each
    // generator above that by what its link loses.
    assert_eq!(solution.terminal_current_a[..2], [100.0, 80.0]);
    assert_close(solution.terminal_current_a[2], 50.0, 1e-9);
    assert_close(volt(&solution, 3), 23.0, 1e-12);
    assert_close(volt(&solution, 1), 23.5, 1e-12);
    assert_close(volt(&solution, 2), 23.4, 1e-12);
    // The same terminals in another order give the same bus bars to the bit.
    let turned = net.solve(&[battery, second, first], &loads).unwrap();
    assert_eq!(turned.bus_voltage_v, solution.bus_voltage_v);
    // Without the battery nothing holds 230 A: the load goes, the lower generator
    // stands behind a link that holds back, and none of them gives anything.
    let solution = net.solve(&[first, second], &loads).unwrap();
    assert_eq!(solution.load_power_w, [0.0]);
    assert_eq!(solution.terminal_current_a, [0.0, 0.0]);
    assert_close(volt(&solution, 1), 28.5, 1e-9);
    assert_close(volt(&solution, 2), 28.0, 1e-9);
    assert_eq!(ampere(&solution, 5), 0.0);
}

#[test]
fn generator_at_its_limit_and_a_starting_battery_share_a_bus() {
    // Bus 1 with a generator of 300 A, bus 2 with a battery of 24 V behind 0.02 ohm
    // and a starter at rest of 0.025 ohm, both linked one way to bus 3, which draws
    // 400 A.
    let mut net = network(
        &[1, 2, 3],
        &[
            feeder(1, 1, 0.0),
            feeder(2, 2, 0.0),
            feeder(3, 2, 0.0),
            tie(4, 1, 3, 0.005, BranchKind::OneWay),
            tie(5, 2, 3, 0.005, BranchKind::OneWay),
            feeder(6, 3, 0.0),
        ],
    );
    let starter = SourceTerminal {
        limit_a: 0.0,
        ..source(3, 0.0, 0.025)
    };
    let terminals = [
        limited(1, 28.5, 0.01, 300.0),
        source(2, 24.0, 0.02),
        starter,
    ];
    let solution = net
        .solve(&terminals, &[consumer(3, 6, drawing(400.0))])
        .unwrap();
    // The generator gives its 300 A and bus 2 the other 100 A, so both links carry.
    // At bus 2: (24 - V) / 0.02 = V / 0.025 + 100, V = 1100 / 90.
    let start_v = 1100.0 / 90.0;
    assert_eq!(solution.terminal_current_a[0], 300.0);
    assert_close(volt(&solution, 2), start_v, 1e-12);
    assert_close(ampere(&solution, 5), 100.0, 1e-9);
    assert_close(ampere(&solution, 4), 300.0, 1e-9);
    assert_close(volt(&solution, 3), start_v - 0.5, 1e-12);
    assert_close(volt(&solution, 1), start_v - 0.5 + 1.5, 1e-12);
    assert_close(solution.terminal_current_a[2], -start_v / 0.025, 1e-9);
}

/// Checks Kirchhoff's current law at every bus bar of `net`.
#[track_caller]
pub(super) fn assert_kirchhoff(net: &ElectricalNetwork) {
    for &bus in net.buses() {
        let mut left_a = 0.0;
        let mut size_a = 0.0;
        for (spec, state) in net.branches() {
            let into = if spec.is_feeder() {
                -f64::from(spec.from == bus) * state.current_a
            } else if spec.to == bus {
                state.current_a
            } else if spec.from == bus {
                -state.current_a
            } else {
                0.0
            };
            left_a += into;
            size_a += into.abs();
        }
        assert!(
            left_a.abs() <= 1e-9 * size_a + 1e-12,
            "bus {} leaves {left_a} A of {size_a} A",
            bus.0
        );
    }
}

/// Branches of a generator on bus 1, a battery on bus 2, a link 1-3, one-way links
/// 2->3 and 1->2, and a load feeder on bus 1.
fn balanced_branches(link_ohm: f64, one_way_ohm: f64) -> [BranchSpec; 6] {
    [
        feeder(1, 1, 0.0),
        feeder(2, 2, 0.0),
        tie(3, 1, 3, link_ohm, BranchKind::Link),
        tie(4, 2, 3, one_way_ohm, BranchKind::OneWay),
        tie(5, 1, 2, one_way_ohm, BranchKind::OneWay),
        feeder(6, 1, 0.0),
    ]
}

#[test]
fn load_of_just_the_limit_of_a_generator_is_solved_beside_a_battery() {
    // The generator has no spare current. A battery sending positive current would
    // stand below its emf and feed a generator bus already at or above its knee,
    // which lies above the battery emf. Thus the battery exchanges no current; with
    // no net current in the ties, positive resistance rules out circulation, so all
    // three bus bars equal `battery_v` and the load stays on.
    for ampere in [25.0, 50.0, 100.0] {
        for battery_v in [22.5, 24.0, 25.2] {
            for battery_ohm in [0.01, 0.02, 0.03] {
                for (link_ohm, one_way_ohm) in [(0.01, 0.001), (0.005, 0.002), (0.002, 0.005)] {
                    let branches = balanced_branches(link_ohm, one_way_ohm);
                    let terminals = [
                        limited(1, 28.0, 0.01, ampere),
                        source(2, battery_v, battery_ohm),
                    ];
                    let loads = [consumer(1, 6, drawing(ampere))];
                    for (buses, br) in orders(&[1, 2, 3], &branches) {
                        let mut net = network(&buses, &br);
                        let solution = net.solve(&terminals, &loads).unwrap_or_else(|error| {
                            panic!("{ampere} A, {battery_v} V, {buses:?}: {error}")
                        });
                        for bus in [1, 2, 3] {
                            assert_close(volt(&solution, bus), battery_v, 1e-7);
                        }
                        assert_close(solution.terminal_current_a[0], ampere, 2e-9);
                        assert!(solution.terminal_current_a[1].abs() <= 2e-7);
                        assert_close(solution.load_power_w[0], ampere * battery_v, 1e-6);
                        assert_kirchhoff(&net);
                    }
                }
            }
        }
    }
}

#[test]
fn loads_at_and_near_the_limit_of_a_generator_are_answered() {
    let branches = balanced_branches(0.01, 0.001);
    let terminals = [limited(1, 28.0, 0.01, 25.0), source(2, 24.0, 0.02)];
    let near = [
        20.0,
        24.9,
        24.999,
        24.999_999,
        25.0 * (1.0 - 1e-12),
        25.0 * (1.0 - 1e-14),
        25.0 * (1.0 - 2e-16),
        25.0,
        25.0 * (1.0 + 2e-16),
        25.0 * (1.0 + 1e-14),
        25.0 * (1.0 + 1e-12),
        25.000_001,
        25.001,
        25.1,
        30.0,
    ];
    for load_a in near {
        let (v1, v2, v3, bat_a) = if load_a < 25.0 {
            let delta = 25.0 - load_a;
            let v2 = 24.0 + delta * 0.02;
            let v1 = v2 + delta * 0.001;
            (v1, v2, v1, -delta)
        } else if load_a == 25.0 {
            (24.0, 24.0, 24.0, 0.0)
        } else {
            let delta = load_a - 25.0;
            let v2 = 24.0 - delta * 0.02;
            let v3 = v2 - delta * 0.001;
            let v1 = v3 - delta * 0.01;
            (v1, v2, v3, delta)
        };
        let loads = [consumer(1, 6, drawing(load_a))];
        for (buses, br) in orders(&[1, 2, 3], &branches) {
            let mut net = network(&buses, &br);
            let solution = net.solve(&terminals, &loads).unwrap();
            assert_close(volt(&solution, 1), v1, 1e-6);
            assert_close(volt(&solution, 2), v2, 1e-6);
            assert_close(volt(&solution, 3), v3, 1e-6);
            assert_close(solution.terminal_current_a[0], 25.0, 1e-6);
            assert_close(solution.terminal_current_a[1], bat_a, 1e-6);
            assert_close(solution.load_power_w[0], load_a * v1, 1e-4);
            assert_kirchhoff(&net);
        }
    }
}

#[test]
fn balanced_unheld_buses_settle_cleanly() {
    // Multi-bus unheld group with internal tie drops between a limited source and a
    // load on another bus, beside a full battery and a turning motor. Bus 3 may sit
    // anywhere from 21.8 V (at the standby) to 24.0 V (at the motor) with the same
    // internal drops across ties 1-2 and 2-3.
    let branches = [
        tie(1, 1, 2, 0.002, BranchKind::Link),
        tie(2, 2, 3, 0.02, BranchKind::OneWay),
        tie(3, 3, 1, 0.02, BranchKind::OneWay),
        feeder(4, 1, 0.0),
        feeder(5, 3, 0.0),
        feeder(6, 1, 0.0),
        feeder(7, 3, 0.01),
    ];
    let full = SourceTerminal {
        accepts_current: false,
        ..source(6, 24.0, 0.05)
    };
    let motor = SourceTerminal {
        limit_a: 0.0,
        ..source(5, 24.0, 0.025)
    };
    let terminals = [limited(4, 28.5, 0.01, 100.0), motor, full];
    let loads = [consumer(
        3,
        7,
        LoadLaw::Current {
            ampere: 100.0,
            least_v: 18.0,
        },
    )];
    for (buses, br) in orders(&[1, 2, 3], &branches) {
        let mut net = network(&buses, &br);
        let solution = net.solve(&terminals, &loads).unwrap();
        let (v1, v2, v3) = (volt(&solution, 1), volt(&solution, 2), volt(&solution, 3));
        assert_close(v1 - v2, 0.2, 1e-6);
        assert_close(v2 - v3, 2.0, 1e-6);
        assert!(
            (21.8 - 1e-6..=24.0 + 1e-6).contains(&v3),
            "buses {buses:?}: v3 = {v3}"
        );
        assert_close(solution.terminal_current_a[0], 100.0, 2e-9);
        assert_close(solution.load_power_w[0], 100.0 * (v3 - 1.0), 1e-6);
        assert_kirchhoff(&net);
    }
}

#[test]
fn stiff_parallel_one_way_links_settle_cleanly() {
    // Parallel micro-ohm links and one-way ties at an exact load-to-limit balance.
    let branches = [
        tie(1, 1, 2, 1e-6, BranchKind::Link),
        tie(2, 1, 6, 1e-6, BranchKind::Link),
        tie(3, 2, 3, 10.0, BranchKind::OneWay),
        tie(4, 3, 2, 0.005, BranchKind::OneWay),
        tie(5, 3, 6, 0.005, BranchKind::OneWay),
        tie(6, 4, 1, 1.0, BranchKind::OneWay),
        tie(7, 5, 4, 0.005, BranchKind::OneWay),
        tie(8, 5, 6, 1e-6, BranchKind::Link),
        tie(9, 6, 3, 10.0, BranchKind::OneWay),
        tie(10, 6, 4, 1e-4, BranchKind::OneWay),
        feeder(11, 3, 0.0),
        feeder(12, 4, 0.0),
        feeder(13, 3, 0.0),
    ];
    let terminals = [limited(11, 28.5, 0.001, 25.0), source(12, 26.0, 0.02)];
    let loads = [consumer(
        3,
        13,
        LoadLaw::Current {
            ampere: 25.0,
            least_v: 18.0,
        },
    )];
    for (buses, br) in orders(&[1, 2, 3, 4, 5, 6], &branches) {
        let mut net = network(&buses, &br);
        let solution = net.solve(&terminals, &loads).unwrap();
        for bus in 1..=6 {
            assert_close(volt(&solution, bus), 26.0, 1e-7);
        }
        assert_close(solution.terminal_current_a[0], 25.0, 2e-9);
        assert_close(solution.load_power_w[0], 650.0, 1e-6);
        assert_kirchhoff(&net);
    }
}

#[test]
fn standby_source_holds_a_load_just_above_a_limited_source() {
    // One bus with a limited source and a nonaccepting standby source just above the
    // load's least voltage. The load must stay on, carried by both sources.
    let branches = [feeder(1, 1, 0.0), feeder(2, 1, 0.0), feeder(3, 1, 0.0)];
    let terminals = [
        limited(1, 30.0, 0.01, 25.0),
        limited(2, 25.000_000_000_005, 0.02, SourceTerminal::NO_LIMIT_A),
    ];
    let load_a = 25.000_000_000_03;
    let loads = [consumer(
        1,
        3,
        LoadLaw::Current {
            ampere: load_a,
            least_v: 25.0,
        },
    )];
    let excess = load_a - 25.0;
    let exact_v = 25.000_000_000_005 - 0.02 * excess;
    for (buses, br) in orders(&[1], &branches) {
        let mut net = network(&buses, &br);
        let solution = net.solve(&terminals, &loads).unwrap();
        assert_close(volt(&solution, 1), exact_v, 1e-12);
        assert_close(solution.terminal_current_a[0], 25.0, 1e-12);
        assert_close(solution.terminal_current_a[1], excess, 1e-12);
        assert_close(solution.load_power_w[0], load_a * exact_v, 1e-9);
        assert_kirchhoff(&net);
    }
}

#[test]
fn balanced_source_with_turning_motor_and_high_resistance_backup_settles() {
    // Generator at its 300 A limit carrying a 300 A load beside a turning motor on a
    // pico-ohm link and a 9000 ohm backup behind a 2 ohm one-way link.
    let branches = [
        feeder(1, 1, 0.0),
        feeder(2, 3, 0.0),
        feeder(3, 1, 0.0),
        tie(4, 3, 1, 2.0, BranchKind::OneWay),
        tie(5, 2, 1, 1e-12, BranchKind::Link),
        feeder(6, 2, 0.0),
    ];
    let motor = SourceTerminal {
        limit_a: 0.0,
        ..source(6, 25.0, 1.0)
    };
    let terminals = [
        limited(1, 30.0, 0.001, 300.0),
        limited(2, 24.0, 9000.0, SourceTerminal::NO_LIMIT_A),
        motor,
    ];
    let loads = [consumer(
        1,
        3,
        LoadLaw::Current {
            ampere: 300.0,
            least_v: 16.0,
        },
    )];
    for (buses, br) in orders(&[1, 2, 3], &branches) {
        let mut net = network(&buses, &br);
        let solution = net.solve(&terminals, &loads).unwrap();
        for bus in [1, 2, 3] {
            assert_close(volt(&solution, bus), 24.0, 1e-8);
        }
        assert_close(solution.terminal_current_a[0], 300.0, 1e-9);
        assert_close(solution.terminal_current_a[1], 0.0, 1e-9);
        assert_close(solution.terminal_current_a[2], 0.0, 1e-9);
        assert_close(solution.load_power_w[0], 7200.0, 1e-5);
        assert_kirchhoff(&net);
    }
}
