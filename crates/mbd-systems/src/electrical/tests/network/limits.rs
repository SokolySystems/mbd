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
