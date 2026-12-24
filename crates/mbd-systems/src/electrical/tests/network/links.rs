use super::{ampere, assert_close, consumer, feeder, network, source, tie, volt};
use crate::electrical::{BranchKind, ElectricalNetwork, LoadLaw, NetworkLoad, SourceTerminal};

/// 28 V on bus 1 and 24 V on bus 2, each behind 0.05 ohm, 1 ohm on bus 2, and a
/// one-way link of 0.01 ohm between the buses.
fn two_sources(from: u16, to: u16) -> (ElectricalNetwork, [SourceTerminal; 2], [NetworkLoad; 1]) {
    let net = network(
        &[1, 2],
        &[
            feeder(10, 1, 0.0),
            feeder(11, 2, 0.0),
            tie(12, from, to, 0.01, BranchKind::OneWay),
            feeder(13, 2, 0.0),
        ],
    );
    let terminals = [source(10, 28.0, 0.05), source(11, 24.0, 0.05)];
    let loads = [consumer(2, 13, LoadLaw::Resistance { ohm: 1.0 })];
    (net, terminals, loads)
}

#[test]
fn one_way_link_holds_back() {
    // The link points from the lower bus to the higher one, so nothing passes.
    let (mut net, terminals, loads) = two_sources(2, 1);
    let solution = net.solve(&terminals, &loads).unwrap();
    assert_eq!(ampere(&solution, 12), 0.0);
    assert_close(volt(&solution, 1), 28.0, 1e-12);
    // Bus 2 is on its own: 24 V round 0.05 + 1 ohm.
    assert_close(volt(&solution, 2), 24.0 / 1.05, 1e-12);
    assert_close(solution.terminal_current_a[0], 0.0, 1e-12);
    assert!(solution.settled);
}

#[test]
fn one_way_link_passes_the_way_it_points() {
    let (mut net, terminals, loads) = two_sources(1, 2);
    let solution = net.solve(&terminals, &loads).unwrap();
    // With conductances of 20 S (sources), 100 S (link) and 1 S (load):
    //   120 v1 - 100 v2 = 20 * 28 = 560
    //  -100 v1 + 121 v2 = 20 * 24 = 480
    // whose determinant is 120 * 121 - 100 * 100 = 4520.
    let v1 = (560.0 * 121.0 + 100.0 * 480.0) / 4520.0;
    let v2 = (120.0 * 480.0 + 100.0 * 560.0) / 4520.0;
    assert_close(volt(&solution, 1), v1, 1e-12);
    assert_close(volt(&solution, 2), v2, 1e-12);
    assert_close(ampere(&solution, 12), (v1 - v2) / 0.01, 1e-11);
    // The lower source is on charge.
    assert_close(solution.terminal_current_a[1], (24.0 - v2) / 0.05, 1e-11);
    assert!(solution.terminal_current_a[1] < 0.0);
}

#[test]
fn one_way_link_does_not_feed_backwards_into_a_dead_bus() {
    let mut net = network(
        &[1, 2, 3],
        &[
            feeder(10, 1, 0.0),
            tie(11, 2, 1, 0.01, BranchKind::OneWay),
            feeder(12, 2, 0.0),
            tie(13, 1, 3, 0.01, BranchKind::OneWay),
        ],
    );
    let loads = [consumer(2, 12, LoadLaw::Resistance { ohm: 1.0 })];
    let solution = net.solve(&[source(10, 28.0, 0.05)], &loads).unwrap();
    // Bus 2 could only be reached against its link: it is dead.
    assert_eq!(volt(&solution, 2), 0.0);
    assert_eq!(ampere(&solution, 11), 0.0);
    assert_eq!(solution.load_power_w[0], 0.0);
    // Bus 3 is reached the right way and carries nothing: it floats at bus 1.
    assert_close(volt(&solution, 3), 28.0, 1e-12);
    assert_close(ampere(&solution, 13), 0.0, 1e-9);
    assert!(solution.settled);
}

#[test]
fn of_two_sources_behind_one_way_links_the_higher_feeds() {
    // 28 V and 27 V, each behind 0.02 ohm, each through a one-way link of 0.005 ohm
    // to bus 3 with 1 ohm on it.
    let mut net = network(
        &[1, 2, 3],
        &[
            feeder(10, 1, 0.0),
            feeder(11, 2, 0.0),
            tie(12, 1, 3, 0.005, BranchKind::OneWay),
            tie(13, 2, 3, 0.005, BranchKind::OneWay),
            feeder(14, 3, 0.0),
        ],
    );
    let terminals = [source(10, 28.0, 0.02), source(11, 27.0, 0.02)];
    let loads = [consumer(3, 14, LoadLaw::Resistance { ohm: 1.0 })];
    let solution = net.solve(&terminals, &loads).unwrap();
    // Alone, the first source holds bus 3 at 28 / 1.025 = 27.3 V, above the second
    // source, whose link therefore blocks.
    let current = 28.0 / 1.025;
    assert_close(volt(&solution, 3), current, 1e-12);
    assert_close(ampere(&solution, 12), current, 1e-12);
    assert_eq!(ampere(&solution, 13), 0.0);
    assert_close(volt(&solution, 2), 27.0, 1e-12);
    assert!(solution.settled);
}
