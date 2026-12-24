use super::*;

/// 28.5 V with a limit of 300 A on bus 1 and 24 V on bus 2, both feeding bus 3 with
/// 300 W through one-way links: a network that takes several steps to settle.
fn two_feeds() -> (ElectricalNetwork, [SourceTerminal; 2], [NetworkLoad; 1]) {
    let net = network(
        &[1, 2, 3],
        &[
            feeder(1, 1, 0.0),
            feeder(2, 2, 0.0),
            tie(4, 1, 3, 0.005, BranchKind::OneWay),
            tie(5, 2, 3, 0.005, BranchKind::OneWay),
            feeder(6, 3, 0.0),
        ],
    );
    let law = LoadLaw::Power {
        watt: 300.0,
        least_v: 10.0,
    };
    let terminals = [limited(1, 28.5, 0.01, 300.0), source(2, 24.0, 0.02)];
    (net, terminals, [consumer(3, 6, law)])
}

#[test]
fn solve_that_runs_out_of_steps_is_an_error_and_changes_nothing() {
    let (mut net, terminals, loads) = two_feeds();
    // With steps to spare it settles, and it needs more than two of them.
    let solution = net.clone().solve(&terminals, &loads).unwrap();
    assert!(solution.settled);
    assert!(solution.sweeps > 2);
    let before = net.clone();
    let refused = net.solve_within(&terminals, &loads, 2);
    let Err(SystemsError::Rejected { detail }) = refused else {
        panic!("{refused:?}");
    };
    assert_eq!(detail, "the network did not settle in 2 steps");
    assert_eq!(net, before);
    // The same network with the steps it needs gives what it gave before.
    let steps = usize::try_from(solution.sweeps).unwrap();
    let again = net.solve_within(&terminals, &loads, steps).unwrap();
    assert_eq!(bits(&again), bits(&solution));
}
