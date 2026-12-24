use super::*;

fn power(watt: f64, least_v: f64) -> LoadLaw {
    LoadLaw::Power { watt, least_v }
}

#[test]
fn overload_is_shed_alone_and_the_load_beside_it_stays() {
    // 28 V behind 0.5 ohm cannot give 600 W, but it carries 20 W with ease.
    let mut net = network(
        &[1],
        &[feeder(10, 1, 0.0), feeder(11, 1, 0.0), feeder(12, 1, 0.0)],
    );
    let loads = [
        consumer(1, 11, power(600.0, 10.0)),
        consumer(1, 12, power(20.0, 10.0)),
    ];
    let solution = net.solve(&[source(10, 28.0, 0.5)], &loads).unwrap();
    assert!(solution.settled);
    assert_eq!(solution.load_power_w[0], 0.0);
    // V - 0.5 ohm * (20 W / V) = 28 V.
    let bus_v = f64::midpoint(28.0, (28.0_f64 * 28.0 - 4.0 * 0.5 * 20.0).sqrt());
    assert_close(volt(&solution, 1), bus_v, 1e-9);
    assert_close(solution.load_power_w[1], 20.0, 1e-9);
    assert_close(ampere(&solution, 12), 20.0 / bus_v, 1e-9);
    assert_eq!(ampere(&solution, 11), 0.0);
}

/// Two batteries and a starter on four bus bars with more constant-power load than
/// they carry, the loads in the order `order`.
fn overloaded(order: [usize; 4]) -> (ElectricalNetwork, [SourceTerminal; 3], Vec<NetworkLoad>) {
    let net = network(
        &[1, 2, 3, 4],
        &[
            tie(1, 2, 3, 0.0035, BranchKind::Link),
            tie(2, 1, 4, 0.0055, BranchKind::OneWay),
            tie(3, 3, 4, 0.0044, BranchKind::OneWay),
            feeder(4, 1, 0.0),
            feeder(5, 2, 0.0),
            feeder(6, 3, 0.0),
            feeder(7, 2, 0.037),
            feeder(8, 4, 0.015),
            feeder(9, 2, 0.010),
            feeder(10, 4, 0.015),
        ],
    );
    let starter = SourceTerminal {
        branch: BranchId(6),
        open_circuit_v: 4.4,
        resistance_ohm: 0.025,
        limit_a: 0.0,
        accepts_current: true,
    };
    let terminals = [source(4, 24.6, 0.034), source(5, 24.3, 0.032), starter];
    let all = [
        consumer(2, 7, power(718.0, 10.0)),
        consumer(4, 8, power(719.0, 18.0)),
        consumer(2, 9, power(1138.0, 10.0)),
        consumer(4, 10, power(777.0, 10.0)),
    ];
    (
        net,
        terminals,
        order.iter().map(|&place| all[place]).collect(),
    )
}

#[test]
fn shed_loads_do_not_depend_on_the_order_of_the_loads() {
    let (mut net, terminals, loads) = overloaded([0, 1, 2, 3]);
    let forward = net.solve(&terminals, &loads).unwrap();
    let (mut net, terminals, loads) = overloaded([3, 2, 1, 0]);
    let backward = net.solve(&terminals, &loads).unwrap();
    assert!(forward.settled && backward.settled);
    // The same bus bars to the bit, and the same loads on and off.
    let volts = |solution: &NetworkSolution| -> Vec<u64> {
        let volts = solution.bus_voltage_v.iter();
        volts.map(|&(_, volt)| volt.to_bits()).collect()
    };
    assert_eq!(volts(&forward), volts(&backward));
    let mut mirrored = backward.load_power_w.clone();
    mirrored.reverse();
    assert_eq!(forward.load_power_w, mirrored);
    // Only the load of 718 W behind the feeder of 0.037 ohm has to go.
    assert_eq!(forward.load_power_w[0], 0.0);
    assert_close(forward.load_power_w[1], 719.0, 1e-9);
    assert_close(forward.load_power_w[2], 1138.0, 1e-9);
    assert_close(forward.load_power_w[3], 777.0, 1e-9);
}

#[test]
fn of_two_loads_that_cannot_both_hold_the_same_one_stays_in_any_order() {
    // 28 V behind 0.1 ohm carries one load of 1,200 W and not two: together they
    // would need 28^2 / (4 * 0.1) = 1,960 W at the least.
    let branches = [feeder(10, 1, 0.0), feeder(11, 1, 0.0), feeder(12, 1, 0.0)];
    let loads = [
        consumer(1, 11, power(1200.0, 10.0)),
        consumer(1, 12, power(1200.0, 10.0)),
    ];
    let mut net = network(&[1], &branches);
    let forward = net.solve(&[source(10, 28.0, 0.1)], &loads).unwrap();
    // Both went at the same voltage; the one on the later feeder is tried first.
    assert_eq!(forward.load_power_w[0], 0.0);
    assert_close(forward.load_power_w[1], 1200.0, 1e-9);
    let bus_v = f64::midpoint(28.0, (28.0_f64 * 28.0 - 4.0 * 0.1 * 1200.0).sqrt());
    assert_close(volt(&forward, 1), bus_v, 1e-9);
    let mut net = network(&[1], &branches);
    let turned = [loads[1], loads[0]];
    let backward = net.solve(&[source(10, 28.0, 0.1)], &turned).unwrap();
    assert_eq!(backward.load_power_w, [forward.load_power_w[1], 0.0]);
    assert_eq!(volt(&backward, 1).to_bits(), volt(&forward, 1).to_bits());
}

#[test]
fn constant_current_overload_is_shed_alone_too() {
    // 28 V behind 0.5 ohm cannot give 40 A at 18 V, but it gives 2 A at 27 V.
    let mut net = network(
        &[1],
        &[feeder(10, 1, 0.0), feeder(11, 1, 0.0), feeder(12, 1, 0.0)],
    );
    let current = |ampere: f64| LoadLaw::Current {
        ampere,
        least_v: 18.0,
    };
    let loads = [
        consumer(1, 11, current(40.0)),
        consumer(1, 12, current(2.0)),
    ];
    let solution = net.solve(&[source(10, 28.0, 0.5)], &loads).unwrap();
    assert_eq!(solution.load_power_w[0], 0.0);
    assert_close(volt(&solution, 1), 27.0, 1e-12);
    assert_close(solution.load_power_w[1], 54.0, 1e-12);
}

/// The voltage of a bus bar with `terminal`, a resistance of `ohm` and a load of
/// `watt` on it, and the power the load takes.
fn at_the_edge(terminal: SourceTerminal, ohm: f64, watt: f64) -> (f64, f64) {
    let mut net = network(
        &[1],
        &[feeder(10, 1, 0.0), feeder(11, 1, 0.0), feeder(12, 1, 0.0)],
    );
    let loads = [
        consumer(1, 11, LoadLaw::Resistance { ohm }),
        consumer(1, 12, power(watt, 10.0)),
    ];
    let solution = net.solve(&[terminal], &loads).unwrap();
    (volt(&solution, 1), solution.load_power_w[1])
}

#[test]
fn load_at_the_edge_of_what_the_source_carries_holds_or_is_shed() {
    // At its limit of 100 A into 0.4 ohm the generator has 100^2 * 0.4 / 4 = 1000 W
    // to spare at most, at 20 V. A share `over` above that the load cannot hold; as
    // much under it, it holds at 20 V * (1 + sqrt(over)).
    let generator = limited(10, 27.5, 0.0025, 100.0);
    for exponent in 2..=16 {
        let over = libm::pow(10.0, -f64::from(exponent));
        let (held_v, held_w) = at_the_edge(generator, 0.4, 1000.0 * (1.0 - over));
        let (shed_v, shed_w) = at_the_edge(generator, 0.4, 1000.0 * (1.0 + over));
        // Nearer than this the two cases differ by less than the current that may be
        // left over, and either answer is one.
        if exponent <= 7 {
            assert!(held_w > 0.0, "{over}");
            assert_close(held_v, 20.0 * (1.0 + over.sqrt()), 1e-9);
            assert_eq!(shed_w, 0.0, "{over}");
            assert_close(shed_v, 27.5 * 0.4 / 0.4025, 1e-12);
        }
    }
}
