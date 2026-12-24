use super::{ampere, assert_close, consumer, feeder, limited, network, source, tie, volt};
use crate::electrical::{BranchKind, LoadLaw};

#[test]
fn constant_power_load_meets_its_closed_form() {
    let mut net = network(&[1], &[feeder(10, 1, 0.0), feeder(11, 1, 0.0)]);
    let law = LoadLaw::Power {
        watt: 560.0,
        least_v: 18.0,
    };
    let solution = net
        .solve(&[source(10, 28.0, 0.05)], &[consumer(1, 11, law)])
        .unwrap();
    // v = E - R P / v, so v^2 - 28 v + 0.05 * 560 = 0: v = 14 + sqrt(196 - 28).
    let v = 14.0 + libm::sqrt(168.0);
    assert_close(volt(&solution, 1), v, 1e-12);
    assert_close(ampere(&solution, 11), 560.0 / v, 1e-12);
    assert_close(solution.load_power_w[0], 560.0, 1e-12);
    assert!(solution.settled);
}

#[test]
fn constant_power_load_on_a_far_bus_counts_its_feeder() {
    // 28 V behind 0.05 ohm on bus 1, 0.01 ohm of tie to bus 2, 0.01 ohm of feeder to
    // a load of 560 W: 0.07 ohm in all between the source and the load.
    let mut net = network(
        &[1, 2],
        &[
            feeder(10, 1, 0.0),
            tie(11, 1, 2, 0.01, BranchKind::Link),
            feeder(12, 2, 0.01),
        ],
    );
    let law = LoadLaw::Power {
        watt: 560.0,
        least_v: 18.0,
    };
    let solution = net
        .solve(&[source(10, 28.0, 0.05)], &[consumer(2, 12, law)])
        .unwrap();
    // At the load: v^2 - 28 v + 0.07 * 560 = 0, v = 14 + sqrt(196 - 39.2).
    let at_load_v = 14.0 + libm::sqrt(156.8);
    let current = 560.0 / at_load_v;
    assert_close(volt(&solution, 1), 28.0 - 0.05 * current, 1e-12);
    assert_close(volt(&solution, 2), at_load_v + 0.01 * current, 1e-12);
    assert_close(ampere(&solution, 12), current, 1e-12);
    // The power is the load's own, past its feeder.
    assert_close(solution.load_power_w[0], 560.0, 1e-12);
    assert!(solution.settled);
}

#[test]
fn loads_below_their_least_voltage_take_nothing() {
    let mut net = network(
        &[1],
        &[feeder(10, 1, 0.0), feeder(11, 1, 0.0), feeder(12, 1, 0.0)],
    );
    let loads = [
        consumer(
            1,
            11,
            LoadLaw::Power {
                watt: 100.0,
                least_v: 18.0,
            },
        ),
        consumer(
            1,
            12,
            LoadLaw::Current {
                ampere: 5.0,
                least_v: 18.0,
            },
        ),
    ];
    // A 12 V source cannot hold loads that need 18 V.
    let solution = net.solve(&[source(10, 12.0, 0.05)], &loads).unwrap();
    assert_close(volt(&solution, 1), 12.0, 1e-12);
    assert_eq!(solution.load_power_w, [0.0, 0.0]);
    assert_eq!(ampere(&solution, 11), 0.0);
    assert_eq!(ampere(&solution, 12), 0.0);
    assert!(solution.settled);
}

#[test]
fn constant_power_load_the_source_cannot_carry_is_shed() {
    let mut net = network(&[1], &[feeder(10, 1, 0.0), feeder(11, 1, 0.0)]);
    let law = LoadLaw::Power {
        watt: 600.0,
        least_v: 10.0,
    };
    // 28 V behind 0.5 ohm gives at most 28^2 / (4 * 0.5) = 392 W: 600 W pulls the bus
    // down until the load lets go, and the bus comes back.
    let solution = net
        .solve(&[source(10, 28.0, 0.5)], &[consumer(1, 11, law)])
        .unwrap();
    assert_eq!(solution.load_power_w[0], 0.0);
    assert_close(volt(&solution, 1), 28.0, 1e-12);
    assert!(solution.settled);
}

/// The voltage of a bus bar and the power of a load of `watt` that needs 10 V, behind
/// a feeder of 0.05 ohm on a source of `volts` that does not give way.
fn behind_a_long_feeder(volts: f64, watt: f64) -> (f64, f64) {
    let mut net = network(&[1], &[feeder(10, 1, 0.0), feeder(11, 1, 0.05)]);
    let law = LoadLaw::Power {
        watt,
        least_v: 10.0,
    };
    let solution = net
        .solve(&[source(10, volts, 1e-9)], &[consumer(1, 11, law)])
        .unwrap();
    (volt(&solution, 1), solution.load_power_w[0])
}

#[test]
fn feeder_sets_the_least_voltage_of_a_constant_power_load() {
    // 3,200 W through 0.05 ohm: V = u + 160 / u at the bus bar for u at the load, at
    // the least 2 * sqrt(160) = 25.298 V with u = 12.649 V. The load's own 10 V would
    // ask for 26 V, and at 25.298 V it still has 2.6 V to spare.
    let least = 2.0 * libm::sqrt(160.0);
    for above in [1e-6, 1e-3, 0.1, 0.5, 0.702, 2.0] {
        let (bus_v, power_w) = behind_a_long_feeder(least + above, 3200.0);
        assert_close(bus_v, least + above, 1e-6);
        assert_close(power_w, 3200.0, 1e-9);
    }
    for under in [1e-6, 1e-3, 0.1, 2.0] {
        let (bus_v, power_w) = behind_a_long_feeder(least - under, 3200.0);
        assert_close(bus_v, least - under, 1e-12);
        assert_eq!(power_w, 0.0);
    }
}

#[test]
fn load_sets_its_own_least_voltage_behind_a_short_feeder() {
    // 500 W through 0.05 ohm at the load's least 10 V: 50 A, 2.5 V in the feeder. The
    // feeder alone would let the bus bar come down to 2 * sqrt(25) = 10 V.
    for (volts, watt) in [(12.5 + 1e-6, 500.0), (12.5 - 1e-6, 0.0), (11.0, 0.0)] {
        let (bus_v, power_w) = behind_a_long_feeder(volts, 500.0);
        assert_close(bus_v, volts, 1e-7);
        assert_close(power_w, watt, 1e-9);
    }
}

#[test]
fn constant_current_load_counts_its_feeder() {
    let mut net = network(&[1], &[feeder(10, 1, 0.0), feeder(11, 1, 0.1)]);
    let law = LoadLaw::Current {
        ampere: 40.0,
        least_v: 18.0,
    };
    let solution = net
        .solve(&[source(10, 28.0, 0.05)], &[consumer(1, 11, law)])
        .unwrap();
    // 40 A drop 2 V in the source and 4 V in the feeder: 22 V and 880 W at the load.
    assert_close(volt(&solution, 1), 26.0, 1e-12);
    assert_close(solution.load_power_w[0], 880.0, 1e-12);
    assert_eq!(solution.sweeps, 1);
}

#[test]
fn current_limit_lets_the_voltage_fall() {
    let mut net = network(&[1], &[feeder(10, 1, 0.0), feeder(11, 1, 0.0)]);
    let terminals = [limited(10, 28.0, 0.05, 100.0)];
    // Under the limit: 28 V round 0.05 + 1 ohm.
    let light = [consumer(1, 11, LoadLaw::Resistance { ohm: 1.0 })];
    let solution = net.solve(&terminals, &light).unwrap();
    assert_close(solution.terminal_current_a[0], 28.0 / 1.05, 1e-12);
    // 0.2 ohm would draw 28 / 0.25 = 112 A: the source gives its 100 A and the load
    // of 0.2 ohm then stands at 20 V.
    let heavy = [consumer(1, 11, LoadLaw::Resistance { ohm: 0.2 })];
    let solution = net.solve(&terminals, &heavy).unwrap();
    assert_close(solution.terminal_current_a[0], 100.0, 1e-10);
    assert_close(volt(&solution, 1), 20.0, 1e-10);
    assert_close(solution.load_power_w[0], 2000.0, 1e-10);
    assert!(solution.settled);
}

#[test]
fn current_limit_under_loads_it_cannot_carry_sheds_them() {
    let mut net = network(
        &[1],
        &[feeder(10, 1, 0.0), feeder(11, 1, 0.0), feeder(12, 1, 0.0)],
    );
    let loads = [
        consumer(
            1,
            11,
            LoadLaw::Current {
                ampere: 150.0,
                least_v: 18.0,
            },
        ),
        consumer(1, 12, LoadLaw::Resistance { ohm: 1.0 }),
    ];
    // 150 A is asked of a source that gives 100 A: the voltage falls away, the
    // constant-current load lets go, and the resistance is left on 28 V round
    // 0.01 + 1 ohm.
    let solution = net
        .solve(&[limited(10, 28.0, 0.01, 100.0)], &loads)
        .unwrap();
    assert_eq!(solution.load_power_w[0], 0.0);
    assert_close(volt(&solution, 1), 28.0 / 1.01, 1e-12);
    assert_close(solution.terminal_current_a[0], 28.0 / 1.01, 1e-12);
    assert!(solution.settled);
}

#[test]
fn terminal_that_accepts_no_current_blocks_and_one_that_does_is_charged() {
    let mut net = network(
        &[1],
        &[feeder(10, 1, 0.0), feeder(11, 1, 0.0), feeder(12, 1, 0.0)],
    );
    let loads = [consumer(1, 12, LoadLaw::Resistance { ohm: 2.0 })];
    // A 22 V generator beside a 24 V battery: the battery alone feeds 2 ohm through
    // its 0.03 ohm, and nothing flows back into the generator.
    let low = [limited(10, 22.0, 0.02, 300.0), source(11, 24.0, 0.03)];
    let solution = net.solve(&low, &loads).unwrap();
    assert_eq!(solution.terminal_current_a[0], 0.0);
    assert_close(volt(&solution, 1), 24.0 * 2.0 / 2.03, 1e-12);
    assert_close(solution.terminal_current_a[1], 24.0 / 2.03, 1e-12);
    // A 28.5 V generator and no load: 4.5 V round 0.02 + 0.03 ohm charge the battery
    // with 90 A.
    let high = [limited(10, 28.5, 0.02, 300.0), source(11, 24.0, 0.03)];
    let solution = net.solve(&high, &[]).unwrap();
    assert_close(solution.terminal_current_a[0], 90.0, 1e-12);
    assert_close(solution.terminal_current_a[1], -90.0, 1e-12);
    assert_close(volt(&solution, 1), 28.5 - 0.02 * 90.0, 1e-12);
    // Charging current goes from the bus bar into the battery: positive in its feeder.
    assert_close(ampere(&solution, 11), 90.0, 1e-12);
}

#[test]
fn terminal_that_neither_gives_nor_takes_is_not_there() {
    let mut net = network(
        &[1],
        &[feeder(10, 1, 0.0), feeder(11, 1, 0.0), feeder(12, 1, 0.0)],
    );
    // 0.02 ohm that may not carry current either way, like a battery open inside.
    let open = limited(11, 0.0, 0.02, 0.0);
    let loads = [consumer(1, 12, LoadLaw::Resistance { ohm: 1.0 })];
    let solution = net.solve(&[source(10, 28.0, 0.05), open], &loads).unwrap();
    // The bus bar is 28 V round 0.05 + 1 ohm, as if the open terminal were not there.
    assert_close(volt(&solution, 1), 28.0 / 1.05, 1e-12);
    assert_eq!(solution.terminal_current_a[1], 0.0);
    assert_eq!(ampere(&solution, 11), 0.0);
    assert_eq!(solution.sweeps, 1);
    // Alone it makes no bus bar live.
    let solution = net.solve(&[open], &loads).unwrap();
    assert_eq!(volt(&solution, 1), 0.0);
    assert_eq!(solution.load_power_w[0], 0.0);
}
