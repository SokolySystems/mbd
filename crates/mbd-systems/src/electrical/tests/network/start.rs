use super::*;

/// A generator of 28.5 V and 300 A on bus 1, a battery of 24 V and a starter motor
/// with the back-EMF `back_emf_v` on bus 2, and bus 3 with a load of 300 W fed from
/// both through one-way links of 0.005 ohm.
fn cross_fed_start(back_emf_v: f64) -> (ElectricalNetwork, [SourceTerminal; 3], [NetworkLoad; 1]) {
    let net = network(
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
    let motor = SourceTerminal {
        branch: BranchId(3),
        open_circuit_v: back_emf_v,
        resistance_ohm: 0.025,
        limit_a: 0.0,
        accepts_current: true,
    };
    let terminals = [limited(1, 28.5, 0.01, 300.0), source(2, 24.0, 0.02), motor];
    let law = LoadLaw::Power {
        watt: 300.0,
        least_v: 10.0,
    };
    (net, terminals, [consumer(3, 6, law)])
}

/// Checks a solution of [`cross_fed_start`] against its closed form.
#[track_caller]
fn assert_cross_fed(solution: &NetworkSolution, back_emf_v: f64) {
    assert!(
        solution.settled,
        "not settled: {:?}",
        solution.bus_voltage_v
    );
    // The generator alone feeds bus 3: 28.5 V behind 0.01 + 0.005 ohm on 300 W.
    let far_v = f64::midpoint(28.5, (28.5_f64 * 28.5 - 4.0 * 0.015 * 300.0).sqrt());
    let current = 300.0 / far_v;
    assert_close(volt(solution, 3), far_v, 1e-9);
    assert_close(volt(solution, 1), 28.5 - 0.01 * current, 1e-9);
    assert_close(solution.terminal_current_a[0], current, 1e-9);
    // The battery turns the starter and nothing else: 24 V behind 0.02 ohm against
    // the back-EMF behind 0.025 ohm.
    let start_v = (24.0 / 0.02 + back_emf_v / 0.025) / (1.0 / 0.02 + 1.0 / 0.025);
    assert_close(volt(solution, 2), start_v, 1e-9);
    assert_close(
        solution.terminal_current_a[1],
        (24.0 - start_v) / 0.02,
        1e-9,
    );
    assert_close(
        solution.terminal_current_a[2],
        (back_emf_v - start_v) / 0.025,
        1e-9,
    );
    // The link from the lower side carries nothing.
    assert_close(ampere(solution, 4), current, 1e-9);
    assert_eq!(ampere(solution, 5), 0.0);
    assert_close(solution.load_power_w[0], 300.0, 1e-9);
}

#[test]
fn generator_feeds_a_shared_bus_while_the_other_side_starts() {
    let (mut net, terminals, loads) = cross_fed_start(0.0);
    let solution = net.solve(&terminals, &loads).unwrap();
    assert_cross_fed(&solution, 0.0);
}

#[test]
fn shared_bus_holds_at_every_speed_of_the_start() {
    // The starter from rest to 390 rad/s in 40 steps, at 0.05 V·s/rad.
    for step in 0..40_u32 {
        let back_emf_v = 0.05 * 10.0 * f64::from(step);
        let (mut net, terminals, loads) = cross_fed_start(back_emf_v);
        let solution = net.solve(&terminals, &loads).unwrap();
        assert_cross_fed(&solution, back_emf_v);
    }
}

#[test]
fn turning_motor_does_not_hold_up_a_bus_it_cannot_feed() {
    // A full battery and a motor that turns too fast to draw, joined by a closed
    // contactor, on either side of it; ground power on a bus bar of its own; nothing
    // draws. The motor can only take, so both bus bars stand at the battery.
    for step in 1..=1000_u32 {
        let contactor_ohm = 1e-6 * f64::from(step);
        for (battery_on, motor_on) in [(1, 2), (2, 1)] {
            let branches = [
                feeder(1, battery_on, 0.0),
                feeder(2, motor_on, 0.0),
                feeder(3, 3, 0.0),
                tie(4, 1, 2, contactor_ohm, BranchKind::Link),
            ];
            let full = SourceTerminal {
                accepts_current: false,
                ..source(1, 22.0, 0.039)
            };
            let turning = SourceTerminal {
                limit_a: 0.0,
                ..source(2, 26.2, 0.044)
            };
            for (buses, br) in orders(&[1, 2, 3], &branches) {
                let mut net = network(&buses, &br);
                let solution = net
                    .solve(&[full, turning, source(3, 28.0, 0.02)], &[])
                    .unwrap();
                for (bus, volts) in [(1, 22.0), (2, 22.0), (3, 28.0)] {
                    let bus_v = volt(&solution, bus);
                    assert!(
                        (bus_v - volts).abs() <= 1e-9,
                        "{contactor_ohm} ohm, battery on {battery_on}: bus {bus} at {bus_v} V"
                    );
                }
            }
        }
    }
}

#[test]
fn unfed_generator_behind_one_way_link_to_idle_battery_stands_at_its_voltage() {
    // Ground power on a bus bar of its own, an idle battery accepting current on bus 1,
    // a generator accepting no current on bus 2, and a one-way link from bus 2 to bus 1.
    // Nothing draws, so the one-way link must block and bus 2 must read 22.5 V.
    let cases = [
        (28.0, 0.02, 1e-6, 300.0),
        (28.0, 0.03, 1e-3, 300.0),
        (28.0, 0.03, 1e-3, SourceTerminal::NO_LIMIT_A),
        (28.5, 0.03, 1e-3, 300.0),
        (28.5, 0.03, 1.1e-6, 300.0),
        (28.5, 0.03, 1.1e-6, SourceTerminal::NO_LIMIT_A),
    ];
    for (ground_v, battery_ohm, tie_ohm, gen_limit_a) in cases {
        let branches = [
            feeder(1, 3, 0.0),
            feeder(2, 1, 0.0),
            feeder(3, 2, 0.0),
            tie(4, 2, 1, tie_ohm, BranchKind::OneWay),
        ];
        let terminals = [
            source(1, ground_v, 0.02),
            source(2, 25.2, battery_ohm),
            limited(3, 22.5, 0.01, gen_limit_a),
        ];
        for (buses, br) in orders(&[3, 1, 2], &branches) {
            let mut net = network(&buses, &br);
            let solution = net.solve(&terminals, &[]).unwrap();
            assert_close(volt(&solution, 1), 25.2, 1e-12);
            assert_close(volt(&solution, 2), 22.5, 1e-12);
            assert_close(volt(&solution, 3), ground_v, 1e-12);
            assert_eq!(ampere(&solution, 4), 0.0);
        }
    }
}

#[test]
fn loaded_bus_behind_one_way_link_to_idle_battery_drops_to_its_feeders() {
    // Bus 6 has no source or load and feeds bus 4 (idle battery at 22.39 V) through a
    // micro-ohm one-way link while buses 1 and 5 are pulled down near 16.69 V by a
    // turning motor on bus 3 and a load on bus 2. The one-way link 6->4 must block.
    let branches = [
        tie(1, 1, 3, 0.001_109_811_667_282_233, BranchKind::OneWay),
        tie(2, 1, 4, 0.02, BranchKind::OneWay),
        tie(3, 1, 5, 1.517_874_473_367_168_8e-6, BranchKind::Link),
        tie(4, 1, 6, 0.05, BranchKind::OneWay),
        tie(5, 2, 1, 0.05, BranchKind::OneWay),
        tie(6, 2, 3, 0.214_668_873_546_977_53, BranchKind::OneWay),
        tie(7, 2, 5, 0.01, BranchKind::Link),
        tie(8, 3, 1, 0.02, BranchKind::OneWay),
        tie(9, 3, 2, 0.004_098_572_547_301_252, BranchKind::OneWay),
        tie(10, 3, 4, 0.001, BranchKind::OneWay),
        tie(11, 5, 6, 0.002, BranchKind::OneWay),
        tie(12, 6, 4, 1.264_883_473_967_374_1e-6, BranchKind::OneWay),
        feeder(13, 1, 0.0),
        feeder(14, 2, 0.0),
        feeder(15, 3, 0.0),
        feeder(16, 4, 0.0),
        feeder(17, 2, 0.018_615_955_900_970_274),
    ];
    let motor = SourceTerminal {
        limit_a: 0.0,
        ..source(15, 7.461_008_072_355_516, 0.022_245_152_617_571_037)
    };
    let terminals = [
        source(13, 23.946_150_801_772_017, 0.031_106_121_073_778_74),
        source(14, 23.098_889_648_267_928, 0.029_909_079_637_889_115),
        motor,
        source(16, 22.390_775_992_921_32, 0.049_100_246_369_120_394),
    ];
    let loads = [consumer(
        2,
        17,
        LoadLaw::Current {
            ampere: 8.650_873_255_824_141,
            least_v: 16.0,
        },
    )];
    for (buses, br) in orders(&[1, 2, 3, 4, 5, 6], &branches) {
        let mut net = network(&buses, &br);
        let solution = net.solve(&terminals, &loads).unwrap();
        let bus6_v = volt(&solution, 6);
        assert!(
            bus6_v < 18.0,
            "buses {buses:?}: bus 6 held up at {bus6_v} V"
        );
        assert_eq!(ampere(&solution, 12), 0.0);
    }
}
