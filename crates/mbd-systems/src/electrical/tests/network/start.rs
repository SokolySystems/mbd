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
            let mut net = network(
                &[1, 2, 3],
                &[
                    feeder(1, battery_on, 0.0),
                    feeder(2, motor_on, 0.0),
                    feeder(3, 3, 0.0),
                    tie(4, 1, 2, contactor_ohm, BranchKind::Link),
                ],
            );
            let full = SourceTerminal {
                accepts_current: false,
                ..source(1, 22.0, 0.039)
            };
            let turning = limited(2, 26.2, 0.044, 0.0);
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
