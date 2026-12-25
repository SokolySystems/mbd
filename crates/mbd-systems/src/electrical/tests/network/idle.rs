use super::*;

#[test]
fn idle_battery_does_not_hold_up_a_bus_behind_a_one_way_link() {
    // A generator that runs down feeds the battery bus through a one-way link; ground
    // power stands on a bus bar of its own; nothing draws. No current can come back
    // through the link, so the generator's bus bar stands at the generator.
    for step in 1..=1000_u32 {
        let link_ohm = 1e-6 * f64::from(step);
        for (generator_on, battery_on) in [(1, 2), (2, 1)] {
            let branches = [
                feeder(1, generator_on, 0.0),
                feeder(2, battery_on, 0.0),
                feeder(3, 3, 0.0),
                tie(4, generator_on, battery_on, link_ohm, BranchKind::OneWay),
            ];
            let terminals = [
                limited(1, 22.5, 0.01, 100.0),
                source(2, 25.2, 0.02),
                source(3, 28.0, 0.02),
            ];
            for (buses, br) in orders(&[1, 2, 3], &branches) {
                let mut net = network(&buses, &br);
                let solution = net.solve(&terminals, &[]).unwrap();
                for (bus, volts) in [(generator_on, 22.5), (battery_on, 25.2), (3, 28.0)] {
                    let bus_v = volt(&solution, bus);
                    assert!(
                        (bus_v - volts).abs() <= 1e-9,
                        "{link_ohm} ohm, generator on {generator_on}: bus {bus} at {bus_v} V"
                    );
                }
            }
        }
    }
}

#[test]
fn battery_does_not_hold_up_a_bus_that_a_shorted_generator_feeds() {
    // A short pulls the generator down to 5 V at its limit of 50 A. One-way links lead
    // from its bus bar to one on which nothing hangs, and on to a battery. The bus bar
    // between them is fed by the generator alone.
    for battery_v in [22.5, 24.0, 25.2, 25.7] {
        for battery_ohm in [0.01, 0.02, 0.03, 0.05] {
            for first_ohm in [1e-5, 1e-4, 1e-3, 2e-3] {
                for second_ohm in [1e-5, 1e-4, 1e-3, 2e-3] {
                    let branches = [
                        feeder(1, 3, 0.0),
                        feeder(2, 1, 0.0),
                        feeder(3, 3, 0.0),
                        tie(4, 3, 2, first_ohm, BranchKind::OneWay),
                        tie(5, 2, 1, second_ohm, BranchKind::OneWay),
                        tie(6, 3, 1, 1e-5, BranchKind::OneWay),
                    ];
                    let terminals = [
                        limited(1, 28.0, 0.01, 50.0),
                        source(2, battery_v, battery_ohm),
                    ];
                    let short = [consumer(3, 3, LoadLaw::Resistance { ohm: 0.1 })];
                    for (buses, br) in orders(&[1, 2, 3], &branches) {
                        let mut net = network(&buses, &br);
                        let solution = net.solve(&terminals, &short).unwrap();
                        for (bus, volts) in [(1, battery_v), (2, 5.0), (3, 5.0)] {
                            let bus_v = volt(&solution, bus);
                            assert!(
                                (bus_v - volts).abs() <= 1e-9,
                                "{battery_v} V, {first_ohm} and {second_ohm} ohm: bus {bus} at {bus_v} V"
                            );
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn weak_battery_is_not_drawn_up_to_a_source_it_leads_to() {
    // A battery behind 1e12 ohm leads through a pico-ohm one-way link to a source a
    // little above it. What the source would push back through the link is less than
    // the solve can see in a sum of currents, so the battery's bus bar stands at the
    // battery.
    let generator = |volts| limited(1, volts, 0.01, SourceTerminal::NO_LIMIT_A);
    let battery = |volts| source(1, volts, 1e-6);
    let branches = [
        feeder(1, 1, 0.0),
        feeder(2, 2, 0.0),
        tie(3, 2, 1, 1e-12, BranchKind::OneWay),
    ];
    for (strong_v, weak_v) in [(24.000_001, 24.0), (800.0, 799.999_95)] {
        for strong in [generator(strong_v), battery(strong_v)] {
            for (buses, br) in orders(&[1, 2], &branches) {
                let mut net = network(&buses, &br);
                let solution = net.solve(&[strong, source(2, weak_v, 1e12)], &[]).unwrap();
                for (bus, volts) in [(1, strong_v), (2, weak_v)] {
                    let bus_v = volt(&solution, bus);
                    assert!(
                        (bus_v - volts).abs() <= 1e-9,
                        "{strong_v} V over {weak_v} V: bus {bus} at {bus_v} V"
                    );
                }
            }
        }
    }
}

#[test]
fn downstream_weak_battery_is_not_pulled_down_by_lower_battery() {
    // A lower battery leads through a pico-ohm one-way link to a higher battery behind
    // 1e12 ohm with nothing drawing. Zero current satisfies both terminals and the
    // link, so each bus stands at its own battery.
    let branches = [
        feeder(1, 1, 0.0),
        feeder(2, 2, 0.0),
        tie(3, 1, 2, 1e-12, BranchKind::OneWay),
    ];
    for (low_v, high_v) in [(24.0, 24.000_001), (24.0, 24.0)] {
        let terminals = [source(1, low_v, 0.02), source(2, high_v, 1e12)];
        for (buses, br) in orders(&[1, 2], &branches) {
            let mut net = network(&buses, &br);
            let solution = net.solve(&terminals, &[]).unwrap();
            assert_close(volt(&solution, 1), low_v, 1e-12);
            assert_close(volt(&solution, 2), high_v, 1e-12);
            assert!(solution.terminal_current_a[0].abs() <= 1e-15);
            assert!(solution.terminal_current_a[1].abs() <= 1e-15);
            assert_eq!(ampere(&solution, 3), 0.0);
        }
    }
}
