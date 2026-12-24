use super::*;

fn power(watt: f64) -> LoadLaw {
    LoadLaw::Power {
        watt,
        least_v: 10.0,
    }
}

/// `volts` behind 0.02 ohm and 5,240 W on bus 1, a tie of 0.001 ohm and 2,620 W on
/// bus 2: a little under 28 V the source no longer carries both.
fn two_loads(volts: f64, kind: BranchKind) -> Result<NetworkSolution, SystemsError> {
    let mut net = network(
        &[1, 2],
        &[
            feeder(1, 1, 0.0),
            tie(2, 1, 2, 0.001, kind),
            feeder(3, 1, 0.005),
            feeder(4, 2, 0.02),
        ],
    );
    let loads = [consumer(1, 3, power(5240.0)), consumer(2, 4, power(2620.0))];
    net.solve(&[source(1, volts, 0.02)], &loads)
}

#[test]
fn two_loads_at_the_edge_hold_or_one_is_shed_at_every_voltage() {
    for kind in [BranchKind::Link, BranchKind::OneWay] {
        let mut held = 0;
        for step in 0..=1000 {
            let volts = 27.9970 + 0.000_001 * f64::from(step);
            let solution =
                two_loads(volts, kind).unwrap_or_else(|error| panic!("{volts} V: {error}"));
            let [first_w, second_w] = solution.load_power_w[..] else {
                panic!("two loads");
            };
            assert_close(first_w, 5240.0, 1e-9);
            if second_w > 0.0 {
                held += 1;
            } else {
                // Once it holds it holds at every higher voltage.
                assert_eq!(held, 0, "{volts} V");
            }
        }
        assert!(held > 0 && held < 1000, "{held}");
    }
}

/// Equal loads of `watt` on `arms` bus bars, each on a tie of 0.02 ohm of its own
/// from bus 1 with 28 V behind 0.002 ohm: how many of them hold.
fn equal_arms(arms: u16, watt: f64, kind: BranchKind) -> usize {
    let buses: Vec<u16> = (1..=arms + 1).collect();
    let mut branches = vec![feeder(1, 1, 0.0)];
    let mut loads = Vec::new();
    for bus in 2..=arms + 1 {
        branches.push(tie(10 + bus, 1, bus, 0.02, kind));
        branches.push(feeder(30 + bus, bus, 0.0));
        loads.push(consumer(bus, 30 + bus, power(watt)));
    }
    let mut net = network(&buses, &branches);
    let solution = net.solve(&[source(1, 28.0, 0.002)], &loads).unwrap();
    let powers = solution.load_power_w.iter();
    powers.filter(|&&power_w| power_w > 0.0).count()
}

#[test]
fn equal_loads_at_the_edge_at_once_hold_or_shed_some() {
    // By symmetry each of `n` arms sees 28 V behind 0.02 + n * 0.002 ohm, which gives
    // 28^2 / 4 over that at the most.
    for kind in [BranchKind::Link, BranchKind::OneWay] {
        for arms in 2..=8_u16 {
            let most_w = 28.0 * 28.0 / 4.0 / (0.02 + 0.002 * f64::from(arms));
            for exponent in 2..=8 {
                let share = libm::pow(10.0, -f64::from(exponent));
                let under = equal_arms(arms, most_w * (1.0 - share), kind);
                assert_eq!(under, usize::from(arms), "{share} under the edge");
                let over = equal_arms(arms, most_w * (1.0 + share), kind);
                assert!(over > 0 && over < usize::from(arms), "{over} of {arms}");
            }
        }
    }
}

/// `watt` behind a feeder of 0.1 ohm on 28 V behind `source_ohm`.
fn behind_a_feeder(source_ohm: f64, watt: f64) -> Result<NetworkSolution, SystemsError> {
    let mut net = network(&[1], &[feeder(1, 1, 0.0), feeder(2, 1, 0.1)]);
    let loads = [consumer(1, 2, power(watt))];
    net.solve(&[source(1, 28.0, source_ohm)], &loads)
}

#[test]
fn one_load_behind_its_feeder_at_the_edge_holds_or_is_shed() {
    // Through both resistances R a source of V carries V^2 / 4R at the most. The stiffer
    // the source, the less the voltage of the bus bar shows how near that is.
    for source_ohm in [0.01, 0.005, 0.002, 0.001, 0.0005, 0.0002, 0.0001] {
        let most_w = 28.0 * 28.0 / 4.0 / (source_ohm + 0.1);
        for step in 1..=1000 {
            let share = 2e-10 * f64::from(step);
            for (watt, holds) in [
                (most_w * (1.0 - share), true),
                (most_w * (1.0 + share), false),
            ] {
                let solution = behind_a_feeder(source_ohm, watt)
                    .unwrap_or_else(|error| panic!("{source_ohm} ohm, {watt} W: {error}"));
                let taken_w = solution.load_power_w[0];
                assert_eq!(taken_w > 0.0, holds, "{source_ohm} ohm, {watt} W");
                if !holds {
                    assert_eq!(volt(&solution, 1), 28.0);
                }
            }
        }
    }
}
