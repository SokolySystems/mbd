use super::*;

/// A full battery of 24 V on bus 1, a generator of 28.5 V on bus 2, a one-way link of
/// `link_ohm` from bus 1 to bus 2, and `law` on bus 1.
fn behind_a_link(link_ohm: f64, law: Option<LoadLaw>) -> NetworkSolution {
    let mut net = network(
        &[1, 2],
        &[
            feeder(1, 1, 0.0),
            feeder(2, 2, 0.0),
            tie(3, 1, 2, link_ohm, BranchKind::OneWay),
            feeder(4, 1, 0.0),
        ],
    );
    let battery = SourceTerminal {
        accepts_current: false,
        ..source(1, 24.0, 0.02)
    };
    let loads: Vec<NetworkLoad> = law.iter().map(|&law| consumer(1, 4, law)).collect();
    net.solve(&[battery, limited(2, 28.5, 0.001, 300.0)], &loads)
        .unwrap()
}

/// The three laws, each taking about `ampere` at 24 V.
fn laws(ampere: f64) -> [LoadLaw; 3] {
    [
        LoadLaw::Current {
            ampere,
            least_v: 18.0,
        },
        LoadLaw::Power {
            watt: 24.0 * ampere,
            least_v: 18.0,
        },
        LoadLaw::Resistance { ohm: 24.0 / ampere },
    ]
}

#[test]
fn load_of_nothing_does_not_lift_its_bus() {
    let bare = behind_a_link(0.005, None);
    assert_close(volt(&bare, 1), 24.0, 1e-14);
    let [current, power, _] = laws(0.0);
    for law in [current, power] {
        let idle = behind_a_link(0.005, Some(law));
        assert_close(volt(&idle, 1), 24.0, 1e-14);
        assert_close(volt(&idle, 2), 28.5, 1e-14);
        assert_eq!(ampere(&idle, 3), 0.0);
    }
}

#[test]
fn smallest_load_stands_at_its_own_battery_and_not_across_the_link() {
    // 1e-15 A to 1 A through links of 1e-7 ohm to 1 ohm: the battery carries the load
    // whatever its size, and nothing comes backwards through the link.
    for ohm_exponent in 0..=7 {
        let link_ohm = libm::pow(10.0, -f64::from(ohm_exponent));
        for exponent in 0..=15 {
            let ampere = libm::pow(10.0, -f64::from(exponent));
            for law in laws(ampere) {
                let solution = behind_a_link(link_ohm, Some(law));
                let bus_v = volt(&solution, 1);
                let what = format!("{law:?} behind {link_ohm} ohm: {bus_v} V");
                assert!((bus_v - 24.0).abs() <= 0.021 * ampere + 1e-13, "{what}");
                assert!((volt(&solution, 2) - 28.5).abs() <= 1e-13, "{what}");
            }
        }
    }
}

/// 28 V that give nothing on bus 2, a tie of `tie_ohm` to bus 3, and a full battery of
/// 22 V on bus 1 with a one-way link to bus 3. Nothing draws on them; a generator of
/// 28.5 V stands alone on bus 4.
fn beside_an_idle_source(tie_ohm: f64, accepts_current: bool) -> NetworkSolution {
    let mut net = network(
        &[1, 2, 3, 4],
        &[
            feeder(10, 1, 0.0),
            feeder(11, 2, 0.0),
            feeder(12, 4, 0.0),
            tie(13, 1, 3, 0.002, BranchKind::OneWay),
            tie(14, 2, 3, tie_ohm, BranchKind::Link),
        ],
    );
    let full = SourceTerminal {
        accepts_current: false,
        ..source(10, 22.0, 0.03)
    };
    let idle = SourceTerminal {
        accepts_current,
        ..source(11, 28.0, 0.007)
    };
    let alone = limited(12, 28.5, 0.013, 100.0);
    net.solve(&[full, idle, alone], &[]).unwrap()
}

#[test]
fn idle_source_across_the_link_does_not_lift_a_bus() {
    // Rounding leaves the idle source a hair above or below its bus bar.
    for step in 1..=200_u32 {
        let tie_ohm = 0.25e-6 * f64::from(step);
        for accepts_current in [false, true] {
            let solution = beside_an_idle_source(tie_ohm, accepts_current);
            for (bus, volts) in [(1, 22.0), (2, 28.0), (3, 28.0), (4, 28.5)] {
                assert_close(volt(&solution, bus), volts, 1e-14);
            }
        }
    }
}
