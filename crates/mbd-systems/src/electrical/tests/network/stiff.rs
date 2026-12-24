use super::*;

/// 28 V behind `source_ohm` on bus 1, a tie of `tie_ohm` to bus 2 and 1 ohm there.
fn through_a_tie(source_ohm: f64, tie_ohm: f64) -> Result<NetworkSolution, SystemsError> {
    let mut net = network(
        &[1, 2],
        &[
            feeder(10, 1, 0.0),
            tie(11, 1, 2, tie_ohm, BranchKind::Link),
            feeder(12, 2, 0.0),
        ],
    );
    let loads = [consumer(2, 12, LoadLaw::Resistance { ohm: 1.0 })];
    net.solve(&[source(10, 28.0, source_ohm)], &loads)
}

#[test]
fn smallest_resistances_are_solved_right() {
    // From 0.01 ohm down to a tie beside which every other resistance is lost to
    // rounding, on either side of 0.05 ohm.
    for exponent in 2..=20 {
        let ohm = libm::pow(10.0, -f64::from(exponent));
        for solution in [through_a_tie(0.05, ohm), through_a_tie(ohm, 0.05)] {
            let solution = solution.unwrap();
            let current = 28.0 / (1.05 + ohm);
            assert_close(volt(&solution, 2), current, 1e-12);
            assert_close(ampere(&solution, 11), current, 1e-12);
            assert_close(solution.terminal_current_a[0], current, 1e-12);
        }
    }
}

#[test]
fn idle_generator_behind_micro_ohms_stands_at_its_voltage() {
    // A generator that takes no current, with nothing drawing on three bus bars tied
    // by some micro-ohms: rounding must not make it seem to be charged.
    for micro_ohm in 1..=40_u32 {
        let tie_ohm = 0.25e-6 * f64::from(micro_ohm);
        for (bus, volts) in [(1, 27.5), (2, 28.0), (3, 28.5)] {
            let mut net = network(
                &[1, 2, 3],
                &[
                    feeder(10, bus, 0.0),
                    tie(11, 1, 2, tie_ohm, BranchKind::Link),
                    tie(12, 2, 3, 1.7 * tie_ohm, BranchKind::Link),
                ],
            );
            let solution = net.solve(&[limited(10, volts, 0.0225, 300.0)], &[]);
            let solution = solution.unwrap();
            for each in [1, 2, 3] {
                assert_close(volt(&solution, each), volts, 1e-14);
            }
            assert!(solution.terminal_current_a[0] < 1e-9);
        }
    }
}

#[test]
fn next_to_nothing_behind_stiff_and_slack_ties_is_solved() {
    // 25.6 V behind 1e11 ohm hold 0.23 ohm at 5e-11 V, too little for any other load.
    // The last digit of the first voltages makes 1,100 A in the link of 3e-12 ohm.
    let mut net = network(
        &[1, 2, 3, 4, 5],
        &[
            tie(1, 1, 3, 1_325.154_929_793_496_6, BranchKind::OneWay),
            tie(2, 3, 4, 3.170_590_496_236_634_8e-12, BranchKind::OneWay),
            tie(3, 4, 2, 38.186_694_032_703_33, BranchKind::Link),
            tie(4, 4, 5, 113_675_143.057_351_6, BranchKind::Link),
            feeder(5, 1, 0.0),
            feeder(6, 1, 9.907_514_419_022_017e-11),
            feeder(7, 1, 0.080_875_976_495_895_81),
            feeder(8, 5, 8.058_101_586_026_004e-10),
            feeder(9, 5, 0.001_972_555_207_831_413),
            feeder(10, 2, 0.174_658_695_177_145_47),
            feeder(11, 4, 0.0),
        ],
    );
    let power = |watt: f64, least_v: f64| LoadLaw::Power { watt, least_v };
    let held_ohm = 0.145_354_177_007_976_2;
    let slack_ohm = 562_710_993_045_540.5;
    let loads = [
        consumer(1, 6, power(8_676.462_943_191_364, 19.6)),
        consumer(1, 7, LoadLaw::Resistance { ohm: held_ohm }),
        consumer(5, 8, LoadLaw::Resistance { ohm: slack_ohm }),
        consumer(5, 9, power(1.206_929_829_720_115_6e-13, 19.6)),
        consumer(2, 10, power(0.000_816_229_178_816_912_4, 8.4)),
        consumer(4, 11, power(0.000_731_212_846_915_636_5, 14.0)),
    ];
    let source_ohm = 106_326_283_516.728_42;
    let terminals = [source(5, 25.597_422_940_815_566, source_ohm)];
    let solution = net.solve(&terminals, &loads).unwrap();
    let ohm = held_ohm + 0.080_875_976_495_895_81;
    let bus_v = 25.597_422_940_815_566 * ohm / (source_ohm + ohm);
    for bus in [1, 2, 3, 4] {
        assert_close(volt(&solution, bus) / bus_v, 1.0, 1e-11);
    }
    let last = slack_ohm / (slack_ohm + 113_675_143.057_351_6);
    assert_close(volt(&solution, 5) / bus_v, last, 1e-11);
    for place in [0, 3, 4, 5] {
        assert_eq!(solution.load_power_w[place], 0.0);
    }
}
