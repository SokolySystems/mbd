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

/// Fails unless `solution` is right, or is refused where `may_refuse` holds.
#[track_caller]
fn assert_right_or_refused(
    solution: &Result<NetworkSolution, SystemsError>,
    round_ohm: f64,
    may_refuse: bool,
) {
    match solution {
        Ok(solution) => {
            let current = 28.0 / round_ohm;
            assert_close(volt(solution, 2), current, 1e-6);
            assert_close(ampere(solution, 11), current, 1e-6);
            assert_close(solution.terminal_current_a[0], current, 1e-6);
        }
        Err(error) => {
            assert!(may_refuse, "{error}");
            assert!(matches!(error, SystemsError::Rejected { .. }), "{error}");
        }
    }
}

#[test]
fn smallest_resistances_are_solved_right_or_refused() {
    // From 0.01 ohm down to a resistance beside which the others are lost to
    // rounding: down to 1e-7 ohm there is a solution, and no wrong one below.
    for exponent in 2..=20 {
        let ohm = libm::pow(10.0, -f64::from(exponent));
        let may_refuse = exponent > 7;
        let solution = through_a_tie(0.05, ohm);
        assert_right_or_refused(&solution, 1.05 + ohm, may_refuse);
        let solution = through_a_tie(ohm, 0.05);
        assert_right_or_refused(&solution, 1.05 + ohm, may_refuse);
    }
    // The current through 1e-14 ohm cannot be read off two voltages of 27 V.
    assert!(through_a_tie(0.05, 1e-14).is_err());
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
