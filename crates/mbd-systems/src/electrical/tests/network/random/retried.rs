use super::*;

/// Whether the checker verifies a strict first attempt or a retried solve.
#[derive(Clone, Copy)]
pub(super) enum Attempt {
    First,
    Retried,
}

impl Attempt {
    pub(super) fn limit_a(self, limit_a: f64) -> f64 {
        match self {
            Self::First => limit_a,
            Self::Retried => {
                let raised = limit_a * (1.0 + 1.0e-9);
                if limit_a.is_finite() && limit_a > 0.0 && raised.is_finite() {
                    raised
                } else {
                    limit_a
                }
            }
        }
    }
}

/// Runs a retried solve through the checker using the raised limits for terminal checks.
fn check_retried(case: &mut Case, left_a: f64, seen: &mut Seen) -> NetworkSolution {
    check_with(case, left_a, Attempt::Retried, seen)
}

#[test]
fn retried_solves_pass_checker_with_raised_limits() {
    let mut balanced = Case::new(3);
    balanced.terminal(1, limited(1, 28.0, 0.01, 25.0), true);
    balanced.terminal(2, source(2, 24.0, 0.02), true);
    balanced.tie(1, 3, 0.01, BranchKind::Link);
    balanced.tie(2, 3, 0.001, BranchKind::OneWay);
    balanced.tie(1, 2, 0.001, BranchKind::OneWay);
    balanced.load(
        1,
        LoadLaw::Current {
            ampere: 25.0,
            least_v: 10.0,
        },
        0.0,
    );
    let mut seen = Seen::default();
    let sol = check_retried(&mut balanced, 1e-9, &mut seen);
    assert!(sol.terminal_current_a[0] > balanced.terminals[0].limit_a);
    assert!(seen.at_limit >= 1);

    let mut unheld = Case::new(3);
    unheld.tie(1, 2, 0.002, BranchKind::Link);
    unheld.tie(2, 3, 0.02, BranchKind::OneWay);
    unheld.tie(3, 1, 0.02, BranchKind::OneWay);
    unheld.terminal(1, limited(4, 28.5, 0.01, 100.0), true);
    unheld.terminal(
        3,
        SourceTerminal {
            limit_a: 0.0,
            ..source(5, 24.0, 0.025)
        },
        true,
    );
    unheld.terminal(1, limited(6, 24.0, 0.05, SourceTerminal::NO_LIMIT_A), true);
    unheld.load(
        3,
        LoadLaw::Current {
            ampere: 100.0,
            least_v: 18.0,
        },
        0.01,
    );
    let mut seen_u = Seen::default();
    let sol_u = check_retried(&mut unheld, 1e-9, &mut seen_u);
    assert!(sol_u.terminal_current_a[0] > unheld.terminals[0].limit_a);
    assert!(seen_u.at_limit >= 1);

    let mut ring = Case::new(4);
    ring.tie(1, 2, 1e-6, BranchKind::OneWay);
    ring.tie(1, 4, 1e-12, BranchKind::OneWay);
    ring.tie(2, 3, 2e-3, BranchKind::OneWay);
    ring.tie(3, 1, 2e-3, BranchKind::OneWay);
    ring.tie(4, 3, 1e-12, BranchKind::OneWay);
    ring.terminal(1, limited(6, 30.0, 1e-3, 100.0), true);
    ring.terminal(
        2,
        SourceTerminal {
            limit_a: 0.0,
            ..source(7, 25.0, 1.0)
        },
        true,
    );
    ring.load(
        1,
        LoadLaw::Current {
            ampere: 100.0,
            least_v: 10.0,
        },
        0.0,
    );
    let mut seen_r = Seen::default();
    let sol_r = check_retried(&mut ring, 1e-9, &mut seen_r);
    assert!(sol_r.terminal_current_a[0] > ring.terminals[0].limit_a);
    assert!(seen_r.at_limit >= 1);
}
