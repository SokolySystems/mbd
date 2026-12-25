use super::*;
use crate::BranchState;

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

    pub(super) fn check_retried_load(
        self,
        case: &Case,
        tops: &[f64],
        load: &NetworkLoad,
        branch: (&BranchSpec, &BranchState),
        bus_v: f64,
        power_w: f64,
    ) {
        let (spec, state) = branch;
        let top_v = case
            .net
            .buses()
            .iter()
            .position(|&id| id == load.bus)
            .map_or(0.0, |i| tops[i]);
        if !matches!(self, Self::Retried) || !state.closed || top_v <= 0.0 {
            return;
        }
        assert!(power_w >= 0.0, "negative power {power_w} W on fed load");
        let (demand, least_v) = match load.law {
            LoadLaw::Resistance { .. } => return,
            LoadLaw::Power { watt, least_v } => (watt, least_v),
            LoadLaw::Current { ampere, least_v } => (ampere, least_v),
        };
        if demand > 0.0 {
            assert!(state.current_a > 0.0, "fed load dropped on retry");
        }
        let at_load_v = bus_v - state.current_a * spec.resistance_ohm;
        assert!(
            at_load_v >= least_v * (1.0 - 1.0e-9),
            "load-end {at_load_v} V under {least_v} V on retry"
        );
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

    check_load_end_control();
    check_zero_demand_beside_ring();
}

fn check_load_end_control() {
    let mut control = Case::new(4);
    control.tie(1, 2, 0.002, BranchKind::Link);
    control.tie(2, 3, 0.02, BranchKind::OneWay);
    control.tie(3, 1, 0.02, BranchKind::OneWay);
    control.terminal(1, limited(4, 28.5, 0.01, 100.0), true);
    control.terminal(
        3,
        SourceTerminal {
            limit_a: 0.0,
            ..source(5, 24.0, 0.025)
        },
        true,
    );
    control.terminal(1, limited(6, 24.0, 0.05, SourceTerminal::NO_LIMIT_A), true);
    control.load(
        3,
        LoadLaw::Current {
            ampere: 100.0,
            least_v: 18.0,
        },
        0.01,
    );
    control.terminal(4, limited(8, 26.0, 1.0, 25.0), true);
    control.load(
        4,
        LoadLaw::Current {
            ampere: 1.0,
            least_v: 1.0,
        },
        24.0,
    );
    let mut seen_c = Seen::default();
    let sol_c = check_retried(&mut control, 1e-9, &mut seen_c);
    assert!(sol_c.terminal_current_a[0] > control.terminals[0].limit_a);
    assert_close(sol_c.load_power_w[1], 1.0, 1e-9);
}

fn check_zero_demand_beside_ring() {
    let mut zero = Case::new(4);
    zero.tie(1, 2, 1e-6, BranchKind::OneWay);
    zero.tie(1, 4, 1e-12, BranchKind::OneWay);
    zero.tie(2, 3, 2e-3, BranchKind::OneWay);
    zero.tie(3, 1, 2e-3, BranchKind::OneWay);
    zero.tie(4, 3, 1e-12, BranchKind::OneWay);
    zero.terminal(1, limited(6, 30.0, 1e-3, 100.0), true);
    zero.terminal(
        2,
        SourceTerminal {
            limit_a: 0.0,
            ..source(7, 25.0, 1.0)
        },
        true,
    );
    zero.load(
        1,
        LoadLaw::Current {
            ampere: 100.0,
            least_v: 10.0,
        },
        0.0,
    );
    zero.load(
        1,
        LoadLaw::Current {
            ampere: 0.0,
            least_v: 10.0,
        },
        0.0,
    );
    zero.load(
        1,
        LoadLaw::Power {
            watt: 0.0,
            least_v: 10.0,
        },
        0.0,
    );
    let mut seen_z = Seen::default();
    let sol_z = check_retried(&mut zero, 1e-9, &mut seen_z);
    assert!(sol_z.terminal_current_a[0] > zero.terminals[0].limit_a);
    assert_eq!(sol_z.load_power_w[1], 0.0);
    assert_eq!(sol_z.load_power_w[2], 0.0);
}
