use super::limits::assert_kirchhoff;
use super::*;

mod service;

/// One-way ring with a turning motor and a limited source on bus 1 feeding a load on
/// bus 1.
pub(super) fn one_way_ring(
    limit_a: f64,
    load_a: f64,
) -> ([BranchSpec; 8], [SourceTerminal; 2], [NetworkLoad; 1]) {
    let branches = [
        tie(1, 1, 2, 1e-6, BranchKind::OneWay),
        tie(2, 1, 4, 1e-12, BranchKind::OneWay),
        tie(3, 2, 3, 2e-3, BranchKind::OneWay),
        tie(4, 3, 1, 2e-3, BranchKind::OneWay),
        tie(5, 4, 3, 1e-12, BranchKind::OneWay),
        feeder(6, 1, 0.0),
        feeder(7, 2, 0.0),
        feeder(8, 1, 0.0),
    ];
    let motor = SourceTerminal {
        limit_a: 0.0,
        ..source(7, 25.0, 1.0)
    };
    let terminals = [limited(6, 30.0, 1e-3, limit_a), motor];
    let loads = [consumer(
        1,
        8,
        LoadLaw::Current {
            ampere: load_a,
            least_v: 10.0,
        },
    )];
    (branches, terminals, loads)
}

type Order = (
    Vec<u16>,
    Vec<BranchSpec>,
    Vec<SourceTerminal>,
    Vec<NetworkLoad>,
);

/// Runs `orders` plus reversed terminal and load lists.
fn four_orders(
    buses: &[u16],
    branches: &[BranchSpec],
    terminals: &[SourceTerminal],
    loads: &[NetworkLoad],
) -> Vec<Order> {
    let mut out: Vec<_> = orders(buses, branches)
        .into_iter()
        .map(|(b, br)| (b, br, terminals.to_vec(), loads.to_vec()))
        .collect();
    let mut rev_t = terminals.to_vec();
    let mut rev_l = loads.to_vec();
    rev_t.reverse();
    rev_l.reverse();
    out.push((buses.to_vec(), branches.to_vec(), rev_t, rev_l));
    out
}

#[test]
fn one_way_ring_with_motor_and_exact_limit_load_holds_in_all_orders() {
    let (branches, terminals, loads) = one_way_ring(100.0, 100.0);
    for (buses, br, terms, lds) in four_orders(&[1, 2, 3, 4], &branches, &terminals, &loads) {
        let mut net = network(&buses, &br);
        let solution = net.solve(&terms, &lds).unwrap();
        let gen_pos = terms.iter().position(|t| t.branch == BranchId(6)).unwrap();
        assert_close(volt(&solution, 1), 25.0, 1e-5);
        assert_close(solution.terminal_current_a[gen_pos], 100.0, 2e-9);
        assert_close(solution.load_power_w[0], 2500.0, 1e-5);
        assert_kirchhoff(&net);
    }
}

#[test]
fn limit_truly_below_load_still_sheds_it() {
    for (limit_a, load_a) in [
        (100.0 - 1e-6, 100.0),
        (100.0, 100.0 + 1e-6),
        (100.0, 100.0 * (1.0 + 1e-8)),
    ] {
        let (branches, terminals, loads) = one_way_ring(limit_a, load_a);
        for (buses, br, terms, lds) in four_orders(&[1, 2, 3, 4], &branches, &terminals, &loads) {
            let mut net = network(&buses, &br);
            let solution = net.solve(&terms, &lds).unwrap();
            assert_eq!(solution.load_power_w[0], 0.0);
            assert_close(volt(&solution, 1), 29.995_005, 1e-5);
            assert_kirchhoff(&net);
        }
    }
}

/// Every permutation of `[1, 2, 3]`.
fn six_bus_orders() -> [[u16; 3]; 6] {
    [
        [1, 2, 3],
        [1, 3, 2],
        [2, 1, 3],
        [2, 3, 1],
        [3, 1, 2],
        [3, 2, 1],
    ]
}

#[test]
fn motor_and_standby_keep_feasible_load_across_bus_orders() {
    let single_branches = [
        tie(1, 1, 3, 0.002, BranchKind::Link),
        tie(2, 3, 2, 0.01, BranchKind::OneWay),
        feeder(3, 1, 0.0),
        feeder(4, 2, 0.0),
        feeder(5, 1, 0.0),
        feeder(6, 2, 0.01),
    ];
    let motor = |emf_v| SourceTerminal {
        limit_a: 0.0,
        ..source(4, emf_v, 0.01)
    };
    let single_terms = [
        limited(3, 28.0, 0.01, 100.0),
        motor(25.0),
        limited(5, 20.0, 0.05, SourceTerminal::NO_LIMIT_A),
    ];
    let loads = [consumer(
        2,
        6,
        LoadLaw::Current {
            ampere: 100.0,
            least_v: 18.0,
        },
    )];
    let mut single_runs: Vec<(Vec<u16>, Vec<BranchSpec>)> = six_bus_orders()
        .into_iter()
        .map(|b| (b.to_vec(), single_branches.to_vec()))
        .collect();
    let mut rev_br = single_branches.to_vec();
    rev_br.reverse();
    single_runs.push((vec![1, 2, 3], rev_br));
    for (buses, br) in single_runs {
        let mut net = network(&buses, &br);
        let solution = net.solve(&single_terms, &loads).unwrap();
        assert_close(volt(&solution, 1), 26.2, 1e-6);
        assert_close(volt(&solution, 2), 25.0, 1e-6);
        assert_close(volt(&solution, 3), 26.0, 1e-6);
        assert_close(solution.load_power_w[0], 2400.0, 1e-6);
        assert_kirchhoff(&net);
    }

    let mut two_br = single_branches.to_vec();
    two_br.push(feeder(7, 1, 0.0));
    let two_terms = [
        limited(3, 28.0, 0.01, 50.0),
        motor(24.0),
        limited(5, 20.0, 0.05, SourceTerminal::NO_LIMIT_A),
        limited(7, 28.0, 0.01, 50.0),
    ];
    for buses in six_bus_orders() {
        let mut net = network(&buses, &two_br);
        let solution = net.solve(&two_terms, &loads).unwrap();
        assert_close(volt(&solution, 1), 25.2, 1e-6);
        assert_close(volt(&solution, 2), 24.0, 1e-6);
        assert_close(volt(&solution, 3), 25.0, 1e-6);
        assert_close(solution.load_power_w[0], 2300.0, 1e-6);
        assert_kirchhoff(&net);
    }
}

/// Checks exact bit equality of a solution's sweeps, bus voltages, terminal currents,
/// and load powers against the expected figures.
#[track_caller]
fn assert_exact(s: &NetworkSolution, sweeps: u32, vs: &[f64], terms: &[f64], loads: &[f64]) {
    assert_eq!(s.sweeps, sweeps);
    for (i, &ev) in vs.iter().enumerate() {
        let bus = u16::try_from(i + 1).unwrap();
        assert_eq!(volt(s, bus).to_bits(), ev.to_bits(), "bus {bus}");
    }
    assert_eq!(
        s.terminal_current_a
            .iter()
            .copied()
            .map(f64::to_bits)
            .collect::<Vec<_>>(),
        terms.iter().copied().map(f64::to_bits).collect::<Vec<_>>()
    );
    assert_eq!(
        s.load_power_w
            .iter()
            .copied()
            .map(f64::to_bits)
            .collect::<Vec<_>>(),
        loads.iter().copied().map(f64::to_bits).collect::<Vec<_>>()
    );
}

#[test]
fn first_attempt_bits_are_unchanged_when_it_settles() {
    let (ring_br, ring_t, ring_l) = one_way_ring(100.0, 100.0);
    let mut ring = network(&[4, 3, 2, 1], &ring_br);
    let s = ring.solve(&ring_t, &ring_l).unwrap();
    let v = 25.000_000_000_000_004;
    assert_exact(
        &s,
        3,
        &[v, v, v, v],
        &[100.0, -1.776_455_098_164_890_4e-15],
        &[2_500.000_000_000_000_5],
    );

    let idle_br = [
        feeder(1, 1, 0.0),
        feeder(2, 2, 0.0),
        tie(3, 1, 2, 1e-12, BranchKind::OneWay),
    ];
    let mut idle = network(&[1, 2], &idle_br);
    let s = idle
        .solve(&[source(1, 24.0, 0.02), source(2, 24.000_001, 1e12)], &[])
        .unwrap();
    assert_exact(&s, 2, &[24.0, 24.000_001], &[0.0, 0.0], &[]);
    assert_first_single_and_backup();
}

#[track_caller]
fn assert_first_single_and_backup() {
    let mut single = network(
        &[1],
        &[feeder(1, 1, 0.0), feeder(2, 1, 0.0), feeder(3, 1, 0.0)],
    );
    let s = single
        .solve(
            &[
                limited(1, 30.0, 0.01, 25.0),
                limited(2, 25.000_000_000_005, 0.02, SourceTerminal::NO_LIMIT_A),
            ],
            &[consumer(
                1,
                3,
                LoadLaw::Current {
                    ampere: 25.000_000_000_03,
                    least_v: 25.0,
                },
            )],
        )
        .unwrap();
    assert_exact(
        &s,
        2,
        &[25.000_000_000_004_4],
        &[25.0, 2.999_822_612_537_173e-11],
        &[625.000_000_000_859_9],
    );

    let backup_br = [
        feeder(1, 1, 0.0),
        feeder(2, 3, 0.0),
        feeder(3, 1, 0.0),
        tie(4, 3, 1, 2.0, BranchKind::OneWay),
        tie(5, 2, 1, 1e-12, BranchKind::Link),
        feeder(6, 2, 0.0),
    ];
    let motor = SourceTerminal {
        limit_a: 0.0,
        ..source(6, 25.0, 1.0)
    };
    let mut backup = network(&[1, 2, 3], &backup_br);
    let s = backup
        .solve(
            &[
                limited(1, 30.0, 0.001, 300.0),
                limited(2, 24.0, 9000.0, SourceTerminal::NO_LIMIT_A),
                motor,
            ],
            &[consumer(
                1,
                3,
                LoadLaw::Current {
                    ampere: 300.0,
                    least_v: 16.0,
                },
            )],
        )
        .unwrap();
    assert_exact(
        &s,
        12,
        &[
            23.999_999_999_917_836,
            23.999_999_999_917_836,
            23.999_999_999_917_854,
        ],
        &[300.0, 9.127_252_963_329_722e-15, 0.0],
        &[7_199.999_999_975_351],
    );
}
