use mbd_core::ComponentId;

use crate::electrical::{
    BranchId, BranchKind, BranchSpec, BusId, ElectricalNetwork, LoadLaw, NetworkLoad,
    NetworkSolution, SourceTerminal,
};
use crate::error::SystemsError;

mod backward;
mod edge;
mod idle;
mod laws;
mod limits;
mod links;
mod random;
mod refusals;
mod retry;
mod shedding;
mod start;
mod stiff;

/// Fails unless `actual` is `expected` within the share `relative` of the larger of
/// `expected` and one.
#[track_caller]
pub(super) fn assert_close(actual: f64, expected: f64, relative: f64) {
    let scale = expected.abs().max(1.0);
    assert!(
        (actual - expected).abs() <= relative * scale,
        "{actual} is not {expected} within {relative}"
    );
}

/// A terminal with no current limit that accepts current, like a battery.
fn source(branch: u16, open_circuit_v: f64, resistance_ohm: f64) -> SourceTerminal {
    SourceTerminal {
        branch: BranchId(branch),
        open_circuit_v,
        resistance_ohm,
        limit_a: SourceTerminal::NO_LIMIT_A,
        accepts_current: true,
    }
}

/// A terminal with a current limit that accepts no current, like a generator.
fn limited(branch: u16, open_circuit_v: f64, resistance_ohm: f64, limit_a: f64) -> SourceTerminal {
    SourceTerminal {
        limit_a,
        accepts_current: false,
        ..source(branch, open_circuit_v, resistance_ohm)
    }
}

fn consumer(bus: u16, branch: u16, law: LoadLaw) -> NetworkLoad {
    NetworkLoad {
        component: ComponentId(0),
        bus: BusId(bus),
        branch: BranchId(branch),
        law,
    }
}

fn tie(id: u16, from: u16, to: u16, resistance_ohm: f64, kind: BranchKind) -> BranchSpec {
    BranchSpec {
        id: BranchId(id),
        from: BusId(from),
        to: BusId(to),
        resistance_ohm,
        kind,
    }
}

fn feeder(id: u16, bus: u16, resistance_ohm: f64) -> BranchSpec {
    BranchSpec::feeder(BranchId(id), BusId(bus), resistance_ohm)
}

/// A network of `buses` with every one of `branches` closed.
fn network(buses: &[u16], branches: &[BranchSpec]) -> ElectricalNetwork {
    let mut net = ElectricalNetwork::new();
    for &bus in buses {
        net.add_bus(BusId(bus)).unwrap();
    }
    for &branch in branches {
        net.add_branch(branch, true).unwrap();
    }
    net
}

/// Normal, reversed bus order, and reversed branch order for permutation checks.
fn orders(buses: &[u16], branches: &[BranchSpec]) -> Vec<(Vec<u16>, Vec<BranchSpec>)> {
    let mut rev_branches = branches.to_vec();
    rev_branches.reverse();
    let mut out = vec![(buses.to_vec(), branches.to_vec())];
    if buses.len() > 1 {
        let mut rev_buses = buses.to_vec();
        rev_buses.reverse();
        out.push((rev_buses, branches.to_vec()));
    }
    out.push((buses.to_vec(), rev_branches));
    out
}

fn volt(solution: &NetworkSolution, bus: u16) -> f64 {
    solution.voltage_v(BusId(bus)).unwrap()
}

fn ampere(solution: &NetworkSolution, branch: u16) -> f64 {
    solution.current_a(BranchId(branch)).unwrap()
}

/// Every figure of a solution, as its bits.
fn bits(solution: &NetworkSolution) -> Vec<u64> {
    let volts = solution.bus_voltage_v.iter().map(|&(_, volt)| volt);
    let amperes = solution.branch_current_a.iter().map(|&(_, ampere)| ampere);
    volts
        .chain(amperes)
        .chain(solution.terminal_current_a.iter().copied())
        .chain(solution.load_power_w.iter().copied())
        .map(f64::to_bits)
        .collect()
}

/// A source on bus 1 by feeder 10, a tie 11 of 0.01 ohm to bus 2, a load on bus 2 by
/// feeder 12.
fn two_bus_network() -> ElectricalNetwork {
    network(
        &[1, 2],
        &[
            feeder(10, 1, 0.0),
            tie(11, 1, 2, 0.01, BranchKind::Link),
            feeder(12, 2, 0.0),
        ],
    )
}

#[test]
fn two_bus_loop_follows_ohms_law() {
    let mut net = two_bus_network();
    let loads = [consumer(2, 12, LoadLaw::Resistance { ohm: 1.0 })];
    let solution = net.solve(&[source(10, 28.0, 0.05)], &loads).unwrap();
    // One loop: 28 V round 0.05 + 0.01 + 1 ohm. The source loses 0.05 ohm of it, and
    // the load of 1 ohm shows the current as its voltage.
    let current = 28.0 / 1.06;
    assert_close(volt(&solution, 1), 28.0 - 0.05 * current, 1e-12);
    assert_close(volt(&solution, 2), current, 1e-12);
    // A tie counts from `from` to `to`, a feeder from the bus bar to what hangs on it.
    assert_close(ampere(&solution, 11), current, 1e-12);
    assert_close(ampere(&solution, 10), -current, 1e-12);
    assert_close(ampere(&solution, 12), current, 1e-12);
    assert_close(solution.terminal_current_a[0], current, 1e-12);
    assert_close(solution.load_power_w[0], current * current, 1e-12);
    // A network of resistances is one linear solve.
    assert_eq!(solution.sweeps, 1);
    assert!(solution.settled);
    // The currents are also left on the branches.
    let state = net.branch_state(BranchId(11)).unwrap();
    assert_eq!(state.current_a.to_bits(), ampere(&solution, 11).to_bits());
}

#[test]
fn three_buses_and_two_sources_follow_millman() {
    // 28 V behind 0.02 ohm on bus 1 and 26 V behind 0.04 ohm on bus 2, each tied by
    // 0.01 ohm to bus 3, which carries 0.5 ohm.
    let mut net = network(
        &[1, 2, 3],
        &[
            feeder(10, 1, 0.0),
            feeder(11, 2, 0.0),
            tie(12, 1, 3, 0.01, BranchKind::Link),
            tie(13, 2, 3, 0.01, BranchKind::Link),
            feeder(14, 3, 0.0),
        ],
    );
    let terminals = [source(10, 28.0, 0.02), source(11, 26.0, 0.04)];
    let loads = [consumer(3, 14, LoadLaw::Resistance { ohm: 0.5 })];
    let solution = net.solve(&terminals, &loads).unwrap();
    // Seen from bus 3 the sources stand behind 0.03 and 0.05 ohm. Millman: the bus is
    // the sum of E/R over the sum of the conductances, the load among them.
    let v3 = (28.0 / 0.03 + 26.0 / 0.05) / (1.0 / 0.03 + 1.0 / 0.05 + 1.0 / 0.5);
    let i1 = (28.0 - v3) / 0.03;
    let i2 = (26.0 - v3) / 0.05;
    assert_close(volt(&solution, 3), v3, 1e-12);
    assert_close(volt(&solution, 1), 28.0 - 0.02 * i1, 1e-12);
    assert_close(volt(&solution, 2), 26.0 - 0.04 * i2, 1e-12);
    assert_close(solution.terminal_current_a[0], i1, 1e-12);
    // Bus 3 stands above 26 V, so the second source takes current.
    assert!(i2 < 0.0);
    // The currents are differences of nearly equal voltages over small resistances,
    // so they keep fewer figures than the voltages.
    assert_close(solution.terminal_current_a[1], i2, 1e-11);
    assert_close(ampere(&solution, 12), i1, 1e-11);
    assert_close(ampere(&solution, 13), i2, 1e-11);
    assert_close(solution.load_power_w[0], v3 * v3 / 0.5, 1e-12);
    assert_eq!(solution.sweeps, 1);
}

#[test]
fn opened_tie_splits_the_island_and_the_dead_side_reads_zero() {
    let mut net = two_bus_network();
    let terminals = [source(10, 28.0, 0.05)];
    let loads = [consumer(2, 12, LoadLaw::Resistance { ohm: 1.0 })];
    let joined = net.solve(&terminals, &loads).unwrap();
    net.set_closed(BranchId(11), false).unwrap();
    assert_eq!(net.branch_state(BranchId(11)).unwrap().current_a, 0.0);
    let split = net.solve(&terminals, &loads).unwrap();
    // Bus 1 carries nothing and shows the open-circuit voltage; bus 2 has no source.
    assert_close(volt(&split, 1), 28.0, 1e-12);
    assert_eq!(volt(&split, 2), 0.0);
    assert_eq!(ampere(&split, 11), 0.0);
    assert_eq!(ampere(&split, 12), 0.0);
    assert_eq!(split.load_power_w[0], 0.0);
    assert_close(split.terminal_current_a[0], 0.0, 1e-12);
    // Closed again, the first solution comes back bit for bit: nothing was kept.
    net.set_closed(BranchId(11), true).unwrap();
    let rejoined = net.solve(&terminals, &loads).unwrap();
    assert_eq!(bits(&rejoined), bits(&joined));
}

#[test]
fn open_feeders_carry_nothing() {
    let mut net = two_bus_network();
    let terminals = [source(10, 28.0, 0.05)];
    let loads = [consumer(2, 12, LoadLaw::Resistance { ohm: 1.0 })];
    net.set_closed(BranchId(12), false).unwrap();
    let unloaded = net.solve(&terminals, &loads).unwrap();
    assert_eq!(unloaded.load_power_w[0], 0.0);
    assert_close(volt(&unloaded, 2), 28.0, 1e-12);
    net.set_closed(BranchId(12), true).unwrap();
    net.set_closed(BranchId(10), false).unwrap();
    let unfed = net.solve(&terminals, &loads).unwrap();
    assert_eq!(unfed.bus_voltage_v, [(BusId(1), 0.0), (BusId(2), 0.0)]);
    assert_eq!(unfed.terminal_current_a[0], 0.0);
    assert_eq!(unfed.load_power_w[0], 0.0);
}

#[test]
fn network_without_a_source_is_dead() {
    let mut net = network(
        &[1, 2],
        &[
            tie(10, 1, 2, 0.01, BranchKind::Link),
            feeder(11, 1, 0.0),
            feeder(12, 2, 0.0),
            feeder(13, 2, 0.0),
        ],
    );
    let loads = [
        consumer(1, 11, LoadLaw::Resistance { ohm: 1.0 }),
        consumer(
            2,
            12,
            LoadLaw::Current {
                ampere: 5.0,
                least_v: 10.0,
            },
        ),
    ];
    // A terminal of 0 V, like a motor at rest, feeds nothing.
    let at_rest = SourceTerminal {
        limit_a: 0.0,
        ..source(13, 0.0, 0.025)
    };
    let cases: [&[SourceTerminal]; 2] = [&[], &[at_rest]];
    for terminals in cases {
        let solution = net.solve(terminals, &loads).unwrap();
        assert!(solution.bus_voltage_v.iter().all(|&(_, volt)| volt == 0.0));
        assert!(
            solution
                .branch_current_a
                .iter()
                .all(|&(_, ampere)| ampere == 0.0)
        );
        assert_eq!(solution.load_power_w, [0.0, 0.0]);
        assert_eq!(solution.sweeps, 1);
        assert!(solution.settled);
    }
}

/// Three buses with every kind of part: a battery on bus 1, a generator limited to
/// 60 A on bus 2, a tie 1-2, a one-way link 2-3, and loads of every law.
fn mixed(watt: f64) -> (ElectricalNetwork, [SourceTerminal; 2], [NetworkLoad; 4]) {
    let net = network(
        &[1, 2, 3],
        &[
            feeder(1, 1, 0.0),
            feeder(2, 2, 0.0),
            tie(3, 1, 2, 0.004, BranchKind::Link),
            tie(4, 2, 3, 0.006, BranchKind::OneWay),
            feeder(5, 1, 0.01),
            feeder(6, 3, 0.005),
            feeder(7, 3, 0.0),
            feeder(8, 2, 0.0),
        ],
    );
    let terminals = [source(1, 28.0, 0.02), limited(2, 28.5, 0.015, 60.0)];
    let loads = [
        consumer(1, 5, LoadLaw::Resistance { ohm: 2.0 }),
        consumer(
            3,
            6,
            LoadLaw::Power {
                watt,
                least_v: 18.0,
            },
        ),
        consumer(
            3,
            7,
            LoadLaw::Current {
                ampere: 15.0,
                least_v: 16.0,
            },
        ),
        consumer(2, 8, LoadLaw::Resistance { ohm: 1.5 }),
    ];
    (net, terminals, loads)
}

#[test]
fn currents_and_power_are_conserved() {
    // A light case, and one that drives the generator to its limit.
    for watt in [400.0, 4000.0] {
        let (mut net, terminals, loads) = mixed(watt);
        let solution = net.solve(&terminals, &loads).unwrap();
        assert!(solution.settled);
        let given = &solution.terminal_current_a;
        let branch = |id: u16| ampere(&solution, id);
        // Kirchhoff at each bus bar: what the terminal gives leaves by ties and feeders.
        assert_close(given[0] - branch(3) - branch(5), 0.0, 1e-9);
        assert_close(given[1] + branch(3) - branch(4) - branch(8), 0.0, 1e-9);
        assert_close(branch(4) - branch(6) - branch(7), 0.0, 1e-9);
        // Power given at the bus bars is what the loads take and the wires lose.
        let given_w = volt(&solution, 1) * given[0] + volt(&solution, 2) * given[1];
        let lost_w = branch(3) * branch(3) * 0.004
            + branch(4) * branch(4) * 0.006
            + branch(5) * branch(5) * 0.01
            + branch(6) * branch(6) * 0.005;
        let taken_w: f64 = solution.load_power_w.iter().sum();
        assert_close(given_w, taken_w + lost_w, 1e-9);
        assert_close(solution.load_power_w[1], watt, 1e-9);
        if watt > 1000.0 {
            assert_close(given[1], 60.0, 1e-9);
        } else {
            assert!(given[1] < 60.0);
        }
    }
}

#[test]
fn same_input_twice_gives_the_same_bits_and_nothing_is_remembered() {
    let (mut net, terminals, loads) = mixed(400.0);
    let mut twin = net.clone();
    let first = net.solve(&terminals, &loads).unwrap();
    assert_eq!(bits(&twin.solve(&terminals, &loads).unwrap()), bits(&first));
    // Another instant in between leaves no trace on the next.
    let (_, _, heavy) = mixed(4000.0);
    let between = net.solve(&terminals, &heavy).unwrap();
    assert_ne!(bits(&between), bits(&first));
    assert_eq!(bits(&net.solve(&terminals, &loads).unwrap()), bits(&first));
    assert_eq!(net, twin);
}

#[test]
fn building_refuses_bad_parts() {
    let mut net = network(&[1, 2], &[feeder(10, 1, 0.0)]);
    assert!(matches!(
        net.add_bus(BusId(1)),
        Err(SystemsError::DuplicateId { .. })
    ));
    assert!(matches!(
        net.add_branch(feeder(10, 2, 0.0), true),
        Err(SystemsError::DuplicateId { .. })
    ));
    assert!(matches!(
        net.add_branch(tie(11, 1, 3, 0.01, BranchKind::Link), true),
        Err(SystemsError::UnknownId { .. })
    ));
    // A tie needs resistance; a feeder may have none but not less.
    for ohm in [0.0, -0.01, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            net.add_branch(tie(11, 1, 2, ohm, BranchKind::Link), true),
            Err(SystemsError::InvalidParameter { .. })
        ));
    }
    assert!(matches!(
        net.add_branch(feeder(11, 2, -0.01), true),
        Err(SystemsError::InvalidParameter { .. })
    ));
    assert!(matches!(
        net.add_branch(tie(11, 2, 2, 0.0, BranchKind::OneWay), true),
        Err(SystemsError::InvalidConfig { .. })
    ));
    assert!(matches!(
        net.set_closed(BranchId(99), true),
        Err(SystemsError::UnknownId { .. })
    ));
    assert!(matches!(
        net.branch_state(BranchId(99)),
        Err(SystemsError::UnknownId { .. })
    ));
    assert_eq!(net.buses(), [BusId(1), BusId(2)]);
    assert_eq!(net.branches().len(), 1);
}

#[test]
fn solve_refuses_bad_input_and_changes_nothing() {
    let mut net = two_bus_network();
    let good = [source(10, 28.0, 0.05)];
    let load = consumer(2, 12, LoadLaw::Resistance { ohm: 1.0 });
    net.solve(&good, &[load]).unwrap();
    let before = net.clone();
    type Solved = Result<NetworkSolution, SystemsError>;
    let config = |result: Solved| matches!(result, Err(SystemsError::InvalidConfig { .. }));
    let parameter = |result: Solved| matches!(result, Err(SystemsError::InvalidParameter { .. }));
    // Feeders: unknown, a tie taken for one, one taken twice, one of another bus.
    assert!(matches!(
        net.solve(&[source(99, 28.0, 0.05)], &[]),
        Err(SystemsError::UnknownId { .. })
    ));
    assert!(config(net.solve(&[source(11, 28.0, 0.05)], &[])));
    assert!(config(net.solve(&[good[0], good[0]], &[])));
    let astray = consumer(1, 12, LoadLaw::Resistance { ohm: 1.0 });
    assert!(config(net.solve(&good, &[astray])));
    // Terminals: figures that are not finite or are below zero, and no resistance.
    for bad in [
        source(10, f64::NAN, 0.05),
        source(10, -1.0, 0.05),
        source(10, 28.0, f64::INFINITY),
        source(10, 28.0, 0.0),
        limited(10, 28.0, 0.05, -1.0),
        limited(10, 28.0, 0.05, f64::NAN),
    ] {
        assert!(parameter(net.solve(&[bad], &[load])));
    }
    // Loads: no resistance, power or current below zero, no least voltage.
    for law in [
        LoadLaw::Resistance { ohm: 0.0 },
        LoadLaw::Power {
            watt: -1.0,
            least_v: 18.0,
        },
        LoadLaw::Power {
            watt: 100.0,
            least_v: 0.0,
        },
        LoadLaw::Current {
            ampere: f64::NAN,
            least_v: 18.0,
        },
        LoadLaw::Current {
            ampere: 5.0,
            least_v: -1.0,
        },
    ] {
        assert!(parameter(net.solve(&good, &[consumer(2, 12, law)])));
    }
    assert_eq!(net, before);
}
