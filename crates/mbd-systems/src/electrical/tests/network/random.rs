use super::*;

mod chains;
mod light;
mod range;
mod retried;

/// Numbers that are the same on every machine: a linear congruential generator of 64
/// bits, read from its upper bits.
struct Dice(u64);

impl Dice {
    /// A number from 0 up to but not 1.
    fn roll(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1_u64 << 53) as f64
    }

    fn between(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.roll()
    }

    fn chance(&mut self, share: f64) -> bool {
        self.roll() < share
    }

    fn pick(&mut self, items: &[f64]) -> f64 {
        items[(self.roll() * items.len() as f64) as usize]
    }

    fn bus(&mut self, buses: u16) -> u16 {
        1 + (self.roll() * f64::from(buses)) as u16
    }
}

/// A network with what hangs on it; every terminal and load gets a feeder of its own.
struct Case {
    net: ElectricalNetwork,
    terminals: Vec<SourceTerminal>,
    loads: Vec<NetworkLoad>,
    /// Whether the feeder of each terminal is closed.
    closed: Vec<bool>,
    branches: u16,
}

impl Case {
    fn new(buses: u16) -> Self {
        let mut net = ElectricalNetwork::new();
        for bus in 1..=buses {
            net.add_bus(BusId(bus)).unwrap();
        }
        Self {
            net,
            terminals: Vec::new(),
            loads: Vec::new(),
            closed: Vec::new(),
            branches: 0,
        }
    }

    fn branch(&mut self, spec: impl Fn(u16) -> BranchSpec, closed: bool) -> u16 {
        self.branches += 1;
        self.net.add_branch(spec(self.branches), closed).unwrap();
        self.branches
    }

    fn tie(&mut self, from: u16, to: u16, ohm: f64, kind: BranchKind) {
        self.branch(|id| tie(id, from, to, ohm, kind), true);
    }

    fn terminal(&mut self, bus: u16, terminal: SourceTerminal, closed: bool) {
        let branch = self.branch(|id| feeder(id, bus, 0.0), closed);
        self.terminals.push(SourceTerminal {
            branch: BranchId(branch),
            ..terminal
        });
        self.closed.push(closed);
    }

    fn load(&mut self, bus: u16, law: LoadLaw, feeder_ohm: f64) {
        let branch = self.branch(|id| feeder(id, bus, feeder_ohm), true);
        self.loads.push(consumer(bus, branch, law));
    }

    /// For each bus bar the highest voltage of the terminals that can give current and
    /// reach it through ties, one-way links forwards alone; 0.0 with none.
    fn tops_v(&self) -> Vec<f64> {
        let mut tops = vec![0.0_f64; self.net.buses().len()];
        let place = |bus: BusId| usize::from(bus.0) - 1;
        for (terminal, &closed) in self.terminals.iter().zip(&self.closed) {
            let feeder = usize::from(terminal.branch.0) - 1;
            let bus = place(self.net.branches()[feeder].0.from);
            if closed && terminal.limit_a > 0.0 {
                tops[bus] = tops[bus].max(terminal.open_circuit_v);
            }
        }
        for _ in 0..tops.len() {
            for (spec, _) in self.net.branches() {
                let (from, to) = (place(spec.from), place(spec.to));
                tops[to] = tops[to].max(tops[from]);
                if spec.kind == BranchKind::Link {
                    tops[from] = tops[from].max(tops[to]);
                }
            }
        }
        tops
    }

    /// A load of a random kind on `bus`: resistances of `watts` at 28 V, constant
    /// powers of `watts`, constant currents of `amperes`.
    fn random_load(&mut self, dice: &mut Dice, bus: u16, watts: [f64; 2], amperes: [f64; 2]) {
        let kind = dice.roll();
        let feeder_ohm = if dice.chance(0.2) {
            0.0
        } else {
            dice.between(0.002, 0.05)
        };
        let least_v = dice.pick(&[10.0, 16.0, 18.0, 20.0]);
        let law = if kind < 0.35 {
            let ohm = 28.0 * 28.0 / dice.between(watts[0], watts[1]);
            LoadLaw::Resistance { ohm }
        } else if kind < 0.8 {
            let watt = dice.between(watts[0], watts[1]);
            LoadLaw::Power { watt, least_v }
        } else {
            let ampere = dice.between(amperes[0], amperes[1]);
            LoadLaw::Current { ampere, least_v }
        };
        self.load(bus, law, feeder_ohm);
    }
}

/// A battery, one in five of them full: it gives without limit and takes nothing.
fn battery(dice: &mut Dice) -> SourceTerminal {
    SourceTerminal {
        accepts_current: !dice.chance(0.2),
        ..source(0, dice.between(22.0, 26.0), dice.between(0.01, 0.04))
    }
}

fn generator(dice: &mut Dice) -> SourceTerminal {
    let limit_a = dice.pick(&[50.0, 100.0, 300.0, 400.0]);
    let volt = dice.pick(&[28.5, 28.0, 27.5]);
    limited(0, volt, dice.between(0.002, 0.025), limit_a)
}

/// A motor at a random speed: it takes current and gives none.
fn motor(dice: &mut Dice) -> SourceTerminal {
    SourceTerminal {
        limit_a: 0.0,
        ..source(0, 0.05 * dice.between(0.0, 500.0), 0.025)
    }
}

/// Two battery bus bars, each linked to a generator bus bar with a bus bar of its own
/// behind it, the two sides joined at times, and a seventh bus bar fed from both
/// sides through one-way links. Ties are `tie_ohm` times a number from 0.5 to 5.
fn two_sided(dice: &mut Dice, load: f64, tie_ohm: f64) -> Case {
    let mut case = Case::new(7);
    let ohm = |dice: &mut Dice| tie_ohm * dice.between(0.5, 5.0);
    for (from, to, share) in [
        (1, 3, 0.9),
        (2, 4, 0.9),
        (3, 4, 0.5),
        (3, 5, 1.0),
        (4, 6, 1.0),
    ] {
        if dice.chance(share) {
            case.tie(from, to, ohm(dice), BranchKind::Link);
        }
    }
    for (from, share) in [(1, 1.0), (2, 1.0), (3, 0.5), (4, 0.5)] {
        if dice.chance(share) {
            case.tie(from, 7, ohm(dice) + 0.002, BranchKind::OneWay);
        }
    }
    for bus in [1, 2] {
        let closed = dice.chance(0.9);
        case.terminal(bus, battery(dice), closed);
    }
    for bus in [3, 4] {
        let kind = dice.roll();
        if kind < 0.6 {
            case.terminal(bus, generator(dice), true);
        } else if kind < 0.8 {
            case.terminal(bus, motor(dice), true);
        }
    }
    let count = 6 + (dice.roll() * 11.0) as usize;
    for _ in 0..count {
        let bus = dice.bus(7);
        case.random_load(dice, bus, [20.0 * load, 800.0 * load], [load, 20.0 * load]);
    }
    case
}

/// Two to four bus bars with links and one-way links in any direction, up to three
/// terminals of any kind and up to five loads.
fn any_shape(dice: &mut Dice, load: f64) -> Case {
    let buses = 2 + (dice.roll() * 3.0) as u16;
    let mut case = Case::new(buses);
    for from in 1..=buses {
        for to in 1..=buses {
            let kind = dice.roll();
            if from < to && kind < 0.35 {
                case.tie(from, to, dice.between(0.001, 0.01), BranchKind::Link);
            } else if from != to && kind > 0.78 {
                case.tie(from, to, dice.between(0.002, 0.01), BranchKind::OneWay);
            }
        }
    }
    for bus in 1..=buses {
        let kind = dice.roll();
        if kind < 0.35 {
            case.terminal(bus, battery(dice), true);
        } else if kind < 0.6 {
            case.terminal(bus, generator(dice), true);
        } else if kind < 0.75 {
            case.terminal(bus, motor(dice), true);
        }
    }
    if case.terminals.is_empty() {
        case.terminal(1, source(0, 24.0, 0.02), true);
    }
    let count = 1 + (dice.roll() * 5.0) as usize;
    for _ in 0..count {
        let bus = dice.bus(buses);
        case.random_load(dice, bus, [20.0 * load, 1500.0 * load], [load, 60.0 * load]);
    }
    case
}

/// What a run of random networks met, so that a test can tell it met every kind of
/// switching.
#[derive(Default)]
struct Seen {
    shed: usize,
    at_limit: usize,
    blocked_links: usize,
    blocked_terminals: usize,
}

impl Seen {
    /// Fails unless the run met loads shed, terminals at their limit, links holding
    /// back and terminals refusing current, each many times.
    #[track_caller]
    fn assert_met_everything(&self) {
        assert!(self.shed > 1000, "{} loads shed", self.shed);
        assert!(self.at_limit > 1000, "{} at their limit", self.at_limit);
        assert!(self.blocked_links > 1000, "{} links", self.blocked_links);
        assert!(
            self.blocked_terminals > 100,
            "{} terminals",
            self.blocked_terminals
        );
    }
}

/// Solves `case` and fails unless the solution satisfies every law.
fn check(case: &mut Case, left_a: f64, seen: &mut Seen) {
    check_with(case, left_a, retried::Attempt::First, seen);
}

fn check_with(
    case: &mut Case,
    left_a: f64,
    attempt: retried::Attempt,
    seen: &mut Seen,
) -> NetworkSolution {
    let mut again = case.net.clone();
    let solution = case.net.solve(&case.terminals, &case.loads).unwrap();
    assert!(solution.settled);

    // The same bits from a network never solved and from one just solved.
    let fresh = again.solve(&case.terminals, &case.loads).unwrap();
    let repeated = case.net.solve(&case.terminals, &case.loads).unwrap();
    assert_eq!(bits(&solution), bits(&fresh));
    assert_eq!(bits(&solution), bits(&repeated));

    // No bus bar above the terminals that can feed it, none below zero.
    let tops = case.tops_v();
    for (&(bus, bus_v), &top_v) in solution.bus_voltage_v.iter().zip(&tops) {
        assert!(
            bus_v >= 0.0 && bus_v <= top_v * (1.0 + 1e-12),
            "bus {} at {bus_v} V, fed from {top_v} V",
            bus.0
        );
    }

    // The currents into every bus bar add up to nothing.
    for &bus in case.net.buses() {
        let mut left = 0.0;
        for (spec, state) in case.net.branches() {
            if spec.is_feeder() {
                if spec.from == bus {
                    left -= state.current_a;
                }
            } else if spec.from == bus {
                left -= state.current_a;
            } else if spec.to == bus {
                left += state.current_a;
            }
        }
        assert!(left.abs() <= left_a, "{left} A left over at bus {}", bus.0);
    }

    // A one-way link carries nothing backwards, and Ohm's law forwards.
    for (spec, state) in case.net.branches() {
        if spec.is_feeder() || !state.closed {
            continue;
        }
        let from_v = solution.voltage_v(spec.from).unwrap();
        let to_v = solution.voltage_v(spec.to).unwrap();
        if spec.kind == BranchKind::OneWay {
            assert!(state.current_a >= 0.0);
            if from_v < to_v {
                assert_eq!(state.current_a, 0.0);
                seen.blocked_links += 1;
                continue;
            }
        }
        // A dead bus bar reads 0 V and its ties carry nothing.
        if from_v > 0.0 {
            let ohms_law = (from_v - to_v) / spec.resistance_ohm;
            let size = (from_v + to_v) / spec.resistance_ohm;
            assert!((state.current_a - ohms_law).abs() <= 1e-12 * size);
        }
    }
    check_terminals(case, &solution, attempt, seen);
    check_loads(case, &solution, &tops, attempt, seen);
    check_shedding(case, &solution);
    solution
}

/// The lists the other way round give the same bits, and no load that was shed
/// holds beside the loads that stayed on.
fn check_shedding(case: &Case, solution: &NetworkSolution) {
    let terminals: Vec<SourceTerminal> = case.terminals.iter().rev().copied().collect();
    let loads: Vec<NetworkLoad> = case.loads.iter().rev().copied().collect();
    let mut turned = case.net.clone().solve(&terminals, &loads).unwrap();
    turned.terminal_current_a.reverse();
    turned.load_power_w.reverse();
    assert_eq!(bits(&turned), bits(solution));

    let needs_voltage = |load: &NetworkLoad| !matches!(load.law, LoadLaw::Resistance { .. });
    let powers = case.loads.iter().zip(&solution.load_power_w);
    let (on, off): (Vec<_>, Vec<_>) =
        powers.partition(|&(load, &power_w)| !needs_voltage(load) || power_w > 0.0);
    for (shed, _) in off {
        if solution.voltage_v(shed.bus).unwrap() == 0.0 {
            continue;
        }
        let mut trial: Vec<NetworkLoad> = on.iter().map(|&(load, _)| *load).collect();
        trial.push(*shed);
        let again = case.net.clone().solve(&case.terminals, &trial).unwrap();
        let held = trial.iter().zip(&again.load_power_w);
        let all_hold = held
            .filter(|&(load, _)| needs_voltage(load))
            .all(|(_, &power_w)| power_w > 0.0);
        assert!(!all_hold, "a load was shed that holds beside the others");
    }
}

fn check_terminals(
    case: &Case,
    solution: &NetworkSolution,
    attempt: retried::Attempt,
    seen: &mut Seen,
) {
    let terminals = case.terminals.iter().zip(&case.closed);
    for ((terminal, &closed), &current) in terminals.zip(&solution.terminal_current_a) {
        let limit_a = attempt.limit_a(terminal.limit_a);
        assert!(current <= limit_a, "{current} A exceeds {limit_a} A");
        if !terminal.accepts_current {
            assert!(current >= 0.0);
        }
        if !closed {
            assert_eq!(current, 0.0);
            continue;
        }
        let feeder = case.net.branch_state(terminal.branch).unwrap();
        assert_eq!(feeder.current_a, -current);
        let bus = case
            .net
            .branches()
            .iter()
            .find(|(spec, _)| spec.id == terminal.branch);
        let bus_v = solution.voltage_v(bus.unwrap().0.from).unwrap();
        let free = (terminal.open_circuit_v - bus_v) / terminal.resistance_ohm;
        let mut law = free.min(limit_a);
        if !terminal.accepts_current {
            law = law.max(0.0);
        }
        let size = (terminal.open_circuit_v + bus_v) / terminal.resistance_ohm;
        assert!(
            (current - law).abs() <= 1e-12 * size,
            "{current} A for {law} A"
        );
        if free > limit_a && limit_a > 0.0 {
            seen.at_limit += 1;
        }
        if free < 0.0 && !terminal.accepts_current {
            seen.blocked_terminals += 1;
        }
    }
}

fn check_loads(
    case: &Case,
    sol: &NetworkSolution,
    tops: &[f64],
    attempt: retried::Attempt,
    seen: &mut Seen,
) {
    for (load, &power_w) in case.loads.iter().zip(&sol.load_power_w) {
        let (spec, state) = case
            .net
            .branches()
            .iter()
            .find(|(spec, _)| spec.id == load.branch)
            .unwrap();
        let current = state.current_a;
        let bus_v = sol.voltage_v(load.bus).unwrap();
        let at_load_v = bus_v - current * spec.resistance_ohm;
        attempt.check_retried_load(case, tops, load, (spec, state), bus_v, power_w);
        assert!(current >= 0.0 && power_w >= 0.0);
        assert_close(power_w, at_load_v * current, 1e-12);
        let least = match load.law {
            LoadLaw::Resistance { ohm } => {
                assert_close(current, bus_v / (ohm + spec.resistance_ohm), 1e-12);
                continue;
            }
            LoadLaw::Power { watt, least_v } => {
                if current > 0.0 {
                    assert_close(power_w, watt, 1e-9);
                }
                least_v
            }
            LoadLaw::Current { ampere, least_v } => {
                assert!(current == 0.0 || current == ampere);
                least_v
            }
        };
        if current > 0.0 {
            assert!(
                at_load_v >= least * (1.0 - 1e-9),
                "{at_load_v} V under {least} V"
            );
        } else if bus_v > 0.0 {
            seen.shed += 1;
        }
    }
}

#[test]
fn random_two_sided_networks_keep_every_law() {
    let mut dice = Dice(5);
    let mut seen = Seen::default();
    for load in [0.5, 1.0, 2.0, 3.0] {
        for _ in 0..1500 {
            let mut case = two_sided(&mut dice, load, 0.001);
            check(&mut case, 1e-9, &mut seen);
        }
    }
    // The networks met every kind of switching many times over.
    seen.assert_met_everything();
}

#[test]
fn random_networks_of_any_shape_keep_every_law() {
    let mut dice = Dice(11);
    let mut seen = Seen::default();
    for load in [0.5, 1.0, 2.0, 3.0] {
        for _ in 0..1500 {
            let mut case = any_shape(&mut dice, load);
            check(&mut case, 1e-9, &mut seen);
        }
    }
    seen.assert_met_everything();
}

#[test]
fn random_networks_with_ties_of_micro_ohms_keep_every_law() {
    let mut dice = Dice(17);
    let mut seen = Seen::default();
    for load in [0.5, 1.0, 2.0, 3.0] {
        for _ in 0..500 {
            // Ties of 0.5 to 5 micro-ohm: a voltage's last digit is a nanoampere there.
            let mut case = two_sided(&mut dice, load, 1.0e-6);
            check(&mut case, 1e-6, &mut seen);
        }
    }
    seen.assert_met_everything();
}
