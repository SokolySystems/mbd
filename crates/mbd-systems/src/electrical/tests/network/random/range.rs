use super::*;

/// Ten to the power of a number from `low` to `high`.
fn decades(dice: &mut Dice, low: f64, high: f64) -> f64 {
    libm::pow(10.0, dice.between(low, high))
}

/// Two to seven bus bars joined at random, with terminals of about `volts` and one to
/// six loads of 1e-15 to 1e3 A. Every resistance is from 1e-12 to 1e12 ohm.
fn widest(dice: &mut Dice, volts: f64) -> Case {
    let buses = 2 + (dice.roll() * 6.0) as u16;
    let mut case = Case::new(buses);
    for from in 1..=buses {
        for to in 1..=buses {
            if from == to || !dice.chance(0.3) {
                continue;
            }
            let kind = if dice.chance(0.5) {
                BranchKind::Link
            } else {
                BranchKind::OneWay
            };
            case.tie(from, to, decades(dice, -12.0, 12.0), kind);
        }
    }
    for bus in 1..=buses {
        if bus > 1 && !dice.chance(0.4) {
            continue;
        }
        let limit_a = if dice.chance(0.5) {
            SourceTerminal::NO_LIMIT_A
        } else if dice.chance(0.2) {
            0.0
        } else {
            decades(dice, -6.0, 3.0)
        };
        let open_circuit_v = volts * dice.between(0.7, 1.0);
        let terminal = SourceTerminal {
            limit_a,
            accepts_current: dice.chance(0.5),
            ..source(0, open_circuit_v, decades(dice, -12.0, 12.0))
        };
        case.terminal(bus, terminal, true);
    }
    let count = 1 + (dice.roll() * 6.0) as usize;
    for _ in 0..count {
        let least_v = volts * dice.pick(&[0.05, 0.3, 0.5, 0.7]);
        let ampere = decades(dice, -15.0, 3.0);
        let kind = dice.roll();
        let law = if kind < 0.33 {
            let ohm = volts / ampere;
            LoadLaw::Resistance { ohm }
        } else if kind < 0.66 {
            let watt = volts * ampere;
            LoadLaw::Power { watt, least_v }
        } else {
            LoadLaw::Current { ampere, least_v }
        };
        let feeder_ohm = if dice.chance(0.3) {
            0.0
        } else {
            decades(dice, -12.0, 0.0)
        };
        case.load(dice.bus(buses), law, feeder_ohm);
    }
    case
}

/// Fails unless the currents of the branches add up to nothing at every bus bar, but
/// for a picoampere and one part in 10⁹ of them.
fn check_sums(net: &ElectricalNetwork) {
    for &bus in net.buses() {
        let (mut left_a, mut size_a) = (0.0, 0.0);
        for (spec, state) in net.branches() {
            let into = if spec.is_feeder() {
                -f64::from(spec.from == bus)
            } else {
                f64::from(spec.to == bus) - f64::from(spec.from == bus)
            };
            left_a += into * state.current_a;
            size_a += into.abs() * state.current_a.abs();
            assert!(spec.kind == BranchKind::Link || state.current_a >= 0.0);
        }
        let most_a = 1e-9 * size_a + 1e-12;
        assert!(
            left_a.abs() <= most_a,
            "{left_a} A of {size_a} A left over at bus {}",
            bus.0
        );
    }
}

#[test]
fn every_network_in_the_range_of_resistances_is_solved() {
    for volts in [28.0, 270.0, 800.0] {
        let mut dice = Dice(41);
        for _ in 0..2000 {
            let mut case = widest(&mut dice, volts);
            let solution = case.net.solve(&case.terminals, &case.loads).unwrap();
            assert!(solution.settled);
            check_sums(&case.net);
        }
    }
}
