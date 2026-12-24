use super::*;

/// Three to six bus bars in a ring of one-way links, one in seven of them a link that
/// passes both ways, with ties of 1e-7 to 5e-3 ohm and terminals of any kind.
fn ring(dice: &mut Dice, load: f64) -> Case {
    let buses = 3 + (dice.roll() * 4.0) as u16;
    let mut case = Case::new(buses);
    let tie_ohm = dice.pick(&[1e-7, 1e-5, 1e-3]);
    for bus in 1..=buses {
        let next = if bus == buses { 1 } else { bus + 1 };
        let kind = if dice.chance(0.85) {
            BranchKind::OneWay
        } else {
            BranchKind::Link
        };
        case.tie(bus, next, tie_ohm * dice.between(1.0, 5.0), kind);
    }
    for bus in 1..=buses {
        let kind = dice.roll();
        if bus == 1 || kind < 0.25 {
            case.terminal(bus, battery(dice), true);
        } else if kind < 0.45 {
            case.terminal(bus, generator(dice), true);
        } else if kind < 0.5 {
            case.terminal(bus, motor(dice), true);
        }
    }
    let count = (dice.roll() * 5.0) as usize;
    for _ in 0..count {
        let bus = dice.bus(buses);
        case.random_load(dice, bus, [20.0 * load, 1500.0 * load], [load, 60.0 * load]);
    }
    case
}

/// Adds one to four loads of any law that take 1e-15 to 1e-6 A, or nothing at all.
fn add_light_loads(case: &mut Case, dice: &mut Dice) {
    let count = 1 + (dice.roll() * 4.0) as usize;
    let buses = case.net.buses().len() as u16;
    for _ in 0..count {
        let ampere = if dice.chance(0.2) {
            0.0
        } else {
            libm::pow(10.0, dice.between(-15.0, -6.0))
        };
        let least_v = dice.pick(&[10.0, 16.0]);
        let kind = dice.roll();
        let law = if kind < 0.33 {
            LoadLaw::Current { ampere, least_v }
        } else if kind < 0.66 {
            let watt = 24.0 * ampere;
            LoadLaw::Power { watt, least_v }
        } else {
            let ohm = 24.0 / ampere.max(1e-15);
            LoadLaw::Resistance { ohm }
        };
        let feeder_ohm = dice.pick(&[0.0, 0.03]);
        case.load(dice.bus(buses), law, feeder_ohm);
    }
}

/// Fails unless light loads leave the voltages of `case` where they were.
fn check_with_light_loads(case: &mut Case, dice: &mut Dice, seen: &mut Seen) {
    let mut net = case.net.clone();
    let bare = net.solve(&case.terminals, &case.loads).unwrap();
    add_light_loads(case, dice);
    check(case, 1e-9, seen);
    let mut net = case.net.clone();
    let lit = net.solve(&case.terminals, &case.loads).unwrap();
    for (&(bus, before_v), &(_, after_v)) in bare.bus_voltage_v.iter().zip(&lit.bus_voltage_v) {
        // Microamperes through some hundredths of an ohm; much more only a hair from
        // the edge of a load, which these networks do not come to.
        assert!(
            (before_v - after_v).abs() <= 1e-5,
            "bus {} went from {before_v} V to {after_v} V",
            bus.0
        );
    }
}

#[test]
fn light_loads_leave_every_voltage_where_it_was() {
    let mut dice = Dice(37);
    let mut seen = Seen::default();
    for load in [0.5, 1.0, 2.0] {
        for _ in 0..500 {
            let mut case = ring(&mut dice, load);
            check_with_light_loads(&mut case, &mut dice, &mut seen);
            let mut case = any_shape(&mut dice, load);
            check_with_light_loads(&mut case, &mut dice, &mut seen);
        }
    }
    assert!(seen.blocked_links > 1000, "{}", seen.blocked_links);
}
