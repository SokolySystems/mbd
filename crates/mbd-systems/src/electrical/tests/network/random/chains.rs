use super::*;

/// Two to ten bus bars in a row with a battery on the first, at times others behind it,
/// and constant powers and resistances along the row. With `one_way`, half of the ties
/// are one-way links, and one in seven of the ties points back towards the first.
fn chain(dice: &mut Dice, one_way: bool) -> Case {
    let buses = 2 + (dice.roll() * 9.0) as u16;
    let mut case = Case::new(buses);
    for bus in 1..buses {
        let ohm = dice.between(0.0005, 0.005);
        let kind = if one_way && dice.chance(0.5) {
            BranchKind::OneWay
        } else {
            BranchKind::Link
        };
        if one_way && dice.chance(0.15) {
            case.tie(bus + 1, bus, ohm, kind);
        } else {
            case.tie(bus, bus + 1, ohm, kind);
        }
    }
    let first = SourceTerminal {
        accepts_current: dice.chance(0.8),
        ..source(0, dice.between(24.0, 28.0), dice.between(0.01, 0.03))
    };
    case.terminal(1, first, true);
    for bus in 2..=buses {
        let kind = dice.roll();
        if kind < 0.12 {
            case.terminal(bus, battery(dice), true);
        } else if kind < 0.24 {
            case.terminal(bus, generator(dice), true);
        }
    }
    for bus in 1..=buses {
        if bus == buses || dice.chance(0.6) {
            let feeder_ohm = dice.between(0.0, 0.02);
            let watt = dice.between(200.0, 2000.0);
            let least_v = 10.0;
            case.load(bus, LoadLaw::Power { watt, least_v }, feeder_ohm);
        }
        if dice.chance(0.2) {
            let ohm = dice.between(0.5, 10.0);
            case.load(bus, LoadLaw::Resistance { ohm }, 0.0);
        }
    }
    case
}

/// The power of the load at `place` in `case`, when it is a constant one.
fn power_at(case: &mut Case, place: usize) -> Option<&mut f64> {
    match &mut case.loads[place].law {
        LoadLaw::Power { watt, .. } => Some(watt),
        _ => None,
    }
}

/// Whether every load of `case` holds with `watt` for the one at `place`.
fn all_hold(case: &mut Case, place: usize, watt: f64) -> bool {
    *power_at(case, place).unwrap() = watt;
    let mut net = case.net.clone();
    let solution = net.solve(&case.terminals, &case.loads).unwrap();
    solution.load_power_w.iter().all(|&power_w| power_w > 0.0)
}

/// Raises one constant power of `case` until some load tips: its place and the most it
/// can take with every load held. `None` where some bus bar is dead.
fn drive(case: &mut Case, dice: &mut Dice) -> Option<(usize, f64)> {
    let mut places = Vec::new();
    for place in 0..case.loads.len() {
        places.extend(power_at(case, place).map(|_| place));
    }
    let place = places[(dice.roll() * places.len() as f64) as usize];
    let mut tries = 0;
    let mut low = loop {
        let watt = *power_at(case, place).unwrap();
        if all_hold(case, place, watt) {
            break watt;
        }
        tries += 1;
        if tries > 12 {
            return None;
        }
        for &each in &places {
            *power_at(case, each).unwrap() *= 0.6;
        }
    };
    let mut high = 2.0 * low;
    while all_hold(case, place, high) {
        low = high;
        high *= 2.0;
    }
    for _ in 0..50 {
        let middle = f64::midpoint(low, high);
        if all_hold(case, place, middle) {
            low = middle;
        } else {
            high = middle;
        }
    }
    Some((place, low))
}

#[test]
fn chains_driven_to_where_a_load_tips_hold_or_shed_and_are_never_refused() {
    for one_way in [false, true] {
        let mut dice = Dice(23);
        let mut driven = 0;
        while driven < 150 {
            let mut case = chain(&mut dice, one_way);
            let Some((place, edge_w)) = drive(&mut case, &mut dice) else {
                continue;
            };
            driven += 1;
            for exponent in 3..=8 {
                let share = libm::pow(10.0, -f64::from(exponent));
                assert!(all_hold(&mut case, place, edge_w * (1.0 - share)));
                assert!(!all_hold(&mut case, place, edge_w * (1.0 + share)));
            }
        }
    }
}

#[test]
fn chains_at_the_edge_keep_every_law() {
    let mut dice = Dice(31);
    let mut seen = Seen::default();
    let mut driven = 0;
    while driven < 200 {
        let one_way = dice.chance(0.5);
        let mut case = chain(&mut dice, one_way);
        let Some((place, edge_w)) = drive(&mut case, &mut dice) else {
            continue;
        };
        driven += 1;
        let share = libm::pow(10.0, -dice.between(3.0, 8.0));
        *power_at(&mut case, place).unwrap() = edge_w * (1.0 + share);
        check(&mut case, 1e-9, &mut seen);
    }
    assert!(seen.shed >= driven, "{} shed", seen.shed);
}
