//! The order in which an arrangement is written down does not change what it does.

use super::books::step_checked;
use super::{DEAD_V, DT_S, LIVE_V, TANK_A, TANK_B, TANK_C, ask, boost_pump, jet_pump, tank};
use crate::fluid::{
    CrossfeedSpec, FeedDemand, FeedInput, FeedLineOutput, FeedLineSpec, FeedSystemSpec,
    FluidNetwork, TankId,
};

const TANKS: [TankId; 3] = [TANK_A, TANK_B, TANK_C];
/// The tank of each of the lines 1 to 4: two of them draw from tank C.
const LINE_TANKS: [TankId; 4] = [TANK_A, TANK_B, TANK_C, TANK_C];
/// The lines each crossfeed joins.
const CROSSFEEDS: [(u16, u16); 3] = [(1, 2), (2, 3), (4, 1)];
/// Fuel in tanks A, B and C, kg: full, nearly empty and empty tanks in turn.
const MASSES_KG: [[f64; 3]; 4] = [
    [400.0, 399.7, 400.3],
    [0.013, 400.0, 0.07],
    [0.05, 0.05, 0.05],
    [123.456, 0.0, 1.0e-3],
];
/// Pressure in tanks A, B and C, Pa: equal, a pascal apart, and far apart.
const PRESSURES_PA: [[f64; 3]; 3] = [
    [100_000.0, 100_000.0, 100_000.0],
    [100_000.0, 99_999.0, 100_001.0],
    [100_000.0, 250_000.0, 130_000.0],
];
/// What the engines of lines 1 to 4 ask, kg/s: little, more than a line carries, and
/// one engine that asks nothing.
const ASKED_KG_S: [[f64; 4]; 3] = [
    [0.1, 0.7, 0.3, 0.2],
    [1.3, 1.1, 0.9, 1.7],
    [0.33, 0.0, 0.41, 0.07],
];
/// Pressure lines 1 to 4 lose per square of their flow, Pa per (kg/s)²: all alike, and
/// all different with one line that loses nothing.
const LOSSES: [[f64; 4]; 2] = [
    [80_000.0, 80_000.0, 80_000.0, 80_000.0],
    [80_000.0, 20_000.0, 0.0, 45_000.0],
];
/// Motive flow through the jet pump in tank B, kg/s: none, and enough for 52 kPa.
const MOTIVE_KG_S: [f64; 2] = [0.0, 0.13];

/// The pressure the engines of lines 1 to 4 draw down to, Pa: nothing, and pressures
/// below, at and above those in the tanks. The third is that of the line without loss.
const LEAST_ABS_PA: [[f64; 4]; 2] = [[0.0; 4], [20_000.0, 130_000.0, 99_999.0, 100_000.0]];

/// One arrangement with its tanks, valves, switches and demands.
#[derive(Clone, Copy)]
struct Case {
    masses_kg: [f64; 3],
    pressures_pa: [f64; 3],
    asked_kg_s: [f64; 4],
    losses: [f64; 4],
    least_abs_pa: [f64; 4],
    motive_kg_s: f64,
    /// Whether the boost pump in each tank runs.
    pumps_on: [bool; 3],
    crossfeeds_open: [bool; 3],
}

/// The `number`th case: every choice from every table comes up as it runs through
/// [`CASES`].
fn case(number: usize) -> Case {
    let bit = |place: usize| (number >> place) & 1 == 1;
    let rest = number >> 6;
    Case {
        pumps_on: [bit(0), bit(1), bit(2)],
        crossfeeds_open: [bit(3), bit(4), bit(5)],
        masses_kg: MASSES_KG[rest % 4],
        pressures_pa: PRESSURES_PA[(rest / 4) % 3],
        asked_kg_s: ASKED_KG_S[(rest / 12) % 3],
        losses: LOSSES[(rest / 36) % 2],
        motive_kg_s: MOTIVE_KG_S[(rest / 72) % 2],
        least_abs_pa: LEAST_ABS_PA[(rest / 144) % 2],
    }
}

/// How many cases there are: 64 settings of the pumps and crossfeeds for each choice
/// of masses, pressures, demands, losses, motive flow and least pressures.
const CASES: usize = 64 * 4 * 3 * 3 * 2 * 2 * 2;

/// `items` in their `number`th order: every order of four items comes up once as
/// `number` runs from 0 to 23, and every order of three more than once.
pub(super) fn in_order<T: Clone>(items: &[T], number: usize) -> Vec<T> {
    let mut rest = items.to_vec();
    let mut pick = number;
    let mut ordered = Vec::new();
    while !rest.is_empty() {
        let count = rest.len();
        ordered.push(rest.remove(pick % count));
        pick /= count;
    }
    ordered
}

/// The bits of the pressure and the flow of lines 1 to 4 in `out`, each checked against
/// what its engine asks and how far it draws its end down.
fn line_bits(case: &Case, spec: &FeedSystemSpec, out: &[FeedLineOutput]) -> Vec<u64> {
    let mut bits = Vec::new();
    for id in 1..=4 {
        let place = spec.lines.iter().position(|line| line.id == id).unwrap();
        let (pressure_pa, got_kg_s) = (out[place].pressure_pa, out[place].delivered_kg_s);
        // No engine gets more than it asks. One that gets less stands at its least
        // pressure, or below it where its junction does, and then it gets nothing: one
        // that gets fuel is not below it.
        let asked_kg_s = case.asked_kg_s[usize::from(id) - 1];
        let least_pa = case.least_abs_pa[usize::from(id) - 1];
        assert!(
            (0.0..=asked_kg_s).contains(&got_kg_s),
            "line {id}: {got_kg_s} kg/s"
        );
        assert!(
            pressure_pa >= 0.0 && pressure_pa.is_finite(),
            "line {id}: {pressure_pa} Pa"
        );
        assert!(
            got_kg_s == asked_kg_s || pressure_pa <= least_pa,
            "line {id}: {:?}",
            out[place]
        );
        assert!(
            got_kg_s == 0.0 || pressure_pa >= least_pa,
            "line {id}: {:?}",
            out[place]
        );
        bits.push(pressure_pa.to_bits());
        bits.push(got_kg_s.to_bits());
    }
    bits
}

/// What one step of `case` gives when its tanks, lines, pumps, crossfeeds and demands
/// are written down in their `order`th order: the bits of the pressure and the flow of
/// lines 1 to 4, then of the fuel left in tanks A, B and C.
fn step_bits(case: &Case, order: usize) -> Vec<u64> {
    let mut net = FluidNetwork::new();
    for place in in_order(&[0, 1, 2], order / 4) {
        let (spec, mut state) = tank(TANKS[place], case.masses_kg[place]);
        state.pressure_pa = case.pressures_pa[place];
        net.add_tank(spec, state).unwrap();
    }
    let lines = in_order(&[0, 1, 2, 3], order)
        .into_iter()
        .map(|place| FeedLineSpec {
            id: place as u16 + 1,
            tank: LINE_TANKS[place],
            loss_pa_per_kg_s2: case.losses[place],
        });
    let pumps = in_order(&[0, 1, 2], order);
    let valves = in_order(&[0, 1, 2], order / 2);
    let spec = FeedSystemSpec {
        lines: lines.collect(),
        boost_pumps: pumps
            .iter()
            .map(|&place| boost_pump(TANKS[place]))
            .collect(),
        jet_pumps: vec![jet_pump(TANK_B)],
        crossfeeds: valves
            .iter()
            .map(|&place| CrossfeedSpec {
                line_a: CROSSFEEDS[place].0,
                line_b: CROSSFEEDS[place].1,
            })
            .collect(),
    };
    let demands: Vec<FeedDemand> = in_order(&[0, 1, 2, 3], 23 - order)
        .into_iter()
        .map(|place| FeedDemand {
            least_inlet_abs_pa: case.least_abs_pa[place],
            ..ask(place as u16 + 1, case.asked_kg_s[place])
        })
        .collect();
    let volts = |&place: &usize| if case.pumps_on[place] { LIVE_V } else { DEAD_V };
    let bus_v: Vec<f64> = pumps.iter().map(volts).collect();
    let open: Vec<bool> = valves
        .iter()
        .map(|&place| case.crossfeeds_open[place])
        .collect();
    let input = FeedInput {
        demands: &demands,
        boost_bus_v: &bus_v,
        jet_motive_kg_s: &[case.motive_kg_s],
        crossfeed_open: &open,
        dt_s: DT_S,
    };
    let out = step_checked(&spec, &mut net, &input).unwrap();
    let mut bits = line_bits(case, &spec, &out);
    for id in TANKS {
        bits.push(net.tank_state(id).unwrap().mass_kg.to_bits());
    }
    bits
}

#[test]
fn every_order_of_writing_an_arrangement_down_gives_the_same_bits() {
    // Every sum the feed takes is taken in the order of the line and tank identifiers,
    // so nothing is left to rounding: the bits are compared, not the figures.
    for number in 0..CASES {
        let case = case(number);
        let first = step_bits(&case, 0);
        // Three other orders for each case; all 23 come up as the cases go by.
        for other in 0..3 {
            let order = 1 + (number * 3 + other) % 23;
            let bits = step_bits(&case, order);
            assert_eq!(bits, first, "case {number} in order {order}");
        }
    }
}

#[test]
fn three_alike_tanks_at_one_pressure_give_the_same_bits_in_all_orders() {
    // Tanks with 0.25 kg each at one pressure, no pump running, all crossfeeds open.
    // The 1.3 kg/s asked are 0.65 kg in the step, and a third of that is no binary
    // fraction: the tank that is asked last, for what is still missing, gives a few
    // last bits less than the others. Which tank that is must not follow the order in
    // which the arrangement is written down.
    let case = Case {
        masses_kg: [0.25; 3],
        pressures_pa: PRESSURES_PA[0],
        asked_kg_s: ASKED_KG_S[0],
        losses: LOSSES[0],
        motive_kg_s: 0.0,
        least_abs_pa: [0.0; 4],
        pumps_on: [false; 3],
        crossfeeds_open: [true; 3],
    };
    let first = step_bits(&case, 0);
    for order in 1..24 {
        assert_eq!(step_bits(&case, order), first, "order {order}");
    }
    // Each tank gave a third, as near as a figure of that size can show it.
    for (place, &mass_bits) in first.iter().skip(8).enumerate() {
        let gave_kg = 0.25 - f64::from_bits(mass_bits);
        let off_kg = (gave_kg - 0.65 / 3.0).abs();
        assert!(
            off_kg <= 4.0 * f64::EPSILON * 0.65,
            "tank {place} gave {gave_kg} kg"
        );
    }
}
