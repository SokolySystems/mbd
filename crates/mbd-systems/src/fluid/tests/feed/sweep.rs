//! Many arrangements drawn from one seed. Whatever the tanks, the pumps, the lines and the
//! valves are, every junction settles where its tanks and its lines agree on one pressure.

use super::books::step_checked;
use super::order::in_order;
use super::{DEAD_V, LIVE_V, TANK_A, TANK_B, TANK_C, ask, boost_pump, jet_pump, tank};
use crate::fluid::{
    BoostPumpSpec, CrossfeedSpec, FeedDemand, FeedInput, FeedLineOutput, FeedLineSpec,
    FeedSystemSpec, FluidNetwork, JetPumpSpec, TankId, TankSpec, TankState,
};

const TANKS: [TankId; 3] = [TANK_A, TANK_B, TANK_C];
/// How many arrangements are drawn.
const DRAWS: usize = 6000;
/// Line identifiers from here on are gauges: one on each tank that loses nothing and
/// feeds an engine that asks for nothing, so that it shows the pressure of its junction.
const GAUGES: u16 = 11;
/// Pressures the engines draw down to, Pa: nothing, pressures around those in the tanks,
/// and two a pascal apart that a tank reaches only with a pump.
const LEAST_ABS_PA: [f64; 6] = [0.0, 20_000.0, 35_000.0, 100_000.0, 130_000.0, 130_001.0];
/// How far two pressures that should be one may be apart, Pa. A tank's flow is read off
/// its mass, and the last bit of 400 kg is 1e-6 Pa on the curve of these pumps.
const APART_PA: f64 = 1.0e-5;
/// How much less than its pumps could a tank may give, kg/s. A junction takes the lower
/// of two neighbouring pressures, and just above the least pressure of an engine the last
/// bit of a pressure is this much flow in a line that loses little.
const SHY_KG_S: f64 = 1.0e-8;
/// Less than this left over in a tank is a trace that rounding has left behind, kg.
const TRACE_KG: f64 = 1.0e-9;

/// Numbers that look drawn at random and are the same in every run (splitmix64).
struct Dice(u64);

impl Dice {
    fn roll(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut mixed = self.0;
        mixed = (mixed ^ (mixed >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        mixed = (mixed ^ (mixed >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        mixed ^ (mixed >> 31)
    }

    fn between(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * ((self.roll() >> 11) as f64 / (1_u64 << 53) as f64)
    }

    fn pick<T: Copy>(&mut self, from: &[T]) -> T {
        from[(self.roll() % from.len() as u64) as usize]
    }
}

/// One arrangement, each part with what the step is told about it.
struct Arrangement {
    tanks: Vec<(TankSpec, TankState)>,
    boost_pumps: Vec<(BoostPumpSpec, f64)>,
    jet_pumps: Vec<(JetPumpSpec, f64)>,
    lines: Vec<(FeedLineSpec, FeedDemand)>,
    crossfeeds: Vec<(CrossfeedSpec, bool)>,
    dt_s: f64,
}

/// Draws three tanks with a boost pump and a jet pump each, four lines and a gauge on
/// each tank. Round figures come up often, so that pressures meet exactly.
fn draw(dice: &mut Dice) -> Arrangement {
    let mut tanks = Vec::new();
    let mut boost_pumps = Vec::new();
    let mut jet_pumps = Vec::new();
    let mut lines = Vec::new();
    for (place, id) in TANKS.into_iter().enumerate() {
        let little_kg = dice.between(0.0, 0.8);
        let (mut spec, mut state) = tank(id, 0.0);
        spec.minimum_unusable_kg = dice.pick(&[0.0, 0.0, 0.3, 1.7]);
        state.mass_kg = spec.minimum_unusable_kg + dice.pick(&[400.0, little_kg, little_kg, 0.0]);
        state.pressure_pa = dice.pick(&[19_000.0, 100_000.0, 100_000.0, 99_999.0, 160_000.0]);
        tanks.push((spec, state));
        boost_pumps.push((boost_pump(id), dice.pick(&[LIVE_V, LIVE_V, DEAD_V])));
        jet_pumps.push((jet_pump(id), dice.pick(&[0.0, 0.0, 0.1])));
        let gauge = FeedLineSpec {
            id: GAUGES + place as u16,
            tank: id,
            loss_pa_per_kg_s2: 0.0,
        };
        lines.push((gauge, ask(gauge.id, 0.0)));
    }
    for id in 1..=4 {
        let some_kg_s = dice.between(0.0, 4.0);
        let line = FeedLineSpec {
            id,
            tank: dice.pick(&TANKS),
            loss_pa_per_kg_s2: dice.pick(&[0.0, 0.0, 1.0, 20_000.0, 80_000.0]),
        };
        let demand = FeedDemand {
            line: id,
            kg_s: dice.pick(&[some_kg_s, some_kg_s, 0.5, 3.0, 0.0]),
            shutoff_open: dice.pick(&[true, true, true, false]),
            least_inlet_abs_pa: dice.pick(&LEAST_ABS_PA),
        };
        lines.push((line, demand));
    }
    let crossfeeds = [(1, 2), (2, 3), (4, 1)].map(|(line_a, line_b)| {
        let open = dice.pick(&[true, false]);
        (CrossfeedSpec { line_a, line_b }, open)
    });
    Arrangement {
        tanks,
        boost_pumps,
        jet_pumps,
        lines,
        crossfeeds: crossfeeds.to_vec(),
        dt_s: dice.pick(&[0.5, 1.0 / 30.0]),
    }
}

/// What one step does: each line's output in the order of [`Arrangement::lines`], and
/// the fuel left in each tank in the order of [`Arrangement::tanks`], kg.
type Done = (Vec<FeedLineOutput>, Vec<f64>);

/// One step of `drawn` with every list written down in its `order`th order, and with the
/// books checked.
fn step(drawn: &Arrangement, order: usize) -> Done {
    let mut net = FluidNetwork::new();
    for (spec, state) in in_order(&drawn.tanks, order) {
        net.add_tank(spec, state).unwrap();
    }
    let (lines, _): (Vec<_>, Vec<_>) = in_order(&drawn.lines, order).into_iter().unzip();
    let (_, demands): (Vec<_>, Vec<_>) = in_order(&drawn.lines, order / 5).into_iter().unzip();
    let (boost_pumps, bus_v): (Vec<_>, Vec<_>) =
        in_order(&drawn.boost_pumps, order / 2).into_iter().unzip();
    let (jet_pumps, motive_kg_s): (Vec<_>, Vec<_>) =
        in_order(&drawn.jet_pumps, order / 3).into_iter().unzip();
    let (crossfeeds, open): (Vec<_>, Vec<_>) =
        in_order(&drawn.crossfeeds, order / 7).into_iter().unzip();
    let spec = FeedSystemSpec {
        lines,
        boost_pumps,
        jet_pumps,
        crossfeeds,
    };
    let input = FeedInput {
        demands: &demands,
        boost_bus_v: &bus_v,
        jet_motive_kg_s: &motive_kg_s,
        crossfeed_open: &open,
        dt_s: drawn.dt_s,
    };
    let out = step_checked(&spec, &mut net, &input).unwrap();
    let outputs = drawn.lines.iter().map(|(line, _)| {
        let place = spec.lines.iter().position(|listed| listed.id == line.id);
        out[place.unwrap()]
    });
    let left_kg = drawn
        .tanks
        .iter()
        .map(|(spec, _)| super::mass(&net, spec.id));
    (outputs.collect(), left_kg.collect())
}

fn bits(done: &Done) -> Vec<u64> {
    let lines = done
        .0
        .iter()
        .flat_map(|line| [line.pressure_pa, line.delivered_kg_s]);
    lines
        .chain(done.1.iter().copied())
        .map(f64::to_bits)
        .collect()
}

/// The pressure of the junction that the tank at `place` hangs on, Pa.
fn junction_pa(done: &Done, place: usize) -> f64 {
    done.0[place].pressure_pa
}

/// Checks that the tank at `place` gives no more than its pumps push into its junction,
/// and no less unless it runs dry. A tank that runs dry must hold exactly nothing.
fn check_tank(drawn: &Arrangement, done: &Done, place: usize, number: usize) {
    let (spec, state) = &drawn.tanks[place];
    let held_kg = state.mass_kg - spec.minimum_unusable_kg;
    let left_kg = done.1[place] - spec.minimum_unusable_kg;
    if held_kg <= 0.0 {
        assert_eq!(done.1[place], state.mass_kg, "draw {number}, tank {place}");
        return;
    }
    let flow_kg_s = (state.mass_kg - done.1[place]) / drawn.dt_s;
    let (boost, bus_v) = &drawn.boost_pumps[place];
    let (jet, motive_kg_s) = &drawn.jet_pumps[place];
    let over_pa = |flow_kg_s| {
        let head_pa = boost.head_pa(*bus_v, flow_kg_s);
        let head_pa = head_pa.max(jet.head_pa(*motive_kg_s));
        state.pressure_pa + head_pa - junction_pa(done, place)
    };
    let told = format!(
        "draw {number}, tank {place}: {flow_kg_s} kg/s, {} Pa above its junction",
        over_pa(flow_kg_s)
    );
    assert!(
        flow_kg_s <= 0.0 || over_pa(flow_kg_s) >= -APART_PA,
        "{told}"
    );
    let no_less = over_pa(flow_kg_s + SHY_KG_S) <= APART_PA;
    assert!(left_kg <= 0.0 || no_less, "{told}");
    assert!(
        left_kg <= 0.0 || left_kg > TRACE_KG,
        "{told}, {left_kg} kg left"
    );
}

/// Checks that the line at `place` carries what its engine asks or what its junction
/// pushes, and that its engine is shown the pressure that goes with it.
fn check_line(drawn: &Arrangement, done: &Done, place: usize, number: usize) {
    let (line, demand) = &drawn.lines[place];
    let on_tank = TANKS.iter().position(|&id| id == line.tank).unwrap();
    let least_pa = demand.least_inlet_abs_pa;
    let out = done.0[place];
    let told = format!("draw {number}, line {}: {out:?} of {demand:?}", line.id);
    // Some tank of the junction can feed if the gauge on it shows any pressure: every
    // tank has one, and the gauge's engine draws down to nothing.
    let pushed_pa = junction_pa(done, on_tank);
    let asked_kg_s = if demand.shutoff_open {
        demand.kg_s
    } else {
        0.0
    };
    let got_kg_s = out.delivered_kg_s;
    assert!((0.0..=asked_kg_s).contains(&got_kg_s), "{told}");
    let lost_pa = line.loss_pa_per_kg_s2 * got_kg_s * got_kg_s;
    let over_pa = pushed_pa - lost_pa - least_pa;
    assert!(got_kg_s <= 0.0 || over_pa >= -APART_PA, "{told}");
    assert!(got_kg_s == asked_kg_s || over_pa <= APART_PA, "{told}");
    if pushed_pa <= 0.0 {
        assert!(out.pressure_pa <= least_pa, "{told}");
    } else if demand.shutoff_open && got_kg_s == asked_kg_s {
        let apart_pa = out.pressure_pa - (pushed_pa - lost_pa);
        assert!(apart_pa.abs() <= APART_PA, "{told}");
    } else {
        assert_eq!(out.pressure_pa, least_pa.min(pushed_pa), "{told}");
    }
}

#[test]
fn every_junction_settles_where_its_tanks_and_its_lines_agree() {
    let mut dice = Dice(12);
    for number in 0..DRAWS {
        let drawn = draw(&mut dice);
        let done = step(&drawn, 0);
        for place in 0..drawn.tanks.len() {
            check_tank(&drawn, &done, place, number);
        }
        for place in 0..drawn.lines.len() {
            check_line(&drawn, &done, place, number);
        }
        // Three other orders of writing the same arrangement down.
        for order in [1 + number % 5039, 1234 + number % 97, 5039] {
            let again = step(&drawn, order);
            assert_eq!(bits(&again), bits(&done), "draw {number} in order {order}");
        }
    }
}
