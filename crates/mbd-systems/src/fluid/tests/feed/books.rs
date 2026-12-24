//! The books of a feed step: the fuel gone from the tanks is the fuel the lines delivered.

use super::{DEAD_V, DT_S, LIVE_V, TANK_A, TANK_B, ask, feed, mass, network};
use crate::error::SystemsError;
use crate::fluid::{FeedInput, FeedLineOutput, FeedSystemSpec, FluidNetwork, step_feed};

/// Fuel the tanks of `net` lost since they held `before_kg`, kg. Each tank's own loss is
/// taken first, so the sum does not round at the size of the fuel on board.
pub(super) fn gone_kg(net: &FluidNetwork, before_kg: &[f64]) -> f64 {
    let tanks = net.tanks().iter().zip(before_kg);
    tanks
        .map(|((_, state), was_kg)| was_kg - state.mass_kg)
        .sum()
}

/// The fuel in each tank of `net`, kg.
pub(super) fn masses_kg(net: &FluidNetwork) -> Vec<f64> {
    net.tanks().iter().map(|(_, state)| state.mass_kg).collect()
}

/// One step of the feed with the books checked.
///
/// The two sides cannot agree to the bit in general: a tank's mass is rounded to its
/// own last bit when fuel leaves it, and each line's flow times the step, the two sums
/// and the junction pressure round once more at the size of what moved. So they must
/// agree within one last bit of the fuel on board and four of the fuel delivered.
pub(super) fn step_checked(
    spec: &FeedSystemSpec,
    net: &mut FluidNetwork,
    input: &FeedInput<'_>,
) -> Result<Vec<FeedLineOutput>, SystemsError> {
    let before_kg = masses_kg(net);
    let out = step_feed(spec, net, input)?;
    let lost_kg = gone_kg(net, &before_kg);
    let delivered = out.iter().map(|line| line.delivered_kg_s * input.dt_s);
    let arrived_kg: f64 = delivered.sum();
    let on_board_kg: f64 = before_kg.iter().sum();
    let slack_kg = f64::EPSILON * (on_board_kg + 4.0 * arrived_kg);
    assert!(
        (lost_kg - arrived_kg).abs() <= slack_kg,
        "the tanks lost {lost_kg} kg and the lines delivered {arrived_kg} kg"
    );
    Ok(out)
}

#[test]
fn books_agree_to_the_bit_when_every_figure_is_a_binary_fraction() {
    // Masses, demands and the step are binary fractions and so is every share, so no
    // figure rounds and the two sides of the books are the same number.
    let mut net = network(&[(TANK_A, 400.0), (TANK_B, 400.0)]);
    // What lines 1 and 2 ask in kg/s, the voltage at each pump, and the crossfeed.
    let steps = [
        // Two tanks at one pressure share 0.375 kg: 0.1875 kg each.
        (0.25, 0.5, [DEAD_V; 2], true),
        // The pump in A at half its rated flow holds 250 kPa: 0.5 kg from A.
        (1.0, 0.0, [LIVE_V, DEAD_V], false),
        // A's pump holds the junction above tank B: 0.375 kg from A alone.
        (0.5, 0.25, [LIVE_V, DEAD_V], true),
        // Each line on its own tank: 0.25 kg from each.
        (0.5, 0.5, [DEAD_V; 2], false),
    ];
    let mut expected_kg = [400.0, 400.0];
    let gives_kg = [[0.1875, 0.1875], [0.5, 0.0], [0.375, 0.0], [0.25, 0.25]];
    for ((line_1, line_2, bus_v, open), gives_kg) in steps.into_iter().zip(gives_kg) {
        let before_kg = masses_kg(&net);
        let out = feed(&mut net, &[ask(1, line_1), ask(2, line_2)], bus_v, open).unwrap();
        let arrived_kg = out[0].delivered_kg_s * DT_S + out[1].delivered_kg_s * DT_S;
        assert_eq!(gone_kg(&net, &before_kg), arrived_kg);
        assert_eq!(out[0].delivered_kg_s, line_1);
        assert_eq!(out[1].delivered_kg_s, line_2);
        expected_kg[0] -= gives_kg[0];
        expected_kg[1] -= gives_kg[1];
        assert_eq!(masses_kg(&net), expected_kg);
    }
}

#[test]
fn one_tank_on_one_line_loses_what_the_line_delivers_to_the_bit() {
    // The pump runs and the engine asks more than the line carries, so the flow comes
    // out of the junction's pressure and is no binary fraction: about 1.52 kg/s. The
    // tank holds 1 kg, a whole number of the last bits of the 0.76 kg it gives, so
    // nothing rounds when that fuel leaves it or when its loss is taken afterwards.
    for step in 0..4000 {
        let mut net = network(&[(TANK_A, 1.0), (TANK_B, 400.0)]);
        // A slightly different tank pressure each time, Pa.
        net.tank_state_mut(TANK_A).unwrap().pressure_pa = 100_000.0 + 0.37 * f64::from(step);
        let out = feed(&mut net, &[ask(1, 2.0)], [LIVE_V, DEAD_V], false).unwrap();
        assert!(out[0].delivered_kg_s < 2.0);
        let lost_kg = 1.0 - mass(&net, TANK_A);
        assert_eq!(lost_kg, out[0].delivered_kg_s * DT_S, "try {step}");
    }
}
