//! The books of a feed step: the fuel gone from the tanks is the fuel the lines delivered.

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
