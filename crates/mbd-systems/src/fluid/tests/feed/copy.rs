//! The feed keeps nothing of its own between steps: a copy of the tanks goes on exactly
//! as the tanks do.

use super::{DEAD_V, LIVE_V, TANK_A, TANK_B, ask, feed_with, mass, network, system};
use crate::fluid::FluidNetwork;

/// One step of a run in which tank A runs dry and tank B takes over through the
/// crossfeed, which opens at step 10; the bits of all it gives and leaves.
fn step_bits(net: &mut FluidNetwork, step: usize) -> Vec<u64> {
    let asks = [ask(1, 0.37), ask(2, 0.21)];
    let bus_v = [LIVE_V, DEAD_V];
    let out = feed_with(&system(), net, &asks, bus_v, [0.0, 0.13], step >= 10).unwrap();
    let mut bits = Vec::new();
    for line in &out {
        bits.push(line.pressure_pa.to_bits());
        bits.push(line.delivered_kg_s.to_bits());
    }
    bits.push(mass(net, TANK_A).to_bits());
    bits.push(mass(net, TANK_B).to_bits());
    bits
}

#[test]
fn run_goes_on_from_a_copy_of_the_tanks_with_the_same_bits() {
    let mut net = network(&[(TANK_A, 3.0), (TANK_B, 400.0)]);
    for step in 0..40 {
        // A copy of the tanks taken before the step gives what the tanks give.
        let mut copy = net.clone();
        let bits = step_bits(&mut net, step);
        assert_eq!(step_bits(&mut copy, step), bits, "step {step}");
    }
    assert_eq!(mass(&net, TANK_A), 0.0);
}
