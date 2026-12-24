//! How the flow of the pumps is shared among the actuators that move, whatever the
//! order they are listed in.

use super::{actuator, at, close, extend, pump, step};
use crate::hydraulic::{ActuatorDemand, ActuatorSpec};

#[test]
fn flow_one_actuator_cannot_take_goes_to_the_other_in_either_order() {
    // 5.0e-5 m³ in the step and no loads. One actuator has 0.04 of its stroke left
    // and takes 2.0e-5 m³; the free one has the other 3.0e-5 m³, 0.06 of its stroke.
    let pumps = [pump(0.0)];
    let actuators = [actuator(1), actuator(2)];
    let both = [extend(1, 0.0), extend(2, 0.0)];

    let mut free_first = [at(0.0), at(0.96)];
    step(&pumps, &actuators, &mut free_first, &both);
    let mut free_second = [at(0.96), at(0.0)];
    step(&pumps, &actuators, &mut free_second, &both);

    assert_eq!(free_first[1].position, 1.0);
    assert_eq!(free_second[0].position, 1.0);
    let travelled = [free_first[0].position, free_second[1].position];
    assert!(
        close(travelled[0], 0.06) && close(travelled[1], 0.06),
        "the free actuator travelled {travelled:?}, listed first and second"
    );
    assert_eq!(travelled[0].to_bits(), travelled[1].to_bits());
}

/// One step of three unloaded actuators listed in `order`, each from its own start.
/// Returns where each stands afterwards, in the order of `parts`.
fn stepped_in_order(parts: &[(ActuatorSpec, f64); 3], order: [usize; 3]) -> [f64; 3] {
    let actuators = order.map(|part| parts[part].0);
    let mut positions = order.map(|part| at(parts[part].1));
    let demands = [extend(1, 0.0), extend(2, 0.0), extend(3, 0.0)];
    step(&[pump(0.0)], &actuators, &mut positions, &demands);
    let mut reached = [0.0; 3];
    for (slot, part) in order.into_iter().enumerate() {
        reached[part] = positions[slot].position;
    }
    reached
}

#[test]
fn travel_does_not_depend_on_the_order_of_the_actuators() {
    // The third actuator is twice as long: 1.0e-3 m³ from one end to the other.
    let long = ActuatorSpec {
        id: 3,
        area_m2: 0.002,
        stroke_m: 0.5,
    };
    let orders = [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ];

    // 5.0e-5 m³ in the step. The first has 0.01 of its stroke left and takes
    // 5.0e-6 m³, the second 0.03 and takes 1.5e-5 m³. The third has the remaining
    // 3.0e-5 m³, 0.03 of its stroke.
    let one_after_the_other = [(actuator(1), 0.99), (actuator(2), 0.97), (long, 0.0)];
    let listed = stepped_in_order(&one_after_the_other, [0, 1, 2]);
    assert_eq!(listed[0], 1.0);
    assert_eq!(listed[1], 1.0);
    assert!(close(listed[2], 0.03), "the third stands at {}", listed[2]);

    // The first has 0.02 of its stroke left and takes 1.0e-5 m³. The other two have
    // 2.0e-5 m³ each: 0.04 of the short stroke and 0.02 of the long one.
    let two_left_to_share = [(actuator(1), 0.98), (actuator(2), 0.0), (long, 0.0)];
    let shared = stepped_in_order(&two_left_to_share, [0, 1, 2]);
    assert_eq!(shared[0], 1.0);
    assert!(close(shared[1], 0.04), "the second stands at {}", shared[1]);
    assert!(close(shared[2], 0.02), "the third stands at {}", shared[2]);

    // Listed in any other order, every actuator ends on the same bits.
    for order in orders {
        let again = stepped_in_order(&one_after_the_other, order);
        assert_eq!(
            again.map(f64::to_bits),
            listed.map(f64::to_bits),
            "listed as {order:?} they stand at {again:?}, not {listed:?}"
        );
        let again = stepped_in_order(&two_left_to_share, order);
        assert_eq!(
            again.map(f64::to_bits),
            shared.map(f64::to_bits),
            "listed as {order:?} they stand at {again:?}, not {shared:?}"
        );
    }
}

#[test]
fn flow_that_no_actuator_can_take_returns_to_the_reservoir() {
    // Both actuators have 0.01 of their stroke left, 5.0e-6 m³ each, one toward each
    // end, and the pump gives 5.0e-5 m³ in the step: both reach their ends and the
    // reservoir keeps its fluid.
    let actuators = [actuator(1), actuator(2)];
    let mut positions = [at(0.99), at(0.01)];
    let demands = [
        extend(1, 0.0),
        ActuatorDemand {
            id: 2,
            direction: -1,
            load_n: 0.0,
        },
    ];
    let out = step(&[pump(0.0)], &actuators, &mut positions, &demands);
    assert_eq!(positions[0].position, 1.0);
    assert_eq!(positions[1].position, 0.0);
    assert_eq!(out.fluid_m3, 0.004);
}
