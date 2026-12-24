use glam::{DMat3, DVec3};
use mbd_core::{
    AmbientGas, ComponentId, ComponentSpec, ComponentState, ComponentTree, JointSpec, Placement,
    PowerRailState,
};

use crate::error::SystemsError;
use crate::thermal::{
    AdvectiveLinkSpec, HeatExchangerSpec, HeatStream, ThermalNetwork, ThermalNodeSpec,
    ThermalStepEnv, advective_loads, evaluate_advective_link, evaluate_heat_exchanger,
    mixed_temperature_k, stream_heat_w,
};

const A: ComponentId = ComponentId(0);
const B: ComponentId = ComponentId(1);
const C: ComponentId = ComponentId(2);

/// Three components for the nodes of the networks under test to stand on.
fn parts_tree() -> ComponentTree {
    let part = |name: &str, placement: Placement| {
        (
            ComponentSpec {
                name: name.into(),
                placement,
                dry_mass_kg: 100.0,
                dry_inertia_body: DMat3::IDENTITY * 100.0,
                thermal_capacity_j_k: 10_000.0,
                nominal_power_w: 0.0,
                joint: JointSpec::FIXED,
            },
            ComponentState::at_temperature(300.0),
        )
    };
    ComponentTree::new([
        part("a", Placement::ROOT),
        part("b", Placement::child_of(A, DVec3::X)),
        part("c", Placement::child_of(A, DVec3::Y)),
    ])
    .unwrap()
}

/// A node that exchanges heat with nothing but what the test gives it: no radiating
/// surface, no sunlit surface, no surface in the air.
fn node(component: ComponentId, heat_capacity_j_k: f64) -> ThermalNodeSpec {
    ThermalNodeSpec {
        component,
        heat_capacity_j_k,
        radiative_area_m2: 0.0,
        emissivity: 0.0,
        solar_absorptivity: 0.0,
        solar_area_m2: 0.0,
        convective_area_m2: 0.0,
        min_operating_temp_k: 100.0,
        max_operating_temp_k: 1000.0,
    }
}

/// A network of the given `(component, heat capacity J/K, temperature K)` nodes.
fn network(nodes: &[(ComponentId, f64, f64)]) -> ThermalNetwork {
    let mut net = ThermalNetwork::new();
    for &(component, heat_capacity_j_k, temperature_k) in nodes {
        net.add_node(node(component, heat_capacity_j_k), temperature_k)
            .unwrap();
    }
    net
}

/// Steps the network by `dt_s` with the heat the links carry now and nothing else.
fn step_with(
    net: &mut ThermalNetwork,
    tree: &ComponentTree,
    links: &[AdvectiveLinkSpec],
    dt_s: f64,
) {
    let loads = advective_loads(net, links).unwrap();
    let env = ThermalStepEnv {
        dt_s,
        ambient: AmbientGas::VACUUM,
        airspeed_m_s: 0.0,
        radiative_sink_temp_k: 4.0,
        solar_irradiance_w_m2: 0.0,
        sunlit: false,
    };
    net.step(tree, &env, &loads, |_| PowerRailState::nominal(28.0))
        .unwrap();
}

/// A flow of `mass_flow_kg_s` of a fluid of 1000 J/(kg·K) from `from` to `to`.
fn link(from: ComponentId, to: ComponentId, mass_flow_kg_s: f64) -> AdvectiveLinkSpec {
    AdvectiveLinkSpec {
        from,
        to,
        mass_flow_kg_s,
        specific_heat_j_kg_k: 1000.0,
    }
}

fn close(value: f64, expected: f64, tolerance: f64) -> bool {
    (value - expected).abs() <= tolerance * expected.abs()
}

#[test]
fn a_stream_heats_the_node_it_enters_and_leaves_alone_the_node_it_left() {
    // 0.25 kg/s of 1000 J/(kg·K) from a node at 400 K into a node at 300 K:
    //   Q = ṁ c_p (T_up − T_down) = 250 W/K · 100 K = 25 000 W into the node entered.
    let tree = parts_tree();
    let mut net = network(&[(A, 20_000.0, 400.0), (B, 5_000.0, 300.0)]);
    let duct = link(A, B, 0.25);
    let carried = evaluate_advective_link(&net, &duct).unwrap();
    assert_eq!(carried.upstream, A);
    assert_eq!(carried.downstream, B);
    assert_eq!(carried.heat_w, 25_000.0);

    let loads = advective_loads(&net, &[duct]).unwrap();
    assert_eq!(loads.len(), 1);
    assert_eq!(loads[0].component, B);
    assert_eq!(loads[0].heat_rate_w, 25_000.0);

    // One step of 0.1 s: the node entered, of 5000 J/K, rises by
    // 25 000 W · 0.1 s / 5000 J/K = 0.5 K. The stream came in at 400 K and went out at
    // the 300 K of the node, so it gave up ṁ c_p · 100 K · 0.1 s = 2500 J, which is
    // what the node gained: 5000 J/K · 0.5 K.
    step_with(&mut net, &tree, &[duct], 0.1);
    assert!(close(net.temperature_k(B).unwrap(), 300.5, 1e-14));
    let gained_j = 5_000.0 * (net.temperature_k(B).unwrap() - 300.0);
    assert!(close(gained_j, 0.25 * 1000.0 * 100.0 * 0.1, 1e-10));
    // The node the flow left is as it was: what is drawn from it is at its own
    // temperature.
    assert_eq!(net.temperature_k(A).unwrap(), 400.0);

    // The same stream given by its inlet temperature, for a source that is not a node.
    let stream = HeatStream {
        mass_flow_kg_s: 0.25,
        specific_heat_j_kg_k: 1000.0,
        inlet_k: 400.0,
    };
    assert_eq!(stream_heat_w(&stream, 300.0).unwrap(), 25_000.0);
    assert_eq!(stream_heat_w(&stream, 400.0).unwrap(), 0.0);
    assert_eq!(stream_heat_w(&stream, 450.0).unwrap(), -12_500.0);
}

#[test]
fn a_node_fed_by_two_streams_settles_at_their_mixed_temperature() {
    // 0.3 kg/s at 500 K and 0.1 kg/s at 300 K of the same fluid mix to
    //   T = (0.3 · 500 + 0.1 · 300) / (0.3 + 0.1) = 180 / 0.4 = 450 K
    // and a node the two pass through leaves them at its own temperature, so it
    // settles where they give it no heat: at 450 K. With 2000 J/K and 400 W/K the
    // distance from 450 K shrinks by dt · 400 / 2000 = 2 % a step of 0.1 s; after
    // 2000 steps nothing is left of it.
    let tree = parts_tree();
    let mut net = network(&[
        (A, 50_000.0, 500.0),
        (B, 50_000.0, 300.0),
        (C, 2_000.0, 350.0),
    ]);
    let links = [link(A, C, 0.3), link(B, C, 0.1)];
    for _ in 0..2000 {
        step_with(&mut net, &tree, &links, 0.1);
    }
    assert!(close(net.temperature_k(C).unwrap(), 450.0, 1e-12));
    // The two sources are untouched.
    assert_eq!(net.temperature_k(A).unwrap(), 500.0);
    assert_eq!(net.temperature_k(B).unwrap(), 300.0);

    // The closed form itself.
    let stream = |mass_flow_kg_s: f64, specific_heat_j_kg_k: f64, inlet_k: f64| HeatStream {
        mass_flow_kg_s,
        specific_heat_j_kg_k,
        inlet_k,
    };
    let mixed = mixed_temperature_k(&[stream(0.3, 1000.0, 500.0), stream(0.1, 1000.0, 300.0)]);
    assert!(close(mixed.unwrap().unwrap(), 450.0, 1e-14));
    // Unlike fluids weigh in by ṁ c_p: 800 W/K at 350 K and 500 W/K at 290 K give
    // (280 000 + 145 000) / 1300 = 326.923 K.
    let mixed = mixed_temperature_k(&[stream(0.2, 4000.0, 350.0), stream(0.5, 1000.0, 290.0)]);
    assert!(close(mixed.unwrap().unwrap(), 425_000.0 / 1300.0, 1e-14));
    // One stream alone keeps its temperature; a stopped stream has no say; no flow at
    // all has no temperature.
    let alone = mixed_temperature_k(&[stream(0.3, 1000.0, 500.0), stream(0.0, 1000.0, 300.0)]);
    assert!(close(alone.unwrap().unwrap(), 500.0, 1e-14));
    assert_eq!(
        mixed_temperature_k(&[stream(0.0, 1000.0, 300.0)]).unwrap(),
        None
    );
    assert_eq!(mixed_temperature_k(&[]).unwrap(), None);
}

#[test]
fn a_flow_that_goes_round_between_two_nodes_keeps_their_energy() {
    // Out by one link and back by the other, 250 W/K each way: what one node gains
    // the other loses, so Σ C T is kept, and the two meet at
    //   (20 000 · 400 + 5000 · 300) / 25 000 = 380 K.
    // The difference shrinks by dt · 250 · (1/20 000 + 1/5000) = 0.6 % a step.
    let tree = parts_tree();
    let mut net = network(&[(A, 20_000.0, 400.0), (B, 5_000.0, 300.0)]);
    let links = [link(A, B, 0.25), link(B, A, 0.25)];
    let energy_j = 20_000.0 * 400.0 + 5_000.0 * 300.0;
    for _ in 0..5000 {
        let loads = advective_loads(&net, &links).unwrap();
        assert_eq!(loads[0].heat_rate_w, -loads[1].heat_rate_w);
        step_with(&mut net, &tree, &links, 0.1);
        let now_j =
            20_000.0 * net.temperature_k(A).unwrap() + 5_000.0 * net.temperature_k(B).unwrap();
        assert!(close(now_j, energy_j, 1e-12));
    }
    assert!(close(net.temperature_k(A).unwrap(), 380.0, 1e-10));
    assert!(close(net.temperature_k(B).unwrap(), 380.0, 1e-10));
}

#[test]
fn zero_flow_carries_nothing() {
    let tree = parts_tree();
    let mut net = network(&[(A, 20_000.0, 400.0), (B, 5_000.0, 300.0)]);
    let still = link(A, B, 0.0);
    let carried = evaluate_advective_link(&net, &still).unwrap();
    assert_eq!(carried.heat_w, 0.0);
    assert_eq!(carried.upstream, A);
    assert_eq!(carried.downstream, B);
    for _ in 0..100 {
        step_with(&mut net, &tree, &[still], 0.1);
    }
    assert_eq!(net.temperature_k(A).unwrap().to_bits(), 400.0_f64.to_bits());
    assert_eq!(net.temperature_k(B).unwrap().to_bits(), 300.0_f64.to_bits());

    let stopped = HeatStream {
        mass_flow_kg_s: 0.0,
        specific_heat_j_kg_k: 1000.0,
        inlet_k: 400.0,
    };
    assert_eq!(stream_heat_w(&stopped, 300.0).unwrap(), 0.0);
}

#[test]
fn reverse_flow_reverses_the_upstream_node() {
    let tree = parts_tree();
    let nodes = [(A, 20_000.0, 400.0), (B, 5_000.0, 300.0)];
    let net = network(&nodes);

    // Forward, the hot node is upstream and the cold one is heated.
    let forward = evaluate_advective_link(&net, &link(A, B, 0.25)).unwrap();
    assert_eq!((forward.upstream, forward.downstream), (A, B));
    assert_eq!(forward.heat_w, 25_000.0);

    // Reversed, the cold node is upstream and the hot one is cooled by what comes in:
    // 250 W/K · (300 − 400) K = −25 000 W on the node the link calls `from`.
    let reversed = evaluate_advective_link(&net, &link(A, B, -0.25)).unwrap();
    assert_eq!((reversed.upstream, reversed.downstream), (B, A));
    assert_eq!(reversed.heat_w, -25_000.0);
    // It is the link written the other way round.
    assert_eq!(
        reversed,
        evaluate_advective_link(&net, &link(B, A, 0.25)).unwrap()
    );

    // Stepped, each direction moves only the node the flow enters.
    let mut pushed = network(&nodes);
    step_with(&mut pushed, &tree, &[link(A, B, 0.25)], 0.1);
    assert_eq!(pushed.temperature_k(A).unwrap(), 400.0);
    assert!(close(pushed.temperature_k(B).unwrap(), 300.5, 1e-14));
    let mut pulled = network(&nodes);
    step_with(&mut pulled, &tree, &[link(A, B, -0.25)], 0.1);
    // 25 000 W · 0.1 s / 20 000 J/K = 0.125 K off the hot node.
    assert!(close(pulled.temperature_k(A).unwrap(), 399.875, 1e-14));
    assert_eq!(pulled.temperature_k(B).unwrap(), 300.0);
}

#[test]
fn a_heat_exchanger_follows_its_effectiveness() {
    // Hot stream: 0.5 kg/s of 1000 J/(kg·K), 500 W/K, in at 500 K.
    // Cold stream: 0.25 kg/s of 4000 J/(kg·K), 1000 W/K, in at 300 K.
    // The most that can pass is the smaller rate times the inlet difference:
    // 500 W/K · 200 K = 100 000 W.
    let hot = HeatStream {
        mass_flow_kg_s: 0.5,
        specific_heat_j_kg_k: 1000.0,
        inlet_k: 500.0,
    };
    let cold = HeatStream {
        mass_flow_kg_s: 0.25,
        specific_heat_j_kg_k: 4000.0,
        inlet_k: 300.0,
    };
    let at = |effectiveness: f64| {
        evaluate_heat_exchanger(&HeatExchangerSpec { effectiveness }, &hot, &cold).unwrap()
    };

    // Effectiveness 0: nothing passes and both leave as they came.
    let none = at(0.0);
    assert_eq!(none.heat_w, 0.0);
    assert_eq!(none.first_outlet_k, 500.0);
    assert_eq!(none.second_outlet_k, 300.0);

    // Effectiveness 1: the stream of the smaller rate leaves at the inlet temperature
    // of the other, 300 K; the other rises by 100 000 W / 1000 W/K = 100 K.
    let all = at(1.0);
    assert!(close(all.heat_w, 100_000.0, 1e-14));
    assert!(close(all.first_outlet_k, 300.0, 1e-14));
    assert!(close(all.second_outlet_k, 400.0, 1e-14));

    // Effectiveness 0.6: 60 000 W; 500 − 120 = 380 K and 300 + 60 = 360 K.
    let part = at(0.6);
    assert!(close(part.heat_w, 60_000.0, 1e-13));
    assert!(close(part.first_outlet_k, 380.0, 1e-13));
    assert!(close(part.second_outlet_k, 360.0, 1e-13));
    // What one stream loses the other gains.
    let lost_w = 500.0 * (500.0 - part.first_outlet_k);
    let gained_w = 1000.0 * (part.second_outlet_k - 300.0);
    assert!(close(lost_w, gained_w, 1e-12));

    // The other way round the heat is negative and the outlets change places.
    let spec = HeatExchangerSpec { effectiveness: 0.6 };
    let swapped = evaluate_heat_exchanger(&spec, &cold, &hot).unwrap();
    assert!(close(swapped.heat_w, -60_000.0, 1e-13));
    assert!(close(swapped.first_outlet_k, 360.0, 1e-13));
    assert!(close(swapped.second_outlet_k, 380.0, 1e-13));

    // A stream that has stopped exchanges nothing.
    let stopped = HeatStream {
        mass_flow_kg_s: 0.0,
        ..hot
    };
    let idle = evaluate_heat_exchanger(&spec, &stopped, &cold).unwrap();
    assert_eq!(idle.heat_w, 0.0);
    assert_eq!(idle.first_outlet_k, 500.0);
    assert_eq!(idle.second_outlet_k, 300.0);
}

#[test]
fn bad_advection_input_is_refused() {
    let net = network(&[(A, 20_000.0, 400.0), (B, 5_000.0, 300.0)]);
    let good = link(A, B, 0.25);
    assert!(good.validate().is_ok());
    let looped = AdvectiveLinkSpec { to: A, ..good };
    assert!(matches!(
        evaluate_advective_link(&net, &looped),
        Err(SystemsError::InvalidConfig { .. })
    ));
    for mass_flow_kg_s in [f64::NAN, f64::INFINITY] {
        let bad = AdvectiveLinkSpec {
            mass_flow_kg_s,
            ..good
        };
        assert!(evaluate_advective_link(&net, &bad).is_err());
        assert!(advective_loads(&net, &[good, bad]).is_err());
    }
    for specific_heat_j_kg_k in [0.0, -1000.0, f64::NAN] {
        let bad = AdvectiveLinkSpec {
            specific_heat_j_kg_k,
            ..good
        };
        assert!(evaluate_advective_link(&net, &bad).is_err());
    }
    // A node the network does not have.
    assert!(matches!(
        evaluate_advective_link(&net, &link(A, C, 0.25)),
        Err(SystemsError::UnknownId { .. })
    ));

    let stream = HeatStream {
        mass_flow_kg_s: 0.5,
        specific_heat_j_kg_k: 1000.0,
        inlet_k: 500.0,
    };
    let bad_streams = [
        HeatStream {
            mass_flow_kg_s: -0.5,
            ..stream
        },
        HeatStream {
            mass_flow_kg_s: f64::NAN,
            ..stream
        },
        HeatStream {
            specific_heat_j_kg_k: 0.0,
            ..stream
        },
        HeatStream {
            inlet_k: 0.0,
            ..stream
        },
    ];
    let spec = HeatExchangerSpec { effectiveness: 0.5 };
    for bad in bad_streams {
        assert!(bad.validate().is_err());
        assert!(stream_heat_w(&bad, 300.0).is_err());
        assert!(mixed_temperature_k(&[stream, bad]).is_err());
        assert!(evaluate_heat_exchanger(&spec, &bad, &stream).is_err());
        assert!(evaluate_heat_exchanger(&spec, &stream, &bad).is_err());
    }
    assert!(stream_heat_w(&stream, 0.0).is_err());
    assert!(stream_heat_w(&stream, f64::NAN).is_err());
    for effectiveness in [-0.1, 1.5, f64::NAN] {
        let bad = HeatExchangerSpec { effectiveness };
        assert!(matches!(
            evaluate_heat_exchanger(&bad, &stream, &stream),
            Err(SystemsError::InvalidParameter {
                field: "heat_exchanger.effectiveness",
                ..
            })
        ));
    }
}

#[test]
fn the_same_advection_twice_gives_the_same_bits() {
    let run = || {
        let tree = parts_tree();
        let mut net = network(&[
            (A, 20_000.0, 430.0),
            (B, 5_000.0, 290.0),
            (C, 2_000.0, 350.0),
        ]);
        let links = [link(A, C, 0.3), link(C, B, 0.3), link(B, A, -0.05)];
        for _ in 0..500 {
            step_with(&mut net, &tree, &links, 0.05);
        }
        [A, B, C].map(|id| net.temperature_k(id).unwrap().to_bits())
    };
    assert_eq!(run(), run());
}
