use glam::{DMat3, DVec3};
use mbd_core::{
    ComponentId, ComponentSpec, ComponentState, ComponentTree, FaultState, JointSpec, Placement,
    PowerRailState,
};

use super::{
    CgTrimController, FeedAvailability, FeedRegime, FluidNetwork, FluidSpecies, SloshModeSpec,
    TankGeometry, TankId, TankSpec, TankState, TankStepInput, TransferLineSpec, TransferLineState,
    step_tank,
};
use crate::error::SystemsError;

mod feed;

fn make_two_node_tree() -> (ComponentTree, ComponentId, ComponentId) {
    let root = ComponentId(0);
    let tree = ComponentTree::new([
        (
            ComponentSpec {
                name: "fuselage".into(),
                placement: Placement::ROOT,
                dry_mass_kg: 10_000.0,
                dry_inertia_body: DMat3::IDENTITY * 1000.0,
                thermal_capacity_j_k: 500_000.0,
                nominal_power_w: 0.0,
                joint: JointSpec::FIXED,
            },
            ComponentState::at_temperature(293.15),
        ),
        (
            ComponentSpec {
                name: "booster".into(),
                placement: Placement::child_of(root, DVec3::new(-10.0, 0.0, 0.0)),
                dry_mass_kg: 2_000.0,
                dry_inertia_body: DMat3::IDENTITY * 200.0,
                thermal_capacity_j_k: 100_000.0,
                nominal_power_w: 0.0,
                joint: JointSpec::FIXED,
            },
            ComponentState::at_temperature(293.15),
        ),
    ])
    .unwrap();
    (tree, root, ComponentId(1))
}

#[test]
fn settled_tank_unifies_aircraft_negative_g_and_rocket_ullage_settling() {
    let spec = TankSpec {
        id: TankId(1),
        component: ComponentId(0),
        center_local_m: DVec3::ZERO,
        geometry: TankGeometry::Cylinder {
            radius_m: 1.0,
            length_m: 4.0,
            axis_local: DVec3::X,
        },
        species: FluidSpecies::LiquidHydrogen,
        fluid_density_kg_m3: 70.85,
        capacity_mass_kg: 1000.0,
        minimum_unusable_kg: 10.0,
        feed_regime: FeedRegime::Settled {
            pickup_axis_local: DVec3::NEG_X,
            min_settling_accel_m_s2: 0.5,
            settle_time_s: 2.0,
        },
        slosh: None,
        passive_heat_leak_w: 0.0,
    };
    let mut state = TankState::nominal(500.0, 200_000.0, 20.3);

    // Zero-G coast leaves propellant unsettled -> UnportedOrUnsettled
    let out_coast = step_tank(
        &spec,
        &mut state,
        TankStepInput {
            dt_s: 1.0,
            specific_force_site_m_s2: DVec3::ZERO,
            heat_input_w: None,
            relief_pressure_pa: None,
        },
    )
    .unwrap();
    assert_eq!(
        out_coast.availability,
        FeedAvailability::UnportedOrUnsettled
    );

    // Forward ullage firing +1.0 m/s^2 for 1.5 s: settled toward -X, but < settle_time_s (2.0 s)
    let out_settling = step_tank(
        &spec,
        &mut state,
        TankStepInput {
            dt_s: 1.5,
            specific_force_site_m_s2: DVec3::new(1.0, 0.0, 0.0),
            heat_input_w: None,
            relief_pressure_pa: None,
        },
    )
    .unwrap();
    assert_eq!(
        out_settling.availability,
        FeedAvailability::UnportedOrUnsettled
    );

    // Another 0.6 s exceeds settle_time_s -> feed opens!
    let out_ready = step_tank(
        &spec,
        &mut state,
        TankStepInput {
            dt_s: 0.6,
            specific_force_site_m_s2: DVec3::new(1.0, 0.0, 0.0),
            heat_input_w: None,
            relief_pressure_pa: None,
        },
    )
    .unwrap();
    assert_eq!(out_ready.availability, FeedAvailability::Available);
}

fn setup_trim_network(root: ComponentId, booster: ComponentId) -> FluidNetwork {
    let mut net = FluidNetwork::new();
    net.add_tank(
        TankSpec {
            id: TankId(10),
            component: root,
            center_local_m: DVec3::new(8.0, 0.0, 0.0),
            geometry: TankGeometry::Box {
                half_extents_m: DVec3::new(1.0, 0.8, 0.4),
            },
            species: FluidSpecies::JetA1,
            fluid_density_kg_m3: 804.0,
            capacity_mass_kg: 3000.0,
            minimum_unusable_kg: 50.0,
            feed_regime: FeedRegime::HeaderTank,
            slosh: None,
            passive_heat_leak_w: 0.0,
        },
        TankState::nominal(2000.0, 101_325.0, 290.0),
    )
    .unwrap();
    net.add_tank(
        TankSpec {
            id: TankId(20),
            component: booster,
            center_local_m: DVec3::new(-12.0, 0.0, 0.0),
            geometry: TankGeometry::Box {
                half_extents_m: DVec3::new(1.0, 0.8, 0.4),
            },
            species: FluidSpecies::JetA1,
            fluid_density_kg_m3: 804.0,
            capacity_mass_kg: 3000.0,
            minimum_unusable_kg: 50.0,
            feed_regime: FeedRegime::HeaderTank,
            slosh: None,
            passive_heat_leak_w: 0.0,
        },
        TankState::nominal(500.0, 101_325.0, 290.0),
    )
    .unwrap();
    net.add_transfer_line(
        TransferLineSpec {
            id: 1,
            from_tank: TankId(10),
            to_tank: TankId(20),
            max_flow_rate_kg_s: 25.0,
            power_w_per_kg_s: 120.0,
            bidirectional: true,
            requires_attachment: true,
            priority: 2,
        },
        TransferLineState::default(),
    )
    .unwrap();
    net
}

#[test]
fn fluid_network_conserves_mass_during_concorde_cg_trim_and_stops_on_separation() {
    let (mut tree, root, booster) = make_two_node_tree();
    let mut net = setup_trim_network(root, booster);

    let trim = CgTrimController {
        target_cg_coord_m: -1.5,
        deadband_m: 0.05,
        gain_kg_s_per_m: 40.0,
        max_rate_kg_s: 25.0,
    };
    let cmd = trim.compute_command(-0.8).unwrap();
    net.set_line_command(1, cmd.abs()).unwrap();

    let m0 = net.total_fluid_mass_kg();
    let out1 = net
        .step(
            2.0,
            &tree,
            |_| DVec3::new(0.0, 0.0, 9.81),
            |_| None,
            |_| PowerRailState::nominal(28.0),
        )
        .unwrap();
    assert!((net.total_fluid_mass_kg() - m0).abs() < 1e-12);
    assert!(out1.total_transferred_kg > 10.0);
    assert!(!out1.electrical_loads.is_empty());

    let contrib = net.mass_contributions().unwrap();
    let total_dyn_m: f64 = contrib.iter().map(|c| c.mass_kg).sum();
    assert!((total_dyn_m - m0).abs() < 1e-12);

    let mut b_state = *tree.state(booster).unwrap();
    b_state.attached = false;
    tree.set_state(booster, b_state).unwrap();

    let out2 = net
        .step(
            2.0,
            &tree,
            |_| DVec3::new(0.0, 0.0, 9.81),
            |_| None,
            |_| PowerRailState::nominal(28.0),
        )
        .unwrap();
    assert_eq!(out2.total_transferred_kg, 0.0);
}

#[test]
fn rejects_species_mismatch_transfer_and_steps_slosh_and_boiloff() {
    let (tree, root, _) = make_two_node_tree();
    let mut net = FluidNetwork::new();
    net.add_tank(
        TankSpec {
            id: TankId(1),
            component: root,
            center_local_m: DVec3::ZERO,
            geometry: TankGeometry::Cylinder {
                radius_m: 1.5,
                length_m: 5.0,
                axis_local: DVec3::new(1.0, 0.2, 0.0),
            },
            species: FluidSpecies::LiquidOxygen,
            fluid_density_kg_m3: 1141.0,
            capacity_mass_kg: 10_000.0,
            minimum_unusable_kg: 10.0,
            feed_regime: FeedRegime::BladderOrDiaphragm,
            slosh: Some(SloshModeSpec {
                mass_fraction: 0.3,
                frequency_1g_hz: 0.8,
                damping_ratio: 0.05,
                max_displacement_m: 0.4,
            }),
            passive_heat_leak_w: 2130.0,
        },
        TankState::nominal(5000.0, 300_000.0, 90.2),
    )
    .unwrap();
    net.add_tank(
        TankSpec {
            id: TankId(2),
            component: root,
            center_local_m: DVec3::new(2.0, 0.0, 0.0),
            geometry: TankGeometry::Sphere { radius_m: 1.0 },
            species: FluidSpecies::LiquidHydrogen,
            fluid_density_kg_m3: 70.85,
            capacity_mass_kg: 500.0,
            minimum_unusable_kg: 5.0,
            feed_regime: FeedRegime::BladderOrDiaphragm,
            slosh: None,
            passive_heat_leak_w: 0.0,
        },
        TankState::nominal(200.0, 200_000.0, 20.3),
    )
    .unwrap();

    let err = net
        .add_transfer_line(
            TransferLineSpec {
                id: 99,
                from_tank: TankId(1),
                to_tank: TankId(2),
                max_flow_rate_kg_s: 1.0,
                power_w_per_kg_s: 0.0,
                bidirectional: false,
                requires_attachment: false,
                priority: 0,
            },
            TransferLineState::default(),
        )
        .unwrap_err();
    assert!(matches!(err, SystemsError::SpeciesMismatch { .. }));

    // Lateral acceleration excites slosh and boils off exact 2130 * 10 / 213_000 = 0.1 kg
    let out = net
        .step(
            10.0,
            &tree,
            |_| DVec3::new(9.81, 1.5, 0.0),
            |_| None,
            |_| PowerRailState::nominal(28.0),
        )
        .unwrap();
    assert!((out.total_boiloff_kg - 0.1).abs() < 1e-12);
    assert!(!out.slosh_wrenches.is_empty());
}

#[test]
fn fluid_network_remap_subset_and_merge_preserve_mass_and_avoid_id_collisions() {
    let (_tree, root, booster) = make_two_node_tree();
    let net = setup_trim_network(root, booster);

    let retained = net.remap_subset(&[(root, ComponentId(0))]).unwrap();
    let detached = net.remap_subset(&[(booster, ComponentId(0))]).unwrap();
    assert_eq!(retained.tanks().len(), 1);
    assert_eq!(detached.tanks().len(), 1);
    assert!(retained.transfer_lines().is_empty());
    assert!(
        (retained.total_fluid_mass_kg() + detached.total_fluid_mass_kg()
            - net.total_fluid_mass_kg())
        .abs()
            < 1e-12
    );

    let (merged, other_map) = retained
        .merge_remapped(
            &[(ComponentId(0), ComponentId(0))],
            &detached,
            &[(ComponentId(0), ComponentId(1))],
        )
        .unwrap();
    assert_eq!(merged.tanks().len(), 2);
    assert_eq!(other_map.len(), 1);
    assert_ne!(other_map.first().map(|p| p.1), Some(TankId(10)));
    assert!((merged.total_fluid_mass_kg() - net.total_fluid_mass_kg()).abs() < 1e-12);
}

/// Two tanks for 11 kg of which 1 kg is not usable, `REFILLED` with no more than that, and a
/// line that brings it 0.25 kg/s from `SOURCE`, which is full. `regime` is that of `REFILLED`;
/// `SOURCE` can always feed.
fn setup_refill_network(root: ComponentId, regime: FeedRegime) -> FluidNetwork {
    let tank = |id, feed_regime| TankSpec {
        id,
        component: root,
        center_local_m: DVec3::ZERO,
        geometry: TankGeometry::Sphere { radius_m: 0.5 },
        species: FluidSpecies::JetA1,
        fluid_density_kg_m3: 1000.0,
        capacity_mass_kg: 11.0,
        minimum_unusable_kg: 1.0,
        feed_regime,
        slosh: None,
        passive_heat_leak_w: 0.0,
    };
    let mut network = FluidNetwork::new();
    for (id, regime, mass_kg) in [
        (REFILLED, regime, 1.0),
        (SOURCE, FeedRegime::HeaderTank, 11.0),
    ] {
        let state = TankState::nominal(mass_kg, 100_000.0, 288.15);
        network.add_tank(tank(id, regime), state).unwrap();
    }
    let line = TransferLineSpec {
        id: 1,
        from_tank: SOURCE,
        to_tank: REFILLED,
        max_flow_rate_kg_s: 1.0,
        power_w_per_kg_s: 0.0,
        bidirectional: false,
        requires_attachment: false,
        priority: 0,
    };
    let state = TransferLineState {
        commanded_rate_kg_s: 0.25,
        ..TransferLineState::default()
    };
    network.add_transfer_line(line, state).unwrap();
    network
}

const REFILLED: TankId = TankId(1);
const SOURCE: TankId = TankId(2);

fn step_refill_network(network: &mut FluidNetwork, tree: &ComponentTree) {
    let gravity = |_| DVec3::new(0.0, 0.0, 9.806_65);
    network
        .step(
            0.5,
            tree,
            gravity,
            |_| None,
            |_| PowerRailState::nominal(28.0),
        )
        .unwrap();
}

#[test]
fn a_depleted_tank_feeds_what_a_transfer_brought_in_the_same_step() {
    let (tree, root, _) = make_two_node_tree();
    for regime in [FeedRegime::HeaderTank, FeedRegime::BladderOrDiaphragm] {
        let mut network = setup_refill_network(root, regime);
        // 0.25 kg/s for 0.5 s is 0.125 kg a step. All of it is drawn after every step, so the
        // tank is depleted again when the next one begins: no step may go without.
        for _ in 0..8 {
            step_refill_network(&mut network, &tree);
            let drawn = network.withdraw_propellant(REFILLED, 1.0).unwrap();
            assert!((drawn - 0.125).abs() < 1e-12, "{drawn} kg of {regime:?}");
            let state = network.tank_state(REFILLED).unwrap();
            assert_eq!(state.availability, FeedAvailability::Depleted);
        }
        assert!((network.total_fluid_mass_kg() - 11.0).abs() < 1e-12);
    }
}

#[test]
fn a_depleted_tank_feeds_what_was_deposited_above_its_unusable_mass() {
    let (tree, root, _) = make_two_node_tree();
    let mut network = setup_refill_network(root, FeedRegime::HeaderTank);
    network.set_line_command(1, 0.0).unwrap();
    // Half a kilogram is missing to the unusable mass.
    network.tank_state_mut(REFILLED).unwrap().mass_kg = 0.5;
    step_refill_network(&mut network, &tree);
    for (added_kg, usable_kg) in [(0.5, 0.0), (0.25, 0.25), (0.25, 0.5)] {
        network.deposit_fluid(REFILLED, added_kg).unwrap();
        let usable = network.usable_propellant_kg(REFILLED).unwrap();
        assert!((usable - usable_kg).abs() < 1e-12, "{usable} kg usable");
    }
}

#[test]
fn a_refilled_tank_that_has_to_settle_keeps_its_settling_time() {
    let (tree, root, _) = make_two_node_tree();
    let regime = FeedRegime::Settled {
        pickup_axis_local: DVec3::NEG_Z,
        min_settling_accel_m_s2: 0.5,
        settle_time_s: 1.0,
    };
    let mut network = setup_refill_network(root, regime);
    // The first step finds the tank depleted and brings fluid; the next two make the second
    // it has to settle for. By then three transfers have come: 0.375 kg.
    for usable_kg in [0.0, 0.0, 0.375] {
        step_refill_network(&mut network, &tree);
        let usable = network.usable_propellant_kg(REFILLED).unwrap();
        assert!((usable - usable_kg).abs() < 1e-12, "{usable} kg usable");
    }
}

#[test]
fn a_faulted_tank_does_not_feed_because_it_is_refilled() {
    let (tree, root, _) = make_two_node_tree();
    let mut network = setup_refill_network(root, FeedRegime::HeaderTank);
    network.tank_state_mut(REFILLED).unwrap().fault = FaultState::StuckOff;
    step_refill_network(&mut network, &tree);
    network.deposit_fluid(REFILLED, 1.0).unwrap();
    assert!(network.usable_propellant_kg(REFILLED).unwrap().abs() < 1e-12);
}
