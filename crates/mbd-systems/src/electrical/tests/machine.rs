use mbd_airdata::PiecewiseLinear;
use mbd_core::ComponentId;

use super::network::assert_close;
use crate::electrical::{
    BATTERY_REFERENCE_TEMPERATURE_K, BatteryCircuitSpec, BatteryCircuitState, BranchId, BranchKind,
    BranchSpec, BreakerSpec, BreakerState, BusId, ContactorSpec, ContactorState, ElectricalNetwork,
    MachineMode, SourceTerminal, StarterGeneratorSpec, battery_terminal, machine_terminal,
    machine_torque_nm, step_battery_circuit, step_breaker, step_contactor,
};
use crate::error::SystemsError;

mod generator;

/// 0.05 V·s/rad behind 0.025 ohm; as a generator 28.5 V, falling by 0.001 V for each
/// ampere, up to 300 A from 400 rad/s; 0.01 N·m of drag for each rad/s.
fn spec() -> StarterGeneratorSpec {
    StarterGeneratorSpec {
        component: ComponentId(4),
        volt_per_rad_s: 0.05,
        armature_ohm: 0.025,
        regulated_v: 28.5,
        regulation_ohm: 0.001,
        rated_a: 300.0,
        cut_in_rad_s: 400.0,
        drag_nm_per_rad_s: 0.01,
    }
}

#[test]
fn machine_that_is_off_is_off_the_network_and_only_drags() {
    let spec = spec();
    assert_eq!(MachineMode::default(), MachineMode::Off);
    for shaft_rad_s in [0.0, 200.0, 500.0] {
        let terminal = machine_terminal(&spec, MachineMode::Off, shaft_rad_s, BranchId(3));
        assert_eq!(terminal.unwrap(), None);
        // 0.01 N·m for each rad/s against the shaft, whatever current the host names.
        let torque_nm = machine_torque_nm(&spec, MachineMode::Off, 50.0, 0.0, shaft_rad_s).unwrap();
        assert_close(torque_nm, -0.01 * shaft_rad_s, 1e-12);
    }
}

#[test]
fn motor_is_its_back_emf_behind_the_armature() {
    let spec = spec();
    // At rest there is no back-EMF: the armature alone stands on the bus bar.
    let at_rest = machine_terminal(&spec, MachineMode::Motor, 0.0, BranchId(3))
        .unwrap()
        .unwrap();
    assert_eq!(at_rest.branch, BranchId(3));
    assert_eq!(at_rest.open_circuit_v, 0.0);
    assert_eq!(at_rest.resistance_ohm, 0.025);
    // It takes current and gives none.
    assert_eq!(at_rest.limit_a, 0.0);
    assert!(at_rest.accepts_current);
    // 0.05 V·s/rad at 200 rad/s: 10 V.
    let turning = machine_terminal(&spec, MachineMode::Motor, 200.0, BranchId(3))
        .unwrap()
        .unwrap();
    assert_close(turning.open_circuit_v, 10.0, 1e-12);
    assert_eq!(turning.resistance_ohm, 0.025);
}

#[test]
fn motor_torque_is_its_constant_times_the_current_less_the_drag() {
    let spec = spec();
    // A motor takes current, so the current of its terminal is negative.
    // At rest with 480 A: 0.05 N·m/A * 480 A.
    let torque_nm = machine_torque_nm(&spec, MachineMode::Motor, -480.0, 12.0, 0.0).unwrap();
    assert_close(torque_nm, 24.0, 1e-12);
    // At 200 rad/s with 280 A: 14 N·m less 2 N·m of drag.
    let torque_nm = machine_torque_nm(&spec, MachineMode::Motor, -280.0, 17.0, 200.0).unwrap();
    assert_close(torque_nm, 12.0, 1e-12);
    // Power: 10 V of back-EMF and 7 V in the armature make 17 V at the posts, and
    // 17 V * 280 A is what goes to the shaft before drag plus what heats the armature.
    let at_posts_w = (0.05 * 200.0 + 280.0 * 0.025) * 280.0;
    let to_shaft_w = (torque_nm + 0.01 * 200.0) * 200.0;
    assert_close(at_posts_w, to_shaft_w + 280.0 * 280.0 * 0.025, 1e-12);
}

#[test]
fn generator_comes_on_at_its_least_speed() {
    let spec = spec();
    for shaft_rad_s in [0.0, 399.0] {
        let terminal = machine_terminal(&spec, MachineMode::Generator, shaft_rad_s, BranchId(3));
        assert_eq!(terminal.unwrap(), None);
        // Off the network it only drags.
        let torque_nm =
            machine_torque_nm(&spec, MachineMode::Generator, 100.0, 28.0, shaft_rad_s).unwrap();
        assert_close(torque_nm, -0.01 * shaft_rad_s, 1e-12);
    }
    for shaft_rad_s in [400.0, 900.0] {
        let terminal = machine_terminal(&spec, MachineMode::Generator, shaft_rad_s, BranchId(3));
        // The regulator holds the same voltage at every speed behind its own small
        // droop, not behind the armature, gives up to its limit and lets nothing
        // back in.
        let expected = SourceTerminal {
            branch: BranchId(3),
            open_circuit_v: 28.5,
            resistance_ohm: 0.001,
            limit_a: 300.0,
            accepts_current: false,
        };
        assert_eq!(terminal.unwrap(), Some(expected));
    }
}

#[test]
fn generator_loads_the_shaft_with_the_power_it_makes() {
    let spec = spec();
    // 200 A at 500 rad/s leave the posts at 28.5 V - 200 A * 0.001 ohm = 28.3 V, and
    // the armature loses 200 A * 0.025 ohm = 5 V more inside: 33.3 V * 200 A over
    // 500 rad/s = 13.32 N·m, and 5 N·m of drag.
    let torque_nm = machine_torque_nm(&spec, MachineMode::Generator, 200.0, 28.3, 500.0).unwrap();
    assert_close(torque_nm, -18.32, 1e-12);
    // What the shaft gives beyond the drag is what leaves the posts plus what heats
    // the armature.
    let from_shaft_w = (-torque_nm - 0.01 * 500.0) * 500.0;
    assert_close(from_shaft_w, 28.3 * 200.0 + 200.0 * 200.0 * 0.025, 1e-12);
    // With no current it only drags.
    let torque_nm = machine_torque_nm(&spec, MachineMode::Generator, 0.0, 28.5, 500.0).unwrap();
    assert_close(torque_nm, -5.0, 1e-12);
}

#[test]
fn machine_gives_the_same_bits_twice() {
    let spec = spec();
    let run = || {
        let mut seen = Vec::new();
        for step in 0..60 {
            let shaft_rad_s = 13.7 * f64::from(step);
            for mode in [MachineMode::Off, MachineMode::Motor, MachineMode::Generator] {
                let terminal = machine_terminal(&spec, mode, shaft_rad_s, BranchId(3)).unwrap();
                let torque_nm = machine_torque_nm(&spec, mode, -31.0, 20.0, shaft_rad_s).unwrap();
                seen.push((terminal, torque_nm.to_bits()));
            }
        }
        seen
    };
    assert_eq!(run(), run());
}

#[test]
fn machine_refuses_bad_input() {
    let good = spec();
    let bad = [
        StarterGeneratorSpec {
            volt_per_rad_s: 0.0,
            ..good
        },
        StarterGeneratorSpec {
            armature_ohm: 0.0,
            ..good
        },
        StarterGeneratorSpec {
            regulated_v: f64::NAN,
            ..good
        },
        StarterGeneratorSpec {
            regulation_ohm: -0.001,
            ..good
        },
        StarterGeneratorSpec {
            rated_a: -1.0,
            ..good
        },
        StarterGeneratorSpec {
            cut_in_rad_s: 0.0,
            ..good
        },
        StarterGeneratorSpec {
            drag_nm_per_rad_s: f64::INFINITY,
            ..good
        },
    ];
    let refused = |result: Result<(), SystemsError>| {
        matches!(result, Err(SystemsError::InvalidParameter { .. }))
    };
    for spec in bad {
        assert!(refused(spec.validate()));
        let terminal = machine_terminal(&spec, MachineMode::Motor, 100.0, BranchId(3));
        assert!(refused(terminal.map(|_| ())));
        let torque = machine_torque_nm(&spec, MachineMode::Motor, -10.0, 20.0, 100.0);
        assert!(refused(torque.map(|_| ())));
    }
    for shaft_rad_s in [-1.0, f64::NAN, f64::INFINITY] {
        let terminal = machine_terminal(&good, MachineMode::Motor, shaft_rad_s, BranchId(3));
        assert!(refused(terminal.map(|_| ())));
        let torque = machine_torque_nm(&good, MachineMode::Off, 0.0, 20.0, shaft_rad_s);
        assert!(refused(torque.map(|_| ())));
    }
    // The largest current there is gives a generator a torque that is no number.
    for current_a in [f64::NAN, f64::INFINITY, f64::MAX] {
        let torque = machine_torque_nm(&good, MachineMode::Generator, current_a, 28.0, 500.0);
        assert!(refused(torque.map(|_| ())));
    }
    for terminal_v in [-1.0, f64::NAN, f64::INFINITY] {
        let torque = machine_torque_nm(&good, MachineMode::Generator, 10.0, terminal_v, 500.0);
        assert!(refused(torque.map(|_| ())));
    }
    // A regulator without droop is a good machine; its feeder must then have resistance.
    let stiff = StarterGeneratorSpec {
        regulation_ohm: 0.0,
        ..good
    };
    assert_eq!(stiff.validate(), Ok(()));
}

const BATTERY_BUS: BusId = BusId(1);
const STARTER_BUS: BusId = BusId(2);
const BATTERY_FEEDER: BranchId = BranchId(1);
const START_CONTACTOR: BranchId = BranchId(2);
const MACHINE_FEEDER: BranchId = BranchId(3);
/// Step of the start, s.
const DT_S: f64 = 0.5;
/// Inertia of the shaft, kg·m²: with the step above the shaft goes half of the way to
/// its final speed in each step.
const INERTIA_KG_M2: f64 = 0.06;

/// A battery on one bus bar behind its breaker, a machine on another, and a start
/// contactor of 0.005 ohm between the two, its coil on the battery bus bar.
struct StartRig {
    net: ElectricalNetwork,
    battery: BatteryCircuitSpec,
    cell: BatteryCircuitState,
    breaker: BreakerSpec,
    breaker_state: BreakerState,
    contactor: ContactorSpec,
    contactor_state: ContactorState,
    machine: StarterGeneratorSpec,
    shaft_rad_s: f64,
}

/// What one instant of the rig showed.
struct Instant {
    battery_bus_v: f64,
    starter_bus_v: f64,
    /// Current out of the battery, A.
    battery_a: f64,
    /// Voltage at the battery's posts as the battery itself reports it, V.
    battery_posts_v: f64,
    torque_nm: f64,
}

impl StartRig {
    fn new() -> Self {
        let mut net = ElectricalNetwork::new();
        net.add_bus(BATTERY_BUS).unwrap();
        net.add_bus(STARTER_BUS).unwrap();
        let tie = BranchSpec {
            id: START_CONTACTOR,
            from: BATTERY_BUS,
            to: STARTER_BUS,
            resistance_ohm: 0.005,
            kind: BranchKind::Link,
        };
        net.add_branch(BranchSpec::feeder(BATTERY_FEEDER, BATTERY_BUS, 0.0), true)
            .unwrap();
        net.add_branch(tie, false).unwrap();
        net.add_branch(BranchSpec::feeder(MACHINE_FEEDER, STARTER_BUS, 0.0), true)
            .unwrap();
        // 24 V from nine tenths full upwards, behind 0.02 ohm at every charge.
        let battery = BatteryCircuitSpec {
            component: ComponentId(1),
            capacity_ah: 40.0,
            open_circuit_v: PiecewiseLinear::new("volts", &[(0.0, 20.0), (0.9, 24.0), (1.0, 24.0)])
                .unwrap(),
            resistance_ohm: PiecewiseLinear::constant(0.02),
            cold_resistance_per_k: 0.01,
            charge_efficiency: 0.9,
            heat_capacity_j_k: 20_000.0,
        };
        Self {
            net,
            battery,
            cell: BatteryCircuitState::full(&battery, BATTERY_REFERENCE_TEMPERATURE_K),
            breaker: BreakerSpec {
                branch: BATTERY_FEEDER,
                rating_a: 400.0,
                heat_time_s: 20.0,
            },
            breaker_state: BreakerState::default(),
            contactor: ContactorSpec {
                branch: START_CONTACTOR,
                pull_in_v: 18.0,
                drop_out_v: 8.0,
            },
            contactor_state: ContactorState::default(),
            machine: spec(),
            shaft_rad_s: 0.0,
        }
    }

    /// One instant: terminals, solve, then the battery, the machine, the breaker and
    /// the contactor take what the solve found. The switches move for the next instant.
    fn step(&mut self, mode: MachineMode, commanded: bool, dt_s: f64) -> Instant {
        let mut terminals =
            vec![battery_terminal(&self.battery, &self.cell, BATTERY_FEEDER).unwrap()];
        let machine = machine_terminal(&self.machine, mode, self.shaft_rad_s, MACHINE_FEEDER);
        terminals.extend(machine.unwrap());
        let solution = self.net.solve(&terminals, &[]).unwrap();
        assert!(solution.settled);
        let battery_a = solution.terminal_current_a[0];
        let machine_a = solution.terminal_current_a.get(1).copied().unwrap_or(0.0);
        let ambient_k = BATTERY_REFERENCE_TEMPERATURE_K;
        let output = step_battery_circuit(
            &self.battery,
            &mut self.cell,
            battery_a,
            ambient_k,
            0.0,
            dt_s,
        )
        .unwrap();
        // The feeder of the machine has no resistance: its posts are its bus bar.
        let starter_bus_v = solution.voltage_v(STARTER_BUS).unwrap();
        let torque_nm = machine_torque_nm(
            &self.machine,
            mode,
            machine_a,
            starter_bus_v,
            self.shaft_rad_s,
        )
        .unwrap();
        let battery_bus_v = solution.voltage_v(BATTERY_BUS).unwrap();
        step_breaker(&self.breaker, &mut self.breaker_state, battery_a, dt_s).unwrap();
        step_contactor(
            &self.contactor,
            &mut self.contactor_state,
            battery_bus_v,
            commanded,
        )
        .unwrap();
        self.net
            .set_closed(self.breaker.branch, self.breaker_state.closed)
            .unwrap();
        self.net
            .set_closed(self.contactor.branch, self.contactor_state.closed)
            .unwrap();
        Instant {
            battery_bus_v,
            starter_bus_v,
            battery_a,
            battery_posts_v: output.terminal_v,
            torque_nm,
        }
    }

    /// Lets the torque of an instant turn the shaft for one step.
    fn turn(&mut self, instant: &Instant) {
        self.shaft_rad_s += DT_S * instant.torque_nm / INERTIA_KG_M2;
    }
}

#[test]
fn battery_starts_a_motor_through_a_contactor() {
    let mut rig = StartRig::new();
    // Before the start the contactor is open: the battery bus bar shows the 24 V of
    // the battery and the starter bus bar is dead. 24 V on the coil pull it in.
    let idle = rig.step(MachineMode::Motor, true, 0.0);
    assert_close(idle.battery_bus_v, 24.0, 1e-12);
    assert_eq!(idle.starter_bus_v, 0.0);
    assert_eq!(idle.battery_a, 0.0);
    assert!(rig.contactor_state.closed);

    // Shaft at rest: 24 V round 0.02 + 0.005 + 0.025 ohm drive 480 A. The battery
    // loses 9.6 V inside, the armature alone holds the starter bus bar at 12 V, and
    // 0.05 N·m/A make 24 N·m.
    let rest = rig.step(MachineMode::Motor, true, DT_S);
    assert_close(rest.battery_a, 480.0, 1e-12);
    assert_close(rest.battery_bus_v, 14.4, 1e-12);
    assert_close(rest.starter_bus_v, 12.0, 1e-12);
    assert_close(rest.battery_posts_v, 14.4, 1e-12);
    assert_close(rest.torque_nm, 24.0, 1e-12);
    // 14.4 V would not have closed the contactor, but they hold it.
    assert!(rig.contactor_state.closed);
    // 480 A on a 400 A breaker for half a second: 0.5 s / 20 s * (1.2^2 - 1).
    assert_close(rig.breaker_state.heat, 0.011, 1e-12);
    // 24 N·m on 0.06 kg·m² for half a second: 200 rad/s.
    rig.turn(&rest);
    assert_close(rig.shaft_rad_s, 200.0, 1e-12);

    // At 200 rad/s the back-EMF is 10 V: 14 V round 0.05 ohm drive 280 A, the bus
    // bars come back to 18.4 V and 17 V, and 14 N·m less 2 N·m of drag turn the shaft.
    let turning = rig.step(MachineMode::Motor, true, DT_S);
    assert_close(turning.battery_a, 280.0, 1e-12);
    assert_close(turning.battery_bus_v, 18.4, 1e-12);
    assert_close(turning.starter_bus_v, 17.0, 1e-12);
    assert_close(turning.torque_nm, 12.0, 1e-12);
    // Under its rating the breaker has cooled to nothing.
    assert_eq!(rig.breaker_state.heat, 0.0);
    rig.turn(&turning);

    // From there the voltage only recovers, up to where torque and drag are even:
    // 24 - 0.06 w = 0 at 400 rad/s, with 80 A and 22.4 V on the battery bus bar.
    let mut drawn_ah = (rest.battery_a + turning.battery_a) * DT_S / 3600.0;
    let mut last = turning;
    for _ in 0..40 {
        let next = rig.step(MachineMode::Motor, true, DT_S);
        assert!(next.battery_bus_v > last.battery_bus_v);
        drawn_ah += next.battery_a * DT_S / 3600.0;
        rig.turn(&next);
        last = next;
    }
    assert_close(rig.shaft_rad_s, 400.0, 1e-9);
    assert_close(last.battery_a, 80.0, 1e-9);
    assert_close(last.battery_bus_v, 22.4, 1e-9);
    assert_close(last.torque_nm, 0.0, 1e-9);
    // Every ampere-hour that left is missing from the battery, and the breaker held.
    assert_close(rig.cell.charge_ah, 40.0 - drawn_ah, 1e-12);
    assert!(rig.breaker_state.closed);
}

#[test]
fn generator_recharges_the_battery_through_the_same_contactor() {
    let mut rig = StartRig::new();
    rig.cell.charge_ah = 38.0;
    rig.shaft_rad_s = 500.0;
    // The contactor is still open: the generator holds its own bus bar at 28.5 V and
    // gives nothing, and the battery bus bar closes the contactor.
    let apart = rig.step(MachineMode::Generator, true, DT_S);
    assert_close(apart.starter_bus_v, 28.5, 1e-12);
    assert_close(apart.battery_bus_v, 24.0, 1e-12);
    assert_close(apart.torque_nm, -5.0, 1e-12);
    assert!(rig.contactor_state.closed);
    // Joined: 28.5 V against 24 V round 0.001 + 0.005 + 0.02 ohm of regulation,
    // contactor and battery charge with 4.5 V / 0.026 ohm, about 173 A.
    let joined = rig.step(MachineMode::Generator, true, DT_S);
    let charge_a = 4.5 / 0.026;
    assert_close(joined.battery_a, -charge_a, 1e-12);
    assert_close(joined.battery_bus_v, 24.0 + charge_a * 0.02, 1e-12);
    assert_close(joined.starter_bus_v, 28.5 - charge_a * 0.001, 1e-12);
    assert_close(joined.battery_posts_v, 24.0 + charge_a * 0.02, 1e-12);
    // The shaft gives what leaves the posts and what heats the armature of
    // 0.025 ohm, over 500 rad/s, and 5 N·m of drag.
    let inside_v = joined.starter_bus_v + charge_a * 0.025;
    assert_close(
        joined.torque_nm,
        -(inside_v * charge_a / 500.0 + 5.0),
        1e-12,
    );
    // That current for half a second, nine tenths of it stored.
    assert_close(
        rig.cell.charge_ah,
        38.0 + charge_a * 0.5 / 3600.0 * 0.9,
        1e-12,
    );
    // Without the command the contactor opens, and the bus bars part again.
    rig.step(MachineMode::Generator, false, DT_S);
    assert!(!rig.contactor_state.closed);
    let parted = rig.step(MachineMode::Generator, false, DT_S);
    assert_eq!(parted.battery_a, 0.0);
    assert_close(parted.battery_bus_v, 24.0, 1e-12);
    assert_close(parted.starter_bus_v, 28.5, 1e-12);
}
