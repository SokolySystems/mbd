use mbd_airdata::PiecewiseLinear;
use mbd_core::{ComponentId, FaultState};

use super::network::assert_close;
use crate::electrical::{
    BATTERY_REFERENCE_TEMPERATURE_K, BatteryCircuitSpec, BatteryCircuitState, BranchId, BranchSpec,
    BusId, ElectricalNetwork, LoadLaw, NetworkLoad, SourceTerminal, battery_terminal,
    step_battery_circuit,
};
use crate::error::SystemsError;

mod charge;

const WARM_K: f64 = BATTERY_REFERENCE_TEMPERATURE_K;

fn table(points: &[(f64, f64)]) -> PiecewiseLinear {
    PiecewiseLinear::new("table", points).unwrap()
}

/// 40 A·h; 20 V empty, 24 V half full, 26 V full; 0.05 ohm empty falling to 0.02 ohm
/// full; 1 % more resistance for each kelvin of cold; nine tenths of the charging
/// current stored; 20 kJ/K.
fn spec() -> BatteryCircuitSpec {
    BatteryCircuitSpec {
        component: ComponentId(7),
        capacity_ah: 40.0,
        open_circuit_v: table(&[(0.0, 20.0), (0.5, 24.0), (1.0, 26.0)]),
        resistance_ohm: table(&[(0.0, 0.05), (1.0, 0.02)]),
        cold_resistance_per_k: 0.01,
        charge_efficiency: 0.9,
        heat_capacity_j_k: 20_000.0,
    }
}

/// A battery of `spec` holding `charge_ah` at the reference temperature.
fn holding(charge_ah: f64) -> BatteryCircuitState {
    BatteryCircuitState {
        charge_ah,
        ..BatteryCircuitState::full(&spec(), WARM_K)
    }
}

fn faulted(fault: FaultState) -> BatteryCircuitState {
    BatteryCircuitState {
        fault,
        ..BatteryCircuitState::full(&spec(), WARM_K)
    }
}

#[test]
fn terminal_follows_the_tables() {
    let spec = spec();
    let full = BatteryCircuitState::full(&spec, WARM_K);
    assert_eq!(full.charge_ah, 40.0);
    assert_eq!(full.fault, FaultState::Nominal);
    assert_eq!(full.state_of_charge(&spec), 1.0);
    let terminal = battery_terminal(&spec, &full, BranchId(3)).unwrap();
    assert_eq!(terminal.branch, BranchId(3));
    assert_close(terminal.open_circuit_v, 26.0, 1e-12);
    assert_close(terminal.resistance_ohm, 0.02, 1e-12);
    assert_eq!(terminal.limit_a, SourceTerminal::NO_LIMIT_A);
    // Full, it has no room for charge and takes no current.
    assert!(!terminal.accepts_current);
    // Three quarters full: half way from 24 V to 26 V, and three quarters of the way
    // from 0.05 ohm down to 0.02 ohm.
    let part = holding(30.0);
    assert_close(part.state_of_charge(&spec), 0.75, 1e-12);
    let terminal = battery_terminal(&spec, &part, BranchId(3)).unwrap();
    assert_close(terminal.open_circuit_v, 25.0, 1e-12);
    assert_close(terminal.resistance_ohm, 0.0275, 1e-12);
    assert_eq!(terminal.limit_a, SourceTerminal::NO_LIMIT_A);
    assert!(terminal.accepts_current);
}

#[test]
fn cold_raises_the_resistance_and_warmth_does_not_lower_it() {
    let spec = spec();
    // 20 K under the reference at 1 % for each kelvin: 0.02 ohm * 1.2.
    let cold = BatteryCircuitState::full(&spec, WARM_K - 20.0);
    let terminal = battery_terminal(&spec, &cold, BranchId(3)).unwrap();
    assert_close(terminal.resistance_ohm, 0.024, 1e-12);
    assert_close(terminal.open_circuit_v, 26.0, 1e-12);
    let hot = BatteryCircuitState::full(&spec, WARM_K + 30.0);
    let terminal = battery_terminal(&spec, &hot, BranchId(3)).unwrap();
    assert_close(terminal.resistance_ohm, 0.02, 1e-12);
}

#[test]
fn discharge_counts_ampere_hours_and_heats_by_i2r() {
    let spec = spec();
    let mut state = BatteryCircuitState::full(&spec, WARM_K);
    // 80 A for a quarter of an hour, with no cooling.
    let output = step_battery_circuit(&spec, &mut state, 80.0, WARM_K, 0.0, 900.0).unwrap();
    // 26 V less 80 A * 0.02 ohm; 80^2 * 0.02 ohm.
    assert_close(output.terminal_v, 24.4, 1e-12);
    assert_close(output.heat_w, 128.0, 1e-12);
    // 80 A * 0.25 h = 20 A·h gone.
    assert_close(state.charge_ah, 20.0, 1e-12);
    // 128 W * 900 s into 20 kJ/K: 5.76 K.
    assert_close(state.temperature_k, WARM_K + 5.76, 1e-12);
}

#[test]
fn charge_is_conserved_over_many_steps() {
    let spec = spec();
    let mut state = BatteryCircuitState::full(&spec, WARM_K);
    let mut drawn_ah = 0.0;
    for step in 0..900 {
        let current_a = 60.0 + 0.05 * f64::from(step);
        step_battery_circuit(&spec, &mut state, current_a, WARM_K, 2.0, 1.0).unwrap();
        drawn_ah += current_a / 3600.0;
    }
    // What left the posts left the battery, whatever the voltage and the heat did.
    assert_close(state.charge_ah + drawn_ah, 40.0, 1e-12);
}

#[test]
fn charging_stores_only_its_efficiency() {
    let spec = spec();
    let mut state = holding(20.0);
    // 40 A into the half-full battery for half an hour.
    let output = step_battery_circuit(&spec, &mut state, -40.0, WARM_K, 0.0, 1800.0).unwrap();
    // Half full it is 24 V behind 0.035 ohm: on charge the posts stand above it.
    assert_close(output.terminal_v, 24.0 + 40.0 * 0.035, 1e-12);
    // The resistance loses 40 A squared in 0.035 ohm, and the tenth of the current
    // that is not stored, 4 A at 24 V, is heat too.
    assert_close(output.heat_w, 1600.0 * 0.035 + 24.0 * 4.0, 1e-12);
    // 20 A·h went in at the posts and nine tenths of it stayed.
    assert_close(state.charge_ah, 38.0, 1e-12);
}

#[test]
fn charge_stays_between_empty_and_full() {
    let spec = spec();
    let mut state = BatteryCircuitState::full(&spec, WARM_K);
    step_battery_circuit(&spec, &mut state, -40.0, WARM_K, 0.0, 3600.0).unwrap();
    assert_eq!(state.charge_ah, 40.0);
    let mut state = holding(0.5);
    step_battery_circuit(&spec, &mut state, 80.0, WARM_K, 0.0, 3600.0).unwrap();
    assert_eq!(state.charge_ah, 0.0);
    assert_eq!(state.state_of_charge(&spec), 0.0);
    // Empty, it shows what its table says but gives nothing; it can still be charged.
    let terminal = battery_terminal(&spec, &state, BranchId(3)).unwrap();
    assert_close(terminal.open_circuit_v, 20.0, 1e-12);
    assert_close(terminal.resistance_ohm, 0.05, 1e-12);
    assert_eq!(terminal.limit_a, 0.0);
    assert!(terminal.accepts_current);
}

#[test]
fn temperature_goes_to_where_the_cooling_carries_the_heat() {
    let flat = BatteryCircuitSpec {
        open_circuit_v: PiecewiseLinear::constant(26.0),
        resistance_ohm: PiecewiseLinear::constant(0.02),
        ..spec()
    };
    let ambient_k = WARM_K - 10.0;
    // 50 A make 50 W. At 10 K over the ambient a conductance of 4 W/K takes 40 W, so
    // 10 W are left; the loss is taken at the end of the step:
    // dT = 100 s * 10 W / (20 000 J/K + 100 s * 4 W/K).
    let mut state = BatteryCircuitState::full(&flat, WARM_K);
    let output = step_battery_circuit(&flat, &mut state, 50.0, ambient_k, 4.0, 100.0).unwrap();
    assert_close(output.heat_w, 50.0, 1e-12);
    assert_close(state.temperature_k, WARM_K + 1000.0 / 20_400.0, 1e-12);
    // However long the step, the temperature only goes to where 4 W/K carry 50 W:
    // 12.5 K over the ambient.
    let mut state = BatteryCircuitState::full(&flat, WARM_K);
    step_battery_circuit(&flat, &mut state, 50.0, ambient_k, 4.0, 1.0e9).unwrap();
    assert_close(state.temperature_k, ambient_k + 12.5, 1e-6);
    // There it stays.
    let mut state = BatteryCircuitState::full(&flat, ambient_k + 12.5);
    step_battery_circuit(&flat, &mut state, 50.0, ambient_k, 4.0, 10.0).unwrap();
    assert_close(state.temperature_k, ambient_k + 12.5, 1e-12);
    // With no current and no cooling nothing moves at all.
    let mut state = BatteryCircuitState::full(&flat, WARM_K);
    let before = state;
    step_battery_circuit(&flat, &mut state, 0.0, ambient_k, 0.0, 100.0).unwrap();
    assert_eq!(state, before);
}

#[test]
fn terminal_and_step_agree_with_the_network() {
    let spec = spec();
    let mut state = holding(30.0);
    let mut net = ElectricalNetwork::new();
    net.add_bus(BusId(1)).unwrap();
    for branch in [1, 2] {
        net.add_branch(BranchSpec::feeder(BranchId(branch), BusId(1), 0.0), true)
            .unwrap();
    }
    let load = NetworkLoad {
        component: ComponentId(8),
        bus: BusId(1),
        branch: BranchId(2),
        law: LoadLaw::Resistance { ohm: 1.0 },
    };
    let terminal = battery_terminal(&spec, &state, BranchId(1)).unwrap();
    let solution = net.solve(&[terminal], &[load]).unwrap();
    // 25 V behind 0.0275 ohm on 1 ohm.
    let current_a = solution.terminal_current_a[0];
    assert_close(current_a, 25.0 / 1.0275, 1e-12);
    // The battery, given that current, shows the voltage the network found on its bus.
    let output = step_battery_circuit(&spec, &mut state, current_a, WARM_K, 0.0, 1.0).unwrap();
    assert_close(
        output.terminal_v,
        solution.voltage_v(BusId(1)).unwrap(),
        1e-12,
    );
}

#[test]
fn open_battery_gives_and_takes_nothing() {
    let spec = spec();
    for fault in [
        FaultState::StuckOff,
        FaultState::Jammed,
        FaultState::Degraded { efficiency: 0.0 },
    ] {
        let mut state = faulted(fault);
        let terminal = battery_terminal(&spec, &state, BranchId(3)).unwrap();
        assert_eq!(terminal.open_circuit_v, 0.0);
        assert_eq!(terminal.limit_a, 0.0);
        assert!(!terminal.accepts_current);
        // Whatever current the host hands it, none goes through the cells.
        let before = state;
        let output = step_battery_circuit(&spec, &mut state, 50.0, WARM_K, 0.0, 60.0).unwrap();
        assert_eq!(output.terminal_v, 0.0);
        assert_eq!(output.heat_w, 0.0);
        assert_eq!(state, before);
    }
}

#[test]
fn degraded_battery_has_more_resistance() {
    let spec = spec();
    let state = faulted(FaultState::Degraded { efficiency: 0.5 });
    let terminal = battery_terminal(&spec, &state, BranchId(3)).unwrap();
    assert_close(terminal.open_circuit_v, 26.0, 1e-12);
    assert_close(terminal.resistance_ohm, 0.04, 1e-12);
    assert_eq!(terminal.limit_a, SourceTerminal::NO_LIMIT_A);
    // Faults that have no meaning for a battery leave it as it is.
    let odd = faulted(FaultState::SensorBias { offset: 1.0 });
    let whole = BatteryCircuitState::full(&spec, WARM_K);
    assert_eq!(
        battery_terminal(&spec, &odd, BranchId(3)).unwrap(),
        battery_terminal(&spec, &whole, BranchId(3)).unwrap()
    );
}

#[test]
fn shorted_battery_burns_its_own_charge() {
    let spec = spec();
    let mut state = faulted(FaultState::ShortCircuit);
    // To its bus bar it is a resistance to the reference.
    let terminal = battery_terminal(&spec, &state, BranchId(3)).unwrap();
    assert_eq!(terminal.open_circuit_v, 0.0);
    assert_close(terminal.resistance_ohm, 0.02, 1e-12);
    assert_eq!(terminal.limit_a, 0.0);
    assert!(terminal.accepts_current);
    // Inside, 26 V drive 1300 A through 0.02 ohm: 33.8 kW, and 1.3 A·h in 3.6 s.
    let output = step_battery_circuit(&spec, &mut state, 0.0, WARM_K, 0.0, 3.6).unwrap();
    // With no current through its posts they stand at the reference.
    assert_eq!(output.terminal_v, 0.0);
    assert_close(output.heat_w, 33_800.0, 1e-12);
    assert_close(state.charge_ah, 38.7, 1e-12);
    // 33.8 kW * 3.6 s into 20 kJ/K: 6.084 K.
    assert_close(state.temperature_k, WARM_K + 6.084, 1e-12);
    // What the bus bar pushes into the short heats it too: 100^2 * 0.02 ohm more.
    let mut state = faulted(FaultState::ShortCircuit);
    let output = step_battery_circuit(&spec, &mut state, -100.0, WARM_K, 0.0, 3.6).unwrap();
    assert_close(output.heat_w, 34_000.0, 1e-12);
    // Empty, nothing is left to burn.
    let mut state = BatteryCircuitState {
        charge_ah: 0.0,
        ..faulted(FaultState::ShortCircuit)
    };
    let output = step_battery_circuit(&spec, &mut state, 0.0, WARM_K, 0.0, 3.6).unwrap();
    assert_eq!(output.heat_w, 0.0);
}

#[test]
fn battery_gives_the_same_bits_twice() {
    let spec = spec();
    let run = || {
        let mut state = BatteryCircuitState::full(&spec, WARM_K - 15.0);
        let mut seen = Vec::new();
        for step in 0..200 {
            let current_a = 90.0 - 1.3 * f64::from(step);
            let output =
                step_battery_circuit(&spec, &mut state, current_a, WARM_K - 20.0, 3.0, 7.0)
                    .unwrap();
            seen.push((output.terminal_v.to_bits(), output.heat_w.to_bits()));
        }
        (seen, state)
    };
    assert_eq!(run(), run());
}

#[test]
fn battery_refuses_a_bad_spec() {
    let good = spec();
    let state = BatteryCircuitState::full(&good, WARM_K);
    let bad = [
        BatteryCircuitSpec {
            capacity_ah: 0.0,
            ..good
        },
        BatteryCircuitSpec {
            open_circuit_v: table(&[(0.0, -1.0), (1.0, 26.0)]),
            ..good
        },
        BatteryCircuitSpec {
            resistance_ohm: table(&[(0.0, 0.05), (1.0, 0.0)]),
            ..good
        },
        BatteryCircuitSpec {
            cold_resistance_per_k: -0.01,
            ..good
        },
        BatteryCircuitSpec {
            charge_efficiency: 0.0,
            ..good
        },
        BatteryCircuitSpec {
            charge_efficiency: 1.5,
            ..good
        },
        BatteryCircuitSpec {
            charge_efficiency: f64::NAN,
            ..good
        },
        BatteryCircuitSpec {
            heat_capacity_j_k: 0.0,
            ..good
        },
    ];
    for spec in bad {
        assert!(matches!(
            spec.validate(),
            Err(SystemsError::InvalidParameter { .. })
        ));
        assert!(battery_terminal(&spec, &state, BranchId(3)).is_err());
        let mut stepped = state;
        assert!(step_battery_circuit(&spec, &mut stepped, 10.0, WARM_K, 0.0, 1.0).is_err());
        assert_eq!(stepped, state);
    }
}

#[test]
fn battery_refuses_a_bad_state_or_step_and_changes_nothing() {
    let spec = spec();
    let good = BatteryCircuitState::full(&spec, WARM_K);
    let refused = |result: Result<(), SystemsError>| {
        matches!(result, Err(SystemsError::InvalidParameter { .. }))
    };
    for (charge_ah, temperature_k) in [
        (-1.0, WARM_K),
        (40.5, WARM_K),
        (f64::NAN, WARM_K),
        (20.0, 0.0),
        (20.0, f64::INFINITY),
    ] {
        let mut state = BatteryCircuitState {
            charge_ah,
            temperature_k,
            ..good
        };
        assert!(refused(
            battery_terminal(&spec, &state, BranchId(3)).map(|_| ())
        ));
        let step = step_battery_circuit(&spec, &mut state, 10.0, WARM_K, 0.0, 1.0);
        assert!(refused(step.map(|_| ())));
    }
    // A fault with a figure out of range is refused by the fault itself.
    let mut state = faulted(FaultState::Degraded { efficiency: 2.0 });
    assert!(matches!(
        step_battery_circuit(&spec, &mut state, 10.0, WARM_K, 0.0, 1.0),
        Err(SystemsError::Mbd(_))
    ));
    // Current, ambient, cooling and step length.
    for (current_a, ambient_k, cooling_w_k, dt_s) in [
        (f64::NAN, WARM_K, 0.0, 1.0),
        (f64::INFINITY, WARM_K, 0.0, 1.0),
        (10.0, 0.0, 0.0, 1.0),
        (10.0, f64::NAN, 0.0, 1.0),
        (10.0, WARM_K, -1.0, 1.0),
        (10.0, WARM_K, 0.0, -1.0),
        (10.0, WARM_K, 0.0, f64::NAN),
        (f64::MAX, WARM_K, 0.0, 1.0),
    ] {
        let mut state = good;
        let step = step_battery_circuit(&spec, &mut state, current_a, ambient_k, cooling_w_k, dt_s);
        assert!(refused(step.map(|_| ())));
        assert_eq!(state, good);
    }
}
