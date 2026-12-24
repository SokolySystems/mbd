use super::*;
use crate::electrical::NetworkSolution;

/// One bus bar with a feeder for each of `terminals`, on branches 1 and up, solved.
fn one_bus(terminals: &[SourceTerminal]) -> NetworkSolution {
    let mut net = ElectricalNetwork::new();
    net.add_bus(BusId(1)).unwrap();
    for terminal in terminals {
        net.add_branch(BranchSpec::feeder(terminal.branch, BusId(1), 0.0), true)
            .unwrap();
    }
    net.solve(terminals, &[]).unwrap()
}

/// A generator of 28.5 V behind `resistance_ohm` with a limit of 300 A.
fn generator(resistance_ohm: f64) -> SourceTerminal {
    SourceTerminal {
        branch: BranchId(1),
        open_circuit_v: 28.5,
        resistance_ohm,
        limit_a: 300.0,
        accepts_current: false,
    }
}

/// One step of `dt_s` beside `generator`: the current into the battery, the voltage
/// of the bus bar, and the energy taken at the posts and made to heat, J.
fn charge_step(
    spec: &BatteryCircuitSpec,
    state: &mut BatteryCircuitState,
    generator: SourceTerminal,
    dt_s: f64,
) -> (f64, f64, f64, f64) {
    let terminal = battery_terminal(spec, state, BranchId(2)).unwrap();
    let solution = one_bus(&[generator, terminal]);
    let current_a = solution.terminal_current_a[1];
    let bus_v = solution.voltage_v(BusId(1)).unwrap();
    let output = step_battery_circuit(spec, state, current_a, WARM_K, 0.0, dt_s).unwrap();
    if current_a != 0.0 {
        assert_close(output.terminal_v, bus_v, 1e-12);
    }
    let taken_j = -current_a * bus_v * dt_s;
    (-current_a, bus_v, taken_j, output.heat_w * dt_s)
}

#[test]
fn full_battery_takes_no_charge() {
    let spec = spec();
    let mut state = holding(40.0);
    // Beside a generator of 28.5 V behind 0.025 ohm: the generator holds the bus bar
    // and nothing goes into the battery, now or later.
    for _ in 0..100 {
        let (into_a, bus_v, _, heat_j) = charge_step(&spec, &mut state, generator(0.025), 1.0);
        assert_eq!(into_a, 0.0);
        assert_close(bus_v, 28.5, 1e-12);
        assert_eq!(heat_j, 0.0);
    }
    assert_eq!(state, holding(40.0));
    // It gives as before: against a terminal of 20 V, 6 V round 0.02 + 0.04 ohm.
    let low = SourceTerminal {
        open_circuit_v: 20.0,
        resistance_ohm: 0.04,
        limit_a: 0.0,
        accepts_current: true,
        ..generator(0.0)
    };
    let full = battery_terminal(&spec, &state, BranchId(2)).unwrap();
    let solution = one_bus(&[low, full]);
    assert_close(solution.terminal_current_a[1], 100.0, 1e-12);
    // One ampere-second under full it takes charge again.
    let nearly = holding(40.0 - 1.0 / 3600.0);
    let terminal = battery_terminal(&spec, &nearly, BranchId(2)).unwrap();
    assert!(terminal.accepts_current);
}

#[test]
fn battery_fills_to_its_capacity_and_then_takes_nothing() {
    let spec = spec();
    // Steps that go evenly into the charge that is missing, and steps that do not.
    for dt_s in [1.0 / 30.0, 0.1, 1.0, 7.0] {
        let mut state = holding(39.9);
        let mut taken_j = 0.0;
        let mut kept_j = 0.0;
        let mut steps = 0;
        while state.charge_ah < 40.0 {
            let before = state;
            let (into_a, _, posts_j, heat_j) =
                charge_step(&spec, &mut state, generator(0.025), dt_s);
            assert!(into_a > 55.0);
            let cells_v = battery_terminal(&spec, &before, BranchId(2))
                .unwrap()
                .open_circuit_v;
            taken_j += posts_j;
            kept_j += cells_v * (state.charge_ah - before.charge_ah) * 3600.0 + heat_j;
            steps += 1;
        }
        // 0.1 A·h at nine tenths of about 55.6 A take 7.2 s.
        assert!(f64::from(steps) * dt_s < 7.4 + dt_s, "{steps} of {dt_s} s");
        assert_eq!(state.charge_ah, 40.0);
        // What the posts took is in the charge or was heat, the last step included.
        assert_close(kept_j, taken_j, 1e-9);
        assert_eq!(
            charge_step(&spec, &mut state, generator(0.025), dt_s).0,
            0.0
        );
    }
}

#[test]
fn charging_current_falls_away_where_the_table_rises_to_the_bus_voltage() {
    // The last tenth of the charge lifts the cells from 26 V to the 28.5 V of the
    // regulator.
    let spec = BatteryCircuitSpec {
        open_circuit_v: table(&[(0.0, 20.0), (0.9, 26.0), (1.0, 28.5)]),
        resistance_ohm: PiecewiseLinear::constant(0.02),
        ..spec()
    };
    let mut state = holding(36.0);
    let (first_a, ..) = charge_step(&spec, &mut state, generator(0.001), 1.0);
    // 2.5 V round 0.001 + 0.02 ohm.
    assert_close(first_a, 2.5 / 0.021, 1e-12);
    // The current then falls by the same share in every second: 25 V for a whole
    // charge of 40 A·h, of which nine tenths of each ampere-second is stored.
    let share = 1.0 - 25.0 * 0.9 / (40.0 * 3600.0 * 0.021);
    let mut last_a = first_a;
    for _ in 0..1500 {
        let (into_a, ..) = charge_step(&spec, &mut state, generator(0.001), 1.0);
        assert_close(into_a, last_a * share, 1e-9);
        assert!(into_a < last_a);
        last_a = into_a;
    }
    assert!(last_a < 0.01, "{last_a} A");
    assert!(state.charge_ah > 39.999 && state.charge_ah <= 40.0);
}

#[test]
fn charge_that_is_not_stored_heats_the_battery() {
    let spec = spec();
    // Half full, 40 A in for one second: the posts take 25.4 V * 40 A.
    let mut state = holding(20.0);
    let output = step_battery_circuit(&spec, &mut state, -40.0, WARM_K, 0.0, 1.0).unwrap();
    let stored_w = 24.0 * (state.charge_ah - 20.0) * 3600.0;
    assert_close(stored_w, 864.0, 1e-9);
    assert_close(output.terminal_v * 40.0, stored_w + output.heat_w, 1e-9);
    assert_close(output.heat_w, 56.0 + 96.0, 1e-9);
    // 152 J into 20 kJ/K.
    assert_close(state.temperature_k, WARM_K + 152.0 / 20_000.0, 1e-12);
    // Full, a current pushed in stores nothing, and all the posts take is heat.
    for dt_s in [1.0, 0.0] {
        let mut state = holding(40.0);
        let output = step_battery_circuit(&spec, &mut state, -55.5556, WARM_K, 0.0, dt_s).unwrap();
        assert_eq!(state.charge_ah, 40.0);
        assert_close(output.terminal_v * 55.5556, output.heat_w, 1e-9);
    }
    // With room for less than the step brings, only what does not fit is heat on
    // top: 36 A would be stored for one second, and there is room for 18 A·s.
    let mut state = holding(40.0 - 18.0 / 3600.0);
    let output = step_battery_circuit(&spec, &mut state, -40.0, WARM_K, 0.0, 1.0).unwrap();
    assert_eq!(state.charge_ah, 40.0);
    let ohm = 0.02 + 0.03 * 18.0 / 3600.0 / 40.0;
    let cells_v = output.terminal_v - 40.0 * ohm;
    assert_close(output.heat_w, 1600.0 * ohm + cells_v * (40.0 - 18.0), 1e-9);
    // The heat is a power: a step of no length makes the same of it.
    let mut state = holding(20.0);
    let output = step_battery_circuit(&spec, &mut state, -40.0, WARM_K, 0.0, 0.0).unwrap();
    assert_close(output.heat_w, 56.0 + 96.0, 1e-9);
    assert_eq!(state.charge_ah, 20.0);
}

#[test]
fn shorted_battery_shows_the_voltage_its_bus_bar_has() {
    let spec = spec();
    // 100 A pushed into the short through its 0.02 ohm stand 2 V on the posts.
    let mut state = faulted(FaultState::ShortCircuit);
    let output = step_battery_circuit(&spec, &mut state, -100.0, WARM_K, 0.0, 1.0).unwrap();
    assert_close(output.terminal_v, 2.0, 1e-12);
    // On a source of 28 V behind 0.02 ohm the network finds 14 V, and so does the step.
    let mut state = faulted(FaultState::ShortCircuit);
    let feed = SourceTerminal {
        open_circuit_v: 28.0,
        limit_a: SourceTerminal::NO_LIMIT_A,
        accepts_current: true,
        ..generator(0.02)
    };
    let shorted = battery_terminal(&spec, &state, BranchId(2)).unwrap();
    let solution = one_bus(&[feed, shorted]);
    let bus_v = solution.voltage_v(BusId(1)).unwrap();
    assert_close(bus_v, 14.0, 1e-12);
    let current_a = solution.terminal_current_a[1];
    let output = step_battery_circuit(&spec, &mut state, current_a, WARM_K, 0.0, 1.0).unwrap();
    assert_close(output.terminal_v, bus_v, 1e-12);
}

#[test]
fn shorted_battery_burns_no_more_than_it_holds() {
    let spec = spec();
    // Half full it drives 24 V / 0.035 ohm through the short, 686 A, and 20 A·h last
    // for 105 s. In a step of 1000 s it burns those 20 A·h at 24 V, and no more.
    let mut state = BatteryCircuitState {
        charge_ah: 20.0,
        ..faulted(FaultState::ShortCircuit)
    };
    let output = step_battery_circuit(&spec, &mut state, 0.0, WARM_K, 0.0, 1000.0).unwrap();
    assert_close(output.heat_w * 1000.0, 24.0 * 20.0 * 3600.0, 1e-12);
    assert_eq!(state.charge_ah, 0.0);
}
