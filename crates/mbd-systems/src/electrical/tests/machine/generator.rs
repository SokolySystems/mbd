use super::*;
use crate::electrical::{LoadLaw, NetworkLoad};

/// One bus bar with the generator on feeder 1, a battery of 24 V behind 0.02 ohm on
/// feeder 2 when `with_battery` holds, and a load of `law` on feeder 3: the voltage
/// of the bus bar and the currents of the terminals.
fn generator_bus(with_battery: bool, law: LoadLaw) -> (f64, Vec<f64>) {
    solve_bus(with_battery.then_some(24.0), law)
}

/// The same with a battery of `battery_v`.
fn generator_beside(battery_v: f64, law: LoadLaw) -> (f64, Vec<f64>) {
    solve_bus(Some(battery_v), law)
}

fn solve_bus(battery_v: Option<f64>, law: LoadLaw) -> (f64, Vec<f64>) {
    let spec = spec();
    let mut net = ElectricalNetwork::new();
    net.add_bus(BusId(1)).unwrap();
    for branch in [1, 2, 3] {
        net.add_branch(BranchSpec::feeder(BranchId(branch), BusId(1), 0.0), true)
            .unwrap();
    }
    let generator = machine_terminal(&spec, MachineMode::Generator, 500.0, BranchId(1));
    let mut terminals = vec![generator.unwrap().unwrap()];
    if let Some(open_circuit_v) = battery_v {
        terminals.push(SourceTerminal {
            branch: BranchId(2),
            open_circuit_v,
            resistance_ohm: 0.02,
            limit_a: SourceTerminal::NO_LIMIT_A,
            accepts_current: true,
        });
    }
    let load = NetworkLoad {
        component: ComponentId(0),
        bus: BusId(1),
        branch: BranchId(3),
        law,
    };
    let solution = net.solve(&terminals, &[load]).unwrap();
    assert!(solution.settled);
    (
        solution.voltage_v(BusId(1)).unwrap(),
        solution.terminal_current_a,
    )
}

fn drawing(ampere: f64) -> LoadLaw {
    LoadLaw::Current {
        ampere,
        least_v: 18.0,
    }
}

#[test]
fn generator_holds_its_voltage_up_to_its_rating() {
    // The regulator holds the posts within its own droop of 0.001 ohm, whatever the
    // armature of 0.025 ohm loses inside.
    let (bus_v, _) = generator_bus(false, drawing(200.0));
    assert_close(bus_v, 28.3, 1e-12);
    let (bus_v, currents) = generator_bus(false, drawing(300.0));
    assert_close(bus_v, 28.2, 1e-12);
    assert_close(currents[0], 300.0, 1e-12);
    // Beside a battery of 24 V behind 0.02 ohm it carries the load and charges the
    // battery with all it has left: 300 A, of which 100 A lift the battery to 26 V.
    let (bus_v, currents) = generator_bus(true, drawing(200.0));
    assert_close(currents[0], 300.0, 1e-12);
    assert_close(currents[1], -100.0, 1e-12);
    assert_close(bus_v, 26.0, 1e-12);
    // A battery that is nearly as high takes little, and the bus bar stays up:
    // 28.5 V and 28 V behind 0.001 and 0.02 ohm with 200 A drawn.
    let (bus_v, currents) = generator_beside(28.0, drawing(200.0));
    let expected_v = (28.5 / 0.001 + 28.0 / 0.02 - 200.0) / (1.0 / 0.001 + 1.0 / 0.02);
    assert_close(bus_v, expected_v, 1e-12);
    assert!(bus_v > 28.2);
    assert!(currents[1] < 0.0);
}

#[test]
fn generator_at_its_limit_loads_the_shaft_with_what_it_makes() {
    let spec = spec();
    // Into 0.05 ohm it gives its 300 A at 15 V.
    let (bus_v, currents) = generator_bus(false, LoadLaw::Resistance { ohm: 0.05 });
    assert_close(currents[0], 300.0, 1e-12);
    assert_close(bus_v, 15.0, 1e-12);
    let torque_nm =
        machine_torque_nm(&spec, MachineMode::Generator, currents[0], bus_v, 500.0).unwrap();
    // Beyond the drag the shaft gives what the bus bar takes, 15 V * 300 A, and what
    // heats the armature, 300 A squared in 0.025 ohm.
    let from_shaft_w = (-torque_nm - 0.01 * 500.0) * 500.0;
    assert_close(from_shaft_w, 4500.0 + 2250.0, 1e-12);
    // That is less than at 28.2 V, where it gives the same current into a load that
    // asks no more than its rating.
    let (bus_v, currents) = generator_bus(false, drawing(300.0));
    let rated_nm =
        machine_torque_nm(&spec, MachineMode::Generator, currents[0], bus_v, 500.0).unwrap();
    assert_close(rated_nm, -((28.2 + 7.5) * 300.0 / 500.0 + 5.0), 1e-12);
    assert!(rated_nm < torque_nm);
}
