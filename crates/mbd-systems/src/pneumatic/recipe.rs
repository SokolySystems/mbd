use mbd_core::AmbientGas;
use mbd_systems::{
    GasVolumeSpec, GasVolumeState, OrificeSpec, SystemsError, gas_outflow_limit_kg,
    gas_pressure_pa, orifice_flow_between_kg_s, step_gas_volume,
};

/// A flow of gas during one step. `from` and `to` are places in the list of volumes;
/// `None` is the outside of the set: a supply, the open air.
struct Flow {
    from: Option<usize>,
    to: Option<usize>,
    kg_s: f64,
    /// Temperature of the gas where it comes from, K.
    temperature_k: f64,
}

/// Steps 1 and 2: the flow of every orifice between two volumes, from the pressures the
/// step begins with. An orifice is `(a, b, spec)`: it joins the volumes `a` and `b`.
fn orifice_flows(
    specs: &[GasVolumeSpec],
    states: &[GasVolumeState],
    orifices: &[(usize, usize, OrificeSpec)],
    gas: &AmbientGas,
) -> Result<Vec<Flow>, SystemsError> {
    let r = gas.specific_gas_constant_j_kg_k();
    let mut flows = Vec::new();
    for &(a, b, orifice) in orifices {
        // 1. The pressure and the temperature of the two volumes as the step begins.
        let a_pa = gas_pressure_pa(&specs[a], &states[a], r)?;
        let b_pa = gas_pressure_pa(&specs[b], &states[b], r)?;
        let (a_k, b_k) = (states[a].temperature_k, states[b].temperature_k);
        // 2. The flow from those. It leaves the side with the higher pressure.
        let kg_s = orifice_flow_between_kg_s(&orifice, a_pa, a_k, b_pa, b_k, gas)?;
        let leaves_a = kg_s >= 0.0;
        flows.push(Flow {
            from: Some(if leaves_a { a } else { b }),
            to: Some(if leaves_a { b } else { a }),
            kg_s: kg_s.abs(),
            temperature_k: if leaves_a { a_k } else { b_k },
        });
    }
    Ok(flows)
}

/// Steps 3 and 4: cuts the flows a volume cannot give and steps every volume. When it
/// returns, each flow holds what passed; true when a flow was cut short.
fn step_volumes(
    specs: &[GasVolumeSpec],
    states: &mut [GasVolumeState],
    flows: &mut [Flow],
    gas: &AmbientGas,
    dt_s: f64,
) -> Result<bool, SystemsError> {
    // 3. No volume gives more than it can in one step. Where the flows that leave a
    //    volume ask for more, each of them is cut by the same share. The limit of a
    //    volume does not count what enters it, so the cut needs no order.
    let mut cut_short = false;
    for (i, state) in states.iter().enumerate() {
        let leaving = flows.iter().filter(|f| f.from == Some(i));
        let asked_kg: f64 = leaving.map(|f| dt_s * f.kg_s).sum();
        let limit_kg = gas_outflow_limit_kg(state, gas)?;
        if asked_kg > limit_kg {
            cut_short = true;
            for flow in flows.iter_mut().filter(|f| f.from == Some(i)) {
                flow.kg_s *= limit_kg / asked_kg;
            }
        }
    }

    // 4. Step every volume, in any order: what enters it, each flow with the
    //    temperature it left its source at, and the sum of what leaves it.
    for (i, (spec, state)) in specs.iter().zip(states.iter_mut()).enumerate() {
        let entering = flows.iter().filter(|f| f.to == Some(i));
        let inflows: Vec<(f64, f64)> = entering.map(|f| (f.kg_s, f.temperature_k)).collect();
        let leaving = flows.iter().filter(|f| f.from == Some(i));
        let outflow_kg_s: f64 = leaving.map(|f| f.kg_s).sum();
        step_gas_volume(spec, state, &inflows, outflow_kg_s, 0.0, gas, dt_s)?;
    }
    Ok(cut_short)
}
