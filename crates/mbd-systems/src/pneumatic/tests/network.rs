use mbd_core::AmbientGas;

use super::{air, close};
use crate::pneumatic::{
    GasVolumeSpec, GasVolumeState, OrificeSpec, RegulatorSpec, critical_pressure_ratio,
    gas_pressure_pa, orifice_flow_between_kg_s, orifice_flow_kg_s, regulator_flow_kg_s,
    step_gas_volume,
};

/// Steps two volumes joined by an orifice: what leaves one enters the other, with the
/// temperature it left at.
fn exchange(
    orifice: &OrificeSpec,
    spec_a: &GasVolumeSpec,
    a: &mut GasVolumeState,
    spec_b: &GasVolumeSpec,
    b: &mut GasVolumeState,
    gas: &AmbientGas,
    dt_s: f64,
) {
    let r = gas.specific_gas_constant_j_kg_k();
    let a_pa = gas_pressure_pa(spec_a, a, r).unwrap();
    let b_pa = gas_pressure_pa(spec_b, b, r).unwrap();
    let a_k = a.temperature_k;
    let b_k = b.temperature_k;
    let flow = orifice_flow_between_kg_s(orifice, a_pa, a_k, b_pa, b_k, gas).unwrap();
    if flow >= 0.0 {
        let out = step_gas_volume(spec_a, a, &[], flow, 0.0, gas, dt_s).unwrap();
        step_gas_volume(spec_b, b, &[(out.outflow_kg_s, a_k)], 0.0, 0.0, gas, dt_s).unwrap();
    } else {
        let out = step_gas_volume(spec_b, b, &[], -flow, 0.0, gas, dt_s).unwrap();
        step_gas_volume(spec_a, a, &[(out.outflow_kg_s, b_k)], 0.0, 0.0, gas, dt_s).unwrap();
    }
}

/// A 20 litre volume at 600 kPa and a 50 litre volume at 100 kPa, both at 300 K, joined
/// by an orifice and stepped `steps` times at 5 ms.
fn joined_pair(steps: u32) -> (GasVolumeState, GasVolumeState) {
    let gas = air();
    let r = gas.specific_gas_constant_j_kg_k();
    let orifice = OrificeSpec {
        area_m2: 2.0e-5,
        discharge: 0.7,
    };
    let spec_a = GasVolumeSpec { volume_m3: 0.02 };
    let spec_b = GasVolumeSpec { volume_m3: 0.05 };
    let mut a = GasVolumeState::at_pressure(&spec_a, 6.0e5, 300.0, r).unwrap();
    let mut b = GasVolumeState::at_pressure(&spec_b, 1.0e5, 300.0, r).unwrap();
    let mass_kg = a.mass_kg + b.mass_kg;
    let energy_kg_k = a.mass_kg * a.temperature_k + b.mass_kg * b.temperature_k;
    for _ in 0..steps {
        exchange(&orifice, &spec_a, &mut a, &spec_b, &mut b, &gas, 0.005);
        // Mass is kept, and with one c_v for both so is the energy c_v Σ m T: nothing
        // crosses the outer boundary.
        assert!(close(a.mass_kg + b.mass_kg, mass_kg, 1e-12));
        let now_kg_k = a.mass_kg * a.temperature_k + b.mass_kg * b.temperature_k;
        assert!(close(now_kg_k, energy_kg_k, 1e-12));
    }
    (a, b)
}

#[test]
fn a_bottle_empties_through_a_choked_orifice_along_the_isothermal_exponential() {
    // While the orifice is choked the flow is
    //   ṁ = C_d A p ψ / √(R T),   ψ = √γ (2/(γ+1))^((γ+1)/(2(γ−1)))
    // and at a constant temperature p = m R T / V, so
    //   dm/dt = −m / τ,   τ = V / (C_d A ψ √(R T)),   m(t) = m₀ exp(−t/τ)
    // and the pressure follows the same exponential.
    //
    // The temperature is held by giving the gas back the heat of its expansion: an
    // outflow alone cools it at m dT/dt = −(γ−1) ṁ T, which Q = (γ−1) c_v ṁ T = ṁ R T
    // cancels.
    //
    // The explicit step makes the decay m_n = m₀ (1 − x)^n with x = dt/τ. Since
    // ln((1 − x)^n) = −n x − n x²/2 − …, after n = 10 000 steps of x = 1/5000, which is
    // t = 2τ, the stepped mass is below the exponential by the share n x²/2 = 2e-4.
    // The tolerance against the exponential is 3e-4.
    let gas = air();
    let r = gas.specific_gas_constant_j_kg_k();
    let g = gas.adiabatic_index();
    let bottle = GasVolumeSpec { volume_m3: 0.01 };
    let orifice = OrificeSpec {
        area_m2: 1.0e-5,
        discharge: 0.8,
    };
    let (start_pa, start_k, outside_pa) = (1.0e7, 300.0, 1.0e5);
    let mut state = GasVolumeState::at_pressure(&bottle, start_pa, start_k, r).unwrap();
    let start_kg = state.mass_kg;

    let psi = libm::sqrt(g) * libm::pow(2.0 / (g + 1.0), (g + 1.0) / (2.0 * (g - 1.0)));
    let tau_s = 0.01 / (0.8 * 1.0e-5 * psi * libm::sqrt(r * start_k));
    let steps: i32 = 10_000;
    let dt_s = tau_s / 5000.0;
    for _ in 0..steps {
        let pressure_pa = gas_pressure_pa(&bottle, &state, r).unwrap();
        let flow = orifice_flow_kg_s(&orifice, pressure_pa, state.temperature_k, outside_pa, &gas)
            .unwrap();
        let heat_w = flow * r * state.temperature_k;
        let out = step_gas_volume(&bottle, &mut state, &[], flow, heat_w, &gas, dt_s).unwrap();
        assert!(!out.outflow_limited && !out.temperature_limited);
    }

    // Still choked at the end, and still at the temperature it started at.
    let end_pa = gas_pressure_pa(&bottle, &state, r).unwrap();
    assert!(outside_pa / end_pa < critical_pressure_ratio(&gas).unwrap());
    assert!((state.temperature_k - start_k).abs() < 1e-9);

    // The stepped decay to rounding, and the exponential to the stated tolerance.
    let x = dt_s / tau_s;
    let stepped_kg = start_kg * libm::pow(1.0 - x, f64::from(steps));
    assert!(close(state.mass_kg, stepped_kg, 1e-9));
    assert!(close(state.mass_kg, start_kg * libm::exp(-2.0), 3e-4));
    assert!(close(end_pa, start_pa * libm::exp(-2.0), 3e-4));
}

#[test]
fn an_adiabatic_blowdown_cools_along_the_isentrope() {
    // With no heat the two balances are dm/dt = −ṁ and m dT/dt = −(γ−1) ṁ T, so
    // dT/T = (γ−1) dm/m and T / T₀ = (m / m₀)^(γ−1) whatever the flow does.
    //
    // One explicit step that takes the share a of the mass gives
    // T'/T = 1 − (γ−1) a / (1 − a) against (1 − a)^(γ−1): low by (γ−1)(γ/2) a². Over
    // 10 000 steps of a <= 2e-4 that is at most 1e4 · 0.4 · 0.7 · 4e-8 = 1.1e-4 of the
    // temperature. The tolerance is 2e-4.
    let gas = air();
    let r = gas.specific_gas_constant_j_kg_k();
    let g = gas.adiabatic_index();
    let bottle = GasVolumeSpec { volume_m3: 0.01 };
    let orifice = OrificeSpec {
        area_m2: 1.0e-5,
        discharge: 0.8,
    };
    let mut state = GasVolumeState::at_pressure(&bottle, 1.0e7, 300.0, r).unwrap();
    let start_kg = state.mass_kg;
    let psi = libm::sqrt(g) * libm::pow(2.0 / (g + 1.0), (g + 1.0) / (2.0 * (g - 1.0)));
    let dt_s = 0.01 / (0.8 * 1.0e-5 * psi * libm::sqrt(r * 300.0)) / 5000.0;
    for _ in 0..10_000 {
        let pressure_pa = gas_pressure_pa(&bottle, &state, r).unwrap();
        let flow =
            orifice_flow_kg_s(&orifice, pressure_pa, state.temperature_k, 1.0e5, &gas).unwrap();
        let out = step_gas_volume(&bottle, &mut state, &[], flow, 0.0, &gas, dt_s).unwrap();
        assert!(!out.outflow_limited && !out.temperature_limited);
    }
    // Most of the gas has gone and what is left is cold.
    assert!(state.mass_kg < 0.3 * start_kg);
    assert!(state.temperature_k < 200.0);
    let isentrope_k = 300.0 * libm::pow(state.mass_kg / start_kg, g - 1.0);
    assert!(close(state.temperature_k, isentrope_k, 2e-4));
}

#[test]
fn two_volumes_joined_by_an_orifice_keep_their_mass_and_meet_in_pressure() {
    // 60 s: the flow starts choked (100/600 is below the critical ratio), goes
    // subcritical and dies away as the pressures meet. `joined_pair` checks at every
    // step that the mass and the energy of the pair are kept.
    //
    // No heat and no work cross the pair, so its energy
    // c_v (m_a T_a + m_b T_b) = (p_a V_a + p_b V_b) / (γ − 1) is kept, and the pressure
    // they meet at is
    //   p = (p_a V_a + p_b V_b) / (V_a + V_b)
    //     = (600 kPa · 0.02 m³ + 100 kPa · 0.05 m³) / 0.07 m³ = 17 000 J / 0.07 m³
    //     = 242 857.14 Pa
    // although the two end at different temperatures: the one that emptied is cold,
    // the one that filled is hot.
    //
    // Stepped explicitly the pressures do not meet exactly. Near the end the flow goes
    // as ṁ = K √Δp with K = C_d A √(2ρ), and a step moves the difference by c ṁ dt with
    // c = γ R T (1/V_a + 1/V_b), where ρ and T are those of the side the gas comes
    // from: K = 3.8e-5 kg/(s·√Pa) and c = 6.5e6 Pa/kg out of the cold side,
    // K = 3.1e-5 and c = 9.6e6 out of the hot one. The difference stops shrinking where
    // one step carries it to its own mirror image, at (c K dt / 2)²: 0.4 to 0.6 Pa.
    // The tolerance is 5 Pa, two parts in 1e5 of the pressure.
    let gas = air();
    let r = gas.specific_gas_constant_j_kg_k();
    assert!(1.0e5 / 6.0e5 < critical_pressure_ratio(&gas).unwrap());
    let (a, b) = joined_pair(12_000);
    let a_pa = gas_pressure_pa(&GasVolumeSpec { volume_m3: 0.02 }, &a, r).unwrap();
    let b_pa = gas_pressure_pa(&GasVolumeSpec { volume_m3: 0.05 }, &b, r).unwrap();
    let meeting_pa = 17_000.0 / 0.07;
    assert!((a_pa - b_pa).abs() < 5.0);
    assert!((a_pa - meeting_pa).abs() < 5.0);
    assert!((b_pa - meeting_pa).abs() < 5.0);
    assert!(a.temperature_k < 300.0);
    assert!(b.temperature_k > 300.0);
}

#[test]
fn a_small_leak_from_a_large_volume_gives_the_closed_form_decay_rate() {
    // An outflow ṁ at the temperature T of the gas takes the enthalpy c_p ṁ T, and the
    // energy of the gas is p V / (γ − 1), so
    //   dp/dt = −(γ − 1) c_p ṁ T / V = −γ R T ṁ / V
    // or, as a share of the pressure, −γ ṁ / m: the gas cools as it expands, so the
    // pressure falls γ times as fast as the mass. 30 m³ of air at 80 kPa and 295 K
    // that loses 11 g/s through a square centimetre falls by about 45 Pa/s. The rate
    // is linear in the flow, so one explicit step gives it to rounding.
    let gas = air();
    let r = gas.specific_gas_constant_j_kg_k();
    let g = gas.adiabatic_index();
    let spec = GasVolumeSpec { volume_m3: 30.0 };
    let hole = OrificeSpec {
        area_m2: 1.0e-4,
        discharge: 0.6,
    };
    // Outside at 30 kPa the hole is choked, at 70 kPa it is not.
    for outside_pa in [3.0e4, 7.0e4] {
        let mut state = GasVolumeState::at_pressure(&spec, 8.0e4, 295.0, r).unwrap();
        let start_kg = state.mass_kg;
        let start_pa = gas_pressure_pa(&spec, &state, r).unwrap();
        let leak = orifice_flow_kg_s(&hole, start_pa, 295.0, outside_pa, &gas).unwrap();
        assert!(leak > 0.005);
        assert!(leak < 0.02);
        step_gas_volume(&spec, &mut state, &[], leak, 0.0, &gas, 1.0).unwrap();
        let rate_pa_s = gas_pressure_pa(&spec, &state, r).unwrap() - start_pa;
        assert!(close(rate_pa_s, -g * r * 295.0 * leak / 30.0, 1e-9));
        assert!(close(rate_pa_s / start_pa, -g * leak / start_kg, 1e-9));
    }
}

/// Supply temperature of the regulator scenarios, K.
const SUPPLY_K: f64 = 300.0;
/// Step of the regulator scenarios, s.
const DT_S: f64 = 0.01;
/// Set at 200 kPa with a band of 10 kPa and a full flow of 0.2 kg/s.
///
/// Feeding half a cubic metre of air at 300 K in steps of 10 ms, the full flow moves
/// the pressure by dt · γ R T · ṁ / V = 0.01 · 1.4 · 287 · 300 · 0.2 / 0.5 = 480 Pa in
/// a step: the band is twenty times that, so the pair cannot chatter.
const REGULATOR: RegulatorSpec = RegulatorSpec {
    set_pa: 2.0e5,
    full_flow_kg_s: 0.2,
    band_pa: 1.0e4,
};

/// Half a cubic metre fed by `REGULATOR` from a steady supply and drawn on by a demand.
struct Fed {
    volume: GasVolumeSpec,
    state: GasVolumeState,
    gas: AmbientGas,
    supply_pa: f64,
    /// Flow the regulator passed in the last step, kg/s.
    flow_kg_s: f64,
    /// Greatest change of that flow from one step to the next, kg/s.
    greatest_jump_kg_s: f64,
}

impl Fed {
    fn new(start_pa: f64, supply_pa: f64) -> Self {
        let gas = air();
        let volume = GasVolumeSpec { volume_m3: 0.5 };
        let r = gas.specific_gas_constant_j_kg_k();
        let state = GasVolumeState::at_pressure(&volume, start_pa, SUPPLY_K, r).unwrap();
        let mut fed = Self {
            volume,
            state,
            gas,
            supply_pa,
            flow_kg_s: 0.0,
            greatest_jump_kg_s: 0.0,
        };
        fed.flow_kg_s = regulator_flow_kg_s(&REGULATOR, supply_pa, fed.pressure_pa()).unwrap();
        fed
    }

    fn pressure_pa(&self) -> f64 {
        let r = self.gas.specific_gas_constant_j_kg_k();
        gas_pressure_pa(&self.volume, &self.state, r).unwrap()
    }

    /// Steps `steps` times against `demand_kg_s`; returns the lowest and the highest
    /// pressure seen.
    fn run(&mut self, demand_kg_s: f64, steps: u32) -> (f64, f64) {
        let mut lowest_pa = f64::INFINITY;
        let mut highest_pa = 0.0_f64;
        for _ in 0..steps {
            let flow = regulator_flow_kg_s(&REGULATOR, self.supply_pa, self.pressure_pa()).unwrap();
            self.greatest_jump_kg_s = self.greatest_jump_kg_s.max((flow - self.flow_kg_s).abs());
            self.flow_kg_s = flow;
            let inflows = [(flow, SUPPLY_K)];
            let out = step_gas_volume(
                &self.volume,
                &mut self.state,
                &inflows,
                demand_kg_s,
                0.0,
                &self.gas,
                DT_S,
            )
            .unwrap();
            assert!(!out.outflow_limited && !out.temperature_limited);
            let pressure_pa = self.pressure_pa();
            lowest_pa = lowest_pa.min(pressure_pa);
            highest_pa = highest_pa.max(pressure_pa);
        }
        (lowest_pa, highest_pa)
    }
}

#[test]
fn a_regulator_holds_its_set_pressure_against_a_varying_demand() {
    // Against a steady demand the regulator settles where it passes the demand:
    //   p = p_set − band · ṁ_d / ṁ_full
    // 197.5 kPa at 0.05 kg/s, 192.5 kPa at 0.15 kg/s and 195 kPa at 0.1 kg/s: always
    // inside one band below the set pressure. Each demand is held for 60 s; the
    // pressure closes in within a second (its time constant is 0.2 s) and what is left
    // is the gas coming back to the supply temperature, which is why the tolerance is a
    // thousandth of the band and not rounding.
    let mut fed = Fed::new(REGULATOR.set_pa, 8.0e5);
    for demand_kg_s in [0.05, 0.15, 0.1] {
        let (lowest_pa, highest_pa) = fed.run(demand_kg_s, 6000);
        assert!(lowest_pa >= REGULATOR.set_pa - REGULATOR.band_pa);
        assert!(highest_pa <= REGULATOR.set_pa);
        let settled_pa =
            REGULATOR.set_pa - REGULATOR.band_pa * demand_kg_s / REGULATOR.full_flow_kg_s;
        assert!((fed.pressure_pa() - settled_pa).abs() < 1e-3 * REGULATOR.band_pa);
        assert!((fed.flow_kg_s - demand_kg_s).abs() < 1e-3 * REGULATOR.full_flow_kg_s);
    }
    // No chatter: the demand jumps by half the full flow at once, yet from one step to
    // the next the regulator never moves by more than a twentieth of its full flow.
    // (The largest move follows the jump of 0.1 kg/s: 240 Pa in a step, 2.4 % of the
    // band.)
    assert!(fed.greatest_jump_kg_s < 0.05 * REGULATOR.full_flow_kg_s);
}

#[test]
fn a_regulator_saturates_at_its_full_flow() {
    // A demand of 0.3 kg/s is more than the 0.2 kg/s the regulator can pass: the
    // pressure falls out of the band, the regulator stays wide open and the volume
    // loses the difference, 0.1 kg/s.
    let mut fed = Fed::new(REGULATOR.set_pa, 8.0e5);
    fed.run(0.3, 500);
    assert_eq!(fed.flow_kg_s, REGULATOR.full_flow_kg_s);
    let before_pa = fed.pressure_pa();
    let before_kg = fed.state.mass_kg;
    assert!(before_pa < REGULATOR.set_pa - REGULATOR.band_pa);

    let (lowest_pa, highest_pa) = fed.run(0.3, 100);
    assert_eq!(fed.flow_kg_s, REGULATOR.full_flow_kg_s);
    assert!(highest_pa < before_pa);
    assert_eq!(lowest_pa, fed.pressure_pa());
    // 100 steps of 10 ms at a net 0.1 kg/s out: 0.1 kg.
    assert!(close(before_kg - fed.state.mass_kg, 0.1, 1e-9));
}

#[test]
fn a_regulator_fills_to_its_set_pressure_and_passes_nothing_backwards() {
    // From 100 kPa with nothing drawn the volume fills to the set pressure and stops
    // there, from below and without overshoot.
    let mut fed = Fed::new(1.0e5, 8.0e5);
    let (lowest_pa, highest_pa) = fed.run(0.0, 4000);
    assert!(lowest_pa > 1.0e5);
    assert!(highest_pa <= REGULATOR.set_pa * (1.0 + 1e-12));
    assert!(close(fed.pressure_pa(), REGULATOR.set_pa, 1e-9));
    assert!((highest_pa - fed.pressure_pa()).abs() < 1e-6);
    assert!(fed.flow_kg_s < 1e-9);

    // A supply below the set pressure fills the volume to the supply pressure and no
    // further: the regulator is wide open and nothing flows.
    let mut weak = Fed::new(1.0e5, 1.5e5);
    let (_, highest_pa) = weak.run(0.0, 6000);
    assert!(highest_pa <= 1.5e5 * (1.0 + 1e-12));
    assert!(close(weak.pressure_pa(), 1.5e5, 1e-9));
    assert!(weak.flow_kg_s < 1e-9);
}

#[test]
fn the_same_input_twice_gives_the_same_bits() {
    let bits = |pair: (GasVolumeState, GasVolumeState)| {
        [
            pair.0.mass_kg.to_bits(),
            pair.0.temperature_k.to_bits(),
            pair.1.mass_kg.to_bits(),
            pair.1.temperature_k.to_bits(),
        ]
    };
    assert_eq!(bits(joined_pair(3000)), bits(joined_pair(3000)));

    let fed_bits = || {
        let mut fed = Fed::new(1.2e5, 8.0e5);
        fed.run(0.05, 500);
        fed.run(0.25, 500);
        [
            fed.state.mass_kg.to_bits(),
            fed.state.temperature_k.to_bits(),
            fed.flow_kg_s.to_bits(),
        ]
    };
    assert_eq!(fed_bits(), fed_bits());
}
