use mbd_airdata::PiecewiseLinear;

use crate::propulsion::{
    GasGeneratorSpec, GasGeneratorState, GasGeneratorStepInput, GasGeneratorStepOutput,
    MAX_GAS_RISE_K, step_gas_generator,
};

mod beyond_tables;
mod hung_start;
mod refusal;
mod trace;

/// Step of every run, s.
const DT_S: f64 = 0.01;
/// Air at the inlet, K.
const INLET_K: f64 = 288.0;
/// Probe temperature above which the stand-in control would call a start hot, K.
const START_LIMIT_K: f64 = 950.0;

fn table(points: &[(f64, f64)]) -> PiecewiseLinear {
    PiecewiseLinear::new("table", points).unwrap()
}

/// A small core in round figures: 3000 rad/s at full speed, idle at half of that on
/// 0.03 kg/s of fuel with the gas 400 K above the inlet, air in step with the speed,
/// and idle air that could burn four times the idle fuel.
fn small_core() -> GasGeneratorSpec {
    GasGeneratorSpec {
        inertia_kg_m2: 0.1,
        full_speed_rad_s: 3000.0,
        drag_nm: table(&[(0.0, 1.0), (0.25, 5.0), (0.5, 15.0), (1.0, 50.0)]),
        sustain_fuel_kg_s: table(&[
            (0.0, 0.008),
            (0.1, 0.016),
            (0.2, 0.02),
            (0.5, 0.03),
            (1.0, 0.12),
        ]),
        air_fraction: table(&[(0.0, 0.0), (0.5, 1.0), (1.0, 2.5)]),
        idle_rise_k: 400.0,
        idle_fuel_kg_s: 0.03,
        idle_burn_limit_kg_s: 0.12,
        spray_speed: 0.05,
        manifold_kg: 0.005,
        pool_burn_s: 2.0,
        pool_drain_s: 20.0,
        probe_lag_s: 2.0,
    }
}

/// No torque, no fuel and no spark, in still air.
fn nothing_given() -> GasGeneratorStepInput {
    GasGeneratorStepInput {
        shaft_torque_nm: 0.0,
        fuel_kg_s: 0.0,
        spark: false,
        inlet_k: INLET_K,
        ram_fraction: 0.0,
    }
}

/// The small core running lit at 1050 rad/s, 0.35 of full speed, with `pooled_kg` pooled.
fn running(pooled_kg: f64) -> GasGeneratorState {
    GasGeneratorState {
        speed_rad_s: 1050.0,
        lit: true,
        manifold_kg: small_core().manifold_kg,
        pooled_kg,
        ..GasGeneratorState::at_rest(INLET_K)
    }
}

/// The engine control, which is not this crate's: a starter of constant torque that
/// lets go for good at a speed fraction, fuel from a speed fraction on, a spark or none.
struct Control {
    starter_torque_nm: f64,
    cut_out_speed: f64,
    fuel_from_speed: f64,
    spark: bool,
}

/// The control of a normal start.
const NORMAL: Control = Control {
    starter_torque_nm: 8.0,
    cut_out_speed: 0.4,
    fuel_from_speed: 0.1,
    spark: true,
};

/// The same with fuel from rest on, before the rotor is fast enough to spray it.
const EARLY: Control = Control {
    fuel_from_speed: 0.0,
    ..NORMAL
};

/// Fuel the control meters at a speed fraction, kg/s: a least flow to light on, then
/// in step with the speed, up to the idle flow.
fn metered_fuel_kg_s(speed_fraction: f64) -> f64 {
    (0.096 * speed_fraction).clamp(0.008, 0.03)
}

/// A core under a control, and what the tests ask of the run so far.
struct Run {
    spec: GasGeneratorSpec,
    control: Control,
    state: GasGeneratorState,
    starter_engaged: bool,
    fuel_on: bool,
    fuel_cut: bool,
    peak_probe_k: f64,
    ever_lit: bool,
    ever_pooled: bool,
    fuel_given_kg: f64,
    fuel_burnt_kg: f64,
}

impl Run {
    fn new(control: Control) -> Self {
        Self {
            spec: small_core(),
            control,
            state: GasGeneratorState::at_rest(INLET_K),
            starter_engaged: true,
            fuel_on: false,
            fuel_cut: false,
            peak_probe_k: INLET_K,
            ever_lit: false,
            ever_pooled: false,
            fuel_given_kg: 0.0,
            fuel_burnt_kg: 0.0,
        }
    }

    fn step(&mut self) -> GasGeneratorStepOutput {
        let speed_fraction = self.state.speed_rad_s / self.spec.full_speed_rad_s;
        if speed_fraction >= self.control.cut_out_speed {
            self.starter_engaged = false;
        }
        if speed_fraction >= self.control.fuel_from_speed {
            self.fuel_on = true;
        }
        let mut input = nothing_given();
        input.spark = self.control.spark;
        if self.starter_engaged {
            input.shaft_torque_nm = self.control.starter_torque_nm;
        }
        if self.fuel_on && !self.fuel_cut {
            input.fuel_kg_s = metered_fuel_kg_s(speed_fraction);
        }
        let report = step_gas_generator(&self.spec, &mut self.state, &input, DT_S).unwrap();
        self.peak_probe_k = self.peak_probe_k.max(report.probe_k);
        self.ever_lit |= report.lit;
        self.ever_pooled |= report.fuel_pooled;
        self.fuel_given_kg += input.fuel_kg_s * DT_S;
        self.fuel_burnt_kg += report.burnt_fuel_kg_s * DT_S;
        report
    }

    /// Takes `steps` steps, at least one, and returns the report of the last.
    fn advance(&mut self, steps: u32) -> GasGeneratorStepOutput {
        let mut report = self.step();
        for _ in 1..steps {
            report = self.step();
        }
        report
    }
}

/// Every figure of a state as its bits.
fn state_bits(state: &GasGeneratorState) -> (bool, [u64; 6]) {
    let figures = [
        state.speed_rad_s,
        state.manifold_kg,
        state.pooled_kg,
        state.nozzle_burn_kg_s,
        state.gas_k,
        state.probe_k,
    ];
    (state.lit, figures.map(f64::to_bits))
}

#[test]
fn normal_start_sustains_itself_under_the_temperature_limit() {
    let mut run = Run::new(NORMAL);
    let report = run.advance(12_000);

    // The starter let go at 0.4 of full speed and nothing has helped since. The idle
    // flow of 0.03 kg/s is the sustaining fuel at 0.5 of full speed, where the rotor
    // settles with the air at the idle flow and the gas 400 K above the inlet: 688 K.
    assert!(!run.starter_engaged);
    assert!(report.lit);
    let speed_fraction = run.state.speed_rad_s / run.spec.full_speed_rad_s;
    assert!((speed_fraction - 0.5).abs() < 0.002);
    assert!((report.gas_k - 688.0).abs() < 1.0);

    // On the way up the control gives 0.096 kg/s per unit of speed fraction and the air
    // is twice the speed fraction, so the gas stands 400 * (0.096 / 0.03) / 2 = 640 K
    // above the inlet, 928 K, and the lagging probe comes near that from below.
    assert!(run.peak_probe_k > 900.0);
    assert!(run.peak_probe_k < 928.0);
    assert!(run.peak_probe_k < START_LIMIT_K);

    // Fuel given at a speed that sprays, with a spark, never pools: all of it is in
    // the manifold or was burnt.
    assert!(!run.ever_pooled);
    assert_eq!(run.state.manifold_kg, run.spec.manifold_kg);
    let accounted_kg = run.spec.manifold_kg + run.fuel_burnt_kg;
    assert!((run.fuel_given_kg - accounted_kg).abs() < 1e-9 * run.fuel_given_kg);
}

#[test]
fn without_torque_nothing_turns() {
    let mut run = Run::new(Control {
        starter_torque_nm: 0.0,
        ..NORMAL
    });
    let report = run.advance(1_000);
    assert_eq!(run.state, GasGeneratorState::at_rest(INLET_K));
    assert_eq!(report.drag_torque_nm, 1.0);
    assert_eq!(report.acceleration_rad_s2, 0.0);
    assert!(!run.ever_lit);
    assert!(!run.ever_pooled);

    // A load on the shaft of a rotor at rest does not turn it backwards.
    let spec = small_core();
    let mut state = GasGeneratorState::at_rest(INLET_K);
    let mut load = nothing_given();
    load.shaft_torque_nm = -5.0;
    let report = step_gas_generator(&spec, &mut state, &load, DT_S).unwrap();
    assert_eq!(state, GasGeneratorState::at_rest(INLET_K));
    assert_eq!(report.acceleration_rad_s2, 0.0);
}

#[test]
fn without_fuel_the_rotor_settles_where_starter_torque_meets_drag() {
    let mut run = Run::new(Control {
        fuel_from_speed: f64::INFINITY,
        ..NORMAL
    });
    let report = run.advance(20_000);

    // The drag is 5 N·m at 0.25 and 15 N·m at 0.5 of full speed, so it meets the
    // starter's 8 N·m at 0.25 + 0.25 * (8 - 5) / (15 - 5) = 0.325 of 3000 rad/s.
    assert!((run.state.speed_rad_s - 975.0).abs() < 1e-6);
    assert!((report.drag_torque_nm - 8.0).abs() < 1e-8);
    assert!(report.acceleration_rad_s2.abs() < 1e-7);
    assert!(run.starter_engaged);
    assert!(!run.ever_lit);
    assert_eq!(report.burnt_fuel_kg_s, 0.0);
    assert_eq!(run.peak_probe_k, INLET_K);
}

#[test]
fn without_a_spark_the_fuel_pools_and_then_drains() {
    let mut run = Run::new(Control {
        spark: false,
        ..NORMAL
    });
    let report = run.advance(6_000);
    assert!(!run.ever_lit);
    assert!(report.fuel_pooled);
    assert_eq!(report.burnt_fuel_kg_s, 0.0);
    assert_eq!(report.gas_k, INLET_K);
    assert_eq!(run.peak_probe_k, INLET_K);
    assert_eq!(run.state.manifold_kg, run.spec.manifold_kg);
    let pooled_kg = run.state.pooled_kg;
    assert!(pooled_kg > 0.1);

    // With the fuel off the pool drains with its 20 s: after 40 s, e^-2 of it is left.
    run.fuel_cut = true;
    let report = run.advance(4_000);
    assert!(!report.fuel_pooled);
    let left_kg = pooled_kg * libm::exp(-2.0);
    assert!((run.state.pooled_kg - left_kg).abs() < 1e-9 * left_kg);

    // It ends in a finite time: 400 s later not a trace is left.
    run.advance(40_000);
    assert_eq!(run.state.pooled_kg, 0.0);
    assert!(!run.ever_lit);
}

#[test]
fn fuel_before_the_spray_speed_makes_a_hotter_start() {
    let mut normal = Run::new(NORMAL);
    normal.advance(12_000);

    let mut early = Run::new(EARLY);
    // The fuel given to the rotor at rest first fills the manifold: nothing pools yet.
    let first = early.advance(1);
    assert!(!first.fuel_pooled);
    assert!(early.state.manifold_kg > 0.0);
    assert_eq!(early.state.pooled_kg, 0.0);

    // Of the 8 g given in the first second, 5 g filled the manifold and 3 g came out
    // of the nozzles of a rotor too slow to spray them: they are in the pool, less the
    // little that drained since, and nothing is lit.
    let dribbling = early.advance(99);
    assert!(dribbling.fuel_pooled);
    assert!(!dribbling.lit);
    assert_eq!(early.state.manifold_kg, early.spec.manifold_kg);
    assert!(early.state.pooled_kg < 0.003);
    assert!(early.state.pooled_kg > 0.0029);

    // When the flame comes it burns the pool on top of the metered fuel.
    let last = early.advance(11_900);
    assert!(last.lit);
    assert_eq!(early.state.pooled_kg, 0.0);
    assert!(early.peak_probe_k > normal.peak_probe_k + 50.0);
    assert!(early.peak_probe_k > START_LIMIT_K);
    assert!(normal.peak_probe_k < START_LIMIT_K);
}

#[test]
fn cutting_the_fuel_puts_the_flame_out_and_the_rotor_runs_down() {
    let mut run = Run::new(NORMAL);
    assert!(run.advance(12_000).lit);

    // No fuel reaches the flame and none is pooled: it is out in the same step, and
    // with no starter the drag alone slows the rotor.
    run.fuel_cut = true;
    let report = run.advance(1);
    assert!(!report.lit);
    assert!(!run.state.lit);
    assert_eq!(report.burnt_fuel_kg_s, 0.0);
    assert_eq!(report.turbine_torque_nm, 0.0);
    assert_eq!(report.gas_k, INLET_K);
    assert_eq!(
        report.acceleration_rad_s2,
        -report.drag_torque_nm / run.spec.inertia_kg_m2
    );

    // From idle the drag stops this rotor in under 40 s; the probe cools to the inlet.
    let report = run.advance(6_000);
    assert_eq!(run.state.speed_rad_s, 0.0);
    assert_eq!(report.acceleration_rad_s2, 0.0);
    assert!((run.state.probe_k - INLET_K).abs() < 1e-6);
}

#[test]
fn sustaining_fuel_holds_a_speed() {
    let spec = small_core();
    // At 1050 rad/s, 0.35 of full speed: drag 5 + 10 * (0.10 / 0.25) = 9 N·m,
    // sustaining fuel 0.02 + 0.01 * (0.15 / 0.30) = 0.025 kg/s, air 0.35 / 0.5 = 0.7.
    let mut state = running(0.0);
    let fuel_kg_s = spec.sustain_fuel_kg_s.eval(1050.0 / 3000.0);
    assert!((fuel_kg_s - 0.025).abs() < 1e-12 * 0.025);
    let mut input = nothing_given();
    input.fuel_kg_s = fuel_kg_s;
    let mut report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    for _ in 1..1_000 {
        report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    }
    assert!(state.lit);
    assert_eq!(state.speed_rad_s, 1050.0);
    assert_eq!(report.acceleration_rad_s2, 0.0);
    assert_eq!(report.turbine_torque_nm, report.drag_torque_nm);
    assert!((report.drag_torque_nm - 9.0).abs() < 1e-11);
    assert_eq!(report.burnt_fuel_kg_s, fuel_kg_s);

    // Gas: 400 K * (0.025 / 0.03) / 0.7 above the inlet. The probe, 10 s or five lags
    // on, is short of it by e^-5 of the step it was given.
    let gas_k = INLET_K + 400.0 * (0.025 / 0.03) / 0.7;
    assert!((report.gas_k - gas_k).abs() < 1e-9);
    let probe_k = gas_k - (gas_k - INLET_K) * libm::exp(-5.0);
    assert!((state.probe_k - probe_k).abs() < 1e-8);

    // Twice the sustaining fuel: the turbine gives twice the drag, and the 9 N·m left
    // over turn 0.1 kg·m² at 90 rad/s².
    input.fuel_kg_s = 2.0 * fuel_kg_s;
    let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    assert!((report.acceleration_rad_s2 - 90.0).abs() < 1e-9);
}

#[test]
fn ram_air_cools_the_gas() {
    let spec = small_core();
    // Ram air of 0.3 of the idle flow on the 0.7 the rotor draws makes it the idle
    // flow: the gas stands 400 K * (0.025 / 0.03) above the inlet.
    let rammed = GasGeneratorStepInput {
        fuel_kg_s: 0.025,
        ram_fraction: 0.3,
        ..nothing_given()
    };
    let mut state = running(0.0);
    let report = step_gas_generator(&spec, &mut state, &rammed, DT_S).unwrap();
    assert!((report.gas_k - (INLET_K + 400.0 * (0.025 / 0.03))).abs() < 1e-9);

    // A probe with no lag reads the gas at once.
    let mut quick = spec;
    quick.probe_lag_s = 0.0;
    let mut state = running(0.0);
    let report = step_gas_generator(&quick, &mut state, &rammed, DT_S).unwrap();
    assert!((report.probe_k - report.gas_k).abs() < 1e-9);
}

#[test]
fn a_flame_burns_no_more_than_its_air_allows() {
    let spec = small_core();
    let mut input = nothing_given();
    input.fuel_kg_s = 0.025;

    // At 0.35 of full speed the air is 0.7 of the idle flow and burns 0.12 * 0.7 =
    // 0.084 kg/s. A pool of 1 kg would give 0.5 kg/s by its 2 s alone; it gives the
    // 0.059 kg/s the spray leaves of the limit, and the rest stays pooled.
    let mut state = running(1.0);
    let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    assert!((report.burnt_fuel_kg_s - 0.084).abs() < 1e-12 * 0.084);
    assert!(!report.fuel_pooled);
    assert!((state.pooled_kg - (1.0 - 0.059 * DT_S)).abs() < 1e-12);
    // At the limit the gas stands 400 K * 0.12 / 0.03 = 1600 K above the inlet whatever
    // the air, and the turbine gives the 9 N·m of drag times 0.084 / 0.025.
    assert!((report.gas_k - (INLET_K + 1600.0)).abs() < 1e-9);
    assert!((report.turbine_torque_nm - 30.24).abs() < 1e-9);

    // In a spec whose limit would let the gas stand 400 K * 0.3 / 0.03 = 4000 K above
    // the inlet, the last guard acts instead.
    let mut generous = spec;
    generous.idle_burn_limit_kg_s = 0.3;
    let mut state = running(1.0);
    let report = step_gas_generator(&generous, &mut state, &input, DT_S).unwrap();
    assert!((report.burnt_fuel_kg_s - 0.21).abs() < 1e-12 * 0.21);
    assert_eq!(report.gas_k, INLET_K + MAX_GAS_RISE_K);

    // Spray beyond the limit joins the pool: of 0.1 kg/s, 0.016 kg/s.
    input.fuel_kg_s = 0.1;
    let mut state = running(0.0);
    let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    assert!((report.burnt_fuel_kg_s - 0.084).abs() < 1e-12 * 0.084);
    assert!(report.fuel_pooled);
    assert!((state.pooled_kg - 0.016 * DT_S).abs() < 1e-15);
}

#[test]
fn without_air_nothing_burns() {
    let spec = small_core();
    let lit_pool = GasGeneratorState {
        lit: true,
        pooled_kg: 0.01,
        ..GasGeneratorState::at_rest(INLET_K)
    };
    // A flame on pooled fuel in a rotor at rest has no air: it goes out, and the pool
    // drains with its 20 s.
    let mut state = lit_pool;
    let report = step_gas_generator(&spec, &mut state, &nothing_given(), DT_S).unwrap();
    assert!(!report.lit);
    assert_eq!(report.burnt_fuel_kg_s, 0.0);
    assert_eq!(report.turbine_torque_nm, 0.0);
    assert_eq!(report.gas_k, INLET_K);
    assert!((state.pooled_kg - 0.01 * libm::exp(-DT_S / 20.0)).abs() < 1e-15);

    // Ram air of a tenth of the idle flow burns 0.012 kg/s, more than this pool gives
    // by its 2 s, so the flame lives on it and takes what it gives.
    let mut input = nothing_given();
    input.ram_fraction = 0.1;
    let mut state = lit_pool;
    let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    assert!(report.lit);
    let burnt_kg_s = 0.01 * (1.0 - libm::exp(-DT_S / 2.0)) / DT_S;
    assert!((report.burnt_fuel_kg_s - burnt_kg_s).abs() < 1e-12 * burnt_kg_s);
    assert!((report.burnt_fuel_kg_s * DT_S - (0.01 - state.pooled_kg)).abs() < 1e-15);
    assert!((report.gas_k - (INLET_K + 400.0 * (burnt_kg_s / 0.03) / 0.1)).abs() < 1e-9);

    // Nor does a spark light spray where there is no air: in a core that sprays from
    // rest, the fuel past a full manifold joins the pool.
    let mut sprays_at_rest = spec;
    sprays_at_rest.spray_speed = 0.0;
    let mut state = GasGeneratorState::at_rest(INLET_K);
    state.manifold_kg = spec.manifold_kg;
    let mut input = nothing_given();
    input.fuel_kg_s = 0.01;
    input.spark = true;
    let report = step_gas_generator(&sprays_at_rest, &mut state, &input, DT_S).unwrap();
    assert!(!report.lit);
    assert!(report.fuel_pooled);
    assert!((state.pooled_kg - 0.01 * DT_S).abs() < 1e-15);
}

#[test]
fn the_same_inputs_twice_give_the_same_bits() {
    let (mut first, mut second) = (Run::new(EARLY), Run::new(EARLY));
    let (a, b) = (first.advance(6_000), second.advance(6_000));
    assert_eq!(a, b);
    assert_eq!(state_bits(&first.state), state_bits(&second.state));
    assert_eq!(first.peak_probe_k.to_bits(), second.peak_probe_k.to_bits());
}
