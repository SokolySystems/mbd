use super::{DT_S, INLET_K, nothing_given, running, small_core};
use crate::propulsion::{GasGeneratorState, GasGeneratorStepInput, step_gas_generator};

/// An amount of fuel that is physically nothing, kg or kg/s.
const NOTHING: f64 = 1.0e-12;

/// The small core with a flame and a full manifold at `speed_rad_s`, nothing pooled.
fn lit_at(speed_rad_s: f64) -> GasGeneratorState {
    GasGeneratorState {
        speed_rad_s,
        lit: true,
        manifold_kg: small_core().manifold_kg,
        ..GasGeneratorState::at_rest(INLET_K)
    }
}

#[test]
fn a_flame_on_dribbled_fuel_does_not_hang_on_a_trace_in_the_pool() {
    let spec = small_core();
    // A lit rotor held at 147 rad/s, 0.049 of full speed and so too slow to spray, in
    // ram air of 0.3 of the idle flow, given 0.01 kg/s with no spark. Gas and probe
    // start at 700 K. Ten seconds in steps of 1/60 s.
    let input = GasGeneratorStepInput {
        fuel_kg_s: 0.01,
        ram_fraction: 0.3,
        ..nothing_given()
    };
    let run = |pooled_kg: f64| {
        let mut state = GasGeneratorState {
            pooled_kg,
            gas_k: 700.0,
            probe_k: 700.0,
            ..lit_at(147.0)
        };
        let first = step_gas_generator(&spec, &mut state, &input, 1.0 / 60.0).unwrap();
        let mut last = first;
        for _ in 1..600 {
            state.speed_rad_s = 147.0;
            last = step_gas_generator(&spec, &mut state, &input, 1.0 / 60.0).unwrap();
        }
        (first, last, state)
    };
    let (dry_first, dry_last, dry) = run(0.0);
    let (trace_first, trace_last, trace) = run(NOTHING);

    // What dribbles into a lit combustor joins a pool that burns, so the flame lives,
    // with a trace pooled beforehand or without.
    assert!(
        dry_first.lit && trace_first.lit && dry_last.lit && trace_last.lit,
        "nothing pooled: lit {} in the first step, lit {} after 600 with {} kg pooled \
         and gas {} K; a trace pooled: lit {} in the first step, lit {} after 600 \
         burning {} kg/s with gas {} K",
        dry_first.lit,
        dry_last.lit,
        dry.pooled_kg,
        dry_last.gas_k,
        trace_first.lit,
        trace_last.lit,
        trace_last.burnt_fuel_kg_s,
        trace_last.gas_k
    );
    // The first step burns the trace, and from then on the two are one: the same pool
    // and the same burn to the bit, and a probe that remembers the trace by nothing.
    assert_eq!(dry.pooled_kg.to_bits(), trace.pooled_kg.to_bits());
    assert_eq!(
        dry_last.burnt_fuel_kg_s.to_bits(),
        trace_last.burnt_fuel_kg_s.to_bits()
    );
    assert!((dry.probe_k - trace.probe_k).abs() < 1e-6);

    // The pool fills until it burns what dribbles in. With its 2 s, the 600th step
    // burns 0.01 kg/s less the e^(-599 / 120) of it the pool is still short of, in air
    // of 0.098 + 0.3 of the idle flow.
    let burnt_kg_s = 0.01 * (1.0 - libm::exp(-599.0 / 120.0));
    assert!((dry_last.burnt_fuel_kg_s - burnt_kg_s).abs() < 1e-11);
    let gas_k = INLET_K + 400.0 * (burnt_kg_s / 0.03) / 0.398;
    assert!((dry_last.gas_k - gas_k).abs() < 1e-6);
}

#[test]
fn a_lit_rotor_slowing_through_the_spray_speed_keeps_its_flame() {
    let spec = small_core();
    // 0.06 of full speed holds on 0.0128 kg/s. On 0.01 kg/s, in ram air of 0.3 of the
    // idle flow, the rotor slows towards the spray speed of 0.05.
    let input = GasGeneratorStepInput {
        fuel_kg_s: 0.01,
        ram_fraction: 0.3,
        ..nothing_given()
    };
    let mut state = lit_at(180.0);
    // Down to the spray speed all the fuel sprays and burns: nothing pools.
    while state.speed_rad_s / spec.full_speed_rad_s >= spec.spray_speed {
        let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
        assert!(report.lit);
        assert!(!report.fuel_pooled);
    }
    assert_eq!(state.pooled_kg, 0.0);

    // From here the fuel dribbles. One copy goes on as it is, one with a trace pooled.
    let mut dry = state;
    let mut trace = GasGeneratorState {
        pooled_kg: NOTHING,
        ..state
    };
    let mut dry_report = step_gas_generator(&spec, &mut dry, &input, DT_S).unwrap();
    let mut trace_report = step_gas_generator(&spec, &mut trace, &input, DT_S).unwrap();
    assert!(
        dry_report.lit && trace_report.lit,
        "first step below the spray speed: nothing pooled lit {}, a trace pooled lit {}",
        dry_report.lit,
        trace_report.lit
    );
    for _ in 1..6_000 {
        dry_report = step_gas_generator(&spec, &mut dry, &input, DT_S).unwrap();
        trace_report = step_gas_generator(&spec, &mut trace, &input, DT_S).unwrap();
        assert!(dry_report.lit && trace_report.lit);
        assert!(dry_report.fuel_pooled && trace_report.fuel_pooled);
    }

    // A minute on, thirty of the pool's 2 s, each pool burns the 0.01 kg/s that dribbles
    // in, and the trace has left nothing to tell the two apart.
    assert!((dry_report.burnt_fuel_kg_s - 0.01).abs() < 1e-12);
    assert_eq!(dry.pooled_kg.to_bits(), trace.pooled_kg.to_bits());
    assert_eq!(
        dry_report.burnt_fuel_kg_s.to_bits(),
        trace_report.burnt_fuel_kg_s.to_bits()
    );
    assert!((dry.speed_rad_s - trace.speed_rad_s).abs() < 1e-6);
    assert!(dry.speed_rad_s / spec.full_speed_rad_s < spec.spray_speed);
    assert!(dry.speed_rad_s > 0.0);
}

#[test]
fn a_trace_of_fuel_neither_lights_a_flame_nor_keeps_one() {
    let spec = small_core();
    // At 0.35 of full speed with no flame, 0.01 kg pooled, the spark on, and a spray
    // that is physically nothing.
    let wisp = GasGeneratorStepInput {
        fuel_kg_s: NOTHING,
        spark: true,
        ..nothing_given()
    };
    let mut state = GasGeneratorState {
        lit: false,
        ..running(0.01)
    };
    let report = step_gas_generator(&spec, &mut state, &wisp, DT_S).unwrap();
    // Nothing lights. The pool does not burn: it drains with its 20 s, and what came
    // out of the nozzles lies in it.
    assert!(
        !report.lit,
        "lit by {NOTHING} kg/s of spray, burning {} kg/s of the pool",
        report.burnt_fuel_kg_s
    );
    assert_eq!(report.burnt_fuel_kg_s, 0.0);
    assert_eq!(report.gas_k, INLET_K);
    assert!(!report.fuel_pooled);
    let left_kg = 0.01 * libm::exp(-DT_S / 20.0) + NOTHING * DT_S;
    assert!((state.pooled_kg - left_kg).abs() < 1e-15);

    // Nor does such a spray keep a flame that has nothing else.
    let mut state = running(0.0);
    let report = step_gas_generator(&spec, &mut state, &wisp, DT_S).unwrap();
    assert!(!report.lit, "a flame kept by {NOTHING} kg/s of spray");
    assert!(!state.lit);

    // Nor does such a pool: the flame is out, and the trace has drained with the step.
    let mut state = running(NOTHING);
    let report = step_gas_generator(&spec, &mut state, &nothing_given(), DT_S).unwrap();
    assert!(!report.lit, "a flame kept by {NOTHING} kg pooled");
    assert_eq!(report.burnt_fuel_kg_s, 0.0);
    assert_eq!(state.pooled_kg, 0.0);

    // A pool counts as empty below 0.03 kg/s * 1e-6 s = 3e-8 kg however fast it burns.
    // A third of that, in a core whose pools burn with 0.1 s, would give 1e-7 kg/s,
    // and keeps no flame either.
    let mut quick = spec;
    quick.pool_burn_s = 0.1;
    let mut state = running(1.0e-8);
    let report = step_gas_generator(&quick, &mut state, &nothing_given(), DT_S).unwrap();
    assert!(!report.lit, "a flame kept by 1e-8 kg pooled");
    assert_eq!(state.pooled_kg, 0.0);

    // The least flow the stand-in control lights on, 0.008 kg/s, does light.
    let mut state = GasGeneratorState {
        lit: false,
        ..running(0.0)
    };
    let light = GasGeneratorStepInput {
        fuel_kg_s: 0.008,
        spark: true,
        ..nothing_given()
    };
    let report = step_gas_generator(&spec, &mut state, &light, DT_S).unwrap();
    assert!(report.lit);
    assert_eq!(report.burnt_fuel_kg_s, 0.008);
}

#[test]
fn a_trace_of_air_holds_no_flame() {
    let spec = small_core();
    // A flame on 0.01 kg pooled in a rotor at rest, with ram air that is physically
    // nothing: it could burn 1.2e-13 kg/s.
    let mut state = GasGeneratorState {
        lit: true,
        pooled_kg: 0.01,
        ..GasGeneratorState::at_rest(INLET_K)
    };
    let input = GasGeneratorStepInput {
        ram_fraction: NOTHING,
        ..nothing_given()
    };
    let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    // The flame is out, the gas is at the inlet and the pool drains with its 20 s.
    assert!(
        !report.lit,
        "lit in {NOTHING} of the idle air, gas at {} K",
        report.gas_k
    );
    assert_eq!(report.burnt_fuel_kg_s, 0.0);
    assert_eq!(report.gas_k, INLET_K);
    assert!((state.pooled_kg - 0.01 * libm::exp(-DT_S / 20.0)).abs() < 1e-15);
}

#[test]
fn a_trace_joining_the_pool_is_not_reported_as_pooling() {
    let spec = small_core();
    // At 0.35 of full speed the air burns 0.084 kg/s. A spray that is more by nothing
    // leaves 1e-14 kg in the pool in a step: the fuel is kept, and no pooling reported.
    let mut state = running(0.0);
    let input = GasGeneratorStepInput {
        fuel_kg_s: 0.084 + NOTHING,
        ..nothing_given()
    };
    let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    assert!(report.lit);
    assert!(
        !report.fuel_pooled,
        "pooling reported for {} kg",
        state.pooled_kg
    );
    assert!(state.pooled_kg > 0.0);
    assert!(state.pooled_kg < 2.0 * NOTHING * DT_S);

    // A real excess is reported: of 0.1 kg/s, 0.016 kg/s.
    let mut state = running(0.0);
    let input = GasGeneratorStepInput {
        fuel_kg_s: 0.1,
        ..nothing_given()
    };
    let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    assert!(report.fuel_pooled);
}

#[test]
fn a_flame_on_a_pool_alone_ends_and_so_does_the_pool() {
    let spec = small_core();
    // A flame on 0.01 kg pooled in a rotor at rest, in ram air of a tenth of the idle
    // flow and with no fuel given. The pool burns away with its 2 s.
    let mut state = GasGeneratorState {
        lit: true,
        pooled_kg: 0.01,
        ..GasGeneratorState::at_rest(INLET_K)
    };
    let input = GasGeneratorStepInput {
        ram_fraction: 0.1,
        ..nothing_given()
    };
    let mut after = |steps: u32| {
        let mut report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
        for _ in 1..steps {
            report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
        }
        (report.lit, state.pooled_kg)
    };

    // After 20 s, e^-10 of the pool is left and feeds the flame.
    let (lit, pooled_kg) = after(2_000);
    assert!(lit);
    assert!((pooled_kg - 0.01 * libm::exp(-10.0)).abs() < 1e-15);
    // Ten seconds on, what is left would feed it less than a trace: the flame is out.
    let (lit, pooled_kg) = after(1_000);
    assert!(!lit);
    assert!(pooled_kg < 1e-7);
    // And the rest drains to nothing in a finite time.
    let (lit, pooled_kg) = after(3_000);
    assert!(!lit);
    assert_eq!(pooled_kg, 0.0);
}
