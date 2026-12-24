use mbd_airdata::PiecewiseLinear;

use super::{DT_S, INLET_K, nothing_given, small_core, state_bits, table};
use crate::error::SystemsError;
use crate::propulsion::{
    GasGeneratorSpec, GasGeneratorState, GasGeneratorStepInput, step_gas_generator,
};

/// The field a step is refused for; the refusal must leave the state as it was.
fn refused(
    spec: &GasGeneratorSpec,
    state: &GasGeneratorState,
    input: &GasGeneratorStepInput,
    dt_s: f64,
) -> &'static str {
    let mut scratch = *state;
    let field = match step_gas_generator(spec, &mut scratch, input, dt_s) {
        Err(SystemsError::InvalidParameter { field, .. }) => field,
        other => panic!("expected a refusal, got {other:?}"),
    };
    assert_eq!(state_bits(&scratch), state_bits(state));
    field
}

/// Expects a step to be refused for the field `gas_generator.<field>` once `spoil` has
/// been at a good spec, a core at rest and a harmless input.
fn refuses(
    field: &str,
    spoil: impl Fn(&mut GasGeneratorSpec, &mut GasGeneratorState, &mut GasGeneratorStepInput),
) {
    let mut spec = small_core();
    let mut state = GasGeneratorState::at_rest(INLET_K);
    let mut input = nothing_given();
    spoil(&mut spec, &mut state, &mut input);
    let refused_for = refused(&spec, &state, &input, DT_S);
    assert_eq!(refused_for.strip_prefix("gas_generator."), Some(field));
}

#[test]
fn a_bad_step_or_input_is_refused() {
    let spec = small_core();
    let state = GasGeneratorState::at_rest(INLET_K);
    for dt_s in [0.0, -0.01, f64::NAN, f64::INFINITY] {
        let field = refused(&spec, &state, &nothing_given(), dt_s);
        assert_eq!(field, "gas_generator.dt_s");
    }
    refuses("shaft_torque_nm", |_, _, i| i.shaft_torque_nm = f64::NAN);
    refuses("fuel_kg_s", |_, _, i| i.fuel_kg_s = -0.001);
    refuses("fuel_kg_s", |_, _, i| i.fuel_kg_s = f64::INFINITY);
    refuses("inlet_k", |_, _, i| i.inlet_k = 0.0);
    refuses("inlet_k", |_, _, i| i.inlet_k = f64::NAN);
    refuses("ram_fraction", |_, _, i| i.ram_fraction = -0.1);
    // A torque that is finite, but more than the rotor can take in a step and stay
    // finite, is refused as well.
    let mut input = nothing_given();
    input.shaft_torque_nm = f64::MAX;
    let field = refused(&spec, &state, &input, DT_S);
    assert_eq!(field, "gas_generator.acceleration_rad_s2");
}

#[test]
fn a_bad_state_is_refused() {
    refuses("speed_rad_s", |_, s, _| s.speed_rad_s = -1.0);
    refuses("speed_rad_s", |_, s, _| s.speed_rad_s = f64::INFINITY);
    refuses("manifold_kg", |_, s, _| s.manifold_kg = -0.001);
    refuses("pooled_kg", |_, s, _| s.pooled_kg = f64::NAN);
    refuses("nozzle_burn_kg_s", |_, s, _| s.nozzle_burn_kg_s = -0.001);
    refuses("gas_k", |_, s, _| s.gas_k = f64::INFINITY);
    refuses("probe_k", |_, s, _| s.probe_k = f64::NAN);
}

#[test]
fn a_bad_spec_is_refused() {
    assert!(small_core().validate().is_ok());
    // A table is refused where it is built when its points are unsorted or not finite.
    assert!(PiecewiseLinear::new("drag_nm", &[(0.5, 15.0), (0.25, 5.0)]).is_err());
    assert!(PiecewiseLinear::new("drag_nm", &[(0.0, f64::NAN)]).is_err());

    // Sustaining fuel that falls to zero would have the turbine torque divide by it.
    let zero = table(&[(0.0, 0.0), (1.0, 0.12)]);
    let minus = table(&[(0.0, -1.0), (1.0, 50.0)]);
    let nan = PiecewiseLinear::constant(f64::NAN);
    refuses("inertia_kg_m2", |s, _, _| s.inertia_kg_m2 = 0.0);
    refuses("full_speed_rad_s", |s, _, _| s.full_speed_rad_s = -1.0);
    refuses("drag_nm", |s, _, _| s.drag_nm = minus);
    refuses("sustain_fuel_kg_s", |s, _, _| s.sustain_fuel_kg_s = zero);
    refuses("air_fraction", |s, _, _| s.air_fraction = nan);
    refuses("idle_rise_k", |s, _, _| s.idle_rise_k = 0.0);
    refuses("idle_fuel_kg_s", |s, _, _| s.idle_fuel_kg_s = 0.0);
    refuses("idle_burn_limit_kg_s", |s, _, _| {
        s.idle_burn_limit_kg_s = 0.0
    });
    refuses("spray_speed", |s, _, _| s.spray_speed = -0.1);
    refuses("manifold_kg", |s, _, _| s.manifold_kg = f64::NAN);
    refuses("pool_burn_s", |s, _, _| s.pool_burn_s = 0.0);
    refuses("pool_drain_s", |s, _, _| s.pool_drain_s = -20.0);
    refuses("probe_lag_s", |s, _, _| s.probe_lag_s = -2.0);

    let mut spec = small_core();
    spec.sustain_fuel_kg_s = zero;
    assert!(spec.validate().is_err());
}

#[test]
fn drag_or_sustaining_fuel_that_does_not_rise_at_its_end_is_refused() {
    // Above its last point a table goes on along its last segment. Drag or sustaining
    // fuel that ends flat or falling would let any more torque or fuel speed the rotor
    // up without end, and a table of one point is flat.
    let flat_drag = table(&[(0.0, 1.0), (0.5, 15.0), (1.0, 15.0)]);
    let falling_drag = table(&[(0.0, 1.0), (0.5, 15.0), (1.0, 14.0)]);
    let flat_fuel = table(&[(0.0, 0.008), (0.5, 0.03), (1.0, 0.03)]);
    let falling_fuel = table(&[(0.0, 0.008), (0.5, 0.03), (1.0, 0.02)]);
    refuses("drag_nm.last_slope", |s, _, _| s.drag_nm = flat_drag);
    refuses("drag_nm.last_slope", |s, _, _| s.drag_nm = falling_drag);
    refuses("drag_nm.last_slope", |s, _, _| {
        s.drag_nm = PiecewiseLinear::constant(5.0)
    });
    refuses("sustain_fuel_kg_s.last_slope", |s, _, _| {
        s.sustain_fuel_kg_s = flat_fuel
    });
    refuses("sustain_fuel_kg_s.last_slope", |s, _, _| {
        s.sustain_fuel_kg_s = falling_fuel
    });
    refuses("sustain_fuel_kg_s.last_slope", |s, _, _| {
        s.sustain_fuel_kg_s = PiecewiseLinear::constant(0.03)
    });

    // The air holds its last value above its table: it may end as it likes.
    let mut spec = small_core();
    spec.air_fraction = table(&[(0.0, 0.0), (0.5, 1.0), (1.0, 1.0)]);
    assert!(spec.validate().is_ok());
    spec.air_fraction = PiecewiseLinear::constant(1.0);
    assert!(spec.validate().is_ok());
}
