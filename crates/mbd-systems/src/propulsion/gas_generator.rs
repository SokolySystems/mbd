use mbd_airdata::PiecewiseLinear;

use crate::error::{SystemsError, check_finite, check_non_negative, check_positive};

mod speed_table;

/// Most the gas can stand above the inlet temperature, K: about the rise of the
/// hottest flame a hydrocarbon fuel makes in air. It is the last guard on the gas
/// temperature. The air limit of `idle_burn_limit_kg_s` acts before it: that holds
/// the rise to `idle_rise_k * idle_burn_limit_kg_s / idle_fuel_kg_s` whatever the
/// air, so this bound acts only in a spec where that figure is above it.
pub const MAX_GAS_RISE_K: f64 = 2_000.0;

/// A pool holding less than the idle fuel flow delivers in this time, s, counts as
/// empty: the step that reaches it takes the rest, so a pool ends in a finite time.
const POOL_TRACE_S: f64 = 1.0e-6;

/// A fuel flow below this fraction of the idle fuel flow counts as none. Less than
/// this reaching a flame neither lights it nor keeps it, air that could burn less than
/// this is no air to a flame, and less than this joining the pool is not reported as
/// pooling. So an amount that is physically nothing, such as what a subtraction leaves
/// over, never decides whether there is a flame, and a flame whose fuel or air is
/// running out ends in a finite time.
const FLOW_TRACE: f64 = 1.0e-6;

/// A gas generator that has to be started: the rotor, the combustor and the gas
/// temperature probe at the heart of a turbine engine or an auxiliary power unit.
///
/// The three tables are read by speed fraction, the rotor speed over
/// `full_speed_rad_s`. Below its first point each holds its first value.
///
/// Above their last point the drag and the sustaining fuel go on along their last
/// segment, which must rise. That rise is what holds the rotor above the tables: given
/// more torque or more fuel than the last point takes, it settles at a higher speed
/// instead of speeding up without end. The air holds its last value above its last
/// point: the core is taken to move no more air than there. So the fuel that can burn
/// stops rising while the fuel that holds the speed goes on, and the rotor settles
/// however much fuel it is given. All of this is a guess at what lies beyond the
/// points, so the tables should reach the highest speed the rotor is let run at.
///
/// The tables hold for the air they were made in. A step is given the temperature of
/// the air at the inlet, which moves the gas temperature and nothing else, and it is
/// not given its pressure or density. In thinner air the drag, the sustaining fuel and
/// the air through the core are still those of the tables, so a relight at altitude
/// shows too cold a gas, unless the host scales the tables to the air at the inlet
/// before the step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GasGeneratorSpec {
    /// Moment of inertia of the rotor and all it drives, kg·m².
    pub inertia_kg_m2: f64,
    /// Rotor speed that is a speed fraction of one, rad/s.
    pub full_speed_rad_s: f64,
    /// Drag torque with no flame, N·m by speed fraction; never negative.
    pub drag_nm: PiecewiseLinear,
    /// Fuel that just holds a speed without help, kg/s by speed fraction. It must be
    /// above zero at every point, because the turbine torque divides by it: a table
    /// starts at a small flow above zero at rest.
    pub sustain_fuel_kg_s: PiecewiseLinear,
    /// Air through the core by speed fraction, as a fraction of the idle flow; never
    /// negative.
    pub air_fraction: PiecewiseLinear,
    /// Gas temperature rise at idle fuel and idle air, K.
    pub idle_rise_k: f64,
    /// Fuel flow at idle, kg/s.
    pub idle_fuel_kg_s: f64,
    /// Fuel that the idle air flow burns completely, kg/s: the air of an air fraction
    /// of one, not the air at full speed. A flame burns no more than this times the
    /// air fraction at the present speed, ram fraction added; what reaches it beyond
    /// that stays in the pool. A core idles lean, so this is several times
    /// `idle_fuel_kg_s`.
    pub idle_burn_limit_kg_s: f64,
    /// Below this speed fraction what comes out of the nozzles does not spray; it
    /// dribbles into the pool.
    pub spray_speed: f64,
    /// Fuel that fills the manifold before any comes out of the nozzles, kg.
    pub manifold_kg: f64,
    /// Time constant with which pooled fuel burns while there is a flame and air for
    /// it, s.
    pub pool_burn_s: f64,
    /// Time constant with which pooled fuel drains away while there is no flame, s.
    pub pool_drain_s: f64,
    /// Time constant of the temperature probe, s; zero for a probe with no lag.
    pub probe_lag_s: f64,
}

impl GasGeneratorSpec {
    /// Checks every figure and every table point for its physical range, and that the
    /// drag and the sustaining fuel rise over their last segment. A refusal for that
    /// names the table with `.last_slope` after it and gives the slope.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("gas_generator.inertia_kg_m2", self.inertia_kg_m2)?;
        check_positive("gas_generator.full_speed_rad_s", self.full_speed_rad_s)?;
        check_table("gas_generator.drag_nm", &self.drag_nm, check_non_negative)?;
        check_positive(
            "gas_generator.drag_nm.last_slope",
            speed_table::last_slope(&self.drag_nm),
        )?;
        check_table(
            "gas_generator.sustain_fuel_kg_s",
            &self.sustain_fuel_kg_s,
            check_positive,
        )?;
        check_positive(
            "gas_generator.sustain_fuel_kg_s.last_slope",
            speed_table::last_slope(&self.sustain_fuel_kg_s),
        )?;
        check_table(
            "gas_generator.air_fraction",
            &self.air_fraction,
            check_non_negative,
        )?;
        check_positive("gas_generator.idle_rise_k", self.idle_rise_k)?;
        check_positive("gas_generator.idle_fuel_kg_s", self.idle_fuel_kg_s)?;
        check_positive(
            "gas_generator.idle_burn_limit_kg_s",
            self.idle_burn_limit_kg_s,
        )?;
        check_non_negative("gas_generator.spray_speed", self.spray_speed)?;
        check_non_negative("gas_generator.manifold_kg", self.manifold_kg)?;
        check_positive("gas_generator.pool_burn_s", self.pool_burn_s)?;
        check_positive("gas_generator.pool_drain_s", self.pool_drain_s)?;
        check_non_negative("gas_generator.probe_lag_s", self.probe_lag_s)?;
        Ok(())
    }
}

/// What a gas generator carries from one step to the next.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GasGeneratorState {
    /// Rotor speed, rad/s; never below zero.
    pub speed_rad_s: f64,
    /// Whether there is a flame.
    pub lit: bool,
    /// Fuel in the manifold, kg. Once full it stays full: a host that models a drain
    /// valve empties it by writing zero here.
    pub manifold_kg: f64,
    /// Fuel lying unburnt in the combustor, kg.
    pub pooled_kg: f64,
    /// Gas temperature where the probe sits, K.
    pub gas_k: f64,
    /// Temperature the probe reads, K.
    pub probe_k: f64,
}

impl GasGeneratorState {
    /// A dry core at rest with no flame, soaked to `ambient_k`.
    pub fn at_rest(ambient_k: f64) -> Self {
        Self {
            speed_rad_s: 0.0,
            lit: false,
            manifold_kg: 0.0,
            pooled_kg: 0.0,
            gas_k: ambient_k,
            probe_k: ambient_k,
        }
    }
}

/// What the rest of the vehicle gives a gas generator for one step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GasGeneratorStepInput {
    /// Torque on the rotor from outside, N·m: positive drives it (a starter, a
    /// windmilling fan), negative loads it (a generator, a pump).
    pub shaft_torque_nm: f64,
    /// Fuel metered to the core, kg/s.
    pub fuel_kg_s: f64,
    /// Whether the igniters spark.
    pub spark: bool,
    /// Temperature of the air at the inlet, K. The gas stands above it; the tables do
    /// not change with it.
    pub inlet_k: f64,
    /// Air that forward speed pushes through the core whatever the rotor does, as a
    /// fraction of the idle flow.
    pub ram_fraction: f64,
}

/// What a gas generator did in one step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GasGeneratorStepOutput {
    /// Fuel burnt, kg/s: the spray and the pooled fuel the flame took, as far as its
    /// air allowed.
    pub burnt_fuel_kg_s: f64,
    /// Torque the turbine gave the rotor, N·m.
    pub turbine_torque_nm: f64,
    /// Drag torque at the speed the step started from, N·m.
    pub drag_torque_nm: f64,
    /// Angular acceleration of the rotor over the step, rad/s²; zero for a rotor that
    /// its drag holds at rest.
    pub acceleration_rad_s2: f64,
    /// Whether fuel joined the pool in this step, at more than a trace.
    pub fuel_pooled: bool,
    /// Whether there was a flame in this step.
    pub lit: bool,
    /// Gas temperature, K.
    pub gas_k: f64,
    /// Temperature the probe reads after the step, K.
    pub probe_k: f64,
}

/// Advances a gas generator by `dt_s` under the torque, fuel and spark it is given.
///
/// Every table is read at the speed fraction the step starts from, beyond its points
/// as [`GasGeneratorSpec`] says. The rotor is advanced by one explicit Euler step, and
/// the pool and the probe by the exact exponential of their lags, so that no step
/// however long makes them overshoot.
///
/// Rotor: inertia times angular acceleration is the shaft torque, less the drag
/// torque, plus the turbine torque. The turbine torque is the drag torque times the
/// burnt fuel over the fuel that just sustains the present speed, so at sustaining
/// fuel the rotor holds its speed without help. Drag can stop the rotor but cannot
/// turn it backwards.
///
/// Fuel: at any speed the fuel first fills the manifold. What then comes out of the
/// nozzles sprays at or above `spray_speed` and dribbles into the pool below it. Spray
/// that finds no flame joins the pool too. The pool drains with `pool_drain_s` while
/// there is no flame and burns with `pool_burn_s` while there is one, on top of the
/// spray, which is what makes a start with early fuel a hot one.
///
/// Flame: it lights when spray comes past the manifold while the spark is on. Once
/// lit it needs no spark and lives on the fuel that reaches it: the spray, and what
/// the pool gives it, which is the pooled fuel over `pool_burn_s`. Fuel that dribbles
/// into the pool of a lit core counts in full, because that is what the pool comes to
/// give: the flame does not go out while the pool fills. With less than a trace of
/// all that it goes out. It burns no more than its air allows, `idle_burn_limit_kg_s`
/// times the air fraction at this speed with the ram fraction added: spray beyond
/// that joins the pool and pooled fuel beyond that stays there, so a big pool burns
/// longer, not harder. In air that could burn less than a trace nothing burns: no
/// flame lights, and one that was lit goes out.
///
/// A trace is a millionth of the idle fuel flow, and a pool counts as empty below what
/// that flow delivers in a millionth of a second. Whether there is a flame never turns
/// on less, so it never turns on what rounding leaves over.
///
/// Temperature: the gas stands above the inlet by `idle_rise_k` times the burnt fuel
/// over `idle_fuel_kg_s`, over that same air. The air limit holds this rise to
/// `idle_rise_k * idle_burn_limit_kg_s / idle_fuel_kg_s`; [`MAX_GAS_RISE_K`] is the
/// last guard and acts only in a spec where that figure is above it. The probe
/// follows the gas with a first-order lag.
///
/// Nothing here decides when to give fuel, how much, or when a starter lets go:
/// those belong to the engine's control.
///
/// A `dt_s` that is not finite or not above zero is refused, and so are any figure
/// of `spec`, `state` or `input` outside its range and any step whose result would
/// not be finite. A refused step leaves `state` as it was.
pub fn step_gas_generator(
    spec: &GasGeneratorSpec,
    state: &mut GasGeneratorState,
    input: &GasGeneratorStepInput,
    dt_s: f64,
) -> Result<GasGeneratorStepOutput, SystemsError> {
    spec.validate()?;
    validate_state(state)?;
    validate_input(input)?;
    check_positive("gas_generator.dt_s", dt_s)?;

    let speed_fraction = state.speed_rad_s / spec.full_speed_rad_s;
    let air = spec.air_fraction.eval(speed_fraction) + input.ram_fraction;
    let fuel = split_fuel(spec, state, input.fuel_kg_s, speed_fraction, dt_s);
    let most_kg_s = spec.idle_burn_limit_kg_s * air;
    let flame = burn(spec, state, &fuel, input.spark, most_kg_s, dt_s);
    let burnt_fuel_kg_s = flame.burnt_fuel_kg_s;
    check_finite("gas_generator.burnt_fuel_kg_s", burnt_fuel_kg_s)?;

    let drag_torque_nm = speed_table::read(&spec.drag_nm, speed_fraction);
    let sustain_kg_s = speed_table::read(&spec.sustain_fuel_kg_s, speed_fraction);
    let turbine_torque_nm = turbine_torque(drag_torque_nm, burnt_fuel_kg_s, sustain_kg_s);
    check_finite("gas_generator.turbine_torque_nm", turbine_torque_nm)?;
    let net_nm = input.shaft_torque_nm - drag_torque_nm + turbine_torque_nm;
    let (speed_rad_s, acceleration_rad_s2) =
        advance_rotor(state.speed_rad_s, net_nm / spec.inertia_kg_m2, dt_s);
    check_finite("gas_generator.acceleration_rad_s2", acceleration_rad_s2)?;

    let gas_k = input.inlet_k + rise_above_inlet_k(spec, burnt_fuel_kg_s, air);
    let probe_k = state.probe_k + (gas_k - state.probe_k) * lag_share(dt_s, spec.probe_lag_s);

    let next = GasGeneratorState {
        speed_rad_s,
        lit: flame.lit,
        manifold_kg: fuel.manifold_kg,
        pooled_kg: flame.pooled_kg,
        gas_k,
        probe_k,
    };
    validate_state(&next)?;
    *state = next;
    Ok(GasGeneratorStepOutput {
        burnt_fuel_kg_s,
        turbine_torque_nm,
        drag_torque_nm,
        acceleration_rad_s2,
        fuel_pooled: flame.fuel_pooled,
        lit: flame.lit,
        gas_k,
        probe_k,
    })
}

/// Applies `check` to every ordinate of `table`.
fn check_table(
    field: &'static str,
    table: &PiecewiseLinear,
    check: fn(&'static str, f64) -> Result<f64, SystemsError>,
) -> Result<(), SystemsError> {
    for &(_, ordinate) in table.points() {
        check(field, ordinate)?;
    }
    Ok(())
}

/// Checks a state, given or made, for finite figures that are not below zero.
fn validate_state(state: &GasGeneratorState) -> Result<(), SystemsError> {
    check_non_negative("gas_generator.speed_rad_s", state.speed_rad_s)?;
    check_non_negative("gas_generator.manifold_kg", state.manifold_kg)?;
    check_non_negative("gas_generator.pooled_kg", state.pooled_kg)?;
    check_non_negative("gas_generator.gas_k", state.gas_k)?;
    check_non_negative("gas_generator.probe_k", state.probe_k)?;
    Ok(())
}

/// Checks what a step is given from outside.
fn validate_input(input: &GasGeneratorStepInput) -> Result<(), SystemsError> {
    check_finite("gas_generator.shaft_torque_nm", input.shaft_torque_nm)?;
    check_non_negative("gas_generator.fuel_kg_s", input.fuel_kg_s)?;
    check_positive("gas_generator.inlet_k", input.inlet_k)?;
    check_non_negative("gas_generator.ram_fraction", input.ram_fraction)?;
    Ok(())
}

/// Where the fuel metered in one step went.
struct FuelSplit {
    /// Fuel in the manifold after the step, kg.
    manifold_kg: f64,
    /// Fuel that came out of the nozzles as spray, kg/s.
    sprayed_kg_s: f64,
    /// Fuel that came out of the nozzles too slowly to spray, kg/s.
    dribbled_kg_s: f64,
}

/// Fills the manifold first, at any speed; what comes out of the nozzles after that
/// sprays at or above the spray speed and dribbles below it.
fn split_fuel(
    spec: &GasGeneratorSpec,
    state: &GasGeneratorState,
    fuel_kg_s: f64,
    speed_fraction: f64,
    dt_s: f64,
) -> FuelSplit {
    let room_kg = (spec.manifold_kg - state.manifold_kg).max(0.0);
    if fuel_kg_s * dt_s <= room_kg {
        return FuelSplit {
            manifold_kg: state.manifold_kg + fuel_kg_s * dt_s,
            sprayed_kg_s: 0.0,
            dribbled_kg_s: 0.0,
        };
    }
    let manifold_kg = state.manifold_kg.max(spec.manifold_kg);
    let out_kg_s = (fuel_kg_s - room_kg / dt_s).max(0.0);
    if speed_fraction < spec.spray_speed {
        FuelSplit {
            manifold_kg,
            sprayed_kg_s: 0.0,
            dribbled_kg_s: out_kg_s,
        }
    } else {
        FuelSplit {
            manifold_kg,
            sprayed_kg_s: out_kg_s,
            dribbled_kg_s: 0.0,
        }
    }
}

/// What the flame did with the fuel of one step.
struct Burn {
    /// Whether there was a flame.
    lit: bool,
    /// Fuel burnt, kg/s.
    burnt_fuel_kg_s: f64,
    /// Whether metered fuel joined the pool, at more than a trace.
    fuel_pooled: bool,
    /// Fuel in the pool after the step, kg.
    pooled_kg: f64,
}

/// Lights, feeds or puts out the flame. It burns the spray first and then the pool,
/// and in all no more than `most_kg_s`, which is what its air allows: spray beyond that
/// joins the pool, and pooled fuel beyond that stays there. With no flame the pool
/// drains and all that comes out of the nozzles joins it. Whether there is a flame
/// turns on flows of at least a trace, never on whether an amount is above zero.
fn burn(
    spec: &GasGeneratorSpec,
    state: &GasGeneratorState,
    fuel: &FuelSplit,
    spark: bool,
    most_kg_s: f64,
    dt_s: f64,
) -> Burn {
    let trace_kg = spec.idle_fuel_kg_s * POOL_TRACE_S;
    let trace_kg_s = spec.idle_fuel_kg_s * FLOW_TRACE;
    let kindled = if state.lit {
        // A pool gives a flame its fuel over the burn time, and a pool that counts as
        // empty gives none. While dribbled fuel is still filling the pool, that is less
        // than the dribble it comes to give.
        let pool_gives_kg_s = if state.pooled_kg < trace_kg {
            0.0
        } else {
            state.pooled_kg / spec.pool_burn_s
        };
        fuel.sprayed_kg_s + fuel.dribbled_kg_s.max(pool_gives_kg_s) >= trace_kg_s
    } else {
        spark && fuel.sprayed_kg_s >= trace_kg_s
    };
    let lit = kindled && most_kg_s >= trace_kg_s;
    if !lit {
        let share = lag_share(dt_s, spec.pool_drain_s);
        let drained_kg = pool_take(state.pooled_kg, share, trace_kg);
        let pooling_kg_s = fuel.dribbled_kg_s + fuel.sprayed_kg_s;
        return Burn {
            lit,
            burnt_fuel_kg_s: 0.0,
            fuel_pooled: pooling_kg_s >= trace_kg_s,
            pooled_kg: (state.pooled_kg - drained_kg) + pooling_kg_s * dt_s,
        };
    }
    let spray_burnt_kg_s = fuel.sprayed_kg_s.min(most_kg_s);
    let share = lag_share(dt_s, spec.pool_burn_s);
    let wanted_kg = pool_take(state.pooled_kg, share, trace_kg);
    let taken_kg = wanted_kg.min((most_kg_s - spray_burnt_kg_s) * dt_s);
    let pooling_kg_s = fuel.dribbled_kg_s + (fuel.sprayed_kg_s - spray_burnt_kg_s);
    Burn {
        lit,
        burnt_fuel_kg_s: (spray_burnt_kg_s + taken_kg / dt_s).min(most_kg_s),
        fuel_pooled: pooling_kg_s >= trace_kg_s,
        pooled_kg: (state.pooled_kg - taken_kg) + pooling_kg_s * dt_s,
    }
}

/// Share of the way a first-order lag of `tau_s` moves to its target in `dt_s`.
fn lag_share(dt_s: f64, tau_s: f64) -> f64 {
    if tau_s > 0.0 {
        1.0 - libm::exp(-dt_s / tau_s)
    } else {
        1.0
    }
}

/// Fuel a pool of `pooled_kg` gives up in a step that takes `share` of it: all of it
/// when less than `trace_kg` would be left.
fn pool_take(pooled_kg: f64, share: f64, trace_kg: f64) -> f64 {
    let taken_kg = pooled_kg * share;
    if pooled_kg - taken_kg < trace_kg {
        pooled_kg
    } else {
        taken_kg
    }
}

/// Torque of the turbine, N·m: the drag torque times the burnt fuel over the fuel
/// that sustains the present speed.
fn turbine_torque(drag_torque_nm: f64, burnt_fuel_kg_s: f64, sustain_kg_s: f64) -> f64 {
    if sustain_kg_s > 0.0 {
        drag_torque_nm * (burnt_fuel_kg_s / sustain_kg_s)
    } else {
        0.0
    }
}

/// Speed after `dt_s` at `free_rad_s2`, and the acceleration the rotor in fact had:
/// it stops at rest and is not turned backwards.
fn advance_rotor(speed_rad_s: f64, free_rad_s2: f64, dt_s: f64) -> (f64, f64) {
    let next_rad_s = speed_rad_s + free_rad_s2 * dt_s;
    if next_rad_s > 0.0 {
        (next_rad_s, free_rad_s2)
    } else if speed_rad_s > 0.0 {
        (0.0, -speed_rad_s / dt_s)
    } else {
        (0.0, 0.0)
    }
}

/// How far the gas stands above the inlet for `burnt_fuel_kg_s` in `air`, a fraction of
/// the idle flow, K. Nothing burns in no air, and [`MAX_GAS_RISE_K`] is the last guard.
fn rise_above_inlet_k(spec: &GasGeneratorSpec, burnt_fuel_kg_s: f64, air: f64) -> f64 {
    if burnt_fuel_kg_s > 0.0 && air > 0.0 {
        (spec.idle_rise_k * (burnt_fuel_kg_s / spec.idle_fuel_kg_s) / air).min(MAX_GAS_RISE_K)
    } else {
        0.0
    }
}
