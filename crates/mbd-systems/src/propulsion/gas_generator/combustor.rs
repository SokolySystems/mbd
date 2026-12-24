use super::{GasGeneratorSpec, GasGeneratorState, lag_share};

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

/// Where the fuel metered in one step went.
pub(super) struct FuelSplit {
    /// Fuel in the manifold after the step, kg.
    pub(super) manifold_kg: f64,
    /// Fuel that came out of the nozzles as spray, kg/s.
    sprayed_kg_s: f64,
    /// Fuel that came out of the nozzles too slowly to spray, kg/s.
    dribbled_kg_s: f64,
}

/// Fills the manifold first, at any speed; what comes out of the nozzles after that
/// sprays at or above the spray speed and dribbles below it.
pub(super) fn split_fuel(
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
pub(super) struct Burn {
    /// Whether there was a flame.
    pub(super) lit: bool,
    /// Fuel burnt, kg/s.
    pub(super) burnt_fuel_kg_s: f64,
    /// Whether metered fuel joined the pool, at more than a trace.
    pub(super) fuel_pooled: bool,
    /// Fuel in the pool after the step, kg.
    pub(super) pooled_kg: f64,
}

/// Lights, feeds or puts out the flame. It burns the spray first and then the pool,
/// and in all no more than `most_kg_s`, which is what its air allows: spray beyond that
/// joins the pool, and pooled fuel beyond that stays there. With no flame the pool
/// drains and all that comes out of the nozzles joins it. Whether there is a flame
/// turns on flows of at least a trace, never on whether an amount is above zero.
pub(super) fn burn(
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
