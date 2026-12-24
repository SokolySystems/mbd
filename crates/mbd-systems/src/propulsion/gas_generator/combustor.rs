use super::{GasGeneratorSpec, GasGeneratorState, lag_share};

/// A pool holding less than the idle fuel flow delivers in this time, s, counts as
/// empty: the step that reaches it takes the rest, so a pool ends in a finite time.
const POOL_TRACE_S: f64 = 1.0e-6;

/// A fuel flow below this fraction of the idle fuel flow counts as none. Less than
/// this reaching a flame neither lights it nor keeps it, a flame whose air lets it burn
/// less than this is out, and less than this joining the pool is not reported as
/// pooling. So an amount that is physically nothing, such as what a subtraction leaves
/// over, never decides whether there is a flame, and a flame whose fuel or air is
/// running out ends in a finite time.
const FLOW_TRACE: f64 = 1.0e-6;

/// Fuel whose heat a flame loses to the metal around it, as a fraction of the idle fuel
/// flow. The heat a flame makes falls with its air and the heat it loses hardly does, so
/// in air that burns no more than this it cannot keep itself hot: the least air for a
/// flame is a hundredth of the air the idle fuel needs.
///
/// An estimate, not a measurement. A combustor that idles on 0.03 kg/s makes about
/// 1.3 MW and has some 0.1 m² of wall around its flame. A flame 1500 K hotter than that
/// wall gives it 10 to 20 kW by radiation and convection, about a hundredth of the heat
/// at idle. A rotor fast enough to spray its fuel moves many times this air.
const FLAME_LOSS: f64 = 0.01;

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

/// Most fuel a flame can burn in `air`, a fraction of the idle flow, kg/s: what that air
/// burns completely, which is `idle_burn_limit_kg_s` times `air`, from twice what the
/// flame loses to the metal up. Below that it falls faster than the air and is nothing
/// where the loss takes all, so a flame whose air runs out cools down to the inlet and
/// does not go out from full heat.
pub(super) fn burnable_kg_s(spec: &GasGeneratorSpec, air: f64) -> f64 {
    let air_burns_kg_s = spec.idle_burn_limit_kg_s * air;
    let lost_kg_s = spec.idle_fuel_kg_s * FLAME_LOSS;
    let over_the_loss_kg_s = (air_burns_kg_s - lost_kg_s).max(0.0);
    air_burns_kg_s.min(2.0 * over_the_loss_kg_s)
}

/// What the flame did with the fuel of one step.
pub(super) struct Burn {
    /// Whether there was a flame.
    pub(super) lit: bool,
    /// Fuel burnt, kg/s.
    pub(super) burnt_fuel_kg_s: f64,
    /// Of that, fuel burnt as it left the nozzles, kg/s; the rest came from the pool.
    pub(super) nozzle_burn_kg_s: f64,
    /// Whether metered fuel dribbled or joined the pool, at more than a trace.
    pub(super) fuel_pooled: bool,
    /// Fuel in the pool after the step, kg.
    pub(super) pooled_kg: f64,
}

/// Lights, feeds or puts out the flame. It burns first what it takes as it leaves the
/// nozzles and then the pool, and in all no more than `most_kg_s`, which is what
/// [`burnable_kg_s`] gives: fuel beyond that joins the pool or stays there. With no flame
/// the pool drains and all that comes out of the nozzles joins it. Whether there is a
/// flame turns on flows of at least a trace, never on whether an amount is above zero.
///
/// At the nozzles the flame takes all the spray, and of a dribble as much as it burnt
/// there in the step before. A spray is what brings a flame to the nozzles; once there
/// its heat vaporises what they give, sprayed or not.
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
            nozzle_burn_kg_s: 0.0,
            fuel_pooled: pooling_kg_s >= trace_kg_s,
            pooled_kg: (state.pooled_kg - drained_kg) + pooling_kg_s * dt_s,
        };
    }
    // A flame that was not there in the step before has lit on spray, and a step that
    // sprays does not dribble: only a flame that lives on finds a dribble to hold.
    let held_kg_s = fuel.dribbled_kg_s.min(state.nozzle_burn_kg_s);
    let nozzle_burn_kg_s = (fuel.sprayed_kg_s + held_kg_s).min(most_kg_s);
    let share = lag_share(dt_s, spec.pool_burn_s);
    let wanted_kg = pool_take(state.pooled_kg, share, trace_kg);
    let taken_kg = wanted_kg.min((most_kg_s - nozzle_burn_kg_s) * dt_s);
    let left_kg_s = (fuel.dribbled_kg_s + fuel.sprayed_kg_s) - nozzle_burn_kg_s;
    Burn {
        lit,
        burnt_fuel_kg_s: (nozzle_burn_kg_s + taken_kg / dt_s).min(most_kg_s),
        nozzle_burn_kg_s,
        fuel_pooled: fuel.dribbled_kg_s.max(left_kg_s) >= trace_kg_s,
        pooled_kg: (state.pooled_kg - taken_kg) + left_kg_s * dt_s,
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
