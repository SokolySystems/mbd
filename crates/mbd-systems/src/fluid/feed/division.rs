//! Which lines share fuel, what their tanks give them in a step, and what that leaves at
//! each engine. The rule is stated on `step_feed`.

use alloc::vec::Vec;

use super::junction::{Junction, Limit, Settled};
use super::sharing::share_equally;
use super::{FeedInput, FeedLineOutput, FeedSystemSpec};
use crate::error::{SystemsError, check_finite, check_non_negative};
use crate::fluid::{FluidNetwork, TankId};

/// A tank as the feed sees it during one step.
#[derive(Clone, Copy)]
pub(super) struct Source {
    pub(super) tank: TankId,
    /// Pressure in the tank, Pa.
    pub(super) tank_pa: f64,
    /// Tank pressure plus the pump head that does not fall with the flow, Pa. With its
    /// junction at or below this the tank gives all the fuel it has.
    pub(super) floor_pa: f64,
    /// Tank pressure plus the best pump head at no flow, Pa. With its junction above
    /// this the tank gives nothing.
    pub(super) static_pa: f64,
    /// Usable fuel over a covered outlet when the step began, kg.
    pub(super) usable_kg: f64,
}

/// A line as the feed sees it during one step.
#[derive(Clone, Copy)]
pub(super) struct Branch {
    /// Identifier of the line.
    pub(super) id: u16,
    /// Place of the line in the arrangement and in the outputs.
    pub(super) place: usize,
    /// Index of the line's tank among the sources.
    pub(super) source: usize,
    /// Smallest index among the lines that share fuel with this one.
    pub(super) group: usize,
    pub(super) loss_pa_per_kg_s2: f64,
    /// Flow asked, kg/s; zero behind a closed shut-off valve.
    pub(super) asked_kg_s: f64,
    /// Lowest pressure the engine draws its end down to, Pa.
    pub(super) least_pa: f64,
    /// Whether the shut-off valve is open.
    pub(super) open: bool,
}

/// What one tank of a settled junction is to give in the step.
struct Part<'a> {
    source: &'a Source,
    /// What it gives with the junction a hair higher, kg: it gives at least this.
    least_kg: f64,
    /// What it gives with the junction where it settled, kg.
    most_kg: f64,
}

impl Part<'_> {
    /// What the tank is to give when it gets `fill_kg` of what is shared, kg. If that
    /// is all it holds, it is that to the bit.
    fn planned_kg(&self, fill_kg: f64) -> f64 {
        let usable_kg = self.source.usable_kg;
        if self.most_kg >= usable_kg && fill_kg >= self.most_kg - self.least_kg {
            usable_kg
        } else {
            self.least_kg + fill_kg
        }
    }
}

/// What the tanks of a junction have given and what is still missing, kg.
struct Tally {
    given_kg: f64,
    left_kg: f64,
}

impl Tally {
    /// Takes up to `wanted_kg` out of `tank`, and no more than is still missing: however
    /// the shares round, the tanks together give no more than the lines carry.
    fn take(
        &mut self,
        network: &mut FluidNetwork,
        tank: &Source,
        wanted_kg: f64,
    ) -> Result<(), SystemsError> {
        let wanted_kg = wanted_kg.min(self.left_kg);
        if wanted_kg > 0.0 {
            let got_kg = withdraw(network, tank, wanted_kg)?;
            self.given_kg += got_kg;
            self.left_kg -= got_kg;
        }
        Ok(())
    }
}

/// Feeds every line of a validated arrangement for one step; outputs in line order.
pub(super) fn feed_lines(
    spec: &FeedSystemSpec,
    network: &mut FluidNetwork,
    input: &FeedInput<'_>,
) -> Result<Vec<FeedLineOutput>, SystemsError> {
    let sources = gather_sources(spec, network, input)?;
    let mut branches = gather_branches(spec, &sources, input)?;
    join_groups(spec, input, &mut branches)?;
    // Every junction settles before any tank is touched.
    let mut settled = Vec::new();
    for leader in 0..branches.len() {
        let junction = Junction::of_group(spec, input, &branches, &sources, leader);
        if !junction.tanks.is_empty() {
            let at = junction.settle()?;
            settled.push((junction, at));
        }
    }
    let mut outputs = unfed_outputs(&branches, &sources);
    for (junction, at) in &settled {
        let given_kg = draw(junction, at, network)?;
        let flows_kg_s = junction.flows_kg_s(at, given_kg);
        for (line, flow_kg_s) in junction.lines.iter().zip(flows_kg_s) {
            if let Some(output) = outputs.get_mut(line.place) {
                *output = line_output(line, at.pressure_pa, flow_kg_s)?;
            }
        }
    }
    Ok(outputs)
}

/// The tanks the lines draw from, each once, in the order of the lines.
fn gather_sources(
    spec: &FeedSystemSpec,
    network: &FluidNetwork,
    input: &FeedInput<'_>,
) -> Result<Vec<Source>, SystemsError> {
    let mut sources: Vec<Source> = Vec::new();
    for line in &spec.lines {
        if sources.iter().any(|source| source.tank == line.tank) {
            continue;
        }
        let tank_pa = network.tank_state(line.tank)?.pressure_pa;
        let tank_pa = check_non_negative("feed.tank_pressure_pa", tank_pa)?;
        // A jet pump adds the same at any flow; a boost pump adds most at no flow.
        let mut steady_pa = 0.0_f64;
        for (pump, &motive_kg_s) in spec.jet_pumps.iter().zip(input.jet_motive_kg_s) {
            if pump.tank == line.tank {
                steady_pa = steady_pa.max(pump.head_pa(motive_kg_s));
            }
        }
        let mut best_pa = steady_pa;
        for (pump, &bus_v) in spec.boost_pumps.iter().zip(input.boost_bus_v) {
            if pump.tank == line.tank {
                best_pa = best_pa.max(pump.head_pa(bus_v, 0.0));
            }
        }
        sources.push(Source {
            tank: line.tank,
            tank_pa,
            floor_pa: check_finite("feed.pressure_pa", tank_pa + steady_pa)?,
            static_pa: check_finite("feed.pressure_pa", tank_pa + best_pa)?,
            usable_kg: network.usable_propellant_kg(line.tank)?,
        });
    }
    Ok(sources)
}

/// The lines with what their engines ask, each a group of its own to begin with.
fn gather_branches(
    spec: &FeedSystemSpec,
    sources: &[Source],
    input: &FeedInput<'_>,
) -> Result<Vec<Branch>, SystemsError> {
    let mut branches = Vec::with_capacity(spec.lines.len());
    for (place, line) in spec.lines.iter().enumerate() {
        let source = sources
            .iter()
            .position(|source| source.tank == line.tank)
            .ok_or_else(|| SystemsError::UnknownId {
                kind: "tank",
                id: alloc::format!("{}", line.tank.0),
            })?;
        let demand = input.demands.iter().find(|demand| demand.line == line.id);
        let open = demand.is_some_and(|demand| demand.shutoff_open);
        // A step of no duration moves nothing, so nothing is asked in it.
        let asked_kg_s = match demand {
            Some(demand) if demand.shutoff_open && input.dt_s > 0.0 => demand.kg_s,
            _ => 0.0,
        };
        branches.push(Branch {
            id: line.id,
            place,
            source,
            group: place,
            loss_pa_per_kg_s2: line.loss_pa_per_kg_s2,
            asked_kg_s,
            least_pa: demand.map_or(0.0, |demand| demand.least_inlet_abs_pa),
            open,
        });
    }
    Ok(branches)
}

/// Gives every line the smallest index among the lines it shares fuel with: those that
/// draw from its tank, and those that open crossfeeds join it to.
///
/// One sweep carries the smallest index at least one tank or crossfeed further, so as
/// many sweeps as there are lines settle any arrangement.
fn join_groups(
    spec: &FeedSystemSpec,
    input: &FeedInput<'_>,
    branches: &mut [Branch],
) -> Result<(), SystemsError> {
    for _ in 0..branches.len() {
        for (crossfeed, &open) in spec.crossfeeds.iter().zip(input.crossfeed_open) {
            if !open {
                continue;
            }
            let (index_a, _) = spec.find_line(crossfeed.line_a)?;
            let (index_b, _) = spec.find_line(crossfeed.line_b)?;
            let group_a = branches.get(index_a).map_or(index_a, |branch| branch.group);
            let group_b = branches.get(index_b).map_or(index_b, |branch| branch.group);
            let lowest = group_a.min(group_b);
            if let Some(branch) = branches.get_mut(index_a) {
                branch.group = lowest;
            }
            if let Some(branch) = branches.get_mut(index_b) {
                branch.group = lowest;
            }
        }
        let seen: Vec<(usize, usize)> = branches.iter().map(|b| (b.source, b.group)).collect();
        for branch in branches.iter_mut() {
            let on_its_tank = seen.iter().filter(|(source, _)| *source == branch.source);
            let lowest = on_its_tank.map(|&(_, group)| group).min();
            branch.group = lowest.map_or(branch.group, |group| group.min(branch.group));
        }
    }
    Ok(())
}

/// Takes `wanted_kg` out of `tank` and returns what it gave, kg.
///
/// A tank that gives all it holds gives nothing in the next step. Its mass less its
/// unusable fuel rounds, so what that leaves over the unusable fuel is taken too.
fn withdraw(
    network: &mut FluidNetwork,
    tank: &Source,
    wanted_kg: f64,
) -> Result<f64, SystemsError> {
    let mut got_kg = network.withdraw_propellant(tank.tank, wanted_kg)?;
    if wanted_kg >= tank.usable_kg {
        let rest_kg = network.usable_propellant_kg(tank.tank)?;
        got_kg += network.withdraw_propellant(tank.tank, rest_kg)?;
    }
    Ok(got_kg)
}

/// Takes from the tanks of a settled junction what goes through it in the step, and
/// returns what they gave, kg.
fn draw(
    junction: &Junction<'_>,
    at: &Settled,
    network: &mut FluidNetwork,
) -> Result<f64, SystemsError> {
    match at.limit {
        Limit::Lines {
            wanted_kg,
            above_pa,
        } => draw_wanted(junction, at.pressure_pa, above_pa, wanted_kg, network),
        Limit::Tanks { .. } => {
            let mut given_kg = 0.0;
            for tank in &junction.tanks {
                let offer_kg = junction.offer_kg(tank, at.pressure_pa);
                given_kg += withdraw(network, tank, offer_kg)?;
            }
            Ok(given_kg)
        }
    }
}

/// Takes from the tanks of a junction at `pressure_pa` the `wanted_kg` that its lines
/// carry in the step, and returns what the tanks gave, kg.
///
/// Each tank gives at least what it would with the junction a hair higher. The rest is
/// shared equally among the tanks as far as each has more to give where the junction
/// settled: between tanks whose pumps set the pressure that is no more than rounding,
/// and for tanks that stand exactly at the junction's pressure it is all they give.
/// The tank with the most room is asked last, for exactly what is still missing. Tanks
/// that are to give all they hold are asked first: what the shares round to is then
/// missing in a tank that has more, and none keeps a trace of fuel.
fn draw_wanted(
    junction: &Junction<'_>,
    pressure_pa: f64,
    above_pa: Option<f64>,
    wanted_kg: f64,
    network: &mut FluidNetwork,
) -> Result<f64, SystemsError> {
    let mut parts = Vec::with_capacity(junction.tanks.len());
    let mut rooms_kg = Vec::with_capacity(junction.tanks.len());
    let mut need_kg = wanted_kg;
    for tank in &junction.tanks {
        let most_kg = junction.offer_kg(tank, pressure_pa);
        let least_kg = above_pa.map_or(0.0, |above_pa| junction.offer_kg(tank, above_pa));
        need_kg -= least_kg;
        rooms_kg.push(most_kg - least_kg);
        parts.push(Part {
            source: tank,
            least_kg,
            most_kg,
        });
    }
    let (fills_kg, last) = share_equally(&rooms_kg, need_kg);
    let mut tally = Tally {
        given_kg: 0.0,
        left_kg: wanted_kg,
    };
    for emptied in [true, false] {
        for (place, (part, &fill_kg)) in parts.iter().zip(&fills_kg).enumerate() {
            let planned_kg = part.planned_kg(fill_kg);
            if Some(place) != last && (planned_kg >= part.source.usable_kg) == emptied {
                tally.take(network, part.source, planned_kg)?;
            }
        }
    }
    if let Some(part) = last.and_then(|place| parts.get(place)) {
        tally.take(network, part.source, tally.left_kg)?;
    }
    // What rounding has left open is asked of every tank that feeds.
    for part in parts.iter().filter(|part| part.most_kg > 0.0) {
        tally.take(network, part.source, tally.left_kg)?;
    }
    if tally.left_kg <= 0.0 {
        return Ok(wanted_kg);
    }
    Ok(tally.given_kg)
}

/// What each line shows while no tank can feed it, in the order of the lines: the least
/// pressure of its engine, and no more than the highest pressure in the tanks it could
/// be fed from.
fn unfed_outputs(branches: &[Branch], sources: &[Source]) -> Vec<FeedLineOutput> {
    let mut outputs = Vec::with_capacity(branches.len());
    for line in branches {
        let mut highest_pa = 0.0_f64;
        for joined in branches.iter().filter(|other| other.group == line.group) {
            let source = sources.get(joined.source);
            highest_pa = highest_pa.max(source.map_or(0.0, |source| source.tank_pa));
        }
        outputs.push(FeedLineOutput {
            pressure_pa: line.least_pa.min(highest_pa),
            delivered_kg_s: 0.0,
        });
    }
    outputs
}

/// Pressure and flow at the engine end of one line whose junction stands at
/// `junction_pa` and that gets `delivered_kg_s`. The rule is stated on
/// [`FeedLineOutput::pressure_pa`].
fn line_output(
    line: &Branch,
    junction_pa: f64,
    delivered_kg_s: f64,
) -> Result<FeedLineOutput, SystemsError> {
    let pressure_pa = if !line.open || delivered_kg_s < line.asked_kg_s {
        line.least_pa.min(junction_pa)
    } else if delivered_kg_s > 0.0 {
        let loss_pa = line.loss_pa_per_kg_s2 * delivered_kg_s * delivered_kg_s;
        (junction_pa - loss_pa).max(line.least_pa)
    } else {
        junction_pa
    };
    Ok(FeedLineOutput {
        pressure_pa: check_finite("feed.pressure_pa", pressure_pa)?,
        delivered_kg_s: check_finite("feed.delivered_kg_s", delivered_kg_s)?,
    })
}
