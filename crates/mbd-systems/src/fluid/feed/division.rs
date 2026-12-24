//! How the lines of a feed divide what their engines ask among the tanks, and what
//! pressure that leaves at each engine. The rule is stated on `step_feed`.

use alloc::vec::Vec;

use super::sharing::share_equally;
use super::{FeedInput, FeedLineOutput, FeedSystemSpec};
use crate::error::{SystemsError, check_finite, check_non_negative};
use crate::fluid::{FluidNetwork, TankId};

/// A tank as the feed sees it during one step.
#[derive(Clone, Copy)]
struct Source {
    tank: TankId,
    /// Pressure in the tank, Pa.
    head_pa: f64,
    /// Tank pressure plus the best pump head at no flow, Pa.
    static_pa: f64,
    /// Whether the tank had usable fuel over a covered outlet when the step began.
    can_feed: bool,
    /// Fuel taken from the tank in this step, kg.
    drawn_kg: f64,
}

/// A line as the feed sees it during one step.
#[derive(Clone, Copy)]
struct Branch {
    /// Index of the line's tank among the sources.
    source: usize,
    /// Smallest index among the lines that share fuel with this one.
    group: usize,
    loss_pa_per_kg_s2: f64,
    /// Flow asked, kg/s; zero behind a closed shut-off valve.
    asked_kg_s: f64,
    /// Whether the shut-off valve is open.
    open: bool,
    /// Share of what was asked that the tanks gave, 0 to 1.
    fraction: f64,
}

/// A tank that can feed a group of joined lines.
#[derive(Clone, Copy)]
struct Offer {
    /// Index of the tank among the sources.
    source: usize,
    static_pa: f64,
}

/// Feeds every line of a validated arrangement for one step; outputs in line order.
pub(super) fn feed_lines(
    spec: &FeedSystemSpec,
    network: &mut FluidNetwork,
    input: &FeedInput<'_>,
) -> Result<Vec<FeedLineOutput>, SystemsError> {
    let mut sources = gather_sources(spec, network, input)?;
    let mut branches = gather_branches(spec, &sources, input)?;
    join_groups(spec, input, &mut branches)?;
    for leader in 0..branches.len() {
        draw_group(leader, &mut branches, &mut sources, network, input.dt_s)?;
    }
    let mut outputs = Vec::with_capacity(branches.len());
    for branch in &branches {
        outputs.push(branch_output(spec, input, branch, &branches, &sources)?);
    }
    Ok(outputs)
}

/// Best head of the pumps standing in `tank` at `flow_kg_s`, Pa.
fn best_pump_head_pa(
    spec: &FeedSystemSpec,
    input: &FeedInput<'_>,
    tank: TankId,
    flow_kg_s: f64,
) -> f64 {
    let mut best_pa = 0.0_f64;
    for (pump, &bus_v) in spec.boost_pumps.iter().zip(input.boost_bus_v) {
        if pump.tank == tank {
            best_pa = best_pa.max(pump.head_pa(bus_v, flow_kg_s));
        }
    }
    for (pump, &motive_kg_s) in spec.jet_pumps.iter().zip(input.jet_motive_kg_s) {
        if pump.tank == tank {
            best_pa = best_pa.max(pump.head_pa(motive_kg_s));
        }
    }
    best_pa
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
        let head_pa = check_non_negative("feed.tank_pressure_pa", tank_pa)?;
        let pump_pa = best_pump_head_pa(spec, input, line.tank, 0.0);
        sources.push(Source {
            tank: line.tank,
            head_pa,
            static_pa: check_finite("feed.pressure_pa", head_pa + pump_pa)?,
            can_feed: network.usable_propellant_kg(line.tank)? > 0.0,
            drawn_kg: 0.0,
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
    for (index, line) in spec.lines.iter().enumerate() {
        let source = sources
            .iter()
            .position(|source| source.tank == line.tank)
            .ok_or_else(|| SystemsError::UnknownId {
                kind: "tank",
                id: alloc::format!("{}", line.tank.0),
            })?;
        let demand = input.demands.iter().find(|demand| demand.line == line.id);
        let open = demand.is_some_and(|demand| demand.shutoff_open);
        let asked_kg_s = match demand {
            Some(demand) if demand.shutoff_open => demand.kg_s,
            _ => 0.0,
        };
        branches.push(Branch {
            source,
            group: index,
            loss_pa_per_kg_s2: line.loss_pa_per_kg_s2,
            asked_kg_s,
            open,
            fraction: 0.0,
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

/// Takes up to `wanted_kg` from tanks that stand at one pressure: in equal shares, and
/// what one of them does not hold comes in equal shares from the others. Returns what
/// is then still missing, kg.
fn draw_level(
    level: &[Offer],
    wanted_kg: f64,
    sources: &mut [Source],
    network: &mut FluidNetwork,
) -> Result<f64, SystemsError> {
    let mut held_kg = Vec::with_capacity(level.len());
    for offer in level {
        let tank = sources.get(offer.source).map(|source| source.tank);
        held_kg.push(match tank {
            Some(tank) => network.usable_propellant_kg(tank)?,
            None => 0.0,
        });
    }
    let (shares_kg, last) = share_equally(&held_kg, wanted_kg);
    let mut left_kg = wanted_kg;
    for (place, (offer, &share_kg)) in level.iter().zip(&shares_kg).enumerate() {
        if Some(place) != last {
            left_kg -= draw_tank(offer, share_kg, sources, network)?;
        }
    }
    // The tank with the most fuel is asked last, for all that is still missing.
    if let Some(offer) = last.and_then(|place| level.get(place)) {
        left_kg -= draw_tank(offer, left_kg.max(0.0), sources, network)?;
    }
    Ok(left_kg)
}

/// Takes up to `wanted_kg` from the tank of `offer`; returns what it gave, kg.
fn draw_tank(
    offer: &Offer,
    wanted_kg: f64,
    sources: &mut [Source],
    network: &mut FluidNetwork,
) -> Result<f64, SystemsError> {
    let Some(source) = sources.get_mut(offer.source) else {
        return Ok(0.0);
    };
    let got_kg = network.withdraw_propellant(source.tank, wanted_kg)?;
    source.drawn_kg += got_kg;
    Ok(got_kg)
}

/// Takes from the tanks what the lines of the group led by line `leader` ask in `dt_s`.
fn draw_group(
    leader: usize,
    branches: &mut [Branch],
    sources: &mut [Source],
    network: &mut FluidNetwork,
    dt_s: f64,
) -> Result<(), SystemsError> {
    let mut asked_kg_s = 0.0;
    let mut offers: Vec<Offer> = Vec::new();
    for branch in branches.iter().filter(|branch| branch.group == leader) {
        asked_kg_s += branch.asked_kg_s;
        if offers.iter().any(|offer| offer.source == branch.source) {
            continue;
        }
        if let Some(source) = sources.get(branch.source)
            && source.can_feed
        {
            offers.push(Offer {
                source: branch.source,
                static_pa: source.static_pa,
            });
        }
    }
    let wanted_kg = asked_kg_s * dt_s;
    if wanted_kg <= 0.0 {
        return Ok(());
    }
    // Highest pressure first; what its tanks do not hold is asked of the next pressure.
    offers.sort_by(|a, b| b.static_pa.total_cmp(&a.static_pa));
    let mut left_kg = wanted_kg;
    for level in offers.chunk_by(|a, b| a.static_pa == b.static_pa) {
        if left_kg <= 0.0 {
            break;
        }
        left_kg = draw_level(level, left_kg, sources, network)?;
    }
    let fraction = if left_kg <= 0.0 {
        1.0
    } else {
        ((wanted_kg - left_kg) / wanted_kg).clamp(0.0, 1.0)
    };
    for branch in branches.iter_mut().filter(|branch| branch.group == leader) {
        branch.fraction = fraction;
    }
    Ok(())
}

/// Pressure and flow at the engine end of one line, once every group has drawn.
fn branch_output(
    spec: &FeedSystemSpec,
    input: &FeedInput<'_>,
    branch: &Branch,
    branches: &[Branch],
    sources: &[Source],
) -> Result<FeedLineOutput, SystemsError> {
    if !branch.open {
        return Ok(FeedLineOutput {
            pressure_pa: 0.0,
            delivered_kg_s: 0.0,
        });
    }
    let mut group_pa = 0.0_f64;
    for (index, source) in sources.iter().enumerate() {
        let joined = branches
            .iter()
            .any(|other| other.group == branch.group && other.source == index);
        if joined && source.can_feed {
            let flow_kg_s = if input.dt_s > 0.0 {
                source.drawn_kg / input.dt_s
            } else {
                0.0
            };
            let pump_pa = best_pump_head_pa(spec, input, source.tank, flow_kg_s);
            group_pa = group_pa.max(source.head_pa + pump_pa);
        }
    }
    let delivered_kg_s = branch.asked_kg_s * branch.fraction;
    let loss_pa = branch.loss_pa_per_kg_s2 * delivered_kg_s * delivered_kg_s;
    Ok(FeedLineOutput {
        pressure_pa: check_finite("feed.pressure_pa", (group_pa - loss_pa).max(0.0))?,
        delivered_kg_s: check_finite("feed.delivered_kg_s", delivered_kg_s)?,
    })
}
