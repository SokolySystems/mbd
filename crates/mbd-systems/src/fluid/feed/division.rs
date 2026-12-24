//! How the lines of a feed divide what their engines ask among the tanks, and what
//! pressure that leaves at each engine. The rule is stated on `step_feed`.

use alloc::vec::Vec;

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
    /// Smallest index among the lines that open crossfeeds join to this one.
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
    /// Tanks at the same pressure that have not been asked yet, this one included.
    sharers: f64,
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

/// Gives every line the smallest index among the lines that open crossfeeds join it to.
///
/// One sweep carries the smallest index at least one crossfeed further, so as many
/// sweeps as there are lines settle any arrangement.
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
    }
    Ok(())
}

/// Puts the offers in the order they are asked: highest pressure first, tanks at the
/// same pressure in the order of their lines, each knowing how many share with it.
fn rank_offers(offers: &mut [Offer]) {
    offers.sort_by(|a, b| b.static_pa.total_cmp(&a.static_pa));
    let mut level_pa: Option<f64> = None;
    let mut sharers = 0.0;
    for offer in offers.iter_mut().rev() {
        if level_pa == Some(offer.static_pa) {
            sharers += 1.0;
        } else {
            sharers = 1.0;
            level_pa = Some(offer.static_pa);
        }
        offer.sharers = sharers;
    }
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
                sharers: 1.0,
            });
        }
    }
    let wanted_kg = asked_kg_s * dt_s;
    if wanted_kg <= 0.0 {
        return Ok(());
    }
    rank_offers(&mut offers);
    let mut left_kg = wanted_kg;
    for offer in &offers {
        let Some(source) = sources.get_mut(offer.source) else {
            continue;
        };
        let got_kg = network.withdraw_propellant(source.tank, left_kg / offer.sharers)?;
        source.drawn_kg += got_kg;
        left_kg -= got_kg;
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
