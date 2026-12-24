//! Fuel feed from tanks to engines: boost pumps, jet pumps, feed lines and crossfeeds.
//!
//! The model is quasi-steady and keeps no state of its own. Each step reads the tanks of
//! a [`FluidNetwork`], takes what the engines are given out of them, and reports the
//! pressure and the flow at the engine end of every line. Whether a pressure is low is
//! for the vehicle to judge.

mod division;
mod pumps;
mod sharing;

use alloc::vec::Vec;

pub use pumps::{BoostPumpSpec, JetPumpSpec};

use super::network::FluidNetwork;
use super::tank::TankId;
use crate::error::{SystemsError, check_finite, check_non_negative};

/// A line that takes fuel from one tank to one engine.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeedLineSpec {
    /// Identifier of the line.
    pub id: u16,
    /// Tank the line draws from.
    pub tank: TankId,
    /// Pressure lost per square of the flow delivered, Pa per (kg/s)².
    pub loss_pa_per_kg_s2: f64,
}

/// A valve that joins two lines upstream of their shut-off valves, so that the tank of
/// either can feed the engines of both. See [`step_feed`] for how the flow divides.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrossfeedSpec {
    /// One of the two lines joined.
    pub line_a: u16,
    /// The other line joined.
    pub line_b: u16,
}

/// What one engine asks of its line during a step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeedDemand {
    /// Line the engine is fed by.
    pub line: u16,
    /// Flow the engine asks, kg/s.
    pub kg_s: f64,
    /// Whether the shut-off valve at the engine end of the line is open.
    pub shutoff_open: bool,
}

/// What one line gives at its engine end.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeedLineOutput {
    /// Pressure at the engine, Pa.
    pub pressure_pa: f64,
    /// Flow delivered to the engine, kg/s.
    pub delivered_kg_s: f64,
}

/// The feed arrangement of a vehicle: its lines, the pumps in their tanks and the
/// crossfeeds between the lines.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FeedSystemSpec {
    /// Feed lines; [`step_feed`] reports in this order.
    pub lines: Vec<FeedLineSpec>,
    /// Electric pumps in the tanks.
    pub boost_pumps: Vec<BoostPumpSpec>,
    /// Jet pumps in the tanks.
    pub jet_pumps: Vec<JetPumpSpec>,
    /// Crossfeeds between lines.
    pub crossfeeds: Vec<CrossfeedSpec>,
}

impl FeedSystemSpec {
    /// Validates every figure, that line identifiers are unique, and that each crossfeed
    /// joins two different lines that exist.
    pub fn validate(&self) -> Result<(), SystemsError> {
        for (index, line) in self.lines.iter().enumerate() {
            check_non_negative("feed_line.loss_pa_per_kg_s2", line.loss_pa_per_kg_s2)?;
            if self.lines.iter().take(index).any(|seen| seen.id == line.id) {
                return Err(SystemsError::DuplicateId {
                    kind: "feed line",
                    id: alloc::format!("{}", line.id),
                });
            }
        }
        for pump in &self.boost_pumps {
            pump.validate()?;
        }
        for pump in &self.jet_pumps {
            pump.validate()?;
        }
        for crossfeed in &self.crossfeeds {
            if crossfeed.line_a == crossfeed.line_b {
                return Err(SystemsError::InvalidConfig {
                    detail: alloc::format!(
                        "crossfeed joins feed line {} to itself",
                        crossfeed.line_a
                    ),
                });
            }
            self.find_line(crossfeed.line_a)?;
            self.find_line(crossfeed.line_b)?;
        }
        Ok(())
    }

    /// Position and specification of line `id`.
    fn find_line(&self, id: u16) -> Result<(usize, &FeedLineSpec), SystemsError> {
        self.lines
            .iter()
            .enumerate()
            .find(|(_, line)| line.id == id)
            .ok_or_else(|| SystemsError::UnknownId {
                kind: "feed line",
                id: alloc::format!("{id}"),
            })
    }
}

/// What the caller gives for one step of the feed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeedInput<'a> {
    /// What each engine asks. A line that no demand names has its shut-off valve closed.
    pub demands: &'a [FeedDemand],
    /// Voltage at each boost pump, V, in the order of [`FeedSystemSpec::boost_pumps`]:
    /// the voltage of its bus, or zero while its switch is open.
    pub boost_bus_v: &'a [f64],
    /// Motive flow through each jet pump, kg/s, in the order of
    /// [`FeedSystemSpec::jet_pumps`].
    pub jet_motive_kg_s: &'a [f64],
    /// Whether each crossfeed valve is open, in the order of
    /// [`FeedSystemSpec::crossfeeds`].
    pub crossfeed_open: &'a [bool],
    /// Duration of the step, s.
    pub dt_s: f64,
}

/// Feeds every line for `input.dt_s` and takes what is delivered out of the tanks.
///
/// Lines that draw from the same tank share its fuel, and so do lines joined by an open
/// crossfeed: all lines that share fuel in this way form one group. For each group, in
/// the order of its first line:
///
/// 1. What the group asks is the sum of the demands behind open shut-off valves.
/// 2. Its tanks that can feed (usable fuel over a covered outlet when the step begins)
///    are ranked by their pressure at no flow, which is the tank pressure plus the best
///    pump head there. The highest is asked for everything. Tanks at exactly the same
///    pressure share equally, and what one of them does not hold comes in equal shares
///    from the others at that pressure. What they do not hold together is asked of the
///    tanks at the next pressure.
/// 3. Every line of the group receives the same share of its demand: all of it while
///    the tanks give all that was asked.
///
/// Fuel leaves the tanks through [`FluidNetwork::withdraw_propellant`] alone, so the
/// tank masses fall by exactly what the lines deliver.
///
/// The pressure of a group is the best of the pressures of its tanks that can feed,
/// each being the tank pressure plus the best head of the pumps in that tank at the
/// flow the tank gives. A line's pressure at the engine is the pressure of its group
/// less `loss_pa_per_kg_s2` times the square of the flow it delivers, and never below
/// zero. Behind a closed shut-off valve, or with no tank that can feed, both the
/// pressure and the flow are zero. A step of no duration delivers nothing.
///
/// Outputs are in the order of [`FeedSystemSpec::lines`].
pub fn step_feed(
    spec: &FeedSystemSpec,
    network: &mut FluidNetwork,
    input: &FeedInput<'_>,
) -> Result<Vec<FeedLineOutput>, SystemsError> {
    spec.validate()?;
    check_input(spec, network, input)?;
    division::feed_lines(spec, network, input)
}

fn check_count(what: &'static str, given: usize, wanted: usize) -> Result<(), SystemsError> {
    if given == wanted {
        Ok(())
    } else {
        Err(SystemsError::InvalidConfig {
            detail: alloc::format!("feed step was given {given} {what} for {wanted}"),
        })
    }
}

/// Refuses bad input before any tank is touched.
fn check_input(
    spec: &FeedSystemSpec,
    network: &FluidNetwork,
    input: &FeedInput<'_>,
) -> Result<(), SystemsError> {
    check_non_negative("feed.dt_s", input.dt_s)?;
    let pumps = spec.boost_pumps.len();
    check_count("boost pump voltages", input.boost_bus_v.len(), pumps)?;
    let jets = spec.jet_pumps.len();
    check_count("jet pump motive flows", input.jet_motive_kg_s.len(), jets)?;
    let valves = spec.crossfeeds.len();
    check_count("crossfeed positions", input.crossfeed_open.len(), valves)?;
    for (pump, &bus_v) in spec.boost_pumps.iter().zip(input.boost_bus_v) {
        network.tank_spec(pump.tank)?;
        check_finite("feed.boost_bus_v", bus_v)?;
    }
    for (pump, &motive_kg_s) in spec.jet_pumps.iter().zip(input.jet_motive_kg_s) {
        network.tank_spec(pump.tank)?;
        check_non_negative("feed.jet_motive_kg_s", motive_kg_s)?;
    }
    let mut asked_kg_s = 0.0;
    for (index, demand) in input.demands.iter().enumerate() {
        spec.find_line(demand.line)?;
        asked_kg_s += check_non_negative("feed_demand.kg_s", demand.kg_s)?;
        check_finite("feed_demand.kg_s", asked_kg_s)?;
        check_finite("feed_demand.kg", asked_kg_s * input.dt_s)?;
        let mut earlier = input.demands.iter().take(index);
        if earlier.any(|seen| seen.line == demand.line) {
            return Err(SystemsError::DuplicateId {
                kind: "feed demand",
                id: alloc::format!("{}", demand.line),
            });
        }
    }
    for crossfeed in &spec.crossfeeds {
        let (_, line_a) = spec.find_line(crossfeed.line_a)?;
        let (_, line_b) = spec.find_line(crossfeed.line_b)?;
        if network.tank_spec(line_a.tank)?.species != network.tank_spec(line_b.tank)?.species {
            return Err(SystemsError::SpeciesMismatch {
                from: alloc::format!("{}", line_a.tank.0),
                to: alloc::format!("{}", line_b.tank.0),
            });
        }
    }
    Ok(())
}
