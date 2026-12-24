//! Fuel feed from tanks to engines: boost pumps, jet pumps, feed lines and crossfeeds.
//!
//! The model is quasi-steady and keeps no state of its own. Each step reads the tanks of
//! a [`FluidNetwork`], takes what the engines are given out of them, and reports the
//! pressure and the flow at the engine end of every line. Whether a pressure is low is
//! for the vehicle to judge.

mod division;
mod junction;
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
/// either can feed the engines of both. Open, it loses no pressure. See [`step_feed`]
/// for how the flow divides.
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
    /// The lowest pressure the engine draws its end of the line down to, Pa: absolute,
    /// as the pressures in the tanks are. Fuel comes to the engine only while more than
    /// this pushes it, and an engine that is short of fuel stands at it, or lower where
    /// less than this pushes. Zero is an engine that draws its end down to nothing.
    ///
    /// While the tanks give less than their engines ask, the engine with the lower least
    /// pressure is fed first, up to what its line lets through, and the others get the
    /// rest. So give each engine the pressure it really stops at, and engines of one kind
    /// the same: a zero left in beside a real value can put the other engine out.
    pub least_inlet_abs_pa: f64,
}

/// What one line gives at its engine end.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeedLineOutput {
    /// Pressure at the engine, Pa: absolute, as the pressures in the tanks are. It is
    /// never more than what feeds the line has.
    ///
    /// An engine that gets all it asks through an open valve, be it nothing, while a tank
    /// can feed its junction, stands at the pressure of the junction less what the line
    /// loses at that flow.
    ///
    /// Any other engine is shown the lower of two pressures: one that gets less than it
    /// asks, one behind a closed valve, and every one that no tank can feed, whether it
    /// asks for fuel or not.
    ///
    /// - [`FeedDemand::least_inlet_abs_pa`], where what feeds the line has at least that:
    ///   the engine has drawn its end down to it and draws it no lower;
    /// - the pressure of what feeds the line, where that is below the least pressure of
    ///   the engine: it cannot hold the end up to it. This is the pressure of the
    ///   junction or, when no tank can feed it, the highest pressure in its tanks, since
    ///   a pump that finds no fuel adds nothing.
    ///
    /// Behind a closed valve, or with no tank that can feed, the end of the line may
    /// stand higher for as long as the engine draws nothing from it. The feed keeps no
    /// memory of that and shows the pressure the end can be drawn down to.
    pub pressure_pa: f64,
    /// Flow delivered to the engine, kg/s: never more than is asked.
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
    /// What each engine asks. A line that no demand names has its shut-off valve closed
    /// and is shown no pressure.
    pub demands: &'a [FeedDemand],
    /// Voltage at each boost pump, V, in the order of [`FeedSystemSpec::boost_pumps`]:
    /// the voltage of its bus, or zero while its switch is open.
    pub boost_bus_v: &'a [f64],
    /// Motive flow through each jet pump, kg/s, in the order of
    /// [`FeedSystemSpec::jet_pumps`]. The feed takes the pump's pressure from it and
    /// moves none of it: see [`JetPumpSpec`].
    pub jet_motive_kg_s: &'a [f64],
    /// Whether each crossfeed valve is open, in the order of
    /// [`FeedSystemSpec::crossfeeds`].
    pub crossfeed_open: &'a [bool],
    /// Duration of the step, s.
    pub dt_s: f64,
}

/// Feeds every line for `input.dt_s` and takes what is delivered out of the tanks.
///
/// Lines that draw from the same tank meet at that tank, and an open crossfeed joins its
/// two lines without loss. All lines that share fuel in this way hang on one junction,
/// which has one pressure. For each junction:
///
/// 1. A line behind an open shut-off valve carries what its engine asks, but no more
///    than the pressure of the junction pushes through it against the least pressure at
///    that engine ([`FeedDemand::least_inlet_abs_pa`]): the flow at which
///    `loss_pa_per_kg_s2` times its square is the difference of the two. A junction
///    below that pressure pushes nothing, and no fuel comes back from the engine.
/// 2. Each of its tanks that can feed (usable fuel over a covered outlet when the step
///    begins) pushes with the tank pressure plus the best head of the pumps in it at the
///    flow the tank gives. The junction takes the highest pressure at which its tanks
///    together give what the lines carry:
///    - a tank that stands below that pressure even at no flow gives nothing. A check
///      valve at every tank is assumed, so no fuel flows back into a tank;
///    - a tank whose best pump head falls with the flow gives the flow at which it has
///      fallen to that pressure;
///    - tanks that stand at exactly that pressure whatever they give (no pump running,
///      or a head that does not fall with the flow) share equally what the others
///      leave, and what one of them does not hold comes in equal shares from the rest.
/// 3. A tank gives no more than it holds. When the tanks hold less than the lines
///    would carry, the pressure of the junction falls until the lines carry what the
///    tanks hold. A tank that runs dry in the step is left with nothing to give, not
///    with a trace that would let it count as able to feed.
///
/// So an engine gets less than it asks when its junction cannot push that much through
/// its line, as with a pump switched off, or when the tanks do not hold it. Either way
/// that engine stands at its least pressure, or at the junction's if that is lower.
///
/// A line without loss carries all that is asked at any pressure from the least one of
/// its engine up. When the tanks cannot give that much at that least pressure, the
/// junction stands at it: each tank gives what it does against it and no more, the other
/// lines carry what it pushes through them, and the lines without loss that end there
/// share the rest, each by what it asks. With different least pressures on lines without
/// loss the engine with the lower one is served first; one pascal of difference is
/// enough.
///
/// Every pressure here is absolute, in the tanks, at the junctions and at the engines.
///
/// Fuel leaves the tanks through [`FluidNetwork::withdraw_propellant`] alone, and the
/// lines deliver what the tanks gave. No fuel enters a tank: the motive flow of a jet
/// pump is not moved, see [`JetPumpSpec`]. Every junction settles before any tank is
/// touched.
///
/// Behind a closed shut-off valve, or with no tank that can feed, the flow is zero.
/// [`FeedLineOutput::pressure_pa`] says what pressure each engine is shown. A step of no
/// duration delivers nothing.
///
/// Outputs are in the order of [`FeedSystemSpec::lines`]. What a line is given and what
/// a tank is left with do not depend on that order, nor on the order of the pumps, the
/// crossfeeds, the demands or the tanks of the network, to the last bit: every sum is
/// taken in the order of the line and tank identifiers.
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
        let least_pa = demand.least_inlet_abs_pa;
        check_non_negative("feed_demand.least_inlet_abs_pa", least_pa)?;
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
