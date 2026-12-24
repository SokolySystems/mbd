//! One junction of the feed: the lines that meet there, the tanks that can feed it, and
//! the pressure at which those tanks give what the lines carry.

use alloc::vec::Vec;

use super::division::{Branch, Source};
use super::{FeedInput, FeedSystemSpec};
use crate::error::SystemsError;

/// Halvings that bring any two pressures down to neighbours: one for each bit of an `f64`.
const HALVINGS: u32 = 64;

/// The lines that share fuel and the tanks that can give it to them during one step.
pub(super) struct Junction<'a> {
    spec: &'a FeedSystemSpec,
    input: &'a FeedInput<'a>,
    /// Lines that meet at the junction.
    pub(super) lines: Vec<Branch>,
    /// Tanks of those lines that can feed.
    pub(super) tanks: Vec<Source>,
}

/// Where a junction settled.
pub(super) struct Settled {
    /// Pressure of the junction, Pa.
    pub(super) pressure_pa: f64,
    /// What sets the flow through the junction there.
    pub(super) limit: Limit,
}

/// What sets the flow through a settled junction.
pub(super) enum Limit {
    /// The lines: the tanks can give all that they carry.
    Lines {
        /// Fuel the lines carry in the step at the pressure of the junction, kg.
        wanted_kg: f64,
        /// The next pressure above it that an `f64` holds, at which the tanks give less
        /// than the lines carry. `None` when no tank reaches higher than the junction
        /// stands.
        above_pa: Option<f64>,
    },
    /// The tanks: each gives all that it offers at the pressure of the junction.
    Tanks {
        /// The next pressure above it that an `f64` holds, when the tanks run dry and
        /// hold no less than the lines carry at the one and no more than they carry at
        /// the other. `None` when lines without loss hold the junction where it stands
        /// and share what the others leave.
        above_pa: Option<f64>,
    },
}

/// Whether `line` holds a junction at `pressure_pa`: it loses nothing and its engine draws
/// down to exactly that pressure. It carries anything there up to what is asked, and
/// nothing below.
fn holds_at(line: &Branch, pressure_pa: f64) -> bool {
    line.loss_pa_per_kg_s2 <= 0.0 && line.least_pa == pressure_pa
}

impl<'a> Junction<'a> {
    /// The junction of the lines whose group is led by line `leader`.
    ///
    /// Its lines and its tanks are kept in the order of their identifiers. Every sum
    /// over them is taken in that order, so the order in which an arrangement lists its
    /// lines does not reach the last bit of a result.
    pub(super) fn of_group(
        spec: &'a FeedSystemSpec,
        input: &'a FeedInput<'a>,
        branches: &[Branch],
        sources: &[Source],
        leader: usize,
    ) -> Self {
        let in_group = branches.iter().filter(|branch| branch.group == leader);
        let mut lines: Vec<Branch> = in_group.copied().collect();
        lines.sort_by_key(|line| line.id);
        let mut tanks = Vec::new();
        for (index, source) in sources.iter().enumerate() {
            if source.usable_kg > 0.0 && lines.iter().any(|line| line.source == index) {
                tanks.push(*source);
            }
        }
        tanks.sort_by_key(|tank| tank.tank);
        Self {
            spec,
            input,
            lines,
            tanks,
        }
    }

    /// Flow `line` carries with its junction at `pressure_pa`, kg/s: what its engine
    /// asks, but no more than that pressure pushes through the line's loss against the
    /// least pressure at the engine, and nothing when it stands below that.
    fn carried_kg_s(line: &Branch, pressure_pa: f64) -> f64 {
        if pressure_pa < line.least_pa {
            0.0
        } else if line.loss_pa_per_kg_s2 > 0.0 {
            let push_pa = pressure_pa - line.least_pa;
            let most_kg_s = libm::sqrt(push_pa / line.loss_pa_per_kg_s2);
            line.asked_kg_s.min(most_kg_s)
        } else {
            line.asked_kg_s
        }
    }

    /// Flow `line` carries before the lines that hold the junction at `pressure_pa` get
    /// any, kg/s: nothing if it is one of them.
    fn carried_first_kg_s(line: &Branch, pressure_pa: f64) -> f64 {
        if holds_at(line, pressure_pa) {
            0.0
        } else {
            Self::carried_kg_s(line, pressure_pa)
        }
    }

    /// Fuel the lines carry together in the step, kg, when each carries `flow_kg_s`.
    fn sum_kg(&self, flow_kg_s: impl Fn(&Branch) -> f64) -> f64 {
        let mut sum_kg = 0.0;
        for line in &self.lines {
            sum_kg += flow_kg_s(line) * self.input.dt_s;
        }
        sum_kg
    }

    /// Fuel the lines carry together in the step with the junction at `pressure_pa`,
    /// kg. It never falls as the pressure rises.
    fn carried_kg(&self, pressure_pa: f64) -> f64 {
        self.sum_kg(|line| Self::carried_kg_s(line, pressure_pa))
    }

    /// Flow each line gets when the tanks of the junction settled at `at` gave
    /// `given_kg` in the step, kg/s, in the order of the lines.
    ///
    /// Each line gets the least it carries there and the same part of what it can carry
    /// on top of that, so that together they get what the tanks gave.
    pub(super) fn flows_kg_s(&self, at: &Settled, given_kg: f64) -> Vec<f64> {
        let least_kg_s = |line: &Branch| match at.limit {
            Limit::Lines { .. } => 0.0,
            Limit::Tanks { above_pa: Some(_) } => Self::carried_kg_s(line, at.pressure_pa),
            Limit::Tanks { above_pa: None } => Self::carried_first_kg_s(line, at.pressure_pa),
        };
        let most_kg_s = |line: &Branch| match at.limit {
            Limit::Tanks {
                above_pa: Some(above_pa),
            } => Self::carried_first_kg_s(line, above_pa),
            _ => Self::carried_kg_s(line, at.pressure_pa),
        };
        let least_kg = self.sum_kg(least_kg_s);
        let most_kg = self.sum_kg(most_kg_s);
        let part = if given_kg < most_kg {
            ((given_kg - least_kg) / (most_kg - least_kg)).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let flow_kg_s = |line| least_kg_s(line) + part * (most_kg_s(line) - least_kg_s(line));
        self.lines.iter().map(flow_kg_s).collect()
    }

    /// Fuel `tank` gives in the step with the junction at `pressure_pa`, kg.
    ///
    /// All it has while the junction is no higher than the tank's pressure with the head
    /// that does not fall with flow. Above that, the flow at which the best boost pump
    /// has fallen to the junction's pressure: none once the junction is above them all.
    pub(super) fn offer_kg(&self, tank: &Source, pressure_pa: f64) -> f64 {
        if pressure_pa <= tank.floor_pa {
            return tank.usable_kg;
        }
        let head_pa = pressure_pa - tank.tank_pa;
        let mut flow_kg_s = 0.0_f64;
        let pumps = self.spec.boost_pumps.iter().zip(self.input.boost_bus_v);
        for (pump, &bus_v) in pumps.filter(|(pump, _)| pump.tank == tank.tank) {
            flow_kg_s = flow_kg_s.max(pump.flow_at_head_kg_s(bus_v, head_pa));
        }
        (flow_kg_s * self.input.dt_s).min(tank.usable_kg)
    }

    /// Fuel the tanks give together in the step with the junction at `pressure_pa`, kg.
    /// It never rises with the pressure.
    fn offered_kg(&self, pressure_pa: f64) -> f64 {
        let mut offered_kg = 0.0;
        for tank in &self.tanks {
            offered_kg += self.offer_kg(tank, pressure_pa);
        }
        offered_kg
    }

    /// Whether the tanks give at least what the lines carry with the junction at
    /// `pressure_pa`. Once this fails it fails at every higher pressure.
    fn covers(&self, pressure_pa: f64) -> bool {
        self.offered_kg(pressure_pa) >= self.carried_kg(pressure_pa)
    }

    /// Whether every tank that gives anything with the junction at `pressure_pa` gives
    /// all it holds.
    fn empties_at(&self, pressure_pa: f64) -> bool {
        self.tanks.iter().all(|tank| {
            let offer_kg = self.offer_kg(tank, pressure_pa);
            offer_kg <= 0.0 || offer_kg >= tank.usable_kg
        })
    }

    /// The junction at `pressure_pa` with its lines setting the flow, and `above_pa` the
    /// next pressure up if the tanks reach that far.
    fn set_by_lines(&self, pressure_pa: f64, above_pa: Option<f64>) -> Settled {
        let wanted_kg = self.carried_kg(pressure_pa);
        Settled {
            pressure_pa,
            limit: Limit::Lines {
                wanted_kg,
                above_pa,
            },
        }
    }

    /// Finds the pressure of the junction: the highest at which the tanks give what the
    /// lines carry.
    ///
    /// No tank reaches above the highest pressure one of them has at no flow. If the
    /// lines carry more than the tanks give even at no pressure, which only lines
    /// without loss can, the junction has none. Between the two the pressures an `f64`
    /// holds are halved by their bit patterns, which are in the order of the pressures,
    /// until the highest that is covered and the next above it are neighbours. What the
    /// lines carry jumps up from the one to the other where a line without loss begins to
    /// carry. The junction then stands where it does, if the tanks still give all that
    /// the other lines carry there.
    ///
    /// Near a least pressure what a line carries climbs steeply, and two neighbouring
    /// pressures can be far more than rounding apart in fuel. What tanks that run dry
    /// hold lies between the two, and they give that and not the lesser.
    pub(super) fn settle(&self) -> Result<Settled, SystemsError> {
        let mut top_pa = 0.0_f64;
        for tank in &self.tanks {
            top_pa = top_pa.max(tank.static_pa);
        }
        if self.covers(top_pa) {
            return Ok(self.set_by_lines(top_pa, None));
        }
        if !self.covers(0.0) {
            return Ok(Settled {
                pressure_pa: 0.0,
                limit: Limit::Tanks { above_pa: None },
            });
        }
        let mut covered = 0.0_f64.to_bits();
        let mut short = top_pa.to_bits();
        for _ in 0..HALVINGS {
            if short - covered <= 1 {
                break;
            }
            let middle = covered + (short - covered) / 2;
            if self.covers(f64::from_bits(middle)) {
                covered = middle;
            } else {
                short = middle;
            }
        }
        if short - covered > 1 {
            return Err(SystemsError::Rejected {
                detail: alloc::format!("feed junction did not settle below {top_pa} Pa"),
            });
        }
        let (covered_pa, short_pa) = (f64::from_bits(covered), f64::from_bits(short));
        let first_kg = self.sum_kg(|line| Self::carried_first_kg_s(line, short_pa));
        if self.offered_kg(short_pa) >= first_kg {
            return Ok(Settled {
                pressure_pa: short_pa,
                limit: Limit::Tanks { above_pa: None },
            });
        }
        if self.empties_at(covered_pa) && self.offered_kg(covered_pa) <= first_kg {
            return Ok(Settled {
                pressure_pa: covered_pa,
                limit: Limit::Tanks {
                    above_pa: Some(short_pa),
                },
            });
        }
        Ok(self.set_by_lines(covered_pa, Some(short_pa)))
    }
}
