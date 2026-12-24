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
    /// The next pressure above it that an `f64` holds, at which the tanks give less
    /// than the lines carry. `None` when no tank reaches higher than the junction
    /// stands, and when the tanks give too little at any pressure.
    pub(super) above_pa: Option<f64>,
    /// Fuel the lines carry in the step at that pressure, kg.
    pub(super) wanted_kg: f64,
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
    /// asks, but no more than that pressure pushes through the line's loss.
    pub(super) fn carried_kg_s(line: &Branch, pressure_pa: f64) -> f64 {
        if line.loss_pa_per_kg_s2 > 0.0 {
            let most_kg_s = libm::sqrt(pressure_pa / line.loss_pa_per_kg_s2);
            line.asked_kg_s.min(most_kg_s)
        } else {
            line.asked_kg_s
        }
    }

    /// Fuel the lines carry together in the step with the junction at `pressure_pa`,
    /// kg. It never falls as the pressure rises.
    fn carried_kg(&self, pressure_pa: f64) -> f64 {
        let mut carried_kg = 0.0;
        for line in &self.lines {
            carried_kg += Self::carried_kg_s(line, pressure_pa) * self.input.dt_s;
        }
        carried_kg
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

    /// The junction at `pressure_pa`, with `above_pa` the next pressure up if the tanks
    /// reach that far.
    fn settled_at(&self, pressure_pa: f64, above_pa: Option<f64>) -> Settled {
        Settled {
            pressure_pa,
            above_pa,
            wanted_kg: self.carried_kg(pressure_pa),
        }
    }

    /// Finds the pressure of the junction: the highest at which the tanks give what the
    /// lines carry.
    ///
    /// No tank reaches above the highest pressure one of them has at no flow. If the
    /// lines carry more than the tanks give even at no pressure, which only lines
    /// without loss can, the junction has none. Between the two the pressures an `f64`
    /// holds are halved by their bit patterns, which are in the order of the pressures,
    /// until the highest that is covered and the next above it are neighbours.
    pub(super) fn settle(&self) -> Result<Settled, SystemsError> {
        let mut top_pa = 0.0_f64;
        for tank in &self.tanks {
            top_pa = top_pa.max(tank.static_pa);
        }
        if self.covers(top_pa) {
            return Ok(self.settled_at(top_pa, None));
        }
        if !self.covers(0.0) {
            return Ok(self.settled_at(0.0, None));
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
        Ok(self.settled_at(f64::from_bits(covered), Some(f64::from_bits(short))))
    }
}
