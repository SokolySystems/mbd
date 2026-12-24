//! One junction of the feed: the lines that meet there, the tanks that can feed it, and
//! the pressure at which those tanks give what the lines take.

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
    /// The next pressure above it that an `f64` holds, at which the tanks give too
    /// little. `None` when no tank reaches higher than the junction stands.
    pub(super) above_pa: Option<f64>,
    /// Fuel the tanks are to give in the step, kg.
    pub(super) wanted_kg: f64,
}

impl<'a> Junction<'a> {
    /// The junction of the lines whose group is led by line `leader`.
    pub(super) fn of_group(
        spec: &'a FeedSystemSpec,
        input: &'a FeedInput<'a>,
        branches: &[Branch],
        sources: &[Source],
        leader: usize,
    ) -> Self {
        let in_group = branches.iter().filter(|branch| branch.group == leader);
        let lines: Vec<Branch> = in_group.copied().collect();
        let mut tanks = Vec::new();
        for (index, source) in sources.iter().enumerate() {
            if source.usable_kg > 0.0 && lines.iter().any(|line| line.source == index) {
                tanks.push(*source);
            }
        }
        Self {
            spec,
            input,
            lines,
            tanks,
        }
    }

    /// Fuel the lines ask in the step, kg.
    pub(super) fn asked_kg(&self) -> f64 {
        let mut asked_kg = 0.0;
        for line in &self.lines {
            asked_kg += line.asked_kg_s * self.input.dt_s;
        }
        asked_kg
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

    /// Finds the pressure of the junction: the highest at which the tanks give what the
    /// lines ask, or all they hold if that is less.
    ///
    /// Above the highest pressure a tank reaches at no flow nothing is given, and at no
    /// pressure everything is. Between the two the pressures an `f64` holds are halved
    /// by their bit patterns, which are in the order of the pressures, until the highest
    /// that gives enough and the next above it are neighbours.
    pub(super) fn settle(&self) -> Result<Settled, SystemsError> {
        let wanted_kg = self.asked_kg().min(self.offered_kg(0.0));
        let mut top_pa = 0.0_f64;
        for tank in &self.tanks {
            top_pa = top_pa.max(tank.static_pa);
        }
        if self.offered_kg(top_pa) >= wanted_kg {
            return Ok(Settled {
                pressure_pa: top_pa,
                above_pa: None,
                wanted_kg,
            });
        }
        let mut enough = 0.0_f64.to_bits();
        let mut short = top_pa.to_bits();
        for _ in 0..HALVINGS {
            if short - enough <= 1 {
                break;
            }
            let middle = enough + (short - enough) / 2;
            if self.offered_kg(f64::from_bits(middle)) >= wanted_kg {
                enough = middle;
            } else {
                short = middle;
            }
        }
        if short - enough > 1 {
            return Err(SystemsError::Rejected {
                detail: alloc::format!("feed junction did not settle below {top_pa} Pa"),
            });
        }
        Ok(Settled {
            pressure_pa: f64::from_bits(enough),
            above_pa: Some(f64::from_bits(short)),
            wanted_kg,
        })
    }
}
