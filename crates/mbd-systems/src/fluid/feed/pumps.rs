use mbd_core::ComponentId;

use crate::error::{SystemsError, check_non_negative, check_positive};
use crate::fluid::TankId;

/// An electric pump standing in a tank, serving every line that draws from that tank.
///
/// It runs while the voltage at its terminals is at or above `least_v`. Running, it adds
/// `shutoff_pa * (1 - (flow / rated_kg_s)^2)`: its shut-off pressure at no flow, falling
/// to nothing at its rated flow and beyond.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoostPumpSpec {
    /// Component that carries the pump and draws its current.
    pub component: ComponentId,
    /// Tank the pump stands in.
    pub tank: TankId,
    /// Pressure added at no flow, Pa.
    pub shutoff_pa: f64,
    /// Flow at which the pump adds nothing any more, kg/s.
    pub rated_kg_s: f64,
    /// Least voltage at which the pump runs, V.
    pub least_v: f64,
    /// Current drawn while running, A.
    pub draw_a: f64,
}

impl BoostPumpSpec {
    /// Validates the pump's figures.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_non_negative("boost_pump.shutoff_pa", self.shutoff_pa)?;
        check_positive("boost_pump.rated_kg_s", self.rated_kg_s)?;
        check_positive("boost_pump.least_v", self.least_v)?;
        check_non_negative("boost_pump.draw_a", self.draw_a)?;
        Ok(())
    }

    /// Whether the pump runs with `bus_v` at its terminals.
    pub fn runs(&self, bus_v: f64) -> bool {
        bus_v >= self.least_v
    }

    /// Pressure the pump adds at `flow_kg_s` with `bus_v` at its terminals, Pa.
    pub fn head_pa(&self, bus_v: f64, flow_kg_s: f64) -> f64 {
        if !self.runs(bus_v) {
            return 0.0;
        }
        let ratio = flow_kg_s / self.rated_kg_s;
        (self.shutoff_pa * (1.0 - ratio * ratio)).max(0.0)
    }

    /// Most flow at which the pump still adds `head_pa`, a pressure above zero, with
    /// `bus_v` at its terminals, kg/s: [`Self::head_pa`] read the other way. None if
    /// the pump does not run or never adds that much.
    pub(super) fn flow_at_head_kg_s(&self, bus_v: f64, head_pa: f64) -> f64 {
        if !self.runs(bus_v) || self.shutoff_pa <= 0.0 {
            return 0.0;
        }
        let spare = 1.0 - head_pa / self.shutoff_pa;
        if spare > 0.0 {
            self.rated_kg_s * libm::sqrt(spare)
        } else {
            0.0
        }
    }

    /// Current the pump draws with `bus_v` at its terminals, A.
    pub fn current_a(&self, bus_v: f64) -> f64 {
        if self.runs(bus_v) { self.draw_a } else { 0.0 }
    }
}

/// A pump with no moving part, standing in a tank and worked by fuel that the engine
/// sends back to that tank.
///
/// It adds `motive_gain` times the motive flow, up to `shutoff_pa`.
///
/// The feed moves no motive fuel: it takes that fuel to come out of the tank it
/// returns to. That holds while the engine that sends it back is fed from this tank
/// alone. While an open crossfeed lets another tank feed that engine, the motive fuel
/// leaves that other tank and ends in this one, and the feed does not show it. The
/// caller then has to move that much fuel between the two tanks, for instance with a
/// transfer line of the network.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JetPumpSpec {
    /// Tank the pump stands in.
    pub tank: TankId,
    /// Pressure added per unit of motive flow, Pa per kg/s.
    pub motive_gain: f64,
    /// Most pressure the pump adds, Pa.
    pub shutoff_pa: f64,
}

impl JetPumpSpec {
    /// Validates the pump's figures.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_non_negative("jet_pump.motive_gain", self.motive_gain)?;
        check_non_negative("jet_pump.shutoff_pa", self.shutoff_pa)?;
        Ok(())
    }

    /// Pressure the pump adds with `motive_kg_s` coming back from the engine, Pa.
    pub fn head_pa(&self, motive_kg_s: f64) -> f64 {
        let head_pa = self.motive_gain * motive_kg_s;
        if head_pa > 0.0 {
            head_pa.min(self.shutoff_pa)
        } else {
            0.0
        }
    }
}
