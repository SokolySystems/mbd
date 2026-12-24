use crate::error::{SystemsError, check_finite, check_non_negative, check_positive};

/// Least share of its pre-charge volume that the gas of an accumulator is squeezed to.
///
/// Oil is refused beyond this point, so the gas volume never reaches zero and the
/// pressure stays finite.
const LEAST_GAS_SHARE: f64 = 0.01;

/// Pressure of a gas compressed or expanded along a polytrope, Pa.
///
/// The gas held `start_pa` in `start_volume_m3` and now fills `volume_m3`:
/// `start_pa * (start_volume_m3 / volume_m3)^polytropic`. An exponent of 1 keeps the
/// temperature, the ratio of specific heats exchanges no heat. Returns 0.0 when either
/// volume is not above zero.
pub fn polytropic_pressure_pa(
    start_pa: f64,
    start_volume_m3: f64,
    volume_m3: f64,
    polytropic: f64,
) -> f64 {
    if start_volume_m3 > 0.0 && volume_m3 > 0.0 {
        start_pa * libm::pow(start_volume_m3 / volume_m3, polytropic)
    } else {
        0.0
    }
}

/// A gas-charged accumulator: a volume of gas that oil is pumped against.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccumulatorSpec {
    /// Volume of the gas with no oil in the accumulator, m³.
    pub gas_volume_m3: f64,
    /// Pressure of the gas with no oil in the accumulator, Pa.
    pub precharge_pa: f64,
    /// Polytropic exponent of the gas, from 1 (slow, at constant temperature) to 2.
    pub polytropic: f64,
}

impl AccumulatorSpec {
    /// Validates the accumulator's figures.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("accumulator.gas_volume_m3", self.gas_volume_m3)?;
        check_positive("accumulator.precharge_pa", self.precharge_pa)?;
        if !self.polytropic.is_finite() || !(1.0..=2.0).contains(&self.polytropic) {
            return Err(SystemsError::InvalidParameter {
                field: "accumulator.polytropic",
                value: self.polytropic,
            });
        }
        Ok(())
    }

    /// Most oil the accumulator takes, m³: all of its gas volume but one hundredth.
    pub fn oil_capacity_m3(&self) -> f64 {
        self.gas_volume_m3 * (1.0 - LEAST_GAS_SHARE)
    }

    /// Oil the accumulator holds when the pressure on its oil side is `pressure_pa`, m³.
    ///
    /// Nothing at or below the pre-charge, where the gas keeps the oil out, and no more
    /// than its capacity.
    pub fn oil_at_pressure_m3(&self, pressure_pa: f64) -> f64 {
        if pressure_pa > self.precharge_pa {
            let gas_share = libm::pow(self.precharge_pa / pressure_pa, 1.0 / self.polytropic);
            (self.gas_volume_m3 * (1.0 - gas_share)).min(self.oil_capacity_m3())
        } else {
            0.0
        }
    }
}

/// Oil stored in an accumulator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccumulatorState {
    /// Oil in the accumulator, m³.
    pub oil_m3: f64,
}

/// Pressure on the oil side of an accumulator, Pa: what it supplies to its users.
///
/// While the accumulator stores oil, the oil is at the pressure of the gas,
/// [`accumulator_gas_pressure_pa`], which is above the pre-charge. With no oil left the
/// gas rests on its stop and bears on nothing: the oil side is at 0.0 and nothing can
/// be drawn, whatever the pre-charge. So pressure and oil agree at every fill: there
/// is pressure where there is oil to draw, and
/// [`AccumulatorSpec::oil_at_pressure_m3`] gives the oil back from the pressure. That
/// holds for the least oil an `f64` can tell from none: a remainder left by rounding
/// shows the pre-charge until it is drawn.
///
/// The pressure of an empty accumulator is not that of a line which a pump still feeds.
/// There the pump and the user settle it between them, somewhere below the pre-charge,
/// at the pressure where the user takes what the pump gives, and no oil enters the
/// accumulator. A host with a pump beside an accumulator has to find that pressure
/// itself. If it read this one, a user that takes more than the pump gives would see
/// zero in one step and, once it had stopped drawing, the pre-charge in the next.
///
/// Oil outside what the accumulator can hold is read as the nearest it can hold, and a
/// specification that [`AccumulatorSpec::validate`] refuses gives 0.0.
pub fn accumulator_pressure_pa(spec: &AccumulatorSpec, state: &AccumulatorState) -> f64 {
    if state.oil_m3 > 0.0 {
        accumulator_gas_pressure_pa(spec, state)
    } else {
        0.0
    }
}

/// Pressure of the gas of an accumulator from the oil it stores, Pa.
///
/// The oil takes its volume from the gas, which follows [`polytropic_pressure_pa`] from
/// the pre-charge. With no oil the gas is at its pre-charge. This is the pressure oil
/// has to be pumped against to enter, and what a gauge on the gas side shows; the oil
/// side shows [`accumulator_pressure_pa`]. Oil outside what the accumulator can hold is
/// read as the nearest it can hold, and a specification that
/// [`AccumulatorSpec::validate`] refuses gives 0.0.
pub fn accumulator_gas_pressure_pa(spec: &AccumulatorSpec, state: &AccumulatorState) -> f64 {
    if spec.validate().is_err() {
        return 0.0;
    }
    let capacity_m3 = spec.oil_capacity_m3();
    let oil_m3 = if state.oil_m3 > capacity_m3 {
        capacity_m3
    } else if state.oil_m3 > 0.0 {
        state.oil_m3
    } else {
        0.0
    };
    polytropic_pressure_pa(
        spec.precharge_pa,
        spec.gas_volume_m3,
        spec.gas_volume_m3 - oil_m3,
        spec.polytropic,
    )
}

/// Pumps oil into an accumulator, or draws oil from it, for `dt_s`.
///
/// `flow_in_m3_s` is positive into the accumulator and negative out of it. The
/// accumulator takes no oil beyond [`AccumulatorSpec::oil_capacity_m3`] and gives no
/// more than it holds. Returns the flow it actually took over the step, m³/s, with the
/// same sign: less than was asked when it became full or ran empty in the step.
///
/// An accumulator that has run empty gives nothing more, and
/// [`accumulator_pressure_pa`] is zero from then until oil is pumped in again. A user
/// that draws from it sees its supply fail in the flow it is given and in the pressure.
pub fn step_accumulator(
    spec: &AccumulatorSpec,
    state: &mut AccumulatorState,
    flow_in_m3_s: f64,
    dt_s: f64,
) -> Result<f64, SystemsError> {
    spec.validate()?;
    check_finite("accumulator.flow_in_m3_s", flow_in_m3_s)?;
    check_non_negative("accumulator.dt_s", dt_s)?;
    check_non_negative("accumulator.oil_m3", state.oil_m3)?;
    let capacity_m3 = spec.oil_capacity_m3();
    if state.oil_m3 > capacity_m3 {
        return Err(SystemsError::InvalidParameter {
            field: "accumulator.oil_m3",
            value: state.oil_m3,
        });
    }
    if dt_s <= 0.0 {
        return Ok(0.0);
    }
    let wanted_m3 = state.oil_m3 + flow_in_m3_s * dt_s;
    let (next_m3, taken_m3_s) = if wanted_m3 > capacity_m3 {
        (capacity_m3, (capacity_m3 - state.oil_m3) / dt_s)
    } else if wanted_m3 < 0.0 {
        (0.0, (0.0 - state.oil_m3) / dt_s)
    } else {
        (wanted_m3, flow_in_m3_s)
    };
    let taken_m3_s = check_finite("accumulator.taken_m3_s", taken_m3_s)?;
    state.oil_m3 = next_m3;
    Ok(taken_m3_s)
}
