//! Hydraulics: open-centre circuits with shaft-driven pumps and actuators, and
//! gas-charged accumulators.
//!
//! The parts do not know each other; a host wires them. A circuit is stepped with
//! [`step_open_centre`], which reads the shaft speeds of its pumps and what is asked of
//! its actuators. An accumulator is stepped with [`step_accumulator`], which takes the
//! flow the host gives it and returns the flow it actually took; with a pump and a
//! pressure switch of the host's making it is a supply for brakes. Its users read
//! [`accumulator_pressure_pa`], the pressure on its oil side, which is gone when the
//! oil is; [`accumulator_gas_pressure_pa`] is the pressure of the gas, which stays.
//!
//! Volumes are in m³, flows in m³/s and pressures in Pa. The fluid has no
//! compressibility and no temperature.

mod accumulator;
mod open_centre;

#[cfg(test)]
mod tests;

pub use accumulator::{
    AccumulatorSpec, AccumulatorState, accumulator_gas_pressure_pa, accumulator_pressure_pa,
    polytropic_pressure_pa, step_accumulator,
};
pub use open_centre::{
    ActuatorDemand, ActuatorSpec, ActuatorState, HydraulicPumpSpec, OpenCentreInput,
    OpenCentreOutput, OpenCentreSpec, OpenCentreState, step_open_centre,
};
