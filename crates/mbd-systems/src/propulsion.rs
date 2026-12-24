mod airbreathing;
mod chemical;
mod electric;
mod gas_generator;
mod plume;
mod rde_rbcc;
mod solid;

#[cfg(test)]
mod tests;

pub use airbreathing::{
    AirbreathingEngineKind, AirbreathingEngineSpec, AirbreathingEngineState, AirbreathingStepInput,
    AirbreathingStepOutput, step_airbreathing_engine,
};
pub use chemical::{
    LiquidRocketSpec, LiquidRocketState, LiquidRocketStepInput, LiquidRocketStepOutput,
    step_liquid_rocket,
};
pub use electric::{
    AbepStepInput, AbepStepOutput, AbepThrusterSpec, AbepThrusterState, ElectricThrusterSpec,
    ElectricThrusterState, ElectricThrusterStepInput, ElectricThrusterStepOutput,
    step_abep_thruster, step_electric_thruster,
};
pub use gas_generator::{
    GasGeneratorSpec, GasGeneratorState, GasGeneratorStepInput, GasGeneratorStepOutput,
    MAX_GAS_RISE_K, step_gas_generator,
};
pub use plume::{
    PlumeImpingementResult, PlumeImpingementSpec, PlumeSurfaceTarget, evaluate_plume_impingement,
};
pub use rde_rbcc::{
    InletIsolatorSpec, RdeCombustorSpec, RdeCycleEval, RdeOperatingMode, RdeRbccSpec, RdeRbccState,
    RdeRbccStepInput, RdeRbccStepOutput, evaluate_rde_rbcc_point, step_rde_rbcc,
};
pub use solid::{SolidMotorSpec, SolidMotorState, SolidMotorStepOutput, step_solid_motor};
