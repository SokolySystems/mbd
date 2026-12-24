//! Unified aerospace, spacecraft, and aircraft physical subsystems shared as a single
//! source of truth across `mbd` design/verification tools and `Simulate`.
//!
//! Includes:
//! - [`fluid`]: Multi-tank storage, specific-force settling/unporting (`GravitySettled`,
//!   `UllageSettled`, `HeaderTank`, `BladderOrDiaphragm`, `CapillaryPmd`), lateral slosh modes,
//!   boil-off, dynamic CG/inertia contributions, and conserved crossfeed/trim transfers.
//! - [`hydraulic`]: Open-centre circuits with shaft-driven pumps, actuators that take flow, and
//!   gas-charged accumulators.
//! - [`propulsion`]: Liquid/monopropellant/bipropellant rockets and RCS, solid motors, power-limited
//!   electric ion/Hall thrusters, VLEO `AtomicO`-collecting ABEP thrusters, multi-species
//!   airbreathing engines, and structural/ground plume impingement.
//! - [`electrical`]: Solar arrays, primary/secondary batteries, RTGs/fuel cells/alternators, and
//!   priority load-shedding distribution buses emitting per-site `PowerRailState`; direct-current
//!   networks solved for voltage, with breakers, contactors, batteries and starter-generators.
//! - [`thermal`]: Lumped-capacitance thermal conduction/radiation/coolant networks, multi-species
//!   entry TPS ablation with RF plasma blackout, and VLEO atomic oxygen surface erosion.
//! - [`payload`]: Conserved inter-component crew/sample/cargo payload mass transfer.
//! - [`pneumatic`]: Gas volumes that fill and empty, orifices and valves with choked flow, and
//!   pressure regulators.

#![cfg_attr(not(test), no_std)]

extern crate alloc;

/// Solar arrays, batteries, generators, and prioritized load-shedding buses.
pub mod electrical;
/// Shared subsystem validation and runtime error types.
pub mod error;
/// Multi-species tanks, specific-force settling, slosh, boil-off, and CG trim networks.
pub mod fluid;
/// Open-centre hydraulic circuits, shaft-driven pumps, actuators, and gas-charged accumulators.
pub mod hydraulic;
/// Conserved inter-component crew, sample, and cargo payload mass transfers.
pub mod payload;
/// Gas volumes, orifices and valves, and pressure regulators for air under pressure.
pub mod pneumatic;
/// Chemical, solid, electric, ABEP, and airbreathing propulsion plus plume impingement.
pub mod propulsion;
/// Lumped thermal networks, radiative/pumped loops, TPS ablation, and atomic-oxygen erosion.
pub mod thermal;

pub use electrical::{
    BATTERY_REFERENCE_TEMPERATURE_K, BatteryCircuitOutput, BatteryCircuitSpec, BatteryCircuitState,
    BatterySpec, BatteryState, BranchId, BranchKind, BranchSpec, BranchState, BreakerSpec,
    BreakerState, BusId, ComponentRailOutput, ContactorSpec, ContactorState, ElectricalBus,
    ElectricalEnvInput, ElectricalNetwork, ElectricalStepOutput, LoadLaw, MachineMode, NetworkLoad,
    NetworkSolution, PowerGeneratorKind, PowerGeneratorSpec, PowerGeneratorState, SolarArraySpec,
    SolarArrayState, SourceTerminal, StarterGeneratorSpec, battery_terminal, evaluate_solar_array,
    machine_terminal, machine_torque_nm, pull_breaker, reset_breaker, step_battery_circuit,
    step_breaker, step_contactor,
};
pub use error::SystemsError;
pub use fluid::{
    BoostPumpSpec, CgTrimController, CrossfeedSpec, FeedAvailability, FeedDemand, FeedInput,
    FeedLineOutput, FeedLineSpec, FeedRegime, FeedSystemSpec, FluidNetwork, FluidSpecies,
    FluidStepOutput, JetPumpSpec, SloshModeSpec, TankGeometry, TankId, TankSpec, TankState,
    TankStepInput, TankStepOutput, TransferLineSpec, TransferLineState, step_feed, step_tank,
};
pub use hydraulic::{
    AccumulatorSpec, AccumulatorState, ActuatorDemand, ActuatorSpec, ActuatorState,
    HydraulicPumpSpec, OpenCentreInput, OpenCentreOutput, OpenCentreSpec, OpenCentreState,
    accumulator_gas_pressure_pa, accumulator_pressure_pa, polytropic_pressure_pa, step_accumulator,
    step_open_centre,
};
pub use payload::{drop_payload_mass, transfer_payload_mass};
pub use pneumatic::{
    GAS_TEMPERATURE_CEILING_K, GAS_TEMPERATURE_FLOOR_K, GasVolumeSpec, GasVolumeState,
    GasVolumeStepOutput, OrificeSpec, RegulatorSpec, critical_pressure_ratio, gas_outflow_limit_kg,
    gas_pressure_pa, orifice_flow_between_kg_s, orifice_flow_kg_s, orifice_hunt_pa,
    regulator_flow_kg_s, step_gas_volume,
};
pub use propulsion::{
    AbepStepInput, AbepStepOutput, AbepThrusterSpec, AbepThrusterState, AirbreathingEngineKind,
    AirbreathingEngineSpec, AirbreathingEngineState, AirbreathingStepInput, AirbreathingStepOutput,
    ElectricThrusterSpec, ElectricThrusterState, ElectricThrusterStepInput,
    ElectricThrusterStepOutput, GasGeneratorSpec, GasGeneratorState, GasGeneratorStepInput,
    GasGeneratorStepOutput, InletIsolatorSpec, LiquidRocketSpec, LiquidRocketState,
    LiquidRocketStepInput, LiquidRocketStepOutput, MAX_GAS_RISE_K, PlumeImpingementResult,
    PlumeImpingementSpec, PlumeSurfaceTarget, RdeCombustorSpec, RdeCycleEval, RdeOperatingMode,
    RdeRbccSpec, RdeRbccState, RdeRbccStepInput, RdeRbccStepOutput, SolidMotorSpec,
    SolidMotorState, SolidMotorStepOutput, evaluate_plume_impingement, evaluate_rde_rbcc_point,
    step_abep_thruster, step_airbreathing_engine, step_electric_thruster, step_gas_generator,
    step_liquid_rocket, step_rde_rbcc, step_solid_motor,
};
pub use thermal::{
    AdvectiveLinkHeat, AdvectiveLinkSpec, AtomicOxygenErosionOutput, AtomicOxygenErosionSpec,
    AtomicOxygenErosionState, HeatExchangerOutput, HeatExchangerSpec, HeatStream, ThermalLinkSpec,
    ThermalNetwork, ThermalNodeSpec, ThermalNodeState, ThermalStepEnv, ThermalStepOutput,
    TpsAblationOutput, TpsAblationSpec, TpsAblationState, advective_loads,
    apply_tps_ablation_to_tree, evaluate_advective_link, evaluate_heat_exchanger,
    mixed_temperature_k, step_atomic_oxygen_erosion, step_tps_ablation, stream_heat_w,
};
