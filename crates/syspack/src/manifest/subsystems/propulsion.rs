use mbd_systems::AirbreathingEngineKind;
use serde::{Deserialize, Serialize};

/// Liquid, bipropellant, monopropellant, or cold-gas rocket/RCS thruster record.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LiquidRocketRecord {
    /// Component key mounting this thruster.
    pub site: String,
    /// Nozzle throat offset in `site` local axes, m.
    pub mount_offset_local_m: [f64; 3],
    /// Unit thrust vector acting on vehicle in `site` local axes.
    pub thrust_axis_local: [f64; 3],
    /// Maximum 2-axis gimbal angle, rad.
    #[serde(default)]
    pub gimbal_max_rad: f64,
    /// Rated full vacuum thrust, N.
    pub max_vacuum_thrust_n: f64,
    /// Vacuum specific impulse, s.
    pub isp_vac_s: f64,
    /// Sea-level specific impulse, s.
    pub isp_sl_s: f64,
    /// Optional fuel tank id.
    #[serde(default)]
    pub fuel_tank: Option<u16>,
    /// Optional oxidizer tank id.
    #[serde(default)]
    pub oxidizer_tank: Option<u16>,
    /// Oxidizer-to-fuel mixture ratio O/F.
    #[serde(default)]
    pub mixture_ratio_o_f: f64,
    /// Minimum active throttle `[0, 1]`.
    #[serde(default)]
    pub min_throttle: f64,
    /// Startup spool time constant, s.
    #[serde(default)]
    pub startup_tau_s: f64,
    /// Shutdown tail-off time constant, s.
    #[serde(default)]
    pub shutdown_tau_s: f64,
    /// Nominal nozzle/chamber heat rejected into `site`, W.
    #[serde(default)]
    pub nominal_heat_to_site_w: f64,
}

/// Solid rocket motor record (e.g., ejection seat, retro motor, ullage, SRB).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SolidMotorRecord {
    /// Component key mounting this motor.
    pub site: String,
    /// Nozzle offset in `site` axes, m.
    pub mount_offset_local_m: [f64; 3],
    /// Grain center of mass in `site` axes, m.
    pub grain_cg_local_m: [f64; 3],
    /// Unit thrust vector in `site` axes.
    pub thrust_axis_local: [f64; 3],
    /// Initial propellant grain mass, kg.
    pub propellant_mass_kg: f64,
    /// Vacuum specific impulse, s.
    pub isp_vac_s: f64,
    /// Nozzle exit area, m².
    #[serde(default)]
    pub nozzle_exit_area_m2: f64,
    /// Active burn duration, s.
    pub burn_time_s: f64,
    /// Linear tail-off fraction `[0.0, 0.5]`.
    #[serde(default = "default_tail_off")]
    pub tail_off_fraction: f64,
    /// Cylindrical grain radius, m.
    pub grain_radius_m: f64,
    /// Cylindrical grain length, m.
    pub grain_length_m: f64,
}

fn default_tail_off() -> f64 {
    0.1
}

/// Power-limited electric ion / Hall thruster record.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ElectricThrusterRecord {
    /// Component key mounting this thruster.
    pub site: String,
    /// Thruster offset in `site` axes, m.
    pub mount_offset_local_m: [f64; 3],
    /// Unit thrust vector in `site` axes.
    pub thrust_axis_local: [f64; 3],
    /// Propellant tank id.
    pub propellant_tank: u16,
    /// Specific impulse, s.
    pub isp_s: f64,
    /// Total electrical-to-jet efficiency `(0, 1]`.
    pub total_efficiency: f64,
    /// Rated maximum electrical power, W.
    pub max_power_w: f64,
    /// Bus shedding priority.
    #[serde(default)]
    pub priority: u8,
}

/// VLEO Atmosphere-Breathing Electric Propulsion (ABEP) intake + thruster record.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AbepThrusterRecord {
    /// Component key mounting intake and thruster.
    pub site: String,
    /// Thrust application point in `site` axes, m.
    pub mount_offset_local_m: [f64; 3],
    /// Unit thrust direction in `site` axes.
    pub thrust_axis_local: [f64; 3],
    /// Effective intake capture area, m².
    pub intake_area_m2: f64,
    /// Collection efficiency on incident `AtomicO`.
    pub atomic_o_collection_efficiency: f64,
    /// Collection efficiency on incident `N2`.
    pub n2_collection_efficiency: f64,
    /// Specific impulse, s.
    pub isp_s: f64,
    /// Total efficiency `(0, 1]`.
    pub total_efficiency: f64,
    /// Maximum electrical power input, W.
    pub max_power_w: f64,
    /// Optional buffer tank id (`FluidSpecies::AirCollected`).
    #[serde(default)]
    pub buffer_tank: Option<u16>,
    /// Bus shedding priority.
    #[serde(default)]
    pub priority: u8,
}

/// Airbreathing engine class serialized inside `AirbreathingEngineRecord`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AirbreathingKindRecord {
    /// Subsonic or dry supersonic turbofan/turbojet.
    TurbojetOrTurbofan,
    /// Afterburning supersonic turbojet/turbofan (Concorde, Tu-160).
    AfterburningTurbofan,
    /// Turboprop or helicopter turboshaft.
    TurbopropOrTurboshaft,
    /// Piston engine.
    Piston,
}

impl AirbreathingKindRecord {
    /// Converts to `mbd_systems::AirbreathingEngineKind`.
    pub const fn to_systems(self) -> AirbreathingEngineKind {
        match self {
            Self::TurbojetOrTurbofan => AirbreathingEngineKind::TurbojetOrTurbofan,
            Self::AfterburningTurbofan => AirbreathingEngineKind::AfterburningTurbofan,
            Self::TurbopropOrTurboshaft => AirbreathingEngineKind::TurbopropOrTurboshaft,
            Self::Piston => AirbreathingEngineKind::Piston,
        }
    }
}

/// Airbreathing engine record coupled to `AmbientGas` oxidizer/humidity and fuel tank.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AirbreathingEngineRecord {
    /// Component key mounting this engine.
    pub site: String,
    /// Thrust line point in `site` axes, m.
    pub mount_offset_local_m: [f64; 3],
    /// Unit forward thrust axis in `site` axes.
    pub thrust_axis_local: [f64; 3],
    /// Engine architectural type.
    pub kind: AirbreathingKindRecord,
    /// Sea-level static dry max thrust, N.
    pub sl_static_dry_thrust_n: f64,
    /// Dry TSFC, kg/(N·s).
    pub dry_tsfc_kg_n_s: f64,
    /// Reheat thrust multiplier (`>= 1.0`).
    #[serde(default = "default_one")]
    pub reheat_thrust_multiplier: f64,
    /// Reheat TSFC multiplier (`>= 1.0`).
    #[serde(default = "default_one")]
    pub reheat_tsfc_multiplier: f64,
    /// Max sea-level shaft power, W.
    #[serde(default)]
    pub sl_max_shaft_power_w: f64,
    /// Shaft BSFC, kg/(W·s).
    #[serde(default)]
    pub shaft_bsfc_kg_w_s: f64,
    /// Maximum operating Mach limit.
    pub max_operating_mach: f64,
    /// Density lapse exponent.
    #[serde(default = "default_density_exp")]
    pub density_lapse_exponent: f64,
    /// Minimum ambient oxidizer mass fraction for combustion.
    #[serde(default = "default_min_ox")]
    pub min_oxidizer_mass_fraction: f64,
    /// Fuel tank id feeding this engine.
    pub fuel_tank: u16,
    /// Spool time constant, s.
    #[serde(default)]
    pub spool_tau_s: f64,
}

fn default_one() -> f64 {
    1.0
}

fn default_density_exp() -> f64 {
    0.75
}

fn default_min_ox() -> f64 {
    0.10
}

fn default_cooling_temp() -> f64 {
    950.0
}

fn default_sern_lift() -> f64 {
    0.08
}

/// Multi-mode RBCC / Rotating Detonation Engine record with inlet-isolator unstart
/// margin, Kaemming–Paxson EAP pressure-gain coefficient, and regenerative cooling.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RdeRbccRecord {
    /// Component key mounting this engine.
    pub site: String,
    /// Thrust line point in `site` axes, m.
    pub mount_offset_local_m: [f64; 3],
    /// Unit forward thrust axis in `site` axes.
    pub thrust_axis_local: [f64; 3],
    /// Inlet cowl geometric capture area, $\text{m}^2$.
    pub capture_area_m2: f64,
    /// Design on-shock inlet Mach number.
    pub design_mach: f64,
    /// Minimum supersonic inlet self-starting Mach number.
    pub min_start_mach: f64,
    /// Isolator length-to-height ratio $L/H$.
    pub isolator_length_to_height: f64,
    /// Angle-of-attack distortion tolerance before separation, rad.
    pub aoa_distortion_limit_rad: f64,
    /// Subcritical spillage drag coefficient.
    pub spillage_drag_coeff: f64,
    /// Unstart asymmetric torque moment arm in `site` axes, m.
    #[serde(default)]
    pub unstart_moment_arm_m: [f64; 3],
    /// RDE annular channel cross-sectional area, $\text{m}^2$.
    pub annulus_area_m2: f64,
    /// SERN nozzle exit-to-throat area ratio.
    pub nozzle_area_ratio: f64,
    /// Kaemming–Paxson EAP pressure-gain coefficient (`>= 0`).
    pub eap_gain_coeff: f64,
    /// Detonation combustion efficiency `(0, 1]`.
    #[serde(default = "default_one")]
    pub combustion_efficiency: f64,
    /// CFD-calibratable Waltrup–Billig isolator unstart margin multiplier.
    #[serde(default = "default_one")]
    pub isolator_unstart_factor: f64,
    /// Combustor+nozzle cooled liner area, $\text{m}^2$.
    pub wall_area_m2: f64,
    /// Wall Stanton number (CFD-calibratable).
    pub wall_stanton: f64,
    /// Maximum allowable regeneratively heated fuel injection temperature, K.
    #[serde(default = "default_cooling_temp")]
    pub max_regen_fuel_temp_k: f64,
    /// Fraction of gross nozzle thrust acting vertically as SERN afterbody lift.
    #[serde(default = "default_sern_lift")]
    pub sern_lift_fraction: f64,
    /// Longitudinal SERN pitching lever arm, m.
    #[serde(default)]
    pub sern_pitch_arm_m: f64,
    /// Embedded rocket-ejector thrust, N.
    pub ejector_rocket_thrust_n: f64,
    /// Vacuum specific impulse in closed-cycle rocket RDE mode, s.
    pub rocket_isp_vac_s: f64,
    /// Sea-level specific impulse in rocket RDE mode, s.
    pub rocket_isp_sl_s: f64,
    /// Rocket-mode oxidizer-to-fuel mass ratio.
    pub rocket_o_f_ratio: f64,
    /// Fuel tank id (`FluidSpecies::LiquidHydrogen` or `LiquidMethane`).
    pub fuel_tank: u16,
    /// Optional LOX tank id for ejector / pure-rocket modes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub oxidizer_tank: Option<u16>,
    /// Minimum ambient oxidizer mass fraction for airbreathing detonation.
    #[serde(default = "default_min_ox")]
    pub min_oxidizer_mass_fraction: f64,
    /// Spool time constant, s.
    #[serde(default)]
    pub spool_tau_s: f64,
}
