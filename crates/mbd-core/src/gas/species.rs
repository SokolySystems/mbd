use super::{AVOGADRO_CONSTANT_MOL, SUTTON_GRAVES_K_MARS, UNIVERSAL_GAS_CONSTANT_J_MOL_K};

/// Chemical species supported in a planetary or atmospheric gas mixture.
///
/// The thermophysical constants allow aerodynamic, airbreathing propulsion,
/// thermospheric VLEO/ABEP (including atomic oxygen `O`), and entry heating
/// models to share one unambiguous description of ambient gas.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum GasSpecies {
    /// Molecular nitrogen ($\text{N}_2$).
    N2,
    /// Molecular oxygen ($\text{O}_2$).
    O2,
    /// Atomic oxygen ($\text{O}$), dominant in Earth VLEO/LEO thermosphere.
    AtomicO,
    /// Argon ($\text{Ar}$).
    Ar,
    /// Carbon dioxide ($\text{CO}_2$).
    CO2,
    /// Carbon monoxide ($\text{CO}$).
    CO,
    /// Water vapour ($\text{H}_2\text{O}$).
    H2O,
    /// Helium ($\text{He}$).
    He,
    /// Atomic hydrogen ($\text{H}$).
    H,
    /// Molecular hydrogen ($\text{H}_2$).
    H2,
    /// Methane ($\text{CH}_4$).
    CH4,
    /// Atomic nitrogen ($\text{N}$).
    AtomicN,
    /// Nitric oxide ($\text{NO}$).
    NO,
    /// Ammonia ($\text{NH}_3$).
    NH3,
    /// Sulphur dioxide ($\text{SO}_2$).
    SO2,
    /// Singly ionized molecular nitrogen ($\text{N}_2^+$).
    N2Plus,
    /// Singly ionized molecular oxygen ($\text{O}_2^+$).
    O2Plus,
    /// Nitrosyl ion ($\text{NO}^+$).
    NOPlus,
    /// Singly ionized atomic oxygen ($\text{O}^+$).
    OPlus,
    /// Singly ionized atomic nitrogen ($\text{N}^+$).
    NPlus,
    /// Free electron ($\text{e}^-$).
    Electron,
    /// Hydroxyl radical ($\text{OH}$).
    OH,
    /// Hydroperoxyl radical ($\text{HO}_2$).
    HO2,
    /// Hydrogen peroxide ($\text{H}_2\text{O}_2$).
    H2O2,
    /// Methyl radical ($\text{CH}_3$).
    CH3,
    /// Formyl radical ($\text{HCO}$).
    HCO,
    /// Formaldehyde ($\text{CH}_2\text{O}$).
    CH2O,
    /// Ethylene ($\text{C}_2\text{H}_4$).
    C2H4,
}

impl GasSpecies {
    /// Standard IUPAC molar mass, kg/mol.
    pub const fn molar_mass_kg_mol(self) -> f64 {
        match self {
            Self::N2 => 0.028_013_4,
            Self::O2 => 0.031_998_8,
            Self::AtomicO => 0.015_999_4,
            Self::Ar => 0.039_948,
            Self::CO2 => 0.044_009_5,
            Self::CO => 0.028_010_1,
            Self::H2O => 0.018_015_28,
            Self::He => 0.004_002_602,
            Self::H => 0.001_007_94,
            Self::H2 => 0.002_015_88,
            Self::CH4 => 0.016_042_5,
            Self::AtomicN => 0.014_006_7,
            Self::NO => 0.030_006_1,
            Self::NH3 => 0.017_030_52,
            Self::SO2 => 0.064_064_8,
            Self::N2Plus => 0.028_012_85,
            Self::O2Plus => 0.031_998_25,
            Self::NOPlus => 0.030_005_55,
            Self::OPlus => 0.015_998_85,
            Self::NPlus => 0.014_006_15,
            Self::Electron => 5.485_799e-7,
            Self::OH => 0.017_007_3,
            Self::HO2 => 0.033_006_7,
            Self::H2O2 => 0.034_014_7,
            Self::CH3 => 0.015_034_8,
            Self::HCO => 0.029_018_3,
            Self::CH2O => 0.030_026_3,
            Self::C2H4 => 0.028_053_8,
        }
    }

    /// Mass of a single molecule or atom, kg.
    pub const fn molecular_mass_kg(self) -> f64 {
        self.molar_mass_kg_mol() / AVOGADRO_CONSTANT_MOL
    }

    /// Kinetic collision diameter, metres.
    pub const fn collision_diameter_m(self) -> f64 {
        match self {
            Self::N2 => 3.64e-10,
            Self::O2 => 3.46e-10,
            Self::AtomicO => 3.00e-10,
            Self::Ar => 3.40e-10,
            Self::CO2 => 3.30e-10,
            Self::CO => 3.76e-10,
            Self::H2O => 2.65e-10,
            Self::He => 2.60e-10,
            Self::H => 2.50e-10,
            Self::H2 => 2.89e-10,
            Self::CH4 => 3.80e-10,
            Self::AtomicN => 3.00e-10,
            Self::NO => 3.17e-10,
            Self::NH3 => 2.90e-10,
            Self::SO2 => 4.11e-10,
            Self::N2Plus | Self::O2Plus | Self::NOPlus => 3.40e-10,
            Self::OPlus | Self::NPlus => 3.00e-10,
            Self::Electron => 1.00e-10,
            Self::OH => 3.15e-10,
            Self::HO2 | Self::H2O2 => 4.20e-10,
            Self::CH3 => 3.80e-10,
            Self::HCO | Self::CH2O => 3.60e-10,
            Self::C2H4 => 4.16e-10,
        }
    }

    /// Whether this species participates as an atmospheric oxidizer or ABEP propellant feed.
    pub const fn is_oxidizer(self) -> bool {
        matches!(self, Self::O2 | Self::AtomicO)
    }

    /// Whether this species is a primary combustion fuel molecule.
    pub const fn is_fuel(self) -> bool {
        matches!(
            self,
            Self::H2 | Self::CH4 | Self::C2H4 | Self::CO | Self::NH3
        )
    }

    /// Dimensionless constant-pressure molar heat capacity $c_p / R$ at `temperature_k`.
    pub fn cp_over_r(self, temperature_k: f64) -> f64 {
        let t = temperature_k.max(1.0);
        match self {
            Self::AtomicO
            | Self::Ar
            | Self::He
            | Self::H
            | Self::AtomicN
            | Self::OPlus
            | Self::NPlus
            | Self::Electron => 2.5,
            Self::N2 | Self::N2Plus => 3.5 + einstein_mode(3_374.0, t),
            Self::O2 | Self::O2Plus => 3.5 + einstein_mode(2_256.0, t),
            Self::CO => 3.5 + einstein_mode(3_122.0, t),
            Self::NO | Self::NOPlus => 3.5 + einstein_mode(2_740.0, t),
            Self::H2 => 3.5 + einstein_mode(6_332.0, t),
            Self::CO2 => 3.5 + 2.0 * einstein_mode(960.0, t) + einstein_mode(2_000.0, t),
            Self::H2O => 4.0 + einstein_mode(2_295.0, t),
            Self::CH4 => 4.0 + 3.0 * einstein_mode(1_900.0, t),
            Self::NH3 => 4.0 + 2.0 * einstein_mode(1_450.0, t),
            Self::SO2 => 4.0 + 2.0 * einstein_mode(750.0, t),
            Self::OH => 3.5 + einstein_mode(5_370.0, t),
            Self::HCO => 4.0 + einstein_mode(1_560.0, t) + einstein_mode(2_690.0, t),
            Self::HO2 | Self::H2O2 | Self::CH2O => {
                4.0 + 2.0 * einstein_mode(1_600.0, t) + einstein_mode(3_500.0, t)
            }
            Self::CH3 => 4.0 + 2.0 * einstein_mode(900.0, t) + 2.0 * einstein_mode(4_300.0, t),
            Self::C2H4 => 4.0 + 4.0 * einstein_mode(1_400.0, t) + 3.0 * einstein_mode(4_300.0, t),
        }
    }

    /// Ratio of specific heats $\gamma = c_p / c_v$ at `temperature_k`.
    pub fn adiabatic_index(self, temperature_k: f64) -> f64 {
        let cp = self.cp_over_r(temperature_k);
        cp / (cp - 1.0)
    }

    /// Dynamic viscosity via Sutherland's law, Pa·s, at `temperature_k`.
    pub fn sutherland_viscosity_pa_s(self, temperature_k: f64) -> f64 {
        let t = temperature_k.max(1.0);
        let (mu0, t0, s) = match self {
            Self::N2 | Self::N2Plus => (1.781e-5, 300.55, 111.0),
            Self::O2 | Self::O2Plus => (2.018e-5, 292.25, 127.0),
            Self::AtomicO | Self::OPlus => (1.85e-5, 300.0, 100.0),
            Self::Ar => (2.125e-5, 273.15, 144.0),
            Self::CO2 => (1.48e-5, 293.15, 240.0),
            Self::CO => (1.72e-5, 288.15, 118.0),
            Self::H2O => (1.12e-5, 350.0, 1_064.0),
            Self::He => (1.90e-5, 273.15, 79.4),
            Self::H => (6.5e-6, 300.0, 72.0),
            Self::H2 => (8.76e-6, 293.85, 72.0),
            Self::CH4 => (1.09e-5, 293.15, 169.0),
            Self::AtomicN | Self::NPlus => (1.70e-5, 300.0, 100.0),
            Self::NO | Self::NOPlus => (1.88e-5, 293.15, 128.0),
            Self::NH3 => (9.82e-6, 293.15, 370.0),
            Self::SO2 => (1.25e-5, 293.15, 416.0),
            Self::Electron => (1.0e-6, 300.0, 72.0),
            Self::OH => (1.90e-5, 300.0, 110.0),
            Self::HO2 | Self::H2O2 => (1.60e-5, 300.0, 200.0),
            Self::CH3 => (1.15e-5, 300.0, 150.0),
            Self::HCO | Self::CH2O => (1.35e-5, 300.0, 200.0),
            Self::C2H4 => (1.03e-5, 300.0, 225.0),
        };
        let ratio = t / t0;
        mu0 * ratio * libm::sqrt(ratio) * (t0 + s) / (t + s)
    }

    /// Species thermal conductivity via modified Eucken correlation, $\text{W}/(\text{m}\cdot\text{K})$.
    pub fn thermal_conductivity_w_m_k(self, temperature_k: f64) -> f64 {
        let t = temperature_k.max(1.0);
        let mu = self.sutherland_viscosity_pa_s(t);
        let r_spec = UNIVERSAL_GAS_CONSTANT_J_MOL_K / self.molar_mass_kg_mol();
        let cp_over_r = self.cp_over_r(t);
        mu * r_spec * (1.32 * cp_over_r + 0.45)
    }

    /// Effective Sutton-Graves stagnation-heating coefficient contribution,
    /// $\text{kg}^{1/2}/\text{m}$, blended by mass fraction in [`super::GasComposition`].
    pub const fn sutton_graves_k(self) -> f64 {
        match self {
            Self::N2 | Self::N2Plus => 1.7248e-4,
            Self::O2 | Self::O2Plus | Self::AtomicO | Self::OPlus | Self::NO | Self::NOPlus => {
                1.785e-4
            }
            Self::Ar | Self::AtomicN | Self::NPlus => 1.93e-4,
            Self::CO2 | Self::CO | Self::SO2 => SUTTON_GRAVES_K_MARS,
            Self::H2O | Self::NH3 => 1.65e-4,
            Self::He | Self::H2 | Self::Electron => 1.25e-4,
            Self::H => 1.15e-4,
            Self::CH4 | Self::CH3 | Self::HCO | Self::CH2O | Self::C2H4 => 1.60e-4,
            Self::OH | Self::HO2 | Self::H2O2 => 1.70e-4,
        }
    }

    /// Standard gas-surface name matching common atmospheric tables.
    pub const fn symbol(self) -> &'static str {
        match self {
            Self::N2 => "N2",
            Self::O2 => "O2",
            Self::AtomicO => "O",
            Self::Ar => "Ar",
            Self::CO2 => "CO2",
            Self::CO => "CO",
            Self::H2O => "H2O",
            Self::He => "He",
            Self::H => "H",
            Self::H2 => "H2",
            Self::CH4 => "CH4",
            Self::AtomicN => "N",
            Self::NO => "NO",
            Self::NH3 => "NH3",
            Self::SO2 => "SO2",
            Self::N2Plus => "N2+",
            Self::O2Plus => "O2+",
            Self::NOPlus => "NO+",
            Self::OPlus => "O+",
            Self::NPlus => "N+",
            Self::Electron => "e-",
            Self::OH => "OH",
            Self::HO2 => "HO2",
            Self::H2O2 => "H2O2",
            Self::CH3 => "CH3",
            Self::HCO => "HCO",
            Self::CH2O => "CH2O",
            Self::C2H4 => "C2H4",
        }
    }
}

fn einstein_mode(theta_k: f64, temperature_k: f64) -> f64 {
    let x = theta_k / temperature_k;
    if x > 40.0 {
        return 0.0;
    }
    let exp_neg = libm::exp(-x);
    let denom = 1.0 - exp_neg;
    (x * x * exp_neg) / (denom * denom)
}
