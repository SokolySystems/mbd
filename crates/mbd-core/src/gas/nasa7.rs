use super::{GasSpecies, UNIVERSAL_GAS_CONSTANT_J_MOL_K};

mod table;

/// Reference enthalpy/formation temperature in Kelvin.
const T_REF_K: f64 = 298.15;

/// NASA 7-term CHEMKIN-II thermodynamic polynomial for a single chemical species.
///
/// Stores low-temperature (`[t_low, t_mid]`) and high-temperature (`[t_mid, t_high]`)
/// 7-coefficient fits `[a1, a2, a3, a4, a5, a6, a7]` so heat capacity $c_p(T)$,
/// sensible+chemical enthalpy $h(T)$ including $\Delta h_{f,298.15}^\circ$, and
/// standard-state entropy $s^\circ(T)$ are evaluated cleanly without `std`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Nasa7Poly {
    /// Minimum fit temperature in Kelvin.
    pub t_low: f64,
    /// Switch temperature between low and high fits in Kelvin (typically `1000.0`).
    pub t_mid: f64,
    /// Maximum fit temperature in Kelvin.
    pub t_high: f64,
    /// Low-temperature polynomial coefficients `[a1..=a7]`.
    pub low: [f64; 7],
    /// High-temperature polynomial coefficients `[a1..=a7]`.
    pub high: [f64; 7],
}

impl Nasa7Poly {
    fn coeffs_at(&self, temperature_k: f64) -> (&[f64; 7], f64) {
        let t = temperature_k.clamp(self.t_low, self.t_high);
        if t < self.t_mid {
            (&self.low, t)
        } else {
            (&self.high, t)
        }
    }

    /// Dimensionless constant-pressure molar heat capacity $c_p^\circ / R$.
    pub fn cp_over_r(&self, temperature_k: f64) -> f64 {
        let (a, t) = self.coeffs_at(temperature_k);
        a[0] + t * (a[1] + t * (a[2] + t * (a[3] + t * a[4])))
    }

    /// Dimensionless molar enthalpy $h^\circ / (R T)$ including standard heat of formation.
    pub fn h_over_rt(&self, temperature_k: f64) -> f64 {
        let (a, t) = self.coeffs_at(temperature_k);
        a[0] + t * (a[1] * 0.5 + t * (a[2] / 3.0 + t * (a[3] * 0.25 + t * (a[4] * 0.2)))) + a[5] / t
    }

    /// Dimensionless standard-state molar entropy $s^\circ / R$.
    pub fn s_over_r(&self, temperature_k: f64) -> f64 {
        let (a, t) = self.coeffs_at(temperature_k);
        a[0] * libm::log(t)
            + t * (a[1] + t * (a[2] * 0.5 + t * (a[3] / 3.0 + t * (a[4] * 0.25))))
            + a[6]
    }

    /// Dimensionless standard-state Gibbs free energy $g^\circ / (R T) = h^\circ/(RT) - s^\circ/R$.
    pub fn g_over_rt(&self, temperature_k: f64) -> f64 {
        self.h_over_rt(temperature_k) - self.s_over_r(temperature_k)
    }

    /// Molar heat capacity at constant pressure in $\text{J}/(\text{mol}\cdot\text{K})$.
    pub fn molar_cp_j_mol_k(&self, temperature_k: f64) -> f64 {
        UNIVERSAL_GAS_CONSTANT_J_MOL_K * self.cp_over_r(temperature_k)
    }

    /// Molar enthalpy in $\text{J}/\text{mol}$ (including $\Delta h_{f,298.15}^\circ$).
    pub fn molar_enthalpy_j_mol(&self, temperature_k: f64) -> f64 {
        let t = temperature_k.clamp(self.t_low, self.t_high);
        UNIVERSAL_GAS_CONSTANT_J_MOL_K * t * self.h_over_rt(t)
    }

    /// Molar standard entropy in $\text{J}/(\text{mol}\cdot\text{K})$.
    pub fn molar_entropy_j_mol_k(&self, temperature_k: f64) -> f64 {
        UNIVERSAL_GAS_CONSTANT_J_MOL_K * self.s_over_r(temperature_k)
    }

    /// Standard enthalpy of formation at $298.15\,\text{K}$ in $\text{J}/\text{mol}$.
    pub fn standard_formation_enthalpy_j_mol(&self) -> f64 {
        UNIVERSAL_GAS_CONSTANT_J_MOL_K * T_REF_K * self.h_over_rt(T_REF_K)
    }
}

impl GasSpecies {
    /// Returns the NASA 7-term CHEMKIN-II thermodynamic polynomial for this species.
    pub const fn nasa7_poly(self) -> &'static Nasa7Poly {
        match self {
            Self::N2 | Self::N2Plus => &table::POLY_N2,
            Self::O2 | Self::O2Plus => &table::POLY_O2,
            Self::AtomicO | Self::OPlus => &table::POLY_O,
            Self::Ar => &table::POLY_AR,
            Self::CO2 => &table::POLY_CO2,
            Self::CO => &table::POLY_CO,
            Self::H2O => &table::POLY_H2O,
            Self::He | Self::Electron => &table::POLY_HE,
            Self::H => &table::POLY_H,
            Self::H2 => &table::POLY_H2,
            Self::CH4 => &table::POLY_CH4,
            Self::AtomicN | Self::NPlus => &table::POLY_N,
            Self::NO | Self::NOPlus => &table::POLY_NO,
            Self::NH3 => &table::POLY_NH3,
            Self::SO2 => &table::POLY_SO2,
            Self::OH => &table::POLY_OH,
            Self::HO2 => &table::POLY_HO2,
            Self::H2O2 => &table::POLY_H2O2,
            Self::CH3 => &table::POLY_CH3,
            Self::HCO => &table::POLY_HCO,
            Self::CH2O => &table::POLY_CH2O,
            Self::C2H4 => &table::POLY_C2H4,
        }
    }

    /// Standard enthalpy of formation at $298.15\,\text{K}$ in $\text{J}/\text{mol}$.
    pub fn standard_formation_enthalpy_j_mol(self) -> f64 {
        self.nasa7_poly().standard_formation_enthalpy_j_mol()
    }

    /// Mass-specific heat capacity $c_p(T)$ in $\text{J}/(\text{kg}\cdot\text{K})$.
    pub fn specific_cp_j_kg_k(self, temperature_k: f64) -> f64 {
        let r_spec = UNIVERSAL_GAS_CONSTANT_J_MOL_K / self.molar_mass_kg_mol();
        r_spec * self.nasa7_poly().cp_over_r(temperature_k).max(1.5)
    }

    /// Mass-specific constant-volume heat capacity $c_v(T) = c_p(T) - R$ in $\text{J}/(\text{kg}\cdot\text{K})$.
    pub fn specific_cv_j_kg_k(self, temperature_k: f64) -> f64 {
        let r_spec = UNIVERSAL_GAS_CONSTANT_J_MOL_K / self.molar_mass_kg_mol();
        (self.specific_cp_j_kg_k(temperature_k) - r_spec).max(1.5 * r_spec)
    }

    /// Mass-specific total chemical+sensible enthalpy $h(T)$ in $\text{J}/\text{kg}$.
    pub fn specific_enthalpy_j_kg(self, temperature_k: f64) -> f64 {
        self.nasa7_poly().molar_enthalpy_j_mol(temperature_k) / self.molar_mass_kg_mol()
    }

    /// Mass-specific internal energy $u(T) = h(T) - R T$ in $\text{J}/\text{kg}$.
    pub fn specific_internal_energy_j_kg(self, temperature_k: f64) -> f64 {
        let r_spec = UNIVERSAL_GAS_CONSTANT_J_MOL_K / self.molar_mass_kg_mol();
        let t = temperature_k.clamp(self.nasa7_poly().t_low, self.nasa7_poly().t_high);
        self.specific_enthalpy_j_kg(t) - r_spec * t
    }

    /// Mass-specific standard-state entropy $s^\circ(T)$ in $\text{J}/(\text{kg}\cdot\text{K})$.
    pub fn specific_entropy_j_kg_k(self, temperature_k: f64) -> f64 {
        self.nasa7_poly().molar_entropy_j_mol_k(temperature_k) / self.molar_mass_kg_mol()
    }

    /// Dimensionless Gibbs free energy $g^\circ / (R T)$ used for chemical equilibrium $K_c(T)$.
    pub fn gibbs_over_rt(self, temperature_k: f64) -> f64 {
        self.nasa7_poly().g_over_rt(temperature_k)
    }
}
