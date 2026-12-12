use super::*;

#[test]
fn earth_isa_sea_level_matches_standard_values() {
    let air = AmbientGas::earth_air(101_325.0, 288.15).unwrap();
    assert!((air.molar_mass_kg_mol() - 0.028_965).abs() < 2e-6);
    assert!((air.density_kg_m3 - 1.225).abs() < 1e-3);
    assert!((air.sound_speed_m_s - 340.29).abs() < 0.2);
    assert!((air.adiabatic_index() - 1.400).abs() < 2e-3);
    assert!((air.dynamic_viscosity_pa_s - 1.789e-5).abs() < 2e-7);
    assert!((air.sutton_graves_k() - SUTTON_GRAVES_K_EARTH).abs() < 1e-6);
    assert!(air.knudsen_number(1.0) < 1e-6);
}

#[test]
fn mars_co2_air_matches_low_sound_speed_and_heating_constant() {
    let mars = AmbientGas::mars_air(610.0, 215.0).unwrap();
    assert!(mars.mole_fraction(GasSpecies::CO2) > 0.95);
    assert!((mars.molar_mass_kg_mol() - 0.043_34).abs() < 2e-4);
    assert!((mars.density_kg_m3 - 0.0148).abs() < 1e-3);
    assert!((225.0..240.0).contains(&mars.sound_speed_m_s));
    assert!((mars.sutton_graves_k() - SUTTON_GRAVES_K_MARS).abs() < 2e-6);
    assert!(mars.oxidizer_mass_fraction() < 0.002);
}

#[test]
fn vleo_partial_number_densities_recover_exact_atomic_oxygen_species() {
    let n_o = 2.0e15_f64;
    let n_n2 = 4.0e14_f64;
    let n_he = 1.0e14_f64;
    let gas = AmbientGas::from_partial_number_densities(
        900.0,
        &[
            (GasSpecies::AtomicO, n_o),
            (GasSpecies::N2, n_n2),
            (GasSpecies::He, n_he),
        ],
    )
    .unwrap();
    assert!((gas.total_number_density_m3() - (n_o + n_n2 + n_he)).abs() < 1.0);
    assert!((gas.number_density_m3(GasSpecies::AtomicO) - n_o).abs() < 10.0);
    let expected_rho_o = n_o * GasSpecies::AtomicO.molecular_mass_kg();
    assert!((gas.mass_density_of(GasSpecies::AtomicO) - expected_rho_o).abs() < 1e-18);
    assert!(gas.knudsen_number(2.0) > 10.0);
    assert!(gas.oxidizer_mass_fraction() > 0.6);
}

#[test]
fn humid_air_lowers_density_relative_to_dry_air() {
    let dry = AmbientGas::earth_air(101_325.0, 303.15).unwrap();
    let humid_comp = GasComposition::earth_humid_air(0.8, 303.15, 101_325.0).unwrap();
    let humid = AmbientGas::from_state_and_composition(101_325.0, 303.15, humid_comp).unwrap();
    assert!(humid.humidity_mass_fraction() > 0.01);
    assert!(humid.density_kg_m3 < dry.density_kg_m3);
}

#[test]
fn vacuum_and_duplicate_species_behave_cleanly() {
    assert!(AmbientGas::VACUUM.is_vacuum());
    assert_eq!(AmbientGas::VACUUM.knudsen_number(1.0), f64::INFINITY);
    let comp = GasComposition::from_mole_fractions(&[(GasSpecies::N2, 3.0), (GasSpecies::N2, 1.0)])
        .unwrap();
    assert_eq!(comp.as_slice().len(), 1);
    assert!((comp.mole_fraction(GasSpecies::N2) - 1.0).abs() < 1e-12);

    assert!(GasComposition::from_mole_fractions(&[(GasSpecies::N2, -0.1)]).is_err());
    assert!(AmbientGas::earth_air(-1.0, 288.0).is_err());
}

#[test]
fn ionized_eleven_species_and_planetary_mixtures_compute_conductivity_and_prandtl() {
    let air = AmbientGas::earth_air(101_325.0, 300.0).unwrap();
    let kappa = air.thermal_conductivity_w_m_k();
    let pr = air.prandtl_number();
    assert!((0.020..0.032).contains(&kappa), "kappa={kappa}");
    assert!((0.65..0.78).contains(&pr), "pr={pr}");

    assert!((GasComposition::venus_air().mole_fraction(GasSpecies::CO2) - 0.965).abs() < 1e-12);
    assert!((GasComposition::titan_air().mole_fraction(GasSpecies::CH4) - 0.049).abs() < 1e-12);
    assert!((GasComposition::jupiter_air().mole_fraction(GasSpecies::H2) - 0.898).abs() < 1e-12);

    let plasma = GasComposition::from_mole_fractions(&[
        (GasSpecies::N2, 0.30),
        (GasSpecies::O2, 0.02),
        (GasSpecies::AtomicO, 0.30),
        (GasSpecies::AtomicN, 0.25),
        (GasSpecies::NO, 0.05),
        (GasSpecies::N2Plus, 0.01),
        (GasSpecies::O2Plus, 0.01),
        (GasSpecies::NOPlus, 0.02),
        (GasSpecies::OPlus, 0.01),
        (GasSpecies::NPlus, 0.01),
        (GasSpecies::Electron, 0.02),
    ])
    .unwrap();
    assert_eq!(plasma.as_slice().len(), 11);
    let hot = AmbientGas::from_state_and_composition(5_000.0, 7_500.0, plasma).unwrap();
    assert!(hot.thermal_conductivity_w_m_k() > 0.1);
}

#[test]
fn nasa7_polynomials_match_standard_formation_enthalpies_and_thermodynamic_identities() {
    let checks = [
        (GasSpecies::H2, 0.0),
        (GasSpecies::O2, 0.0),
        (GasSpecies::N2, 0.0),
        (GasSpecies::H2O, -241_825.0),
        (GasSpecies::CO2, -393_508.0),
        (GasSpecies::CH4, -74_600.0),
        (GasSpecies::OH, 39_347.0),
        (GasSpecies::CO, -110_529.0),
        (GasSpecies::H, 217_997.0),
        (GasSpecies::AtomicO, 249_174.0),
        (GasSpecies::C2H4, 52_500.0),
    ];
    for (sp, expected_j_mol) in checks {
        let hf = sp.standard_formation_enthalpy_j_mol();
        assert!(
            (hf - expected_j_mol).abs() < 50.0,
            "{:?}: Hf298={hf} vs {expected_j_mol}",
            sp
        );
        let poly = sp.nasa7_poly();
        let dt = 1.0e-3;
        let cp_lo = poly.molar_cp_j_mol_k(poly.t_mid - dt);
        let cp_hi = poly.molar_cp_j_mol_k(poly.t_mid + dt);
        assert!(
            (cp_lo - cp_hi).abs() < 0.05,
            "{:?} cp jump across t_mid",
            sp
        );
        for t in [400.0_f64, 1500.0, 2800.0] {
            let eps = 1.0e-3;
            let dh_dt = (sp.specific_enthalpy_j_kg(t + eps) - sp.specific_enthalpy_j_kg(t - eps))
                / (2.0 * eps);
            let cp = sp.specific_cp_j_kg_k(t);
            assert!((dh_dt - cp).abs() / cp < 1e-6, "{:?} @ {t} K", sp);
            let ds_dt = (sp.specific_entropy_j_kg_k(t + eps) - sp.specific_entropy_j_kg_k(t - eps))
                / (2.0 * eps);
            assert!(
                (ds_dt - cp / t).abs() / (cp / t) < 1e-6,
                "{:?} s @ {t} K",
                sp
            );
        }
    }
    // H2 + 0.5 O2 -> H2O combustion heat release ~ 120 MJ/kg of H2
    let m_h2 = GasSpecies::H2.molar_mass_kg_mol();
    let m_o2 = GasSpecies::O2.molar_mass_kg_mol();
    let m_h2o = GasSpecies::H2O.molar_mass_kg_mol();
    let dh_rxn_per_kg_h2 = (m_h2 * GasSpecies::H2.specific_enthalpy_j_kg(298.15)
        + 0.5 * m_o2 * GasSpecies::O2.specific_enthalpy_j_kg(298.15)
        - m_h2o * GasSpecies::H2O.specific_enthalpy_j_kg(298.15))
        / m_h2;
    assert!(
        (dh_rxn_per_kg_h2 - 1.1996e8).abs() < 2.0e5,
        "dh={dh_rxn_per_kg_h2}"
    );
}
