use serde_json::json;

use crate::{SyspackError, SyspackManifest, SystemKind};

#[test]
fn spaceplane_rde_rbcc_round_trips_and_validates_tanks() {
    let manifest_json = json!({
        "schema_version": 3,
        "id": "rde_spaceplane-1",
        "name": "RDE Spaceplane",
        "version": "1.0.0",
        "kind": "Spaceplane",
        "assets": {},
        "components": [{
            "key": "airframe",
            "name": "Airframe",
            "parent": null,
            "translation_m": [0.0, 0.0, 0.0],
            "dry_mass_kg": 12000.0,
            "dry_inertia_body": [[1.0e5, 0.0, 0.0], [0.0, 4.0e5, 0.0], [0.0, 0.0, 4.5e5]],
            "initial_fluid_mass_kg": 0.0,
            "initial_payload_mass_kg": 0.0,
            "attached": true,
            "thermal_capacity_j_k": 5.0e6,
            "nominal_power_w": 0.0
        }],
        "dynamics": { "MultibodyComposed": { "aero_elements": [] } },
        "devices": [],
        "subsystems": {
            "tanks": [{
                "id": 1,
                "site": "airframe",
                "center_local_m": [0.0, 0.0, 0.0],
                "geometry": { "Sphere": { "radius_m": 1.2 } },
                "species": "LiquidHydrogen",
                "capacity_mass_kg": 500.0,
                "initial_mass_kg": 450.0,
                "feed_regime": "BladderOrDiaphragm"
            }],
            "rde_rbcc_engines": [{
                "site": "airframe",
                "mount_offset_local_m": [-5.0, 0.0, 0.2],
                "thrust_axis_local": [1.0, 0.0, 0.0],
                "capture_area_m2": 0.85,
                "design_mach": 5.0,
                "min_start_mach": 1.6,
                "isolator_length_to_height": 9.0,
                "aoa_distortion_limit_rad": 0.22,
                "spillage_drag_coeff": 0.45,
                "annulus_area_m2": 0.16,
                "nozzle_area_ratio": 6.0,
                "eap_gain_coeff": 0.35,
                "wall_area_m2": 3.2,
                "wall_stanton": 2.8e-3,
                "ejector_rocket_thrust_n": 85000.0,
                "rocket_isp_vac_s": 430.0,
                "rocket_isp_sl_s": 365.0,
                "rocket_o_f_ratio": 6.0,
                "fuel_tank": 1
            }]
        }
    });
    let parsed = SyspackManifest::parse(manifest_json.to_string().as_bytes()).unwrap();
    assert_eq!(parsed.kind, SystemKind::Spaceplane);
    assert_eq!(parsed.subsystems.rde_rbcc_engines.len(), 1);
    let bytes = serde_json::to_vec(&parsed).unwrap();
    assert_eq!(SyspackManifest::parse(&bytes).unwrap(), parsed);

    let mut bad = manifest_json;
    bad["subsystems"]["rde_rbcc_engines"][0]["oxidizer_tank"] = json!(99);
    assert!(matches!(
        SyspackManifest::parse(bad.to_string().as_bytes()),
        Err(SyspackError::InvalidSubsystem { .. })
    ));
}
