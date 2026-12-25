//! A starter-generator: one direct-current machine on a shaft that is a motor, a
//! generator, or off.
//!
//! It keeps no state. Before a solve of the network [`machine_terminal`] gives the
//! machine as a [`SourceTerminal`] for the speed its shaft has; after it
//! [`machine_torque_nm`] gives the torque on the shaft for the current and the voltage
//! the network found, and whoever owns the shaft (an engine, a rotor) adds that torque
//! to its own.
//! When to motor, when to generate and when to let go is the host's control.

use mbd_core::ComponentId;

use super::network::{BranchId, SourceTerminal};
use crate::error::{SystemsError, check_finite, check_non_negative, check_positive};

/// A starter-generator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StarterGeneratorSpec {
    /// Component the machine belongs to.
    pub component: ComponentId,
    /// Back-EMF and torque constant, V·s/rad, which is the same as N·m/A.
    pub volt_per_rad_s: f64,
    /// Resistance of the armature, ohm. It limits the current of the motor and heats
    /// the machine in both modes.
    pub armature_ohm: f64,
    /// Voltage the regulator holds with no current when the machine generates, V.
    pub regulated_v: f64,
    /// Fall of the regulated voltage for each ampere the generator gives, ohm. The
    /// regulator makes up for what the armature loses, so this is far less than
    /// `armature_ohm`. It may be zero when the feeder of the machine has resistance.
    pub regulation_ohm: f64,
    /// Current limit of the regulator, A. Passed as [`SourceTerminal::limit_a`] when
    /// generating; see that field for the retry allowance.
    pub rated_a: f64,
    /// Shaft speed below which the machine cannot generate, rad/s.
    pub cut_in_rad_s: f64,
    /// Drag torque of the turning machine for each rad/s, N·m·s/rad.
    pub drag_nm_per_rad_s: f64,
}

impl StarterGeneratorSpec {
    /// Refuses figures that are not finite, a constant, an armature resistance, a
    /// voltage or a cut-in speed that is not above zero, and a regulation resistance,
    /// a current limit or a drag below zero.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("starter_generator.volt_per_rad_s", self.volt_per_rad_s)?;
        check_positive("starter_generator.armature_ohm", self.armature_ohm)?;
        check_positive("starter_generator.regulated_v", self.regulated_v)?;
        check_non_negative("starter_generator.regulation_ohm", self.regulation_ohm)?;
        check_non_negative("starter_generator.rated_a", self.rated_a)?;
        check_positive("starter_generator.cut_in_rad_s", self.cut_in_rad_s)?;
        check_non_negative(
            "starter_generator.drag_nm_per_rad_s",
            self.drag_nm_per_rad_s,
        )?;
        Ok(())
    }
}

/// What a starter-generator is asked to be.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MachineMode {
    /// Off the network: it only drags.
    #[default]
    Off,
    /// A motor that turns the shaft with current from its bus bar.
    Motor,
    /// A generator that feeds its bus bar from the shaft.
    Generator,
}

/// The machine as its bus bar sees it at the shaft speed `shaft_rad_s`, on the feeder
/// `branch`; `None` when it is off the network.
///
/// A motor is its back-EMF, `volt_per_rad_s · shaft_rad_s`, behind the armature. It
/// takes current and gives none: at rest it is the armature resistance alone, and the
/// current falls as the shaft speeds up. A generator at or above `cut_in_rad_s` is
/// `regulated_v` behind `regulation_ohm` up to `rated_a`, and takes no current: the
/// regulator holds the voltage at the posts whatever the armature loses, and asked
/// for more than `rated_a` it lets the voltage fall as far as it must. Below that
/// speed the generator is off the network, like a machine that is off.
pub fn machine_terminal(
    spec: &StarterGeneratorSpec,
    mode: MachineMode,
    shaft_rad_s: f64,
    branch: BranchId,
) -> Result<Option<SourceTerminal>, SystemsError> {
    spec.validate()?;
    check_non_negative("starter_generator.shaft_rad_s", shaft_rad_s)?;
    let terminal = match mode {
        MachineMode::Off => None,
        MachineMode::Motor => Some(SourceTerminal {
            branch,
            open_circuit_v: spec.volt_per_rad_s * shaft_rad_s,
            resistance_ohm: spec.armature_ohm,
            limit_a: 0.0,
            accepts_current: true,
        }),
        MachineMode::Generator if shaft_rad_s >= spec.cut_in_rad_s => Some(SourceTerminal {
            branch,
            open_circuit_v: spec.regulated_v,
            resistance_ohm: spec.regulation_ohm,
            limit_a: spec.rated_a,
            accepts_current: false,
        }),
        MachineMode::Generator => None,
    };
    Ok(terminal)
}

/// Torque of the machine on its shaft, N·m, positive when it drives the shaft, for the
/// current and the voltage the network found.
///
/// `current_a` is the current of the machine's terminal as the network gives it:
/// positive out of the machine, so negative while a motor takes current. `terminal_v`
/// is the voltage at the posts of the machine: that of its bus bar, and with a feeder
/// that has resistance, what the feeder loses on top of it.
///
/// A motor drives with `volt_per_rad_s` times the current it takes. A generator at or
/// above `cut_in_rad_s` loads the shaft with the power it makes over the shaft speed:
/// what leaves its posts, `terminal_v · current_a`, and what heats its armature,
/// `current_a² · armature_ohm`. At its current limit the posts stand below
/// `regulated_v`, and the shaft is loaded with less. Every turning machine also drags
/// with `drag_nm_per_rad_s · shaft_rad_s`. A machine that is off, or a generator below
/// its cut-in speed, has no current and only drags.
pub fn machine_torque_nm(
    spec: &StarterGeneratorSpec,
    mode: MachineMode,
    current_a: f64,
    terminal_v: f64,
    shaft_rad_s: f64,
) -> Result<f64, SystemsError> {
    spec.validate()?;
    check_finite("starter_generator.current_a", current_a)?;
    check_non_negative("starter_generator.terminal_v", terminal_v)?;
    check_non_negative("starter_generator.shaft_rad_s", shaft_rad_s)?;
    let drag_nm = spec.drag_nm_per_rad_s * shaft_rad_s;
    let electric_nm = match mode {
        MachineMode::Motor => spec.volt_per_rad_s * current_a,
        MachineMode::Generator if shaft_rad_s >= spec.cut_in_rad_s => {
            // The voltage the armature makes inside stands above the posts by what
            // the armature loses.
            let inside_v = terminal_v + current_a * spec.armature_ohm;
            inside_v * current_a / shaft_rad_s
        }
        MachineMode::Off | MachineMode::Generator => 0.0,
    };
    let torque_nm = 0.0 - electric_nm - drag_nm;
    if !torque_nm.is_finite() {
        // Only a current or a speed too large for the arithmetic comes to this.
        return Err(SystemsError::InvalidParameter {
            field: "starter_generator.current_a",
            value: current_a,
        });
    }
    Ok(torque_nm)
}
