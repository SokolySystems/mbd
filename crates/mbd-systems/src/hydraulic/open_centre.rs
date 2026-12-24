use alloc::vec::Vec;

use crate::error::{
    SystemsError, check_finite, check_non_negative, check_positive, check_unit_interval,
};

/// A pump of fixed displacement turned by a shaft, with a check valve at its outlet.
///
/// Its flow is `displacement_m3_rad * speed - leak_m3_s_pa * pressure`, never below zero:
/// when its leak would take more than it displaces, the check valve closes, and the
/// circuit neither flows back through the pump nor bears on it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HydraulicPumpSpec {
    /// Volume displaced per radian of shaft travel, m³/rad.
    pub displacement_m3_rad: f64,
    /// Internal leak per unit of pressure, m³/s per Pa.
    pub leak_m3_s_pa: f64,
}

impl HydraulicPumpSpec {
    /// Validates the pump's figures.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive(
            "hydraulic_pump.displacement_m3_rad",
            self.displacement_m3_rad,
        )?;
        check_non_negative("hydraulic_pump.leak_m3_s_pa", self.leak_m3_s_pa)?;
        Ok(())
    }

    /// Flow delivered at `speed_rad_s` against `pressure_pa`, m³/s.
    pub fn flow_m3_s(&self, speed_rad_s: f64, pressure_pa: f64) -> f64 {
        (self.displacement_m3_rad * speed_rad_s - self.leak_m3_s_pa * pressure_pa).max(0.0)
    }

    /// Torque the pump asks of its shaft at `speed_rad_s` with the circuit at
    /// `pressure_pa`, N·m.
    ///
    /// The displacement times the pressure at the pump's own outlet. That is the
    /// pressure of the circuit while the pump can hold it. A pump too slow or too worn
    /// for that works against its own leak alone, behind its closed check valve, and a
    /// pump at rest asks nothing.
    pub fn shaft_torque_nm(&self, speed_rad_s: f64, pressure_pa: f64) -> f64 {
        self.displacement_m3_rad * self.outlet_pressure_pa(speed_rad_s, pressure_pa)
    }

    /// Pressure at the pump's own outlet, before its check valve, with the circuit at
    /// `pressure_pa`, Pa.
    ///
    /// The pressure of the circuit as long as the leak at that pressure takes no more
    /// than the pump displaces. Otherwise the pressure at which the leak takes all the
    /// pump displaces, and none for a pump at rest.
    fn outlet_pressure_pa(&self, speed_rad_s: f64, pressure_pa: f64) -> f64 {
        let displaced_m3_s = self.displacement_m3_rad * speed_rad_s;
        if displaced_m3_s <= 0.0 {
            0.0
        } else if self.leak_m3_s_pa * pressure_pa <= displaced_m3_s {
            pressure_pa
        } else {
            (displaced_m3_s / self.leak_m3_s_pa).min(pressure_pa)
        }
    }
}

/// An open-centre circuit: pumps that circulate freely through a bypass until an
/// actuator is selected.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OpenCentreSpec {
    /// Pressure at which the relief valve opens, Pa.
    pub relief_pa: f64,
    /// Pressure at which the pumps circulate through the open bypass, Pa. A selected
    /// actuator does not bring the circuit below it.
    pub idle_pa: f64,
    /// Fluid the reservoir holds when full, m³.
    pub reservoir_m3: f64,
}

impl OpenCentreSpec {
    /// Validates the circuit's figures; the idle pressure may not exceed the relief.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("open_centre.relief_pa", self.relief_pa)?;
        check_non_negative("open_centre.idle_pa", self.idle_pa)?;
        check_positive("open_centre.reservoir_m3", self.reservoir_m3)?;
        if self.idle_pa > self.relief_pa {
            return Err(SystemsError::InvalidConfig {
                detail: alloc::format!(
                    "open-centre idle pressure ({}) exceeds relief pressure ({})",
                    self.idle_pa,
                    self.relief_pa
                ),
            });
        }
        Ok(())
    }
}

/// Fluid of an open-centre circuit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OpenCentreState {
    /// Fluid in the reservoir, m³.
    pub fluid_m3: f64,
}

impl OpenCentreState {
    /// A circuit whose reservoir is full.
    pub fn full(spec: &OpenCentreSpec) -> Self {
        Self {
            fluid_m3: spec.reservoir_m3,
        }
    }
}

/// A linear actuator with the same area on both sides of its piston.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ActuatorSpec {
    /// Identifier of the actuator.
    pub id: u16,
    /// Piston area, m².
    pub area_m2: f64,
    /// Travel from one end to the other, m.
    pub stroke_m: f64,
}

impl ActuatorSpec {
    /// Validates the actuator's figures.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_positive("actuator.area_m2", self.area_m2)?;
        check_positive("actuator.stroke_m", self.stroke_m)?;
        Ok(())
    }
}

/// Where an actuator stands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ActuatorState {
    /// Share of the stroke travelled, 0 at one end and 1 at the other.
    pub position: f64,
}

/// What is asked of one actuator during a step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ActuatorDemand {
    /// Actuator asked.
    pub id: u16,
    /// +1 to move toward position 1, -1 toward position 0, 0 to hold.
    pub direction: i8,
    /// Force that resists the motion asked, N; negative when the load helps.
    pub load_n: f64,
}

/// What the caller gives for one step of an open-centre circuit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OpenCentreInput<'a> {
    /// Shaft speed of each pump, rad/s, in the order of the pumps.
    pub pump_speed_rad_s: &'a [f64],
    /// What is asked of the actuators. An actuator that no demand names holds.
    pub demands: &'a [ActuatorDemand],
    /// Fluid lost overboard, m³/s.
    pub leak_m3_s: f64,
    /// Duration of the step, s.
    pub dt_s: f64,
}

/// What an open-centre circuit shows after a step.
#[derive(Debug, Clone, PartialEq)]
pub struct OpenCentreOutput {
    /// Pressure of the circuit, Pa: what the pumps deliver into, after their check
    /// valves. A pump that cannot hold it has less at its own outlet.
    pub pressure_pa: f64,
    /// Flow each pump delivers, m³/s, in the order of the pumps.
    pub pump_flow_m3_s: Vec<f64>,
    /// Whether the bypass is closed because an actuator is asked to move.
    pub loaded: bool,
    /// Fluid left in the reservoir, m³.
    pub fluid_m3: f64,
}

/// An actuator that is asked to move.
#[derive(Clone, Copy)]
struct Selected {
    /// Index of the actuator among the specifications.
    index: usize,
    /// +1.0 toward position 1, -1.0 toward position 0.
    direction: f64,
    /// Pressure that just moves the load, Pa.
    need_pa: f64,
    /// Volume the actuator takes over its whole stroke, m³.
    swept_m3: f64,
    /// Share of the stroke still to travel in the direction asked, 0 to 1.
    room: f64,
}

impl Selected {
    /// Volume the actuator takes to reach the end of its stroke, m³.
    fn room_m3(&self) -> f64 {
        self.room * self.swept_m3
    }
}

/// Advances an open-centre circuit by `input.dt_s`.
///
/// While no demand asks an actuator to move, the bypass is open: the pumps circulate to
/// the reservoir at `idle_pa`, or at the most the circuit can reach when that is less.
///
/// A demand with a direction closes the bypass. An actuator can move while it has stroke
/// left in the direction asked and the pressure its load needs, `load_n / area_m2`, is
/// within what the circuit can reach: the relief setting, or the pressure at which the
/// leaks of the pumps take all that the pumps displace when that is less. The pressure
/// of the circuit is the greatest need among the actuators that can move, and never
/// less than the pressure it idles at: a load that is light, or that helps the motion,
/// still leaves the fluid its way through the lines to the reservoir. When none can
/// move, the pressure is the most the circuit can reach, and the pumps discharge over
/// the relief valve. Pumps too slow or too worn to hold the idle pressure lose all they
/// displace to their own leaks at the pressure they do reach: they move no actuator, not
/// even one without a load.
///
/// The volume the pumps deliver in the step at that pressure is shared equally among
/// the actuators that can move. One that reaches the end of its stroke on less than
/// its share leaves the rest to those still moving, so the travel of an actuator does
/// not depend on the order of `actuators`, but for the rounding of the last bit where
/// three or more share. What is left when all have reached their ends returns to the
/// reservoir. An actuator that is not asked to move holds its
/// position.
///
/// An actuator returns as much fluid as it takes, so the reservoir changes by the leak
/// alone: `input.leak_m3_s` drains it until it is empty. A circuit whose reservoir is
/// empty when the step begins has no flow and no pressure.
pub fn step_open_centre(
    spec: &OpenCentreSpec,
    pumps: &[HydraulicPumpSpec],
    actuators: &[ActuatorSpec],
    state: &mut OpenCentreState,
    actuator_states: &mut [ActuatorState],
    input: &OpenCentreInput<'_>,
) -> Result<OpenCentreOutput, SystemsError> {
    check_circuit(spec, pumps, state, input)?;
    check_actuators(actuators, actuator_states, input.demands)?;

    let wet = state.fluid_m3 > 0.0;
    let top_pa = if wet {
        top_pressure_pa(spec.relief_pa, pumps, input.pump_speed_rad_s)
    } else {
        0.0
    };
    let selected = gather_selected(actuators, actuator_states, input.demands);
    let loaded = !selected.is_empty();
    let movers: Vec<Selected> = selected
        .into_iter()
        .filter(|actuator| actuator.room > 0.0 && actuator.need_pa <= top_pa)
        .collect();
    let idle_pa = spec.idle_pa.min(top_pa);
    let pressure_pa = if loaded {
        loaded_pressure_pa(&movers, idle_pa, top_pa)
    } else {
        idle_pa
    };

    let mut pump_flow_m3_s = Vec::with_capacity(pumps.len());
    let mut total_m3_s = 0.0;
    for (pump, &speed_rad_s) in pumps.iter().zip(input.pump_speed_rad_s) {
        let flow_m3_s = if wet {
            pump.flow_m3_s(speed_rad_s, pressure_pa)
        } else {
            0.0
        };
        total_m3_s += check_finite("open_centre.pump_flow_m3_s", flow_m3_s)?;
        pump_flow_m3_s.push(flow_m3_s);
    }
    let volume_m3 = check_finite("open_centre.pump_volume_m3", total_m3_s * input.dt_s)?;

    move_actuators(&movers, actuator_states, volume_m3);
    let lost_m3 = (input.leak_m3_s * input.dt_s).min(state.fluid_m3);
    state.fluid_m3 -= lost_m3;
    Ok(OpenCentreOutput {
        pressure_pa,
        pump_flow_m3_s,
        loaded,
        fluid_m3: state.fluid_m3,
    })
}

/// Refuses a bad circuit, bad pumps or a bad step before anything moves.
fn check_circuit(
    spec: &OpenCentreSpec,
    pumps: &[HydraulicPumpSpec],
    state: &OpenCentreState,
    input: &OpenCentreInput<'_>,
) -> Result<(), SystemsError> {
    spec.validate()?;
    check_non_negative("open_centre.dt_s", input.dt_s)?;
    check_non_negative("open_centre.leak_m3_s", input.leak_m3_s)?;
    check_non_negative("open_centre.fluid_m3", state.fluid_m3)?;
    if state.fluid_m3 > spec.reservoir_m3 {
        return Err(SystemsError::InvalidParameter {
            field: "open_centre.fluid_m3",
            value: state.fluid_m3,
        });
    }
    if pumps.len() != input.pump_speed_rad_s.len() {
        return Err(SystemsError::InvalidConfig {
            detail: alloc::format!(
                "{} shaft speeds given for {} hydraulic pumps",
                input.pump_speed_rad_s.len(),
                pumps.len()
            ),
        });
    }
    for (pump, &speed_rad_s) in pumps.iter().zip(input.pump_speed_rad_s) {
        pump.validate()?;
        check_non_negative("open_centre.pump_speed_rad_s", speed_rad_s)?;
    }
    Ok(())
}

/// Refuses bad actuators, positions or demands before anything moves.
fn check_actuators(
    actuators: &[ActuatorSpec],
    states: &[ActuatorState],
    demands: &[ActuatorDemand],
) -> Result<(), SystemsError> {
    if actuators.len() != states.len() {
        return Err(SystemsError::InvalidConfig {
            detail: alloc::format!(
                "{} actuator states given for {} actuators",
                states.len(),
                actuators.len()
            ),
        });
    }
    for (index, (actuator, state)) in actuators.iter().zip(states).enumerate() {
        actuator.validate()?;
        check_unit_interval("actuator.position", state.position)?;
        if actuators
            .iter()
            .take(index)
            .any(|seen| seen.id == actuator.id)
        {
            return Err(SystemsError::DuplicateId {
                kind: "hydraulic actuator",
                id: alloc::format!("{}", actuator.id),
            });
        }
    }
    for (index, demand) in demands.iter().enumerate() {
        if !actuators.iter().any(|actuator| actuator.id == demand.id) {
            return Err(SystemsError::UnknownId {
                kind: "hydraulic actuator",
                id: alloc::format!("{}", demand.id),
            });
        }
        if demands.iter().take(index).any(|seen| seen.id == demand.id) {
            return Err(SystemsError::DuplicateId {
                kind: "actuator demand",
                id: alloc::format!("{}", demand.id),
            });
        }
        if !(-1..=1).contains(&demand.direction) {
            return Err(SystemsError::InvalidParameter {
                field: "actuator_demand.direction",
                value: f64::from(demand.direction),
            });
        }
        check_finite("actuator_demand.load_n", demand.load_n)?;
    }
    Ok(())
}

/// The most the circuit can reach with the bypass closed, Pa: the relief setting, or
/// the pressure at which the leak of the best pump takes all it displaces when no pump
/// can hold the relief setting.
fn top_pressure_pa(relief_pa: f64, pumps: &[HydraulicPumpSpec], speeds_rad_s: &[f64]) -> f64 {
    pumps
        .iter()
        .zip(speeds_rad_s)
        .fold(0.0_f64, |top_pa, (pump, &speed_rad_s)| {
            top_pa.max(pump.outlet_pressure_pa(speed_rad_s, relief_pa))
        })
}

/// The actuators that are asked to move, in the order of their specifications.
fn gather_selected(
    actuators: &[ActuatorSpec],
    states: &[ActuatorState],
    demands: &[ActuatorDemand],
) -> Vec<Selected> {
    let mut selected = Vec::new();
    for (index, (actuator, state)) in actuators.iter().zip(states).enumerate() {
        let Some(demand) = demands.iter().find(|demand| demand.id == actuator.id) else {
            continue;
        };
        if demand.direction == 0 {
            continue;
        }
        let extending = demand.direction > 0;
        selected.push(Selected {
            index,
            direction: if extending { 1.0 } else { -1.0 },
            need_pa: demand.load_n.max(0.0) / actuator.area_m2,
            swept_m3: actuator.area_m2 * actuator.stroke_m,
            room: if extending {
                1.0 - state.position
            } else {
                state.position
            },
        });
    }
    selected
}

/// Pressure with the bypass closed, Pa: what the heaviest load that can move needs and
/// no less than `idle_pa`, which the fluid takes to circulate, or the most the circuit
/// can reach when nothing can move.
fn loaded_pressure_pa(movers: &[Selected], idle_pa: f64, top_pa: f64) -> f64 {
    if movers.is_empty() {
        return top_pa;
    }
    movers
        .iter()
        .fold(idle_pa, |need_pa, mover| need_pa.max(mover.need_pa))
}

/// Shares `volume_m3` equally among the actuators that can move.
///
/// They are served from the one nearest the end of its stroke. One that reaches its
/// end on an equal share of what is left takes what it needs and leaves the rest to
/// the others; those that cannot reach theirs travel on equal shares of that rest. The
/// outcome is the same in whatever order the actuators are listed.
fn move_actuators(movers: &[Selected], states: &mut [ActuatorState], volume_m3: f64) {
    let mut nearest_first: Vec<&Selected> = movers.iter().collect();
    nearest_first.sort_by(|a, b| a.room_m3().total_cmp(&b.room_m3()));
    let mut waiting = movers.iter().fold(0.0_f64, |count, _| count + 1.0);
    let mut left_m3 = volume_m3;
    let mut queue = nearest_first.into_iter().peekable();
    while let Some(mover) = queue.next_if(|mover| left_m3 / waiting >= mover.room_m3()) {
        if let Some(state) = states.get_mut(mover.index) {
            state.position = if mover.direction > 0.0 { 1.0 } else { 0.0 };
        }
        left_m3 -= mover.room_m3();
        waiting -= 1.0;
    }
    for mover in queue {
        let travelled = left_m3 / waiting / mover.swept_m3;
        if let Some(state) = states.get_mut(mover.index) {
            state.position = (state.position + mover.direction * travelled).clamp(0.0, 1.0);
        }
    }
}
