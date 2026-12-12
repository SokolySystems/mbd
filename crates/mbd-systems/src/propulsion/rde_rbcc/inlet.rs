use super::{RdeOperatingMode, RdeRbccSpec, RdeRbccState, RdeRbccStepInput};

pub(super) struct InletStepEval {
    pub effective_mode: RdeOperatingMode,
}

/// Evaluates supersonic diffuser recovery, Waltrup-Billig isolator shock-train margin,
/// and shock-train expulsion / hysteresis restart dynamics.
pub(super) fn step_inlet_isolator(
    spec: &RdeRbccSpec,
    state: &mut RdeRbccState,
    input: &RdeRbccStepInput,
    mach: f64,
    commanded: RdeOperatingMode,
    equivalence: f64,
) -> InletStepEval {
    if matches!(
        commanded,
        RdeOperatingMode::Off | RdeOperatingMode::PureRocketRde
    ) {
        if input.dt_s > 0.0 {
            state.shock_train_position_frac =
                (state.shock_train_position_frac - input.dt_s * 5.0).max(0.0);
        }
        return InletStepEval {
            effective_mode: commanded,
        };
    }

    let bp_ratio = predicted_backpressure_load(spec, mach, input.angle_of_attack_rad, equivalence);
    let aoa_exceeded = input.angle_of_attack_rad.abs() > spec.inlet.aoa_distortion_limit_rad;
    let target_pos = if aoa_exceeded && mach > spec.inlet.min_start_mach {
        1.15
    } else if matches!(commanded, RdeOperatingMode::AirbreathingRde)
        && mach < spec.inlet.min_start_mach
    {
        1.05
    } else {
        (0.55 * bp_ratio).clamp(0.0, 1.2)
    };

    if input.dt_s > 0.0 {
        let tau_iso = 0.04;
        let alpha = 1.0 - libm::exp(-input.dt_s / tau_iso);
        state.shock_train_position_frac += (target_pos - state.shock_train_position_frac) * alpha;
    }

    let was_unstarted = state.active_mode == RdeOperatingMode::Unstarted;
    let effective_mode = if matches!(commanded, RdeOperatingMode::AirbreathingRde) {
        if state.shock_train_position_frac >= 1.0
            || (was_unstarted && state.shock_train_position_frac > 0.72)
        {
            RdeOperatingMode::Unstarted
        } else {
            RdeOperatingMode::AirbreathingRde
        }
    } else if state.shock_train_position_frac >= 1.15 {
        RdeOperatingMode::Unstarted
    } else {
        commanded
    };

    InletStepEval { effective_mode }
}

/// Computes ratio of combustor backpressure rise to Waltrup-Billig isolator capacity.
pub(super) fn predicted_backpressure_load(
    spec: &RdeRbccSpec,
    mach: f64,
    aoa_rad: f64,
    equivalence: f64,
) -> f64 {
    let m_iso = (0.55 * mach).clamp(1.05, 4.5);
    let l_h = spec.inlet.isolator_length_to_height.max(1.0);
    // Waltrup-Billig normalized isolator pressure-rise capacity scaling
    let waltrup_capacity = (1.0 + 0.5 * (m_iso * m_iso - 1.0) * (l_h / 10.0).min(1.4))
        * spec.combustor.isolator_unstart_factor;
    let aoa_ratio = aoa_rad.abs() / spec.inlet.aoa_distortion_limit_rad;
    let aoa_penalty = 1.0 + 1.5 * aoa_ratio * aoa_ratio;
    let comb_rise = 1.0 + 2.2 * equivalence.max(0.0) * (1.0 + 0.25 * spec.combustor.eap_gain_coeff);
    (comb_rise * aoa_penalty) / waltrup_capacity.max(0.5)
}
