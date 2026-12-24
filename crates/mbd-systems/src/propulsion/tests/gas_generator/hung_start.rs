use super::{INLET_K, NORMAL, metered_fuel_kg_s, nothing_given, small_core, state_bits};
use crate::propulsion::{
    GasGeneratorState, GasGeneratorStepInput, GasGeneratorStepOutput, step_gas_generator,
};

/// Step of these runs, s.
const DT_S: f64 = 1.0 / 60.0;
/// Steps in a second.
const SECOND: u32 = 60;

/// A start that hangs. The starter of the normal start lets go for good at 0.12 of full
/// speed, where the fuel does not yet hold the rotor, and the rotor runs down to rest.
/// The spark stays on, and so does the control's fuel until it is cut.
struct HungStart {
    state: GasGeneratorState,
    dt_s: f64,
    ram_fraction: f64,
    starter_engaged: bool,
    fuel_on: bool,
    fuel_cut: bool,
}

impl HungStart {
    fn new(ram_fraction: f64) -> Self {
        Self {
            state: GasGeneratorState::at_rest(INLET_K),
            dt_s: DT_S,
            ram_fraction,
            starter_engaged: true,
            fuel_on: false,
            fuel_cut: false,
        }
    }

    fn step(&mut self) -> GasGeneratorStepOutput {
        let spec = small_core();
        let speed_fraction = self.state.speed_rad_s / spec.full_speed_rad_s;
        self.starter_engaged &= speed_fraction < 0.12;
        self.fuel_on |= speed_fraction >= NORMAL.fuel_from_speed;
        let mut input = nothing_given();
        input.spark = true;
        input.ram_fraction = self.ram_fraction;
        if self.starter_engaged {
            input.shaft_torque_nm = NORMAL.starter_torque_nm;
        }
        if self.fuel_on && !self.fuel_cut {
            input.fuel_kg_s = metered_fuel_kg_s(speed_fraction);
        }
        step_gas_generator(&spec, &mut self.state, &input, self.dt_s).unwrap()
    }

    /// Takes `steps` steps and returns the highest probe temperature after any, K.
    fn advance(&mut self, steps: u32) -> f64 {
        let mut peak_k = 0.0_f64;
        for _ in 0..steps {
            peak_k = peak_k.max(self.step().probe_k);
        }
        peak_k
    }
}

#[test]
fn a_core_at_rest_goes_cold_whether_the_air_stands_or_stirs() {
    // Still air, and air that hardly moves. The fuel is left on, or cut while the rotor
    // runs down with a hot flame.
    for ram_fraction in [0.0, 1.0e-12, 1.0e-5] {
        for cut_at_s in [None, Some(40), Some(50)] {
            let mut run = HungStart::new(ram_fraction);
            let on_s = cut_at_s.unwrap_or(120);
            let peak_k = run.advance(on_s * SECOND);
            assert!(peak_k > 1_500.0, "the start was never hot: {peak_k} K");
            run.fuel_cut = cut_at_s.is_some();
            run.advance((120 - on_s) * SECOND);

            // The rotor is at rest and moves no air. No flame stands in it, and the
            // probe, more than thirty of its 2 s later, reads the inlet.
            for at_s in [120, 600] {
                assert_eq!(run.state.speed_rad_s, 0.0);
                assert!(
                    !run.state.lit && (run.state.probe_k - INLET_K).abs() < 1e-6,
                    "ram air {ram_fraction}, fuel cut at {cut_at_s:?} s: lit {} at {at_s} s, \
                     probe {} K, {} kg pooled",
                    run.state.lit,
                    run.state.probe_k,
                    run.state.pooled_kg
                );
                assert_eq!(run.state.gas_k, INLET_K);
                run.advance(480 * SECOND);
            }

            // What cannot burn pools and drains. Left on, 0.008 kg/s fill the pool until
            // its 20 s drain as much; cut, the pool ends.
            let filled_kg = if run.fuel_cut {
                0.0
            } else {
                0.008 * DT_S / (1.0 - libm::exp(-DT_S / 20.0))
            };
            assert!((run.state.pooled_kg - filled_kg).abs() < 1e-9);
        }
    }
}

#[test]
fn the_gas_does_not_drop_as_a_lit_rotor_slows_through_the_spray_speed() {
    let spec = small_core();
    for dt_s in [1.0 / 120.0, DT_S, 1.0 / 12.0] {
        let mut run = HungStart {
            dt_s,
            ..HungStart::new(0.0)
        };
        while run.starter_engaged
            || run.state.speed_rad_s / spec.full_speed_rad_s >= spec.spray_speed
        {
            run.step();
        }
        // The last step sprayed 0.008 kg/s and burnt all of it. From here on as much
        // dribbles, and the flame goes on burning it: with the air of the slowing rotor
        // the gas gets hotter by 43 to 61 K in a second, and the probe follows it up.
        let before = run.state;
        assert!(before.lit);
        assert_eq!(before.pooled_kg, 0.0);
        let mut last = before;
        let mut burnt_kg = 0.0;
        let steps = (10.0 / dt_s).round();
        for step in 1..=steps as u32 {
            let report = run.step();
            assert!(
                report.gas_k > last.gas_k
                    && report.gas_k < last.gas_k + 65.0 * dt_s
                    && report.probe_k > last.probe_k,
                "step {step} of {dt_s} s below the spray speed: gas from {} K to {} K, probe \
                 from {} K to {} K",
                last.gas_k,
                report.gas_k,
                last.probe_k,
                report.probe_k
            );
            assert!(report.fuel_pooled);
            burnt_kg += report.burnt_fuel_kg_s * dt_s;
            last = run.state;
        }
        // What burns is what the nozzles gave, once.
        let given_kg = 0.008 * dt_s * steps;
        assert!((burnt_kg + run.state.pooled_kg - given_kg).abs() < 1e-14);
    }
}

#[test]
fn a_flame_at_the_nozzles_burns_of_the_dribble_what_it_burnt_before() {
    let spec = small_core();
    // Below the spray speed, in air for 0.12 * (0.098 + 0.3) = 0.04776 kg/s, a flame that
    // burnt 0.008 kg/s at the nozzles in the step before.
    let mut state = GasGeneratorState {
        speed_rad_s: 147.0,
        lit: true,
        manifold_kg: spec.manifold_kg,
        nozzle_burn_kg_s: 0.008,
        ..GasGeneratorState::at_rest(INLET_K)
    };
    let mut give = |fuel_kg_s: f64| {
        let input = GasGeneratorStepInput {
            fuel_kg_s,
            ram_fraction: 0.3,
            ..nothing_given()
        };
        state.speed_rad_s = 147.0;
        let before_kg = state.pooled_kg;
        let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
        let kept_kg = state.pooled_kg - before_kg;
        assert!((report.burnt_fuel_kg_s * DT_S + kept_kg - fuel_kg_s * DT_S).abs() < 1e-17);
        (report.burnt_fuel_kg_s, state)
    };

    // Of 0.01 kg/s it burns those 0.008, and the rest lies in the pool.
    let (burnt_kg_s, state) = give(0.01);
    assert_eq!(burnt_kg_s, 0.008);
    assert!((state.pooled_kg - 0.002 * DT_S).abs() < 1e-17);
    // Given less it burns all that comes, and no more than that when the fuel comes back:
    // the rest goes by way of the pool, whose 2 s bring the burn to all that is given.
    let (_, state) = give(0.006);
    assert_eq!(state.nozzle_burn_kg_s, 0.006);
    for _ in 0..60 * SECOND {
        give(0.01);
    }
    let (burnt_kg_s, state) = give(0.01);
    assert_eq!(state.nozzle_burn_kg_s, 0.006);
    assert!((burnt_kg_s - 0.01).abs() < 1e-12);

    // Its figure means nothing without a flame: the fuel pools and none of it burns.
    let mut out = GasGeneratorState {
        lit: false,
        ..state
    };
    let input = GasGeneratorStepInput {
        fuel_kg_s: 0.01,
        spark: true,
        ram_fraction: 0.3,
        ..nothing_given()
    };
    let report = step_gas_generator(&spec, &mut out, &input, DT_S).unwrap();
    assert!(!report.lit);
    assert_eq!(report.burnt_fuel_kg_s, 0.0);
    assert_eq!(out.nozzle_burn_kg_s, 0.0);
}

#[test]
fn a_saved_state_goes_on_as_the_original() {
    // The hung start to its end, with its state saved every half second as plain figures.
    let mut original = HungStart::new(1.0e-5);
    let mut saved = Vec::new();
    for step in 0..60 * SECOND {
        if step % 30 == 0 {
            let GasGeneratorState {
                speed_rad_s,
                lit,
                manifold_kg,
                pooled_kg,
                nozzle_burn_kg_s,
                gas_k,
                probe_k,
            } = original.state;
            let figures = [
                speed_rad_s,
                manifold_kg,
                pooled_kg,
                nozzle_burn_kg_s,
                gas_k,
                probe_k,
            ];
            let control = (original.starter_engaged, original.fuel_on);
            saved.push((step, lit, figures.map(f64::to_bits), control));
        }
        original.step();
    }
    // Each one restored goes through the spray speed and down to rest to the same bits.
    for (step, lit, bits, (starter_engaged, fuel_on)) in saved {
        let [
            speed_rad_s,
            manifold_kg,
            pooled_kg,
            nozzle_burn_kg_s,
            gas_k,
            probe_k,
        ] = bits.map(f64::from_bits);
        let mut restored = HungStart {
            state: GasGeneratorState {
                speed_rad_s,
                lit,
                manifold_kg,
                pooled_kg,
                nozzle_burn_kg_s,
                gas_k,
                probe_k,
            },
            starter_engaged,
            fuel_on,
            ..HungStart::new(1.0e-5)
        };
        restored.advance(60 * SECOND - step);
        assert_eq!(
            state_bits(&restored.state),
            state_bits(&original.state),
            "restored at step {step}"
        );
    }
}

#[test]
fn a_breath_of_air_moves_a_hung_start_by_next_to_nothing() {
    // The same start in still air, in air that is physically nothing and in a breath, side
    // by side for two minutes with the fuel left on.
    let mut still = HungStart::new(0.0);
    let mut nothing = HungStart::new(1.0e-12);
    let mut breath = HungStart::new(1.0e-5);
    let (mut nothing_k, mut breath_k) = (0.0_f64, 0.0_f64);
    for _ in 0..120 * SECOND {
        let probe_k = still.step().probe_k;
        nothing_k = nothing_k.max((nothing.step().probe_k - probe_k).abs());
        breath_k = breath_k.max((breath.step().probe_k - probe_k).abs());
    }
    // A breath cools the flame a little and lets it end a moment later. The probe, which
    // goes up to 1888 K and back, never tells the runs apart by more than a few kelvin.
    assert!(nothing_k < 1e-5, "{nothing_k} K apart");
    assert!(breath_k < 10.0, "{breath_k} K apart");
}

#[test]
fn the_flame_cools_to_the_inlet_as_its_air_runs_out() {
    let spec = small_core();
    // A flame on half a kilogram pooled in a rotor at rest, by the ram air it stands in.
    let in_ram_air = |ram_fraction: f64| {
        let mut state = GasGeneratorState {
            lit: true,
            pooled_kg: 0.5,
            ..GasGeneratorState::at_rest(INLET_K)
        };
        let input = GasGeneratorStepInput {
            ram_fraction,
            ..nothing_given()
        };
        let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
        (report, state)
    };

    // The idle air burns 0.12 kg/s, so 0.0025 of it burns 0.0003 kg/s, a hundredth of the
    // idle fuel. A flame in so little air loses its heat as fast as it makes it, and is
    // out; the pool drains with its 20 s.
    for ram_fraction in [0.001, 0.002_4] {
        let (report, state) = in_ram_air(ram_fraction);
        assert!(
            !report.lit,
            "lit in {ram_fraction} of the idle air, gas at {} K",
            report.gas_k
        );
        assert_eq!(report.gas_k, INLET_K);
        assert!((state.pooled_kg - 0.5 * libm::exp(-DT_S / 20.0)).abs() < 1e-15);
    }

    // In 0.004 of the idle air, which could burn 0.00048 kg/s, it burns twice the
    // 0.00018 kg/s that are over the loss: 400 K * (0.00036 / 0.03) / 0.004 = 1200 K. What
    // burns leaves the pool, and nothing else does.
    let (report, state) = in_ram_air(0.004);
    assert!(report.lit);
    assert!((report.burnt_fuel_kg_s - 0.000_36).abs() < 1e-12);
    assert!((report.gas_k - (INLET_K + 1200.0)).abs() < 1e-6);
    assert!((state.pooled_kg - (0.5 - 0.000_36 * DT_S)).abs() < 1e-15);

    // From twice the loss up it burns all its air allows.
    for ram_fraction in [0.005_001, 0.01, 0.1] {
        let (report, _) = in_ram_air(ram_fraction);
        assert!((report.burnt_fuel_kg_s - 0.12 * ram_fraction).abs() < 1e-15);
        assert!((report.gas_k - (INLET_K + 1600.0)).abs() < 1e-9);
    }

    // So there is no edge for a breath to cross. The gas climbs from the inlet by less
    // than 13 K for every 1e-5 of the idle air: it is steepest where the flame begins,
    // with 2 * 1600 K / 0.0025.
    let mut below_k = in_ram_air(0.0).0.gas_k;
    for hundred_thousandths in 1..=1_000 {
        let gas_k = in_ram_air(f64::from(hundred_thousandths) * 1.0e-5).0.gas_k;
        assert!(
            gas_k > below_k - 1e-9 && gas_k < below_k + 13.0,
            "from {below_k} K to {gas_k} K at {hundred_thousandths}e-5 of the idle air"
        );
        below_k = gas_k;
    }
}

#[test]
fn a_core_turned_slowly_lights_as_soon_as_its_fuel_sprays() {
    let spec = small_core();
    // 2.5 N·m against the 1.8 N·m the rotor drags at the spray speed of 0.05: it takes a
    // quarter of a minute to get there, with 0.008 kg/s of fuel and a spark from rest on.
    let input = GasGeneratorStepInput {
        shaft_torque_nm: 2.5,
        fuel_kg_s: 0.008,
        spark: true,
        ..nothing_given()
    };
    let mut state = GasGeneratorState::at_rest(INLET_K);
    while state.speed_rad_s / spec.full_speed_rad_s < spec.spray_speed {
        let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
        assert!(!report.lit);
    }
    // The first step that starts at the spray speed has its flame, and with a pool to feed
    // it that flame burns all the air allows: 0.12 kg/s times the 0.1 of the idle air.
    let air = 2.0 * state.speed_rad_s / spec.full_speed_rad_s;
    let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    assert!(report.lit);
    assert!((report.burnt_fuel_kg_s - 0.12 * air).abs() < 1e-15);
    assert!((report.gas_k - (INLET_K + 1600.0)).abs() < 1e-9);
}

#[test]
fn a_windmilling_core_relights() {
    let spec = small_core();
    // In flight, flame out, manifold dry: the air turns the rotor at 0.08 of full speed
    // against its 2.28 N·m of drag and rams 0.2 of the idle flow through it. No starter.
    let input = GasGeneratorStepInput {
        shaft_torque_nm: 2.28,
        fuel_kg_s: 0.01,
        spark: true,
        ram_fraction: 0.2,
        ..nothing_given()
    };
    let mut state = GasGeneratorState {
        speed_rad_s: 240.0,
        ..GasGeneratorState::at_rest(INLET_K)
    };
    // The fuel fills the 0.005 kg of the manifold in half a second and lights as it
    // comes out.
    for _ in 0..29 {
        let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
        assert!(!report.lit);
    }
    for _ in 0..3 {
        step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    }
    assert!(state.lit);
    // It burns as it sprays, in the 0.16 of the rotor and the 0.2 of the ram.
    let speed_fraction = state.speed_rad_s / spec.full_speed_rad_s;
    let report = step_gas_generator(&spec, &mut state, &input, DT_S).unwrap();
    assert_eq!(report.burnt_fuel_kg_s, 0.01);
    let gas_k = INLET_K + 400.0 * (0.01 / 0.03) / (2.0 * speed_fraction + 0.2);
    assert!((report.gas_k - gas_k).abs() < 1e-9);
    assert_eq!(state.pooled_kg, 0.0);
}
