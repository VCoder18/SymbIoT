use super::*;
use symbiot_core::{
    currents, diode_current, led_brightness, solve_dc, BjtParams, BjtPolarity, LedColor,
    MosfetParams, MosfetPolarity, Waveform, THERMAL_VOLTAGE,
};
use crate::{BackwardEuler, Plan, Time, VecRecorder};

const IS: f64 = 1e-12;
const N: f64 = 1.0;

fn current_into_a_diode(amps: f64) -> Netlist {
    Netlist {
        num_nodes: 2,
        elements: vec![
            Element::CurrentSource { a: 1, b: 0, i: amps, waveform: None },
            Element::Diode {
                a: 1,
                b: 0,
                is: IS,
                n: N,
            },
        ],
    }
}

fn resistor_and_diode() -> Netlist {
    Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor {
                a: 1,
                b: 2,
                r: 1000.0,
            },
            Element::Diode {
                a: 2,
                b: 0,
                is: IS,
                n: N,
            },
        ],
    }
}

/// The same equation solved without Newton, so the two cannot fail together.
fn bisected_junction() -> f64 {
    let residual = |v: f64| (5.0 - v) / 1000.0 - diode_current(IS, N, v);
    let (mut low, mut high) = (0.0, 1.0);
    for _ in 0..200 {
        let mid = 0.5 * (low + high);
        if residual(mid) > 0.0 {
            low = mid;
        } else {
            high = mid;
        }
    }
    0.5 * (low + high)
}

#[test]
fn a_current_source_into_a_diode_lands_on_the_logarithm() {
    let x = solve_nonlinear(&current_into_a_diode(1e-3), NewtonOptions::default()).unwrap();
    let expected = N * THERMAL_VOLTAGE * (1e-3 / IS + 1.0).ln();
    assert!(
        (x[1] - expected).abs() < 1e-9,
        "{} against {expected}",
        x[1]
    );
}

#[test]
fn a_diode_behind_a_resistor_satisfies_its_own_law() {
    let x = solve_nonlinear(&resistor_and_diode(), NewtonOptions::default()).unwrap();
    let v = x[2];
    let from_resistor = (5.0 - v) / 1000.0;
    let from_diode = diode_current(IS, N, v);
    assert!(
        (from_resistor - from_diode).abs() / from_diode < 1e-8,
        "{from_resistor} through the resistor, {from_diode} through the diode"
    );
}

#[test]
fn the_junction_voltage_agrees_with_a_bisection() {
    let x = solve_nonlinear(&resistor_and_diode(), NewtonOptions::default()).unwrap();
    let expected = bisected_junction();
    assert!((x[2] - expected).abs() < 1e-9, "{} against {expected}", x[2]);
}

#[test]
fn a_reverse_biased_diode_still_solves() {
    // Its incremental conductance is zero by underflow at this voltage; without
    // the floored conductance the linearised resistance would be infinite.
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: -20.0, waveform: None },
            Element::Diode {
                a: 1,
                b: 0,
                is: IS,
                n: N,
            },
        ],
    };
    let x = solve_nonlinear(&netlist, NewtonOptions::default()).unwrap();
    assert!((x[1] + 20.0).abs() < 1e-12, "{}", x[1]);
}

#[test]
fn a_circuit_without_a_diode_returns_the_linear_answer() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor {
                a: 1,
                b: 2,
                r: 1000.0,
            },
            Element::Resistor {
                a: 2,
                b: 0,
                r: 1000.0,
            },
        ],
    };
    assert_eq!(
        solve_nonlinear(&netlist, NewtonOptions::default()).unwrap(),
        solve_dc(&netlist).unwrap()
    );
}

#[test]
fn an_exhausted_budget_reports_it_instead_of_returning_a_guess() {
    let broken = NewtonOptions {
        max_iterations: 1,
        ..NewtonOptions::default()
    };
    assert_eq!(
        solve_nonlinear(&resistor_and_diode(), broken),
        Err(SolveError::NoConvergence {
            node: Some(1),
            iteration: 1,
        })
    );
}

#[test]
fn the_default_budget_is_a_hundred_iterations() {
    assert_eq!(NewtonOptions::default().max_iterations, 100);
}

#[test]
fn the_offending_node_is_the_non_ground_net_that_moved_most() {
    let mut previous = [0.0, 0.0, 0.0, 0.0];
    let new = [9.0, 0.25, 1.75, -0.5, 88.0];
    assert_eq!(node_that_moved_most(&new, &mut previous), Some(2));
    assert_eq!(previous, [0.0, 0.25, 1.75, -0.5]);
}

#[test]
fn a_tie_for_the_largest_move_keeps_the_lower_net() {
    let mut previous = [0.0, 0.0, 0.0, 0.0];
    let new = [0.0, 0.5, 0.0, -0.5];
    assert_eq!(node_that_moved_most(&new, &mut previous), Some(1));
}

#[test]
fn no_non_ground_net_means_no_offending_node() {
    let mut previous = [0.0];
    assert_eq!(node_that_moved_most(&[0.0], &mut previous), None);
}

/// The exit criterion's budget: a switch must settle in fewer than 30 passes.
fn under_thirty() -> NewtonOptions {
    NewtonOptions {
        max_iterations: 29,
        ..NewtonOptions::default()
    }
}

fn bjt_params() -> BjtParams {
    BjtParams {
        is: 1e-14,
        beta_f: 100.0,
        beta_r: 1.0,
        early_voltage: 100.0,
    }
}

fn bjt_switch() -> Netlist {
    Netlist {
        num_nodes: 4,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Resistor { a: 1, b: 3, r: 10_000.0 },
            Element::Bjt {
                collector: 2,
                base: 3,
                emitter: 0,
                polarity: BjtPolarity::Npn,
                params: Box::new(bjt_params()),
            },
        ],
    }
}

fn mosfet_params(polarity: MosfetPolarity) -> MosfetParams {
    MosfetParams {
        kp: 1e-2,
        vto: match polarity {
            MosfetPolarity::Nmos => 1.0,
            MosfetPolarity::Pmos => -1.0,
        },
        lambda: 0.0,
        body_is: 1e-12,
    }
}

fn mosfet_switch() -> Netlist {
    Netlist {
        num_nodes: 4,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::VoltageSource { a: 3, b: 0, v: 5.0, waveform: None },
            Element::Mosfet {
                drain: 2,
                gate: 3,
                source: 0,
                polarity: MosfetPolarity::Nmos,
                params: Box::new(mosfet_params(MosfetPolarity::Nmos)),
            },
        ],
    }
}

/// A 5 V rail feeding an LED of `color` through `resistance` to ground.
fn led_with_resistor(resistance: f64, color: LedColor) -> Netlist {
    Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: resistance },
            Element::Led { a: 2, b: 0, color },
        ],
    }
}

/// The current the frame reports for one element, with no reactive history.
fn reported_current(netlist: &Netlist, x: &[f64], slot: usize) -> f64 {
    let history = vec![symbiot_core::History::default(); netlist.elements.len()];
    let coefficients = symbiot_core::Coefficients { a0: 0.0, a1: 0.0, a2: 0.0, b1: 0.0 };
    currents(netlist, x, &history, coefficients)[slot]
}

#[test]
fn a_bjt_switch_settles_in_under_thirty_iterations() {
    let netlist = bjt_switch();
    let x = solve_nonlinear(&netlist, under_thirty()).unwrap();
    let (vcc, collector, base) = (x[1], x[2], x[3]);
    let collector_current = (vcc - collector) / 1000.0;
    let base_current = (vcc - base) / 10_000.0;

    // Saturated switch: Vce is small and the collector current is limited
    // by the load resistor, not by beta * Ib.
    assert!(collector > 0.0 && collector < 0.5, "Vce = {collector}");
    assert!(base > 0.6 && base < 0.9, "Vbe = {base}");
    assert!(collector_current > 0.004, "Ic = {collector_current}");
    assert!(collector_current < bjt_params().beta_f * base_current + 1e-3);

    let reported = reported_current(&netlist, &x, 3);
    assert!((reported - collector_current).abs() < 1e-9, "reported {reported} against {collector_current}");
}

#[test]
fn a_pnp_switch_mirrors_the_npn_one() {
    let mut netlist = Netlist {
        num_nodes: 4,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
            Element::Resistor { a: 3, b: 0, r: 10_000.0 },
            Element::Bjt {
                collector: 2,
                base: 3,
                emitter: 1,
                polarity: BjtPolarity::Pnp,
                params: Box::new(bjt_params()),
            },
        ],
    };
    let x = solve_nonlinear(&netlist, under_thirty()).unwrap();
    let (vcc, collector, base) = (x[1], x[2], x[3]);
    assert!(collector > 4.5 && collector < 5.0, "Vce = {}", vcc - collector);
    assert!(base > 4.1 && base < 4.4, "Veb = {}", vcc - base);
    let load_current = collector / 1000.0;
    assert!(load_current > 0.004, "Ic = {load_current}");
    assert!((reported_current(&netlist, &x, 3) + load_current).abs() < 1e-9);

    // Same circuit with the polarity flipped cannot go on.
    if let Element::Bjt { polarity, .. } = &mut netlist.elements[3] {
        *polarity = BjtPolarity::Npn;
    }
    let off = solve_nonlinear(&netlist, under_thirty()).unwrap();
    assert!(off[2] < 0.5, "collector = {}", off[2]);
}

#[test]
fn a_bjt_cuts_off_with_its_base_grounded() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Bjt {
                collector: 2,
                base: 0,
                emitter: 0,
                polarity: BjtPolarity::Npn,
                params: Box::new(bjt_params()),
            },
        ],
    };
    let x = solve_nonlinear(&netlist, under_thirty()).unwrap();
    let collector = x[2];
    assert!(collector > 4.9, "collector = {collector}");
    let reported = reported_current(&netlist, &x, 2);
    assert!(reported.abs() < 1e-6, "Ic = {reported}");
}

#[test]
fn a_mosfet_switch_settles_in_under_thirty_iterations() {
    let netlist = mosfet_switch();
    let x = solve_nonlinear(&netlist, under_thirty()).unwrap();
    let vcc = x[1];
    let drain = x[2];
    let drain_current = (vcc - drain) / 1000.0;
    assert!(drain > 0.0 && drain < 0.5, "Vds = {drain}");
    assert!(drain_current > 0.004 && drain_current < 0.005, "Id = {drain_current}");

    let reported = reported_current(&netlist, &x, 3);
    assert!((reported - drain_current).abs() < 1e-9, "reported {reported} against {drain_current}");
}

#[test]
fn a_pmos_switch_mirrors_the_nmos_one() {
    let netlist = Netlist {
        num_nodes: 4,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
            Element::VoltageSource { a: 3, b: 0, v: 0.0, waveform: None },
            Element::Mosfet {
                drain: 2,
                gate: 3,
                source: 1,
                polarity: MosfetPolarity::Pmos,
                params: Box::new(mosfet_params(MosfetPolarity::Pmos)),
            },
        ],
    };
    let x = solve_nonlinear(&netlist, under_thirty()).unwrap();
    let drain = x[2];
    assert!(drain > 4.5 && drain < 5.0, "Vsd = {}", 5.0 - drain);
    let load_current = drain / 1000.0;
    assert!(load_current > 0.004, "Id = {load_current}");
    assert!((reported_current(&netlist, &x, 3) + load_current).abs() < 1e-9);
}

#[test]
fn a_mosfet_body_diode_conducts_when_the_source_is_above_the_drain() {
    let params = MosfetParams {
        kp: 1e-3,
        vto: 1.0,
        lambda: 0.0,
        body_is: 1e-12,
    };
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
            Element::Mosfet {
                drain: 2,
                gate: 0,
                source: 1,
                polarity: MosfetPolarity::Nmos,
                params: Box::new(params),
            },
        ],
    };
    let x = solve_nonlinear(&netlist, under_thirty()).unwrap();
    let drain = x[2];
    assert!(drain > 4.0 && drain < 4.8, "drain = {drain}");
    let resistor_current = drain / 1000.0;
    let expected_drop = THERMAL_VOLTAGE * (resistor_current / params.body_is + 1.0).ln();
    assert!((5.0 - drain - expected_drop).abs() < 1e-6, "body drop {}", 5.0 - drain);
}

#[test]
fn a_mosfet_switches_off_and_on_under_a_square_gate_drive() {
    let netlist = Netlist {
        num_nodes: 4,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::VoltageSource {
                a: 3,
                b: 0,
                v: 2.5,
                waveform: Some(Box::new(Waveform::Square {
                    amplitude: 2.5,
                    frequency: 1000.0,
                    duty: 0.5,
                })),
            },
            Element::Mosfet {
                drain: 2,
                gate: 3,
                source: 0,
                polarity: MosfetPolarity::Nmos,
                params: Box::new(MosfetParams {
                    kp: 1e-2,
                    vto: 1.0,
                    lambda: 0.0,
                    body_is: 1e-12,
                }),
            },
        ],
    };
    let mut recorder = VecRecorder::default();
    crate::simulate(
        &netlist,
        Plan { dt: Time::from_seconds(1e-4), steps: 10 },
        &BackwardEuler,
        &mut recorder,
    )
    .unwrap();
    let frames = &recorder.frames;
    assert!(frames[2].x[2] < 0.5, "on: {}", frames[2].x[2]);
    assert!(frames[7].x[2] > 4.5, "off: {}", frames[7].x[2]);
}

#[test]
fn a_bjt_switches_off_and_on_under_a_square_base_drive() {
    let netlist = Netlist {
        num_nodes: 5,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Resistor { a: 4, b: 3, r: 10_000.0 },
            Element::VoltageSource {
                a: 4,
                b: 0,
                v: 2.5,
                waveform: Some(Box::new(Waveform::Square {
                    amplitude: 2.5,
                    frequency: 1000.0,
                    duty: 0.5,
                })),
            },
            Element::Bjt {
                collector: 2,
                base: 3,
                emitter: 0,
                polarity: BjtPolarity::Npn,
                params: Box::new(bjt_params()),
            },
        ],
    };
    let mut recorder = VecRecorder::default();
    crate::simulate(
        &netlist,
        Plan { dt: Time::from_seconds(1e-4), steps: 10 },
        &BackwardEuler,
        &mut recorder,
    )
    .unwrap();
    let frames = &recorder.frames;
    assert!(frames[2].x[2] < 0.5, "on: {}", frames[2].x[2]);
    assert!(frames[7].x[2] > 4.5, "off: {}", frames[7].x[2]);
}

#[test]
fn a_red_led_lands_within_two_percent_of_ohms_law_across_three_resistors() {
    let forward_voltage = LedColor::Red.forward_voltage();
    for resistance in [220.0, 330.0, 470.0] {
        let netlist = led_with_resistor(resistance, LedColor::Red);
        let x = solve_nonlinear(&netlist, NewtonOptions::default()).unwrap();
        let current = reported_current(&netlist, &x, 2);
        let expected = (5.0 - forward_voltage) / resistance;
        let error = (current - expected).abs() / expected;
        assert!(
            error < 0.02,
            "{resistance} ohm: {current} A against {expected} A ({:.3}%)",
            error * 100.0
        );
        let resistor_current = (5.0 - x[2]) / resistance;
        assert!((current - resistor_current).abs() < 1e-9);
    }
}

#[test]
fn a_blue_led_drops_more_than_a_red_one_under_the_same_resistor() {
    let red = solve_nonlinear(&led_with_resistor(1000.0, LedColor::Red), NewtonOptions::default())
        .unwrap();
    let blue =
        solve_nonlinear(&led_with_resistor(1000.0, LedColor::Blue), NewtonOptions::default())
            .unwrap();

    assert!(blue[2] > 2.9 && blue[2] < 3.2, "blue Vf = {}", blue[2]);
    assert!(blue[2] > red[2] + 1.0, "blue {} red {}", blue[2], red[2]);
    let blue_current = reported_current(&led_with_resistor(1000.0, LedColor::Blue), &blue, 2);
    let expected = (5.0 - blue[2]) / 1000.0;
    assert!((blue_current - expected).abs() < 1e-9);
}

#[test]
fn a_reverse_biased_led_blocks_and_reads_dark() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Led { a: 0, b: 1, color: LedColor::Red },
        ],
    };
    let x = solve_nonlinear(&netlist, NewtonOptions::default()).unwrap();
    let current = reported_current(&netlist, &x, 1);
    assert!(current.abs() < 1e-12, "leaked {current} A");
    assert_eq!(led_brightness(current), 0.0);
}
