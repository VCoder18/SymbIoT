use super::*;
use symbiot_core::{diode_current, solve_dc, THERMAL_VOLTAGE};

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
        Err(SolveError::NoConvergence { iterations: 1 })
    );
}
