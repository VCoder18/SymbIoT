use super::*;
use crate::waveform::Waveform;

#[test]
fn voltage_divider() {
    // node 0 = ground, node 1 = Vcc (10 V via source to ground), node 2 = middle
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
        ],
    };

    let x = solve_dc(&netlist).unwrap();
    assert!((x[2] - 5.0).abs() < 1e-9, "Expected 5.0 V, got {} V", x[2]);
}

#[test]
fn current_source() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::CurrentSource { a: 1, b: 0, i: 0.01, waveform: None },
            Element::Resistor { a: 1, b: 0, r: 100.0 },
        ],
    };
    let x = solve_dc(&netlist).unwrap();
    assert!((x[1] - 1.0).abs() < 1e-9);
}

#[test]
fn floating_node_is_singular() {
    // Node 2 has nothing attached to it, so its matrix row stays all zeros.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![Element::Resistor { a: 0, b: 1, r: 1000.0 }],
    };
    assert_eq!(solve_dc(&netlist), Err(SolveError::Singular { index: 2 }));
}

#[test]
fn inductor_is_a_short_at_dc() {
    // DC steady state: the inductor is a wire, so node 2 sits at 0 V.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Inductor { a: 2, b: 0, l: 1e-3 },
        ],
    };
    let x = solve_dc(&netlist).unwrap();
    assert!(
        x[2].abs() < 1e-12,
        "inductor should short node 2, got {} V",
        x[2]
    );
}

#[test]
fn conflicting_voltage_sources_are_singular() {
    // Two ideal sources across the same pair with different values: no solution
    // exists, and the matrix says so instead of averaging them.
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
        ],
    };
    assert!(matches!(
        solve_dc(&netlist),
        Err(SolveError::Singular { .. })
    ));
}

#[test]
fn current_source_into_open_node_is_singular() {
    // Current has nowhere to go: the node row is all zeros.
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::CurrentSource { a: 1, b: 0, i: 0.01, waveform: None }],
    };
    assert_eq!(solve_dc(&netlist), Err(SolveError::Singular { index: 1 }));
}

#[test]
fn source_branch_current_is_reported() {
    // 10 V across 2 k means 5 mA leaves the source, so the branch current
    // (defined a to b inside the source) is -5 mA.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
        ],
    };
    let x = solve_dc(&netlist).unwrap();
    assert!(
        (x[3] + 0.005).abs() < 1e-9,
        "branch current should be -5 mA, got {} A",
        x[3]
    );
}

#[test]
fn branches_follow_netlist_order() {
    // The inductor is listed first, so it owns the earlier slot: branches are numbered by element order, not by kind.
    // 10 V across 1 k means 10 mA falls through the inductor from a to b, and the source reads -10 mA.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::Inductor { a: 1, b: 2, l: 1e-3 },
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
        ],
    };
    let x = solve_dc(&netlist).unwrap();
    assert!(
        (x[3] - 0.01).abs() < 1e-9,
        "inductor branch current should be 10 mA, got {} A",
        x[3]
    );
    assert!(
        (x[4] + 0.01).abs() < 1e-9,
        "source branch current should be -10 mA, got {} A",
        x[4]
    );
}

#[test]
fn a_circuit_of_nothing_but_ground_solves_to_zero() {
    // Ground is the only net, so the matrix is empty and the answer is the ground slot in its own.
    let netlist = Netlist {
        num_nodes: 1,
        elements: vec![],
    };
    assert_eq!(solve_dc(&netlist).unwrap(), vec![0.0]);
}

#[test]
fn solve_dc_with_uses_the_supplied_linear_solver() {
    // Two nets after ground plus one source branch is a 3x3 matrix,
    // and the returned vector puts the ground slot back in front of it.
    struct Fixed;
    impl LinearSolver for Fixed {
        fn solve(&self, matrix: &[Vec<f64>], rhs: &[f64]) -> Result<Vec<f64>, SolveError> {
            assert_eq!(matrix.len(), 3);
            assert_eq!(rhs.len(), 3);
            Ok(vec![1.0, 2.0, 3.0])
        }
    }
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None }],
    };
    assert_eq!(
        solve_dc_with(&netlist, &Fixed).unwrap(),
        vec![0.0, 1.0, 2.0, 3.0]
    );
}

#[test]
fn a_diode_is_refused_rather_than_silently_dropped() {
    // Stamping nothing would read as an open circuit and return a plausible
    // number, which is the one failure mode worth an error of its own.
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Diode {
            a: 1,
            b: 0,
            is: 1e-12,
            n: 1.0,
        }],
    };
    assert_eq!(solve_dc(&netlist), Err(SolveError::Nonlinear { element: 0 }));
}

#[test]
fn transistors_are_refused_by_linear_mna_without_a_tangent() {
    let mosfet = Element::Mosfet {
        drain: 1,
        gate: 0,
        source: 0,
        polarity: crate::MosfetPolarity::Nmos,
        params: Box::new(crate::MosfetParams {
            kp: 1e-3,
            vto: 1.0,
            lambda: 0.0,
            body_is: 1e-12,
        }),
    };
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![mosfet.clone()],
    };
    assert_eq!(solve_dc(&netlist), Err(SolveError::Nonlinear { element: 0 }));

    // A linearised refill without a tangent in the device's slot is still a refusal.
    let mut assembly = Assembly::default();
    assert_eq!(
        assembly.refill_linearised(&netlist, &[None]),
        Err(SolveError::Nonlinear { element: 0 })
    );

    // With its tangent it stamps.
    let tangent = mosfet.terminal_tangent([2.0, 1.0]).unwrap();
    assembly.refill_linearised(&netlist, &[Some(tangent)]).unwrap();
    assert!(assembly.solve().is_ok());
}

#[test]
fn a_bjt_is_refused_by_linear_mna() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Bjt {
            collector: 1,
            base: 0,
            emitter: 0,
            polarity: crate::BjtPolarity::Npn,
            params: Box::new(crate::BjtParams {
                is: 1e-12,
                beta_f: 100.0,
                beta_r: 1.0,
                early_voltage: 80.0,
            }),
        }],
    };
    assert_eq!(solve_dc(&netlist), Err(SolveError::Nonlinear { element: 0 }));
}

#[test]
fn a_source_that_still_has_a_shape_is_refused_rather_than_read_as_its_level() {
    // The held level is not the answer at any instant, so stamping it would answer
    // for a time nobody named. The caller names one with `Netlist::at`.
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::VoltageSource {
            a: 1,
            b: 0,
            v: 2.5,
            waveform: Some(Box::new(Waveform::Square { amplitude: 2.5, frequency: 1e3, duty: 0.5 })),
        }],
    };
    assert_eq!(solve_dc(&netlist), Err(SolveError::TimeVarying { element: 0 }));
}

#[test]
fn an_unchanged_matrix_is_factored_once() {
    // A divider at a fixed step size: the companions depend on `dt`, not on the
    // guess, so the stamped matrix is the same on every refill.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1e3 },
            Element::Resistor { a: 2, b: 0, r: 1e3 },
        ],
    };
    let mut assembly = Assembly::default();
    for _ in 0..100 {
        assembly.refill(&netlist).unwrap();
        let _ = assembly.solve().unwrap();
    }
    assert_eq!(assembly.factorisations(), 1);
}

#[test]
fn a_changed_matrix_is_factored_again() {
    let mut netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 0, r: 1e3 },
        ],
    };
    let mut assembly = Assembly::default();
    assembly.refill(&netlist).unwrap();
    let first = assembly.solve().unwrap();
    netlist.elements[1] = Element::Resistor { a: 1, b: 0, r: 2e3 };
    assembly.refill(&netlist).unwrap();
    let second = assembly.solve().unwrap();
    assert_eq!(assembly.factorisations(), 2);
    assert_ne!(first, second);
}

#[test]
fn an_led_is_refused_by_linear_mna_rather_than_silently_dropped() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 220.0 },
            Element::Led {
                a: 2,
                b: 0,
                color: crate::LedColor::Red,
            },
        ],
    };
    assert_eq!(solve_dc(&netlist), Err(SolveError::Nonlinear { element: 2 }));
}
