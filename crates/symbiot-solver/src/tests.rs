use super::*;
use symbiot_core::{Element, Waveform};

#[test]
fn rc_charge_curve() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Capacitor { a: 2, b: 0, c: 1e-6 },
        ],
    };
    let res = solve_transient(&netlist, 1e-4, 100).unwrap();

    // 10 steps x 100 us = 1 ms = 1 tau; 50 steps = 5 ms = 5 tau.
    let got_1tau = res[10].x[2];
    let got_5tau = res[50].x[2];
    let want_1tau: f64 = 10.0 * (1.0 - (-1.0_f64).exp());
    let want_5tau: f64 = 10.0 * (1.0 - (-5.0_f64).exp());
    assert!(
        (got_1tau - want_1tau).abs() < 0.5,
        "1 tau: want {}, got {}",
        want_1tau,
        got_1tau
    );
    assert!(
        (got_5tau - want_5tau).abs() < 0.5,
        "5 tau: want {}, got {}",
        want_5tau,
        got_5tau
    );

    // Pinned to the integrator, not the physics: backward Euler on a
    // first-order lag is v_n = V(1 - (1/(1 + dt/tau))^n), which is exactly
    // 1/1.1 per step here. P2 swaps in trapezoidal and updates this.
    let be = |n: i32| 10.0 * (1.0 - (1.0_f64 / 1.1).powi(n));
    assert!(
        (got_1tau - be(10)).abs() < 1e-9,
        "backward Euler at 1 tau: want {}, got {}",
        be(10),
        got_1tau
    );
    assert!(
        (got_5tau - be(50)).abs() < 1e-9,
        "backward Euler at 5 tau: want {}, got {}",
        be(50),
        got_5tau
    );
}

#[test]
fn rejects_non_positive_timestep() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 0, r: 1000.0 },
        ],
    };
    assert_eq!(
        solve_transient(&netlist, 0.0, 10),
        Err(SolveError::InvalidTimestep)
    );
    assert_eq!(
        solve_transient(&netlist, -1e-3, 10),
        Err(SolveError::InvalidTimestep)
    );
}

#[test]
fn zero_farad_capacitor_is_an_open_circuit() {
    // With the capacitor removed from the maths, node 2 is a plain divider.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
            Element::Capacitor { a: 2, b: 0, c: 0.0 },
        ],
    };
    let res = solve_transient(&netlist, 1e-4, 3).unwrap();
    assert!((res[1].x[2] - 5.0).abs() < 1e-9, "got {} V", res[1].x[2]);
    assert!((res[3].x[2] - 5.0).abs() < 1e-9, "got {} V", res[3].x[2]);
}

#[test]
fn rejects_an_unstampable_netlist_before_stepping() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 0, r: 0.0 },
        ],
    };
    assert_eq!(
        solve_transient(&netlist, 1e-4, 10),
        Err(SolveError::ShortCircuit { element: 1 })
    );
}

#[test]
fn rl_current_follows_the_backward_euler_closed_form() {
    // 10 V into 1 k in series with 1 mH: tau = L/R = 1 us, so 100 steps of
    // 10 ns is exactly one tau. The inductor is a companion conductance here,
    // not a branch, so the honest ammeter is the source: x[3] is the current the
    // source delivers, which is minus the inductor current.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Inductor { a: 2, b: 0, l: 1e-3 },
        ],
    };
    let frames = solve_transient(&netlist, 1e-8, 100).unwrap();
    let current = -frames[100].x[3];

    // Backward Euler on a first-order lag is i_n = i_inf(1 - (1/(1 + h/tau))^n),
    // and h/tau is 10 ns / 1 us = 0.01 here. Pinned to the rule, not the physics.
    let be = |n: i32| 0.01 * (1.0 - (1.0_f64 / 1.01).powi(n));
    assert!(
        (current - be(100)).abs() < 1e-12,
        "at 1 tau: want {} A, got {} A",
        be(100),
        current
    );

    // And inside half a percent of the physics, which is the phase's criterion.
    let analytic = 0.01 * (1.0 - (-1.0_f64).exp());
    assert!(
        (current - analytic).abs() / analytic < 0.005,
        "at 1 tau: analytic {} A, measured {} A",
        analytic,
        current
    );
}

#[test]
fn trapezoidal_is_closer_to_the_rc_curve_than_backward_euler() {
    // Same circuit as rc_charge_curve: 5 tau at a step of tau/10.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Capacitor { a: 2, b: 0, c: 1e-6 },
        ],
    };
    let dt = Time::from_seconds(1e-4);
    let steps = 50;

    let mut be = VecRecorder::default();
    simulate(&netlist, Plan { dt, steps }, &BackwardEuler, &mut be).unwrap();
    let mut trap = VecRecorder::default();
    simulate(&netlist, Plan { dt, steps }, &Trapezoidal, &mut trap).unwrap();

    let be_at_5 = be.frames[steps].x[2];
    let trap_at_5 = trap.frames[steps].x[2];

    // Each method is pinned to its own closed form first, so a change in either
    // rule shows up as a failure of that rule rather than as "less accurate".
    let be_closed = |n: i32| 10.0 * (1.0 - (1.0_f64 / 1.1).powi(n));
    let half: f64 = 0.5 * 1e-4 / 1e-3;
    let ratio = (1.0 - half) / (1.0 + half);
    // A cold start means the capacitor's rate is 0 at t = 0, not V/R: the first
    // step averages a rate the circuit does not have yet, so the decaying term
    // begins 1/(1 - half) too large. Backward Euler cannot show this — it reads
    // `q` only.
    let trap_closed = 10.0 * (1.0 - ratio.powi(steps as i32) / (1.0 - half));

    assert!((be_at_5 - be_closed(50)).abs() < 1e-9, "backward Euler moved");
    assert!((trap_at_5 - trap_closed).abs() < 1e-9, "trapezoidal moved");

    // Then the claim that makes the second method worth having at all.
    let exact = 10.0 * (1.0 - (-5.0_f64).exp());
    assert!(
        (trap_at_5 - exact).abs() / exact < 1e-3,
        "trapezoidal at 5 tau: {} V against {} V",
        trap_at_5,
        exact
    );
    assert!(
        exact - be_at_5 > 0.01,
        "backward Euler should still be visibly low, got {} V",
        be_at_5
    );
}

#[test]
fn frames_are_stamped_from_zero_and_sized_like_a_solution() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Capacitor { a: 2, b: 0, c: 1e-6 },
        ],
    };
    let dt = Time::from_seconds(1e-4);
    let mut recorder = VecRecorder::default();
    simulate(&netlist, Plan { dt, steps: 5 }, &BackwardEuler, &mut recorder).unwrap();

    let frames = recorder.frames;
    assert_eq!(frames.len(), 6, "start plus one per step");

    let mut expected = Time::ZERO;
    for (n, frame) in frames.iter().enumerate() {
        assert_eq!(frame.t, expected, "frame {} is stamped wrongly", n);
        // Three nets plus the source's branch current: the same width as a
        // solution, including the initial frame.
        assert_eq!(frame.x.len(), 4, "frame {} is {} wide", n, frame.x.len());
        expected = expected + dt;
    }
}

#[test]
fn a_step_shorter_than_a_nanosecond_is_rejected() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 0, r: 1000.0 },
        ],
    };
    let mut recorder = VecRecorder::default();
    let plan = Plan {
        dt: Time::from_seconds(1e-12),
        steps: 10,
    };
    assert_eq!(
        simulate(&netlist, plan, &BackwardEuler, &mut recorder),
        Err(SolveError::InvalidTimestep)
    );
    assert!(recorder.frames.is_empty(), "a rejected run records nothing");
}


fn diode_netlist() -> Netlist {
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
                is: 1e-12,
                n: 1.0,
            },
        ],
    }
}

#[test]
fn a_diode_netlist_simulates() {
    // The same 0.574191503 V guide 09 found for the operating point, now reached
    // through the time loop: the step's Newton has to settle before it is recorded.
    let frames = solve_transient(&diode_netlist(), 1e-6, 1).unwrap();
    assert!(
        (frames[1].x[2] - 0.574_191_503).abs() < 1e-6,
        "{}",
        frames[1].x[2]
    );

    // KCL, read from the frame: the source, the resistor and the diode all carry
    // the same 4.4258 mA. The diode's current is the one no branch row holds, so
    // this is the check that `currents` recovers it and not a neighbour's.
    let current = frames[1].currents[1];
    assert!((frames[1].currents[0] + current).abs() < 1e-15);
    assert!(
        (frames[1].currents[2] - current).abs() < 1e-15,
        "diode {} vs resistor {current}",
        frames[1].currents[2]
    );
}

#[test]
fn a_diode_charges_a_capacitor_to_its_operating_point() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor {
                a: 1,
                b: 2,
                r: 1000.0,
            },
            Element::Capacitor { a: 2, b: 0, c: 1e-6 },
            Element::Diode {
                a: 2,
                b: 0,
                is: 1e-12,
                n: 1.0,
            },
        ],
    };
    let frames = solve_transient(&netlist, 1e-5, 1000).unwrap();
    let last = frames[1000].x[2];
    assert!((last - 0.574_191_503).abs() < 1e-6, "settled at {last} V");
}

#[test]
fn a_frame_carries_a_current_for_every_element() {
    // The RL circuit again: the inductor's current is the one a solution vector
    // cannot carry, and it has to agree with the source row that can.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Inductor { a: 2, b: 0, l: 1e-3 },
        ],
    };
    let frames = solve_transient(&netlist, 1e-8, 100).unwrap();

    assert_eq!(
        frames[0].currents,
        vec![0.0; 3],
        "the rest frame carries no current"
    );

    let last = &frames[100];
    assert_eq!(last.currents.len(), netlist.elements.len());

    let inductor = last.currents[2];
    assert!(inductor > 0.0 && inductor < 0.01, "{inductor} A");
    assert!(
        (last.currents[0] + inductor).abs() < 1e-12,
        "source {} vs inductor {inductor}",
        last.currents[0]
    );
    // The same number the closed form test reads as `-x[3]`, now read directly.
    assert!((last.x[3] + inductor).abs() < 1e-12, "{} vs {inductor}", last.x[3]);
}

#[test]
fn an_unsettled_step_records_no_frame() {
    // The diode cannot settle on one iteration from rest, so the step must fail
    // before a frame is written: a recorder never sees a half-converged answer.
    let tight = NewtonOptions {
        max_iterations: 1,
        ..NewtonOptions::default()
    };
    let mut recorder = VecRecorder::default();
    let plan = Plan {
        dt: Time::from_seconds(1e-6),
        steps: 3,
    };
    assert_eq!(
        simulate_with(&diode_netlist(), plan, &BackwardEuler, tight, &mut recorder),
        Err(SolveError::NoConvergence {
            node: Some(1),
            iteration: 1,
        })
    );
    assert_eq!(recorder.frames.len(), 1, "only the cold frame was recorded");
}

#[test]
fn a_branch_row_is_found_after_an_inductor_that_has_none() {
    // The inductor is drawn before the source, so a walk over the drawn netlist
    // for branch-carrying elements would hand the source the inductor's row. The
    // step replaces the inductor and gives the source the first row instead.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::Inductor { a: 1, b: 2, l: 1e-3 },
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
        ],
    };
    let frames = solve_transient(&netlist, 1e-8, 100).unwrap();
    let last = &frames[100];

    assert_eq!(last.x.len(), 4, "three nets and the one kept branch row");

    let inductor = last.currents[0];
    let source = last.currents[1];
    let resistor = last.currents[2];
    assert!(inductor > 0.0, "{inductor} A");
    assert!((inductor - resistor).abs() < 1e-12, "{inductor} vs {resistor}");
    assert!((source + inductor).abs() < 1e-12, "{source} vs {inductor}");
    assert!((last.x[3] - source).abs() < 1e-12, "{} vs {source}", last.x[3]);
}

#[test]
fn currents_follow_the_integrator_not_a_hard_coded_law() {
    // Trapezoidal is where a device-law shortcut shows: the backward Euler
    // expression for a capacitor's current is 5 % off at one tau, while a current
    // read back from the companion keeps KCL exact.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Capacitor { a: 2, b: 0, c: 1e-6 },
        ],
    };
    let mut recorder = VecRecorder::default();
    let plan = Plan {
        dt: Time::from_seconds(1e-4),
        steps: 10,
    };
    simulate(&netlist, plan, &Trapezoidal, &mut recorder).unwrap();
    let frames = recorder.frames;
    let (last, previous) = (&frames[10], &frames[9]);

    assert!((last.currents[0] + last.currents[1]).abs() < 1e-15);
    assert!(
        (last.currents[1] - last.currents[2]).abs() < 1e-15,
        "resistor {} vs capacitor {}",
        last.currents[1],
        last.currents[2]
    );

    // What a re-derived device law would have said, and what the frame says.
    let be_law = 1e-6 / 1e-4 * (last.x[2] - previous.x[2]);
    assert!(
        (last.currents[2] - be_law).abs() > 1e-4,
        "trapezoidal agreed with the backward Euler law: {} vs {be_law}",
        last.currents[2]
    );
}

#[test]
fn a_square_source_drives_the_step_it_lands_on() {
    // Resistor only, so every frame is algebraic: net 1 is the source at that instant.
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 2.5,
                waveform: Some(Box::new(Waveform::Square { amplitude: 2.5, frequency: 1e3, duty: 0.6 })),
            },
            Element::Resistor { a: 1, b: 0, r: 1000.0 },
        ],
    };

    let frames = solve_transient(&netlist, 100e-6, 10).unwrap();

    // Frame 0 is the circuit at rest, not a solve: its source has no instant yet.
    assert_eq!(frames[0].x[1], 0.0);
    // High for the first 600 us of each millisecond, low for the rest.
    for frame in &frames[1..=5] {
        assert!((frame.x[1] - 5.0).abs() < 1e-9, "t={:?} v={}", frame.t, frame.x[1]);
    }
    // Low until the period ends; 1 ms is the next period's first instant.
    for frame in &frames[6..10] {
        assert!(frame.x[1].abs() < 1e-9, "t={:?} v={}", frame.t, frame.x[1]);
    }
}

#[test]
fn an_rc_follows_a_step_from_the_source() {
    // A pulse that rises once and stays up: 0 V -> 5 V from the first step,
    // 19 ms high, so nothing falls inside the run.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 2.5,
                waveform: Some(Box::new(Waveform::Pulse {
                    amplitude: 2.5,
                    delay: 0.0,
                    rise: 0.0,
                    fall: 0.0,
                    width: 19e-3,
                    period: 20e-3,
                })),
            },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Capacitor { a: 2, b: 0, c: 100e-9 },
        ],
    };

    // dt = 1 us over a 100 us time constant: 100 steps is one tau.
    let frames = solve_transient(&netlist, 1e-6, 100).unwrap();
    let at_tau = frames[100].x[2];

    // Backward Euler damps: (1 / (1 + dt/tau))^100 = 0.3697 against e^-1 = 0.3679,
    // so 5 * (1 - 0.3697) = 3.1514 V.
    assert!((at_tau - 3.1514).abs() < 1e-3, "{at_tau}");
    assert!(
        at_tau < 5.0 * (1.0 - (-1.0_f64).exp()),
        "backward Euler overshot the exact curve: {at_tau}"
    );

    // KCL at the capacitor's net: what the resistor delivers is what the capacitor takes.
    let resistor = frames[100].currents[1];
    let capacitor = frames[100].currents[2];
    assert!((resistor - capacitor).abs() < 1e-9, "{resistor} vs {capacitor}");
}
