use super::*;

/// Backward Euler's row at `h`: `a0 = 1/h`, `a1 = -a0`.
///
/// The row is a literal because this crate has no integrator: a device is
/// physics, a method is policy. The numbers a method produces are pinned in the
/// solver's `integrator/tests.rs`, so a method that changes fails there first.
fn backward_euler(h: f64) -> Coefficients {
    let a0 = 1.0 / h;
    Coefficients {
        a0,
        a1: -a0,
        a2: 0.0,
        b1: 0.0,
    }
}

/// Trapezoidal's row at `h`: `a0 = 2/h`, `a1 = -a0`, `b1 = 1`.
fn trapezoidal(h: f64) -> Coefficients {
    let a0 = 2.0 / h;
    Coefficients {
        a0,
        a1: -a0,
        a2: 0.0,
        b1: 1.0,
    }
}

fn capacitor(c: f64) -> Element {
    Element::Capacitor { a: 1, b: 0, c }
}

fn inductor(l: f64) -> Element {
    Element::Inductor { a: 1, b: 0, l }
}

#[test]
fn a_capacitor_is_c_over_h_under_backward_euler() {
    let k = backward_euler(1e-4);
    // 5 V on 1 uF is 5 uC of charge.
    let before = History { q: 5e-6, f: 0.0 };
    let companion = capacitor(1e-6).companion(k, before).unwrap();

    assert!((companion.g - 0.01).abs() < 1e-15, "g = {}", companion.g);
    // The source term is the charge already on the plates, scaled by 1/h.
    assert!((companion.i - 0.05).abs() < 1e-12, "i = {}", companion.i);
}

#[test]
fn a_capacitor_also_remembers_its_current_under_trapezoidal() {
    let k = trapezoidal(1e-4);
    let before = History { q: 5e-6, f: 0.25 };
    let companion = capacitor(1e-6).companion(k, before).unwrap();

    // 2C/h, twice backward Euler's conductance.
    assert!((companion.g - 0.02).abs() < 1e-15, "g = {}", companion.g);
    // (2/h)·q + f, so both fields of the history are used.
    assert!((companion.i - 0.35).abs() < 1e-12, "i = {}", companion.i);
}

#[test]
fn an_inductor_is_h_over_l_under_backward_euler() {
    let k = backward_euler(1e-4);
    // 2 mA already flowing in 1 mH is 2 uWb of flux linkage.
    let before = History {
        q: 1e-3 * 0.002,
        f: 0.0,
    };
    let companion = inductor(1e-3).companion(k, before).unwrap();

    assert!((companion.g - 0.1).abs() < 1e-12, "g = {}", companion.g);
    // Backward Euler carries the previous current forward: i_eq is minus it.
    assert!((companion.i + 0.002).abs() < 1e-12, "i = {}", companion.i);
}

#[test]
fn an_element_that_stores_nothing_has_no_companion() {
    let k = backward_euler(1e-4);
    let cold = History { q: 0.0, f: 0.0 };

    let resistor = Element::Resistor {
        a: 1,
        b: 0,
        r: 1000.0,
    };
    assert!(resistor.companion(k, cold).is_none());
    // Zero farads is an open circuit, not an infinite conductance.
    assert!(capacitor(0.0).companion(k, cold).is_none());
    // Zero henries is a short, and is left to its branch row.
    assert!(inductor(0.0).companion(k, cold).is_none());
}

#[test]
fn the_currents_walk_branch_rows_in_element_order() {
    // A source row, a positive inductor the step turns into a conductance (no
    // row), a resistor, and a zero-henry inductor that is a short (the second
    // row). If the walk counted the positive inductor, every current after it
    // would be read one slot early.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Inductor { a: 1, b: 2, l: 1e-3 },
            Element::Resistor { a: 2, b: 0, r: 1e3 },
            Element::Inductor { a: 2, b: 0, l: 0.0 },
        ],
    };
    // a0 = 1/h at h = 1 ms, so the inductor's companion is 1 S and the 4 V
    // across it is 4 A.
    let k = Coefficients { a0: 1e3, a1: -1e3, a2: 0.0, b1: 0.0 };
    let x = [0.0, 5.0, 1.0, 0.02, 0.003];
    let currents = currents(&netlist, &x, &[History::default(); 4], k);
    assert_eq!(currents, vec![0.02, 4.0, 0.001, 0.003]);
}

#[test]
fn an_led_reads_its_colour_exponential_and_tangent() {
    let led = Element::Led {
        a: 1,
        b: 0,
        color: crate::LedColor::Red,
    };
    let at_rated = led.terminal_current(1.8, None);
    assert!((at_rated - 0.020).abs() < 1e-9, "current = {at_rated}");

    let tangent = led.tangent(1.8).expect("an LED has a tangent");
    assert!(
        (tangent.current(1.8) - at_rated).abs() < 1e-9,
        "tangent read {} against {at_rated}",
        tangent.current(1.8)
    );
    assert!(led.tangent(1.8).is_some_and(|t| t.g > GMIN));
}
