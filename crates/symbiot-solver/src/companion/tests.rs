use super::*;
use crate::integrator::{BackwardEuler, Integrator, Trapezoidal};

fn capacitor(c: f64) -> Element {
    Element::Capacitor { a: 1, b: 0, c }
}

fn inductor(l: f64) -> Element {
    Element::Inductor { a: 1, b: 0, l }
}

#[test]
fn a_capacitor_is_c_over_h_under_backward_euler() {
    let k = BackwardEuler.coefficients(1e-4);
    // 5 V on 1 uF is 5 uC of charge.
    let before = History { q: 5e-6, f: 0.0 };
    let companion = of(&capacitor(1e-6), before, k).unwrap();

    assert!((companion.g - 0.01).abs() < 1e-15, "g = {}", companion.g);
    // The source term is the charge already on the plates, scaled by 1/h.
    assert!((companion.i - 0.05).abs() < 1e-12, "i = {}", companion.i);
}

#[test]
fn a_capacitor_also_remembers_its_current_under_trapezoidal() {
    let k = Trapezoidal.coefficients(1e-4);
    let before = History { q: 5e-6, f: 0.25 };
    let companion = of(&capacitor(1e-6), before, k).unwrap();

    // 2C/h, twice backward Euler's conductance.
    assert!((companion.g - 0.02).abs() < 1e-15, "g = {}", companion.g);
    // (2/h)·q + f, so both fields of the history are used.
    assert!((companion.i - 0.35).abs() < 1e-12, "i = {}", companion.i);
}

#[test]
fn an_inductor_is_h_over_l_under_backward_euler() {
    let k = BackwardEuler.coefficients(1e-4);
    // 2 mA already flowing in 1 mH is 2 uWb of flux linkage.
    let before = History {
        q: 1e-3 * 0.002,
        f: 0.0,
    };
    let companion = of(&inductor(1e-3), before, k).unwrap();

    assert!((companion.g - 0.1).abs() < 1e-12, "g = {}", companion.g);
    // Backward Euler carries the previous current forward: i_eq is minus it.
    assert!((companion.i + 0.002).abs() < 1e-12, "i = {}", companion.i);
}

#[test]
fn an_element_that_stores_nothing_has_no_companion() {
    let k = BackwardEuler.coefficients(1e-4);
    let cold = History { q: 0.0, f: 0.0 };

    let resistor = Element::Resistor {
        a: 1,
        b: 0,
        r: 1000.0,
    };
    assert!(of(&resistor, cold, k).is_none());
    // Zero farads is an open circuit, not an infinite conductance.
    assert!(of(&capacitor(0.0), cold, k).is_none());
    // Zero henries is a short, and is left to its branch row.
    assert!(of(&inductor(0.0), cold, k).is_none());
}


#[test]
fn a_diode_is_replaced_by_its_tangent_in_the_slot_it_occupied() {
    let k = BackwardEuler.coefficients(1e-4);
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Diode {
                a: 1,
                b: 0,
                is: 1e-12,
                n: 1.0,
            },
        ],
    };
    let step = step_netlist(&netlist, &crate::state::cold(2), k, &[0.0, 0.6]);

    // The source keeps slot 0; the diode's slot becomes its tangent, and the
    // one current source is appended after the last original element.
    assert!(matches!(step.elements[0], Element::VoltageSource { .. }));
    let Element::Resistor { r, .. } = step.elements[1] else {
        panic!("slot 1 is not a conductance: {:?}", step.elements[1]);
    };
    let g = symbiot_core::diode_conductance(1e-12, 1.0, 0.6) + 1e-12;
    assert!((r - 1.0 / g).abs() < 1e-6 * r, "r = {r}");
    let Element::CurrentSource { i, .. } = step.elements[2] else {
        panic!("no current source was appended");
    };
    let expected = g * 0.6 - symbiot_core::diode_current(1e-12, 1.0, 0.6);
    assert!((i - expected).abs() < 1e-12, "i = {i}");
    assert_eq!(step.elements.len(), 3);
}

#[test]
fn a_diode_adds_no_branch_to_the_solution() {
    // A diode carries its current through its conductance, not a matrix unknown.
    // If it ever gained a branch row, every solution index after it would move.
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Diode {
                a: 1,
                b: 0,
                is: 1e-12,
                n: 1.0,
            },
        ],
    };
    let k = BackwardEuler.coefficients(1e-4);
    let step = step_netlist(&netlist, &crate::state::cold(2), k, &[0.0, 0.0]);
    assert_eq!(step.num_branches(), 1, "only the source pins a voltage");
}
