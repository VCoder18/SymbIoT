use super::*;
use crate::integrator::{BackwardEuler, Integrator};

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
    let step = step_netlist(&netlist, &crate::state::cold(2), k, &[[0.0, 0.0], [0.6, 0.0]]);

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
    let step = step_netlist(&netlist, &crate::state::cold(2), k, &[[0.0, 0.0], [0.0, 0.0]]);
    assert_eq!(step.num_branches(), 1, "only the source pins a voltage");
}

#[test]
fn an_led_is_replaced_by_its_colour_tangent_in_its_slot() {
    let k = BackwardEuler.coefficients(1e-4);
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Led { a: 1, b: 0, color: symbiot_core::LedColor::Red },
        ],
    };
    let guess = 1.8;
    let step = step_netlist(&netlist, &crate::state::cold(2), k, &[[0.0, 0.0], [guess, 0.0]]);

    let Element::Resistor { r, .. } = step.elements[1] else {
        panic!("slot 1 is not a conductance: {:?}", step.elements[1]);
    };
    let is = symbiot_core::LedColor::Red.saturation_current();
    let n = symbiot_core::LED_IDEALITY;
    let g = symbiot_core::diode_conductance(is, n, guess) + 1e-12;
    assert!((r - 1.0 / g).abs() < 1e-6 * r, "r = {r}");
    let Element::CurrentSource { i, .. } = step.elements[2] else {
        panic!("no current source was appended");
    };
    let expected = g * guess - symbiot_core::diode_current(is, n, guess);
    assert!((i - expected).abs() < 1e-12, "i = {i}");
    assert_eq!(step.elements.len(), 3);
}
