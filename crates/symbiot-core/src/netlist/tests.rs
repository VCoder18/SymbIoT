use super::*;
use crate::solve_dc;

#[test]
fn empty_netlist_reports_no_ground() {
    let netlist = Netlist {
        num_nodes: 0,
        elements: vec![],
    };
    assert_eq!(solve_dc(&netlist), Err(SolveError::NoGround));
}

#[test]
fn zero_ohm_resistor_is_rejected() {
    // 1/0 is inf, and inf - inf is NaN: this used to return Ok([NaN, ...]).
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0 },
            Element::Resistor { a: 1, b: 0, r: 0.0 },
        ],
    };
    assert_eq!(
        solve_dc(&netlist),
        Err(SolveError::ShortCircuit { element: 1 })
    );
}

#[test]
fn element_referencing_missing_node_is_rejected() {
    // Node 5 does not exist in a 2-node netlist; this used to panic.
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Resistor { a: 1, b: 5, r: 1000.0 }],
    };
    assert_eq!(
        solve_dc(&netlist),
        Err(SolveError::NodeOutOfRange { element: 0, node: 5 })
    );
}

#[test]
fn branch_count_covers_sources_and_inductors() {
    // Only the elements that pin a voltage own a current unknown.
    // Capacitors are companions and current sources inject; neither gets a row.
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Inductor { a: 1, b: 2, l: 1e-3 },
            Element::Capacitor { a: 2, b: 0, c: 1e-6 },
            Element::VoltageSource { a: 1, b: 0, v: 10.0 },
            Element::CurrentSource { a: 2, b: 0, i: 0.01 },
        ],
    };
    assert_eq!(netlist.num_branches(), 2);
}

#[test]
fn serde_roundtrip_preserves_the_solution() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0 },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
        ],
    };
    let json = serde_json::to_string(&netlist).unwrap();
    let back: Netlist = serde_json::from_str(&json).unwrap();
    assert_eq!(solve_dc(&netlist).unwrap(), solve_dc(&back).unwrap());
}

#[test]
fn a_diode_survives_the_wire_format() {
    // The canvas sends this netlist through the IPC, so the diode has to be a
    // tag the schema knows before the solver ever sees it.
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0 },
            Element::Diode {
                a: 1,
                b: 0,
                is: 1e-12,
                n: 1.0,
            },
        ],
    };
    let json = serde_json::to_string(&netlist).unwrap();
    let back: Netlist = serde_json::from_str(&json).unwrap();
    assert_eq!(serde_json::to_string(&back).unwrap(), json);
    assert!(json.contains("\"kind\":\"diode\""));
}

#[test]
fn a_diode_with_a_zero_saturation_current_is_rejected() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Diode {
            a: 1,
            b: 0,
            is: 0.0,
            n: 1.0,
        }],
    };
    assert_eq!(
        netlist.validate(),
        Err(SolveError::InvalidModel { element: 0 })
    );
}

#[test]
fn a_diode_with_a_zero_emission_coefficient_is_rejected() {
    // `n` divides the exponent, so zero would make every voltage infinite.
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Diode {
            a: 1,
            b: 0,
            is: 1e-12,
            n: 0.0,
        }],
    };
    assert_eq!(
        netlist.validate(),
        Err(SolveError::InvalidModel { element: 0 })
    );
}
