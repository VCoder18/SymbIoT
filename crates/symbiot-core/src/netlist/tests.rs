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
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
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
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::CurrentSource { a: 2, b: 0, i: 0.01, waveform: None },
        ],
    };
    assert_eq!(netlist.num_branches(), 2);
}

#[test]
fn serde_roundtrip_preserves_the_solution() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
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
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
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

#[test]
fn an_instant_folds_the_shape_into_the_value() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::VoltageSource {
            a: 1,
            b: 0,
            v: 2.5,
            waveform: Some(Box::new(Waveform::Square { amplitude: 2.5, frequency: 1e3, duty: 0.5 })),
        }],
    };

    let high = netlist.at(0.25e-3);
    assert_eq!(high.elements[0].branch_voltage(), Some(5.0));
    assert!(high.elements[0].waveform().is_none());

    let low = netlist.at(0.75e-3);
    assert_eq!(low.elements[0].branch_voltage(), Some(0.0));
}

#[test]
fn an_instant_keeps_the_shape_of_the_circuit() {
    let drawn = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 2.5,
                waveform: Some(Box::new(Waveform::Sine { amplitude: 2.5, frequency: 1e3, phase: 0.0 })),
            },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Capacitor { a: 2, b: 0, c: 100e-9 },
        ],
    };
    let mut instant = Netlist { num_nodes: 0, elements: vec![] };

    drawn.at_into(0.25e-3, &mut instant);

    // Same nets, same slots, same branch rows: only the source's number moved.
    assert_eq!(instant.num_nodes, drawn.num_nodes);
    assert_eq!(instant.elements.len(), drawn.elements.len());
    assert_eq!(instant.num_branches(), drawn.num_branches());
    assert_eq!(instant.elements[1].nodes(), drawn.elements[1].nodes());
    // 2.5 + 2.5 * sin(pi/2) = 5 V
    let peak = instant.elements[0].branch_voltage().unwrap();
    assert!((peak - 5.0).abs() < 1e-12, "{peak}");

    // Refilling the same netlist is the same slot count and the next instant.
    drawn.at_into(0.75e-3, &mut instant);
    let trough = instant.elements[0].branch_voltage().unwrap();
    assert!(trough.abs() < 1e-12, "{trough}");
    assert_eq!(instant.elements.len(), 3);
}

#[test]
fn a_plain_source_writes_no_waveform_key() {
    // The wire format has to stay readable by a reader that has never heard of
    // waveforms, so the absent shape is absent rather than `null`.
    let element = Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None };
    assert_eq!(
        serde_json::to_string(&element).unwrap(),
        r#"{"kind":"voltage_source","a":1,"b":0,"v":5.0}"#
    );
}

#[test]
fn a_waveform_survives_the_wire_format() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::VoltageSource {
            a: 1,
            b: 0,
            v: 2.5,
            waveform: Some(Box::new(Waveform::Square {
                amplitude: 2.5,
                frequency: 1000.0,
                duty: 0.5,
            })),
        }],
    };

    let json = serde_json::to_string(&netlist).unwrap();
    assert!(json.contains(r#""waveform":{"kind":"square""#), "{json}");

    let back: Netlist = serde_json::from_str(&json).unwrap();
    assert_eq!(back.elements[0].waveform(), netlist.elements[0].waveform());
}

#[test]
fn the_circuit_bends_where_its_earliest_source_does() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 2.5,
                waveform: Some(Box::new(Waveform::Square {
                    amplitude: 2.5,
                    frequency: 1e3,
                    duty: 0.5,
                })),
            },
            Element::VoltageSource {
                a: 2,
                b: 0,
                v: 1.0,
                waveform: Some(Box::new(Waveform::Triangle {
                    amplitude: 1.0,
                    frequency: 1e3,
                })),
            },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
        ],
    };
    // Both shapes bend at half a period, and the next bend after that is one
    // whole period on: the answer is the earliest of them, not the first found.
    assert_eq!(netlist.next_corner_after(0.0), Some(0.5e-3));
    assert_eq!(netlist.next_corner_after(0.5e-3), Some(1.0e-3));

    let still = Netlist {
        num_nodes: 2,
        elements: vec![Element::VoltageSource {
            a: 1,
            b: 0,
            v: 1.0,
            waveform: None,
        }],
    };
    assert_eq!(still.next_corner_after(0.0), None);
}

#[test]
fn element_keeps_its_measured_size_with_transistor_parameters_boxed() {
    assert_eq!(std::mem::size_of::<Element>(), 40);
}

#[test]
fn transistor_parameters_are_validated() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![Element::Mosfet {
            drain: 1,
            gate: 2,
            source: 0,
            polarity: crate::MosfetPolarity::Nmos,
            params: Box::new(crate::MosfetParams {
                kp: 0.0,
                vto: 1.0,
                lambda: 0.0,
                body_is: 1e-12,
            }),
        }],
    };
    assert_eq!(netlist.validate(), Err(SolveError::InvalidModel { element: 0 }));

    let mut bad_beta = netlist.clone();
    bad_beta.elements[0] = Element::Bjt {
        collector: 1,
        base: 2,
        emitter: 0,
        polarity: crate::BjtPolarity::Npn,
        params: Box::new(crate::BjtParams {
            is: 1e-12,
            beta_f: 100.0,
            beta_r: 0.0,
            early_voltage: 100.0,
        }),
    };
    assert_eq!(bad_beta.validate(), Err(SolveError::InvalidModel { element: 0 }));
}

#[test]
fn a_transistor_terminal_past_the_last_node_is_out_of_range() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Mosfet {
            drain: 1,
            gate: 2,
            source: 0,
            polarity: crate::MosfetPolarity::Nmos,
            params: Box::new(crate::MosfetParams {
                kp: 1e-3,
                vto: 1.0,
                lambda: 0.0,
                body_is: 1e-12,
            }),
        }],
    };
    assert_eq!(
        netlist.validate(),
        Err(SolveError::NodeOutOfRange { element: 0, node: 2 })
    );
}

#[test]
fn transistor_serde_round_trips_with_polarity_and_boxed_params() {
    let netlist = Netlist {
        num_nodes: 4,
        elements: vec![Element::Bjt {
            collector: 1,
            base: 2,
            emitter: 3,
            polarity: crate::BjtPolarity::Pnp,
            params: Box::new(crate::BjtParams {
                is: 1e-12,
                beta_f: 100.0,
                beta_r: 1.0,
                early_voltage: 80.0,
            }),
        }],
    };
    let json = serde_json::to_string(&netlist).unwrap();
    assert!(json.contains(r#""kind":"bjt""#), "{json}");
    assert!(json.contains(r#""polarity":"pnp""#), "{json}");
    let back: Netlist = serde_json::from_str(&json).unwrap();
    assert_eq!(back.elements.len(), 1);
    assert!(matches!(
        back.elements[0],
        Element::Bjt { polarity: crate::BjtPolarity::Pnp, .. }
    ));
}

#[test]
fn an_led_survives_the_wire_format() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Led {
                a: 1,
                b: 0,
                color: crate::LedColor::Blue,
            },
        ],
    };
    let json = serde_json::to_string(&netlist).unwrap();
    assert!(json.contains(r#""kind":"led""#), "{json}");
    assert!(json.contains(r#""color":"blue""#), "{json}");
    let back: Netlist = serde_json::from_str(&json).unwrap();
    assert_eq!(serde_json::to_string(&back).unwrap(), json);
    assert!(matches!(
        back.elements[1],
        Element::Led { color: crate::LedColor::Blue, .. }
    ));
}
