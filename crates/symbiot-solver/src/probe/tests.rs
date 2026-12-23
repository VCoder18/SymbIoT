use super::*;
use crate::{simulate, BackwardEuler, Plan, VecRecorder};
use symbiot_core::{Element, LedColor};

/// 10 V into 1 k in series with 1 uF: the one circuit where the current through
/// the resistor, the capacitor and the source must all be the same number.
fn rc() -> Netlist {
    Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 10.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Capacitor { a: 2, b: 0, c: 1e-6 },
        ],
    }
}

/// Eleven frames at tau/10: one at rest and one tau of charging.
fn rc_frames() -> Vec<Frame> {
    let mut recorder = VecRecorder::default();
    let plan = Plan {
        dt: Time::from_seconds(1e-4),
        steps: 10,
    };
    simulate(&rc(), plan, &BackwardEuler, &mut recorder).unwrap();
    recorder.frames
}

#[test]
fn a_net_probe_reads_the_solved_potential() {
    let netlist = rc();
    let frames = rc_frames();
    let frame = &frames[5];

    assert_eq!(Probe::NetVoltage(2).read(&netlist, frame), Some(frame.x[2]));
    let charging = Probe::NetVoltage(2).read(&netlist, frame).unwrap();
    assert!(charging > 0.0 && charging < 10.0, "{charging} V");
}

#[test]
fn an_element_voltage_probe_reads_between_its_own_two_nets() {
    let netlist = rc();
    let frames = rc_frames();
    let frame = &frames[10];

    assert_eq!(
        Probe::ElementVoltage(1).read(&netlist, frame),
        Some(frame.x[1] - frame.x[2])
    );
    // The capacitor's pin b is ground, so its voltage is the node voltage.
    assert_eq!(
        Probe::ElementVoltage(2).read(&netlist, frame),
        Some(frame.x[2])
    );
}

#[test]
fn a_current_probe_reads_the_frame_rather_than_recomputing() {
    let netlist = rc();
    let frames = rc_frames();
    let frame = &frames[10];

    let source = Probe::ElementCurrent(0).read(&netlist, frame).unwrap();
    let resistor = Probe::ElementCurrent(1).read(&netlist, frame).unwrap();
    let capacitor = Probe::ElementCurrent(2).read(&netlist, frame).unwrap();

    // Series: one current through the resistor and the capacitor, and the
    // source delivers it with the opposite sign.
    assert!((resistor - capacitor).abs() < 1e-12, "{resistor} vs {capacitor}");
    assert!((source + resistor).abs() < 1e-12, "{source} vs {}", -resistor);
    assert!(resistor > 0.0 && resistor < 0.01, "{resistor} A");
}

#[test]
fn a_probe_that_names_nothing_reads_nothing() {
    let netlist = rc();
    let frames = rc_frames();
    let frame = &frames[1];

    assert_eq!(Probe::NetVoltage(99).read(&netlist, frame), None);
    assert_eq!(Probe::ElementVoltage(99).read(&netlist, frame), None);
    assert_eq!(Probe::ElementCurrent(99).read(&netlist, frame), None);
    assert_eq!(Probe::LedBrightness(99).read(&netlist, frame), None);
}

#[test]
fn an_led_brightness_probe_reads_the_led_current_only() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 220.0 },
            Element::Led { a: 2, b: 0, color: LedColor::Red },
        ],
    };
    let mut recorder = VecRecorder::default();
    let plan = Plan {
        dt: Time::from_seconds(1e-4),
        steps: 2,
    };
    simulate(&netlist, plan, &BackwardEuler, &mut recorder).unwrap();
    let frames = &recorder.frames;

    assert_eq!(Probe::LedBrightness(2).read(&netlist, &frames[0]), Some(0.0));
    let current = frames[2].currents[2];
    let expected = 1.0 + 0.2 * (current / 0.020).ln();
    let lit = Probe::LedBrightness(2).read(&netlist, &frames[2]).unwrap();
    assert!((lit - expected).abs() < 1e-12, "brightness = {lit}");
    assert!(lit > 0.9 && lit < 1.0, "brightness = {lit}");

    assert_eq!(Probe::LedBrightness(0).read(&netlist, &frames[2]), None);
    assert_eq!(Probe::LedBrightness(1).read(&netlist, &frames[2]), None);
}

#[test]
fn a_trace_holds_one_sample_per_frame() {
    let netlist = rc();
    let frames = rc_frames();
    let trace = capture(&netlist, Probe::NetVoltage(2), &frames);

    assert_eq!(trace.samples.len(), frames.len());
    assert_eq!(trace.samples[0], (Time::ZERO, 0.0));
    assert_eq!(trace.samples[10], (Time::from_seconds(1e-3), frames[10].x[2]));
}
