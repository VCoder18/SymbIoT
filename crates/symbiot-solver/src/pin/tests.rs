use symbiot_core::{solve_dc, Element, Netlist};

use super::*;
use crate::integrator::BackwardEuler;
use crate::newton::NewtonOptions;
use crate::run::VecRecorder;
use crate::time::Time;

fn divider_with(drive: PinDrive) -> (Netlist, PinDriver) {
    let mut netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Resistor {
            a: 1,
            b: 0,
            r: 1000.0,
        }],
    };
    let pin = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, drive).unwrap();
    (netlist, pin)
}

#[test]
fn driven_levels_and_pull_up_follow_the_norton_equivalent() {
    let (netlist, _) = divider_with(PinDrive::High);
    let high = solve_dc(&netlist).unwrap()[1];
    let expected_high = 5.0 * 1000.0 / (1000.0 + DEFAULT_RON);
    assert!((high - expected_high).abs() < 1e-12, "high {high}");

    let (netlist, _) = divider_with(PinDrive::Low);
    let low = solve_dc(&netlist).unwrap()[1];
    assert!(low.abs() < 1e-12, "low {low}");

    let (netlist, _) = divider_with(PinDrive::InputPullUp);
    let pull_up = solve_dc(&netlist).unwrap()[1];
    let expected_pull_up = 5.0 * 1000.0 / (1000.0 + DEFAULT_R_PULLUP);
    assert!(
        (pull_up - expected_pull_up).abs() < 1e-12,
        "pull-up {pull_up}"
    );

    let (netlist, _) = divider_with(PinDrive::Input);
    let undriven = solve_dc(&netlist).unwrap()[1];
    assert!(undriven.abs() < 1e-12, "floating input drove {undriven} V");
}

#[test]
fn a_floating_input_does_not_load_a_divider() {
    let mut netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 5.0,
                waveform: None,
            },
            Element::Resistor { a: 1, b: 2, r: 1000.0 },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
        ],
    };
    let _pin = PinDriver::attach(&mut netlist, 2, PinModel::DEFAULT, PinDrive::Input).unwrap();
    let measured = solve_dc(&netlist).unwrap()[2];
    assert!(
        (measured - 2.5).abs() < 1e-6,
        "a high-impedance input loaded the divider to {measured} V"
    );
}

#[test]
fn a_drive_change_updates_a_running_simulation() {
    let mut netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Resistor {
            a: 1,
            b: 0,
            r: 1000.0,
        }],
    };
    let mut pin = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::Low).unwrap();
    let dt = Time::from_seconds(1e-6);
    let mut sim = Simulation::new(&netlist, dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut frames = VecRecorder::default();
    sim.advance_to(dt, &mut frames).unwrap();
    assert!(frames.frames.last().unwrap().x[1].abs() < 1e-12);

    pin.set_drive(&mut sim, PinDrive::High).unwrap();
    sim.advance_to(dt + dt, &mut frames).unwrap();
    let expected = 5.0 * 1000.0 / (1000.0 + DEFAULT_RON);
    let got = frames.frames.last().unwrap().x[1];
    assert!((got - expected).abs() < 1e-12, "got {got}, want {expected}");
    assert_eq!(pin.drive(), PinDrive::High);
}

#[test]
fn comparator_hysteresis_holds_between_thresholds() {
    let mut comparator = Comparator::new(5.0).unwrap();
    assert!((comparator.high_threshold() - 3.0).abs() < 1e-15);
    assert!((comparator.low_threshold() - 1.5).abs() < 1e-15);
    assert!(!comparator.is_high());

    assert!(!comparator.sample(2.99), "below high threshold");
    assert!(comparator.sample(3.01), "above high threshold");
    assert!(comparator.sample(1.51), "still high above low threshold");
    assert!(comparator.sample(3.0), "exactly high threshold holds");
    assert!(!comparator.sample(1.49), "below low threshold");
    assert!(!comparator.sample(2.99), "still low below high threshold");
    assert!(!comparator.sample(1.5), "exactly low threshold holds");
}

#[test]
fn a_logical_read_uses_a_driven_level_before_the_comparator() {
    let (_, mut pin) = divider_with(PinDrive::Low);
    pin.sample(5.0);
    assert!(!pin.logical_read(), "a driven low reads low despite the latch");

    let (_, mut pin) = divider_with(PinDrive::Input);
    assert!(!pin.logical_read());
    pin.sample(5.0);
    assert!(pin.logical_read(), "an input reads its comparator latch");
}

#[test]
fn attach_refuses_ground() {
    let mut netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Resistor {
            a: 1,
            b: 0,
            r: 1000.0,
        }],
    };
    assert_eq!(
        PinDriver::attach(&mut netlist, 0, PinModel::DEFAULT, PinDrive::Low).unwrap_err(),
        PinError::GroundNode
    );
}

#[test]
fn attach_refuses_a_net_outside_the_circuit() {
    let mut netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Resistor {
            a: 1,
            b: 0,
            r: 1000.0,
        }],
    };
    assert_eq!(
        PinDriver::attach(&mut netlist, 9, PinModel::DEFAULT, PinDrive::Low).unwrap_err(),
        PinError::NodeOutOfRange { node: 9, nodes: 2 }
    );
}

#[test]
fn attach_refuses_an_invalid_model_or_comparator() {
    let mut netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Resistor {
            a: 1,
            b: 0,
            r: 1000.0,
        }],
    };
    let bad = PinModel {
        vcc: 5.0,
        ron: 0.0,
        r_pullup: DEFAULT_R_PULLUP,
    };
    assert_eq!(
        PinDriver::attach(&mut netlist, 1, bad, PinDrive::Low).unwrap_err(),
        PinError::InvalidModel
    );
    assert_eq!(
        Comparator::new(0.0).unwrap_err(),
        PinError::InvalidModel
    );
}
