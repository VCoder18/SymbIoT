use symbiot_core::{Element, Netlist};

use super::*;
use crate::integrator::BackwardEuler;
use crate::newton::NewtonOptions;
use crate::pin::PinModel;
use crate::time::Time;

fn chain() -> (Netlist, Vec<PinDriver>) {
    let mut netlist = Netlist {
        num_nodes: 4,
        elements: vec![
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
            Element::Resistor { a: 3, b: 0, r: 1000.0 },
        ],
    };
    let input = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::Input).unwrap();
    let out1 = PinDriver::attach(&mut netlist, 2, PinModel::DEFAULT, PinDrive::Low).unwrap();
    let out2 = PinDriver::attach(&mut netlist, 3, PinModel::DEFAULT, PinDrive::High).unwrap();
    (netlist, vec![input, out1, out2])
}

fn settled_sim<'a>(
    netlist: &Netlist,
    method: &'a BackwardEuler,
) -> Simulation<'a> {
    Simulation::new(
        netlist,
        Time::from_nanos(1000),
        method,
        NewtonOptions::default(),
    )
    .unwrap()
}

#[test]
fn a_chain_settles_in_rule_order() {
    let (netlist, mut pins) = chain();
    pins[0].sample(5.0);
    let method = BackwardEuler;
    let mut sim = settled_sim(&netlist, &method);
    let rules = [
        LogicRule {
            output: 1,
            input: 0,
            invert: false,
        },
        LogicRule {
            output: 2,
            input: 1,
            invert: true,
        },
    ];
    settle(&rules, &mut pins, &mut sim).unwrap();
    assert_eq!(pins[1].drive(), PinDrive::High);
    assert_eq!(pins[2].drive(), PinDrive::Low);
}

#[test]
fn a_self_inverting_loop_is_a_named_conflict_at_the_cap() {
    let (netlist, mut pins) = chain();
    let method = BackwardEuler;
    let mut sim = settled_sim(&netlist, &method);
    let rules = [LogicRule {
        output: 1,
        input: 1,
        invert: true,
    }];
    let error = settle(&rules, &mut pins, &mut sim).unwrap_err();
    assert_eq!(
        error,
        SettleError::Conflict {
            cap: SETTLE_PASS_CAP,
            pins: vec![1],
        }
    );
    assert!(error.to_string().contains("did not settle"));
    assert!(error.to_string().contains("within 8 passes"));
}

#[test]
fn a_rule_on_an_unknown_pin_is_refused_before_any_drive_moves() {
    let (netlist, mut pins) = chain();
    let method = BackwardEuler;
    let mut sim = settled_sim(&netlist, &method);
    let rules = [LogicRule {
        output: 1,
        input: 9,
        invert: false,
    }];
    let error = settle(&rules, &mut pins, &mut sim).unwrap_err();
    assert_eq!(
        error,
        SettleError::UnknownPin {
            rule: 0,
            pin: 9,
            pins: 3,
        }
    );
    assert_eq!(pins[1].drive(), PinDrive::Low);
}
