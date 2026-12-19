use symbiot_core::{Element, Netlist, Waveform};

use super::*;
use crate::cosim::CoSim;
use crate::event::Edge;
use crate::integrator::BackwardEuler;
use crate::logic::{SettleError, SETTLE_PASS_CAP};
use crate::pin::{PinModel, DEFAULT_RON};

fn divider(initial: PinDrive) -> (Netlist, PinDriver) {
    let mut netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Resistor {
            a: 1,
            b: 0,
            r: 1000.0,
        }],
    };
    let pin = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, initial).unwrap();
    (netlist, pin)
}

fn composite_setup(pins: Vec<PinDriver>) -> CompositeSetup {
    CompositeSetup {
        pins,
        rules: Vec::new(),
        edges: Vec::new(),
        watches: Vec::new(),
        dt_max: Time::from_nanos(1000),
    }
}

fn open_run<'a>(
    netlist: &Netlist,
    setup: CompositeSetup,
    method: &'a BackwardEuler,
) -> Composite<'a> {
    Composite::new(netlist, setup, method, NewtonOptions::default()).unwrap()
}

fn oscillators() -> Netlist {
    Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 0.0,
                waveform: Some(Box::new(Waveform::Triangle {
                    amplitude: 4.0,
                    frequency: 100.0,
                })),
            },
            Element::VoltageSource {
                a: 2,
                b: 0,
                v: 0.0,
                waveform: Some(Box::new(Waveform::Triangle {
                    amplitude: 4.0,
                    frequency: 97.65625,
                })),
            },
        ],
    }
}

#[test]
fn an_edge_is_reached_exactly_and_drives_the_next_step() {
    let (netlist, pin) = divider(PinDrive::High);
    let method = BackwardEuler;
    let mut setup = composite_setup(vec![pin]);
    setup.edges = vec![PinEdge {
        pin: 0,
        at: Time::from_nanos(1500),
        drive: PinDrive::Low,
    }];
    let mut run = open_run(&netlist, setup, &method);

    run.run_to(Time::from_nanos(2500)).unwrap();

    let times: Vec<u64> = run.frames().iter().map(|frame| frame.t.as_nanos()).collect();
    assert_eq!(times, vec![0, 1000, 1500, 2500]);
    assert_eq!(run.steps(), 3);
    assert_eq!(
        run.pin_changes(),
        &[PinChangeRecord {
            t: Time::from_nanos(1500),
            pin: 0,
            drive: PinDrive::Low,
        }]
    );
    let expected_high = 5.0 * 1000.0 / (1000.0 + DEFAULT_RON);
    let at_edge = run.frames()[2].x[1];
    let after_edge = run.frames()[3].x[1];
    assert!((at_edge - expected_high).abs() < 1e-9, "at edge {at_edge}");
    assert!(after_edge.abs() < 1e-12, "after edge {after_edge}");
    assert_eq!(run.reads().len(), run.frames().len());
}

#[test]
fn an_edge_at_zero_applies_before_the_first_step() {
    let (netlist, pin) = divider(PinDrive::High);
    let method = BackwardEuler;
    let mut setup = composite_setup(vec![pin]);
    setup.edges = vec![PinEdge {
        pin: 0,
        at: Time::ZERO,
        drive: PinDrive::Low,
    }];
    let mut run = open_run(&netlist, setup, &method);

    run.run_to(Time::from_nanos(1000)).unwrap();

    assert_eq!(run.pin_changes()[0].t, Time::ZERO);
    assert_eq!(run.frames().len(), 2);
    assert!(run.frames()[1].x[1].abs() < 1e-12);
}

#[test]
fn edges_are_ordered_by_time_then_pin_and_keep_input_order_on_exact_ties() {
    let mut netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::Resistor { a: 1, b: 0, r: 1000.0 },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
        ],
    };
    let pin0 = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::Low).unwrap();
    let pin1 = PinDriver::attach(&mut netlist, 2, PinModel::DEFAULT, PinDrive::Low).unwrap();
    let method = BackwardEuler;
    let mut setup = composite_setup(vec![pin0, pin1]);
    setup.edges = vec![
        PinEdge {
            pin: 1,
            at: Time::from_nanos(1000),
            drive: PinDrive::High,
        },
        PinEdge {
            pin: 0,
            at: Time::from_nanos(1000),
            drive: PinDrive::High,
        },
        PinEdge {
            pin: 0,
            at: Time::from_nanos(1000),
            drive: PinDrive::Low,
        },
        PinEdge {
            pin: 0,
            at: Time::from_nanos(500),
            drive: PinDrive::High,
        },
    ];
    let mut run = open_run(&netlist, setup, &method);

    run.run_to(Time::from_nanos(1000)).unwrap();

    let order: Vec<(u64, usize, PinDrive)> = run
        .pin_changes()
        .iter()
        .map(|change| (change.t.as_nanos(), change.pin, change.drive))
        .collect();
    assert_eq!(
        order,
        vec![
            (500, 0, PinDrive::High),
            (1000, 0, PinDrive::High),
            (1000, 0, PinDrive::Low),
            (1000, 1, PinDrive::High),
        ]
    );
}

#[test]
fn a_watched_crossing_stops_at_the_root_and_resumes() {
    let netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::VoltageSource {
            a: 1,
            b: 0,
            v: 0.0,
            waveform: Some(Box::new(Waveform::Triangle {
                amplitude: 4.0,
                frequency: 100.0,
            })),
        }],
    };
    let method = BackwardEuler;
    let mut setup = composite_setup(Vec::new());
    setup.dt_max = Time::from_nanos(250_000);
    setup.watches = vec![Event::crosses(1, 3.0, Edge::Rising).within(Time::from_nanos(2500))];
    let mut run = open_run(&netlist, setup, &method);

    let first = run.advance_to(Time::from_nanos(5_000_000)).unwrap();
    let Stop::Threshold { t, node } = first else {
        panic!("expected a threshold stop, got {first:?}");
    };
    assert_eq!(node, 1);
    assert!(t.as_nanos() >= 4_375_000);
    assert!(t.as_nanos() - 4_375_000 <= 2500);
    assert!(run.frames().last().unwrap().x[1] >= 3.0);
    assert_eq!(run.watch_hits(), &[WatchHit { event: 0, t }]);

    assert_eq!(
        run.advance_to(Time::from_nanos(5_000_000)).unwrap(),
        Stop::Reached
    );
    assert_eq!(run.frames().last().unwrap().t, Time::from_nanos(5_000_000));
}

#[test]
fn a_watch_stop_settles_rules_before_the_next_step() {
    let mut netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 0.0,
                waveform: Some(Box::new(Waveform::Triangle {
                    amplitude: 4.0,
                    frequency: 100.0,
                })),
            },
            Element::Resistor {
                a: 2,
                b: 0,
                r: 1000.0,
            },
        ],
    };
    let input = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::Input).unwrap();
    let output = PinDriver::attach(&mut netlist, 2, PinModel::DEFAULT, PinDrive::High).unwrap();
    let method = BackwardEuler;
    let mut setup = composite_setup(vec![input, output]);
    setup.dt_max = Time::from_nanos(250_000);
    setup.rules = vec![LogicRule {
        output: 1,
        input: 0,
        invert: true,
    }];
    setup.watches = vec![Event::crosses(1, 3.0, Edge::Rising).within(Time::from_nanos(2500))];
    let mut run = open_run(&netlist, setup, &method);

    let stop = run.advance_to(Time::from_nanos(5_000_000)).unwrap();

    let Stop::Threshold { t, node } = stop else {
        panic!("expected a threshold stop, got {stop:?}");
    };
    assert_eq!(node, 1);
    let before = run.frames().last().unwrap();
    assert!(before.x[2] > 4.8, "output was not high before the crossing");
    assert_eq!(
        run.advance_to(Time::from_nanos(5_000_000)).unwrap(),
        Stop::Reached
    );
    let after = run
        .frames()
        .iter()
        .find(|frame| frame.t > t)
        .expect("the run stepped past the stop");
    assert!(
        after.x[2].abs() < 1e-12,
        "the rule output did not settle at the watched crossing: {}",
        after.x[2]
    );
}

#[test]
fn multiple_watches_stop_at_the_physically_earliest_crossing() {
    let netlist = oscillators();
    let tolerance = Time::from_nanos(100);
    let method = BackwardEuler;
    let mut setup = composite_setup(Vec::new());
    setup.dt_max = Time::from_nanos(250_000);
    setup.watches = vec![
        Event::crosses(2, 3.0, Edge::Rising).within(tolerance),
        Event::crosses(1, 3.0, Edge::Rising).within(tolerance),
    ];
    let mut run = open_run(&netlist, setup, &method);

    let deadline = Time::from_nanos(5_000_000);
    let first = run.advance_to(deadline).unwrap();
    let Stop::Threshold { t, node } = first else {
        panic!("expected the earlier crossing, got {first:?}");
    };
    assert_eq!((node, t), (1, Time::from_nanos(4_375_000)));

    let second = run.advance_to(deadline).unwrap();
    let Stop::Threshold { t, node } = second else {
        panic!("expected the later crossing, got {second:?}");
    };
    assert_eq!(node, 2);
    assert!(t.as_nanos() >= 4_480_000);
    assert!(t.as_nanos() - 4_480_000 <= tolerance.as_nanos());
    assert_eq!(
        run.watch_hits().iter().map(|hit| hit.event).collect::<Vec<_>>(),
        vec![1, 0]
    );
    assert_eq!(run.advance_to(deadline).unwrap(), Stop::Reached);
}

#[test]
fn run_to_processes_every_watch_stop_before_the_deadline() {
    let netlist = oscillators();
    let method = BackwardEuler;
    let mut setup = composite_setup(Vec::new());
    setup.dt_max = Time::from_nanos(250_000);
    setup.watches = vec![
        Event::crosses(2, 3.0, Edge::Rising).within(Time::from_nanos(100)),
        Event::crosses(1, 3.0, Edge::Rising).within(Time::from_nanos(100)),
    ];
    let mut run = open_run(&netlist, setup, &method);

    let deadline = Time::from_nanos(5_000_000);
    run.run_to(deadline).unwrap();

    assert_eq!(
        run.watch_hits().iter().map(|hit| hit.event).collect::<Vec<_>>(),
        vec![1, 0]
    );
    assert_eq!(run.frames().last().unwrap().t, deadline);
    assert_eq!(run.time(), deadline);
}

#[test]
fn frame_zero_settles_before_the_first_step() {
    let mut netlist = Netlist {
        num_nodes: 3,
        elements: vec![Element::Resistor {
            a: 2,
            b: 0,
            r: 1000.0,
        }],
    };
    let input = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::High).unwrap();
    let output = PinDriver::attach(&mut netlist, 2, PinModel::DEFAULT, PinDrive::High).unwrap();
    let method = BackwardEuler;
    let mut setup = composite_setup(vec![input, output]);
    setup.rules = vec![LogicRule {
        output: 1,
        input: 0,
        invert: true,
    }];
    let mut run = open_run(&netlist, setup, &method);

    run.run_to(Time::from_nanos(1000)).unwrap();

    assert_eq!(run.frames().len(), 2);
    assert!(
        run.frames()[1].x[2].abs() < 1e-12,
        "the high output pin was not settled low at frame 0: {}",
        run.frames()[1].x[2]
    );
    assert_eq!(run.reads()[1].high, vec![true, false]);
}

#[test]
fn a_comparator_change_propagates_through_a_rule_chain() {
    let mut netlist = Netlist {
        num_nodes: 4,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 5.0,
                waveform: None,
            },
            Element::Resistor { a: 2, b: 0, r: 1000.0 },
            Element::Resistor { a: 3, b: 0, r: 1000.0 },
        ],
    };
    let input = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::Input).unwrap();
    let out1 = PinDriver::attach(&mut netlist, 2, PinModel::DEFAULT, PinDrive::Low).unwrap();
    let out2 = PinDriver::attach(&mut netlist, 3, PinModel::DEFAULT, PinDrive::Low).unwrap();
    let method = BackwardEuler;
    let mut setup = composite_setup(vec![input, out1, out2]);
    setup.rules = vec![
        LogicRule {
            output: 1,
            input: 0,
            invert: true,
        },
        LogicRule {
            output: 2,
            input: 1,
            invert: true,
        },
    ];
    let mut run = open_run(&netlist, setup, &method);

    run.run_to(Time::from_nanos(2000)).unwrap();

    assert_eq!(run.frames().len(), 3);
    assert_eq!(run.reads()[2].high, vec![true, false, true]);
}

#[test]
fn a_self_inverting_rule_is_a_named_conflict() {
    let (netlist, pin) = divider(PinDrive::Low);
    let method = BackwardEuler;
    let mut setup = composite_setup(vec![pin]);
    setup.rules = vec![LogicRule {
        output: 0,
        input: 0,
        invert: true,
    }];
    let mut run = open_run(&netlist, setup, &method);

    let error = run.run_to(Time::from_nanos(1000)).unwrap_err();
    assert_eq!(
        error,
        CoSimError::Settle(SettleError::Conflict {
            cap: SETTLE_PASS_CAP,
            pins: vec![0],
        })
    );
    assert!(error.to_string().contains("did not settle"));
}

#[test]
fn a_deadline_behind_the_clock_is_refused() {
    let (netlist, pin) = divider(PinDrive::High);
    let method = BackwardEuler;
    let mut run = open_run(&netlist, composite_setup(vec![pin]), &method);
    run.run_to(Time::from_nanos(1000)).unwrap();
    let error = run.run_to(Time::from_nanos(500)).unwrap_err();
    assert_eq!(
        error,
        CoSimError::DeadlineBehind {
            deadline: Time::from_nanos(500),
            clock: Time::from_nanos(1000),
        }
    );
}

#[test]
fn construction_refuses_an_unknown_edge_pin() {
    let (netlist, pin) = divider(PinDrive::Low);
    let method = BackwardEuler;
    let mut setup = composite_setup(vec![pin]);
    setup.edges = vec![PinEdge {
        pin: 3,
        at: Time::from_nanos(500),
        drive: PinDrive::High,
    }];
    let error = Composite::new(&netlist, setup, &method, NewtonOptions::default())
        .err()
        .unwrap();
    assert_eq!(
        error,
        CoSimError::UnknownPin {
            edge: 0,
            pin: 3,
            pins: 1,
        }
    );
}

#[test]
fn construction_refuses_a_rule_on_an_unknown_pin() {
    let (netlist, pin) = divider(PinDrive::Low);
    let method = BackwardEuler;
    let mut setup = composite_setup(vec![pin]);
    setup.rules = vec![LogicRule {
        output: 0,
        input: 4,
        invert: false,
    }];
    let error = Composite::new(&netlist, setup, &method, NewtonOptions::default())
        .err()
        .unwrap();
    assert_eq!(
        error,
        CoSimError::Settle(SettleError::UnknownPin {
            rule: 0,
            pin: 4,
            pins: 1,
        })
    );
}

#[test]
fn construction_refuses_an_unknown_watch_node() {
    let (netlist, pin) = divider(PinDrive::Low);
    let method = BackwardEuler;
    let mut setup = composite_setup(vec![pin]);
    setup.watches = vec![Event::crosses(9, 2.5, Edge::Rising)];
    let error = Composite::new(&netlist, setup, &method, NewtonOptions::default())
        .err()
        .unwrap();
    assert_eq!(
        error,
        CoSimError::UnknownWatch {
            watch: 0,
            node: 9,
            nodes: 2,
        }
    );
}

#[test]
fn construction_refuses_an_unaimable_watch() {
    let (netlist, pin) = divider(PinDrive::Low);
    let method = BackwardEuler;
    for watch in [
        Event::crosses(1, f64::NAN, Edge::Rising),
        Event::crosses(1, 2.5, Edge::Rising).within(Time::ZERO),
    ] {
        let mut setup = composite_setup(vec![pin.clone()]);
        setup.watches = vec![watch];
        let error = Composite::new(&netlist, setup, &method, NewtonOptions::default())
            .err()
            .unwrap();
        assert_eq!(error, CoSimError::InvalidWatch { watch: 0 });
    }
}

#[test]
fn a_scheduled_runtime_edge_joins_the_queue_in_time_order() {
    let (netlist, pin) = divider(PinDrive::Low);
    let method = BackwardEuler;
    let mut setup = composite_setup(vec![pin]);
    setup.dt_max = Time::from_nanos(1000);
    setup.edges = vec![
        PinEdge {
            pin: 0,
            at: Time::from_nanos(2000),
            drive: PinDrive::High,
        },
        PinEdge {
            pin: 0,
            at: Time::from_nanos(2000),
            drive: PinDrive::Low,
        },
    ];
    let mut run = open_run(&netlist, setup, &method);
    run.run_to(Time::from_nanos(500)).unwrap();

    run.schedule_edge(PinEdge {
        pin: 0,
        at: Time::from_nanos(1500),
        drive: PinDrive::High,
    })
    .unwrap();
    run.schedule_edge(PinEdge {
        pin: 0,
        at: Time::from_nanos(2000),
        drive: PinDrive::Input,
    })
    .unwrap();
    run.run_to(Time::from_nanos(2500)).unwrap();

    let order: Vec<(u64, PinDrive)> = run
        .pin_changes()
        .iter()
        .map(|change| (change.t.as_nanos(), change.drive))
        .collect();
    assert_eq!(
        order,
        vec![
            (1500, PinDrive::High),
            (2000, PinDrive::High),
            (2000, PinDrive::Low),
            (2000, PinDrive::Input),
        ]
    );
    let before_tie = run
        .frames()
        .iter()
        .find(|frame| frame.t == Time::from_nanos(2000))
        .expect("the step was cut at the runtime edge");
    assert!(before_tie.x[1] > 4.8, "the runtime edge did not drive the pin");
    assert!(run.frames().last().unwrap().x[1].abs() < 1e-12);
}

#[test]
fn a_runtime_edge_at_the_current_clock_applies_immediately() {
    let (netlist, pin) = divider(PinDrive::Low);
    let method = BackwardEuler;
    let mut run = open_run(&netlist, composite_setup(vec![pin]), &method);
    run.run_to(Time::from_nanos(1000)).unwrap();
    assert!(run.pin_changes().is_empty());

    run.schedule_edge(PinEdge {
        pin: 0,
        at: Time::from_nanos(1000),
        drive: PinDrive::High,
    })
    .unwrap();

    assert_eq!(
        run.pin_changes(),
        &[PinChangeRecord {
            t: Time::from_nanos(1000),
            pin: 0,
            drive: PinDrive::High,
        }]
    );
    run.run_to(Time::from_nanos(1500)).unwrap();
    assert!(run.frames().last().unwrap().x[1] > 4.8);
}

#[test]
fn a_runtime_edge_before_start_waits_for_frame_zero() {
    let (netlist, pin) = divider(PinDrive::Low);
    let method = BackwardEuler;
    let mut run = open_run(&netlist, composite_setup(vec![pin]), &method);

    run.schedule_edge(PinEdge {
        pin: 0,
        at: Time::ZERO,
        drive: PinDrive::High,
    })
    .unwrap();
    assert!(run.pin_changes().is_empty());

    run.advance_to(Time::ZERO).unwrap();
    assert_eq!(run.pin_changes().len(), 1);
    assert_eq!(run.pin_changes()[0].t, Time::ZERO);
    run.run_to(Time::from_nanos(1000)).unwrap();
    assert!(run.frames().last().unwrap().x[1] > 4.8);
}

#[test]
fn scheduling_refuses_an_unknown_pin_or_a_past_edge() {
    let (netlist, pin) = divider(PinDrive::Low);
    let method = BackwardEuler;
    let mut run = open_run(&netlist, composite_setup(vec![pin]), &method);
    run.run_to(Time::from_nanos(1000)).unwrap();

    let unknown = run
        .schedule_edge(PinEdge {
            pin: 2,
            at: Time::from_nanos(1500),
            drive: PinDrive::High,
        })
        .unwrap_err();
    assert_eq!(
        unknown,
        CoSimError::UnknownScheduledPin { pin: 2, pins: 1 }
    );
    assert!(unknown.to_string().contains("pin 2"));

    let past = run
        .schedule_edge(PinEdge {
            pin: 0,
            at: Time::from_nanos(500),
            drive: PinDrive::High,
        })
        .unwrap_err();
    assert_eq!(
        past,
        CoSimError::PastEdge {
            at: Time::from_nanos(500),
            clock: Time::from_nanos(1000),
        }
    );
    run.run_to(Time::from_nanos(2000)).unwrap();
    assert!(run.pin_changes().is_empty());
}
