//! Opening errors, the zero-time initial sync, and refusing a deadline behind
//! the common clock.

mod support;

use support::{open, setup, words};
use symbiot_avr::{Cpu, Pin, Port};
use symbiot_board::{Board, BoardError, PinBinding};
use symbiot_core::Netlist;
use symbiot_solver::{
    BackwardEuler, CoSim, CoSimError, NewtonOptions, PinChangeRecord, PinDrive, PinDriver, PinEdge,
    PinModel, Time,
};

fn pb5() -> Pin {
    Pin::new(Port::B, 5)
}

fn pin_fixture(initial: PinDrive, window: Time) -> (Netlist, symbiot_board::BoardSetup) {
    let mut netlist = Netlist {
        num_nodes: 2,
        elements: vec![],
    };
    let driver = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, initial).unwrap();
    let board = setup(
        Cpu::new(words("loop: RJMP loop\n")),
        vec![PinBinding { pin: pb5(), driver }],
        Time::from_nanos(1000),
        window,
    );
    (netlist, board)
}

#[test]
fn a_zero_window_is_refused() {
    let (netlist, board) = pin_fixture(PinDrive::Input, Time::ZERO);

    let error = Board::new(&netlist, board, &BackwardEuler, NewtonOptions::default())
        .err()
        .expect("a zero window cannot bound the core");

    assert_eq!(error, BoardError::ZeroWindow);
    assert!(error.to_string().contains("greater than zero"));
}

#[test]
fn binding_the_same_pin_twice_is_refused() {
    let (netlist, mut board) = pin_fixture(PinDrive::Input, Time::from_nanos(1000));
    let first = board.bindings.remove(0);
    let second = PinBinding {
        pin: pb5(),
        driver: first.driver.clone(),
    };
    board.bindings = vec![first, second];

    let error = Board::new(&netlist, board, &BackwardEuler, NewtonOptions::default())
        .err()
        .expect("a pin can only have one analog node");

    assert_eq!(error, BoardError::DuplicatePin(pb5()));
    assert!(error.to_string().contains("bound more than once"));
}

#[test]
fn opening_propagates_the_composite_refusal() {
    let (netlist, mut board) = pin_fixture(PinDrive::Input, Time::from_nanos(1000));
    board.watches = vec![symbiot_solver::Event::crosses(1, f64::NAN, symbiot_solver::Edge::Rising)];

    let error = Board::new(&netlist, board, &BackwardEuler, NewtonOptions::default())
        .err()
        .expect("the invalid watch reaches the composite");

    assert_eq!(
        error,
        BoardError::CoSim(CoSimError::InvalidWatch { watch: 0 })
    );
    assert!(error.to_string().contains("the coupled board refused the run"));
}

#[test]
fn a_mismatched_drive_gets_a_zero_time_sync_before_caller_edges() {
    // The driver starts driving high while the core resets PB5 as a high-Z
    // input, so opening prepends a zero-time sync to Input. A caller edge at
    // zero then follows it and wins.
    let (netlist, mut board) = pin_fixture(PinDrive::High, Time::from_nanos(1000));
    board.edges = vec![PinEdge {
        pin: 0,
        at: Time::ZERO,
        drive: PinDrive::Low,
    }];
    board.dt_max = Time::from_nanos(100);
    let method = BackwardEuler;
    let mut board = open(&netlist, board, &method);

    board.advance_to(Time::from_nanos(1000)).unwrap();

    assert_eq!(
        board.composite().pin_changes(),
        &[
            PinChangeRecord {
                t: Time::ZERO,
                pin: 0,
                drive: PinDrive::Input,
            },
            PinChangeRecord {
                t: Time::ZERO,
                pin: 0,
                drive: PinDrive::Low,
            },
        ]
    );
    let settled = board.composite().frames().last().unwrap().x[1];
    assert!(settled.abs() < 1e-9, "the caller's low edge must win over the sync");
}

#[test]
fn a_matching_drive_schedules_no_sync_edge() {
    let (netlist, board) = pin_fixture(PinDrive::Input, Time::from_nanos(1000));
    let method = BackwardEuler;
    let mut board = open(&netlist, board, &method);

    board.advance_to(Time::from_nanos(1000)).unwrap();

    assert!(board.composite().pin_changes().is_empty());
}

#[test]
fn a_deadline_behind_the_common_clock_is_refused() {
    let (netlist, board) = pin_fixture(PinDrive::Input, Time::from_nanos(1000));
    let method = BackwardEuler;
    let mut board = open(&netlist, board, &method);
    let deadline = Time::from_nanos(2000);
    board.run_to(deadline).unwrap();

    let error = board.advance_to(Time::from_nanos(500)).unwrap_err();

    assert_eq!(
        error,
        CoSimError::DeadlineBehind {
            deadline: Time::from_nanos(500),
            clock: deadline,
        }
    );
}
