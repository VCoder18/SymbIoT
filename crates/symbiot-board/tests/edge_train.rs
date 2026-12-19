//! A 1 kHz square bit-banged by the core and reproduced edge-for-edge on the
//! analog node.
//!
//! The toggle-to-toggle loop is the blink delay with `N = 1999`:
//! `4 * N + 4 = 8000` CPU cycles = 500 µs, so the square period is 16000
//! cycles = 1 ms.

mod support;

use support::{open, setup, words};
use symbiot_avr::{Cpu, Pin, Port};
use symbiot_board::{time_of, PinBinding};
use symbiot_core::{Element, Netlist};
use symbiot_solver::{BackwardEuler, PinDrive, PinDriver, PinModel, Time};

const HALF_PERIOD: u64 = 8_000;

fn square_sketch() -> Vec<u16> {
    words(
        "\
        LDI r16, 0x20
        OUT 0x04, r16      ; DDRB: PB5 output, low
loop:
        OUT 0x03, r16      ; PINB: toggle PB5
        LDI r24, 0xCF
        LDI r25, 0x07      ; N = 1999: 4 * 1999 + 4 = 8000 cycles
delay:
        SBIW r24, 1
        BRNE delay
        RJMP loop
",
    )
}

#[test]
fn every_firmware_edge_reaches_the_analog_node_at_the_scheduled_nanosecond() {
    let mut netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Resistor {
            a: 1,
            b: 0,
            r: 1000.0,
        }],
    };
    let driver = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::Input).unwrap();
    let pin = Pin::new(Port::B, 5);
    let cpu = Cpu::new(square_sketch());
    let setup = setup(
        cpu,
        vec![PinBinding { pin, driver }],
        Time::from_nanos(100_000),
        Time::from_nanos(100_000),
    );
    let method = BackwardEuler;
    let mut board = open(&netlist, setup, &method);

    let deadline = Time::from_nanos(10_000_000);
    board.run_to(deadline).unwrap();

    let changes = board.composite().pin_changes();
    let mut expected = vec![(time_of(2), PinDrive::Low)];
    for toggle in 0..20u64 {
        expected.push((
            time_of(3 + toggle * HALF_PERIOD),
            if toggle % 2 == 0 {
                PinDrive::High
            } else {
                PinDrive::Low
            },
        ));
    }
    assert_eq!(changes.len(), expected.len(), "no pin event may be lost");
    let observed: Vec<(Time, PinDrive)> = changes.iter().map(|c| (c.t, c.drive)).collect();
    assert_eq!(observed, expected);

    let frames = board.composite().frames();
    for change in changes {
        let after = frames
            .iter()
            .find(|frame| frame.t > change.t)
            .expect("a solved frame after every edge");
        match change.drive {
            PinDrive::High => assert!(
                after.x[1] > 4.5,
                "node stayed low after high edge at {} ns: {} V",
                change.t.as_nanos(),
                after.x[1]
            ),
            PinDrive::Low => assert!(
                after.x[1] < 0.5,
                "node stayed high after low edge at {} ns: {} V",
                change.t.as_nanos(),
                after.x[1]
            ),
            other => panic!("unexpected drive {other:?}"),
        }
    }
}
