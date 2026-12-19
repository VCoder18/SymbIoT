//! Comparator readings feed back into the core: a sketch waits for PB0 to read
//! high and then raises PB5.
//!
//! PD6 drives node 1, which has a 10 kΩ pull-down and PB0's comparator attached
//! to the same node. Raising PD6 steps the node to about 5 V; the armed crossing
//! of 3.5 V must stop the composite, the latest sample must latch PB0 high,
//! and the sketch must then raise PB5.

mod support;

use support::{open, setup, words};
use symbiot_avr::{Cpu, Pin, Port, PinState};
use symbiot_board::PinBinding;
use symbiot_core::{Element, Netlist};
use symbiot_solver::{
    BackwardEuler, CoSim, Edge, Event, PinDrive, PinDriver, PinModel, Stop, Time,
};

fn tolerance() -> Time {
    Time::from_nanos(20)
}

fn sketch() -> Vec<u16> {
    words(
        "\
        LDI r16, 0x40
        OUT 0x0a, r16      ; DDRD bit 6: PD6 output, low
        LDI r16, 0x20
        OUT 0x04, r16      ; DDRB bit 5: PB5 output, low
        LDI r16, 0x40
        OUT 0x0b, r16      ; PORTD bit 6: drive the node high
wait:
        IN r16, 0x03       ; PINB
        ANDI r16, 0x01
        BREQ wait          ; wait for the comparator on PB0
        LDI r16, 0x20
        OUT 0x05, r16      ; PORTB bit 5: the latch released the sketch
done:   RJMP done
",
    )
}

#[test]
fn the_comparator_latch_reaches_pinb_and_releases_the_waiting_sketch() {
    let mut netlist = Netlist {
        num_nodes: 2,
        elements: vec![Element::Resistor {
            a: 1,
            b: 0,
            r: 10_000.0,
        }],
    };
    let drive = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::Input).unwrap();
    let sense = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::Input).unwrap();
    let pd6 = Pin::new(Port::D, 6);
    let pb0 = Pin::new(Port::B, 0);
    let pb5 = Pin::new(Port::B, 5);
    let cpu = Cpu::new(sketch());
    let mut board_setup = setup(
        cpu,
        vec![
            PinBinding { pin: pd6, driver: drive },
            PinBinding { pin: pb0, driver: sense },
        ],
        Time::from_nanos(500),
        Time::from_nanos(100),
    );
    board_setup.watches = vec![Event::crosses(1, 3.5, Edge::Rising).within(tolerance())];
    let method = BackwardEuler;
    let mut board = open(&netlist, board_setup, &method);
    let deadline = Time::from_nanos(5_000);

    let stop = board.advance_to(deadline).unwrap();
    let Stop::Threshold { t, node } = stop else {
        panic!("expected the PD6 node crossing 3.5 V, got {stop:?}");
    };
    assert_eq!(node, 1);
    let changes = board.composite().pin_changes();
    let high = changes
        .iter()
        .find(|change| change.drive == PinDrive::High)
        .expect("PD6 was driven high");
    assert_eq!(high.t, Time::from_nanos(375));
    assert!(
        t >= high.t && t - high.t <= tolerance(),
        "the crossing landed at {} ns, {} ns after the {} ns edge (tolerance {} ns)",
        t.as_nanos(),
        (t - high.t).as_nanos(),
        high.t.as_nanos(),
        tolerance().as_nanos()
    );
    assert!(
        board.composite().reads().last().unwrap().high[1],
        "the landing frame must sample PB0 high"
    );
    assert_eq!(
        board.cpu().pin_state(pb5),
        PinState::Low,
        "the sketch must still be waiting when the crossing stops the run"
    );

    board.run_to(deadline).unwrap();

    assert_eq!(board.time(), deadline);
    assert_eq!(board.cpu().pin_state(pb5), PinState::High);
    assert_eq!(board.cpu().data[0x25] & 0x20, 0x20, "PORTB bit 5 set");
    assert!(
        board.cycles() >= 15,
        "the sketch needed at least 15 cycles to react, ran {}",
        board.cycles()
    );
}
