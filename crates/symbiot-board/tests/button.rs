//! A push-button on PD2 with the internal pull-up, simulated as a 100 Ω
//! source that releases to 5 V and presses to 0 V.
//!
//! The sketch waits for a low level, waits 512 µs, checks low again, counts
//! the press in SRAM, then debounces the release the same way.

mod support;

use support::{open, setup, words};
use symbiot_avr::{Cpu, Pin, Port};
use symbiot_board::PinBinding;
use symbiot_core::{Element, Netlist, Waveform};
use symbiot_solver::{BackwardEuler, PinDrive, PinDriver, PinModel, Time};

const PRESS_COUNT: usize = 0x0100;

fn button_sketch() -> Vec<u16> {
    words(
        "\
        LDI r16, 0x04
        OUT 0x0b, r16      ; PORTD bit 2: pull-up on PD2
main:
        IN r16, 0x09       ; PIND
        ANDI r16, 0x04
        BRNE main          ; wait until the button pulls low
        LDI r24, 0x00
        LDI r25, 0x08      ; 4 * 2048 cycles ≈ 512 us
debounce_low:
        SBIW r24, 1
        BRNE debounce_low
        IN r16, 0x09
        ANDI r16, 0x04
        BRNE main          ; bounced back high: not a press
        INC r17
        STS 0x0100, r17
wait_high:
        IN r16, 0x09
        ANDI r16, 0x04
        BREQ wait_high     ; wait until released
        LDI r24, 0x00
        LDI r25, 0x08
debounce_high:
        SBIW r24, 1
        BRNE debounce_high
        IN r16, 0x09
        ANDI r16, 0x04
        BREQ wait_high     ; bounced low again: stay released wait
        RJMP main
",
    )
}

fn run_button(frequency: f64, duty: f64, run_for: Time) -> u8 {
    let mut netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::Resistor {
                a: 2,
                b: 1,
                r: 100.0,
            },
            Element::VoltageSource {
                a: 2,
                b: 0,
                v: 2.5,
                waveform: Some(Box::new(Waveform::Square {
                    amplitude: 2.5,
                    frequency,
                    duty,
                })),
            },
        ],
    };
    let driver = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::Input).unwrap();
    let pin = Pin::new(Port::D, 2);
    let cpu = Cpu::new(button_sketch());
    let setup = setup(
        cpu,
        vec![PinBinding { pin, driver }],
        Time::from_nanos(25_000),
        Time::from_nanos(25_000),
    );
    let method = BackwardEuler;
    let mut board = open(&netlist, setup, &method);

    board.run_to(run_for).unwrap();
    board.cpu().data[PRESS_COUNT]
}

#[test]
fn a_held_button_press_is_counted_once_after_the_debounce_delay() {
    // 100 Hz square: 5 ms released, 5 ms pressed. Three presses begin at
    // 5, 15 and 25 ms; the last debounce finishes before 26 ms.
    let presses = run_button(100.0, 0.5, Time::from_nanos(26_000_000));

    assert_eq!(presses, 3);
}

#[test]
fn a_press_shorter_than_the_debounce_delay_is_rejected() {
    // duty 0.98: the button is low for only 200 µs, shorter than the 512 µs
    // software debounce, twice in 26 ms.
    let presses = run_button(100.0, 0.98, Time::from_nanos(26_000_000));

    assert_eq!(presses, 0, "a 200 us press must not pass a 512 us debounce");
}
