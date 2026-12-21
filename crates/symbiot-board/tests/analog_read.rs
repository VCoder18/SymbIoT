//! `analogRead` of a potentiometer: a 5 V source drives a resistor divider
//! whose wiper is bound to a Port C pin. Firmware selects AVCC as reference
//! and the matching ADC channel, runs one conversion and stores the ten-bit
//! code. The code must land within one LSB of the divider's analytic value.

mod support;

use support::{open, setup, words};
use symbiot_avr::{Cpu, Pin, Port};
use symbiot_board::PinBinding;
use symbiot_core::{Element, Netlist};
use symbiot_solver::{BackwardEuler, PinDrive, PinDriver, PinModel, Time};

const ADCSRA: usize = 0x7a;

const ADSC: u8 = 0x40;
const ADIF: u8 = 0x10;

fn sketch(channel: u8) -> Vec<u16> {
    let admux = 0x40 | channel; // AVCC reference, right adjusted, single-ended
    words(&format!(
        "\
        LDI r24, 0x90
        LDI r25, 0x01      ; ~1600 cycles: let the board solve the divider
settle: SBIW r24, 1
        BRNE settle
        LDI r16, 0x{admux:02x}
        STS 0x7C, r16      ; ADMUX: AVCC reference, channel {channel}
        LDI r16, 0x87
        STS 0x7A, r16      ; ADCSRA: enable, prescale 128
        LDI r16, 0xc7
        STS 0x7A, r16      ; ADCSRA: start one conversion
wait:   LDS r17, 0x7A
        ANDI r17, 0x40
        BRNE wait
        LDS r24, 0x78      ; ADCL first
        LDS r25, 0x79      ; ADCH second
        STS 0x0100, r24
        STS 0x0101, r25
done:   RJMP done
"
    ))
}

/// Runs one analog read on a divider between `top_ohms` (from 5 V) and
/// `bottom_ohms` (to ground), returning the stored code, the wiper voltage and
/// the final ADCSRA value.
fn read_potentiometer(pin: Pin, channel: u8, top_ohms: f64, bottom_ohms: f64) -> (u16, f64, u8) {
    let mut netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 5.0,
                waveform: None,
            },
            Element::Resistor {
                a: 1,
                b: 2,
                r: top_ohms,
            },
            Element::Resistor {
                a: 2,
                b: 0,
                r: bottom_ohms,
            },
        ],
    };
    let sense =
        PinDriver::attach(&mut netlist, 2, PinModel::DEFAULT, PinDrive::Input).unwrap();
    let board_setup = setup(
        Cpu::new(sketch(channel)),
        vec![PinBinding { pin, driver: sense }],
        Time::from_nanos(50_000),
        Time::from_nanos(50_000),
    );
    let method = BackwardEuler;
    let mut board = open(&netlist, board_setup, &method);
    board.run_to(Time::from_nanos(500_000)).unwrap();
    let low = u16::from(board.cpu().data[0x0100]);
    let high = u16::from(board.cpu().data[0x0101] & 0x03);
    let volts = 5.0 * bottom_ohms / (top_ohms + bottom_ohms);
    (low | (high << 8), volts, board.cpu().data[ADCSRA])
}

#[test]
fn a_potentiometer_on_pc0_reads_within_one_lsb() {
    // Arrange: 60 % wiper on PC0, ADC channel 0.
    let (top_ohms, bottom_ohms) = (10_000.0, 15_000.0);
    let pin = Pin::new(Port::C, 0);

    // Act
    let (code, volts, adcsra) =
        read_potentiometer(pin, 0, top_ohms, bottom_ohms);

    // Assert
    assert_eq!(adcsra & ADSC, 0, "the conversion completed");
    assert_eq!(adcsra & ADIF, ADIF, "the completion flag was latched");
    let ideal = volts / 5.0 * 1024.0;
    assert!(
        (f64::from(code) - ideal).abs() <= 1.0,
        "PC0 read {code}, analytic value {ideal} at {volts} V"
    );
    assert_eq!(code, 614, "60 % of the 10-bit range");
}

#[test]
fn a_potentiometer_on_pc5_reads_through_channel_five() {
    // Arrange: 25 % wiper on PC5, ADC channel 5.
    let (top_ohms, bottom_ohms) = (30_000.0, 10_000.0);
    let pin = Pin::new(Port::C, 5);

    // Act
    let (code, volts, adcsra) =
        read_potentiometer(pin, 5, top_ohms, bottom_ohms);

    // Assert
    assert_eq!(adcsra & ADSC, 0, "the conversion completed");
    assert_eq!(adcsra & ADIF, ADIF, "the completion flag was latched");
    let ideal = volts / 5.0 * 1024.0;
    // 1.25 V is exactly code 256; the solver may land a hair under it and
    // floor to 255, which is still within the one-LSB bound.
    assert!(
        (f64::from(code) - ideal).abs() <= 1.0,
        "PC5 read {code}, analytic value {ideal} at {volts} V"
    );
}
