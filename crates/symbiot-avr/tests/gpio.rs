//! GPIO register semantics: DDR/PORT drive the pin, writing PIN toggles PORT,
//! and external input shows up in PIN only while the pin is an input.

use symbiot_avr::{Cpu, Pin, PinEvent, PinState, Port};

fn pin(port: Port, bit: u8) -> Pin {
    Pin::new(port, bit)
}

fn event(port: Port, bit: u8, state: PinState, at: u64) -> PinEvent {
    PinEvent {
        pin: Pin::new(port, bit),
        state,
        at,
    }
}

#[test]
fn ddr_port_and_pin_toggle() {
    // LDI r16,0x05; OUT DDRB,r16; OUT PORTB,r16; OUT PINB,r16 twice;
    // CBI PORTB,0; SBI PORTB,0; CBI DDRB,0.
    let program = vec![0xE005, 0xB904, 0xB905, 0xB903, 0xB903, 0x9828, 0x9A28, 0x9820];
    let mut cpu = Cpu::new(program);

    let ldi = cpu.run_cycles(1);
    assert_eq!(ldi.cycles, 1);
    assert!(ldi.events.is_empty());

    let ddr = cpu.run_cycles(1);
    assert_eq!(
        ddr.events,
        vec![
            event(Port::B, 0, PinState::Low, 2),
            event(Port::B, 2, PinState::Low, 2),
        ]
    );
    assert_eq!(cpu.data[0x24], 0x05, "DDRB");
    assert_eq!(cpu.data[0x23], 0x00, "PINB reads 0 while outputs are low");

    let port = cpu.run_cycles(1);
    assert_eq!(
        port.events,
        vec![
            event(Port::B, 0, PinState::High, 3),
            event(Port::B, 2, PinState::High, 3),
        ]
    );
    assert_eq!(cpu.data[0x25], 0x05, "PORTB");
    assert_eq!(cpu.data[0x23], 0x05, "PINB follows the driven outputs");

    let toggle_off = cpu.run_cycles(1);
    assert_eq!(
        toggle_off.events,
        vec![
            event(Port::B, 0, PinState::Low, 4),
            event(Port::B, 2, PinState::Low, 4),
        ]
    );
    assert_eq!(cpu.data[0x25], 0x00, "writing PIN toggled PORT");
    assert_eq!(cpu.data[0x23], 0x00);

    let toggle_on = cpu.run_cycles(1);
    assert_eq!(
        toggle_on.events,
        vec![
            event(Port::B, 0, PinState::High, 5),
            event(Port::B, 2, PinState::High, 5),
        ]
    );
    assert_eq!(cpu.data[0x25], 0x05);

    let cbi = cpu.run_cycles(1);
    assert_eq!(cbi.events, vec![event(Port::B, 0, PinState::Low, 6)]);
    assert_eq!(cpu.data[0x25], 0x04);

    let sbi = cpu.run_cycles(1);
    assert_eq!(sbi.cycles, 2, "SBI is 2 cycles while CBI is 1 in the reference");
    assert_eq!(sbi.events, vec![event(Port::B, 0, PinState::High, 8)]);
    assert_eq!(cpu.data[0x25], 0x05);

    let input_pull_up = cpu.run_cycles(1);
    assert_eq!(
        input_pull_up.events,
        vec![event(Port::B, 0, PinState::InputPullUp, 9)]
    );
    assert_eq!(cpu.data[0x24], 0x04, "DDRB bit 0 cleared");
    assert_eq!(cpu.data[0x23], 0x04, "PINB bit 0 reads the external input");
    assert_eq!(cpu.pin_state(pin(Port::B, 0)), PinState::InputPullUp);
    assert_eq!(cpu.pin_state(pin(Port::B, 2)), PinState::High);
    assert_eq!(cpu.pin_state(pin(Port::C, 0)), PinState::Input);
}

#[test]
fn port_c_and_d_addresses() {
    // LDI r16,0x80; OUT DDRC; OUT DDRD; OUT PORTC; OUT PORTD.
    let program = vec![0xE800, 0xB907, 0xB90A, 0xB908, 0xB90B];
    let mut cpu = Cpu::new(program);
    cpu.run_cycles(1);

    let rest = cpu.run_cycles(4);
    assert_eq!(rest.cycles, 4);
    assert_eq!(
        rest.events,
        vec![
            event(Port::C, 7, PinState::Low, 2),
            event(Port::D, 7, PinState::Low, 3),
            event(Port::C, 7, PinState::High, 4),
            event(Port::D, 7, PinState::High, 5),
        ]
    );
    assert_eq!(cpu.data[0x27], 0x80, "DDRC");
    assert_eq!(cpu.data[0x2a], 0x80, "DDRD");
    assert_eq!(cpu.pin_state(pin(Port::C, 7)), PinState::High);
    assert_eq!(cpu.pin_state(pin(Port::D, 7)), PinState::High);
    assert_eq!(cpu.pin_state(pin(Port::B, 7)), PinState::Input);
}

#[test]
fn external_input_reads_through_pin_for_input_pull_up_and_reset() {
    // LDI r16,0x01; OUT PORTB,r16 -> PB0 is an input with pull-up.
    let program = vec![0xE001, 0xB905, 0x0000];
    let mut cpu = Cpu::new(program);
    cpu.run_cycles(1);
    let enable = cpu.run_cycles(1);
    assert_eq!(
        enable.events,
        vec![event(Port::B, 0, PinState::InputPullUp, 2)]
    );
    assert_eq!(cpu.data[0x23], 0x00, "no external drive yet");

    cpu.set_pin(pin(Port::B, 0), true);
    assert_eq!(cpu.data[0x23], 0x01, "external high appears in PINB");
    assert_eq!(cpu.pin_state(pin(Port::B, 0)), PinState::InputPullUp);
    let nop = cpu.run_cycles(1);
    assert!(nop.events.is_empty(), "an input level is not a pin-state change");

    cpu.set_pin(pin(Port::B, 0), false);
    assert_eq!(cpu.data[0x23], 0x00);
    cpu.set_pin(pin(Port::B, 0), true);

    // A reset keeps SRAM (including PORTB), the cycle counter and external
    // input levels; it resets PC and SP and drops queued events.
    let cycles_before = cpu.cycles;
    cpu.reset();
    assert_eq!(cpu.pc, 0);
    assert_eq!(cpu.cycles, cycles_before);
    assert_eq!(cpu.data[0x25], 0x01, "PORTB survives reset");
    assert_eq!(cpu.data[0x23], 0x01, "external input survives reset");
    assert_eq!(cpu.data[93], 0xFF);
    assert_eq!(cpu.data[94], 0x08);
    assert_eq!(cpu.pin_state(pin(Port::B, 0)), PinState::InputPullUp);
    let after_reset = cpu.run_cycles(1);
    assert!(after_reset.events.is_empty());
}

#[test]
fn event_is_stamped_when_the_instruction_finishes() {
    // LDI r16,0x20; STS 0x25,r16 (data address PORTB, 2 cycles).
    let mut cpu = Cpu::new(vec![0xE200, 0x9300, 0x0025]);
    let ldi = cpu.run_cycles(1);
    assert_eq!(ldi.cycles, 1);

    let sts = cpu.run_cycles(2);
    assert_eq!(sts.cycles, 2);
    assert_eq!(
        sts.events,
        vec![PinEvent {
            pin: Pin::new(Port::B, 5),
            state: PinState::InputPullUp,
            at: 3,
        }]
    );
    assert_eq!(cpu.data[0x25], 0x20);
    assert_eq!(cpu.pc, 3);
}

#[test]
fn output_pin_ignores_external_input() {
    // LDI r16,0x01; OUT DDRB,r16; OUT PORTB,r16; NOP.
    let program = vec![0xE001, 0xB904, 0xB905, 0x0000];
    let mut cpu = Cpu::new(program);
    cpu.run_cycles(1);
    cpu.run_cycles(1);
    cpu.run_cycles(1);
    assert_eq!(cpu.pin_state(pin(Port::B, 0)), PinState::High);
    assert_eq!(cpu.data[0x23], 0x01);

    cpu.set_pin(pin(Port::B, 0), false);
    assert_eq!(cpu.pin_state(pin(Port::B, 0)), PinState::High);
    assert_eq!(cpu.data[0x23], 0x01, "output drive wins over set_pin");
    let nop = cpu.run_cycles(1);
    assert!(nop.events.is_empty());
}
