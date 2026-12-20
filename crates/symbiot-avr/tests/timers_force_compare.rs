//! Forced output compare: FOC strobes in TCCR0B and TCCR1C change compare
//! outputs in non-PWM modes without raising flags and are never stored.

use symbiot_avr::{assemble, Cpu, Pin, PinEvent, PinState, Port};

// Data-space addresses (datasheet I/O address + 0x20).
const TIFR0: usize = 0x35;
const TIFR1: usize = 0x36;
const TCCR0B: usize = 0x45;
const TCCR1C: usize = 0x82;

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

fn edges_on(events: &[PinEvent], pin: Pin) -> Vec<(u64, PinState)> {
    events
        .iter()
        .filter(|event| event.pin == pin)
        .map(|event| (event.at, event.state))
        .collect()
}

fn states_on(events: &[PinEvent], pin: Pin) -> Vec<PinState> {
    edges_on(events, pin).into_iter().map(|edge| edge.1).collect()
}

#[test]
fn tccr0b_foc_toggles_and_clears_channels_without_raising_flags() {
    let program = words(
        "\
        LDI r16, 0x60
        OUT 0x0a, r16   ; DDRD bits 5 and 6 outputs
        OUT 0x0b, r16   ; PORTD bits 5 and 6 high
        LDI r16, 0x60   ; COM0A=1 toggle | COM0B=2 clear
        OUT 0x24, r16   ; TCCR0A, normal mode
        LDI r16, 0x80   ; FOC0A
        OUT 0x25, r16   ; TCCR0B
        LDI r16, 0x40   ; FOC0B
        OUT 0x25, r16   ; TCCR0B
",
    );
    let mut cpu = Cpu::new(program);

    let ran = cpu.run_cycles(9);

    assert_eq!(
        states_on(&ran.events, Pin::new(Port::D, 6)),
        vec![PinState::Low, PinState::High, PinState::Low],
        "FOC0A toggled OC0A from its port level"
    );
    assert_eq!(
        states_on(&ran.events, Pin::new(Port::D, 5)),
        vec![PinState::Low, PinState::High, PinState::Low],
        "FOC0B cleared OC0B"
    );
    assert_eq!(cpu.data[TCCR0B], 0, "FOC bits are not stored");
    assert_eq!(cpu.data[TIFR0], 0, "FOC raises no compare flag");
}

#[test]
fn tccr0b_foc_sets_channel_a_in_ctc_mode() {
    let program = words(
        "\
        LDI r16, 0x40
        OUT 0x0a, r16   ; DDRD bit 6 output low
        LDI r16, 10
        OUT 0x27, r16   ; OCR0A = 10 (TOP)
        LDI r16, 0xc2   ; COM0A=3 set | WGM01 CTC
        OUT 0x24, r16   ; TCCR0A
        LDI r16, 0x80   ; FOC0A
        OUT 0x25, r16   ; TCCR0B
",
    );
    let mut cpu = Cpu::new(program);

    let ran = cpu.run_cycles(8);

    assert_eq!(
        states_on(&ran.events, Pin::new(Port::D, 6)),
        vec![PinState::Low, PinState::High]
    );
    assert_eq!(cpu.data[TCCR0B], 0);
    assert_eq!(cpu.data[TIFR0], 0);
}

#[test]
fn tccr0b_foc_is_a_noop_when_com_is_zero() {
    let program = words(
        "\
        LDI r16, 0x40
        OUT 0x0a, r16   ; DDRD bit 6 output low
        LDI r16, 0x80   ; FOC0A with COM0A=0
        OUT 0x25, r16   ; TCCR0B
",
    );
    let mut cpu = Cpu::new(program);

    let ran = cpu.run_cycles(4);

    assert_eq!(states_on(&ran.events, Pin::new(Port::D, 6)), vec![PinState::Low]);
    assert_eq!(cpu.pin_state(Pin::new(Port::D, 6)), PinState::Low);
    assert_eq!(cpu.data[TCCR0B], 0);
    assert_eq!(cpu.data[TIFR0], 0);
}

#[test]
fn tccr1c_foc_toggles_and_sets_without_raising_flags() {
    let program = words(
        "\
        LDI r16, 0x06
        OUT 0x04, r16   ; DDRB bits 1 and 2 outputs (OC1A, OC1B)
        LDI r16, 0x02
        OUT 0x05, r16   ; PORTB bit 1 high, bit 2 low
        LDI r16, 0x70   ; COM1A=1 toggle | COM1B=3 set
        STS 0x80, r16   ; TCCR1A, normal mode
        LDI r16, 0x80   ; FOC1A
        STS 0x82, r16   ; TCCR1C
        LDI r16, 0x40   ; FOC1B
        STS 0x82, r16   ; TCCR1C
",
    );
    let mut cpu = Cpu::new(program);

    let ran = cpu.run_cycles(13);

    assert_eq!(
        states_on(&ran.events, Pin::new(Port::B, 1)),
        vec![PinState::Low, PinState::High, PinState::Low],
        "FOC1A toggled OC1A"
    );
    assert_eq!(
        states_on(&ran.events, Pin::new(Port::B, 2)),
        vec![PinState::Low, PinState::High],
        "FOC1B set OC1B"
    );
    assert_eq!(cpu.data[TCCR1C], 0, "TCCR1C is a strobe register");
    assert_eq!(cpu.data[TIFR1], 0, "FOC raises no compare flag");
}

#[test]
fn foc_is_ignored_in_fast_pwm_mode() {
    let program = words(
        "\
        LDI r16, 0x40
        OUT 0x0a, r16   ; DDRD bit 6 output low
        LDI r16, 0x83   ; COM0A=2 | WGM01 | WGM00: mode 3 fast PWM
        OUT 0x24, r16   ; OC0A connects high at count 0
        LDI r16, 0x80   ; FOC0A
        OUT 0x25, r16   ; TCCR0B
",
    );
    let mut cpu = Cpu::new(program);

    let ran = cpu.run_cycles(6);

    assert_eq!(
        states_on(&ran.events, Pin::new(Port::D, 6)),
        vec![PinState::Low, PinState::High],
        "FOC must not clear the PWM output"
    );
    assert_eq!(cpu.pin_state(Pin::new(Port::D, 6)), PinState::High);
    assert_eq!(cpu.data[TCCR0B], 0);
    assert_eq!(cpu.data[TIFR0], 0);
}
