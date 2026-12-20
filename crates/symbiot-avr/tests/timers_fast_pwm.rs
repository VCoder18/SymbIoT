//! Fast PWM modes: OCR-selected and fixed TOP values, bottom-latched OCR,
//! output levels at the edges of the range, toggle-on-compare and reserved
//! waveform rows.

use symbiot_avr::{assemble, Cpu, Pin, PinEvent, PinState, Port};

// Data-space addresses (datasheet I/O address + 0x20).
const TIFR0: usize = 0x35;
const TIFR1: usize = 0x36;
const TCCR0A: usize = 0x44;
const TCCR0B: usize = 0x45;
const TCNT0: usize = 0x46;
const OCR0A: usize = 0x47;
const OCR0B: usize = 0x48;
const TCCR1A: usize = 0x80;
const TCCR1B: usize = 0x81;
const TCNT1L: usize = 0x84;
const TCNT1H: usize = 0x85;
const ICR1L: usize = 0x86;
const ICR1H: usize = 0x87;
const OCR1AL: usize = 0x88;
const OCR1AH: usize = 0x89;
const DDRD: usize = 0x2a;

const TOV: u8 = 0x01;
const OCFA: u8 = 0x02;
const OCFB: u8 = 0x04;

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

fn nops(count: usize) -> Cpu {
    Cpu::new(vec![0u16; count])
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
fn fast_pwm_mode7_latches_ocr0b_at_bottom() {
    // Mode 7: TOP = OCR0A = 4. OCR0B starts at 1, becomes 3 before the wrap.
    let mut program = words("NOP\nNOP\nOUT 0x28, r16");
    program.resize(24, 0);
    let mut cpu = Cpu::new(program);
    cpu.data[16] = 3;
    cpu.data[TCCR0A] = 0x03; // WGM01 | WGM00
    cpu.data[TCCR0B] = 0x09; // WGM02 | CS00
    cpu.data[OCR0A] = 4;
    cpu.data[OCR0B] = 1;

    cpu.run_cycles(2);
    assert_eq!(cpu.data[TCNT0], 2);
    assert_eq!(cpu.data[TIFR0] & OCFB, OCFB, "old OCR0B=1 matched at count 1");

    cpu.data[TIFR0] = 0;
    cpu.run_cycles(1); // OUT writes OCR0B = 3, then tick count 2 -> 3
    assert_eq!(cpu.data[OCR0B], 3);
    assert_eq!(cpu.data[TCNT0], 3);
    assert_eq!(cpu.data[TIFR0], 0, "new OCR0B not active yet");

    cpu.run_cycles(1); // count 3 -> 4 still compares against OCR0B=1
    assert_eq!(cpu.data[TCNT0], 4);
    assert_eq!(cpu.data[TIFR0], 0);

    cpu.run_cycles(1); // count 4, TOP: wrap, TOV and the bottom latch
    assert_eq!(cpu.data[TCNT0], 0);
    assert_eq!(cpu.data[TIFR0], OCFA | TOV);

    cpu.run_cycles(2); // counts 0, 1: new OCR0B=3 must not match at 1
    assert_eq!(cpu.data[TCNT0], 2);
    assert_eq!(cpu.data[TIFR0], OCFA | TOV);

    cpu.run_cycles(1); // count 2 -> 3
    cpu.run_cycles(1); // count 3 matches the latched OCR0B=3
    assert_eq!(cpu.data[TCNT0], 4);
    assert_eq!(cpu.data[TIFR0], OCFA | TOV | OCFB);
}

#[test]
fn fast_pwm_mode7_toggle_compare_runs_channel_a_and_ignores_channel_b() {
    // Mode 7 with COM0A=1 (toggle allowed) and COM0B=1 (reserved).
    let mut cpu = nops(15);
    cpu.data[DDRD] = 0x60; // PD6=OC0A, PD5=OC0B outputs low
    cpu.data[TCCR0A] = 0x53; // COM0A=1 | COM0B=1 | WGM01 | WGM00
    cpu.data[TCCR0B] = 0x09; // WGM02 | CS00
    cpu.data[OCR0A] = 2; // TOP
    cpu.data[OCR0B] = 1;

    let ran = cpu.run_cycles(15);

    assert_eq!(
        edges_on(&ran.events, Pin::new(Port::D, 6)),
        vec![
            (1, PinState::Low),
            (3, PinState::High),
            (6, PinState::Low),
            (9, PinState::High),
            (12, PinState::Low),
            (15, PinState::High),
        ],
        "OC0A toggles at every count-2 compare match"
    );
    assert_eq!(
        edges_on(&ran.events, Pin::new(Port::D, 5)),
        vec![(1, PinState::Low)],
        "reserved COM0B=1 never connects OC0B"
    );
}

#[test]
fn fast_pwm_ocr_zero_produces_a_single_tick_spike() {
    // OC0B non-inverting, OCR0B=0, TOP=OCR0A=4: high only for count 0.
    let mut cpu = nops(16);
    cpu.data[DDRD] = 0x20;
    cpu.data[TCCR0A] = 0x23; // COM0B1 | WGM01 | WGM00
    cpu.data[TCCR0B] = 0x09; // WGM02 | CS00
    cpu.data[OCR0A] = 4;
    cpu.data[OCR0B] = 0;

    cpu.run_cycles(1); // initial connect: one-tick startup transient
    let ran = cpu.run_cycles(14);

    assert_eq!(
        edges_on(&ran.events, Pin::new(Port::D, 5)),
        vec![
            (5, PinState::High),
            (6, PinState::Low),
            (10, PinState::High),
            (11, PinState::Low),
            (15, PinState::High),
        ],
        "OCR=0 is high for one of every five ticks"
    );
}

#[test]
fn fast_pwm_ocr_at_top_holds_constant_levels() {
    // Mode 7, TOP=OCR0A=4: OC0A non-inverting with OCR0A=TOP stays high;
    // OC0B inverting with OCR0B=TOP stays low.
    let mut cpu = nops(20);
    cpu.data[DDRD] = 0x60;
    cpu.data[TCCR0A] = 0xb3; // COM0A=2 | COM0B=3 | WGM01 | WGM00
    cpu.data[TCCR0B] = 0x09; // WGM02 | CS00
    cpu.data[OCR0A] = 4;
    cpu.data[OCR0B] = 4;

    let ran = cpu.run_cycles(20);

    assert_eq!(states_on(&ran.events, Pin::new(Port::D, 6)), vec![PinState::High]);
    assert_eq!(states_on(&ran.events, Pin::new(Port::D, 5)), vec![PinState::Low]);
    assert_eq!(cpu.pin_state(Pin::new(Port::D, 6)), PinState::High);
    assert_eq!(cpu.pin_state(Pin::new(Port::D, 5)), PinState::Low);
}

#[test]
fn fast_pwm_mode5_wraps_at_0x00ff() {
    let mut cpu = nops(4);
    cpu.data[TCCR1A] = 0x01; // WGM10
    cpu.data[TCCR1B] = 0x09; // WGM12 | CS10: mode 5, TOP = 0x00ff
    cpu.data[TCNT1L] = 0xfe;

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0xff);
    assert_eq!(cpu.data[TIFR1] & TOV, 0);

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0);
    assert_ne!(cpu.data[TIFR1] & TOV, 0, "TOV at TOP");
}

#[test]
fn fast_pwm_mode6_wraps_at_0x01ff() {
    let mut cpu = nops(4);
    cpu.data[TCCR1A] = 0x02; // WGM11
    cpu.data[TCCR1B] = 0x09; // WGM12 | CS10: mode 6, TOP = 0x01ff
    cpu.data[TCNT1L] = 0xfe;
    cpu.data[TCNT1H] = 0x01;

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0xff);
    assert_eq!(cpu.data[TCNT1H], 0x01);
    assert_eq!(cpu.data[TIFR1] & TOV, 0);

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0);
    assert_eq!(cpu.data[TCNT1H], 0);
    assert_ne!(cpu.data[TIFR1] & TOV, 0, "TOV at TOP");
}

#[test]
fn fast_pwm_mode7_wraps_at_0x03ff() {
    let mut cpu = nops(4);
    cpu.data[TCCR1A] = 0x03; // WGM11 | WGM10
    cpu.data[TCCR1B] = 0x09; // WGM12 | CS10: mode 7, TOP = 0x03ff
    cpu.data[TCNT1L] = 0xfe;
    cpu.data[TCNT1H] = 0x03;

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0xff);
    assert_eq!(cpu.data[TCNT1H], 0x03);
    assert_eq!(cpu.data[TIFR1] & TOV, 0);

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0);
    assert_eq!(cpu.data[TCNT1H], 0);
    assert_ne!(cpu.data[TIFR1] & TOV, 0, "TOV at TOP");
}

#[test]
fn fast_pwm_mode5_masks_ocr1a_to_its_byte() {
    let program = words("STS 0x88, r16\nSTS 0x89, r17");
    let mut cpu = Cpu::new(program);
    cpu.data[16] = 0xff;
    cpu.data[17] = 0xff;
    cpu.data[TCCR1A] = 0x01; // WGM10
    cpu.data[TCCR1B] = 0x08; // WGM12: mode 5, TOP = 0x00ff, stopped

    cpu.run_cycles(4);
    assert_eq!(cpu.data[OCR1AL], 0xff);
    assert_eq!(cpu.data[OCR1AH], 0x00, "OCR1A keeps only the eight TOP bits");
}

#[test]
fn fast_pwm_mode14_uses_icr1_as_top() {
    let mut cpu = nops(8);
    cpu.data[TCCR1A] = 0x02; // WGM11
    cpu.data[TCCR1B] = 0x19; // WGM13 | WGM12 | CS10: mode 14
    cpu.data[ICR1L] = 3;
    cpu.data[ICR1H] = 0;

    cpu.run_cycles(3);
    assert_eq!(cpu.data[TCNT1L], 3);
    assert_eq!(cpu.data[TIFR1] & TOV, 0);

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0, "wraps at ICR1");
    assert_ne!(cpu.data[TIFR1] & TOV, 0);
}

#[test]
fn fast_pwm_mode15_uses_ocr1a_as_top() {
    let mut cpu = nops(8);
    cpu.data[TCCR1A] = 0x03; // WGM11 | WGM10
    cpu.data[TCCR1B] = 0x19; // WGM13 | WGM12 | CS10: mode 15
    cpu.data[OCR1AL] = 2;

    cpu.run_cycles(2);
    assert_eq!(cpu.data[TCNT1L], 2);
    assert_eq!(cpu.data[TIFR1] & TOV, 0);

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0, "wraps at OCR1A");
    // OCR1B is still 0 and matched at count 0 on the first tick.
    assert_eq!(cpu.data[TIFR1], OCFA | OCFB | TOV);
}

#[test]
fn reserved_mode4_counts_like_normal_without_pin_override() {
    let program = words("LDI r16, 0x40\nOUT 0x0a, r16"); // DDRD bit 6 low
    let mut cpu = Cpu::new(program);
    cpu.data[TCCR0A] = 0x80; // COM0A=2, WGM bits 0
    cpu.data[TCCR0B] = 0x09; // WGM02 | CS00: mode 4, reserved
    cpu.data[OCR0A] = 0xfe;
    cpu.data[TCNT0] = 0xfe;

    cpu.run_cycles(1); // LDI cycle: tick 0xfe -> 0xff, compare flag
    assert_eq!(cpu.data[TCNT0], 0xff);
    assert_eq!(cpu.data[TIFR0], OCFA);

    let ran = cpu.run_cycles(11); // OUT DDR + NOPs: wraps at 0xff
    assert_ne!(cpu.data[TCNT0], 0xfe);
    assert_eq!(cpu.data[TIFR0] & TOV, TOV, "counts over the full range");
    assert_eq!(
        states_on(&ran.events, Pin::new(Port::D, 6)),
        vec![PinState::Low],
        "compare output stays disconnected"
    );
}

#[test]
fn reserved_mode6_counts_like_normal_without_pin_override() {
    let program = words("LDI r16, 0x40\nOUT 0x0a, r16");
    let mut cpu = Cpu::new(program);
    cpu.data[TCCR0A] = 0x82; // COM0A=2, WGM01
    cpu.data[TCCR0B] = 0x09; // WGM02 | CS00: mode 6, reserved
    cpu.data[OCR0A] = 0xfe;
    cpu.data[TCNT0] = 0xfe;

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT0], 0xff);
    assert_eq!(cpu.data[TIFR0], OCFA);

    let ran = cpu.run_cycles(11);
    assert_ne!(cpu.data[TCNT0], 0xfe);
    assert_eq!(cpu.data[TIFR0] & TOV, TOV);
    assert_eq!(states_on(&ran.events, Pin::new(Port::D, 6)), vec![PinState::Low]);
}

#[test]
fn reserved_mode13_counts_like_normal_without_pin_override() {
    let program = words("LDI r16, 0x02\nOUT 0x04, r16"); // DDRB bit 1 low
    let mut cpu = Cpu::new(program);
    cpu.data[TCCR1A] = 0x81; // COM1A1, WGM10
    cpu.data[TCCR1B] = 0x19; // WGM13 | WGM12 | CS10: mode 13, reserved
    cpu.data[OCR1AL] = 0xfe;
    cpu.data[OCR1AH] = 0xff;
    cpu.data[TCNT1L] = 0xfe;
    cpu.data[TCNT1H] = 0xff;

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0xff);
    assert_eq!(cpu.data[TCNT1H], 0xff);
    assert_eq!(cpu.data[TIFR1], OCFA);

    let ran = cpu.run_cycles(1); // OUT DDRB: tick 0xffff wraps to 0
    assert_eq!(cpu.data[TCNT1L], 0);
    assert_eq!(cpu.data[TCNT1H], 0);
    assert_eq!(cpu.data[TIFR1] & TOV, TOV, "TOV at MAX");
    assert_eq!(states_on(&ran.events, Pin::new(Port::B, 1)), vec![PinState::Low]);

    let later = cpu.run_cycles(10);
    assert!(states_on(&later.events, Pin::new(Port::B, 1)).is_empty());
    assert_eq!(cpu.pin_state(Pin::new(Port::B, 1)), PinState::Low);
}

#[test]
fn reserved_mode6_ignores_foc_strobe() {
    let program = words(
        "\
        LDI r16, 0x40
        OUT 0x0a, r16   ; DDRD bit 6 low
        OUT 0x25, r16   ; FOC0A strobe to TCCR0B
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[TCCR0A] = 0xc2; // COM0A=3 (set), WGM01
    cpu.data[TCCR0B] = 0x08; // WGM02: mode 6, reserved, stopped

    let ran = cpu.run_cycles(3);

    assert_eq!(cpu.data[TCCR0B], 0, "FOC strobe is not stored");
    assert_eq!(states_on(&ran.events, Pin::new(Port::D, 6)), vec![PinState::Low]);
    assert_eq!(cpu.pin_state(Pin::new(Port::D, 6)), PinState::Low);
}
