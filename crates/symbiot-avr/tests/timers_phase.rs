//! Phase-correct and phase-and-frequency-correct waveform modes: fixed and
//! OCR-selected TOP values, buffered OCR, TOP=0 and compare output levels.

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
const OCR1AL: usize = 0x88;
const OCR1AH: usize = 0x89;
const OCR1BL: usize = 0x8a;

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

#[test]
fn phase_frequency_correct_mode9_latches_ocr1b_at_bottom() {
    // Mode 9 (WGM13|WGM10): TOP = OCR1A = 4, buffered OCR updates at BOTTOM.
    let mut program = words("NOP\nNOP\nSTS 0x8a, r16");
    program.resize(24, 0);
    let mut cpu = Cpu::new(program);
    cpu.data[16] = 3; // new OCR1BL
    cpu.data[TCCR1A] = 0x01;
    cpu.data[TCCR1B] = 0x11; // WGM13 | CS10
    cpu.data[OCR1AL] = 4;
    cpu.data[OCR1BL] = 1;

    cpu.run_cycles(2);
    assert_eq!(cpu.data[TCNT1L], 2);
    assert_eq!(cpu.data[TIFR1] & OCFB, OCFB, "old OCR1B=1 matched at count 1");

    cpu.run_cycles(1); // STS writes OCR1BL = 3 and spans two ticks
    assert_eq!(cpu.data[OCR1BL], 3);
    assert_eq!(cpu.data[TCNT1L], 4);

    cpu.data[TIFR1] = 0;
    cpu.run_cycles(1); // count 4, TOP: compare still uses old OCR1B=1
    assert_eq!(cpu.data[TIFR1], OCFA, "no OCFB at TOP; OCR1B not latched yet");
    assert_eq!(cpu.data[TCNT1L], 3);

    cpu.run_cycles(3); // counts 3, 2, 1 heading down
    assert_eq!(cpu.data[TCNT1L], 0);
    assert_eq!(cpu.data[TIFR1], OCFA | OCFB, "old OCR1B=1 matched on the way down");

    cpu.data[TIFR1] = 0;
    cpu.run_cycles(1); // count 0, BOTTOM: TOV and the buffered OCR1B latch
    assert_eq!(cpu.data[TCNT1L], 1);
    assert_eq!(cpu.data[TIFR1], TOV);

    cpu.run_cycles(1); // count 1: new OCR1B=3 must not match here
    assert_eq!(cpu.data[TCNT1L], 2);
    assert_eq!(cpu.data[TIFR1], TOV, "buffer took effect at BOTTOM");

    cpu.run_cycles(1); // count 2
    cpu.run_cycles(1); // count 3: new OCR1B=3 matches
    assert_eq!(cpu.data[TCNT1L], 4);
    assert_eq!(cpu.data[TIFR1], TOV | OCFB);
}

#[test]
fn phase_correct_mode1_fixed_top_0x00ff_turns_without_tov_at_top() {
    let mut cpu = nops(300);
    cpu.data[TCCR1A] = 0x01; // WGM10: mode 1, TOP = 0x00ff
    cpu.data[TCCR1B] = 0x01; // CS10
    cpu.data[TCNT1L] = 0xfe;

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0xff);
    assert_eq!(cpu.data[TIFR1] & TOV, 0);

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0xfe, "TOP reverses the direction");
    assert_eq!(cpu.data[TIFR1] & TOV, 0, "no TOV at TOP");

    cpu.run_cycles(254); // counts 0xfe down to 0
    assert_eq!(cpu.data[TCNT1L], 0);
    assert_eq!(cpu.data[TIFR1] & TOV, 0, "no TOV on reaching BOTTOM");

    cpu.run_cycles(1); // BOTTOM boundary
    assert_eq!(cpu.data[TCNT1L], 1);
    assert_ne!(cpu.data[TIFR1] & TOV, 0, "TOV fires at BOTTOM");
}

#[test]
fn phase_correct_mode2_uses_fixed_top_0x01ff() {
    let mut cpu = nops(600);
    cpu.data[TCCR1A] = 0x02; // WGM11: mode 2, TOP = 0x01ff
    cpu.data[TCCR1B] = 0x01; // CS10
    cpu.data[TCNT1L] = 0xfe;
    cpu.data[TCNT1H] = 0x01;

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0xff);
    assert_eq!(cpu.data[TCNT1H], 0x01);

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0xfe, "turns at 0x01ff");
    assert_eq!(cpu.data[TIFR1] & TOV, 0);

    cpu.run_cycles(510); // counts 0x01fe down to 0
    assert_eq!(cpu.data[TCNT1L], 0);
    assert_eq!(cpu.data[TCNT1H], 0);
    assert_eq!(cpu.data[TIFR1] & TOV, 0);

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 1);
    assert_ne!(cpu.data[TIFR1] & TOV, 0);
}

#[test]
fn phase_correct_mode3_uses_fixed_top_0x03ff() {
    let mut cpu = nops(1100);
    cpu.data[TCCR1A] = 0x03; // WGM11 | WGM10: mode 3, TOP = 0x03ff
    cpu.data[TCCR1B] = 0x01; // CS10
    cpu.data[TCNT1L] = 0xfe;
    cpu.data[TCNT1H] = 0x03;

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0xff);
    assert_eq!(cpu.data[TCNT1H], 0x03);

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 0xfe, "turns at 0x03ff");
    assert_eq!(cpu.data[TIFR1] & TOV, 0);

    cpu.run_cycles(1022); // counts 0x03fe down to 0
    assert_eq!(cpu.data[TCNT1L], 0);
    assert_eq!(cpu.data[TCNT1H], 0);
    assert_eq!(cpu.data[TIFR1] & TOV, 0);

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT1L], 1);
    assert_ne!(cpu.data[TIFR1] & TOV, 0);
}

#[test]
fn phase_correct_mode5_applies_buffered_ocr_after_the_compare_at_top() {
    // Mode 5: TOP = OCR0A = 4. OCR0B starts at 1 and is rewritten to 4 (equal
    // to TOP) while the timer is counting up.
    let mut program = words("NOP\nNOP\nSTS 0x48, r16");
    program.resize(24, 0);
    let mut cpu = Cpu::new(program);
    cpu.data[16] = 4;
    cpu.data[TCCR0A] = 0x01; // WGM00
    cpu.data[TCCR0B] = 0x09; // WGM02 | CS00
    cpu.data[OCR0A] = 4;
    cpu.data[OCR0B] = 1;

    cpu.run_cycles(2);
    assert_eq!(cpu.data[TCNT0], 2);
    assert_eq!(cpu.data[TIFR0] & OCFB, OCFB);

    cpu.run_cycles(1); // STS writes OCR0B = 4, then ticks 2 -> 3 -> 4
    assert_eq!(cpu.data[OCR0B], 4);
    assert_eq!(cpu.data[TCNT0], 4);

    cpu.data[TIFR0] = 0;
    cpu.run_cycles(1); // count 4, TOP: compare still uses old OCR0B=1
    assert_eq!(cpu.data[TCNT0], 3);
    assert_eq!(cpu.data[TIFR0], OCFA, "OCFB must not fire from the buffered value");

    cpu.run_cycles(3); // down through 2 and 1 to 0 (new OCR0B=4 never matches)
    assert_eq!(cpu.data[TCNT0], 0);
    assert_eq!(cpu.data[TIFR0], OCFA);

    cpu.run_cycles(1); // BOTTOM raises TOV
    assert_eq!(cpu.data[TCNT0], 1);
    assert_eq!(cpu.data[TIFR0], OCFA | TOV);

    cpu.run_cycles(3); // up through 2, 3 to 4
    assert_eq!(cpu.data[TCNT0], 4);
    assert_eq!(cpu.data[TIFR0] & OCFB, 0, "OCR0B=4 matches only at TOP");

    cpu.run_cycles(1); // count 4: new OCR0B=4 matches
    assert_eq!(cpu.data[TCNT0], 3);
    assert_eq!(cpu.data[TIFR0], OCFA | TOV | OCFB);
}

#[test]
fn phase_correct_top_zero_holds_counter_without_flags() {
    let mut cpu = nops(8);
    cpu.data[TCCR0A] = 0x01; // WGM00
    cpu.data[TCCR0B] = 0x09; // WGM02 | CS00: mode 5, TOP = OCR0A = 0
    cpu.data[OCR0B] = 0; // matches count 0 if compare were not skipped

    for tick in 0..4 {
        cpu.run_cycles(1);
        assert_eq!(cpu.data[TCNT0], 0, "tick {tick}: counter holds at TOP=0");
        assert_eq!(cpu.data[TIFR0], 0, "tick {tick}: no flags at TOP=0");
    }
}

#[test]
fn phase_correct_top_zero_still_latches_buffered_ocr() {
    // While TOP = 0 every tick is a TOP boundary and latches OCR.
    let mut program = words("NOP\nNOP\nSTS 0x48, r16\nSTS 0x47, r17");
    program.resize(24, 0);
    let mut cpu = Cpu::new(program);
    cpu.data[16] = 2; // OCR0B = 2
    cpu.data[17] = 2; // new TOP = 2
    cpu.data[TCCR0A] = 0x01;
    cpu.data[TCCR0B] = 0x09; // mode 5
    cpu.data[OCR0A] = 0;
    cpu.data[OCR0B] = 1;

    cpu.run_cycles(2);
    assert_eq!(cpu.data[TCNT0], 0);

    cpu.run_cycles(1); // STS OCR0B = 2, latched during the two ticks
    assert_eq!(cpu.data[TCNT0], 0);
    assert_eq!(cpu.data[TIFR0], 0);

    cpu.run_cycles(1); // STS OCR0A = 2: tick 1 latches TOP=2, tick 2 counts
    assert_eq!(cpu.data[TCNT0], 1, "old TOP=0 holds for one more tick");
    assert_eq!(cpu.data[TIFR0], 0);

    cpu.run_cycles(1); // count 1 -> 2, neither channel at 2 yet
    assert_eq!(cpu.data[TCNT0], 2);
    assert_eq!(cpu.data[TIFR0], 0);

    cpu.run_cycles(1); // count 2: both OCR0A and OCR0B are 2
    assert_eq!(cpu.data[TCNT0], 1, "TOP turns the counter");
    assert_eq!(cpu.data[TIFR0], OCFA | OCFB);

    cpu.run_cycles(2); // 1 -> 0 -> 1 at BOTTOM
    assert_eq!(cpu.data[TCNT0], 1);
    assert_eq!(cpu.data[TIFR0], OCFA | OCFB | TOV);
}

#[test]
fn timer1_mode7_masks_ocr_to_top_0x03ff() {
    let program = words("STS 0x88, r16\nSTS 0x89, r17");
    let mut cpu = Cpu::new(program);
    cpu.data[16] = 0xff;
    cpu.data[17] = 0xff;
    cpu.data[TCCR1A] = 0x03; // WGM11 | WGM10
    cpu.data[TCCR1B] = 0x08; // WGM12: mode 7, fixed TOP = 0x03ff, stopped

    cpu.run_cycles(4);
    assert_eq!(cpu.data[OCR1AL], 0xff);
    assert_eq!(cpu.data[OCR1AH], 0x03, "OCR1A keeps only the ten TOP bits");
}

#[test]
fn phase_correct_non_inverting_outputs_hold_low_at_zero_and_high_at_top() {
    // OC0A (PD6) uses OCR0A=4 which is TOP; OC0B (PD5) uses OCR0B=0.
    let program = words(
        "\
        LDI r16, 0x60
        OUT 0x0a, r16   ; DDRD: PD6 and PD5 outputs
        LDI r16, 4
        OUT 0x27, r16   ; OCR0A = 4 (TOP)
        LDI r16, 0
        OUT 0x28, r16   ; OCR0B = 0
        LDI r16, 0xa1   ; COM0A1 | COM0B1 | WGM00
        OUT 0x24, r16
        LDI r16, 0x09   ; WGM02 | CS00
        OUT 0x25, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);

    let ran = cpu.run_cycles(200);
    let oc0a: Vec<PinState> = edges_on(&ran.events, Pin::new(Port::D, 6))
        .into_iter()
        .map(|edge| edge.1)
        .collect();
    let oc0b: Vec<PinState> = edges_on(&ran.events, Pin::new(Port::D, 5))
        .into_iter()
        .map(|edge| edge.1)
        .collect();

    assert_eq!(oc0a, vec![PinState::Low, PinState::High], "OC0A stays high at OCR=TOP");
    assert_eq!(oc0b, vec![PinState::Low], "OC0B stays low at OCR=0");
    assert_eq!(cpu.pin_state(Pin::new(Port::D, 6)), PinState::High);
    assert_eq!(cpu.pin_state(Pin::new(Port::D, 5)), PinState::Low);
}

#[test]
fn phase_correct_inverting_outputs_hold_high_at_zero_and_low_at_top() {
    let program = words(
        "\
        LDI r16, 0x60
        OUT 0x0a, r16   ; DDRD: PD6 and PD5 outputs
        LDI r16, 4
        OUT 0x27, r16   ; OCR0A = 4 (TOP)
        LDI r16, 0
        OUT 0x28, r16   ; OCR0B = 0
        LDI r16, 0xf1   ; COM0A1 | COM0A0 | COM0B1 | COM0B0 | WGM00
        OUT 0x24, r16
        LDI r16, 0x09   ; WGM02 | CS00
        OUT 0x25, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);

    let ran = cpu.run_cycles(200);
    let oc0a: Vec<PinState> = edges_on(&ran.events, Pin::new(Port::D, 6))
        .into_iter()
        .map(|edge| edge.1)
        .collect();
    let oc0b: Vec<PinState> = edges_on(&ran.events, Pin::new(Port::D, 5))
        .into_iter()
        .map(|edge| edge.1)
        .collect();

    assert_eq!(oc0a, vec![PinState::Low], "inverted OC0A stays low at OCR=TOP");
    assert_eq!(oc0b, vec![PinState::Low, PinState::High], "inverted OC0B stays high at OCR=0");
    assert_eq!(cpu.pin_state(Pin::new(Port::D, 6)), PinState::Low);
    assert_eq!(cpu.pin_state(Pin::new(Port::D, 5)), PinState::High);
}

#[test]
fn phase_correct_mode1_does_not_connect_toggle_compare_on_channel_a() {
    // Mode 1 has no toggle-on-compare option; COM0A=1 is reserved.
    let program = words(
        "\
        LDI r16, 0x40
        OUT 0x0a, r16   ; DDRD bit 6
        LDI r16, 2
        OUT 0x27, r16   ; OCR0A = 2
        LDI r16, 0x41   ; COM0A = 1 | WGM00
        OUT 0x24, r16
        LDI r16, 0x01   ; CS00: mode 1, TOP = 0xff
        OUT 0x25, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);

    let ran = cpu.run_cycles(600);
    let oc0a = edges_on(&ran.events, Pin::new(Port::D, 6));

    assert!(
        oc0a.iter().all(|edge| edge.1 == PinState::Low),
        "reserved COM0A=1 leaves PD6 to the port"
    );
    assert_eq!(cpu.pin_state(Pin::new(Port::D, 6)), PinState::Low);
}
