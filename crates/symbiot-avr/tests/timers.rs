//! Baseline timer waveform tests: CTC reset and overflow, and phase-correct
//! counting and output for mode 5.

use symbiot_avr::{assemble, Cpu, Pin, PinEvent, PinState, Port};

// Data-space addresses (datasheet I/O address + 0x20).
const TIFR0: usize = 0x35;
const TCCR0A: usize = 0x44;
const TCCR0B: usize = 0x45;
const TCNT0: usize = 0x46;
const OCR0A: usize = 0x47;

const TOV: u8 = 0x01;
const OCFA: u8 = 0x02;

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
fn ctc_resets_on_top_without_overflow_below_max() {
    let mut cpu = nops(8);
    cpu.data[TCCR0A] = 0x02; // WGM01: CTC
    cpu.data[TCCR0B] = 0x01; // no prescaler
    cpu.data[OCR0A] = 2;
    cpu.data[TCNT0] = 1;

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT0], 2, "one tick reaches TOP");
    assert_eq!(cpu.data[TIFR0] & OCFA, 0, "no compare before TOP");

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT0], 0, "TOP resets the counter");
    assert_eq!(cpu.data[TIFR0] & OCFA, OCFA);
    assert_eq!(cpu.data[TIFR0] & TOV, 0, "TOP < MAX raises no TOV");
}

#[test]
fn ctc_raises_tov_only_when_top_is_max() {
    let mut cpu = nops(8);
    cpu.data[TCCR0A] = 0x02; // CTC
    cpu.data[TCCR0B] = 0x01;
    cpu.data[OCR0A] = 0xff;
    cpu.data[TCNT0] = 0xfe;

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT0], 0xff);
    assert_eq!(cpu.data[TIFR0] & TOV, 0);

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT0], 0);
    assert_eq!(cpu.data[TIFR0] & TOV, TOV);
    assert_eq!(cpu.data[TIFR0] & OCFA, OCFA);
}

#[test]
fn phase_correct_mode5_counts_up_to_ocr0a_and_down_to_bottom() {
    let mut cpu = nops(12);
    cpu.data[TCCR0A] = 0x01; // WGM00: phase correct, TOP = OCR0A
    cpu.data[TCCR0B] = 0x09; // WGM02 | CS00
    cpu.data[OCR0A] = 3;
    cpu.data[TCNT0] = 2;

    let mut counts = Vec::new();
    let overflow_expected = [false, false, false, false, true];
    for (tick, expect_overflow) in overflow_expected.iter().enumerate() {
        cpu.run_cycles(1);
        counts.push(cpu.data[TCNT0]);
        assert_eq!(
            cpu.data[TIFR0] & TOV != 0,
            *expect_overflow,
            "tick {tick}"
        );
    }
    assert_eq!(counts, vec![3, 2, 1, 0, 1]);
    assert_eq!(cpu.data[TIFR0] & OCFA, OCFA, "OCR0A matched on the way up");
}

#[test]
fn phase_correct_mode5_output_clears_up_and_sets_down() {
    // OC0B on PD5: TOP = OCR0A = 4, OCR0B = 2, non-inverting.
    let program = words(
        "\
        LDI r16, 0x20
        OUT 0x0a, r16   ; DDRD bit 5
        LDI r16, 4
        OUT 0x27, r16   ; OCR0A = 4 (TOP)
        LDI r16, 2
        OUT 0x28, r16   ; OCR0B = 2
        LDI r16, 0x21   ; COM0B1 | WGM00
        OUT 0x24, r16
        LDI r16, 0x09   ; WGM02 | CS00
        OUT 0x25, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    let ran = cpu.run_cycles(80);
    let edges = edges_on(&ran.events, Pin::new(Port::D, 5));

    let gaps: Vec<u64> = edges
        .windows(2)
        .skip(2)
        .map(|pair| pair[1].0 - pair[0].0)
        .take(6)
        .collect();
    assert_eq!(gaps, vec![4, 4, 4, 4, 4, 4]);
    let states: Vec<PinState> = edges.iter().skip(2).take(6).map(|edge| edge.1).collect();
    assert_eq!(
        states,
        vec![
            PinState::Low,
            PinState::High,
            PinState::Low,
            PinState::High,
            PinState::Low,
            PinState::High
        ]
    );
}
