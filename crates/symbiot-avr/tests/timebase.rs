//! Arduino-compatible Timer0 timebase: exact overflow boundaries, the vector 16
//! ISR, fractional millisecond accumulation, `micros()` and the ten-second
//! drift bound.

use std::collections::BTreeMap;

use symbiot_avr::{assemble, Cpu};

// Data-space addresses (datasheet I/O address + 0x20).
const TIFR0: usize = 0x35;
const TCCR0A: usize = 0x44;
const TCCR0B: usize = 0x45;
const TCNT0: usize = 0x46;
const SMCR: usize = 0x53;
const SREG: usize = 0x5f;
const TIMSK0: usize = 0x6e;

// Variables in SRAM.
const TIMER0_MILLIS: usize = 0x0100;
const TIMER0_OVERFLOW_COUNT: usize = 0x0104;
const TIMER0_FRACT: usize = 0x0108;
const MILLIS_SHADOW: usize = 0x0109;
const MICROS_SHADOW: usize = 0x010d;

const TOV0: u8 = 0x01;

/// CPU cycle at which the `OUT TCCR0B` instruction starts the timebase:
/// `JMP main` (3) + `LDI` (1) + `OUT TCCR0A` (1) + `LDI` (1).
const TIMER_START_CYCLE: u64 = 6;

/// Cycles between two Timer0 overflows at 16 MHz with prescaler /64.
const OVERFLOW_CYCLES: u64 = 64 * 256;

// Mirrors the core's Timer0 overflow ISR at 16 MHz: MILLIS_INC = 1,
// FRACT_INC = 3, FRACT_MAX = 125, with a 32-bit millis and overflow count and
// an 8-bit fraction in SRAM. Only the register allocation and variable
// addresses belong to this fixture.
const TIMER0_OVERFLOW_ISR: &str = r#"
timer0_overflow:
    PUSH r16
    PUSH r17
    PUSH r18
    PUSH r19
    PUSH r24
    PUSH r25
    IN r25, 0x3f
    PUSH r25

    LDS r16, 0x0100
    LDS r17, 0x0101
    LDS r18, 0x0102
    LDS r19, 0x0103
    LDS r24, 0x0108

    LDI r25, 1
    ADD r16, r25
    LDI r25, 0
    ADC r17, r25
    ADC r18, r25
    ADC r19, r25

    SUBI r24, 0xfd
    CPI r24, 125
    BRLO no_fract_carry
    SUBI r24, 125
    LDI r25, 1
    ADD r16, r25
    LDI r25, 0
    ADC r17, r25
    ADC r18, r25
    ADC r19, r25

no_fract_carry:
    STS 0x0108, r24
    STS 0x0100, r16
    STS 0x0101, r17
    STS 0x0102, r18
    STS 0x0103, r19

    LDS r16, 0x0104
    LDS r17, 0x0105
    LDS r18, 0x0106
    LDS r19, 0x0107
    LDI r25, 1
    ADD r16, r25
    LDI r25, 0
    ADC r17, r25
    ADC r18, r25
    ADC r19, r25
    STS 0x0104, r16
    STS 0x0105, r17
    STS 0x0106, r18
    STS 0x0107, r19

    POP r25
    OUT 0x3f, r25
    POP r25
    POP r24
    POP r19
    POP r18
    POP r17
    POP r16
    RETI
"#;

// Saves SREG and clears I so the 32-bit read cannot be split by the ISR.
const MILLIS_ROUTINE: &str = r#"
millis:
    IN r18, 0x3f
    CLI
    LDS r22, 0x0100
    LDS r23, 0x0101
    LDS r24, 0x0102
    LDS r25, 0x0103
    OUT 0x3f, r18
    RET
"#;

// Reads the overflow count and TCNT0 atomically, adds the pending overflow
// when TOV0 is set and the counter has not reached TOP, then scales by four.
const MICROS_ROUTINE: &str = r#"
micros:
    IN r18, 0x3f
    CLI
    LDS r22, 0x0104
    LDS r23, 0x0105
    LDS r24, 0x0106
    LDS r25, 0x0107
    IN r19, 0x26
after_tcnt:
    IN r20, 0x15
    SBRS r20, 0
    RJMP no_correction
    CPI r19, 255
    BRCC no_correction
    LDI r20, 1
    ADD r22, r20
    LDI r20, 0
    ADC r23, r20
    ADC r24, r20
    ADC r25, r20
no_correction:
    OUT 0x3f, r18
    MOV r25, r24
    MOV r24, r23
    MOV r23, r22
    MOV r22, r19
    LSL r22
    ROL r23
    ROL r24
    ROL r25
    LSL r22
    ROL r23
    ROL r24
    ROL r25
    RET
"#;

const ARDUINO_INIT: &str = r#"
    LDI r16, 0x03
    OUT 0x24, r16
    LDI r16, 0x03
    OUT 0x25, r16
    LDI r16, 0x01
    STS 0x6e, r16
    SEI
"#;

const POLLING_LOOP: &str = r#"
poll_loop:
    RCALL millis
    STS 0x0109, r22
    STS 0x010a, r23
    STS 0x010b, r24
    STS 0x010c, r25
    RCALL micros
    STS 0x010d, r22
    STS 0x010e, r23
    STS 0x010f, r24
    STS 0x0110, r25
micros_sampled:
    RJMP poll_loop
"#;

fn timebase(main: &str) -> (Cpu, BTreeMap<String, u32>) {
    let source = format!(
        r#"
    JMP main
    _LOC 64
{TIMER0_OVERFLOW_ISR}
{MILLIS_ROUTINE}
{MICROS_ROUTINE}
main:
{main}
"#
    );
    let assembly = assemble(&source).expect("the timebase program assembles");
    (Cpu::new(assembly.words), assembly.labels)
}

fn polling_firmware() -> Cpu {
    let main = format!("{ARDUINO_INIT}{POLLING_LOOP}");
    timebase(&main).0
}

fn run_to_label(cpu: &mut Cpu, address: u32) {
    for _ in 0..100_000 {
        if cpu.pc * 2 == address {
            return;
        }
        cpu.run_cycles(1);
    }
    panic!("label at byte {address:#x} was not reached");
}

fn read_u32(cpu: &Cpu, address: usize) -> u32 {
    u32::from_le_bytes([
        cpu.data[address],
        cpu.data[address + 1],
        cpu.data[address + 2],
        cpu.data[address + 3],
    ])
}

fn overflow_after(prescaler_bits: u8) -> u64 {
    256 * match prescaler_bits {
        1 => 1,
        2 => 8,
        3 => 64,
        4 => 256,
        5 => 1024,
        _ => unreachable!("not a Timer0 prescaler setting"),
    }
}

#[test]
fn timer0_fast_pwm_overflows_on_the_exact_prescaled_boundary() {
    for prescaler_bits in 1..=5 {
        let period = overflow_after(prescaler_bits);
        let mut cpu = Cpu::new(vec![0]);
        cpu.data[TCCR0A] = 0x03;
        cpu.data[TCCR0B] = prescaler_bits;

        cpu.run_cycles(period - 1);
        assert_eq!(
            cpu.data[TCNT0], 0xff,
            "last tick before overflow after {period} cycles"
        );
        assert_eq!(cpu.data[TIFR0] & TOV0, 0, "no early overflow");

        cpu.run_cycles(1);
        assert_eq!(cpu.data[TCNT0], 0, "overflow wraps to zero");
        assert_eq!(cpu.data[TIFR0] & TOV0, TOV0, "TOV0 at the exact cycle");
    }
}

#[test]
fn overflow_inside_a_multi_cycle_instruction_is_not_early_or_lost() {
    let program = assemble(
        "\
        CALL target
target:
        NOP
        RJMP target
",
    )
    .expect("the test program assembles")
    .words;
    let mut cpu = Cpu::new(program);
    cpu.data[TCCR0A] = 0x03;
    cpu.data[TCCR0B] = 0x01;
    cpu.data[TCNT0] = 0xfd;

    let ran = cpu.run_cycles(1);

    assert_eq!(ran.cycles, 4, "one CALL instruction retires four cycles");
    assert_eq!(cpu.data[TCNT0], 1, "all four ticks counted");
    assert_eq!(cpu.data[TIFR0] & TOV0, TOV0, "the wrapped tick raised TOV0");
}

#[test]
fn overflow_vectors_through_byte_64_four_cycles_after_the_overflow() {
    let source = "\
        JMP main
        _LOC 64
        LDI r16, 0x5a
        STS 0x0100, r16
        RETI
        _LOC 80
main:
        SEI
wait:
        RJMP wait
";
    let assembly = assemble(source).expect("the test program assembles");
    let main = assembly.labels["main"];
    let wait = assembly.labels["wait"];
    assert_eq!(main, 80, "main is placed past the vector table");
    let mut cpu = Cpu::new(assembly.words);
    cpu.data[TCCR0A] = 0x03;
    cpu.data[TCCR0B] = 0x03;
    cpu.data[TCNT0] = 0xfe;
    cpu.data[TIMSK0] = TOV0;

    cpu.run_cycles(128);
    assert_eq!(cpu.cycles, 128, "the overflow lands on an instruction boundary");
    assert_eq!(cpu.data[TIFR0] & TOV0, TOV0, "TOV0 is pending");
    assert_eq!(cpu.data[0x0100], 0, "the handler has not entered yet");
    assert_ne!(cpu.pc, 32, "the vector has not been entered yet");
    assert_eq!(cpu.pc * 2, wait, "main is looping before the vector is taken");

    cpu.run_cycles(1);

    assert_eq!(cpu.cycles, 132, "vector entry costs four cycles");
    assert_eq!(cpu.pc, 32, "vector 16 starts at word 32 (byte 64)");
    assert_eq!(cpu.data[TIFR0] & TOV0, 0, "entry clears TOV0");
    run_to_label(&mut cpu, wait);
    assert_eq!(cpu.pc * 2, wait, "RETI returned to the interrupted loop");
    assert_eq!(cpu.data[0x0100], 0x5a, "the handler ran and returned");
}

#[test]
fn arduino_init_starts_timer0_as_fast_pwm_div_64_with_overflow_interrupts() {
    let main = format!("{ARDUINO_INIT}{POLLING_LOOP}");
    let (mut cpu, labels) = timebase(&main);

    run_to_label(&mut cpu, labels["poll_loop"]);

    assert_eq!(cpu.cycles, 11, "init ends after the SEI instruction");
    assert_eq!(cpu.data[TCCR0A], 0x03, "WGM01:00 = fast PWM");
    assert_eq!(cpu.data[TCCR0B], 0x03, "CS01:00 = prescaler /64");
    assert_eq!(cpu.data[TIMSK0], TOV0, "TOIE0 enables vector 16");
    assert_eq!(cpu.data[SREG] & 0x80, 0x80, "global interrupts are enabled");
}

#[test]
fn fractional_millis_carries_on_the_42nd_overflow() {
    let mut cpu = polling_firmware();
    cpu.run_cycles(TIMER_START_CYCLE + 41 * OVERFLOW_CYCLES + 500);

    assert_eq!(read_u32(&cpu, TIMER0_OVERFLOW_COUNT), 41);
    assert_eq!(read_u32(&cpu, TIMER0_MILLIS), 41, "41 whole milliseconds");
    assert_eq!(cpu.data[TIMER0_FRACT], 123, "123/125 of a millisecond");
    assert_eq!(read_u32(&cpu, MILLIS_SHADOW), 41);

    cpu.run_cycles(OVERFLOW_CYCLES);

    assert_eq!(read_u32(&cpu, TIMER0_OVERFLOW_COUNT), 42);
    assert_eq!(read_u32(&cpu, TIMER0_MILLIS), 43, "the fraction carried");
    assert_eq!(cpu.data[TIMER0_FRACT], 1, "the carry leaves 1/125");
    assert_eq!(read_u32(&cpu, MILLIS_SHADOW), 43);
}

#[test]
fn millis_is_exact_after_125_overflows() {
    let mut cpu = polling_firmware();
    cpu.run_cycles(TIMER_START_CYCLE + 125 * OVERFLOW_CYCLES + 500);

    assert_eq!(read_u32(&cpu, TIMER0_OVERFLOW_COUNT), 125);
    assert_eq!(cpu.data[TIMER0_FRACT], 0, "the fraction wraps to zero");
    assert_eq!(read_u32(&cpu, TIMER0_MILLIS), 128);
    assert_eq!(read_u32(&cpu, MILLIS_SHADOW), 128);
}

const MICROS_ONCE_MAIN: &str = r#"
    RCALL micros
    STS 0x010d, r22
    STS 0x010e, r23
    STS 0x010f, r24
    STS 0x0110, r25
done:
    RJMP done
"#;

#[test]
fn micros_applies_the_overflow_correction_and_returns_timer_ticks_in_microseconds() {
    let cases: [(u32, u8, u8, u8, u32); 6] = [
        (0x0000_0100, 0x23, 0x00, 0x80, 262_284),
        (0x0000_0000, 0x05, 0x01, 0x80, 1_044),
        (0x0000_0000, 0xff, 0x01, 0x80, 1_020),
        (0x0000_0000, 0x23, 0xfe, 0x80, 140),
        (0x0000_0000, 0x23, 0x00, 0x00, 140),
        (0x00ff_ffff, 0xff, 0x01, 0x80, 0xffff_fffc),
    ];

    for (overflow_count, count, tifr, sreg, expected) in cases {
        let (mut cpu, labels) = timebase(MICROS_ONCE_MAIN);
        cpu.data[TIMER0_OVERFLOW_COUNT..TIMER0_OVERFLOW_COUNT + 4]
            .copy_from_slice(&overflow_count.to_le_bytes());
        cpu.data[TCNT0] = count;
        cpu.data[TIFR0] = tifr;
        cpu.data[SREG] = sreg;

        run_to_label(&mut cpu, labels["done"]);

        assert_eq!(
            read_u32(&cpu, MICROS_SHADOW),
            expected,
            "overflow_count={overflow_count:#x} count={count:#x} tifr={tifr:#x}"
        );
        assert_eq!(
            cpu.data[SREG] & 0x80,
            sreg & 0x80,
            "micros restores the interrupt flag"
        );
    }
}

#[test]
fn micros_tracks_elapsed_time_across_the_first_overflow() {
    let main = format!("{ARDUINO_INIT}{POLLING_LOOP}");
    let (mut cpu, labels) = timebase(&main);
    let after_tcnt = labels["after_tcnt"];
    let micros_sampled = labels["micros_sampled"];

    cpu.run_cycles(15_000);
    run_to_label(&mut cpu, after_tcnt);
    let first_read = cpu.cycles - 1;
    run_to_label(&mut cpu, micros_sampled);
    let first_micros = read_u32(&cpu, MICROS_SHADOW);
    let first_elapsed = first_read - TIMER_START_CYCLE;
    assert!(first_elapsed < OVERFLOW_CYCLES, "the first sample is before 1.024 ms");
    assert_eq!(read_u32(&cpu, TIMER0_OVERFLOW_COUNT), 0);
    assert_eq!(first_micros, (first_elapsed / 64 * 4) as u32);

    cpu.run_cycles(2_000);
    run_to_label(&mut cpu, after_tcnt);
    let second_read = cpu.cycles - 1;
    run_to_label(&mut cpu, micros_sampled);
    let second_micros = read_u32(&cpu, MICROS_SHADOW);
    let second_elapsed = second_read - TIMER_START_CYCLE;
    assert!(second_elapsed >= OVERFLOW_CYCLES, "the second sample is past 1.024 ms");
    assert_eq!(read_u32(&cpu, TIMER0_OVERFLOW_COUNT), 1);
    assert_eq!(second_micros, (second_elapsed / 64 * 4) as u32);
    assert!(second_micros > first_micros, "micros advances across the overflow");
}

#[test]
fn micros_is_monotonic_across_overflows() {
    let (mut cpu, labels) = timebase(&format!("{ARDUINO_INIT}{POLLING_LOOP}"));
    let micros_sampled = labels["micros_sampled"];
    cpu.run_cycles(TIMER_START_CYCLE + OVERFLOW_CYCLES - 200);

    let mut first = None;
    let mut previous = 0;
    for _ in 0..1_000 {
        run_to_label(&mut cpu, micros_sampled);
        let now = read_u32(&cpu, MICROS_SHADOW);
        assert!(now >= previous, "micros() went backwards: {previous} -> {now}");
        first.get_or_insert(now);
        previous = now;
        cpu.run_cycles(2);
    }

    assert!(
        read_u32(&cpu, TIMER0_OVERFLOW_COUNT) >= 3,
        "the sampling window spans several overflows"
    );
    assert!(
        previous - first.unwrap() >= 2_500,
        "the sampling window spans over 2.5 ms"
    );
}

const SLEEP_MAIN: &str = r#"
    SEI
    SLEEP
loop:
    RJMP loop
"#;

#[test]
fn idle_sleep_wakes_on_timer0_overflow_and_keeps_millis_counting() {
    let (mut cpu, _) = timebase(SLEEP_MAIN);
    cpu.data[TCCR0A] = 0x03;
    cpu.data[TCCR0B] = 0x03;
    cpu.data[TCNT0] = 0xfe;
    cpu.data[TIMSK0] = TOV0;
    cpu.data[SMCR] = 0x01;

    cpu.run_cycles(1_000);

    assert!(!cpu.sleeping(), "the overflow woke the core");
    assert_eq!(read_u32(&cpu, TIMER0_OVERFLOW_COUNT), 1);
    assert_eq!(read_u32(&cpu, TIMER0_MILLIS), 1);
    assert_eq!(cpu.data[TIMER0_FRACT], 3);
}

#[test]
fn power_down_stops_the_timer0_timebase() {
    let (mut cpu, _) = timebase(SLEEP_MAIN);
    cpu.data[TCCR0A] = 0x03;
    cpu.data[TCCR0B] = 0x03;
    cpu.data[TCNT0] = 0xfe;
    cpu.data[TIMSK0] = TOV0;
    cpu.data[SMCR] = 0x05;

    let ran = cpu.run_cycles(1_000);

    assert_eq!(ran.cycles, 5, "reset, SEI and SLEEP are the only cycles");
    assert!(cpu.sleeping());
    assert!(cpu.is_idle(), "the stopped timer cannot wake power-down");
    assert_eq!(cpu.data[TCNT0], 0xfe, "the timer is frozen");
    assert_eq!(read_u32(&cpu, TIMER0_MILLIS), 0);
    let again = cpu.run_cycles(1_000);
    assert_eq!(again.cycles, 0, "power-down stays stopped");
}

#[test]
#[ignore = "160M simulated cycles; run in release with --ignored"]
fn millis_drift_stays_below_one_tenth_of_a_percent_over_ten_seconds() {
    let mut cpu = polling_firmware();
    cpu.run_cycles(TIMER_START_CYCLE + 160_000_000);

    let millis = read_u32(&cpu, MILLIS_SHADOW);
    let micros = read_u32(&cpu, MICROS_SHADOW);
    let millis_drift = (i64::from(millis) - 10_000).abs();
    let micros_drift = (i64::from(micros) - 10_000_000).abs();
    println!("after 10 s: millis() = {millis}, micros() = {micros}");
    assert!(
        millis_drift * 1_000 < 10_000,
        "millis() = {millis}, drift {millis_drift} ms must be under 0.1%"
    );
    assert!(
        micros_drift * 1_000 < 10_000_000,
        "micros() = {micros}, drift {micros_drift} us must be under 0.1%"
    );
}
