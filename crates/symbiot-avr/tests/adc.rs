//! The ATmega328P ADC: reset values, register protocol, conversion scaling
//! and timing, reference and channel selection, result alignment, interrupts,
//! free-running mode, sleep behaviour and analog input injection.

use symbiot_avr::{assemble, Cpu};

// Data-space addresses (datasheet I/O address + 0x20).
const ADCL: usize = 0x78;
const ADCH: usize = 0x79;
const ADCSRA: usize = 0x7a;
const ADCSRB: usize = 0x7b;
const ADMUX: usize = 0x7c;
const DIDR0: usize = 0x7e;

const ADPS_MASK: u8 = 0x07;
const ADIF: u8 = 0x10;
const ADATE: u8 = 0x20;
const ADSC: u8 = 0x40;
const ADEN: u8 = 0x80;

const ADLAR: u8 = 0x20;
const REFS_AVCC: u8 = 0x40;
const REFS_AREF: u8 = 0x00;
const REFS_RESERVED: u8 = 0x80;
const REFS_INTERNAL: u8 = 0xc0;

const SMCR: usize = 0x53;
const TCCR0B: usize = 0x45;
const TCNT0: usize = 0x46;
const TIMSK0: usize = 0x6e;

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

/// A core that writes `adcsra` to ADCSRA and then slides through NOPs, which
/// gives cycle-exact single-step boundaries for deadline checks.
fn starting(adcsra: u8) -> Cpu {
    Cpu::new(words(&format!(
        "\
        LDI r16, 0x{adcsra:02x}
        STS 0x7A, r16
"
    )))
}

fn result(cpu: &Cpu) -> u16 {
    u16::from(cpu.data[ADCL]) | (u16::from(cpu.data[ADCH] & 0x03) << 8)
}

fn start_program() -> Vec<u16> {
    words(
        "\
        LDI r16, 0xc0
        STS 0x7A, r16
loop:   RJMP loop
",
    )
}

#[test]
fn reset_restores_the_datasheet_register_defaults() {
    // Arrange: write every ADC register and start a conversion.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0xff
        STS 0x78, r16
        STS 0x79, r16
        STS 0x7B, r16
        STS 0x7C, r16
        STS 0x7E, r16
        STS 0x7A, r16
loop:   RJMP loop
",
    ));
    cpu.run_cycles(20);
    assert_eq!(cpu.data[ADCSRA], 0xef, "0xff stores 0xaf plus ADSC");

    // Act
    cpu.reset();

    // Assert
    for (name, addr) in [
        ("ADCL", ADCL),
        ("ADCH", ADCH),
        ("ADCSRA", ADCSRA),
        ("ADCSRB", ADCSRB),
        ("ADMUX", ADMUX),
        ("DIDR0", DIDR0),
    ] {
        assert_eq!(cpu.data[addr], 0, "{name} resets to zero");
    }
    cpu.run_cycles(1);
    assert_eq!(cpu.data[ADCSRA], 0, "the restarted program has not touched ADCSRA");
    assert_eq!(result(&cpu), 0, "no result was written after the reset");
}

#[test]
fn adcsra_stores_configuration_bits_and_composes_strobe_readback() {
    // Arrange / Act: enable, start and clear the flag without ADATE, so the
    // conversion stays single-shot.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0xdf      ; ADEN | ADSC | ADIF | ADIE | ADPS=7
        STS 0x7A, r16
",
    ));
    cpu.set_analog_voltage(0, 2.5);
    cpu.run_cycles(2);
    assert_eq!(cpu.cycles, 3, "LDI and STS finished");
    assert_eq!(
        cpu.data[ADCSRA], 0xcf,
        "stored bits 0x8f plus ADSC, with ADIF cleared by the written one"
    );

    // Act: slide past the 25 * 128-cycle first conversion.
    cpu.run_cycles(3300);

    // Assert
    assert_eq!(
        cpu.data[ADCSRA], 0x9f,
        "ADSC clears and ADIF reads back set while the stored bits remain"
    );
    assert_eq!(result(&cpu), 512);
}

#[test]
fn adif_is_cleared_only_by_writing_a_one_to_it() {
    // Arrange
    let program = words(
        "\
        LDI r16, 0x80
        STS 0x7A, r16      ; enable
        LDI r16, 0xc0
        STS 0x7A, r16      ; start
wait:   LDS r17, 0x7A
        ANDI r17, 0x40
        BRNE wait
        LDI r16, 0x8f      ; write zero to ADIF
        STS 0x7A, r16
        LDS r17, 0x7A
        STS 0x0100, r17
        LDI r16, 0x97      ; write one to ADIF
        STS 0x7A, r16
        LDS r17, 0x7A
        STS 0x0101, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[ADMUX] = REFS_AVCC;
    cpu.set_analog_voltage(0, 2.5);

    // Act
    cpu.run_cycles(400);

    // Assert
    assert_eq!(
        cpu.data[0x0100], 0x9f,
        "writing zero to ADIF leaves the flag set"
    );
    assert_eq!(
        cpu.data[0x0101], 0x87,
        "writing one to ADIF clears the flag without storing the strobe"
    );
}

#[test]
fn disabling_aden_aborts_an_in_flight_conversion() {
    // Arrange: start a conversion, then disable the ADC before it can finish.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0xc0
        STS 0x7A, r16
        LDI r16, 0x00
        STS 0x7A, r16
loop:   RJMP loop
",
    ));
    cpu.set_analog_voltage(0, 2.5);

    // Act
    cpu.run_cycles(200);

    // Assert
    assert_eq!(cpu.data[ADCSRA], 0, "the conversion was aborted");
    assert_eq!(result(&cpu), 0);
    assert_eq!(cpu.data[ADCSRA] & ADIF, 0);
}

#[test]
fn writing_adsc_with_the_adc_disabled_starts_nothing() {
    // Arrange / Act: write ADSC while ADEN is clear, then wait well past a
    // conversion time.
    let mut cpu = starting(ADSC | ADPS_MASK);
    cpu.set_analog_voltage(0, 2.5);
    cpu.run_cycles(500);

    // Assert
    assert_eq!(cpu.data[ADCSRA], ADPS_MASK, "ADSC is ignored while disabled");
    assert_eq!(result(&cpu), 0);
}

#[test]
fn a_conversion_scales_the_channel_voltage_to_ten_bits() {
    // Arrange
    let cases: &[(f64, u16)] = &[
        (-0.5, 0),
        (0.0, 0),
        (1.25, 256),
        (1.6, 327),
        (2.5, 512),
        (5.0, 1023),
        (5.5, 1023),
    ];

    for &(volts, expected) in cases {
        // Act
        let mut cpu = Cpu::new(start_program());
        cpu.data[ADMUX] = REFS_AVCC;
        cpu.set_analog_voltage(0, volts);
        cpu.run_cycles(200);

        // Assert
        assert_eq!(
            result(&cpu),
            expected,
            "{volts} V against AVCC=5 V gives code {expected}"
        );
    }
}

#[test]
fn each_prescaler_sets_the_first_conversion_deadline() {
    // Arrange
    let cases: &[(u8, u64)] = &[
        (0, 2),
        (1, 2),
        (2, 4),
        (3, 8),
        (4, 16),
        (5, 32),
        (6, 64),
        (7, 128),
    ];

    for &(adps, divisor) in cases {
        let mut cpu = starting(ADEN | ADSC | adps);
        cpu.data[ADMUX] = REFS_AVCC;
        cpu.set_analog_voltage(0, 2.5);
        cpu.run_cycles(2);
        // The STS wrote ADCSRA at cycle 1; 25 ADC clocks of `divisor` cycles
        // put the deadline at 1 + 25 * divisor.
        let deadline = 1 + 25 * divisor;

        // Act: stop one cycle short, then take the last cycle.
        cpu.run_cycles(deadline - 1 - cpu.cycles);
        assert_eq!(cpu.cycles, deadline - 1);
        assert_eq!(cpu.data[ADCSRA] & ADSC, ADSC, "ADSC stays set for ADPS={adps}");
        assert_eq!(cpu.data[ADCSRA] & ADIF, 0, "ADIF stays clear for ADPS={adps}");
        assert_eq!(result(&cpu), 0);
        cpu.run_cycles(1);

        // Assert
        assert_eq!(cpu.cycles, deadline);
        assert_eq!(cpu.data[ADCSRA] & ADSC, 0, "completion clears ADSC for ADPS={adps}");
        assert_eq!(cpu.data[ADCSRA] & ADIF, ADIF, "completion sets ADIF for ADPS={adps}");
        assert_eq!(result(&cpu), 512);
    }
}

#[test]
fn the_second_conversion_takes_thirteen_adc_clocks() {
    // Arrange: prescaler 2; the first conversion completes at cycle 51. The
    // 49 NOPs put the second STS at cycle 53, clearing ADIF and restarting.
    let mut program = words(
        "\
        LDI r16, 0xc0
        STS 0x7A, r16
",
    );
    program.extend(std::iter::repeat_n(0, 49));
    program.extend(words(
        "\
        LDI r16, 0xd0
        STS 0x7A, r16
",
    ));
    let mut cpu = Cpu::new(program);
    cpu.data[ADMUX] = REFS_AVCC;
    cpu.set_analog_voltage(0, 2.5);
    cpu.run_cycles(2);

    // Act: advance to the first completion at cycle 51.
    cpu.run_cycles(51 - cpu.cycles);

    // Assert: the first conversion used 25 clocks (50 cycles).
    assert_eq!(cpu.cycles, 51);
    assert_eq!(cpu.data[ADCSRA] & ADIF, ADIF);
    assert_eq!(cpu.data[ADCSRA] & ADSC, 0);

    // Act: reach the second STS write at cycle 53 and its deadline at 79.
    cpu.run_cycles(55 - cpu.cycles);
    assert_eq!(cpu.cycles, 55, "the second STS finished at cycle 55");
    assert_eq!(cpu.data[ADCSRA] & ADIF, 0, "the second write cleared ADIF");
    assert_eq!(cpu.data[ADCSRA] & ADSC, ADSC);
    cpu.run_cycles(78 - cpu.cycles);
    assert_eq!(cpu.cycles, 78);
    assert_eq!(cpu.data[ADCSRA] & ADIF, 0);
    assert_eq!(cpu.data[ADCSRA] & ADSC, ADSC);
    cpu.run_cycles(1);

    // Assert: 53 + 13 * 2 = 79.
    assert_eq!(cpu.cycles, 79);
    assert_eq!(cpu.data[ADCSRA] & ADIF, ADIF);
    assert_eq!(cpu.data[ADCSRA] & ADSC, 0);
    assert_eq!(result(&cpu), 512);
}

#[test]
fn adlar_left_adjusts_the_result_in_adcl_and_adch() {
    // Arrange: 3.3374 V against AVCC=5 V gives code 683 = 0x2ab.
    let volts = 683.5 / 1024.0 * 5.0;

    // Act
    let mut right = Cpu::new(start_program());
    right.data[ADMUX] = REFS_AVCC;
    right.set_analog_voltage(0, volts);
    right.run_cycles(200);
    let mut left = Cpu::new(start_program());
    left.data[ADMUX] = REFS_AVCC | ADLAR;
    left.set_analog_voltage(0, volts);
    left.run_cycles(200);

    // Assert
    assert_eq!(result(&right), 683);
    assert_eq!((right.data[ADCL], right.data[ADCH]), (0xab, 0x02));
    assert_eq!((left.data[ADCL], left.data[ADCH]), (0xc0, 0xaa));
}

#[test]
fn channel_codes_select_inputs_temperature_bandgap_and_ground() {
    // Arrange
    let program = start_program();
    let channels: [f64; 8] = [0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0];

    // Act / Assert: single-ended channels 0..7.
    for (channel, &volts) in channels.iter().enumerate() {
        let mut run = Cpu::new(program.clone());
        run.data[ADMUX] = REFS_AVCC | channel as u8;
        for (index, &value) in channels.iter().enumerate() {
            run.set_analog_voltage(index as u8, value);
        }
        run.run_cycles(100);
        let expected = (volts / 5.0 * 1024.0).floor() as u16;
        assert_eq!(result(&run), expected, "channel {channel}");
    }

    // Act / Assert: special codes.
    let special: &[(u8, u8, u16)] = &[
        (8, 0, (0.378125 / 5.0 * 1024.0f64).floor() as u16),
        (9, 0, 0),
        (13, 0, 0),
        (14, 0, (1.1 / 5.0 * 1024.0f64).floor() as u16),
        (15, 0, 0),
        (0x10, 0, (0.5 / 5.0 * 1024.0f64).floor() as u16),
        (0, 0x08, (0.5 / 5.0 * 1024.0f64).floor() as u16),
    ];
    for &(code, adcsrb, expected) in special {
        let mut run = Cpu::new(program.clone());
        run.data[ADMUX] = REFS_AVCC | code;
        run.data[ADCSRB] = adcsrb;
        for (index, &value) in channels.iter().enumerate() {
            run.set_analog_voltage(index as u8, value);
        }
        run.run_cycles(100);
        assert_eq!(
            result(&run),
            expected,
            "ADMUX code 0x{code:02x}, ADCSRB 0x{adcsrb:02x}"
        );
    }
}

#[test]
fn reference_bits_select_aref_avcc_reserved_and_internal() {
    // Arrange: different AREF and AVCC values make REFS decode observable.
    let cases: &[(u8, u16)] = &[
        (REFS_AREF, 620),
        (REFS_AVCC, 409),
        (REFS_RESERVED, 409),
        (REFS_INTERNAL, 1023),
    ];

    for &(refs, expected) in cases {
        // Act
        let mut cpu = Cpu::new(start_program());
        cpu.data[ADMUX] = refs;
        cpu.set_analog_references(3.3, 5.0);
        cpu.set_analog_voltage(0, 2.0);
        cpu.run_cycles(100);

        // Assert
        assert_eq!(result(&cpu), expected, "REFS=0x{refs:02x}");
    }
}

#[test]
fn the_adc_interrupt_vectors_through_byte_84_and_acknowledges() {
    // Arrange
    let program = words(
        "\
        SEI
        LDI r16, 0x80
        STS 0x7A, r16
        LDI r16, 0xc8      ; ADEN | ADSC | ADIE
        STS 0x7A, r16
loop:   RJMP loop
        _LOC 84            ; vector 21: ADC conversion complete
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[ADMUX] = REFS_AVCC;
    cpu.set_analog_voltage(0, 2.5);

    // Act
    cpu.run_cycles(150);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x5a, "the vector 21 handler ran");
    assert_eq!(cpu.data[ADCSRA] & ADIF, 0, "entry acknowledged ADIF");
    assert_eq!(cpu.data[ADCSRA] & ADSC, 0);
    assert!(!cpu.sleeping());
    assert_eq!(result(&cpu), 512);
}

#[test]
fn adif_without_adie_does_not_vector() {
    // Arrange
    let program = words(
        "\
        SEI
        LDI r16, 0xc0      ; ADEN | ADSC, ADIE clear
        STS 0x7A, r16
loop:   RJMP loop
        _LOC 84
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);

    // Act
    cpu.run_cycles(150);

    // Assert
    assert_eq!(cpu.data[ADCSRA] & ADIF, ADIF, "ADIF still sets");
    assert_eq!(cpu.data[0x0100], 0, "no handler ran without ADIE");
}

#[test]
fn free_running_restarts_from_each_completion_and_samples_at_start() {
    // Arrange: ADATE and ADTS=000, first conversion 50 cycles, then 26.
    let mut cpu = starting(ADEN | ADATE | ADSC);
    cpu.data[ADMUX] = REFS_AVCC;
    cpu.set_analog_voltage(0, 2.5);
    cpu.run_cycles(2);

    // Act: first completion at cycle 1 + 50 = 51.
    cpu.run_cycles(51 - cpu.cycles);

    // Assert
    assert_eq!(cpu.cycles, 51);
    assert_eq!(result(&cpu), 512);
    assert_eq!(cpu.data[ADCSRA] & ADIF, ADIF);
    assert_eq!(cpu.data[ADCSRA] & ADSC, ADSC, "free running keeps ADSC high");

    // Act: the second conversion sampled 2.5 V at cycle 51. Change the input
    // at cycle 51 and reach the second completion at 51 + 26 = 77.
    cpu.set_analog_voltage(0, 1.25);
    cpu.run_cycles(77 - cpu.cycles);

    // Assert
    assert_eq!(cpu.cycles, 77);
    assert_eq!(result(&cpu), 512, "the second conversion sampled at cycle 51");
    assert_eq!(cpu.data[ADCSRA] & ADSC, ADSC);

    // Act: the third conversion sampled 1.25 V at cycle 77 and ends at 103.
    cpu.run_cycles(103 - cpu.cycles);

    // Assert
    assert_eq!(cpu.cycles, 103);
    assert_eq!(result(&cpu), 256);
    assert_eq!(cpu.data[ADCSRA] & ADIF, ADIF);
    assert_eq!(cpu.data[ADCSRA] & ADSC, ADSC);
}

#[test]
fn clearing_adate_lets_the_current_conversion_finish_without_restarting() {
    // Arrange: start free running at cycle 1; the first completes at 51 and
    // restarts a second conversion due at 77. Clear ADATE at cycle 60 via the
    // program's second write (49 NOPs after the first STS).
    let mut program = words(
        "\
        LDI r16, 0xe0      ; ADEN | ADATE | ADSC
        STS 0x7A, r16
",
    );
    program.extend(std::iter::repeat_n(0, 57));
    program.extend(words(
        "\
        LDI r16, 0x80      ; keep ADEN, clear ADATE and ADSC
        STS 0x7A, r16
loop:   RJMP loop
",
    ));
    let mut cpu = Cpu::new(program);
    cpu.data[ADMUX] = REFS_AVCC;
    cpu.set_analog_voltage(0, 2.5);
    cpu.run_cycles(2);

    // Act: reach cycle 63, after the second write; the in-flight conversion
    // is due at cycle 77.
    cpu.run_cycles(63 - cpu.cycles);
    assert_eq!(cpu.cycles, 63);
    assert_eq!(cpu.data[ADCSRA] & ADSC, ADSC, "still converting");
    assert_eq!(cpu.data[ADCSRA] & ADATE, 0);
    cpu.run_cycles(77 - cpu.cycles);

    // Assert: it completes once and stays stopped.
    assert_eq!(cpu.cycles, 77);
    assert_eq!(result(&cpu), 512);
    assert_eq!(cpu.data[ADCSRA] & ADIF, ADIF);
    assert_eq!(cpu.data[ADCSRA] & ADSC, 0, "no restart after ADATE cleared");
    cpu.run_cycles(200);
    assert_eq!(cpu.data[ADCSRA] & ADSC, 0);
}

#[test]
fn clearing_aden_aborts_a_free_running_conversion() {
    // Arrange
    let mut program = words(
        "\
        LDI r16, 0xe0
        STS 0x7A, r16
",
    );
    program.extend(std::iter::repeat_n(0, 57));
    program.extend(words(
        "\
        LDI r16, 0x00
        STS 0x7A, r16
loop:   RJMP loop
",
    ));
    let mut cpu = Cpu::new(program);
    cpu.set_analog_voltage(0, 2.5);

    // Act: first completion at 51 restarted a conversion due at 77; ADEN is
    // cleared at cycle 63.
    cpu.run_cycles(250);

    // Assert: the first conversion's result stands and ADIF is still set;
    // disabling ADEN clears ADSC and stops the free-running chain.
    assert_eq!(cpu.data[ADCSRA], ADIF, "ADSC is clear and the chain stopped");
    assert_eq!(result(&cpu), 512, "the aborted conversion wrote no result");
}

#[test]
fn a_nonzero_adts_code_runs_one_conversion_without_restarting() {
    // Arrange: ADATE is set but the auto trigger source is not free running.
    let mut cpu = starting(ADEN | ADATE | ADSC);
    cpu.data[ADMUX] = REFS_AVCC;
    cpu.data[ADCSRB] = 0x01;
    cpu.set_analog_voltage(0, 2.5);

    // Act
    cpu.run_cycles(200);

    // Assert
    assert_eq!(result(&cpu), 512);
    assert_eq!(cpu.data[ADCSRA] & ADIF, ADIF);
    assert_eq!(cpu.data[ADCSRA] & ADSC, 0, "no free-running restart");
}

#[test]
fn idle_sleep_keeps_the_adc_clock_and_the_conversion_wakes_the_core() {
    // Arrange
    let program = words(
        "\
        SEI
        LDI r16, 0xc8      ; ADEN | ADSC | ADIE
        STS 0x7A, r16
        SLEEP
loop:   RJMP loop
        _LOC 84
        LDI r17, 1
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[SMCR] = 0x01; // sleep enable, idle
    cpu.data[ADMUX] = REFS_AVCC;
    cpu.set_analog_voltage(0, 2.5);

    // Act
    cpu.run_cycles(120);

    // Assert
    assert_eq!(cpu.data[0x0100], 1, "the ADC interrupt woke the core");
    assert_eq!(cpu.data[ADCSRA] & ADIF, 0, "entry acknowledged ADIF");
    assert_eq!(result(&cpu), 512);
    assert!(!cpu.sleeping());
}

#[test]
fn adc_noise_reduction_sleep_keeps_the_adc_clock_and_wakes_the_core() {
    // Arrange
    let program = words(
        "\
        SEI
        LDI r16, 0xc8
        STS 0x7A, r16
        SLEEP
loop:   RJMP loop
        _LOC 84
        LDI r17, 1
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[SMCR] = 0x03; // sleep enable, ADC noise reduction
    cpu.data[ADMUX] = REFS_AVCC;
    cpu.set_analog_voltage(0, 2.5);

    // Act
    cpu.run_cycles(120);

    // Assert
    assert_eq!(cpu.data[0x0100], 1, "the ADC interrupt woke the core");
    assert_eq!(cpu.data[ADCSRA] & ADIF, 0);
    assert_eq!(result(&cpu), 512);
    assert!(!cpu.sleeping());
}

#[test]
fn power_down_pauses_the_adc_and_nothing_can_wake_the_core() {
    // Arrange
    let program = words(
        "\
        SEI
        LDI r16, 0xc8
        STS 0x7A, r16
        SLEEP
loop:   RJMP loop
        _LOC 84
        LDI r17, 1
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[SMCR] = 0x05; // sleep enable, power-down
    cpu.data[ADMUX] = REFS_AVCC;
    cpu.set_analog_voltage(0, 2.5);

    // Act: SEI, LDI, STS and SLEEP finish at cycle 5; the conversion deadline
    // would have been cycle 52 if the ADC clock kept running.
    cpu.run_cycles(5);
    let stopped = cpu.run_cycles(500);

    // Assert
    assert!(cpu.sleeping());
    assert!(cpu.is_idle(), "power-down stops the ADC clock");
    assert_eq!(stopped.cycles, 0, "no cycles elapse while idle");
    assert_eq!(cpu.cycles, 5);
    assert_eq!(cpu.data[ADCSRA] & ADSC, ADSC, "the conversion is frozen");
    assert_eq!(cpu.data[ADCSRA] & ADIF, 0);
    assert_eq!(cpu.data[0x0100], 0);
}

#[test]
fn standby_sleep_pauses_the_adc_deadline_while_the_wake_timer_runs() {
    // Arrange: conversion written at cycle 2 with deadline 52. Timer0
    // overflows at cycle 8, after three sleeping cycles, then the core spends
    // four wake cycles in standby before entering the vector at cycle 16.
    let program = words(
        "\
        SEI
        LDI r16, 0xc8      ; ADEN | ADSC | ADIE
        STS 0x7A, r16
        SLEEP
loop:   RJMP loop
        _LOC 84
        LDI r17, 1
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[SMCR] = 0x0d; // sleep enable, standby (mode 6)
    cpu.data[TCCR0B] = 0x01;
    cpu.data[TCNT0] = 0xf8; // overflow after 8 timer ticks
    cpu.data[TIMSK0] = 0x01;
    cpu.data[ADMUX] = REFS_AVCC;
    cpu.set_analog_voltage(0, 2.5);

    // Act: Timer0 wakes the core and its handler returns by cycle 23; the
    // seven paused cycles move the ADC deadline from 52 to 59.
    cpu.run_cycles(57);

    // Assert: still short of the shifted deadline at cycle 57.
    assert_eq!(cpu.data[0x0100], 1, "the timer handler ran");
    assert_eq!(cpu.cycles, 57);
    assert_eq!(cpu.data[ADCSRA] & ADIF, 0, "the deadline moved to 59");
    assert_eq!(cpu.data[ADCSRA] & ADSC, ADSC);

    // Act: one final two-cycle RJMP reaches cycle 59.
    cpu.run_cycles(2);

    // Assert
    assert_eq!(cpu.cycles, 59);
    assert_eq!(cpu.data[ADCSRA] & ADIF, ADIF);
    assert_eq!(cpu.data[ADCSRA] & ADSC, 0);
    assert_eq!(result(&cpu), 512);
}
