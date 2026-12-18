//! Timer/counters, interrupt entry and sleep modes.
//!
//! Programs are written in the test assembler so vector addresses and handlers
//! stay readable. Timer registers are usually set directly in the data image
//! before a run, so the cycle arithmetic in each test covers only the program.

use symbiot_avr::{assemble, Cpu};

// Data-space addresses (datasheet I/O address + 0x20).
const TIFR0: usize = 0x35;
const TIFR1: usize = 0x36;
const TIFR2: usize = 0x37;
const TCCR0B: usize = 0x45;
const TCNT0: usize = 0x46;
const OCR0A: usize = 0x47;
const SMCR: usize = 0x53;
const SREG: usize = 0x5f;
const TIMSK0: usize = 0x6e;
const TIMSK2: usize = 0x70;
const TCCR1B: usize = 0x81;
const TCNT1: usize = 0x84;
const OCR1A: usize = 0x88;
const TCCR2B: usize = 0xb1;
const TCNT2: usize = 0xb2;
const OCR2A: usize = 0xb3;

const TOV: u8 = 0x01;
const OCFA: u8 = 0x02;

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

/// A core that executes one-cycle NOPs, for exact cycle counts.
fn nops(count: usize) -> Cpu {
    Cpu::new(vec![0u16; count])
}

fn data16(cpu: &Cpu, addr: usize) -> u16 {
    u16::from_le_bytes([cpu.data[addr], cpu.data[addr + 1]])
}

fn count_after(control: usize, count: usize, sixteen: bool, cs: u8, cycles: u64) -> u16 {
    let mut cpu = nops(1100);
    cpu.data[control] = cs;
    cpu.run_cycles(cycles);
    if sixteen {
        data16(&cpu, count)
    } else {
        u16::from(cpu.data[count])
    }
}

// -- timers ----------------------------------------------------------------

#[test]
fn timer0_overflow_sets_tov0_and_wraps() {
    let mut cpu = nops(8);
    cpu.data[TCCR0B] = 0x01; // no prescaler
    cpu.data[TCNT0] = 0xfe;

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT0], 0xff);
    assert_eq!(cpu.data[TIFR0] & TOV, 0, "no overflow yet");

    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT0], 0x00, "wrapped past 0xff");
    assert_eq!(cpu.data[TIFR0] & TOV, TOV, "TOV0 raised");
}

#[test]
fn prescalers_follow_the_timer_tables() {
    // Timer0 and Timer1 share /1, /8, /64, /256, /1024.
    assert_eq!(count_after(TCCR0B, TCNT0, false, 2, 7), 0);
    assert_eq!(count_after(TCCR0B, TCNT0, false, 2, 8), 1);
    assert_eq!(count_after(TCCR1B, TCNT1, true, 3, 63), 0);
    assert_eq!(count_after(TCCR1B, TCNT1, true, 3, 64), 1);
    assert_eq!(count_after(TCCR0B, TCNT0, false, 4, 256), 1);
    assert_eq!(count_after(TCCR1B, TCNT1, true, 5, 1024), 1);
    // Timer2 replaces /256 and /1024 with /32 and /128.
    assert_eq!(count_after(TCCR2B, TCNT2, false, 3, 32), 1);
    assert_eq!(count_after(TCCR2B, TCNT2, false, 4, 64), 1);
    assert_eq!(count_after(TCCR2B, TCNT2, false, 5, 128), 1);
    assert_eq!(count_after(TCCR2B, TCNT2, false, 6, 256), 1);
    assert_eq!(count_after(TCCR2B, TCNT2, false, 7, 1024), 1);
}

#[test]
fn stopped_timers_keep_their_prescaler_remainder() {
    // Four cycles at /8, a long pause stopped, then four more cycles: one tick.
    let mut cpu = nops(40);
    cpu.data[TCCR0B] = 0x02;
    cpu.run_cycles(4);
    cpu.data[TCCR0B] = 0x00;
    cpu.run_cycles(10);
    assert_eq!(cpu.data[TCNT0], 0);
    cpu.data[TCCR0B] = 0x02;
    cpu.run_cycles(3);
    assert_eq!(cpu.data[TCNT0], 0, "seven cycles in the accumulator");
    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT0], 1, "the eighth cycle ticks the counter");

    // CS 6 and 7 stop Timer0/1; CS 7 is /1024 on Timer2.
    assert_eq!(count_after(TCCR0B, TCNT0, false, 6, 1024), 0);
    assert_eq!(count_after(TCCR0B, TCNT0, false, 7, 1024), 0);
    assert_eq!(count_after(TCCR1B, TCNT1, true, 6, 1024), 0);
    assert_eq!(count_after(TCCR1B, TCNT1, true, 7, 1024), 0);
    assert_eq!(count_after(TCCR2B, TCNT2, false, 0, 1024), 0);
}

#[test]
fn timer1_is_sixteen_bits_and_byte_writes_keep_the_other_byte() {
    let source = "\
        LDI r16, 0x34
        STS 0x84, r16   ; TCNT1 low
        LDI r17, 0x12
        STS 0x85, r17   ; TCNT1 high
        LDI r18, 0x02
        STS 0x81, r18   ; TCCR1B: divide by 8
loop:   RJMP loop
";
    let mut cpu = Cpu::new(words(source));
    cpu.run_cycles(6); // both LDI/STS pairs done, timer still stopped
    assert_eq!(data16(&cpu, TCNT1), 0x1234, "low then high preserved");

    cpu.run_cycles(9); // LDI, the TCCR1B write (two cycles), and three RJMPs
    assert_eq!(data16(&cpu, TCNT1), 0x1235, "counted as one 16-bit register");

    let mut cpu = nops(8);
    cpu.data[TCCR1B] = 0x01;
    cpu.data[TCNT1] = 0xfe;
    cpu.data[TCNT1 + 1] = 0xff;
    cpu.run_cycles(1);
    assert_eq!(data16(&cpu, TCNT1), 0xffff);
    assert_eq!(cpu.data[TIFR1] & TOV, 0);
    cpu.run_cycles(1);
    assert_eq!(data16(&cpu, TCNT1), 0, "wrapped past 0xffff");
    assert_eq!(cpu.data[TIFR1] & TOV, TOV, "TOV1 raised");

    // 16-bit compare: OCR1A = 0x0100 matches once the low byte wraps.
    let mut cpu = nops(8);
    cpu.data[TCCR1B] = 0x01;
    cpu.data[TCNT1] = 0xfe;
    cpu.data[OCR1A] = 0x00;
    cpu.data[OCR1A + 1] = 0x01;
    cpu.run_cycles(3);
    assert_eq!(data16(&cpu, TCNT1), 0x0101);
    assert_eq!(cpu.data[TIFR1] & OCFA, OCFA, "OCF1A raised at 0x0100");
}

#[test]
fn compare_match_raises_flags_on_the_current_count() {
    // Compare runs before the count advances, so a zero OCR matches at once.
    let mut cpu = nops(4);
    cpu.data[TCCR0B] = 0x01;
    cpu.run_cycles(1);
    assert_eq!(cpu.data[TIFR0] & (OCFA | 0x04), OCFA | 0x04);
    assert_eq!(cpu.data[TCNT0], 1);

    // OCR0A = 2: the tick that starts at count 1 does not match; the tick
    // that starts at count 2 does.
    let mut cpu = nops(4);
    cpu.data[TCCR0B] = 0x01;
    cpu.data[OCR0A] = 2;
    cpu.run_cycles(2);
    assert_eq!(cpu.data[TCNT0], 2);
    assert_eq!(cpu.data[TIFR0] & OCFA, 0);
    cpu.run_cycles(1);
    assert_eq!(cpu.data[TCNT0], 3);
    assert_eq!(cpu.data[TIFR0] & OCFA, OCFA);
}

#[test]
fn tifr_is_write_one_to_clear() {
    let source = "\
        LDI r16, 0x02
        STS 0x35, r16   ; clear OCF0A only
        STS 0x36, r16   ; clear OCF1A only
        STS 0x37, r16   ; clear OCF2A only
        LDI r17, 0x00
        STS 0x35, r17   ; writing zero clears nothing
        LDI r18, 0x05
        STS 0x35, r18   ; clear TOV0 and OCF0B
loop:   RJMP loop
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TIFR0] = 0x07;
    cpu.data[TIFR1] = 0x07;
    cpu.data[TIFR2] = 0x07;
    cpu.run_cycles(7); // LDI + three STS
    assert_eq!(cpu.data[TIFR0], 0x05, "only bit 1 cleared");
    assert_eq!(cpu.data[TIFR1], 0x05);
    assert_eq!(cpu.data[TIFR2], 0x05);

    cpu.data[TIFR0] = 0x07;
    cpu.run_cycles(1); // LDI r17, 0x00
    cpu.run_cycles(2); // STS 0x35, r17
    assert_eq!(cpu.data[TIFR0], 0x07, "writing zero leaves flags set");
    cpu.run_cycles(1); // LDI r18, 0x05
    cpu.run_cycles(2); // STS 0x35, r18
    assert_eq!(cpu.data[TIFR0], 0x02, "writing 0x05 cleared bits 0 and 2");

    // SBI/CBI write the whole read-modify-write byte through the same hook,
    // so on TIFR they clear every flag that is set in that byte.
    let mut cpu = Cpu::new(words("CBI 0x15, 1\nloop: RJMP loop\n"));
    cpu.data[TIFR0] = 0x07;
    cpu.run_cycles(1);
    assert_eq!(cpu.data[TIFR0], 0x02, "reference RMW clears the other flags");
}

// -- interrupts ------------------------------------------------------------

#[test]
fn a_timer0_overflow_interrupt_calls_the_vector() {
    let source = "\
        SEI
loop:   RJMP loop
        _LOC 64         ; vector 16 (Timer0 overflow), word 32
        LDI r16, 1
        STS 0x0100, r16
        RETI
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TCCR0B] = 0x01;
    cpu.data[TCNT0] = 0xfe;
    cpu.data[TIMSK0] = TOV;

    let ran = cpu.run_cycles(100);
    assert_eq!(ran.cycles, 100);
    assert_eq!(cpu.data[16], 1, "the ISR ran");
    assert_eq!(cpu.data[0x0100], 1, "the ISR stored its mark");
    assert_eq!(cpu.data[TIFR0] & TOV, 0, "vector entry cleared TOV0");
    assert_eq!(cpu.data[SREG] & 0x80, 0x80, "RETI set I");
    assert_eq!(data16(&cpu, 93), 0x08ff, "the stack pointer was restored");
    assert!(!cpu.sleeping());
}

#[test]
fn the_instruction_after_sei_runs_before_the_interrupt() {
    // The CLI is the instruction after SEI, so it executes before the pending
    // interrupt; it clears I and the interrupt is never taken.
    let source = "\
        SEI
        CLI
loop:   RJMP loop
        _LOC 64
        LDI r16, 1
        STS 0x0100, r16
        RETI
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TIFR0] = TOV;
    cpu.data[TIMSK0] = TOV;

    cpu.run_cycles(40);
    assert_eq!(cpu.data[0x0100], 0, "CLI ran before the interrupt");
    assert_eq!(cpu.data[TIFR0] & TOV, TOV, "the flag is still pending");
    assert_eq!(cpu.data[SREG] & 0x80, 0, "I is clear");
}

#[test]
fn a_pending_interrupt_is_taken_after_the_instruction_following_sei() {
    let source = "\
        SEI
        NOP
loop:   RJMP loop
        _LOC 64
        LDI r16, 1
        STS 0x0100, r16
        RETI
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TIFR0] = TOV;
    cpu.data[TIMSK0] = TOV;
    cpu.data[TCCR0B] = 0x01; // count entry cycles as well
    cpu.data[TCNT0] = 0;

    let sei = cpu.run_cycles(1);
    assert_eq!(sei.cycles, 1);
    assert_eq!(cpu.pc, 1, "SEI ran; the interrupt is delayed one instruction");

    let nop = cpu.run_cycles(1);
    assert_eq!(nop.cycles, 1);
    assert_eq!(cpu.pc, 2);

    let entry = cpu.run_cycles(1);
    assert_eq!(entry.cycles, 4, "interrupt entry costs four cycles");
    assert_eq!(cpu.pc, 32, "vector 16 sits at word 32");
    assert_eq!(cpu.data[SREG] & 0x80, 0, "entry cleared I");
    assert_eq!(data16(&cpu, 93), 0x08fd, "two return-address bytes pushed");
    assert_eq!(cpu.data[0x08ff], 2, "return address low byte");
    assert_eq!(cpu.data[0x08fe], 0, "return address high byte");
    assert_eq!(cpu.data[TIFR0] & TOV, 0, "entry cleared TOV0");
    assert_eq!(cpu.data[TCNT0], 6, "SEI, NOP and four entry cycles counted");

    cpu.run_cycles(7); // LDI, STS, RETI
    assert_eq!(cpu.data[0x0100], 1);
    assert_eq!(cpu.pc, 2, "RETI returned to the loop");
    assert_eq!(cpu.data[SREG] & 0x80, 0x80, "RETI set I");
}

#[test]
fn lowest_vector_wins_and_both_handlers_run() {
    let source = "\
        SEI
loop:   RJMP loop
        _LOC 28         ; vector 7 (Timer2 compare A), word 14
        LDI r16, 7
        STS 0x0100, r16
        RETI
        _LOC 64         ; vector 16 (Timer0 overflow), word 32
        LDI r17, 16
        STS 0x0101, r17
        RETI
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TIFR2] = OCFA;
    cpu.data[TIMSK2] = OCFA;
    cpu.data[TIFR0] = TOV;
    cpu.data[TIMSK0] = TOV;

    cpu.run_cycles(1); // SEI
    cpu.run_cycles(2); // the delayed RJMP runs before an interrupt
    let first = cpu.run_cycles(1);
    assert_eq!(first.cycles, 4);
    assert_eq!(cpu.pc, 14, "vector 7 beat vector 16");
    assert_eq!(cpu.data[TIFR2] & OCFA, 0, "vector 7's flag was cleared");
    assert_eq!(cpu.data[TIFR0] & TOV, TOV, "vector 16 is still pending");

    cpu.run_cycles(7); // vector 7 handler
    assert_eq!(cpu.data[0x0100], 7);
    assert_eq!(cpu.data[SREG] & 0x80, 0x80, "RETI set I");

    cpu.run_cycles(2); // the delayed RJMP runs again
    cpu.run_cycles(1); // vector 16 entry
    assert_eq!(cpu.pc, 32);
    assert_eq!(cpu.data[TIFR0] & TOV, 0);
    cpu.run_cycles(7);
    assert_eq!(cpu.data[0x0101], 16);
    assert_eq!(cpu.pc, 1);
}

#[test]
fn timer2_compare_match_interrupts_through_vector_seven() {
    let source = "\
        SEI
loop:   RJMP loop
        _LOC 28         ; vector 7 (Timer2 compare A)
        LDI r16, 7
        STS 0x0100, r16
        RETI
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TCCR2B] = 0x01;
    cpu.data[TCNT2] = 0;
    cpu.data[OCR2A] = 2;
    cpu.data[TIMSK2] = OCFA;

    cpu.run_cycles(100);
    assert_eq!(cpu.data[0x0100], 7);
    assert_eq!(cpu.data[TIFR2] & OCFA, 0);
    assert_eq!(cpu.data[SREG] & 0x80, 0x80);
}

#[test]
fn a_disabled_flag_is_pending_but_not_taken() {
    let source = "\
        SEI
loop:   RJMP loop
        _LOC 64
        LDI r16, 1
        STS 0x0100, r16
        RETI
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TIFR0] = TOV;
    cpu.data[TIMSK0] = 0; // TOIE0 clear

    cpu.run_cycles(40);
    assert_eq!(cpu.data[0x0100], 0, "TIMSK0 masked the interrupt");
    assert_eq!(cpu.data[TIFR0] & TOV, TOV, "the flag stays set");
    assert_eq!(cpu.data[SREG] & 0x80, 0x80, "I stayed set");

    cpu.data[TIMSK0] = TOV;
    let entry = cpu.run_cycles(1);
    assert_eq!(entry.cycles, 4);
    assert_eq!(cpu.pc, 32, "enabling TIMSK0 let the pending interrupt in");
    assert_eq!(cpu.data[TIFR0] & TOV, 0);
}

// -- sleep -----------------------------------------------------------------

#[test]
fn a_timer_wakes_the_core_from_sleep() {
    let source = "\
        SEI
        SLEEP
loop:   RJMP loop
        _LOC 64
        LDI r16, 1
        STS 0x0100, r16
        RETI
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TCCR0B] = 0x01;
    cpu.data[TCNT0] = 0xfe;
    cpu.data[TIMSK0] = TOV;
    cpu.data[SMCR] = 0x01; // sleep enable, idle mode

    cpu.run_cycles(500);
    assert_eq!(cpu.data[0x0100], 1, "the overflow interrupted the sleep");
    assert!(!cpu.sleeping(), "the core is awake");
    assert_eq!(cpu.sleep_mode(), 0, "idle mode");
    assert_eq!(cpu.wake_cycles(), 4, "idle mode has the short wake-up");
}

#[test]
fn sleep_modes_choose_which_peripherals_keep_running() {
    // Power-down stops the system clock, so a running timer cannot advance or
    // wake the core.
    let source = "\
        SEI
        SLEEP
loop:   RJMP loop
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TCCR0B] = 0x01;
    cpu.data[TCNT0] = 0;
    cpu.data[TIMSK0] = TOV;
    cpu.data[SMCR] = 0x05; // sleep enable | power-down

    assert_eq!(cpu.sleep_mode(), 2);
    assert_eq!(cpu.wake_cycles(), 16);
    let stopped = cpu.run_cycles(2_000);
    assert_eq!(stopped.cycles, 2, "SEI and SLEEP are the only cycles");
    assert!(cpu.is_idle(), "no clocked interrupt can wake power-down");
    assert!(cpu.sleeping());
    assert_eq!(cpu.data[TCNT0], 2, "only the two instructions ticked it");

    let frozen = cpu.data[TCNT0];
    let again = cpu.run_cycles(2_000);
    assert_eq!(again.cycles, 0);
    assert_eq!(cpu.data[TCNT0], frozen, "the timer is frozen in power-down");

    // Idle keeps the peripherals clocked, so the same timer wakes the core
    // after the shorter wake-up delay.
    let source = "\
        SEI
        SLEEP
loop:   RJMP loop
        _LOC 64
        LDI r16, 1
        STS 0x0100, r16
        RETI
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TCCR0B] = 0x01;
    cpu.data[TCNT0] = 0xfe;
    cpu.data[TIMSK0] = TOV;
    cpu.data[SMCR] = 0x01; // sleep enable | idle

    assert_eq!(cpu.sleep_mode(), 0);
    assert_eq!(cpu.wake_cycles(), 4);
    cpu.run_cycles(500);
    assert_eq!(cpu.data[0x0100], 1, "the timer woke the core from idle");
    assert!(!cpu.sleeping());
}

#[test]
fn sleep_without_sleep_enable_is_a_one_cycle_no_op() {
    let source = "\
        SLEEP
        LDI r16, 1
loop:   RJMP loop
";
    let mut cpu = Cpu::new(words(source));

    let sleep = cpu.run_cycles(1);
    assert_eq!(sleep.cycles, 1, "SLEEP still costs a cycle");
    assert_eq!(cpu.pc, 1, "execution continued");
    assert!(!cpu.sleeping(), "SE is clear, so the core did not sleep");

    cpu.run_cycles(1);
    assert_eq!(cpu.data[16], 1, "the next instruction ran");
}

#[test]
fn idle_sleep_wakes_after_four_cycles_and_sixteen_for_power_down() {
    // A pending interrupt already set while the core sleeps in idle mode:
    // four wake cycles, then four cycles of interrupt entry.
    let source = "\
        SEI
        SLEEP
loop:   RJMP loop
        _LOC 64
        LDI r16, 1
        STS 0x0100, r16
        RETI
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TCCR0B] = 0x01;
    cpu.data[TCNT0] = 0;
    cpu.data[TIFR0] = TOV;
    cpu.data[TIMSK0] = TOV;
    cpu.data[SMCR] = 0x01; // sleep enable | idle

    cpu.run_cycles(1); // SEI
    let sleep = cpu.run_cycles(1); // SLEEP is the delayed instruction
    assert_eq!(sleep.cycles, 1);
    assert!(cpu.sleeping());

    let wake = cpu.run_cycles(1);
    assert_eq!(wake.cycles, 8, "four wake cycles plus four entry cycles");
    assert_eq!(cpu.cycles, 10);
    assert_eq!(cpu.pc, 32, "awake and vectored to Timer0 overflow");
    assert!(!cpu.sleeping());
    assert_eq!(cpu.data[TIFR0] & TOV, 0);

    // Every mode's wake-up cost, from the datasheet: idle, ADC noise
    // reduction, standby and extended standby wake in four cycles; power-down
    // and power-save pay the oscillator start-up.
    for (mode, expected) in [(0, 4), (1, 4), (2, 16), (3, 16), (4, 16), (5, 16), (6, 4), (7, 4)] {
        cpu.data[SMCR] = 0x01 | (mode << 1);
        assert_eq!(cpu.sleep_mode(), mode);
        assert_eq!(cpu.wake_cycles(), expected, "mode {mode}");
    }
}

#[test]
fn sleeping_with_interrupts_disabled_is_idle() {
    let source = "\
        CLI
        SLEEP
        LDI r16, 1
loop:   RJMP loop
        _LOC 64
        LDI r16, 1
        STS 0x0100, r16
        RETI
";
    let mut cpu = Cpu::new(words(source));
    cpu.data[TCCR0B] = 0x01;
    cpu.data[TCNT0] = 0;
    cpu.data[TIMSK0] = TOV;
    cpu.data[SMCR] = 0x01; // sleep enable | idle

    cpu.run_cycles(2); // CLI, SLEEP
    assert!(cpu.sleeping());
    assert!(cpu.is_idle(), "I is clear, so no interrupt can wake the core");
    let stopped = cpu.run_cycles(100);
    assert_eq!(stopped.cycles, 0, "an interrupt-disabled sleep burns no cycles");
    assert_eq!(cpu.data[16], 0, "the instruction after SLEEP did not run");
    assert_eq!(cpu.data[0x0100], 0, "no handler ran");
}
