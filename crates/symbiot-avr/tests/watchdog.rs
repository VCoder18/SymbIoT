//! The ATmega328P watchdog timer: reset defaults, the four-cycle change
//! window, protected prescaler bits, exact timeout deadlines across WDP
//! settings, interrupt and reset modes, the combined mode, `WDR` servicing,
//! `MCUSR.WDRF` and operation in every sleep mode.

use symbiot_avr::{assemble, Cpu};

// Data-space addresses (datasheet I/O address + 0x20).
const MCUSR: usize = 0x54;
const WDTCSR: usize = 0x60;
const SMCR: usize = 0x53;
const SPCR: usize = 0x4c;

const WDIF: u8 = 0x80;
const WDIE: u8 = 0x40;
const WDP3: u8 = 0x20;
const WDE: u8 = 0x08;
const WDRF: u8 = 0x08;
const WDCE: u8 = 0x10;

/// 2 048 watchdog cycles of 125 CPU cycles each (16 MHz / 128 kHz).
const TIMEOUT_CYCLES: u64 = 2048 * 125;

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

/// A linear program that tracks the cycle at which each register write hook
/// runs, so timeouts and windows can be checked one cycle either side.
struct Program {
    source: String,
    cycles: u64,
}

impl Program {
    fn new() -> Self {
        Self {
            source: String::new(),
            cycles: 0,
        }
    }

    fn op(&mut self, text: &str, cycles: u64) {
        self.source.push_str(text);
        self.cycles += cycles;
    }

    fn write(&mut self, addr: usize, value: u8) -> u64 {
        self.source.push_str(&format!(
            "        LDI r16, 0x{value:02x}\n        STS 0x{addr:04x}, r16\n"
        ));
        let hook = self.cycles + 1;
        self.cycles += 3;
        hook
    }

    fn nops(&mut self, count: usize) {
        for _ in 0..count {
            self.source.push_str("        NOP\n");
        }
        self.cycles += count as u64;
    }

    fn spin(&mut self) {
        self.source.push_str("loop:   RJMP loop\n");
        self.cycles += 2;
    }

    fn raw(&mut self, text: &str) {
        self.source.push_str(text);
    }

    fn finish(self) -> Vec<u16> {
        words(&self.source)
    }
}

#[test]
fn the_watchdog_defaults_to_off() {
    // Arrange / Act
    let mut cpu = Cpu::new(words("loop:   RJMP loop"));

    // Assert: registers reset to zero and nothing happens over a full period.
    assert_eq!(cpu.data[WDTCSR], 0);
    assert_eq!(cpu.data[MCUSR], 0);
    cpu.run_cycles(TIMEOUT_CYCLES + 1000);
    assert_eq!(cpu.data[MCUSR] & WDRF, 0, "a disabled watchdog never resets");
    assert!(!cpu.take_watchdog_reset());
}

#[test]
fn the_arming_write_only_opens_the_change_window() {
    // Arrange
    let mut p = Program::new();
    let arm = p.write(WDTCSR, WDCE | WDE);
    p.spin();
    let mut cpu = Cpu::new(p.finish());

    // Act: run past a whole timeout with only the arming write performed.
    cpu.run_cycles(arm + TIMEOUT_CYCLES + 100);

    // Assert: WDCE and WDE are not stored by that write, so the watchdog
    // never enabled.
    assert_eq!(cpu.data[WDTCSR], 0);
    assert_eq!(cpu.data[MCUSR] & WDRF, 0);
    assert!(!cpu.take_watchdog_reset());
}

#[test]
fn a_direct_enable_write_is_ignored() {
    // Arrange
    let mut p = Program::new();
    p.write(WDTCSR, WDE | 0x07);
    p.spin();
    let mut cpu = Cpu::new(p.finish());

    // Act: the protected WDE and WDP bits are stripped outside a window.
    cpu.run_cycles(TIMEOUT_CYCLES + 100);

    // Assert
    assert_eq!(cpu.data[WDTCSR], 0);
    assert_eq!(cpu.data[MCUSR] & WDRF, 0);
    assert!(!cpu.take_watchdog_reset());
}

#[test]
fn the_next_write_is_accepted_when_it_lands_inside_the_window() {
    // Arrange: the second store's hook is three cycles after the arm hook.
    let mut p = Program::new();
    let arm = p.write(WDTCSR, WDCE | WDE);
    let enable = p.write(WDTCSR, WDE | WDP3);
    assert_eq!(enable - arm, 3);
    p.spin();
    let mut cpu = Cpu::new(p.finish());

    // Act
    cpu.run_cycles(enable + 2);

    // Assert: WDE and WDP3 are stored; WDCE is not.
    assert_eq!(cpu.data[WDTCSR], WDE | WDP3);
}

#[test]
fn the_window_expires_at_four_cycles() {
    // Arrange: one NOP puts the second store's hook four cycles after the
    // arm hook, on the expired side of the boundary.
    let mut p = Program::new();
    let arm = p.write(WDTCSR, WDCE | WDE);
    p.nops(1);
    let late = p.write(WDTCSR, WDE);
    assert_eq!(late - arm, 4);
    p.spin();
    let mut cpu = Cpu::new(p.finish());

    // Act
    cpu.run_cycles(TIMEOUT_CYCLES + 100);

    // Assert
    assert_eq!(cpu.data[WDTCSR], 0);
    assert_eq!(cpu.data[MCUSR] & WDRF, 0);
    assert!(!cpu.take_watchdog_reset());
}

#[test]
fn writes_outside_the_window_preserve_the_protected_bits() {
    // Arrange: arm, enable WDE inside the window, then make two writes
    // outside it trying to clear WDE and to set WDP bits.
    let mut p = Program::new();
    p.write(WDTCSR, WDCE | WDE);
    p.write(WDTCSR, WDE);
    p.write(WDTCSR, 0x00);
    let change = p.write(WDTCSR, WDE | 0x07);
    p.spin();
    let mut cpu = Cpu::new(p.finish());

    // Act
    cpu.run_cycles(change + 2);

    // Assert
    assert_eq!(
        cpu.data[WDTCSR], WDE,
        "WDE stayed set and the WDP bits stayed clear"
    );
}

#[test]
fn the_default_prescaler_times_out_at_exactly_256000_cycles() {
    // Arrange: arm at cycle 1, enable WDE at cycle 4.
    let mut p = Program::new();
    p.write(WDTCSR, WDCE | WDE);
    let enable = p.write(WDTCSR, WDE);
    p.spin();
    let deadline = enable + TIMEOUT_CYCLES;
    let mut cpu = Cpu::new(p.finish());

    // Act: stop one instruction (two cycles) before the deadline, then step
    // onto it.
    cpu.run_cycles(deadline - 2);
    let before = (
        cpu.cycles,
        cpu.data[MCUSR] & WDRF,
        cpu.take_watchdog_reset(),
    );
    cpu.run_cycles(2);
    let after = (
        cpu.cycles,
        cpu.data[MCUSR] & WDRF,
        cpu.data[WDTCSR],
        cpu.take_watchdog_reset(),
    );

    // Assert
    assert_eq!(before, (deadline - 2, 0, false));
    assert_eq!(after, (deadline, WDRF, 0, true));
}

#[test]
fn the_wdp_bits_scale_the_timeout_period() {
    // Arrange: WDP = 1 doubles the minimum period to 512 000 cycles.
    let mut p = Program::new();
    p.write(WDTCSR, WDCE | WDE);
    let enable = p.write(WDTCSR, WDE | 0x01);
    p.spin();
    let deadline = enable + 2 * TIMEOUT_CYCLES;
    let mut cpu = Cpu::new(p.finish());

    // Act
    cpu.run_cycles(deadline - 2);
    let before = (
        cpu.data[MCUSR] & WDRF,
        cpu.take_watchdog_reset(),
        cpu.data[WDTCSR],
    );
    cpu.run_cycles(2);

    // Assert
    assert_eq!(before, (0, false, WDE | 0x01));
    assert_eq!(cpu.cycles, deadline);
    assert_eq!(cpu.data[MCUSR] & WDRF, WDRF);
    assert_eq!(cpu.data[WDTCSR], 0);
    assert!(cpu.take_watchdog_reset());
}

#[test]
fn wdif_reads_back_and_clears_when_written_with_one() {
    // Arrange: enable WDIE only with interrupts masked, so the first timeout
    // latches WDIF without vectoring. The program polls for it, records the
    // register, writes 1 to WDIF while keeping WDIE, and records it again.
    let mut p = Program::new();
    p.write(WDTCSR, WDCE | WDE);
    let enable = p.write(WDTCSR, WDIE);
    p.raw(
        "\
poll:   LDS r17, 0x0060
        ANDI r17, 0x80
        BREQ poll
        LDS r18, 0x0060
        STS 0x014f, r18
        LDI r16, 0xc0
        STS 0x0060, r16
        LDS r18, 0x0060
        STS 0x0150, r18
done:   RJMP done
",
    );
    let mut cpu = Cpu::new(p.finish());

    // Act
    cpu.run_cycles(enable + TIMEOUT_CYCLES + 300);

    // Assert
    assert_eq!(cpu.data[0x014f], WDIF | WDIE, "WDIF reads set");
    assert_eq!(cpu.data[0x0150], WDIE, "writing 1 to WDIF cleared it");
    assert_eq!(cpu.data[WDTCSR], WDIE);
    assert_eq!(cpu.data[MCUSR] & WDRF, 0);
    assert!(!cpu.take_watchdog_reset());
}

#[test]
fn an_interrupt_timeout_vectors_through_byte_24_and_acknowledges() {
    // Arrange
    let mut p = Program::new();
    p.op("        SEI\n", 1);
    p.write(WDTCSR, WDCE | WDE);
    let enable = p.write(WDTCSR, WDIE);
    p.spin();
    p.raw(
        "\
        _LOC 24             ; vector 6: watchdog timeout
        LDI r17, 0x5a
        STS 0x0150, r17
        LDS r18, 0x0060
        STS 0x0151, r18
        LDI r16, 0x00
        STS 0x0060, r16
        RETI
",
    );
    let mut cpu = Cpu::new(p.finish());

    // Act
    cpu.run_cycles(enable + TIMEOUT_CYCLES + 60);

    // Assert
    assert_eq!(cpu.data[0x0150], 0x5a, "the vector 6 handler ran");
    assert_eq!(cpu.data[0x0151], WDIE, "acknowledge cleared WDIF, WDIE stayed");
    assert_eq!(cpu.data[WDTCSR], 0, "the handler disabled the watchdog");
    assert_eq!(cpu.data[MCUSR] & WDRF, 0);
    assert!(!cpu.take_watchdog_reset());
}

#[test]
fn reset_mode_resets_the_core_and_sets_mcusr_wdrf() {
    // Arrange: dirty some state the reset must restore, mark SRAM, set PORF
    // in MCUSR, then enable WDE only.
    let mut p = Program::new();
    p.write(0x0150, 0xab);
    p.write(0x005d, 0x34); // SPL
    p.write(0x005e, 0x07); // SPH
    p.write(SPCR, 0x50); // SPE | MSTR
    p.write(MCUSR, 0x01); // PORF
    p.write(WDTCSR, WDCE | WDE);
    let enable = p.write(WDTCSR, WDE);
    p.spin();
    let mut cpu = Cpu::new(p.finish());

    // Act: step one cycle at a time and stop on the resetting step.
    for _ in 0..(enable + TIMEOUT_CYCLES + 10_000) {
        cpu.run_cycles(1);
        if cpu.data[MCUSR] & WDRF != 0 {
            break;
        }
    }

    // Assert
    assert_eq!(cpu.data[MCUSR], 0x09, "WDRF is set and PORF is kept");
    assert_eq!(cpu.data[0x0150], 0xab, "SRAM survives the reset");
    assert_eq!(cpu.data[0x5d], 0xff, "SPL returns to the top of SRAM");
    assert_eq!(cpu.data[0x5e], 0x08, "SPH returns to the top of SRAM");
    assert_eq!(cpu.data[SPCR], 0, "peripherals reset too");
    assert_eq!(cpu.data[WDTCSR], 0);
    assert_eq!(cpu.pc, 0);
    assert!(!cpu.sleeping());
    assert!(cpu.take_watchdog_reset());
}

#[test]
fn combined_mode_interrupts_then_resets_on_the_next_timeout() {
    // Arrange: WDE | WDIE, with a handler that counts entries and records
    // the control register it sees.
    let mut p = Program::new();
    p.op("        SEI\n", 1);
    p.write(WDTCSR, WDCE | WDE);
    let enable = p.write(WDTCSR, WDE | WDIE);
    p.spin();
    p.raw(
        "\
        _LOC 24             ; vector 6: watchdog timeout
        LDS r17, 0x0060
        STS 0x0150, r17
        LDS r18, 0x0151
        INC r18
        STS 0x0151, r18
        RETI
",
    );
    let first = enable + TIMEOUT_CYCLES;
    let second = first + TIMEOUT_CYCLES;
    let mut cpu = Cpu::new(p.finish());

    // Act: after the first timeout the interrupt ran and WDIE is clear.
    cpu.run_cycles(first + 100);
    let after_first = (
        cpu.data[0x0150],
        cpu.data[0x0151],
        cpu.data[WDTCSR],
        cpu.data[MCUSR] & WDRF,
        cpu.take_watchdog_reset(),
    );
    if cpu.cycles < second - 100 {
        cpu.run_cycles(second - 100 - cpu.cycles);
    }
    let before_second = (cpu.data[MCUSR] & WDRF, cpu.take_watchdog_reset());
    for _ in 0..1000 {
        cpu.run_cycles(1);
        if cpu.data[MCUSR] & WDRF != 0 {
            break;
        }
    }

    // Assert
    assert_eq!(after_first, (WDE, 1, WDE, 0, false), "first timeout interrupts");
    assert_eq!(before_second, (0, false), "no reset before the second timeout");
    assert_eq!(cpu.data[MCUSR] & WDRF, WDRF, "second timeout resets");
    assert_eq!(cpu.data[WDTCSR], 0);
    assert!(cpu.take_watchdog_reset());
}

#[test]
fn wdr_services_the_timeout_and_keeps_the_existing_latch() {
    // Arrange: enable WDE, then execute WDR in a tight loop for three
    // timeout periods.
    let mut p = Program::new();
    p.write(WDTCSR, WDCE | WDE);
    let enable = p.write(WDTCSR, WDE);
    p.raw("spin:   WDR\n        RJMP spin\n");
    let mut cpu = Cpu::new(p.finish());

    // Act
    cpu.run_cycles(enable + 3 * TIMEOUT_CYCLES);

    // Assert
    assert_eq!(cpu.data[MCUSR] & WDRF, 0, "WDR restarted the timeout each pass");
    assert_eq!(cpu.data[WDTCSR], WDE);
    assert!(cpu.take_watchdog_reset(), "WDR still raises the existing latch");
}

#[test]
fn the_watchdog_runs_in_every_sleep_mode_and_wakes_through_its_interrupt() {
    // Arrange / Act / Assert: one fresh core per defined sleep mode.
    for mode in [0u8, 1, 2, 3, 6, 7] {
        let mut p = Program::new();
        p.write(SMCR, 0x01 | (mode << 1));
        p.op("        SEI\n", 1);
        p.write(WDTCSR, WDCE | WDE);
        let enable = p.write(WDTCSR, WDIE);
        p.op("        SLEEP\n", 1);
        p.raw(
            "\
        RJMP resume
        _LOC 24             ; vector 6: watchdog timeout
        RJMP handler
resume: LDI r18, 0x77
        STS 0x0151, r18
spin:   RJMP spin
        _LOC 64
handler: LDI r17, 0x5a
        STS 0x0150, r17
        LDI r16, 0x00
        STS 0x0060, r16
        RETI
",
        );
        let deadline = enable + TIMEOUT_CYCLES;
        let mut cpu = Cpu::new(p.finish());
        cpu.run_cycles(1000);
        let asleep = (
            cpu.sleeping(),
            cpu.is_idle(),
            cpu.data[0x0150],
            cpu.data[0x0151],
        );
        cpu.run_cycles(deadline + 200 - cpu.cycles);

        assert_eq!(
            asleep,
            (true, false, 0, 0),
            "mode {mode}: asleep but not idle while the watchdog is running"
        );
        assert_eq!(cpu.data[0x0150], 0x5a, "mode {mode}: handler ran");
        assert_eq!(cpu.data[0x0151], 0x77, "mode {mode}: resumed after SLEEP");
        assert_eq!(cpu.data[WDTCSR], 0, "mode {mode}: handler disabled it");
        assert_eq!(cpu.data[MCUSR] & WDRF, 0, "mode {mode}: no reset");
        assert!(!cpu.sleeping(), "mode {mode}: wake cleared sleep");
    }
}

#[test]
fn a_reset_only_watchdog_ends_power_down_by_resetting() {
    // Arrange: power-down with sleep enabled, WDE only (no interrupt), and
    // `I` set so the core does not treat the sleep as idle.
    let mut p = Program::new();
    p.write(SMCR, 0x01 | (2 << 1)); // power-down + SE
    p.write(WDTCSR, WDCE | WDE);
    let enable = p.write(WDTCSR, WDE);
    p.op("        SEI\n", 1);
    p.op("        SLEEP\n", 1);
    p.spin();
    let mut cpu = Cpu::new(p.finish());
    cpu.run_cycles(20);
    let asleep = (cpu.sleeping(), cpu.is_idle());

    // Act
    for _ in 0..300_000 {
        cpu.run_cycles(1);
        if cpu.data[MCUSR] & WDRF != 0 {
            break;
        }
    }

    // Assert
    assert_eq!(asleep, (true, false), "the reset-only watchdog is not idle");
    assert!(cpu.cycles >= enable + TIMEOUT_CYCLES);
    assert_eq!(cpu.data[MCUSR] & WDRF, WDRF);
    assert_eq!(cpu.data[WDTCSR], 0);
    assert_eq!(cpu.pc, 0);
    assert!(!cpu.sleeping());
    assert!(cpu.take_watchdog_reset());
}
