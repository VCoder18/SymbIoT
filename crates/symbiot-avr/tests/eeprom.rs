//! The ATmega328P EEPROM: reset defaults, the 1 KiB array, 10-bit address
//! masking, immediate reads, two-step write protection, the 54 400-cycle
//! write time, the ready interrupt and completion in every sleep mode.

use symbiot_avr::{assemble, Cpu};

// Data-space addresses (datasheet I/O address + 0x20).
const EECR: usize = 0x3f;
const EEDR: usize = 0x40;
const EEARL: usize = 0x41;
const EEARH: usize = 0x42;

const EEPE: u8 = 0x02;
const EEMPE: u8 = 0x04;

const WRITE_CYCLES: u64 = 54_400;

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

/// A linear program that tracks the cycle at which each register write hook
/// runs, so write-protection windows and the write deadline can be checked
/// one cycle either side.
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

    fn finish(self) -> Vec<u16> {
        words(&self.source)
    }
}

#[test]
fn the_array_starts_erased_to_ff_and_a_host_can_preload_it() {
    // Arrange
    let mut cpu = Cpu::new(words("loop: RJMP loop"));

    // Assert: 1 KiB erased
    assert_eq!(cpu.eeprom_memory().len(), 1024);
    assert!(cpu.eeprom_memory().iter().all(|&byte| byte == 0xff));

    // Act
    cpu.eeprom_memory_mut()[0x2a5] = 0x3c;

    // Assert
    assert_eq!(cpu.eeprom_memory()[0x2a5], 0x3c);
}

#[test]
fn reset_clears_the_registers_and_keeps_stored_bytes() {
    // Arrange: complete one write with EERIE | EEMPE | EEPE in a single
    // store, then check the byte landed before resetting.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x10
        STS 0x41, r16       ; EEARL = 0x10
        LDI r16, 0x33
        STS 0x40, r16       ; EEDR = 0x33
        LDI r16, 0x0e       ; EERIE | EEMPE | EEPE
        STS 0x3F, r16
loop:   RJMP loop
",
    ));
    cpu.run_cycles(60_000);
    assert_eq!(cpu.eeprom_memory()[0x10], 0x33);
    assert_eq!(cpu.data[EECR], 0x08, "write done, EERIE stored");

    // Act
    cpu.reset();

    // Assert
    for (name, addr) in [("EECR", EECR), ("EEDR", EEDR), ("EEARL", EEARL), ("EEARH", EEARH)] {
        assert_eq!(cpu.data[addr], 0, "{name} resets to zero");
    }
    assert_eq!(cpu.eeprom_memory()[0x10], 0x33, "the array survives a reset");
}

#[test]
fn eear_keeps_ten_bits_and_reads_the_masked_byte() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0xff
        STS 0x42, r16       ; EEARH keeps only the low two bits
        STS 0x41, r16       ; EEARL = 0xff -> 0x3ff
        LDS r17, 0x42
        STS 0x0100, r17
        LDS r17, 0x41
        STS 0x0101, r17
        LDI r16, 0x01
        STS 0x3F, r16       ; EERE: read byte 0x3ff
        LDS r17, 0x40
        STS 0x0102, r17
        LDS r17, 0x3F
        STS 0x0103, r17
loop:   RJMP loop
",
    ));
    cpu.eeprom_memory_mut()[0x3ff] = 0xab;

    // Act
    cpu.run_cycles(60);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x03, "EEARH is masked to two bits");
    assert_eq!(cpu.data[0x0101], 0xff);
    assert_eq!(cpu.data[0x0102], 0xab);
    assert_eq!(cpu.data[0x0103], 0x00, "EERE self-clears and is not stored");
}

#[test]
fn a_read_loads_eedr_immediately_and_the_strobe_self_clears() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x01
        STS 0x42, r16       ; EEARH = 1
        LDI r16, 0x23
        STS 0x41, r16       ; EEARL = 0x23 -> 0x123
        LDI r16, 0x01
        STS 0x3F, r16       ; EERE
        LDS r17, 0x40
        STS 0x0100, r17
        LDS r17, 0x3F
        STS 0x0101, r17
loop:   RJMP loop
",
    ));
    cpu.eeprom_memory_mut()[0x123] = 0x5c;

    // Act
    cpu.run_cycles(30);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x5c, "EEDR holds the byte at once");
    assert_eq!(cpu.data[0x0101], 0x00, "EERE does not read back set");
}

#[test]
fn eepe_without_eempe_is_ignored() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x20
        STS 0x41, r16
        LDI r16, 0x77
        STS 0x40, r16
        LDI r16, 0x02       ; EEPE without a preceding EEMPE
        STS 0x3F, r16
        LDS r17, 0x3F
        STS 0x0100, r17
loop:   RJMP loop
",
    ));

    // Act
    cpu.run_cycles(60_000);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x00, "EEPE did not stay set");
    assert_eq!(cpu.eeprom_memory()[0x20], 0xff, "memory stayed erased");
}

#[test]
fn an_armed_write_is_busy_for_exactly_54400_cycles() {
    // Arrange: arm with EEMPE, then write EEPE on the next store; the
    // trigger hook is four cycles after the arm hook.
    let mut p = Program::new();
    p.write(EEARL, 0x20);
    p.write(EEDR, 0x77);
    p.write(EECR, EEMPE);
    let trigger = p.write(EECR, EEPE);
    let program = p.finish();
    let mut cpu = Cpu::new(program);

    // Act: the store finishes at cycle 12 with the write in progress.
    cpu.run_cycles(12);
    let busy = cpu.data[EECR] & EEPE;
    cpu.run_cycles(trigger + WRITE_CYCLES - 1 - 12);
    let before = (cpu.data[EECR] & EEPE, cpu.eeprom_memory()[0x20]);
    cpu.run_cycles(1);
    let after = (cpu.data[EECR] & EEPE, cpu.eeprom_memory()[0x20]);

    // Assert
    assert_ne!(busy, 0, "EEPE reads set while writing");
    assert_eq!(before, (EEPE, 0xff), "still busy one cycle before completion");
    assert_eq!(after, (0, 0x77), "word lands exactly at 54 400 cycles");
}

#[test]
fn the_arm_window_closes_after_four_cycles() {
    // Arrange: arm, let one NOP pass so the next store's hook is five
    // cycles after the arm hook, then write EEPE.
    let mut p = Program::new();
    p.write(EEARL, 0x21);
    p.write(EEDR, 0x88);
    let arm = p.write(EECR, EEMPE);
    p.nops(1);
    let trigger = p.write(EECR, EEPE);
    let program = p.finish();
    assert_eq!(trigger - arm, 4, "the trigger hook lands on the window boundary");
    let mut cpu = Cpu::new(program);

    // Act
    cpu.run_cycles(60_000);

    // Assert
    assert_eq!(cpu.data[EECR], 0x00, "EEPE was not latched");
    assert_eq!(cpu.eeprom_memory()[0x21], 0xff, "no write started");
}

#[test]
fn the_ready_interrupt_vectors_through_byte_88_and_acknowledges() {
    // Arrange: EERIE set before the write starts; the handler counts entries.
    let mut cpu = Cpu::new(words(
        "\
        SEI
        LDI r16, 0x10
        STS 0x41, r16
        LDI r16, 0x55
        STS 0x40, r16
        LDI r16, 0x0e       ; EERIE | EEMPE | EEPE
        STS 0x3F, r16
loop:   RJMP loop
        _LOC 88             ; vector 22: EEPROM ready
        LDI r17, 0x5a
        STS 0x0100, r17
        LDS r18, 0x0101
        INC r18
        STS 0x0101, r18
        RETI
",
    ));

    // Act
    cpu.run_cycles(60_000);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x5a, "the vector 22 handler ran");
    assert_eq!(cpu.data[0x0101], 1, "the ready flag cleared on entry");
    assert_eq!(cpu.eeprom_memory()[0x10], 0x55);
    assert_eq!(cpu.data[EECR], 0x08, "busy cleared, EERIE still stored");
}

#[test]
fn a_ready_flag_waits_for_eerie_and_fires_when_it_is_set() {
    // Arrange: complete a write with EERIE clear, wait for EEPE to fall,
    // record the marker, then enable EERIE.
    let mut cpu = Cpu::new(words(
        "\
        SEI
        LDI r16, 0x10
        STS 0x41, r16
        LDI r16, 0x66
        STS 0x40, r16
        LDI r16, 0x06       ; EEMPE | EEPE, EERIE clear
        STS 0x3F, r16
wait:   LDS r17, 0x3F
        ANDI r17, 0x02
        BRNE wait
        LDS r17, 0x0100
        STS 0x0102, r17     ; the handler has not run yet
        LDI r16, 0x08       ; enabling EERIE raises the pending interrupt
        STS 0x3F, r16
loop:   RJMP loop
        _LOC 88             ; vector 22: EEPROM ready
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    ));

    // Act
    cpu.run_cycles(60_000);

    // Assert
    assert_eq!(cpu.data[0x0102], 0, "no interrupt while EERIE was clear");
    assert_eq!(cpu.data[0x0100], 0x5a, "the latched ready flag fired later");
    assert_eq!(cpu.eeprom_memory()[0x10], 0x66);
    assert_eq!(cpu.data[EECR], 0x08);
}

#[test]
fn eere_is_ignored_while_a_write_is_busy() {
    // Arrange: an old byte sits at 0x10 and a readable byte at 0x11.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x10
        STS 0x41, r16
        LDI r16, 0x33
        STS 0x40, r16
        LDI r16, 0x06       ; EEMPE | EEPE: start writing 0x33
        STS 0x3F, r16
        LDI r16, 0x01
        STS 0x3F, r16       ; EERE while busy is ignored
        LDS r17, 0x40
        STS 0x0100, r17     ; EEDR keeps 0x33
wait:   LDS r17, 0x3F
        ANDI r17, 0x02
        BRNE wait
        LDI r16, 0x11
        STS 0x41, r16
        LDI r16, 0x01
        STS 0x3F, r16       ; EERE once idle loads 0x5a
        LDS r17, 0x40
        STS 0x0101, r17
loop:   RJMP loop
",
    ));
    cpu.eeprom_memory_mut()[0x10] = 0xc3;
    cpu.eeprom_memory_mut()[0x11] = 0x5a;

    // Act
    cpu.run_cycles(60_000);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x33, "EEDR was not reloaded during the write");
    assert_eq!(cpu.data[0x0101], 0x5a, "a read after completion loads EEDR");
    assert_eq!(cpu.eeprom_memory()[0x10], 0x33, "the new byte replaced 0xc3");
    assert_eq!(cpu.eeprom_memory()[0x11], 0x5a);
}

#[test]
fn power_down_with_eerie_lets_the_write_finish_and_wakes_the_core() {
    // Arrange: power-down (mode 2), EERIE armed with the write, SLEEP.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x05       ; sleep enable, power-down
        STS 0x53, r16
        SEI
        LDI r16, 0x10
        STS 0x41, r16
        LDI r16, 0x77
        STS 0x40, r16
        LDI r16, 0x0e       ; EERIE | EEMPE | EEPE
        STS 0x3F, r16
        SLEEP
        LDI r18, 0x77
        STS 0x0101, r18
loop:   RJMP loop
        _LOC 88             ; vector 22: EEPROM ready
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    ));

    // Act: the write needs 54 400 cycles to complete while asleep.
    let ran = cpu.run_cycles(60_000);

    // Assert
    assert!(ran.cycles >= 54_400, "the EEPROM kept its clock while asleep");
    assert_eq!(cpu.eeprom_memory()[0x10], 0x77, "write finished during sleep");
    assert_eq!(cpu.data[0x0100], 0x5a, "the ready interrupt woke the core");
    assert_eq!(cpu.data[0x0101], 0x77, "execution resumed after SLEEP");
    assert_eq!(cpu.data[EECR] & EEPE, 0, "busy cleared");
    assert!(!cpu.sleeping());
}

#[test]
fn power_down_without_eerie_is_idle_during_a_write() {
    // Arrange: same write in power-down, but EERIE clear so nothing can
    // wake the core.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x05       ; sleep enable, power-down
        STS 0x53, r16
        SEI
        LDI r16, 0x10
        STS 0x41, r16
        LDI r16, 0x66
        STS 0x40, r16
        LDI r16, 0x06       ; EEMPE | EEPE, EERIE clear
        STS 0x3F, r16
        SLEEP
loop:   RJMP loop
",
    ));

    // Act
    let ran = cpu.run_cycles(60_000);

    // Assert: stopped at SLEEP with the write still in progress.
    assert_eq!(ran.cycles, 14);
    assert!(cpu.sleeping());
    assert!(cpu.is_idle());
    assert_eq!(cpu.data[EECR] & EEPE, EEPE, "the write is still busy");
    assert_eq!(cpu.eeprom_memory()[0x10], 0xff);
}
