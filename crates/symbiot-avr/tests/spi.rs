//! The ATmega328P SPI controller in master mode: reset values, register
//! protocol, clock-divider table, transfer timing and received-byte queue,
//! write collisions, the transfer-complete interrupt and sleep behaviour.

use symbiot_avr::{assemble, Cpu};

// Data-space addresses (datasheet I/O address + 0x20).
const SPCR: usize = 0x4c;
const SPSR: usize = 0x4d;
const SPDR: usize = 0x4e;

const SPIE: u8 = 0x80;
const SPIF: u8 = 0x80;
const WCOL: u8 = 0x40;

/// LDI(1) + STS(2) + LDI(1) + STS(2) + LDI(1) before the SPDR write hook
/// runs, so a transfer started by the helper begins at this cycle count.
const SPDR_WRITE_CYCLE: u64 = 7;

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

/// A program that writes `spcr`, `spsr` and `mosi` to the SPI registers and
/// then slides through one-cycle NOPs, giving exact cycle boundaries.
fn start_program(spcr: u8, spsr: u8, mosi: u8) -> Cpu {
    let source = format!(
        "\
        LDI r16, 0x{spcr:02x}
        STS 0x4C, r16
        LDI r16, 0x{spsr:02x}
        STS 0x4D, r16
        LDI r16, 0x{mosi:02x}
        STS 0x4E, r16
{}loop:   RJMP loop
",
        "        NOP\n".repeat(1100)
    );
    Cpu::new(words(&source))
}

fn idle_wake_program() -> Vec<u16> {
    words(
        "\
        LDI r16, 0x01      ; sleep enable, idle mode
        STS 0x53, r16
        SEI
        LDI r16, 0xd0      ; SPIE | SPE | MSTR
        STS 0x4C, r16
        LDI r16, 0x55
        STS 0x4E, r16
        SLEEP
        LDI r18, 0x77
        STS 0x0101, r18
loop:   RJMP loop
        _LOC 68            ; vector 17: SPI transfer complete
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    )
}

#[test]
fn reset_restores_the_datasheet_register_defaults_and_aborts_a_transfer() {
    // Arrange: enable SPI with SPI2X, start a transfer and queue a reply.
    let mut cpu = start_program(0xd3, 0x01, 0xaa);
    cpu.spi_receive(0x5a);
    cpu.run_cycles(20);
    assert_ne!(cpu.data[SPCR], 0);
    assert!(cpu.data[SPSR] & SPIF == 0, "the transfer is still in flight");

    // Act
    cpu.reset();

    // Assert
    for (name, addr) in [("SPCR", SPCR), ("SPSR", SPSR), ("SPDR", SPDR)] {
        assert_eq!(cpu.data[addr], 0, "{name} resets to zero");
    }
    assert!(cpu.spi_capture().is_empty(), "no byte was sent after reset");
    cpu.run_cycles(1);
    assert_eq!(cpu.data[SPSR] & SPIF, 0, "the aborted transfer never completes");
    assert_eq!(cpu.data[SPDR], 0, "the aborted transfer never loads SPDR");
}

#[test]
fn spcr_stores_all_bits_and_a_one_in_spif_clears_it_on_spsr_write() {
    // Arrange / Act
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0xff
        STS 0x4C, r16      ; SPCR stores every bit
        LDI r16, 0xc1      ; SPIF (cleared) | WCOL | SPI2X
        STS 0x4D, r16
        LDS r17, 0x4D
        STS 0x0100, r17
        LDI r16, 0x81      ; writing SPIF again keeps it clear
        STS 0x4D, r16
        LDS r17, 0x4D
        STS 0x0101, r17
loop:   RJMP loop
",
    ));
    cpu.run_cycles(20);

    // Assert
    assert_eq!(cpu.data[SPCR], 0xff);
    assert_eq!(cpu.data[0x0100], 0x41, "SPIF cleared, WCOL and SPI2X stored");
    assert_eq!(cpu.data[0x0101], 0x01, "SPIF reads zero after any SPSR write");
}

#[test]
fn the_clock_divider_table_matches_the_datasheet() {
    // Arrange: (SPR1:0, SPI2X, CPU cycles for one byte transfer).
    let cases = [
        (0u8, 0u8, 32u64),
        (1, 0, 128),
        (2, 0, 512),
        (3, 0, 1024),
        (0, 1, 16),
        (1, 1, 64),
        (2, 1, 256),
        (3, 1, 512),
    ];
    for (spr, spi2x, cycles) in cases {
        // Arrange
        let mut cpu = start_program(0x50 | spr, spi2x, 0x00);

        // Act: run to one cycle before the deadline, then one cycle past it.
        cpu.run_cycles(SPDR_WRITE_CYCLE + cycles - 1);
        let early = cpu.data[SPSR] & SPIF;
        cpu.run_cycles(1);
        let late = cpu.data[SPSR] & SPIF;

        // Assert
        assert_eq!(early, 0, "SPR={spr} SPI2X={spi2x}: set before {cycles} cycles");
        assert_ne!(late, 0, "SPR={spr} SPI2X={spi2x}: clear after {cycles} cycles");
    }
}

#[test]
fn disabling_spi_makes_spdr_an_ordinary_register() {
    // Arrange / Act
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x10      ; MSTR only: SPE clear
        STS 0x4C, r16
        LDI r16, 0xab
        STS 0x4E, r16
        NOP
        NOP
        NOP
        NOP
loop:   RJMP loop
",
    ));
    cpu.run_cycles(100);

    // Assert
    assert_eq!(cpu.data[SPDR], 0xab, "the byte stored plainly");
    assert_eq!(cpu.data[SPSR] & SPIF, 0, "no transfer started");
    assert!(cpu.spi_capture().is_empty(), "nothing was transmitted");
}

#[test]
fn a_transfer_waits_eight_spi_clocks_then_loads_the_received_byte() {
    // Arrange: default divider 4 gives 32-cycle transfers.
    let mut cpu = start_program(0x50, 0x00, 0x9d);
    cpu.spi_receive(0x3c);

    // Act: stop one cycle before completion.
    cpu.run_cycles(SPDR_WRITE_CYCLE + 31);

    // Assert: still in flight, then completes exactly one cycle later.
    assert_eq!(cpu.data[SPSR] & SPIF, 0);
    assert_eq!(cpu.data[SPDR], 0, "SPDR is not loaded before completion");
    assert_eq!(cpu.spi_capture(), &[0x9d]);

    cpu.run_cycles(1);
    assert_ne!(cpu.data[SPSR] & SPIF, 0);
    assert_eq!(cpu.data[SPDR], 0x3c);
    assert_eq!(cpu.spi_capture(), &[0x9d]);
}

#[test]
fn queued_miso_bytes_are_received_in_order_and_default_to_ff() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x50
        STS 0x4C, r16
        LDI r16, 0x11
        STS 0x4E, r16
wait1:  LDS r17, 0x4D
        ANDI r17, 0x80
        BREQ wait1
        LDS r17, 0x4E
        STS 0x0100, r17
        LDI r16, 0x22
        STS 0x4E, r16
wait2:  LDS r17, 0x4D
        ANDI r17, 0x80
        BREQ wait2
        LDS r17, 0x4E
        STS 0x0101, r17
        LDI r16, 0x33
        STS 0x4E, r16
wait3:  LDS r17, 0x4D
        ANDI r17, 0x80
        BREQ wait3
        LDS r17, 0x4E
        STS 0x0102, r17
loop:   RJMP loop
",
    ));
    cpu.spi_receive(0x3c);
    cpu.spi_receive(0xa5);

    // Act
    cpu.run_cycles(300);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x3c);
    assert_eq!(cpu.data[0x0101], 0xa5);
    assert_eq!(cpu.data[0x0102], 0xff, "empty queue reads as pulled-up MISO");
    assert_eq!(cpu.spi_capture(), &[0x11, 0x22, 0x33]);
}

#[test]
fn writing_spdr_while_busy_sets_wcol_and_keeps_the_in_flight_transfer() {
    // Arrange: the second SPDR write lands at cycle 7 while the first
    // transfer, started at cycle 4, runs until cycle 36.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x50
        STS 0x4C, r16
        LDI r16, 0x11
        STS 0x4E, r16
        LDI r16, 0x22
        STS 0x4E, r16
        LDI r16, 0x88
        STS 0x0100, r16
loop:   RJMP loop
",
    ));

    // Act
    cpu.run_cycles(12);

    // Assert: collision flagged, write suppressed, only the first byte sent.
    assert_ne!(cpu.data[SPSR] & WCOL, 0, "WCOL set by the collision");
    assert_eq!(cpu.data[SPSR] & SPIF, 0, "still transferring");
    assert_eq!(cpu.data[SPDR], 0, "the colliding byte was not stored");
    assert_eq!(cpu.spi_capture(), &[0x11]);
    assert_eq!(cpu.data[0x0100], 0x88, "the test program reached the marker");

    cpu.run_cycles(24);
    assert_ne!(cpu.data[SPSR] & SPIF, 0, "the original transfer completed");
    assert_eq!(cpu.data[SPDR], 0xff, "the original byte received the reply");
    assert_ne!(cpu.data[SPSR] & WCOL, 0, "completion leaves WCOL set");
    assert_eq!(cpu.spi_capture(), &[0x11]);
}

#[test]
fn starting_a_new_transfer_clears_wcol_and_spif() {
    // Arrange: collide during the first transfer, wait for completion, then
    // start the next transfer and mark the SRAM when the write has happened.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x50
        STS 0x4C, r16
        LDI r16, 0x11
        STS 0x4E, r16
        LDI r16, 0x99
        STS 0x4E, r16      ; write collision sets WCOL
wait:   LDS r17, 0x4D
        ANDI r17, 0x80
        BREQ wait
        LDI r16, 0x22
        STS 0x4E, r16      ; starts the second transfer
        LDI r16, 0xaa
        STS 0x0100, r16
loop:   RJMP loop
",
    ));
    cpu.spi_receive(0x66);
    cpu.spi_receive(0x77);

    // Act: stop while the second transfer is still in flight.
    cpu.run_cycles(60);

    // Assert
    assert_eq!(cpu.data[0x0100], 0xaa, "the second transfer has started");
    assert_eq!(cpu.data[SPSR] & WCOL, 0, "starting clears WCOL");
    assert_eq!(cpu.data[SPSR] & SPIF, 0, "starting clears SPIF");
    assert_eq!(cpu.spi_capture(), &[0x11, 0x22]);
    assert_eq!(cpu.data[SPDR], 0x66, "SPDR holds the first received byte");

    cpu.run_cycles(40);
    assert_ne!(cpu.data[SPSR] & SPIF, 0, "the second transfer completed");
    assert_eq!(cpu.data[SPDR], 0x77);
}

#[test]
fn the_spi_interrupt_vectors_through_byte_68_and_acknowledges() {
    // Arrange
    let program = words(
        "\
        SEI
        LDI r16, 0xd0      ; SPIE | SPE | MSTR
        STS 0x4C, r16
        LDI r16, 0x55
        STS 0x4E, r16
loop:   RJMP loop
        _LOC 68            ; vector 17: SPI transfer complete
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.spi_receive(0x77);

    // Act
    cpu.run_cycles(100);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x5a, "the vector 17 handler ran");
    assert_eq!(cpu.data[SPSR] & SPIF, 0, "entry acknowledged SPIF");
    assert_ne!(cpu.data[SPCR] & SPIE, 0, "SPIE stays enabled");
    assert_eq!(cpu.data[SPDR], 0x77);
}

#[test]
fn spif_without_spie_does_not_vector() {
    // Arrange
    let program = words(
        "\
        SEI
        LDI r16, 0x50      ; SPE | MSTR, SPIE clear
        STS 0x4C, r16
        LDI r16, 0x55
        STS 0x4E, r16
loop:   RJMP loop
        _LOC 68
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);

    // Act
    cpu.run_cycles(100);

    // Assert
    assert_ne!(cpu.data[SPSR] & SPIF, 0, "the transfer did flag");
    assert_eq!(cpu.data[0x0100], 0, "no handler ran without SPIE");
}

#[test]
fn idle_sleep_keeps_the_spi_clock_and_the_interrupt_wakes_the_core() {
    // Arrange
    let mut cpu = Cpu::new(idle_wake_program());
    cpu.spi_receive(0x99);

    // Act
    cpu.run_cycles(200);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x5a, "the SPI interrupt woke and vectored");
    assert_eq!(cpu.data[0x0101], 0x77, "execution resumed after SLEEP");
    assert_eq!(cpu.data[SPDR], 0x99, "the transfer completed while asleep");
    assert_eq!(cpu.data[SPSR] & SPIF, 0, "entry acknowledged SPIF");
    assert!(!cpu.sleeping());
}

#[test]
fn power_down_blocks_spi_wake_and_pauses_without_completing() {
    // Arrange: power-down (mode 2) stops the SPI clock and its ability to
    // wake the core.
    let program = words(
        "\
        LDI r16, 0x05      ; sleep enable, power-down mode
        STS 0x53, r16
        SEI
        LDI r16, 0xd0      ; SPIE | SPE | MSTR
        STS 0x4C, r16
        LDI r16, 0x55
        STS 0x4E, r16
        SLEEP
loop:   RJMP loop
        _LOC 68
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);

    // Act
    let ran = cpu.run_cycles(100);

    // Assert: the core is asleep with no SPI wake source and stopped early.
    assert!(cpu.sleeping());
    assert!(cpu.is_idle(), "a paused SPI transfer cannot wake power-down");
    assert_eq!(ran.cycles, 11, "stopped right after SLEEP entered power-down");
    assert_eq!(cpu.data[SPSR] & SPIF, 0, "the transfer is paused");
    assert_eq!(cpu.data[0x0100], 0, "no handler ran");
    assert_eq!(cpu.spi_capture(), &[0x55]);
}
