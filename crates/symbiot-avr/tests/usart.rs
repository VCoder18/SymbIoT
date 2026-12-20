//! USART0 in asynchronous mode: reset values, baud and frame timing, the
//! transmit buffer and shifter, the receive FIFO with buffered error flags,
//! interrupts, sleep behaviour and the host frame injection API.

use symbiot_avr::{assemble, Cpu, SerialByte, SerialFrame};

// Data-space addresses (datasheet I/O address + 0x20).
const UCSR0A: usize = 0xc0;
const UCSR0B: usize = 0xc1;
const UCSR0C: usize = 0xc2;
const UBRR0L: usize = 0xc4;
const UBRR0H: usize = 0xc5;
const UDR0: usize = 0xc6;

const RXC: u8 = 0x80;
const TXC: u8 = 0x40;
const UDRE: u8 = 0x20;
const FE: u8 = 0x10;
const DOR: u8 = 0x08;
const UPE: u8 = 0x04;
const U2X: u8 = 0x02;
const MPCM: u8 = 0x01;

const RXCIE: u8 = 0x80;
const TXCIE: u8 = 0x40;
const UDRIE: u8 = 0x20;
const RXEN: u8 = 0x10;
const TXEN: u8 = 0x08;
const UCSZ02: u8 = 0x04;
const TXB8: u8 = 0x01;

const TIFR0: usize = 0x35;
const TCCR0B: usize = 0x45;
const TCNT0: usize = 0x46;
const SMCR: usize = 0x53;
const TIMSK0: usize = 0x6e;

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

#[test]
fn reset_restores_the_datasheet_register_defaults() {
    // Arrange
    let mut cpu = Cpu::new(vec![0u16; 4]);
    cpu.data[UCSR0B] = 0xff;
    cpu.data[UCSR0C] = 0x00;
    cpu.data[UBRR0L] = 0xaa;
    cpu.data[UBRR0H] = 0x0f;
    cpu.data[UDR0] = 0x55;

    // Act
    cpu.reset();

    // Assert
    assert_eq!(
        cpu.data[UCSR0A], UDRE,
        "UDRE is set after reset and the other flags are clear"
    );
    assert_eq!(cpu.data[UCSR0B], 0);
    assert_eq!(
        cpu.data[UCSR0C], 0x06,
        "asynchronous, 8 data bits, no parity, one stop bit"
    );
    assert_eq!(cpu.data[UBRR0L], 0);
    assert_eq!(cpu.data[UBRR0H], 0);
    assert_eq!(cpu.data[UDR0], 0);
}

#[test]
fn register_writes_mask_reserved_bits_and_refresh_flags() {
    // Arrange
    let program = words(
        "\
        LDI r16, 0xFF
        STS 0xC1, r16
        STS 0xC5, r16
        STS 0xC0, r16
        LDS r17, 0xC0
        STS 0x0100, r17
        LDS r17, 0xC1
        STS 0x0101, r17
        LDS r17, 0xC5
        STS 0x0102, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);

    // Act
    cpu.run_cycles(20);

    // Assert
    assert_eq!(
        cpu.data[0x0100],
        UDRE | U2X | MPCM,
        "UCSR0A keeps only U2X and MPCM; flags are derived and UDRE is set"
    );
    assert_eq!(
        cpu.data[0x0101],
        0xfd,
        "RXB8 is read-only and reads zero"
    );
    assert_eq!(cpu.data[0x0102], 0x0f, "UBRR0H keeps only four bits");
}

#[test]
fn baud_and_frame_timing_follow_ubrr_u2x_and_frame_format() {
    // Arrange
    let mut cpu = Cpu::new(vec![0u16; 4]);
    let cases: &[(u16, bool, u8, u8, u32, u64)] = &[
        // ubrr, u2x, UCSR0C, extra UCSR0B bit (UCSZ02), baud, frame cycles
        (0, false, 0x06, 0, 1_000_000, 160),  // 8N1: 10 bits at 16 cycles
        (0, true, 0x06, 0, 2_000_000, 80),    // 8N1: 10 bits at 8 cycles
        (16, true, 0x06, 0, 117_647, 1_360),  // U2X 115200 setting
        (8, false, 0x06, 0, 111_111, 1_440),  // 16x 115200 setting
        (0, false, 0x00, 0, 1_000_000, 112),  // 5N1: 7 bits
        (0, false, 0x02, 0, 1_000_000, 128),  // 6N1: 8 bits
        (0, false, 0x04, 0, 1_000_000, 144),  // 7N1: 9 bits
        (0, false, 0x06, UCSZ02, 1_000_000, 176), // 9N1: 11 bits
        (0, false, 0x26, 0, 1_000_000, 176),  // 8E1: parity bit
        (0, false, 0x0e, 0, 1_000_000, 176),  // 8N2: two stop bits
        (0, false, 0x2e, 0, 1_000_000, 192),  // 8E2: parity and two stop bits
        (0, false, 0x20, 0, 1_000_000, 128),  // 5E1: 8 bits
    ];

    for &(ubrr, u2x, c, b_extra, baud, cycles) in cases {
        // Act
        cpu.data[UBRR0L] = ubrr as u8;
        cpu.data[UBRR0H] = (ubrr >> 8) as u8;
        cpu.data[UCSR0A] = if u2x { U2X } else { 0 };
        cpu.data[UCSR0C] = c;
        cpu.data[UCSR0B] = b_extra;

        // Assert
        assert_eq!(cpu.serial_baud(), baud, "baud for UBRR={ubrr} U2X={u2x}");
        assert_eq!(
            cpu.serial_frame_cycles(),
            cycles,
            "frame cycles for UCSR0C=0x{c:02x} UCSR0B=0x{b_extra:02x}"
        );
    }
}

#[test]
fn reading_udr_while_the_receiver_is_empty_or_disabled_returns_zero() {
    // Arrange
    let program = words(
        "\
        LDS r17, 0xC6
        STS 0x0100, r17
        LDS r17, 0xC0
        STS 0x0101, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[UCSR0B] = RXEN;

    // Act
    cpu.run_cycles(10);

    // Assert
    assert_eq!(cpu.data[0x0100], 0, "an empty receive FIFO reads zero");
    assert_eq!(cpu.data[0x0101] & RXC, 0, "RXC stays clear");
    assert_eq!(cpu.data[UDR0], 0);

    // Arrange: receiver disabled
    cpu.data[UCSR0B] = 0;
    cpu.pc = 0;

    // Act
    cpu.run_cycles(10);

    // Assert
    assert_eq!(cpu.data[0x0100], 0, "a disabled receiver reads zero");
}

// -- transmitter -----------------------------------------------------------

#[test]
fn writing_udr_with_the_transmitter_disabled_is_ignored() {
    // Arrange
    let program = words(
        "\
        LDI r16, 0x41
        STS 0xC6, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);

    // Act
    cpu.run_cycles(200);

    // Assert
    assert!(cpu.serial_capture().is_empty());
    assert_eq!(cpu.data[UCSR0A] & (TXC | UDRE), UDRE, "UDRE stays set");
}

#[test]
fn a_write_to_an_idle_transmitter_loads_the_shifter_and_leaves_udre_set() {
    // Arrange
    let program = words(
        "\
        LDI r16, 0x41
        STS 0xC6, r16
        LDS r17, 0xC0
        STS 0x0100, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = TXEN;

    // Act: the write happens at cycle 1 and the frame ends at 1 + 160.
    cpu.run_cycles(20);

    // Assert: shifter busy, data register empty, frame not finished.
    assert_eq!(
        cpu.data[0x0100], UDRE,
        "UDRE stays set while the shifter holds the only byte"
    );
    assert!(cpu.serial_capture().is_empty());

    // Act
    cpu.run_cycles(150);

    // Assert
    assert_eq!(
        cpu.serial_capture(),
        &[SerialByte {
            value: 0x41,
            ninth: false,
            at: 161,
        }]
    );
    assert_eq!(
        cpu.data[UCSR0A] & (TXC | UDRE),
        TXC | UDRE,
        "the completed frame sets TXC"
    );
}

#[test]
fn a_second_write_fills_the_data_register_clears_udre_and_a_third_is_ignored() {
    // Arrange
    let program = words(
        "\
        LDI r16, 0x41
        STS 0xC6, r16
        LDI r16, 0x42
        STS 0xC6, r16
        LDI r16, 0x43
        STS 0xC6, r16
        LDS r17, 0xC0
        STS 0x0100, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = TXEN;

    // Act: the three writes happen at cycles 1, 4 and 7; the read at 10.
    cpu.run_cycles(13);

    // Assert
    assert_eq!(
        cpu.data[0x0100] & (TXC | UDRE),
        0,
        "a full data register clears UDRE and the first frame is still running"
    );

    // Act
    cpu.run_cycles(320);

    // Assert
    assert_eq!(
        cpu.serial_capture(),
        &[
            SerialByte {
                value: 0x41,
                ninth: false,
                at: 161,
            },
            SerialByte {
                value: 0x42,
                ninth: false,
                at: 321,
            },
        ],
        "the buffered byte follows back to back; the third write was dropped"
    );
    assert_eq!(cpu.data[UCSR0A] & (TXC | UDRE), TXC | UDRE);
}

#[test]
fn clearing_txen_lets_pending_frames_finish_but_rejects_new_writes() {
    // Arrange
    let program = words(
        "\
        LDI r16, 0x41
        STS 0xC6, r16
        LDI r16, 0x42
        STS 0xC6, r16
        LDI r16, 0x00
        STS 0xC1, r16
        LDI r16, 0x43
        STS 0xC6, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = TXEN;

    // Act
    cpu.run_cycles(400);

    // Assert
    assert_eq!(cpu.data[UCSR0B], 0, "TXEN is cleared");
    let values: Vec<u8> = cpu.serial_capture().iter().map(|byte| byte.value).collect();
    assert_eq!(values, [0x41, 0x42], "pending frames finish, the new write is ignored");
    assert_eq!(cpu.serial_capture()[0].at, 161);
    assert_eq!(cpu.serial_capture()[1].at, 321);
    assert_eq!(cpu.data[UCSR0A] & TXC, TXC);
}

#[test]
fn txc_is_cleared_by_a_new_frame_or_writing_one_to_its_flag() {
    // Arrange
    let program = words(
        "\
        LDI r16, 0x41
        STS 0xC6, r16
wait1:  LDS r17, 0xC0
        ANDI r17, 0x40
        BREQ wait1
        LDS r17, 0xC0
        STS 0x0100, r17
        LDI r16, 0x42
        STS 0xC6, r16
        LDS r17, 0xC0
        STS 0x0101, r17
wait2:  LDS r17, 0xC0
        ANDI r17, 0x40
        BREQ wait2
        LDI r16, 0x00
        STS 0xC0, r16
        LDS r17, 0xC0
        STS 0x0102, r17
        LDI r16, 0x40
        STS 0xC0, r16
        LDS r17, 0xC0
        STS 0x0103, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = TXEN;

    // Act
    cpu.run_cycles(600);

    // Assert
    assert_eq!(cpu.data[0x0100], TXC | UDRE, "first frame ended with TXC set");
    assert_eq!(cpu.data[0x0101], UDRE, "starting a frame clears TXC");
    assert_ne!(cpu.data[0x0102] & TXC, 0, "writing zero leaves TXC set");
    assert_eq!(cpu.data[0x0103], UDRE, "writing one to TXC clears it");
    assert_eq!(
        cpu.serial_capture().iter().map(|byte| byte.value).collect::<Vec<_>>(),
        [0x41, 0x42]
    );
    assert_eq!(cpu.take_serial_capture().len(), 2);
    assert!(cpu.serial_capture().is_empty());
    assert!(cpu.take_serial_capture().is_empty());
}

#[test]
fn transmitted_bytes_are_masked_to_the_configured_width_and_ninth_bit() {
    // UCSR0C, UCSR0B, written byte, captured value, ninth bit, frame cycles
    let cases: &[(u8, u8, u8, u8, bool, u64)] = &[
        (0x00, TXEN | TXB8, 0xab, 0x0b, false, 112),
        (0x06, TXEN, 0xab, 0xab, false, 160),
        (0x06, TXEN | UCSZ02, 0xab, 0xab, false, 176),
        (0x06, TXEN | UCSZ02 | TXB8, 0xab, 0xab, true, 176),
    ];

    for &(c, b, byte, value, ninth, frame_cycles) in cases {
        // Arrange
        let program = words(&format!(
            "\
            LDI r16, 0x{byte:02x}
            STS 0xC6, r16
loop:       RJMP loop
"
        ));
        let mut cpu = Cpu::new(program);
        cpu.data[UCSR0C] = c;
        cpu.data[UCSR0B] = b;

        // Act
        cpu.run_cycles(frame_cycles + 10);

        // Assert
        assert_eq!(
            cpu.serial_capture(),
            &[SerialByte {
                value,
                ninth,
                at: 1 + frame_cycles,
            }],
            "UCSR0C=0x{c:02x} UCSR0B=0x{b:02x}"
        );
    }
}

#[test]
fn format_changes_only_affect_the_next_frame_that_starts() {
    // Arrange
    let program = words(
        "\
        LDI r16, 0x41
        STS 0xC6, r16
        LDI r16, 0x42
        STS 0xC6, r16
        LDI r16, 0x26
        STS 0xC2, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = TXEN;

    // Act
    cpu.run_cycles(400);

    // Assert
    assert_eq!(
        cpu.serial_capture(),
        &[
            SerialByte {
                value: 0x41,
                ninth: false,
                at: 161,
            },
            SerialByte {
                value: 0x42,
                ninth: false,
                at: 337,
            },
        ],
        "the running frame keeps 8N1; the buffered byte starts with 8E1"
    );
}

/// A counting delay loop: LDI plus `rounds` DEC/BRNE iterations, exactly
/// `3 * rounds` cycles.
fn delay_loop(label: &str, rounds: u8) -> String {
    format!(
        "\
        LDI r18, {rounds}
{label}: DEC r18
        BRNE {label}
"
    )
}

/// Polls UDRE, then writes each byte to UDR0 at 115200 (U2X0, UBRR0 = 16).
fn print_program(text: &[u8]) -> Vec<u16> {
    let mut source = String::from(
        "\
        LDI r16, 0x02
        STS 0xC0, r16
        LDI r16, 0x10
        STS 0xC4, r16
        LDI r16, 0x06
        STS 0xC2, r16
        LDI r16, 0x08
        STS 0xC1, r16
",
    );
    for (index, byte) in text.iter().enumerate() {
        source.push_str(&format!(
            "\
wait{index}: LDS r17, 0xC0
        ANDI r17, 0x20
        BREQ wait{index}
        LDI r16, 0x{byte:02x}
        STS 0xC6, r16
"
        ));
    }
    source.push_str("loop:   RJMP loop\n");
    words(&source)
}

#[test]
fn serial_println_hello_at_115200_is_byte_exact_with_frame_spaced_timestamps() {
    // Arrange: 16 MHz / (8 * (16 + 1)) = 117647 baud, 8N1 lasts 1360 cycles.
    let mut cpu = Cpu::new(print_program(b"hello\r\n"));

    // Act
    cpu.run_cycles(9_600);

    // Assert
    let capture = cpu.serial_capture();
    let values: Vec<u8> = capture.iter().map(|byte| byte.value).collect();
    assert_eq!(values, b"hello\r\n");
    assert_eq!(
        capture[0],
        SerialByte {
            value: b'h',
            ninth: false,
            at: 1_377,
        },
        "first byte is written at cycle 17 with a 1360-cycle frame"
    );
    for pair in capture.windows(2) {
        assert_eq!(pair[1].at - pair[0].at, 1_360, "frames are sent back to back");
    }
    assert!(capture.iter().all(|byte| !byte.ninth));
    assert_eq!(cpu.serial_baud(), 117_647);
    assert_eq!(cpu.serial_frame_cycles(), 1_360);
}

// -- receiver --------------------------------------------------------------

#[test]
fn two_back_to_back_frames_fill_the_fifo_and_pop_in_order() {
    // Arrange
    let mut source = delay_loop("wait", 110);
    source.push_str(
        "\
        LDS r17, 0xC6
        STS 0x0100, r17
        LDS r17, 0xC6
        STS 0x0101, r17
        LDS r17, 0xC0
        STS 0x0102, r17
        LDS r17, 0xC6
        STS 0x0103, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(words(&source));
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = RXEN;
    cpu.serial_receive(0x41);
    cpu.serial_receive(0x42);

    // Act: frames end at cycles 160 and 320; the reads start at 330.
    cpu.run_cycles(400);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x41);
    assert_eq!(cpu.data[0x0101], 0x42);
    assert_eq!(cpu.data[0x0102], UDRE, "RXC clears when the FIFO becomes empty");
    assert_eq!(cpu.data[0x0103], 0, "an empty FIFO reads zero");
}

#[test]
fn nine_bit_reception_sets_rxb8_for_a_frame_and_masks_data_at_receipt() {
    // Arrange
    let mut source = delay_loop("wait", 60);
    source.push_str(
        "\
        LDS r17, 0xC1
        STS 0x0100, r17
        LDS r17, 0xC0
        STS 0x0101, r17
        LDS r17, 0xC6
        STS 0x0102, r17
        LDS r17, 0xC1
        STS 0x0103, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(words(&source));
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = RXEN | UCSZ02;
    cpu.serial_receive_frame(SerialFrame {
        value: 0xab,
        ninth: true,
        frame_error: false,
        parity_error: false,
    });

    // Act: 9N1 lasts 11 * 16 = 176 cycles; the reads start at 180.
    cpu.run_cycles(220);

    // Assert
    assert_eq!(cpu.data[0x0100], RXEN | UCSZ02 | 0x02, "RXB8 mirrors the ninth bit");
    assert_eq!(cpu.data[0x0101], RXC | UDRE);
    assert_eq!(cpu.data[0x0102], 0xab);
    assert_eq!(cpu.data[0x0103], RXEN | UCSZ02, "RXB8 clears with the entry");
}

#[test]
fn five_bit_reception_masks_the_data_and_drops_the_ninth_bit() {
    // Arrange
    let mut source = delay_loop("wait", 40);
    source.push_str(
        "\
        LDS r17, 0xC1
        STS 0x0100, r17
        LDS r17, 0xC6
        STS 0x0101, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(words(&source));
    cpu.data[UCSR0C] = 0x00;
    cpu.data[UCSR0B] = RXEN;
    cpu.serial_receive_frame(SerialFrame {
        value: 0xab,
        ninth: true,
        frame_error: false,
        parity_error: false,
    });

    // Act: 5N1 lasts 7 * 16 = 112 cycles; the reads start at 120.
    cpu.run_cycles(160);

    // Assert
    assert_eq!(cpu.data[0x0100], RXEN, "RXB8 stays clear outside 9-bit mode");
    assert_eq!(cpu.data[0x0101], 0x0b, "only five data bits are kept");
}

#[test]
fn frame_and_parity_errors_travel_with_each_fifo_entry() {
    // Arrange
    let mut source = delay_loop("wait", 125);
    source.push_str(
        "\
        LDS r17, 0xC0
        STS 0x0100, r17
        LDS r17, 0xC6
        STS 0x0101, r17
        LDS r17, 0xC0
        STS 0x0102, r17
        LDS r17, 0xC6
        STS 0x0103, r17
        LDS r17, 0xC0
        STS 0x0104, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(words(&source));
    cpu.data[UCSR0C] = 0x26; // 8E1: 11 * 16 = 176 cycles per frame
    cpu.data[UCSR0B] = RXEN;
    cpu.serial_receive_frame(SerialFrame {
        value: 0x31,
        ninth: false,
        frame_error: true,
        parity_error: true,
    });
    cpu.serial_receive_frame(SerialFrame {
        value: 0x32,
        ninth: false,
        frame_error: false,
        parity_error: true,
    });

    // Act: frames end at 176 and 352; the reads start at 375.
    cpu.run_cycles(450);

    // Assert
    assert_eq!(cpu.data[0x0100], RXC | UDRE | FE | UPE);
    assert_eq!(cpu.data[0x0101], 0x31);
    assert_eq!(cpu.data[0x0102], RXC | UDRE | UPE, "FE cleared with the first entry");
    assert_eq!(cpu.data[0x0103], 0x32);
    assert_eq!(cpu.data[0x0104], UDRE, "both error flags clear with the FIFO");
}

#[test]
fn a_parity_error_reads_zero_when_parity_is_disabled() {
    // Arrange
    let mut source = delay_loop("wait", 60);
    source.push_str(
        "\
        LDS r17, 0xC0
        STS 0x0100, r17
        LDS r17, 0xC6
        STS 0x0101, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(words(&source));
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = RXEN;
    cpu.serial_receive_frame(SerialFrame {
        value: 0x33,
        ninth: false,
        frame_error: true,
        parity_error: true,
    });

    // Act
    cpu.run_cycles(240);

    // Assert
    assert_eq!(cpu.data[0x0100], RXC | UDRE | FE, "UPE stays clear without parity");
    assert_eq!(cpu.data[0x0101], 0x33);
}

#[test]
fn a_start_while_the_shift_register_waits_with_a_full_fifo_raises_dor_and_drops_the_frame() {
    // Arrange
    let mut source = delay_loop("wait", 230);
    source.push_str(
        "\
        LDS r17, 0xC0
        STS 0x0100, r17
        LDS r17, 0xC6
        STS 0x0101, r17
        LDS r17, 0xC0
        STS 0x0102, r17
        LDS r17, 0xC6
        STS 0x0103, r17
        LDS r17, 0xC6
        STS 0x0104, r17
        LDS r17, 0xC0
        STS 0x0105, r17
        LDS r17, 0xC6
        STS 0x0106, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(words(&source));
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = RXEN;
    for value in [0x41, 0x42, 0x43, 0x44] {
        cpu.serial_receive(value);
    }

    // Act: frames end at 160, 320, 480 and 640; the reads start at 690.
    cpu.run_cycles(800);

    // Assert
    assert_eq!(cpu.data[0x0100], RXC | DOR | UDRE, "the fourth frame overran");
    assert_eq!(cpu.data[0x0101], 0x41);
    assert_eq!(
        cpu.data[0x0102],
        RXC | UDRE,
        "popping promotes the waiting frame and clears DOR"
    );
    assert_eq!(cpu.data[0x0103], 0x42);
    assert_eq!(cpu.data[0x0104], 0x43, "the waiting frame was kept, the fourth was lost");
    assert_eq!(cpu.data[0x0105], UDRE);
    assert_eq!(cpu.data[0x0106], 0);
}

#[test]
fn clearing_rxen_flushes_buffered_and_pending_frames_until_it_is_enabled_again() {
    // Arrange
    let mut source = delay_loop("wait", 110);
    source.push_str(
        "\
        LDI r16, 0x00
        STS 0xC1, r16
        LDS r17, 0xC0
        STS 0x0100, r17
        LDS r17, 0xC6
        STS 0x0101, r17
        LDI r16, 0x10
        STS 0xC1, r16
poll:   LDS r17, 0xC0
        ANDI r17, 0x80
        BREQ poll
        LDS r17, 0xC6
        STS 0x0102, r17
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(words(&source));
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = RXEN;
    for value in [0x41, 0x42, 0x43, 0x44] {
        cpu.serial_receive(value);
    }

    // Act: RXEN is cleared at cycle 331, while frames A and B are buffered
    // and C is being received on the wire.
    cpu.run_cycles(800);

    // Assert
    assert_eq!(cpu.data[0x0100], UDRE, "RXC, DOR and the error flags are clear");
    assert_eq!(cpu.data[0x0101], 0, "UDR reads zero while RXEN is clear");
    assert_eq!(cpu.data[0x0102], 0, "no flushed frame arrived after re-enabling");

    // Act: a new frame offered with RXEN set arrives normally.
    cpu.serial_receive(0x45);
    cpu.run_cycles(200);

    // Assert
    assert_eq!(cpu.data[0x0102], 0x45);
    assert_eq!(cpu.data[UCSR0A], UDRE);
}

#[test]
fn frames_offered_while_rxen_is_clear_are_ignored() {
    // Arrange
    let mut cpu = Cpu::new(vec![0u16; 400]);
    cpu.data[UCSR0C] = 0x06;

    // Act
    cpu.serial_receive(0x41);
    cpu.run_cycles(200);

    // Assert
    assert_eq!(cpu.data[UCSR0A] & RXC, 0);

    // Act: enabling the receiver later does not resurrect the ignored frame.
    cpu.data[UCSR0B] = RXEN;
    cpu.run_cycles(200);

    // Assert
    assert_eq!(cpu.data[UCSR0A] & RXC, 0);
    cpu.serial_receive(0x42);
    cpu.run_cycles(160);
    assert_eq!(cpu.data[UCSR0A] & RXC, RXC);
}

#[test]
fn reset_clears_the_capture_log_and_pending_usart_work() {
    // Arrange
    let program = words(
        "\
        LDI r16, 0x41
        STS 0xC6, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = TXEN | RXEN;
    cpu.run_cycles(200);
    assert_eq!(cpu.serial_capture().len(), 1);
    cpu.serial_receive(0x42);
    cpu.run_cycles(10);

    // Act
    cpu.reset();

    // Assert
    assert!(cpu.serial_capture().is_empty());
    assert_eq!(cpu.data[UCSR0A], UDRE);
    cpu.data[UCSR0B] = RXEN;
    cpu.run_cycles(200);
    assert_eq!(cpu.data[UCSR0A] & RXC, 0, "the in-flight frame was dropped");
}

// -- interrupts ------------------------------------------------------------

#[test]
fn rxc_interrupt_vectors_at_18_and_re_fires_while_the_fifo_has_data() {
    // Arrange
    let program = words(
        "\
        SEI
loop:   RJMP loop
        _LOC 72
        LDS r17, 0xC6
        STS 0x0100, r17
        LDS r18, 0x0110
        INC r18
        STS 0x0110, r18
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = RXCIE | RXEN;
    cpu.serial_receive(0x41);
    cpu.serial_receive(0x42);

    // Act
    cpu.run_cycles(500);

    // Assert
    assert_eq!(cpu.data[0x0110], 2, "RXC is level-triggered while data remains");
    assert_eq!(cpu.data[0x0100], 0x42);
    assert_eq!(cpu.data[UCSR0A], UDRE);
}

#[test]
fn udre_interrupt_vectors_at_19_and_captures_the_written_byte() {
    // Arrange
    let program = words(
        "\
        SEI
loop:   RJMP loop
        _LOC 76
        LDI r16, 0x55
        STS 0xC6, r16
        LDI r16, 0x08
        STS 0xC1, r16
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = TXEN | UDRIE;

    // Act
    cpu.run_cycles(200);

    // Assert
    assert_eq!(
        cpu.serial_capture(),
        &[SerialByte {
            value: 0x55,
            ninth: false,
            at: 168,
        }]
    );
    assert_eq!(cpu.data[UCSR0B], TXEN, "the handler cleared UDRIE");
}

#[test]
fn txc_interrupt_vectors_at_20_and_entry_acknowledges_the_flag() {
    // Arrange
    let program = words(
        "\
        SEI
        LDI r16, 0x41
        STS 0xC6, r16
loop:   RJMP loop
        _LOC 80
        LDI r17, 1
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = TXEN | TXCIE;

    // Act
    cpu.run_cycles(300);

    // Assert
    assert_eq!(
        cpu.serial_capture(),
        &[SerialByte {
            value: 0x41,
            ninth: false,
            at: 162,
        }]
    );
    assert_eq!(cpu.data[0x0100], 1, "the handler ran exactly once");
    assert_eq!(cpu.data[UCSR0A] & TXC, 0, "vector 20 entry cleared TXC");
    assert_eq!(cpu.data[UCSR0A] & UDRE, UDRE);
}

#[test]
fn the_lowest_pending_vector_wins_between_rxc_and_txc() {
    // Arrange
    let program = words(
        "\
        LDI r16, 0x41
        STS 0xC6, r16
        LDI r18, 60
delay:  DEC r18
        BRNE delay
        SEI
loop:   RJMP loop
        _LOC 72
        RJMP rx_handler
        _LOC 76
        RJMP udre_handler
        _LOC 80
        RJMP txc_handler
rx_handler:
        LDS r18, 0x0110
        INC r18
        STS 0x0110, r18
        STS 0x0100, r18
        LDS r17, 0xC6
        RETI
udre_handler:
        RETI
txc_handler:
        LDS r18, 0x0110
        INC r18
        STS 0x0110, r18
        STS 0x0101, r18
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = TXEN | TXCIE | RXCIE | RXEN;
    cpu.serial_receive(0x55);

    // Act
    cpu.run_cycles(400);

    // Assert
    assert_eq!(cpu.data[0x0100], 1, "RX vector 18 ran first");
    assert_eq!(cpu.data[0x0101], 2, "TXC vector 20 ran second");
    assert_eq!(cpu.data[0x0110], 2);
}

#[test]
fn the_lowest_pending_vector_wins_between_a_timer_and_rxc() {
    // Arrange
    let mut source = delay_loop("wait", 60);
    source.push_str(
        "\
        SEI
loop:   RJMP loop
        _LOC 64
        RJMP timer_handler
        _LOC 72
        RJMP rx_handler
timer_handler:
        LDS r18, 0x0110
        INC r18
        STS 0x0110, r18
        STS 0x0100, r18
        RETI
rx_handler:
        LDS r18, 0x0110
        INC r18
        STS 0x0110, r18
        STS 0x0101, r18
        LDS r17, 0xC6
        RETI
",
    );
    let mut cpu = Cpu::new(words(&source));
    cpu.data[TIFR0] = 0x01; // TOV0 pending
    cpu.data[TIMSK0] = 0x01; // TOIE0
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = RXCIE | RXEN;
    cpu.serial_receive(0x55);

    // Act
    cpu.run_cycles(400);

    // Assert
    assert_eq!(cpu.data[0x0100], 1, "Timer0 overflow vector 16 ran first");
    assert_eq!(cpu.data[0x0101], 2, "RX vector 18 ran second");
    assert_eq!(cpu.data[0x0110], 2);
}

// -- sleep -----------------------------------------------------------------

#[test]
fn idle_sleep_keeps_the_usart_clocked_and_rxc_wakes_the_core() {
    // Arrange
    let program = words(
        "\
        SEI
        SLEEP
loop:   RJMP loop
        _LOC 72
        LDS r17, 0xC6
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[SMCR] = 0x01; // sleep enable, idle
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = RXCIE | RXEN;
    cpu.serial_receive(0x41);

    // Act: SEI and SLEEP enter idle at cycle 2.
    cpu.run_cycles(1);
    cpu.run_cycles(1);
    assert!(cpu.sleeping());
    assert_eq!(cpu.wake_cycles(), 4);

    // The frame completes at cycle 160 while the core sleeps.
    cpu.run_cycles(157);
    assert_eq!(cpu.cycles, 159);
    assert_eq!(cpu.data[UCSR0A] & RXC, 0);
    assert!(cpu.sleeping());

    cpu.run_cycles(1);
    assert_eq!(cpu.cycles, 160);
    assert_eq!(cpu.data[UCSR0A] & RXC, RXC, "the idle USART kept counting");
    assert!(cpu.sleeping());

    // Assert: four wake cycles plus four interrupt-entry cycles.
    let wake = cpu.run_cycles(1);
    assert_eq!(wake.cycles, 8);
    assert_eq!(cpu.cycles, 168);
    assert!(!cpu.sleeping());
    assert_eq!(cpu.pc, 36, "RX vector 18 is at word 36");

    cpu.run_cycles(20);
    assert_eq!(cpu.data[0x0100], 0x41);
    assert_eq!(cpu.data[UCSR0A], UDRE);
}

#[test]
fn a_frame_offered_during_idle_sleep_wakes_the_core() {
    // Arrange
    let program = words(
        "\
        SEI
        SLEEP
loop:   RJMP loop
        _LOC 72
        LDS r17, 0xC6
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[SMCR] = 0x01;
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = RXCIE | RXEN;

    // Act: an enabled receiver is a wake source even before a frame exists.
    cpu.run_cycles(1);
    cpu.run_cycles(1);
    assert!(cpu.sleeping());
    assert!(!cpu.is_idle(), "RXCIE and RXEN keep the core wakeable");
    cpu.run_cycles(100);
    assert_eq!(cpu.cycles, 102);
    assert!(cpu.sleeping());

    // Offer a frame while the core sleeps; it ends at cycle 102 + 160.
    cpu.serial_receive(0x42);
    cpu.run_cycles(160);
    assert_eq!(cpu.cycles, 262);
    assert_eq!(cpu.data[UCSR0A] & RXC, RXC);
    assert!(cpu.sleeping());

    // Assert
    let wake = cpu.run_cycles(1);
    assert_eq!(wake.cycles, 8);
    assert_eq!(cpu.cycles, 270);
    assert_eq!(cpu.pc, 36);
    cpu.run_cycles(20);
    assert_eq!(cpu.data[0x0100], 0x42);
}

#[test]
fn a_frame_in_flight_during_idle_sleep_wakes_the_core_on_txc() {
    // Arrange
    let program = words(
        "\
        LDI r16, 0x41
        STS 0xC6, r16
        SEI
        SLEEP
loop:   RJMP loop
        _LOC 80
        LDI r17, 1
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[SMCR] = 0x01;
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = TXEN | TXCIE;

    // Act: the byte starts at cycle 1 and ends at cycle 161.
    cpu.run_cycles(5);
    assert!(cpu.sleeping(), "the TXC interrupt can still complete");
    assert!(!cpu.is_idle());

    cpu.run_cycles(156);
    assert_eq!(cpu.cycles, 161);
    assert!(cpu.sleeping());
    assert_eq!(cpu.data[UCSR0A] & TXC, TXC);

    // Assert: wake and vector 20 entry, which acknowledges TXC in the image.
    let wake = cpu.run_cycles(1);
    assert_eq!(wake.cycles, 8);
    assert_eq!(cpu.cycles, 169);
    assert!(!cpu.sleeping());
    assert_eq!(cpu.pc, 40, "TXC vector 20 is at word 40");
    assert_eq!(cpu.data[UCSR0A] & TXC, 0);

    cpu.run_cycles(20);
    assert_eq!(cpu.data[0x0100], 1);
}

#[test]
fn power_down_stops_the_usart_clock_so_it_cannot_wake_the_core() {
    // Arrange
    let program = words(
        "\
        SEI
        SLEEP
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[SMCR] = 0x05; // sleep enable, power-down
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = RXCIE | RXEN;
    cpu.serial_receive(0x41);

    // Act: SEI and SLEEP enter power-down at cycle 2.
    cpu.run_cycles(1);
    let sleep = cpu.run_cycles(1);
    assert_eq!(sleep.cycles, 1);
    assert!(cpu.sleeping());
    let stopped = cpu.run_cycles(500);

    // Assert
    assert!(cpu.is_idle(), "only idle mode clocks the USART");
    assert_eq!(stopped.cycles, 0, "nothing can wake a power-down core");
    assert_eq!(cpu.cycles, 2);
    assert!(cpu.sleeping());
    assert_eq!(cpu.data[UCSR0A] & RXC, 0);
}

#[test]
fn standby_sleep_pauses_usart_deadlines_while_the_wake_timer_runs() {
    // Arrange
    let program = words(
        "\
        SEI
        SLEEP
loop:   RJMP loop
        _LOC 64
        LDI r17, 1
        STS 0x0100, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[SMCR] = 0x0d; // sleep enable, standby (mode 6)
    cpu.data[TCCR0B] = 0x01;
    cpu.data[TCNT0] = 0xfc;
    cpu.data[TIMSK0] = 0x01;
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = RXEN;
    cpu.serial_receive(0x41);

    // Act: Timer0 overflows at cycle 4; the six sleeping cycles pause the
    // 160-cycle frame deadline (two sleep steps plus four wake cycles).
    cpu.run_cycles(164);

    // Assert: the timer handler ran, but the frame ends at 166, not 160.
    assert_eq!(cpu.data[0x0100], 1);
    assert_eq!(cpu.cycles, 165);
    assert!(!cpu.sleeping());
    assert_eq!(cpu.data[UCSR0A] & RXC, 0);

    cpu.run_cycles(1);
    assert_eq!(cpu.cycles, 167);
    assert_eq!(cpu.data[UCSR0A] & RXC, RXC, "the paused deadline was 166");
}

#[test]
fn a_pending_udre_interrupt_wakes_idle_sleep() {
    // Arrange
    let program = words(
        "\
        SEI
        SLEEP
loop:   RJMP loop
        _LOC 76
        LDI r17, 1
        STS 0x0100, r17
        LDI r17, 0x08
        STS 0xC1, r17
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[SMCR] = 0x01;
    cpu.data[UCSR0C] = 0x06;
    cpu.data[UCSR0B] = TXEN | UDRIE;

    // Act: SEI and SLEEP enter idle at cycle 2 with UDRE already pending.
    cpu.run_cycles(1);
    cpu.run_cycles(1);
    assert!(cpu.sleeping());
    assert!(!cpu.is_idle(), "UDRIE with UDRE set is a wake source");

    let wake = cpu.run_cycles(1);

    // Assert
    assert_eq!(wake.cycles, 8, "four wake cycles plus four entry cycles");
    assert_eq!(cpu.cycles, 10);
    assert_eq!(cpu.pc, 38, "UDRE vector 19 is at word 38");
    assert!(!cpu.sleeping());
    cpu.run_cycles(20);
    assert_eq!(cpu.data[0x0100], 1);
    assert_eq!(cpu.data[UCSR0B], TXEN, "the handler cleared UDRIE");
}
