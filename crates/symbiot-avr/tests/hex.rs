//! Intel HEX parsing and loading into the core's flash.

use symbiot_avr::{looks_like_hex, parse_hex, Cpu, HexError, LoadError};

fn hex_record(kind: u8, offset: u16, data: &[u8]) -> String {
    let mut bytes = vec![data.len() as u8, (offset >> 8) as u8, offset as u8, kind];
    bytes.extend_from_slice(data);
    let sum = bytes
        .iter()
        .fold(0u8, |sum, byte| sum.wrapping_add(*byte));
    bytes.push(sum.wrapping_neg());
    let mut line = String::from(":");
    for byte in bytes {
        line.push_str(&format!("{byte:02X}"));
    }
    line.push('\n');
    line
}

fn new_cpu() -> Cpu {
    Cpu::new(Vec::new())
}

#[test]
fn a_valid_image_loads_little_endian_and_runs() {
    let hex = "\
:080000000FEF11E0010FFFCF2B\n\
:00000001FF\n";
    let image = parse_hex(hex).expect("the records are valid");
    assert_eq!(image.len(), 8);

    let mut cpu = new_cpu();
    cpu.load_hex(hex).expect("the image fits an ATmega328P");
    assert_eq!(cpu.flash[0], 0xEF0F);
    assert_eq!(cpu.flash[1], 0xE011);
    assert_eq!(cpu.flash[2], 0x0F01);
    assert_eq!(cpu.flash[3], 0xCFFF);
    assert_eq!(cpu.flash[4], 0x0000, "flash past the image stays NOP");

    let ran = cpu.run_cycles(3);
    assert_eq!(ran.cycles, 3);
    assert_eq!(cpu.data[16], 0x00, "0xff + 1 wraps");
    assert_eq!(cpu.data[95] & 1, 1, "the carry flag is set");
}

#[test]
fn holes_and_an_odd_tail_are_erased_flash() {
    let mut hex = hex_record(0x00, 0x0000, &[0x11, 0x22]);
    hex.push_str(&hex_record(0x00, 0x0004, &[0x55]));
    let image = parse_hex(&hex).expect("the records are valid");
    assert_eq!(image, vec![0x11, 0x22, 0xFF, 0xFF, 0x55]);

    let mut cpu = new_cpu();
    cpu.load_hex(&hex).expect("the image fits");
    assert_eq!(cpu.flash[0], 0x2211);
    assert_eq!(cpu.flash[1], 0xFFFF, "a hole reads as erased flash");
    assert_eq!(cpu.flash[2], 0xFF55, "an odd last byte pairs with 0xFF");
    assert_eq!(cpu.flash[3], 0x0000, "flash past the image is left alone");
}

#[test]
fn a_bad_checksum_is_refused_without_touching_flash() {
    let error = parse_hex(":0100000000fe\n").expect_err("the checksum is wrong");
    assert_eq!(
        error,
        HexError::BadChecksum {
            line: 1,
            expected: 0xFF,
            found: 0xFE,
        }
    );
    assert_eq!(
        error.to_string(),
        "line 1: checksum 0xfe does not match 0xff"
    );

    let mut cpu = Cpu::new(vec![0xE200]);
    assert_eq!(
        cpu.load_hex(":0100000000fe\n"),
        Err(LoadError::Hex(HexError::BadChecksum {
            line: 1,
            expected: 0xFF,
            found: 0xFE,
        }))
    );
    assert_eq!(cpu.flash[0], 0xE200, "a refused image writes nothing");
}

#[test]
fn line_syntax_errors_carry_their_line_number() {
    assert_eq!(
        parse_hex("\n0100000000FF\n"),
        Err(HexError::MissingColon { line: 2 })
    );
    assert_eq!(
        parse_hex(":0100000000F\n"),
        Err(HexError::OddLength { line: 1 })
    );
    assert_eq!(
        parse_hex(":0100000000FG\n"),
        Err(HexError::NotHex { line: 1 })
    );
    assert_eq!(
        parse_hex(":01000000FF\n"),
        Err(HexError::Truncated { line: 1 })
    );
    assert_eq!(
        parse_hex(":00\n"),
        Err(HexError::Truncated { line: 1 })
    );
}

#[test]
fn extended_records_with_the_wrong_length_are_truncated() {
    let hex = hex_record(0x02, 0x0000, &[0x10]) + &hex_record(0x04, 0x0000, &[0x00]);
    assert_eq!(
        parse_hex(&hex),
        Err(HexError::Truncated { line: 1 })
    );
    assert_eq!(
        parse_hex(&hex_record(0x04, 0x0000, &[0x00])),
        Err(HexError::Truncated { line: 1 })
    );
}

#[test]
fn unknown_record_types_are_refused() {
    let hex = hex_record(0x06, 0x0000, &[]);
    assert_eq!(
        parse_hex(&hex),
        Err(HexError::UnsupportedRecord {
            line: 1,
            kind: 0x06,
        })
    );
}

#[test]
fn addresses_past_the_256k_image_are_out_of_range() {
    let mut hex = hex_record(0x04, 0x0000, &[0x00, 0x04]);
    hex.push_str(&hex_record(0x00, 0x0000, &[0xAA]));
    assert_eq!(
        parse_hex(&hex),
        Err(HexError::AddressOutOfRange {
            line: 2,
            address: 0x40000,
        })
    );
}

#[test]
fn extended_linear_address_loads_upper_flash_only_where_it_fits() {
    let mut hex = hex_record(0x04, 0x0000, &[0x00, 0x01]);
    hex.push_str(&hex_record(0x00, 0x0000, &[0xAA, 0xBB]));
    let image = parse_hex(&hex).expect("an image past 32 KiB is valid");
    assert_eq!(image.len(), 0x10002);
    assert_eq!(&image[0x10000..0x10002], &[0xAA, 0xBB]);
    assert_eq!(image[0], 0xFF, "everything below the record is erased");

    let mut small = new_cpu();
    assert_eq!(small.load_hex(&hex), Err(LoadError::NotInFlash));
    assert_eq!(small.flash[0], 0x0000, "the image was not partially loaded");

    let mut large = Cpu::with_memory(vec![0; 0x20000], 0x800);
    large.load_hex(&hex).expect("256 KiB of flash has room");
    assert_eq!(large.flash[0], 0xFFFF, "the hole is erased flash");
    assert_eq!(large.flash[0x8000], 0xBBAA);
    assert_eq!(large.flash[0x8001], 0x0000, "flash past the image keeps its NOP");
}

#[test]
fn segment_and_start_records_are_understood() {
    let mut hex = hex_record(0x02, 0x0000, &[0x10, 0x00]);
    hex.push_str(&hex_record(0x00, 0x0002, &[0xCC]));
    hex.push_str(&hex_record(0x03, 0x0000, &[0x12, 0x34]));
    hex.push_str(&hex_record(0x05, 0x0000, &[0x00, 0x00]));
    let image = parse_hex(&hex).expect("segment and start records are valid");
    assert_eq!(image.len(), 0x10003);
    assert_eq!(image[0x10002], 0xCC);
    assert_eq!(image[0], 0xFF);
}

#[test]
fn an_end_of_file_record_stops_parsing() {
    assert_eq!(parse_hex(":00000001FF\ngarbage after eof\n"), Ok(Vec::new()));
    assert_eq!(parse_hex(""), Ok(Vec::new()));
}

#[test]
fn looks_like_hex_checks_the_first_non_space_byte() {
    assert!(looks_like_hex(b"\r\n  :00000001FF\n"));
    assert!(!looks_like_hex(b"\x00\x01"));
    assert!(!looks_like_hex(b""));
}
