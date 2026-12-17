//! The mini-assembler: encodings, labels, directives and errors.

use symbiot_avr::{assemble, Assembly};

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the source assembles").words
}

fn single(source: &str) -> u16 {
    let words = words(source);
    assert_eq!(words.len(), 1, "expected one word: {source}");
    words[0]
}

fn error(source: &str) -> String {
    let errors = assemble(source).expect_err("the source must fail");
    assert_eq!(errors.len(), 1, "{errors:?}");
    errors[0].to_string()
}

#[test]
fn assembles_the_blink_program_word_for_word() {
    let source = "\
; PB5 blink, the same program as tests/blink.rs
        LDI r16, 0x20   ; PB5 mask
        OUT 0x04, r16   ; DDRB
toggle:
        OUT 0x03, r16   ; PINB toggles PB5
        LDI r24, 0x00
        LDI r25, 0x10
delay:
        SBIW r24, 1
        BRNE delay
        RJMP toggle
";
    let assembly = assemble(source).expect("the blink assembles");
    assert_eq!(
        assembly.words,
        vec![0xE200, 0xB904, 0xB903, 0xE080, 0xE190, 0x9701, 0xF7F1, 0xCFFA]
    );
    assert_eq!(assembly.labels.get("toggle"), Some(&4));
    assert_eq!(assembly.labels.get("delay"), Some(&10));
}

#[test]
fn assembles_register_and_immediate_instructions() {
    let cases: &[(&str, u16)] = &[
        ("ADD r16, r11", 0x0D0B),
        ("ADC r0, r1", 0x1C01),
        ("AND r5, r2", 0x2052),
        ("EOR r16, r0", 0x2500),
        ("OR r5, r2", 0x2852),
        ("MOV r7, r8", 0x2C78),
        ("CPC r27, r18", 0x07B2),
        ("CPC r24, r1", 0x0581),
        ("CPSE r2, r3", 0x1023),
        ("MUL r5, r6", 0x9C56),
        ("MULS r18, r19", 0x0223),
        ("MULSU r16, r17", 0x0301),
        ("FMUL r16, r17", 0x0309),
        ("FMULS r16, r17", 0x0381),
        ("FMULSU r16, r17", 0x0389),
        ("MOVW r26, r22", 0x01DB),
        ("LDI r28, 0xff", 0xEFCF),
        ("CPI r26, 0x9", 0x30A9),
        ("ANDI r21, 0x0f", 0x705F),
        ("ORI r22, 0x81", 0x6861),
        ("SBCI r23, 3", 0x4073),
        ("SUBI r16, 0x20", 0x5200),
        ("SBR r22, 0x81", 0x6861),
        ("CRB r22, 0x7e", 0x7861),
        ("SER r31", 0xEFFF),
        ("DES 5", 0x945B),
        ("LSR r7", 0x9476),
        ("ROR r0", 0x9407),
        ("NEG r20", 0x9541),
        ("INC r5", 0x9453),
        ("SWAP r1", 0x9412),
        ("ASR r7", 0x9475),
        ("COM r3", 0x9430),
        ("CP r16, r1", 0x1501),
        ("DEC r5", 0x945A),
        ("SBC r5, r2", 0x0852),
        ("SUB r16, r1", 0x1901),
        ("ADIW r24, 1", 0x9601),
    ];
    for &(source, expected) in cases {
        assert_eq!(single(source), expected, "{source}");
    }
}

#[test]
fn assembles_reference_aliases_and_io_instructions() {
    let cases: &[(&str, u16)] = &[
        ("CLR r16", 0x2700),
        ("TST r16", 0x2300),
        ("LSL r16", 0x0F00),
        ("ROL r16", 0x1F00),
        ("IN r5, 0xb", 0xB05B),
        ("OUT 0x3f, r1", 0xBE1F),
        ("BCLR 2", 0x94A8),
        ("BSET 2", 0x9428),
        ("CBI 0xc, 5", 0x9865),
        ("SBI 0x0c, 5", 0x9A65),
        ("SBIC 0x0c, 5", 0x9965),
        ("SBIS 0x0c, 5", 0x9B65),
        ("BLD r4, 7", 0xF847),
        ("BST r4, 7", 0xFA47),
        ("SBRC r16, 3", 0xFD03),
        ("SBRS r16, 3", 0xFF03),
        ("SEC", 0x9408),
        ("SEI", 0x9478),
        ("CLI", 0x94F8),
        ("CLC", 0x9488),
        ("CLH", 0x94D8),
        ("CLN", 0x94A8),
        ("CLS", 0x94C8),
        ("CLT", 0x94E8),
        ("CLV", 0x94B8),
        ("CLZ", 0x9498),
        ("SEH", 0x9458),
        ("SEN", 0x9428),
        ("SES", 0x9448),
        ("SET", 0x9468),
        ("SEV", 0x9438),
        ("SEZ", 0x9418),
        ("NOP", 0x0000),
        ("BREAK", 0x9598),
        ("ICALL", 0x9509),
        ("IJMP", 0x9409),
        ("EICALL", 0x9519),
        ("EIJMP", 0x9419),
        ("RET", 0x9508),
        ("RETI", 0x9518),
        ("SLEEP", 0x9588),
        ("WDR", 0x95A8),
    ];
    for &(source, expected) in cases {
        assert_eq!(single(source), expected, "{source}");
    }
}

#[test]
fn assembles_branches_and_absolute_jumps() {
    let cases: &[(&str, u16)] = &[
        ("BRBC 0, +8", 0xF420),
        ("BRBS 3, 92", 0xF173),
        ("BRBS 3, -4", 0xF3F3),
        ("BREQ next\nnext:", 0xF001),
        ("BRNE next\nnext:", 0xF401),
        ("RCALL +6", 0xD003),
        ("RCALL -4", 0xDFFE),
        ("RJMP 2", 0xC001),
    ];
    for &(source, expected) in cases {
        assert_eq!(single(source), expected, "{source}");
    }

    assert_eq!(words("CALL 0xb8"), vec![0x940E, 0x005C]);
    assert_eq!(words("JMP 0xb8"), vec![0x940C, 0x005C]);
    assert_eq!(words("JMP loop\nloop:"), vec![0x940C, 0x0002]);
    assert_eq!(words("CALL target\nNOP\ntarget: RET"), vec![0x940E, 0x0003, 0x0000, 0x9508]);

    let aliases: &[(&str, u16)] = &[
        ("BRCC 0", 0xF400),
        ("BRCS 0", 0xF000),
        ("BRGE 0", 0xF404),
        ("BRHC 0", 0xF405),
        ("BRHS 0", 0xF005),
        ("BRID 0", 0xF407),
        ("BRIE 0", 0xF007),
        ("BRLO 0", 0xF000),
        ("BRLT 0", 0xF004),
        ("BRMI 0", 0xF002),
        ("BRPL 0", 0xF402),
        ("BRSH 0", 0xF400),
        ("BRTC 0", 0xF406),
        ("BRTS 0", 0xF006),
        ("BRVC 0", 0xF403),
        ("BRVS 0", 0xF003),
    ];
    for &(source, expected) in aliases {
        assert_eq!(single(source), expected, "{source}");
    }
}

#[test]
fn assembles_load_store_and_program_memory_instructions() {
    let cases: &[(&str, u16)] = &[
        ("LD r1, X", 0x901C),
        ("LD r17, X+", 0x911D),
        ("LD r1, -X", 0x901E),
        ("LD r8, Y", 0x8088),
        ("LD r3, Y+", 0x9039),
        ("LD r0, -Y", 0x900A),
        ("LDD r4, Y+2", 0x804A),
        ("LD r5, Z", 0x8050),
        ("LD r7, Z+", 0x9071),
        ("LD r0, -Z", 0x9002),
        ("LDD r15, Z+31", 0x8CF7),
        ("ST X, r1", 0x921C),
        ("ST X+, r1", 0x921D),
        ("ST -X, r17", 0x931E),
        ("ST Y, r2", 0x8228),
        ("ST Y+, r1", 0x9219),
        ("ST -Y, r1", 0x921A),
        ("STD Y+17, r0", 0x8A09),
        ("ST Z, r16", 0x8300),
        ("ST Z+, r0", 0x9201),
        ("ST -Z, r16", 0x9302),
        ("STD Z+1, r0", 0x8201),
        ("LPM", 0x95C8),
        ("LPM r2, Z", 0x9024),
        ("LPM r1, Z+", 0x9015),
        ("ELPM", 0x95D8),
        ("ELPM r2, Z", 0x9026),
        ("ELPM r1, Z+", 0x9017),
        ("SPM", 0x95E8),
        ("SPM Z+", 0x95F8),
        ("LAC Z, r19", 0x9336),
        ("LAS Z, r17", 0x9315),
        ("LAT Z, r0", 0x9207),
        ("XCH Z, r21", 0x9354),
        ("POP r26", 0x91AF),
        ("PUSH r11", 0x92BF),
        ("STD Z+63, r0", 0xAE07),
    ];
    for &(source, expected) in cases {
        assert_eq!(single(source), expected, "{source}");
    }
    assert_eq!(words("LDS r5, 0x150"), vec![0x9050, 0x0150]);
    assert_eq!(words("STS 0x151, r31"), vec![0x93F0, 0x0151]);
}

#[test]
fn directives_replace_tokens_place_words_and_set_location() {
    let source = "\
_REPLACE PORTB, 0x05
_REPLACE MASK, 0x20
_LOC 4
_IW 0x1234
here: LDI r16, MASK
      OUT PORTB, r16
";
    let assembly: Assembly = assemble(source).expect("the directives assemble");
    assert_eq!(
        assembly.words,
        vec![0x0000, 0x0000, 0x1234, 0xE200, 0xB905]
    );
    assert_eq!(assembly.labels.get("here"), Some(&6));
}

#[test]
fn comments_blank_lines_and_case_are_ignored() {
    let source = "# leading comment\n\n  ldi R16, 0X20 ; trailing\n  out 0x04, r16 # also trailing\n";
    assert_eq!(words(source), vec![0xE200, 0xB904]);
    let empty = assemble(" \n; only a comment\n").expect("empty source assembles");
    assert_eq!(empty, Assembly::default());
}

#[test]
fn errors_carry_one_based_line_numbers_and_produce_no_words() {
    let message = error("LDI r15, 20");
    assert!(message.starts_with("line 1:"), "{message}");
    assert!(message.contains("out of range"), "{message}");

    let errors = assemble("NOP\nFOO r1").expect_err("the unknown instruction fails");
    assert_eq!(errors.len(), 1);
    assert_eq!(errors[0].line, 2);
    assert!(errors[0].message.contains("unknown instruction"), "{errors:?}");

    let message = error("NOP\nRJMP nowhere");
    assert!(message.starts_with("line 2:"), "{message}");
    assert!(message.contains("unknown label"), "{message}");

    let errors = assemble("LDI r15, 1\nNOP\nFOO").expect_err("two bad lines");
    assert_eq!(errors.len(), 2);
    assert_eq!(errors[0].line, 1);
    assert_eq!(errors[1].line, 3);
}

#[test]
fn invalid_operands_and_ranges_are_reported() {
    let cases = [
        "LDI r16, 0x100",
        "LDI r16",
        "LDD r1, Z+64",
        "LDD r1, Y-2",
        "ADIW r25, 1",
        "RJMP 5000",
        "CALL 0x500000",
        "NOP r1",
        "_LOC 3",
        "_LOC nope",
        "_IW 0x10000",
        "_REPLACE ONLY_ONE",
        "LAC r0, r1",
        "SPM r0",
    ];
    for source in cases {
        let message = error(source);
        assert!(message.starts_with("line 1:"), "{source}: {message}");
    }
}
