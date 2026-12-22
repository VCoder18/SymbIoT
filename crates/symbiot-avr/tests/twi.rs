//! The ATmega328P TWI controller in master mode: reset values, register
//! protocol, the SCL period, the master write and read sequences with their
//! status codes, repeated START, disabling, interrupts and sleep behaviour.

use symbiot_avr::{assemble, Cpu, TwiWrite};

// Data-space addresses (datasheet I/O address + 0x20).
const TWBR: usize = 0xb8;
const TWSR: usize = 0xb9;
const TWAR: usize = 0xba;
const TWDR: usize = 0xbb;
const TWCR: usize = 0xbc;
const TWAMR: usize = 0xbd;

const TWINT: u8 = 0x80;
const TWSTA: u8 = 0x20;
const TWSTO: u8 = 0x10;
const TWEN: u8 = 0x04;
const TWIE: u8 = 0x01;

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

/// A linear test program that tracks the CPU cycle at which each register
/// write hook runs, so deadline tests can stop one cycle before a transfer
/// completes and one cycle after.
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

    /// Emits LDI + STS for `addr <- value` and returns the cycle at which the
    /// write hook runs: after the LDI, before the STS adds its second cycle.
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
fn reset_restores_datasheet_defaults_and_drops_recorded_writes() {
    // Arrange: a master write with non-default register settings, queued
    // read bytes and one completed transaction.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x0c
        STS 0xB8, r16       ; TWBR
        LDI r16, 0x01
        STS 0xB9, r16       ; TWSR prescaler 4x
        LDI r16, 0x42
        STS 0xBA, r16       ; TWAR
        LDI r16, 0x7f
        STS 0xBD, r16       ; TWAMR
        LDI r16, 0x04
        STS 0xBC, r16       ; TWEN
        LDI r16, 0xa4
        STS 0xBC, r16       ; START
w1:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w1
        LDI r16, 0x40       ; SLA+W, address 0x20
        STS 0xBB, r16
        LDI r16, 0x84
        STS 0xBC, r16
w2:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w2
        LDI r16, 0x77
        STS 0xBB, r16
        LDI r16, 0x84
        STS 0xBC, r16
w3:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w3
        LDI r16, 0x94       ; STOP
        STS 0xBC, r16
loop:   RJMP loop
",
    ));
    cpu.twi_receive(0x66);
    cpu.run_cycles(5000);
    assert_eq!(cpu.data[TWBR], 0x0c);
    assert_eq!(cpu.data[TWAR], 0x42);
    assert_eq!(cpu.data[TWAMR], 0x7f);
    assert_eq!(
        cpu.twi_capture(),
        &[TwiWrite {
            address: 0x20,
            data: vec![0x77],
        }]
    );

    // Act
    cpu.reset();

    // Assert
    assert_eq!(cpu.data[TWBR], 0);
    assert_eq!(cpu.data[TWSR], 0xf8, "status is idle, prescaler zero");
    assert_eq!(cpu.data[TWAR], 0xfe);
    assert_eq!(cpu.data[TWDR], 0xff);
    assert_eq!(cpu.data[TWCR], 0);
    assert_eq!(cpu.data[TWAMR], 0);
    assert!(cpu.twi_capture().is_empty(), "recorded writes clear");
}

#[test]
fn register_protocol_stores_prescaler_control_and_masks_twsto() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0xff
        STS 0xB9, r16       ; TWSR: only TWPS1:0 store
        LDI r16, 0x5a
        STS 0xBA, r16       ; TWAR stores every bit
        LDI r16, 0xa7
        STS 0xBD, r16       ; TWAMR stores every bit
        LDI r16, 0x33
        STS 0xBB, r16       ; TWDR stores every bit
        LDI r16, 0x94       ; TWINT | TWSTO | TWEN
        STS 0xBC, r16
        LDS r17, 0xBC
        STS 0x0100, r17
        LDS r17, 0xB9
        STS 0x0101, r17
        LDS r17, 0xBA
        STS 0x0102, r17
        LDS r17, 0xBD
        STS 0x0103, r17
        LDS r17, 0xBB
        STS 0x0104, r17
loop:   RJMP loop
",
    ));

    // Act
    cpu.run_cycles(100);

    // Assert: TWSTO is a strobe and never reads back set; the status stays
    // idle with the written prescaler bits.
    assert_eq!(cpu.data[0x0100], 0x04, "TWSTO masked, TWEN kept, TWINT clear");
    assert_eq!(cpu.data[0x0101], 0xfb, "idle status | prescaler 3");
    assert_eq!(cpu.data[0x0102], 0x5a);
    assert_eq!(cpu.data[0x0103], 0xa7);
    assert_eq!(cpu.data[0x0104], 0x33);
}

#[test]
fn start_and_byte_timing_follow_the_scl_period_formula() {
    // Arrange: (TWBR, TWPS, one SCL period in CPU cycles) across the
    // prescaler range.
    let periods = [(12u8, 0u8, 40u64), (1, 0, 18), (1, 1, 24), (0, 3, 16)];

    for (twbr, twps, period) in periods {
        // Act: START completes one period after the TWCR write hook.
        let mut p = Program::new();
        p.write(TWBR, twbr);
        p.write(TWSR, twps);
        p.write(TWCR, TWEN);
        let start = p.write(TWCR, TWINT | TWSTA | TWEN);
        let program = p.finish();
        let mut cpu = Cpu::new(program);
        cpu.run_cycles(start + period - 1);
        let early = (cpu.data[TWCR] & TWINT, cpu.data[TWSR]);

        cpu.run_cycles(1);
        let late = (cpu.data[TWCR] & TWINT, cpu.data[TWSR]);

        // Assert
        assert_eq!(
            early,
            (0, 0xf8 | twps),
            "TWBR={twbr} TWPS={twps}: idle before {period}"
        );
        assert_ne!(late.0, 0, "TWBR={twbr} TWPS={twps}: TWINT after {period}");
        assert_eq!(late.1, 0x08 | twps, "TWBR={twbr} TWPS={twps}: START status");
    }
}

#[test]
fn an_addressed_byte_takes_nine_scl_periods() {
    // Arrange: TWBR = 1, prescaler 0 gives an 18-cycle period, so a byte
    // with its acknowledge clock lasts 162 cycles.
    let mut p = Program::new();
    p.write(TWBR, 1);
    p.write(TWSR, 0);
    p.write(TWCR, TWEN);
    let start = p.write(TWCR, TWINT | TWSTA | TWEN);
    // The STS finishes two cycles after its hook; run to the START deadline.
    p.nops((start + 18 - p.cycles) as usize);
    p.write(TWDR, 0x40); // SLA+W: address 0x20
    let address = p.write(TWCR, TWINT | TWEN);
    let program = p.finish();
    let mut cpu = Cpu::new(program);

    // Act: stop one cycle before the 162-cycle address byte finishes.
    cpu.run_cycles(address + 18 * 9 - 1);
    let early = (cpu.data[TWCR] & TWINT, cpu.data[TWSR]);

    cpu.run_cycles(1);
    let late = (cpu.data[TWCR] & TWINT, cpu.data[TWSR]);

    // Assert
    assert_eq!(early, (0, 0x08), "status is still START before the byte ends");
    assert_ne!(late.0, 0, "TWINT rises on completion");
    assert_eq!(late.1, 0x18, "SLA+W was acknowledged");
}

#[test]
fn a_master_write_transmits_start_address_and_data_and_records_the_transaction() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x0c
        STS 0xB8, r16       ; TWBR = 12 -> 40-cycle SCL period
        LDI r16, 0x04
        STS 0xBC, r16       ; TWEN
        LDI r16, 0xa4
        STS 0xBC, r16       ; START
w1:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w1
        LDS r18, 0xB9
        STS 0x0100, r18     ; 0x08
        LDI r16, 0x40       ; SLA+W, address 0x20
        STS 0xBB, r16
        LDI r16, 0x84
        STS 0xBC, r16
w2:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w2
        LDS r18, 0xB9
        STS 0x0101, r18     ; 0x18
        LDI r16, 0x3c
        STS 0xBB, r16       ; first data byte
        LDI r16, 0x84
        STS 0xBC, r16
w3:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w3
        LDS r18, 0xB9
        STS 0x0102, r18     ; 0x28
        LDI r16, 0x7f
        STS 0xBB, r16       ; second data byte
        LDI r16, 0x84
        STS 0xBC, r16
w4:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w4
        LDS r18, 0xB9
        STS 0x0103, r18     ; 0x28
        LDI r16, 0x94       ; TWINT | TWSTO | TWEN: STOP
        STS 0xBC, r16
loop:   RJMP loop
",
    ));

    // Act
    cpu.run_cycles(4000);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x08);
    assert_eq!(cpu.data[0x0101], 0x18);
    assert_eq!(cpu.data[0x0102], 0x28);
    assert_eq!(cpu.data[0x0103], 0x28);
    assert_eq!(
        cpu.twi_capture(),
        &[TwiWrite {
            address: 0x20,
            data: vec![0x3c, 0x7f],
        }]
    );
    assert_eq!(cpu.data[TWSR], 0xf8, "STOP returned to idle");
    assert_eq!(cpu.data[TWCR] & TWINT, 0);
    assert_eq!(cpu.data[TWCR] & TWSTO, 0, "TWSTO is not stored");
    assert_ne!(cpu.data[TWCR] & TWEN, 0);
    let taken = cpu.take_twi_capture();
    assert_eq!(taken.len(), 1);
    assert!(cpu.twi_capture().is_empty(), "take empties the record");
}

#[test]
fn a_master_read_acks_queued_bytes_and_nacks_the_last_with_nack() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x0c
        STS 0xB8, r16
        LDI r16, 0x04
        STS 0xBC, r16       ; TWEN
        LDI r16, 0xa4
        STS 0xBC, r16       ; START
r1:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ r1
        LDI r16, 0x41       ; SLA+R, address 0x20
        STS 0xBB, r16
        LDI r16, 0x84
        STS 0xBC, r16
r2:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ r2
        LDS r18, 0xB9
        STS 0x0100, r18     ; 0x40 SLA+R ACK
        LDI r16, 0xc4       ; TWINT | TWEA | TWEN: read and ACK
        STS 0xBC, r16
r3:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ r3
        LDS r18, 0xB9
        STS 0x0101, r18     ; 0x50 data ACK
        LDS r19, 0xBB
        STS 0x0110, r19     ; first byte
        LDI r16, 0xc4       ; read and ACK the second byte
        STS 0xBC, r16
r4:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ r4
        LDS r18, 0xB9
        STS 0x0102, r18     ; 0x50 data ACK
        LDS r19, 0xBB
        STS 0x0111, r19     ; second byte
        LDI r16, 0x84       ; no TWEA: read and NACK the last byte
        STS 0xBC, r16
r5:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ r5
        LDS r18, 0xB9
        STS 0x0103, r18     ; 0x58 data NACK
        LDS r19, 0xBB
        STS 0x0112, r19     ; empty queue reads 0xff
        LDI r16, 0x94       ; STOP
        STS 0xBC, r16
loop:   RJMP loop
",
    ));
    cpu.twi_receive(0x5a);
    cpu.twi_receive(0xc3);

    // Act
    cpu.run_cycles(4000);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x40);
    assert_eq!(cpu.data[0x0101], 0x50);
    assert_eq!(cpu.data[0x0110], 0x5a);
    assert_eq!(cpu.data[0x0102], 0x50);
    assert_eq!(cpu.data[0x0111], 0xc3);
    assert_eq!(cpu.data[0x0103], 0x58);
    assert_eq!(cpu.data[0x0112], 0xff);
    assert_eq!(cpu.data[TWSR], 0xf8);
    assert!(cpu.twi_capture().is_empty(), "reads record no writes");
}

#[test]
fn a_repeated_start_reports_0x10_and_closes_the_preceding_write() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x0c
        STS 0xB8, r16
        LDI r16, 0x04
        STS 0xBC, r16       ; TWEN
        LDI r16, 0xa4
        STS 0xBC, r16       ; START
w1:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w1
        LDI r16, 0x40       ; SLA+W, address 0x20
        STS 0xBB, r16
        LDI r16, 0x84
        STS 0xBC, r16
w2:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w2
        LDS r18, 0xB9
        STS 0x0100, r18     ; 0x18
        LDI r16, 0x11
        STS 0xBB, r16
        LDI r16, 0x84
        STS 0xBC, r16
w3:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w3
        LDS r18, 0xB9
        STS 0x0101, r18     ; 0x28
        LDI r16, 0xa4       ; repeated START
        STS 0xBC, r16
w4:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w4
        LDS r18, 0xB9
        STS 0x0102, r18     ; 0x10
        LDI r16, 0x41       ; SLA+R, address 0x20
        STS 0xBB, r16
        LDI r16, 0x84
        STS 0xBC, r16
w5:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w5
        LDS r18, 0xB9
        STS 0x0103, r18     ; 0x40
        LDI r16, 0x84       ; read with NACK
        STS 0xBC, r16
w6:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w6
        LDS r18, 0xB9
        STS 0x0104, r18     ; 0x58
        LDS r19, 0xBB
        STS 0x0110, r19
        LDI r16, 0x94       ; STOP
        STS 0xBC, r16
loop:   RJMP loop
",
    ));
    cpu.twi_receive(0x6b);

    // Act
    cpu.run_cycles(6000);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x18);
    assert_eq!(cpu.data[0x0101], 0x28);
    assert_eq!(cpu.data[0x0102], 0x10, "repeated START status");
    assert_eq!(cpu.data[0x0103], 0x40);
    assert_eq!(cpu.data[0x0104], 0x58);
    assert_eq!(cpu.data[0x0110], 0x6b);
    assert_eq!(
        cpu.twi_capture(),
        &[TwiWrite {
            address: 0x20,
            data: vec![0x11],
        }],
        "the write before the repeated START is recorded once"
    );
}

#[test]
fn writing_twcr_without_twint_leaves_the_status_and_flag_untouched() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x04
        STS 0xBC, r16       ; TWEN
        LDI r16, 0xa4
        STS 0xBC, r16       ; START, period 16 at TWBR = 0
w1:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w1
        LDI r16, 0x24       ; TWSTA | TWEN without TWINT
        STS 0xBC, r16
        LDS r18, 0xBC
        STS 0x0100, r18
        LDS r18, 0xB9
        STS 0x0101, r18
        LDI r20, 0xff
        NOP
        NOP
        NOP
        LDI r21, 0xff
delay:  DEC r21
        BRNE delay
        LDS r18, 0xBC
        STS 0x0102, r18
        LDS r18, 0xB9
        STS 0x0103, r18
loop:   RJMP loop
",
    ));

    // Act
    cpu.run_cycles(2000);

    // Assert
    assert_eq!(cpu.data[0x0100], 0xa4, "TWINT stayed set, TWSTA stored");
    assert_eq!(cpu.data[0x0101], 0x08);
    assert_eq!(cpu.data[0x0102], 0xa4, "no byte was clocked out later");
    assert_eq!(cpu.data[0x0103], 0x08);
    assert_eq!(cpu.data[TWDR], 0xff, "TWDR was not consumed");
    assert!(cpu.twi_capture().is_empty());
}

#[test]
fn disabling_twi_flushes_a_write_in_progress_and_returns_to_idle() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x04
        STS 0xBC, r16       ; TWEN
        LDI r16, 0xa4
        STS 0xBC, r16       ; START
w1:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w1
        LDI r16, 0x40       ; SLA+W, address 0x20
        STS 0xBB, r16
        LDI r16, 0x84
        STS 0xBC, r16
w2:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w2
        LDI r16, 0x11
        STS 0xBB, r16
        LDI r16, 0x84
        STS 0xBC, r16
w3:     LDS r17, 0xBC
        ANDI r17, 0x80
        BREQ w3
        LDI r16, 0x00       ; TWEN clear
        STS 0xBC, r16
        LDS r18, 0xBC
        STS 0x0100, r18
        LDS r18, 0xB9
        STS 0x0101, r18
loop:   RJMP loop
",
    ));

    // Act
    cpu.run_cycles(2000);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x00);
    assert_eq!(cpu.data[0x0101], 0xf8);
    assert_eq!(
        cpu.twi_capture(),
        &[TwiWrite {
            address: 0x20,
            data: vec![0x11],
        }],
        "the buffered byte reached the device when TWI was disabled"
    );
}

#[test]
fn the_twi_interrupt_vectors_through_byte_96_and_acknowledges() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        SEI
        LDI r16, 0x04
        STS 0xBC, r16       ; TWEN
        LDI r16, 0xa5       ; TWINT | TWSTA | TWEN | TWIE
        STS 0xBC, r16       ; START with interrupt enabled
loop:   RJMP loop
        _LOC 96             ; vector 24: TWI
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    ));

    // Act
    cpu.run_cycles(200);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x5a, "the vector 24 handler ran");
    assert_eq!(cpu.data[TWSR], 0x08, "START completed");
    assert_eq!(cpu.data[TWCR] & TWINT, 0, "entry acknowledged TWINT");
    assert_ne!(cpu.data[TWCR] & TWIE, 0, "TWIE stays enabled");
}

#[test]
fn twint_without_twie_does_not_vector() {
    // Arrange
    let mut cpu = Cpu::new(words(
        "\
        SEI
        LDI r16, 0x04
        STS 0xBC, r16       ; TWEN
        LDI r16, 0xa4       ; TWINT | TWSTA | TWEN, TWIE clear
        STS 0xBC, r16
loop:   RJMP loop
        _LOC 96
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    ));

    // Act
    cpu.run_cycles(200);

    // Assert
    assert_ne!(cpu.data[TWCR] & TWINT, 0, "TWINT rose");
    assert_eq!(cpu.data[TWSR], 0x08);
    assert_eq!(cpu.data[0x0100], 0, "no handler ran without TWIE");
}

#[test]
fn idle_sleep_keeps_the_twi_clock_and_the_interrupt_wakes_the_core() {
    // Arrange: idle mode, START with TWIE enabled, then SLEEP.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x01       ; sleep enable, idle mode
        STS 0x53, r16
        SEI
        LDI r16, 0x04
        STS 0xBC, r16       ; TWEN
        LDI r16, 0xa5       ; TWINT | TWSTA | TWEN | TWIE
        STS 0xBC, r16
        SLEEP
        LDI r18, 0x77
        STS 0x0101, r18
loop:   RJMP loop
        _LOC 96             ; vector 24: TWI
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    ));

    // Act
    cpu.run_cycles(200);

    // Assert
    assert_eq!(cpu.data[0x0100], 0x5a, "the TWI interrupt woke the core");
    assert_eq!(cpu.data[0x0101], 0x77, "execution resumed after SLEEP");
    assert_eq!(cpu.data[TWSR], 0x08, "START completed while asleep");
    assert_eq!(cpu.data[TWCR] & TWINT, 0, "entry acknowledged TWINT");
    assert!(!cpu.sleeping());
}

#[test]
fn power_down_pauses_twi_and_blocks_its_wake() {
    // Arrange: power-down (mode 2) stops the TWI clock and removes it as a
    // wake source, even with TWIE set.
    let mut cpu = Cpu::new(words(
        "\
        LDI r16, 0x05       ; sleep enable, power-down mode
        STS 0x53, r16
        SEI
        LDI r16, 0x04
        STS 0xBC, r16       ; TWEN
        LDI r16, 0xa5       ; TWINT | TWSTA | TWEN | TWIE
        STS 0xBC, r16
        SLEEP
        LDI r18, 0x77
        STS 0x0101, r18
loop:   RJMP loop
        _LOC 96
        LDI r17, 0x5a
        STS 0x0100, r17
        RETI
",
    ));

    // Act
    let ran = cpu.run_cycles(200);

    // Assert: stopped right after SLEEP with the pending START paused.
    assert!(cpu.sleeping());
    assert!(cpu.is_idle(), "a paused TWI START cannot wake power-down");
    assert_eq!(ran.cycles, 11, "stopped when power-down began");
    assert_eq!(cpu.data[TWSR], 0xf8, "START never completed");
    assert_eq!(cpu.data[TWCR] & TWINT, 0);
    assert_eq!(cpu.data[0x0100], 0);
    assert_eq!(cpu.data[0x0101], 0);
}
