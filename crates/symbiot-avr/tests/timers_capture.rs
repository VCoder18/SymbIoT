//! Timer1 input capture: the ICP1 pin selects edges with ICES1, copies TCNT1
//! into ICR1, raises ICF1 and vectors through interrupt 10.

use symbiot_avr::{assemble, Cpu, Pin, PinState, Port};

// Data-space addresses (datasheet I/O address + 0x20).
const TIFR1: usize = 0x36;
const TCCR1B: usize = 0x81;
const TCNT1L: usize = 0x84;
const TCNT1H: usize = 0x85;
const ICR1L: usize = 0x86;
const ICR1H: usize = 0x87;
const TIMSK1: usize = 0x6f;

const ICF: u8 = 0x20;
const ICIE: u8 = 0x20;

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

fn icp1() -> Pin {
    Pin::new(Port::B, 0)
}

fn set_timer1_count(cpu: &mut Cpu, value: u16) {
    cpu.data[TCNT1L] = value as u8;
    cpu.data[TCNT1H] = (value >> 8) as u8;
}

fn set_icr1(cpu: &mut Cpu, value: u16) {
    cpu.data[ICR1L] = value as u8;
    cpu.data[ICR1H] = (value >> 8) as u8;
}

fn icr1(cpu: &Cpu) -> u16 {
    u16::from_le_bytes([cpu.data[ICR1L], cpu.data[ICR1H]])
}

#[test]
fn input_capture_on_rising_edge_copies_tcnt1_into_icr1() {
    // ICES1 = 1 selects the rising edge; CS = 0 keeps the timer stopped.
    let mut cpu = Cpu::new(vec![0u16; 4]);
    cpu.data[TCCR1B] = 0x40;
    set_timer1_count(&mut cpu, 0x1234);

    cpu.set_pin(icp1(), true);

    assert_eq!(icr1(&cpu), 0x1234);
    assert_eq!(cpu.data[TIFR1] & ICF, ICF);
}

#[test]
fn input_capture_ignores_edges_that_ices1_does_not_select() {
    let mut cpu = Cpu::new(vec![0u16; 4]);
    cpu.data[TCCR1B] = 0x40; // rising edge
    set_timer1_count(&mut cpu, 0x1234);
    cpu.set_pin(icp1(), true);
    assert_eq!(icr1(&cpu), 0x1234);

    set_icr1(&mut cpu, 0xaaaa);
    cpu.data[TIFR1] = 0;
    set_timer1_count(&mut cpu, 0x5678);
    cpu.set_pin(icp1(), false); // falling edge is not selected

    assert_eq!(icr1(&cpu), 0xaaaa, "no capture on the unselected edge");
    assert_eq!(cpu.data[TIFR1], 0);
}

#[test]
fn input_capture_on_falling_edge_copies_tcnt1_into_icr1() {
    // ICES1 = 0 selects the falling edge.
    let mut cpu = Cpu::new(vec![0u16; 4]);
    cpu.data[TCCR1B] = 0x00;
    set_timer1_count(&mut cpu, 0x0011);

    cpu.set_pin(icp1(), true); // rising edge is ignored
    assert_eq!(icr1(&cpu), 0);
    assert_eq!(cpu.data[TIFR1] & ICF, 0);

    set_timer1_count(&mut cpu, 0xbeef);
    cpu.set_pin(icp1(), false);

    assert_eq!(icr1(&cpu), 0xbeef);
    assert_eq!(cpu.data[TIFR1] & ICF, ICF);
}

#[test]
fn input_capture_is_disabled_when_icr1_is_top() {
    // Mode 14: WGM13 | WGM12 | WGM11, TOP = ICR1, rising edge selected.
    let mut cpu = Cpu::new(vec![0u16; 4]);
    cpu.data[0x80] = 0x02; // TCCR1A: WGM11
    cpu.data[TCCR1B] = 0x58; // ICES1 | WGM13 | WGM12
    set_icr1(&mut cpu, 0x0080);
    set_timer1_count(&mut cpu, 0x0011);

    cpu.set_pin(icp1(), true);

    assert_eq!(icr1(&cpu), 0x0080, "ICR1 keeps its TOP value");
    assert_eq!(cpu.data[TIFR1], 0, "no capture flag when ICR1 is TOP");
}

#[test]
fn input_capture_ignores_pb0_when_it_is_an_output() {
    let program = words("LDI r16, 0x01\nOUT 0x04, r16"); // DDRB bit 0
    let mut cpu = Cpu::new(program);
    cpu.data[TCCR1B] = 0x40;
    set_timer1_count(&mut cpu, 0x1234);
    cpu.run_cycles(2);
    assert_eq!(cpu.pin_state(icp1()), PinState::Low);

    cpu.set_pin(icp1(), true);

    assert_eq!(icr1(&cpu), 0);
    assert_eq!(cpu.data[TIFR1], 0);
}

#[test]
fn input_capture_interrupt_vectors_at_10_and_clears_icf1() {
    let program = words(
        "\
        SEI
loop:   RJMP loop
        _LOC 40         ; vector 10 (Timer1 capture), word 20
        LDI r16, 1
        STS 0x0100, r16
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[TCCR1B] = 0x40; // rising edge, timer stopped
    set_timer1_count(&mut cpu, 0x1234);
    cpu.data[TIMSK1] = ICIE;
    cpu.set_pin(icp1(), true);

    cpu.run_cycles(1); // SEI
    cpu.run_cycles(1); // RJMP loop runs before the pending interrupt
    let entry = cpu.run_cycles(1);

    assert_eq!(entry.cycles, 4, "interrupt entry costs four cycles");
    assert_eq!(cpu.pc, 20, "vector 10 sits at word 20");
    assert_eq!(icr1(&cpu), 0x1234, "ICR1 kept the captured count");
    assert_eq!(cpu.data[TIFR1] & ICF, 0, "vector entry cleared ICF1");

    cpu.run_cycles(7); // LDI, STS, RETI
    assert_eq!(cpu.data[0x0100], 1, "the capture handler ran");
    assert_eq!(cpu.pc, 1, "RETI returned to the loop");
}
