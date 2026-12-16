//! Core state, reset and watchdog latch.

use symbiot_avr::{Cpu, PinState, Port};

#[test]
fn new_cpu_is_an_atmega328p_with_nop_padding() {
    let cpu = Cpu::new(vec![0xE200]);
    assert_eq!(cpu.flash.len(), 0x4000);
    assert_eq!(cpu.flash[0], 0xE200);
    assert_eq!(cpu.flash[1], 0x0000, "flash is NOP-padded");
    assert_eq!(cpu.data.len(), 0x800 + 0x100);
    assert_eq!(cpu.pc, 0);
    assert_eq!(cpu.cycles, 0);
    assert_eq!(cpu.data[93], 0xFF);
    assert_eq!(cpu.data[94], 0x08);
    assert_eq!(cpu.pin_state(symbiot_avr::Pin::new(Port::B, 0)), PinState::Input);
}

#[test]
fn with_memory_sets_the_stack_pointer_to_the_top() {
    let cpu = Cpu::with_memory(vec![0; 4], 0x0100);
    assert_eq!(cpu.data.len(), 0x0200);
    assert_eq!(cpu.data[93], 0xFF);
    assert_eq!(cpu.data[94], 0x01);
}

#[test]
fn wdr_latches_once_until_taken_or_reset() {
    let mut cpu = Cpu::new(vec![0x95A8, 0x0000]); // WDR, NOP
    assert!(!cpu.take_watchdog_reset());
    cpu.run_cycles(1);
    assert!(cpu.take_watchdog_reset());
    assert!(!cpu.take_watchdog_reset(), "the latch clears when taken");

    let mut cpu = Cpu::new(vec![0x95A8, 0x0000]);
    cpu.run_cycles(1);
    cpu.reset();
    assert!(!cpu.take_watchdog_reset(), "reset clears the latch");
}

#[test]
fn reset_restores_pc_and_sp_but_keeps_cycles_and_sram() {
    // LDI r16,0x20; OUT DDRB,r16; OUT PORTB,r16.
    let mut cpu = Cpu::new(vec![0xE200, 0xB904, 0xB905]);
    cpu.run_cycles(10);
    assert_eq!(cpu.cycles, 10);
    assert_ne!(cpu.pc, 0);
    cpu.data[0x150] = 0x5A;

    cpu.reset();
    assert_eq!(cpu.pc, 0);
    assert_eq!(cpu.cycles, 10);
    assert_eq!(cpu.data[93], 0xFF);
    assert_eq!(cpu.data[94], 0x08);
    assert_eq!(cpu.data[0x150], 0x5A, "SRAM is not cleared");
    assert_eq!(cpu.pin_state(symbiot_avr::Pin::new(Port::B, 5)), PinState::High);
}
