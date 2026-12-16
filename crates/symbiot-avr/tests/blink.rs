//! Blink proof: a hand-assembled ATmega328P program toggles PB5 through PINB
//! and delays between toggles with a 16-bit SBIW/BRNE loop.
//!
//! Listing (assembled by hand; word indices in comments):
//!
//! ```text
//! 0: E200  LDI  r16, 0x20     ; PB5 mask
//! 1: B904  OUT  0x04, r16     ; DDRB  = 0x20 (PB5 output, low)
//! 2: B903  OUT  0x03, r16     ; PINB  = 0x20 toggles PB5
//! 3: E080  LDI  r24, 0x00     ; delay low byte
//! 4: E190  LDI  r25, 0x10     ; delay high byte: N = 0x1000 iterations
//! 5: 9701  SBIW r24, 1        ; 2 cycles
//! 6: F7F1  BRNE 5             ; 2 taken, 1 not taken
//! 7: CFFA  RJMP 2             ; back to the toggle
//! ```
//!
//! The delay takes `4*N - 1` cycles, and one toggle-to-toggle period is
//! `P = 1 + 1 + 1 + (4*N - 1) + 2 + 1 = 4*N + 4` cycles: LDI r24, LDI r25,
//! SBIW/BRNE (last pass 1 cycle shorter than the loop), RJMP and OUT PINB.
//! With N = 0x1000, P = 16388 cycles.

use symbiot_avr::{Cpu, Pin, PinEvent, PinState, Port};

const PERIOD: u64 = 4 * 0x1000 + 4;

fn blink_program() -> Vec<u16> {
    vec![0xE200, 0xB904, 0xB903, 0xE080, 0xE190, 0x9701, 0xF7F1, 0xCFFA]
}

fn b5() -> Pin {
    Pin::new(Port::B, 5)
}

fn event(pin: Pin, state: PinState, at: u64) -> PinEvent {
    PinEvent { pin, state, at }
}

#[test]
fn blink_toggles_pb5_on_the_exact_cycle_grid() {
    let mut cpu = Cpu::new(blink_program());
    assert_eq!(cpu.pin_state(b5()), PinState::Input);

    // LDI, OUT DDRB, OUT PINB, LDI r24, LDI r25 and the whole delay loop.
    let first = cpu.run_cycles(PERIOD);
    assert_eq!(first.cycles, PERIOD);
    assert_eq!(
        first.events,
        vec![
            event(b5(), PinState::Low, 2),
            event(b5(), PinState::High, 3),
        ]
    );
    assert_eq!(cpu.pin_state(b5()), PinState::High);
    assert_eq!(cpu.data[0x24], 0x20, "DDRB");
    assert_eq!(cpu.data[0x25], 0x20, "PORTB");
    assert_eq!(cpu.data[0x23], 0x20, "PINB");

    let second = cpu.run_cycles(PERIOD);
    assert_eq!(second.cycles, PERIOD);
    assert_eq!(
        second.events,
        vec![event(b5(), PinState::Low, 3 + PERIOD)]
    );
    assert_eq!(cpu.data[0x25], 0, "PORTB after toggle off");
    assert_eq!(cpu.data[0x23], 0, "PINB after toggle off");

    let third = cpu.run_cycles(PERIOD);
    assert_eq!(third.cycles, PERIOD);
    assert_eq!(
        third.events,
        vec![event(b5(), PinState::High, 3 + 2 * PERIOD)]
    );

    let fourth = cpu.run_cycles(PERIOD);
    assert_eq!(fourth.cycles, PERIOD);
    assert_eq!(
        fourth.events,
        vec![event(b5(), PinState::Low, 3 + 3 * PERIOD)]
    );

    // Full blink period: High edge to High edge is 2 * P = 32776 cycles.
    assert_eq!(2 * PERIOD, 32776);
    assert_eq!(cpu.cycles, 4 * PERIOD);
}

#[test]
fn run_cycles_stops_only_on_instruction_boundaries() {
    // RJMP -2 at word 0: each instruction takes 2 cycles and loops to itself.
    let mut cpu = Cpu::new(vec![0xCFFF]);
    let first = cpu.run_cycles(1);
    assert_eq!(first.cycles, 2, "a 2-cycle instruction overshoots a 1-cycle budget");
    assert_eq!(cpu.pc, 0);
    assert!(first.events.is_empty());

    let second = cpu.run_cycles(5);
    assert_eq!(second.cycles, 6, "5-cycle budget buys three 2-cycle instructions");
    assert_eq!(cpu.pc, 0);
}
