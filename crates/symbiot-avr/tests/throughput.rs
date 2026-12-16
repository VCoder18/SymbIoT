//! Measures 100M cycles of this core in release, for the two shapes that
//! matter: a tight branch loop (decoder cost) and the blink program (pin
//! events on a fixed cycle grid).
//!
//! Ignored: this measures and asserts nothing, so it is not part of the gate.
//! Run it when the number matters:
//!
//! ```text
//! cargo test -p symbiot-avr cycles_per_second --release -- --ignored --nocapture
//! ```

use std::time::Instant;
use symbiot_avr::Cpu;

#[test]
#[ignore = "a measurement, not a gate"]
fn cycles_per_second() {
    // RJMP -2 at word 0: a two-cycle infinite loop.
    let mut cpu = Cpu::new(vec![0xcfff]);
    let start = Instant::now();
    let events = cpu.run_cycles(100_000_000);
    println!(
        "rjmp loop: {} cycles in {:?} at pc={}, {} events",
        events.cycles,
        start.elapsed(),
        cpu.pc,
        events.events.len()
    );

    // The blink program from tests/blink.rs, sustained for 100M cycles.
    let program = vec![
        0xe200, 0xb904, 0xb903, 0xe080, 0xe190, 0x9701, 0xf7f1, 0xcffa,
    ];
    let mut cpu = Cpu::new(program);
    let start = Instant::now();
    let events = cpu.run_cycles(100_000_000);
    println!(
        "blink: {} cycles in {:?}, {} events, last at {:?}",
        events.cycles,
        start.elapsed(),
        events.events.len(),
        events.events.last().map(|event| event.at)
    );
}
