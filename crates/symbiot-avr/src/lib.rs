//! ATmega328P AVR core: the CPU, its three GPIO ports, timers, interrupts,
//! sleep modes, Intel HEX loading and a small assembler for tests.
//!
//! The core executes instructions and reports pin changes; it knows nothing
//! about analog circuits. The pin bridge is a later phase and consumes
//! [`Cpu::run_cycles`] plus the [`PinEvents`] it returns.

mod adc;
mod eeprom;
mod assembler;
mod cpu;
mod exec;
mod gpio;
mod hex;
mod spi;
mod timer;
mod twi;
mod usart;
mod watchdog;

pub use assembler::{assemble, AsmError, Assembly};
pub use cpu::{Cpu, LoadError, Pin, PinEvent, PinEvents, PinState, Port};
pub use hex::{looks_like_hex, parse_hex, HexError, MAX_IMAGE};
pub use twi::TwiWrite;
pub use usart::{SerialByte, SerialFrame};
