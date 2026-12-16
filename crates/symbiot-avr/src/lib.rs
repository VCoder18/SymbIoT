//! ATmega328P AVR core: the CPU and its three GPIO ports.
//!
//! The core executes instructions and reports pin changes; it knows nothing
//! about analog circuits. The pin bridge is a later phase and consumes
//! [`Cpu::run_cycles`] plus the [`PinEvents`] it returns.
//!
//! Behaviorally ported from the MIT-licensed reference AVR core; see the
//! repository `NOTICE.md` for attribution.

mod cpu;
mod exec;
mod gpio;

pub use cpu::{Cpu, Pin, PinEvent, PinEvents, PinState, Port};
