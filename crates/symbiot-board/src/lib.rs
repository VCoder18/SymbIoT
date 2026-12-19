//! The owner that steps an ATmega328P together with the analog composite.
//!
//! `symbiot-avr` knows cycles and pin changes; `symbiot-solver` knows analog
//! time and pin drives. This crate is the only place that holds both: it runs
//! the core in bounded windows, converts each pin event to a scheduled analog
//! edge at its exact nanosecond, and feeds comparator samples back through
//! `Cpu::set_pin`.

mod board;
mod clock;

pub use board::{Board, BoardError, BoardSetup, PinBinding};
pub use clock::{cycles_to_reach, time_of, CPU_HZ};
