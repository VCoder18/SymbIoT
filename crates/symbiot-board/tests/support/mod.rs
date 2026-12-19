//! Shared fixtures for the board integration scenarios.
//!
//! Each integration test is its own binary, so any helper one of them does not
//! use is still compiled there; the module-level allow keeps that quiet.

#![allow(dead_code)]

use symbiot_avr::{assemble, Cpu};
use symbiot_board::{Board, BoardSetup, PinBinding};
use symbiot_core::Netlist;
use symbiot_solver::{BackwardEuler, NewtonOptions, Time};

pub fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

pub fn setup(cpu: Cpu, bindings: Vec<PinBinding>, dt_max: Time, window: Time) -> BoardSetup {
    BoardSetup {
        cpu,
        bindings,
        rules: Vec::new(),
        edges: Vec::new(),
        watches: Vec::new(),
        dt_max,
        window,
    }
}

pub fn open<'a>(netlist: &Netlist, setup: BoardSetup, method: &'a BackwardEuler) -> Board<'a> {
    Board::new(netlist, setup, method, NewtonOptions::default()).expect("the board opens")
}
