//! Circuit description and the modified nodal analysis solver.
//!
//! The modules are private: callers see only the re-exports below, so the
//! internal split stays free to change.

mod bjt;
mod device;
mod diode;
mod error;
mod led;
mod linalg;
mod mna;
mod mosfet;
mod netlist;
mod schematic;
mod waveform;

pub use bjt::{BjtParams, BjtPolarity};
pub use device::{currents, history, Coefficients, Companion, History, TerminalTangent, GMIN};
pub use mosfet::{MosfetParams, MosfetPolarity};
pub use diode::{
    diode_conductance, diode_current, diode_critical_voltage, diode_limit, THERMAL_VOLTAGE
};
pub use error::SolveError;
pub use led::{led_brightness, LedColor, LED_IDEALITY, LED_RATED_CURRENT};
pub use linalg::{DenseSolver, LinearSolver};
pub use mna::{solve_dc, solve_dc_with, Assembly};
pub use netlist::{Element, Netlist};
pub use schematic::{build, BuildError, Built, Component, ComponentId, Kind, Pin, Schematic, Wire};
pub use waveform::Waveform;