//! The four coefficients every method puts in front of an element's state.
//!
//! An element knows its state `q` and its rate `f = dq/dt`. A method says how
//! those relate across one step:
//!
//! ```text
//! f_n = a0·q_n + a1·q_{n−1} + a2·q_{n−2} − b1·f_{n−1}
//! ```
//!
//! Adding a method is adding a row to that table, not touching an element.

/// One method's row of the table.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    pub a0: f64,
    pub a1: f64,
    pub a2: f64,
    pub b1: f64,
}

/// A one-step rule for turning `dq/dt` into an algebraic relation.
///
/// `Send + Sync` because a run outlives the call that started it and host may move it between threads:
/// the host holds the method by reference for the whole run,
/// so the method has to be shareable without being copied.
/// A row is a pure function of the width, so there is nothing here to guard.
pub trait Integrator: Send + Sync {
    /// The row for a step of `h` seconds.
    fn coefficients(&self, h: f64) -> Coefficients;
}

/// First order, stable at any `h`, and visibly lossy: it leans on the new state only,
/// so it damps faster than the physics. The default.
#[derive(Debug, Clone, Copy, Default)]
pub struct BackwardEuler;

impl Integrator for BackwardEuler {
    fn coefficients(&self, h: f64) -> Coefficients {
        let a0 = 1.0 / h;
        Coefficients {
            a0,
            a1: -a0,
            a2: 0.0,
            b1: 0.0,
        }
    }
}

/// Second order, keeps energy, and rings when `h` is not small against the fastest time constant.
/// Selectable: it is the right method for a resonant tank and the wrong default for a general simulator.
#[derive(Debug, Clone, Copy, Default)]
pub struct Trapezoidal;

impl Integrator for Trapezoidal {
    fn coefficients(&self, h: f64) -> Coefficients {
        let a0 = 2.0 / h;
        Coefficients {
            a0,
            a1: -a0,
            a2: 0.0,
            b1: 1.0,
        }
    }
}

#[cfg(test)]
mod tests;