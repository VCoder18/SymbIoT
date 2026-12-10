//! What one run produces and where it goes.

use crate::time::Time;

/// One solved instant: the clock and the full solution vector.
///
/// `x` is exactly what `solve_dc` returns — ground at index 0, one voltage per
/// net, then branch currents — so anything that understands a solution already
/// understands a frame.
///
/// `currents` is one entry per element in netlist order, positive from `a` to `b`.
/// It is here because the solution vector cannot answer "the current through element 7":
/// a capacitor or a positive inductor in a step is a conductance,
/// so its current is not one of the matrix unknowns and `x` never carries it.
/// The solver has that curretn while it builds the step,
/// so it writes it down instead of making every reader re-derive a companion.
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    pub t: Time,
    pub x: Vec<f64>,
    pub currents: Vec<f64>,
}

/// A fixed number of steps of a fixed size.
///
/// A count, not a deadline: there is no partial last step to define and so no
/// rounding rule to get wrong. This is the batch `simulate` is asked for;
/// [`Simulation::advance`](crate::Simulation::advance) takes the count alone, because the step size is fixed when the run is built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    pub dt: Time,
    pub steps: usize,
}

/// Where solved instants go.
///
/// A sink and nothing else: no limit check, no averaging, no assertion happens
/// on the way in. Everything that judges a run reads the frames afterwards, so a
/// spec can never change what the engine computed.
pub trait Recorder {
    fn record(&mut self, frame: Frame);
}

/// Keeps every frame, in order.
#[derive(Debug, Default)]
pub struct VecRecorder {
    pub frames: Vec<Frame>,
}

impl Recorder for VecRecorder {
    fn record(&mut self, frame: Frame) {
        self.frames.push(frame);
    }
}