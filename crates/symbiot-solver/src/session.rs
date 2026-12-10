//! A run held open
//!
//! [`simulate`](crate::simulate) is this done in one call.
//! A caller that has to come back between batches
//! the canvas wants one per paint, the pin bridge wants to stop where a signal crosses a level
//! keeps the `Simulation` and asks for the next steps.
//!
//! Everyhting the loop used to keep on its stack moves in here:
//! the clock, the element history, the junction guesses, the instant netlist and the coefficients.
//! That is the whole change. The step itself is the same step.

use symbiot_core::{Netlist, SolveError};

use crate::companion;
use crate::integrator::{Coefficients, Integrator};
use crate::newton::{self, NewtonOptions};
use crate::run::{Frame, Recorder};
use crate::state::{cold, History};
use crate::time::Time;

/// A circuit integrating forward in time, as a value the caller owns.
///
/// The batch boundary is invisible: `advance(n)` in one call and `n` calls of `advance(1)` produce the same frames, to the bit.
/// A batch decides how often the caller gets to look, never how the circuit is integrated,
/// so a view can pick a batch size per paint and a test can pick one per assertion, and neither changes an answer.
///
/// Not here, on purpose: an adaptive step (teh coefficients are computed once, at `dt`),
/// breakpoint landing, and an early stop. Each of those changes what a step is,
/// and each arrives with the code that needs it.
pub struct Simulation<'a> {
    /// Borrowed, not owned: the netlist is the circuit,
    /// and two runs over one circuit must not be able to disagree about it.
    netlist: &'a Netlist,
    dt: Time,
    coefficients: Coefficients,
    options: NewtonOptions,
    /// The clock of the last frame a sink was given.
    t: Time,
    history: Vec<History>,
    /// One slot per element, as `history` is. Only a diode's slot is read,
    /// and it is a staring guess for the next solve, never an answer.
    junction: Vec<f64>,
    /// The circuit as it stands at the step being solved. Built once and refilled,
    /// because a fresh netlist per step would be a fresh allocation per step for no answer.
    instant: Netlist,
    /// Whether the initial condition has been handed over. It goes to the first sink that asks,
    /// so a caller never has to know that a run has a frame before its first step.
    started: bool
}

impl<'a> Simulation<'a> {
    /// A circuit at rest, ready for its first step: every net at 0 V and nothing charged.
    ///
    /// The circuit and the step are checked here and nowhere else,
    /// so an `advance` either does what it was asked or reports that a step failed to settle,
    /// never that teh circuit it was built on was unusable.
    pub fn new(
        netlist: &'a Netlist,
        dt: Time,
        method: &dyn Integrator,
        options: NewtonOptions,
    ) -> Result<Self, SolveError> {
        netlist.validate()?;

        // A `Time` is whole nanoseconds, so the only invalid step is no step at all;
        // the non-finite and negative arguments were rejected before they could reach this type.
        if dt == Time::ZERO {
            return Err(SolveError::InvalidTimestep);
        }

        Ok(Simulation {
            netlist,
            dt,
            coefficients: method.coefficients(dt.as_seconds()),
            options,
            t: Time::ZERO,
            history: cold(netlist.elements.len()),
            junction: vec![0.0_f64; netlist.elements.len()],
            instant: netlist.clone(),
            started: false,
        })
    }

    /// The clock of the last frame handed to a sink.
    pub fn time(&self) -> Time {
        self.t
    }

    /// Integrates `steps` more steps, handing each solved instant to `sink`.
    ///
    /// Frame 0 - the circuit at rest, before any solve
    /// goes to the first sink that asks, once, whichever `advance` that is.
    /// A failed step hands over nothing and leaves the clock where the last frame left it,
    /// so the caller can see what happened instead of losing the position with the error.
    pub fn advance(&mut self, steps: usize, sink: &mut dyn Recorder) -> Result<(), SolveError> {
        if !self.started {
            // The first frame has to be as wide as the solved ones,
            // and a reactive element that became a conductance lost its branch row,
            // so the width comes from the companion netlist, not from the original.
            let cold_step = companion::step_netlist(self.netlist, &self.history, self.coefficients, &self.junction);
            sink.record(Frame {
                t: self.t,
                x: vec![0.0; self.netlist.num_nodes + cold_step.num_branches()],
                currents: vec![0.0; self.netlist.elements.len()],
            });
            self.started = true;
        }

        for _ in 0..steps {
            // The step lands on its end instant, so that is the instant the sources are read at:
            // one evaluation per step, stamped as a constant.
            // An edge that falls inside a step therefore applies to the whole step,
            // which is at most one `dt` early, the price of a uniform step,
            // paid until a breakpoint can move the clock.
            let t = self.t + self.dt;
            self.netlist.at_into(t.as_seconds(), &mut self.instant);

            let x = newton::solve_with(
                &self.instant,
                &mut self.junction,
                self.options,
                |guess| {
                    companion::step_netlist(&self.instant, &self.history, self.coefficients, guess)
                })?;
            // Read the curretns before the history moves: they belong to the step that was jsut solved,
            // not the state that it leaves behind.
            
            let currents = companion::currents_at(&self.instant, &x, &self.history, self.coefficients);
            self.history = companion::history_after(&self.instant, &self.history, &x, self.coefficients);
            // The clock moves last. A step that failed to settle has not happened,
            // so the next `advance` starts from the last frame a sink saw, never form the instant that fialed.
            self.t = t;
            sink.record(Frame { t, x, currents });
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests;