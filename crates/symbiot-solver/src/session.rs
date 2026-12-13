//! A run held open
//!
//! [`simulate`](crate::simulate) is this done in one call.
//! A caller that has to come back between batches
//! the canvas wants one per paint, the pin bridge wants to stop where a signal crosses a level
//! keeps the `Simulation` and asks for the next steps.
//!
//! Everyhting the loop used to keep on its stack moves in here, and so does the circuit it runs on:
//! the clock, the element history, the junction guesses, the instant netlist, the coefficients, the method and the netlist itself.
//! That is the whole change. The step itself is the same step.

use symbiot_core::{currents, history, Assembly, Coefficients, Element, History, Netlist, SolveError};

use crate::companion;
use crate::integrator::Integrator;
use crate::newton::{self, NewtonOptions};
use crate::run::{Frame, Recorder};
use crate::state::cold;
use crate::time::Time;

/// A circuit integrating forward in time, as a value the caller owns.
///
/// The batch boundary is invisible: `advance(n)` in one call and `n` calls of `advance(1)` produce the same frames, to the bit.
/// A batch decides how often the caller gets to look, never how the circuit is integrated,
/// so a view can pick a batch size per paint and a test can pick one per assertion, and neither changes an answer.
///
/// The clock is the only thing that moves it forward.
/// [`advance_to`](Simulation::advance_to) is the same step with the width of the ask chosen by the caller instead of by `dt`.
///
/// Not here, on purpose: an adaptive step, and an early stop.
/// A step is always asked for; nothing in here decides to take one on its own.
pub struct Simulation<'a> {
    /// Owned, not borrowed: an edit at a reached instant is part of running a circuit,
    /// and a borrowed circuit cannot be edited while it is being run.
    /// A run over a different circuit is a different run, so the copy cannot dift away from the caller's:
    /// `new` is the only door in
    netlist: Netlist,
    dt: Time,
    /// The row for `dt`, computed once. A shorter step asks the method of its own.
    coefficients: Coefficients,
    /// Kept, not used once and dropped: a step of `h` shorter than `dt` needs a row for `h`,
    /// and the row is the method's, not the handle's to guess.
    method: &'a dyn Integrator, 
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
    /// The matrix and the factor of the current step, refilled in place.
    /// A run is the only caller that solves the same circuit a thousand times,
    /// so it is the only place a factor is worth keeping.
    assembly: Assembly,
    /// Whether the initial condition has been handed over. It goes to the first sink that asks,
    /// so a caller never has to know that a run has a frame before its first step.
    started: bool
}

impl<'a> Simulation<'a> {
    /// A circuit at rest, ready for its first step: every net at 0 V and nothing charged.
    ///
    /// Takes the circuit by reference and keeps its own copy,
    /// so a caller goes on handing and reading the netlist it drew, while the run edits its own.
    ///
    /// The circuit and the step are checked here and nowhere else,
    /// so an `advance` either does what it was asked or reports that a step failed to settle,
    /// never that teh circuit it was built on was unusable.
    pub fn new(
        netlist: &Netlist,
        dt: Time,
        method: &'a dyn Integrator,
        options: NewtonOptions,
    ) -> Result<Self, SolveError> {
        netlist.validate()?;

        // A `Time` is whole nanoseconds, so the only invalid step is no step at all;
        // the non-finite and negative arguments were rejected before they could reach this type.
        if dt == Time::ZERO {
            return Err(SolveError::InvalidTimestep);
        }

        Ok(Simulation {
            netlist: netlist.clone(),
            dt,
            coefficients: method.coefficients(dt.as_seconds()),
            method,
            options,
            t: Time::ZERO,
            history: cold(netlist.elements.len()),
            junction: vec![0.0_f64; netlist.elements.len()],
            instant: netlist.clone(),
            assembly: Assembly::default(),
            started: false,
        })
    }

    /// The clock of the last frame handed to a sink.
    pub fn time(&self) -> Time {
        self.t
    }

    /// The circuit this run is integrating, as the last edit left it.
    pub fn netlist(&self) -> &Netlist {
        &self.netlist
    }

    /// The next instant at which one of this circuit's sources bends.
    ///
    /// [`advance_to`](Simulation::advance_to) lands wherever it is asked to;
    /// this is how a caller finds out where landing is worth the trip.
    /// The answer is on the clock's own grid: a corner rounds to the nearest nanosecond,
    /// and one that rounds onto the clock is reported one nanosecond later,
    /// so every answer is a step that moves and no caller can loop on one.
    pub fn next_corner_after(&self) -> Option<Time> {
        let corner = self.netlist.next_corner_after(self.t.as_seconds())?;
        let at = Time::from_seconds(corner);
        Some(if at > self.t {
            at
        } else {
            Time::from_nanos(self.t.as_nanos() + 1)
        })
    }

    /// Integrates `steps` more steps, handing each solved instant to `sink`.
    ///
    /// Frame 0 - the circuit at rest, before any solve
    /// goes to the first sink that asks, once, whichever `advance` that is.
    /// A failed step hands over nothing and leaves the clock where the last frame left it,
    /// so the caller can see what happened instead of losing the position with the error.
    ///
    /// The grid is fixed: a step is `dt`, even when a source bends inside it.
    /// A caller that cares where the circuit bends asks [`advance_to`](Simulation::advance_to)
    /// for the corner and lands on it.
    pub fn advance(&mut self, steps: usize, sink: &mut dyn Recorder) -> Result<(), SolveError> {
        self.start(sink);
        for _ in 0..steps {
            let t = self.t + self.dt;
            let k = self.coefficients;
            self.step(t, k, sink)?;
        }
        Ok(())
    }

    /// Integrates forward until the clock reads `deadline`, handing each solved instant to `sink`.
    ///
    /// A step is at most `dt` and never overshoots: the last one is as narrow as the instant it has to land on.
    /// Splitting the same deadline into several calls does not change an answer, and a deadline on the `dt` grid produces exactly the frames `advance` would.
    ///
    /// A deadline at or behind the clock records nothing and returns `Ok`:
    /// the clock only moves forward, so an instant already passed is not one this run can reach, and nothing is stamped at it.
    ///
    /// Progress is guaranteed, not argued: the clock is whole nanoseconds, so a step is at least one of them.
    pub fn advance_to(&mut self, deadline: Time, sink: &mut dyn Recorder) -> Result<(), SolveError> {
        self.start(sink);
        while self.t < deadline {
            let h = (deadline - self.t).min(self.dt);
            // A step of `dt` uses the row computed at construction; a shorter one asks the method,
            // because a row is a function of the width and there is no width teh handle has a row for yet.
            let k = if h == self.dt {
                self.coefficients
            } else {
                self.method.coefficients(h.as_seconds())
            };
            let t = self.t + h;
            self.step(t, k, sink)?;
        }
        Ok(())
    }

    /// Replaces one element with another of the same kind, on the same nets, in a circuit whose frames keep their width.
    ///
    /// This is the edit a run can take: a resistance moves, a level moves, a shape moves.
    /// Another kind, another pair of nets, or a value that changes whether the element carries a branch row is a different circuit,
    /// and a different circuit is a different run.
    ///
    /// All or nothing: the candidate is validated and only then swapped in,
    /// so a refused edit leaves the run exactly where it was and the frames after it are the frames before it.
    pub fn set_element(&mut self, slot: usize, element: Element) -> Result<(), EditError> {
        let Some(before) = self.netlist.elements.get(slot) else {
            return Err(EditError::NoSuchElement {
                slot,
                count: self.netlist.elements.len(),
            });
        };
        if std::mem::discriminant(before) != std::mem::discriminant(&element)
            || before.nodes() != element.nodes()
            || self.width_with(slot, before) != self.width_with(slot, &element) {
            return Err(EditError::Reshapes { slot });
        }

        let mut candidate = self.netlist.clone();
        candidate.elements[slot] = element;
        candidate.validate().map_err(EditError::Invalid)?;
        self.netlist = candidate;
        Ok(())
    }

    /// Hands the initial condition to the first sink that asks, once.
    fn start(&mut self, sink: &mut dyn Recorder) {
        if self.started {
            return;
        }
        // The first frame has to be as wide as the solved ones,
        // and a reactive element that became a conductance lost its branch row,
        // so the width comes from the companion netlist, not from the original.
        let cold_step = companion::step_netlist(
            &self.netlist,
            &self.history,
            self.coefficients,
            &self.junction,
        );
        sink.record(Frame {
            t: self.t,
            x: vec![0.0; self.netlist.num_nodes + cold_step.num_branches()],
            currents: vec![0.0; self.netlist.elements.len()],
        });
        self.started = true;
    }

    /// One step, ending at `t`. The clock moves last: a step that failed to settle has not happened,
    /// so the next call starts from the last frame a sink saw rather than from the instant that failed.
    fn step(
        &mut self,
        t: Time,
        k: Coefficients,
        sink: &mut dyn Recorder,
    ) -> Result<(), SolveError> {
        self.netlist.at_into(t.as_seconds(), &mut self.instant);

        let x = newton::solve_with(
            &self.instant,
            &mut self.junction,
            self.options,
            &mut self.assembly,
            |guess| companion::step_netlist(&self.instant, &self.history, k, guess),
        )?;

        // Read the currents before the history moves:
        // they belong to the step that was just solved, not tho the state it leaves behind.
        let currents = currents(&self.instant, &x, &self.history, k);
        self.history = history(&self.instant, &self.history, &x, k);
        self.t = t;
        sink.record(Frame { t, x, currents });
        Ok(())
    }

    /// How wide a frame would be if `slot` held `element`.
    ///
    /// THe width is the step's branch count, and a step is built from an element's value as well as its kind,
    /// an inductor at 3 mH is a conductance with no branch row, one at 0 H is a short with one.
    /// So the width is measured on both sides of an edit rather than argued about.
    fn width_with(&self, slot: usize, element: &Element) -> usize {
        let mut probe = self.netlist.clone();
        probe.elements[slot] = element.clone();
        self.netlist.num_nodes + companion::step_netlist(&probe, &self.history, self.coefficients, &self.junction).num_branches()
    }
}

/// Why a running circuit refused an edit.
///
/// Separate from [`SolveError`] because a refused edit says nothing about the physics:
/// the run is still solvable, it is just not that circuit anymore.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EditError {
    /// There is no element at `slot`; the circuit has `count` of them.
    NoSuchElement { slot: usize, count: usize },
    /// The edit changes the element's kind, the nets it joins, or the width of a frame.
    /// A caller already holding frames of the old width would be handed one it cannot read against them.
    Reshapes { slot: usize },
    /// The edited circuit is not one the solver can stamp.
    Invalid(SolveError),
}

impl std::fmt::Display for EditError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            EditError::NoSuchElement { slot, count } => {
                write!(f, "element {slot} does not exist: the circuit has {count}")
            }
            EditError::Reshapes { slot } => write!(f, "element {slot} cannot change its kind, its nets or its branch row while a run is open"),
            EditError::Invalid(error) => {
                write!(f, "the edited circuit is not one the solver can stamp: {error}")
            }
        }
    }
}

impl std::error::Error for EditError {}

#[cfg(test)]
mod tests;