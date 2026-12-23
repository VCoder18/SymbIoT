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
use crate::event::{Event, EventHit, RunError};
use crate::integrator::Integrator;
use crate::newton::{self, NewtonOptions};
use crate::run::{Frame, Recorder};
use crate::state::cold;
use crate::time::Time;

/// What one step produces: the solution, the currents, and the history the next
/// step must start from. Named so the signature says what the three vectors are.
type StepState = (Vec<f64>, Vec<f64>, Vec<History>);

/// A circuit integrating forward in time, as a value the caller owns.
///
/// The batch boundary is invisible: `advance(n)` in one call and `n` calls of `advance(1)` produce the same frames, to the bit.
/// A batch decides how often the caller gets to look, never how the circuit is integrated,
/// so a view can pick a batch size per paint and a test can pick one per assertion, and neither changes an answer.
///
/// The clock is the only thing that moves it forward.
/// [`advance_to`](Simulation::advance_to) is the same step with the width of the ask chosen by the caller instead of by `dt`.
///
/// Not here, on purpose: an adaptive step.
/// A step is always asked for; nothing in here decides to take one on its own.
/// A run stops early only when the caller names the event to stop at, and even
/// then it stops on a solved instant, never between two of them.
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
    /// One pair per element, as `history` is. Each nonlinear device reads its
    /// controlling junction voltages here: one for a diode or LED, two for a
    /// transistor.
    junction: Vec<[f64; 2]>,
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
            junction: vec![[0.0_f64; 2]; netlist.elements.len()],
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
        // Frame 0 belongs to a run that was opened, not to a step that was taken,
        // so a zero-step advance still hands it over.
        self.start(sink);
        for _ in 0..steps {
            let t = self.t + self.dt;
            self.walk(t, &[], None, sink)?;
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
        self.walk(deadline, &[], None, sink).map(|_| ())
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
            || before.terminals() != element.terminals()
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

    /// One step's state change, ending at `t`: the solution, the currents, and
    /// the history the next step must start from.
    ///
    /// Neither the clock nor the history is moved here. A step that has to be
    /// retried at a shorter width — the event bisection — must be able to take
    /// this twice without a sink seeing the first one, and the state it starts
    /// from has to be the state before the first attempt. So both moves belong to
    /// the caller, and the success path is the only one that commits them.
    ///
    /// Nothing is kept from the step on the chance that someone will aim at one:
    /// a caller that aims a run already holds every frame, and hands the one at
    /// the clock back as `before`.
    fn solve_step(
        &mut self,
        t: Time,
        k: Coefficients,
    ) -> Result<StepState, SolveError> {
        self.netlist.at_into(t.as_seconds(), &mut self.instant);

        let x = newton::solve_with(
            &self.instant,
            &mut self.junction,
            self.options,
            &mut self.assembly,
            |guess| companion::step_netlist(&self.instant, &self.history, k, guess),
        )?;

        // Read the currents before the history moves:
        // they belong to the step that was just solved, not to the state it leaves behind.
        let currents = currents(&self.instant, &x, &self.history, k);
        let next = history(&self.instant, &self.history, &x, k);
        Ok((x, currents, next))
    }

    /// Walks to `deadline`, stopping early if one of `events` is crossed.
    ///
    /// With no events this is `advance_to` with the clock rules attached. With
    /// events, the bracket is read against `before` and a crossing is located by
    /// shortening the step and re-solving from the instant it started at.
    ///
    /// `before` is the frame at the clock when the walk starts. It is copied into
    /// one buffer that is reused for every step of the walk, so a walk with no
    /// events copies nothing and a walk with events allocates once.
    fn walk(
        &mut self,
        deadline: Time,
        events: &[Event],
        before: Option<&Frame>,
        sink: &mut dyn Recorder,
    ) -> Result<Option<EventHit>, SolveError> {
        self.start(sink);
        // The frame at the clock, kept only when something is aimed at it: a run
        // with no events pays neither the copy nor the allocation.
        let mut previous = match before {
            Some(frame) if !events.is_empty() => frame.clone(),
            _ => Frame { t: Time::ZERO, x: Vec::new(), currents: Vec::new() },
        };
        while self.t < deadline {
            let h = (deadline - self.t).min(self.dt);
            let k = if h == self.dt {
                self.coefficients
            } else {
                self.method.coefficients(h.as_seconds())
            };
            let t = self.t + h;
            let (x, currents, next) = self.solve_step(t, k)?;
            let now = Frame { t, x, currents };

            if events.is_empty() {
                self.history = next;
                self.t = t;
                sink.record(now);
                continue;
            }

            // The step that crossed is not committed: `self.t` and
            // `self.history` still name the instant it started from. When more
            // than one watch crosses inside the same step, locate every one
            // from that same base and commit the physically earliest; list
            // order only breaks exact time ties.
            let mut best: Option<(usize, Time, Frame, Vec<History>)> = None;
            for index in (0..events.len()).filter(|&index| {
                events[index].crossed(events[index].value(&previous), events[index].value(&now))
            }) {
                let event = events[index];
                let tolerance = event.tolerance.unwrap_or_else(|| self.default_tolerance());
                let (at, frame, landing) = self.locate_candidate(&previous, event, tolerance, h)?;
                if best
                    .as_ref()
                    .is_none_or(|(_, best_at, _, _)| at < *best_at)
                {
                    best = Some((index, at, frame, landing));
                }
            }

            let Some((index, at, frame, committed)) = best else {
                // The step is the state now, and its history is the only thing
                // the next step needs: the vector moves in, no clone.
                self.history = next;
                previous.t = now.t;
                previous.x.clear();
                previous.x.extend_from_slice(&now.x);
                previous.currents.clear();
                previous.currents.extend_from_slice(&now.currents);
                self.t = t;
                sink.record(now);
                continue;
            };
            // The last candidate located need not be the earliest, so seed the
            // next solve from the committed frame rather than that attempt.
            self.reseed(&frame.x);
            self.history = committed;
            self.t = at;
            sink.record(frame);
            return Ok(Some(EventHit { event: index, at }));
        }
        Ok(None)
    }

    /// Puts the junction guesses back to the solution the step started from.
    ///
    /// `solve_step` commits nothing, so the clock and the history already name
    /// the instant the step started from; the junction guesses are the one thing
    /// Newton moves in place. The honest seed for a retried step is the solved
    /// voltage across each diode or LED at that instant, not the attempt that
    /// ran last: otherwise the bisection path depends on which width was tried
    /// before, and "did this width cross" stops being a function of width.
    fn reseed(&mut self, before: &[f64]) {
        for (slot, element) in self.netlist.elements.iter().enumerate() {
            match *element {
                Element::Diode { a, b, .. } | Element::Led { a, b, .. } => {
                    self.junction[slot] = [before[a] - before[b], 0.0];
                }
                Element::Bjt {
                    collector,
                    base,
                    emitter,
                    polarity,
                    ..
                } => {
                    let sign = polarity.sign();
                    self.junction[slot] = [
                        sign * (before[base] - before[emitter]),
                        sign * (before[base] - before[collector]),
                    ];
                }
                Element::Mosfet {
                    drain,
                    gate,
                    source,
                    polarity,
                    ..
                } => {
                    let sign = polarity.sign();
                    self.junction[slot] = [
                        sign * (before[gate] - before[source]),
                        sign * (before[drain] - before[source]),
                    ];
                }
                _ => {}
            }
        }
    }

    /// Narrows the step that crossed until it lands within `tolerance` of it,
    /// returning the landing frame and the state the run would continue from.
    ///
    /// `hi` always crosses and `lo` never does, so the bisection converges on the
    /// shortest width that still lands on the far side — which is what makes the
    /// reported time at or after the crossing rather than before it.
    ///
    /// `before` is the frame at the clock: it is the bracket's near end and the
    /// seed `reseed` gives the junction guesses. Neither the clock nor the history
    /// is written by this candidate, so several crossings in one step can be
    /// compared from the same base state.
    fn locate_candidate(
        &mut self,
        before: &Frame,
        event: Event,
        tolerance: Time,
        h_full: Time,
    ) -> Result<(Time, Frame, Vec<History>), SolveError> {
        let t0 = self.t;
        let mut lo = Time::ZERO;
        let mut hi = h_full;

        while hi - lo > tolerance {
            let mid = Time::from_nanos((lo.as_nanos() + hi.as_nanos()) / 2);
            if mid == lo {
                // The grid is whole nanoseconds; a shorter step does not exist.
                break;
            }
            self.reseed(&before.x);
            let k = self.method.coefficients(mid.as_seconds());
            let (x, currents, _) = self.solve_step(t0 + mid, k)?;
            let attempt = Frame { t: t0 + mid, x, currents };
            if event.crossed(event.value(before), event.value(&attempt)) {
                hi = mid;
            } else {
                lo = mid;
            }
        }

        self.reseed(&before.x);
        let t = t0 + hi;
        let k = self.method.coefficients(hi.as_seconds());
        let (x, currents, next) = self.solve_step(t, k)?;
        Ok((t, Frame { t, x, currents }, next))
    }

    /// A tenth of a step, and never less than the clock can hold.
    fn default_tolerance(&self) -> Time {
        Time::from_nanos((self.dt.as_nanos() / 10).max(1))
    }

    /// Advances to `deadline`, stopping early at the first of `events` to cross.
    ///
    /// `before` is the frame at the clock — the last frame a sink was given. A
    /// crossing is only visible between two solved instants, so the frame is the
    /// bracket's near end; a frame from another instant is refused rather than
    /// bracketing two instants that are not adjacent. The host already holds every
    /// frame, so keeping a second copy per step so the run can answer itself would
    /// cost every caller that never aims a run at anything.
    ///
    /// A deadline at or behind the clock takes no step and returns `Ok(None)`,
    /// as `advance_to` does; a run that was never started still hands frame 0
    /// over, because opening is not a step.
    pub fn run_until(
        &mut self,
        deadline: Time,
        events: &[Event],
        before: &Frame,
        sink: &mut dyn Recorder,
    ) -> Result<Option<EventHit>, RunError> {
        if before.t != self.t {
            return Err(RunError::FrameNotAtClock { frame: before.t, clock: self.t });
        }
        for (index, event) in events.iter().enumerate() {
            if event.node >= self.netlist.num_nodes {
                return Err(RunError::UnknownNode { event: index, node: event.node });
            }
            // A frame the run handed out is never narrower than ground plus every
            // net; one that is would be indexed by the diode reseed below, not
            // only by the event, so it is refused for the same reason.
            if event.node >= before.x.len() || before.x.len() < self.netlist.num_nodes {
                return Err(RunError::ShortState {
                    event: index,
                    node: event.node,
                    len: before.x.len(),
                });
            }
            if !event.level.is_finite()
                || event.tolerance.is_some_and(|tolerance| tolerance == Time::ZERO)
            {
                return Err(RunError::InvalidEvent { event: index });
            }
        }
        Ok(self.walk(deadline, events, Some(before), sink)?)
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
