//! Stopping a run at the instant a signal crosses a level.
//!
//! A source corner is known in advance and `next_corner_after` reports it. A
//! node voltage crossing a level is not: it is only visible after a step has
//! been taken across it, so the step is held uncommitted, the bracket is read
//! against the instant it started from, and it is re-solved at shorter widths
//! until it lands within tolerance of the crossing.
//!
//! The scalar is a node voltage today. An event is a crossing of a continuous
//! scalar, so a jump — a level test on samples, a discrete edge — is not one;
//! and the selector is the one field that grows: an element current, then a
//! derived scalar, then an expression, each read from the same frame and
//! compared by the same `crossed`.

use symbiot_core::SolveError;

use crate::run::Frame;
use crate::time::Time;

/// Which way a signal must cross an event's level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Edge {
    /// From below the level to at or above it.
    Rising,
    /// From above the level to at or below it.
    Falling,
    /// Either way.
    Either,
}

/// Something a run stops at: a scalar crossing a level.
///
/// The scalar is a node voltage today; `Event::value` is the one place the
/// definition grows. The level is in the scalar's units, so the same `crossed`
/// serves a volt, an ampere, a watt or a temperature.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Event {
    /// The net watched, by the same index the solution uses.
    pub node: usize,
    /// The level, in volts.
    pub level: f64,
    /// Which way the node must cross it.
    pub edge: Edge,
    /// How late the run may land after the crossing. `None` asks for a tenth of
    /// the step, which is the finest a `dt`-wide grid can resolve.
    pub tolerance: Option<Time>,
}

impl Event {
    /// `node` crossing `level` volts on `edge`, with the default tolerance.
    pub fn crosses(node: usize, level: f64, edge: Edge) -> Self {
        Event { node, level, edge, tolerance: None }
    }

    /// Land no later than `tolerance` after the crossing.
    pub fn within(mut self, tolerance: Time) -> Self {
        self.tolerance = Some(tolerance);
        self
    }

    /// The quantity this event watches, read from a solved instant.
    ///
    /// Voltage today. The first selector that is not a node voltage — an element
    /// current, then a derived scalar — is a new arm here and nowhere else: the
    /// bracket, the bisection and `crossed` see `f64` either way.
    pub(crate) fn value(&self, frame: &Frame) -> f64 {
        frame.x[self.node]
    }

    /// Whether a step from `before` to `after` crossed the level on this edge.
    ///
    /// A level met exactly counts as reached on the way up and on the way down,
    /// so a signal that sits on the level does not cross it again.
    pub(crate) fn crossed(&self, before: f64, after: f64) -> bool {
        let up = before < self.level && after >= self.level;
        let down = before > self.level && after <= self.level;
        match self.edge {
            Edge::Rising => up,
            Edge::Falling => down,
            Edge::Either => up || down,
        }
    }
}

/// Where a run stopped.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EventHit {
    /// Which of the events given, by index.
    pub event: usize,
    /// The time the run stopped at: the crossing lies at or before it, by no
    /// more than the event's tolerance.
    pub at: Time,
}

/// Why a run refused to be aimed.
///
/// Separate from `SolveError` for the same reason `EditError` is: an event on a
/// node that does not exist says nothing about the physics, and the run is still
/// solvable — it was just asked to watch something that is not there.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RunError {
    /// The step itself failed to settle.
    Solve(SolveError),
    /// `event` names a node the circuit does not have.
    UnknownNode { event: usize, node: usize },
    /// `before` is too short to index the net the event watches.
    ShortState { event: usize, node: usize, len: usize },
    /// `before` is not the frame at the clock.
    FrameNotAtClock { frame: Time, clock: Time },
    /// `event` has a level or tolerance the run cannot aim at.
    InvalidEvent { event: usize },
}

impl std::fmt::Display for RunError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            RunError::Solve(error) => write!(f, "the run failed to settle: {error}"),
            RunError::UnknownNode { event, node } => write!(
                f,
                "event {event} watches net {node}, which this circuit does not have"
            ),
            RunError::ShortState { event, node, len } => write!(
                f,
                "event {event} watches net {node}, but the state handed in has only {len} entries"
            ),
            RunError::FrameNotAtClock { frame, clock } => write!(
                f,
                "the frame handed in is at {} ns, but the run's clock reads {} ns",
                frame.as_nanos(),
                clock.as_nanos()
            ),
            RunError::InvalidEvent { event } => write!(
                f,
                "event {event} has a level or tolerance that is not a finite, positive number"
            ),
        }
    }
}

impl std::error::Error for RunError {}

impl From<SolveError> for RunError {
    fn from(error: SolveError) -> Self {
        RunError::Solve(error)
    }
}

#[cfg(test)]
mod tests;
