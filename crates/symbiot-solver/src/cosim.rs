//! The seam between analog and digital logic.
//!
//! The trait is the one call surface between the two sides: an implementation
//! advances the coupled system toward an instant and may stop early to say why.
//! Nothing outside an implementation knows how the loop is closed. Scheduled
//! pin edges stay inside the composite: the outer caller only sees a
//! deadline reached or a watched threshold crossed.

use symbiot_core::SolveError;

use crate::event::RunError;
use crate::logic::SettleError;
use crate::pin::PinError;
use crate::time::Time;

/// The only place analog and digital may talk. Nothing else may know both sides.
pub trait CoSim {
    /// Advance the coupled system toward `deadline`. May stop early and say why.
    fn advance_to(&mut self, deadline: Time) -> Result<Stop, CoSimError>;
}

/// Where a coupled advance stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stop {
    /// Reached the requested instant.
    Reached,
    /// An analog node crossed a watched threshold, at `t`.
    Threshold { t: Time, node: usize },
}

/// Why a coupled advance refused to continue.
#[derive(Debug, Clone, PartialEq)]
pub enum CoSimError {
    /// The analog step failed to settle.
    Solve(SolveError),
    /// A pin model refused an attach or edit.
    Pin(PinError),
    /// The analog run refused an event or deadline.
    Run(RunError),
    /// Local logic did not reach a consistent fixed point.
    Settle(SettleError),
    /// The requested deadline is behind the coupled clock.
    DeadlineBehind { deadline: Time, clock: Time },
    /// A scheduled edge names a pin the run does not have.
    UnknownPin { edge: usize, pin: usize, pins: usize },
    /// A runtime-scheduled edge names a pin the run does not have.
    UnknownScheduledPin { pin: usize, pins: usize },
    /// A runtime-scheduled edge lies before the coupled clock.
    PastEdge { at: Time, clock: Time },
    /// A watch names a net the circuit does not have.
    UnknownWatch { watch: usize, node: usize, nodes: usize },
    /// A watch has a level or tolerance the run cannot aim at.
    InvalidWatch { watch: usize },
}

impl std::fmt::Display for CoSimError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            CoSimError::Solve(error) => write!(f, "the coupled run failed to settle: {error}"),
            CoSimError::Pin(error) => write!(f, "{error}"),
            CoSimError::Run(error) => write!(f, "{error}"),
            CoSimError::Settle(error) => write!(f, "{error}"),
            CoSimError::DeadlineBehind { deadline, clock } => write!(
                f,
                "deadline {} ns is behind the coupled clock {} ns",
                deadline.as_nanos(),
                clock.as_nanos()
            ),
            CoSimError::UnknownPin { edge, pin, pins } => write!(
                f,
                "scheduled edge {edge} names pin {pin}, but the run has {pins} pins"
            ),
            CoSimError::UnknownScheduledPin { pin, pins } => write!(
                f,
                "scheduled edge names pin {pin}, but the run has {pins} pins"
            ),
            CoSimError::PastEdge { at, clock } => write!(
                f,
                "scheduled edge at {} ns is before the coupled clock {} ns",
                at.as_nanos(),
                clock.as_nanos()
            ),
            CoSimError::UnknownWatch { watch, node, nodes } => write!(
                f,
                "watch {watch} names net {node}, but the circuit has {nodes} nets"
            ),
            CoSimError::InvalidWatch { watch } => write!(
                f,
                "watch {watch} has a level or tolerance that is not a finite, positive target"
            ),
        }
    }
}

impl std::error::Error for CoSimError {}

impl From<SolveError> for CoSimError {
    fn from(error: SolveError) -> Self {
        CoSimError::Solve(error)
    }
}

impl From<PinError> for CoSimError {
    fn from(error: PinError) -> Self {
        CoSimError::Pin(error)
    }
}

impl From<RunError> for CoSimError {
    fn from(error: RunError) -> Self {
        // Flatten a step solve so callers match one variant for physics failures.
        match error {
            RunError::Solve(error) => CoSimError::Solve(error),
            other => CoSimError::Run(other),
        }
    }
}

impl From<SettleError> for CoSimError {
    fn from(error: SettleError) -> Self {
        CoSimError::Settle(error)
    }
}

#[cfg(test)]
mod tests;
