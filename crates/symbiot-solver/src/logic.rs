//! Bounded local fixed-point settle of a combinational pin cluster.
//!
//! A rule is a combinational relation `output = input XOR invert`. Outputs are
//! driven high/low; a rule that reads a driven pin reads its drive, and a rule
//! that reads an input pin reads its comparator latch. The cluster is iterated
//! in rule order (Gauss-Seidel) up to a fixed pass cap. Reaching the cap with a
//! pin still changing is a named conflict, never a silently accepted state.

use crate::pin::{PinDrive, PinDriver, PinError};
use crate::session::Simulation;

/// Fixed pass cap for one timestamp's local settle.
pub const SETTLE_PASS_CAP: usize = 8;

/// One combinational rule evaluated during a settle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LogicRule {
    pub output: usize,
    pub input: usize,
    pub invert: bool,
}

/// Why a local settle did not produce a consistent cluster.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SettleError {
    /// The pass cap was reached with the named pins still changing.
    Conflict { cap: usize, pins: Vec<usize> },
    /// A rule names a pin the run does not have.
    UnknownPin { rule: usize, pin: usize, pins: usize },
    /// A pin drive could not be applied to the running circuit.
    Pin(PinError),
}

impl std::fmt::Display for SettleError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SettleError::Conflict { cap, pins } => write!(
                f,
                "local fixed point did not settle within {cap} passes; changing pins {pins:?}"
            ),
            SettleError::UnknownPin { rule, pin, pins } => write!(
                f,
                "rule {rule} names pin {pin}, but the run has {pins} pins"
            ),
            SettleError::Pin(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for SettleError {}

impl From<PinError> for SettleError {
    fn from(error: PinError) -> Self {
        SettleError::Pin(error)
    }
}

/// Checks every rule's pin indices before any drive is applied.
pub(crate) fn validate_rules(rules: &[LogicRule], pins: &[PinDriver]) -> Result<(), SettleError> {
    for (index, rule) in rules.iter().enumerate() {
        for pin in [rule.output, rule.input] {
            if pin >= pins.len() {
                return Err(SettleError::UnknownPin {
                    rule: index,
                    pin,
                    pins: pins.len(),
                });
            }
        }
    }
    Ok(())
}

/// Resolves `rules` at one timestamp, applying drive changes to `sim`.
///
/// Every rule is validated before any drive moves.
pub fn settle(
    rules: &[LogicRule],
    pins: &mut [PinDriver],
    sim: &mut Simulation,
) -> Result<(), SettleError> {
    validate_rules(rules, pins)?;
    settle_validated(rules, pins, sim)
}

/// Resolves rules whose pins were already checked by [`validate_rules`].
pub(crate) fn settle_validated(
    rules: &[LogicRule],
    pins: &mut [PinDriver],
    sim: &mut Simulation,
) -> Result<(), SettleError> {
    let mut changing = Vec::new();
    for _ in 1..=SETTLE_PASS_CAP {
        changing.clear();
        for rule in rules {
            let want = if pins[rule.input].logical_read() ^ rule.invert {
                PinDrive::High
            } else {
                PinDrive::Low
            };
            if pins[rule.output].drive() != want {
                pins[rule.output].set_drive(sim, want)?;
                changing.push(rule.output);
            }
        }
        if changing.is_empty() {
            return Ok(());
        }
    }
    Err(SettleError::Conflict {
        cap: SETTLE_PASS_CAP,
        pins: changing,
    })
}

#[cfg(test)]
mod tests;
