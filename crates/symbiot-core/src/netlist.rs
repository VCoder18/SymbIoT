//! The circuit description the solver consumes.

use serde::{Deserialize, Serialize};

use crate::error::SolveError;

/// One element, addressed by net index rather than by coordinate or pin.
///
/// Nets are numbered `0..num_nodes` and net 0 is ground. Endpoints are ordered:
/// for a source, `v(a) - v(b) = v`, and its current flows from `a` to `b`.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Element {
    Resistor { a: usize, b: usize, r: f64 },
    Capacitor { a: usize, b: usize, c: f64 },
    Inductor { a: usize, b: usize, l: f64 },
    /// A junction diode: `i = is * (exp(v / nVt) - 1)`, from `a` to `b`.
    ///
    /// It has no conductance of its own, so it is the one element a linear solve must refuse rather than silently drop.
    Diode { a: usize, b: usize, is: f64, n: f64 },
    VoltageSource { a: usize, b: usize, v: f64 },
    CurrentSource { a: usize, b: usize, i: f64 },
}

impl Element {
    /// The two nets this element connects, in `(a, b)` order.
    pub fn nodes(&self) -> (usize, usize) {
        match self {
            Element::Resistor { a, b, .. }
            | Element::Capacitor { a, b, .. }
            | Element::Inductor { a, b, .. }
            | Element::Diode { a, b, .. }
            | Element::VoltageSource { a, b, .. }
            | Element::CurrentSource { a, b, .. } => (*a, *b),
        }
    }

    /// The voltage this element pins across itself, if its current is a matrix
    /// unknown. A source pins its value; an inductor pins zero, because a short
    /// is a branch row and not a conductance.
    pub fn branch_voltage(&self) -> Option<f64> {
        match self {
            Element::VoltageSource { v, .. } => Some(*v),
            Element::Inductor { .. } => Some(0.0),
            _ => None,
        }
    }
}

/// The circuit the solver consumes.
///
/// Solution layout, fixed here so every caller agrees: one voltage per net with
/// ground pinned at index 0, then one current per branch-carrying element in
/// netlist order.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Netlist {
    pub num_nodes: usize,
    pub elements: Vec<Element>,
}

/// Rejects a netlist the solver cannot stamp safely: a net index past the end of
/// the matrix, or a zero-ohm resistor that would stamp as NaN.
impl Netlist {
    pub fn validate(&self) -> Result<(), SolveError> {
        if self.num_nodes == 0 {
            return Err(SolveError::NoGround);
        }
        for (index, element) in self.elements.iter().enumerate() {
            let (a, b) = element.nodes();
            for node in [a, b] {
                if node >= self.num_nodes {
                    return Err(SolveError::NodeOutOfRange { element: index, node });
                }
            }
            if let Element::Resistor { r, .. } = element {
                // Negative resistance is legitimate (active devices); zero and
                // non-finite are not.
                if !r.is_finite() || *r == 0.0 {
                    return Err(SolveError::ShortCircuit { element: index });
                }
            }
            if let Element::Diode { is, n, .. } = element {
                // Both parameters divide or scale an exponential;
                // zero or negative turns the device into a short, an open, or a NaN.
                if !is.is_finite() || *is <= 0.0 || !n.is_finite() || *n <= 0.0 {
                    return Err(SolveError::InvalidModel { element: index });
                }
            }
        }
        Ok(())
    }

    /// How many current unknowns follow the node voltages in the solution.
    pub fn num_branches(&self) -> usize {
        self.elements
            .iter()
            .filter(|element| element.branch_voltage().is_some())
            .count()
    }
}

#[cfg(test)]
mod tests;
