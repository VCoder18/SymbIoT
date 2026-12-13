//! The operating point of a circuit that contains a diode.
//!
//! Newton's method here is one loop: linearise every diode at its current junction voltage,
//! stamp the result into an assembly and solve it, and repeat from the answer until no junction moved.
//! Each pass is the same linear solve the linear path already trusts,
//! which is why the device law and the matrix never have to know about each other.

use symbiot_core::{diode_limit, Assembly, Element, Netlist, SolveError};

use crate::companion;

/// When to stop, and how close is close enough.
#[derive(Debug, Clone, Copy)]
pub struct NewtonOptions {
    pub max_iterations: usize,
    /// Volts a junction may still move and count as settled.
    pub abstol: f64,
    /// Fraction of the junction voltage, added to `abstol`.
    pub reltol: f64,
}

impl Default for NewtonOptions {
    fn default() -> Self {
        NewtonOptions {
            max_iterations: 32,
            abstol: 1e-9,
            reltol: 1e-6,
        }
    }
}

/// Solves the operating point, linearising every diode as it goes.
///
/// A netlist with no diode returns on the first pass: the loop body is then just
/// one refill and one solve, so there is no second code path to drift.
pub fn solve_nonlinear(netlist: &Netlist, options: NewtonOptions) -> Result<Vec<f64>, SolveError> {
    netlist.validate()?;

    // One slot per element, as the history vector is: a slot index is an element
    // index whether or not that element is a diode.
    let mut junction = vec![0.0_f64; netlist.elements.len()];

    let mut assembly = Assembly::default();
    solve_with(netlist, &mut junction, options, &mut assembly, |guess| {
        linearise(netlist, guess)
    })
}

/// Walks `junction` until no slot moves, then returns the solution that settled it.
///
/// `junction` is the starting guess and is left holding the final one,
/// so a caller stepping through time can start each step from the answer before it instead of from rest.
/// `assembly` is the matrix the loop solves in, passed in so a run can keep it
/// across steps and reuse the factor while the stamped values repeat.
/// `linearise` builds the netlist to solve for a given guess —
/// a diode's tangent, plus whatever else that caller's step needs.
pub(crate) fn solve_with(
    netlist: &Netlist,
    junction: &mut [f64],
    options: NewtonOptions,
    assembly: &mut Assembly,
    mut linearise: impl FnMut(&[f64]) -> Netlist,
) -> Result<Vec<f64>, SolveError> {
    for _ in 0..options.max_iterations {
        assembly.refill(&linearise(junction))?;
        let x = assembly.solve()?;
        
        let mut settled = true;
        for (slot, element) in netlist.elements.iter().enumerate() {
            let Element::Diode { a, b, is, n } = element else { continue };
            // The solved voltage can be far past anything physical on the first pass,
            // so it is the limited value that becomes the next guess.
            let next = diode_limit(*is, *n, junction[slot], x[*a] - x[*b]);
            if (next - junction[slot]).abs() > options.abstol + options.reltol * next.abs() {
                settled = false;
            }
            junction[slot] = next;
        }
        if settled {
            return Ok(x);
        }
    }

    Err(SolveError::NoConvergence {
        iterations: options.max_iterations,
    })
}

/// The netlist with every diode replaced by its tangent at `junction`.
///
/// Unlike a step, this leaves reactive elements alone:
/// an operating point has no history to integrate, so a capacitor stays the open circuit it stamps as.
fn linearise(netlist: &Netlist, junction: &[f64]) -> Netlist {
    companion::replaced(netlist, |slot, element| element.tangent(junction[slot]))
}

#[cfg(test)]
mod tests;