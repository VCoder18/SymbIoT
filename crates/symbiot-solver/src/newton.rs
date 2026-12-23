//! The operating point of a circuit that contains a nonlinear junction device.
//!
//! Newton's method here is one loop: linearise every junction at its current junction voltage,
//! stamp the result into an assembly and solve it, and repeat from the answer until no junction moved.
//! Each pass is the same linear solve the linear path already trusts,
//! which is why the device law and the matrix never have to know about each other.

use symbiot_core::{
    diode_limit, Assembly, Element, Netlist, SolveError, TerminalTangent, LED_IDEALITY,
};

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
            max_iterations: 100,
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

    // One pair per element, as the history vector is: a slot index is an
    // element index whether or not that element is nonlinear.
    let mut junction = vec![[0.0_f64; 2]; netlist.elements.len()];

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
    junction: &mut [[f64; 2]],
    options: NewtonOptions,
    assembly: &mut Assembly,
    mut linearise: impl FnMut(&[[f64; 2]]) -> Netlist,
) -> Result<Vec<f64>, SolveError> {
    let mut previous = vec![0.0; netlist.num_nodes];
    let mut node = None;
    for _ in 0..options.max_iterations {
        let tangents = terminal_tangents(netlist, junction);
        assembly.refill_linearised(&linearise(junction), &tangents)?;
        let x = assembly.solve()?;

        let tolerance = |next: f64| options.abstol + options.reltol * next.abs();
        let mut settled = true;
        for (slot, element) in netlist.elements.iter().enumerate() {
            if let Some((a, b, is, n)) = junction_model(element) {
                // The solved voltage can be far past anything physical on the first pass,
                // so it is the limited value that becomes the next guess.
                let next = diode_limit(is, n, junction[slot][0], x[a] - x[b]);
                if (next - junction[slot][0]).abs() > tolerance(next) {
                    settled = false;
                }
                junction[slot][0] = next;
                continue;
            }
            match element {
                Element::Bjt {
                    collector,
                    base,
                    emitter,
                    polarity,
                    params,
                } => {
                    let sign = polarity.sign();
                    let be = sign * (x[*base] - x[*emitter]);
                    let bc = sign * (x[*base] - x[*collector]);
                    let next_be = diode_limit(params.is, 1.0, junction[slot][0], be);
                    let next_bc = diode_limit(params.is, 1.0, junction[slot][1], bc);
                    if (next_be - junction[slot][0]).abs() > tolerance(next_be)
                        || (next_bc - junction[slot][1]).abs() > tolerance(next_bc)
                    {
                        settled = false;
                    }
                    junction[slot] = [next_be, next_bc];
                }
                Element::Mosfet {
                    drain,
                    gate,
                    source,
                    polarity,
                    params,
                } => {
                    let sign = polarity.sign();
                    let vgs = sign * (x[*gate] - x[*source]);
                    let vds = sign * (x[*drain] - x[*source]);
                    let body = diode_limit(params.body_is, 1.0, -junction[slot][1], -vds);
                    let next = [vgs, -body];
                    if (next[0] - junction[slot][0]).abs() > tolerance(next[0])
                        || (next[1] - junction[slot][1]).abs() > tolerance(next[1])
                    {
                        settled = false;
                    }
                    junction[slot] = next;
                }
                _ => {}
            }
        }
        node = node_that_moved_most(&x, &mut previous);
        if settled {
            return Ok(x);
        }
    }

    Err(SolveError::NoConvergence {
        node,
        iteration: options.max_iterations,
    })
}

/// The non-ground net whose solved voltage changed most from `previous`,
/// updating `previous` to this pass's node voltages. Ties keep the lower net.
fn node_that_moved_most(new: &[f64], previous: &mut [f64]) -> Option<usize> {
    let mut moved = None;
    let mut max_step = 0.0;
    for (net, before) in previous.iter_mut().enumerate().skip(1) {
        let step = (new[net] - *before).abs();
        *before = new[net];
        if moved.is_none() || step > max_step {
            moved = Some(net);
            max_step = step;
        }
    }
    moved
}

/// The shockley law and terminals of a two-terminal junction: `(a, b, is, n)`.
fn junction_model(element: &Element) -> Option<(usize, usize, f64, f64)> {
    match *element {
        Element::Diode { a, b, is, n } => Some((a, b, is, n)),
        Element::Led { a, b, color } => {
            Some((a, b, color.saturation_current(), LED_IDEALITY))
        }
        _ => None,
    }
}

/// Three-terminal tangents in element slots, so `refill_linearised` can stamp
/// them beside the two-terminal tangents already placed by `linearise`.
fn terminal_tangents(netlist: &Netlist, junction: &[[f64; 2]]) -> Vec<Option<TerminalTangent>> {
    netlist
        .elements
        .iter()
        .enumerate()
        .map(|(slot, element)| element.terminal_tangent(junction[slot]))
        .collect()
}

/// The netlist with every diode or LED replaced by its tangent at `junction`.
///
/// Unlike a step, this leaves reactive elements alone:
/// an operating point has no history to integrate, so a capacitor stays the open circuit it stamps as.
fn linearise(netlist: &Netlist, junction: &[[f64; 2]]) -> Netlist {
    companion::replaced(netlist, |slot, element| element.tangent(junction[slot][0]))
}

#[cfg(test)]
mod tests;