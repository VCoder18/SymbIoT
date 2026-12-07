//! The operating point of a circuit that contains a diode.
//!
//! Newton's method here is one loop: linearise every diode at its current junction voltage,
//! hand the linear solver a netlist with no diode left in it, and repeat from the answer until no junction moved.
//! Each pass is the same `solve_dc` the linear path already trusts,
//! which is why the device law and the matrix never have to know about each other.

use symbiot_core::{
    diode_conductance, diode_current, diode_limit, solve_dc, Element, Netlist, SolveError,
};

/// A conductance no diode may fall below.
///
/// A reverse-biased diode's incremental conductance underflows to zero within a few tens of volts,
/// and `1/0` is not a resistance the stamper will accept.
/// One picosiemens is small enough to be leakage and large enough to stay finite.
const GMIN: f64 = 1e-12;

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
/// A netlist with no diode returns on the first pass: the loop body is then just `solve_dc`,
/// so there is no second code path to drift.
pub fn solve_nonlinear(netlist: &Netlist, options: NewtonOptions) -> Result<Vec<f64>, SolveError> {
    netlist.validate()?;

    // One slot per element, as the history vector is: a slot index is an element
    // index whether or not that element is a diode.
    let mut junction = vec![0.0_f64; netlist.elements.len()];

    for _ in 0..options.max_iterations {
        let linear = linearise(netlist, &junction);
        let x = solve_dc(&linear)?;

        let mut settled = true;
        for (slot, element) in netlist.elements.iter().enumerate() {
            let Element::Diode { a, b, is, n } = element else { continue };
            // The solved voltage can be far past anything physical on the first pass, so it is the limited value that becomes the next guess.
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
/// Same shape as the reactive companions: a conductance in the element's own slot and a current source appended after the last element,
/// so slot indices survive and `Nonlinear { element }` still names the diode you drew.
fn linearise(netlist: &Netlist, junction: &[f64]) -> Netlist {
    let mut elements = Vec::with_capacity(netlist.elements.len() + 4);
    let mut sources = Vec::new();

    for (slot, element) in netlist.elements.iter().enumerate() {
        let Element::Diode { a, b, is, n } = element else {
            elements.push(element.clone());
            continue;
        };
        let v = junction[slot];
        let g = diode_conductance(*is, *n, v) + GMIN;
        // The tangent through (v, i(v)), written as `i = g * v - i_eq`,
        // so the existing stamper places it with no special case.
        let i_eq = g * v - diode_current(*is, *n, v);
        elements.push(Element::Resistor {
            a: *a,
            b: *b,
            r: 1.0 / g
        });
        sources.push(Element::CurrentSource {
            a: *a,
            b: *b,
            i: i_eq
        });
    }
    elements.extend(sources);

    Netlist {
        num_nodes: netlist.num_nodes,
        elements
    }
}

#[cfg(test)]
mod tests;