
//! Substituting `f_n = a0·q_n + a1·q_{n−1} + a2·q_{n−2} − b1·f_{n−1}` into an
//! element's own `q` gives its terminal current at the new step:
//!
//! ```text
//! i_n = g·v_n − i_eq
//! ```
//!
//! The stamper already places both halves — a conductance and a current source
//! — so no part of the matrix knows this step exists. A diode or LED at one guess of its junction voltage has the same shape,
//! which is why it is linearised by the same rule and not in the matrix.

use symbiot_core::{Coefficients, Companion, Element, History, Netlist};

/// The netlist to solve for one step, with every diode or LED held at `junction`.
///
/// Each replaced element's own slot becomes its conductance,
/// so slot indices are untouched and `ShortCircuit { element }` still names the element you drew.
/// The matching current sources are all appended after the last original element,
/// for the same reason. `junction` has one pair per element, like `history`; only a diode or LED's first value is read.
pub fn step_netlist(
    netlist: &Netlist,
    history: &[History],
    k: Coefficients,
    junction: &[[f64; 2]],
) -> Netlist {
    replaced(netlist, |slot, element| {
        element
            .tangent(junction[slot][0])
            .or_else(|| element.companion(k, history[slot]))
    })
}

/// Rebuilds `netlist` with a companion in the slot of every element `companion_at` answers for.
///
/// One replacement path for both kinds of companion: reactive state and diode tangents differ only in which slot returns `Some`.
/// Keeping it in one place is what keeps the two from drifting apart.
pub(crate) fn replaced(
    netlist: &Netlist,
    mut companion_at: impl FnMut(usize, &Element) -> Option<Companion>,
) -> Netlist {
    let mut elements = Vec::with_capacity(netlist.elements.len() + 4);
    let mut sources: Vec<Element> = Vec::new();

    for (slot, element) in netlist.elements.iter().enumerate() {
        let Some(companion) = companion_at(slot, element) else {
            elements.push(element.clone());
            continue;
        };
        let (a, b) = element.nodes();
        elements.push(Element::Resistor {
            a,
            b,
            r: 1.0 / companion.g,
        });
        sources.push(Element::CurrentSource {
            a,
            b,
            i: companion.i,
            waveform: None,
        });
    }
    elements.extend(sources);
    
    Netlist { num_nodes: netlist.num_nodes, elements }
}

#[cfg(test)]
mod tests;
