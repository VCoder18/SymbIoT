
//! Substituting `f_n = a0·q_n + a1·q_{n−1} + a2·q_{n−2} − b1·f_{n−1}` into an
//! element's own `q` gives its terminal current at the new step:
//!
//! ```text
//! i_n = g·v_n − i_eq
//! ```
//!
//! The stamper already places both halves — a conductance and a current source
//! — so no part of the matrix knows this step exists. A diode at one guess of its junction voltage has the same shape,
//! which is why it is linearised here too and not in the matrix.

use symbiot_core::{diode_conductance, diode_current, Element, Netlist};

use crate::integrator::Coefficients;
use crate::state::History;

/// A conductance no device may fall below.
///
/// A reverse-biased diode's incremental conductance underflows to zero within a few tens of volts,
/// and `1/0` is not a resistance the stamper will accept.
/// One picosiemens is small enough to be leakage and large enough to stay finite.
const GMIN: f64 = 1e-12;

/// The linear stand-in for one element at one step.
///
/// The element's terminal current, positive from `a` to `b`, is `g * v - i`,
/// with `v` the voltage applied across it. That is the same sign convention the
/// stamper already uses for `CurrentSource`, so nothing here negates anything.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Companion {
    pub g: f64,
    pub i: f64,
}

impl Companion {
    /// The terminal current of the element it stands in fr, positive `a` to `b`.
    ///
    /// The same expression that wrote the companion reads it back,
    /// so the element's curretn and the matrix cannot disagree by a sign.
    pub(crate) fn current(&self, v: f64) -> f64 {
        self.g * v - self.i
    }
}

/// The companion for `element`, or `None` when it has no state to remember.
///
/// A zero-farad capacitor is skipped rather than turned into an infinite
/// resistance — it is an open circuit, and it is already one because a capacitor
/// stamps nothing. A zero-henry inductor is skipped too, and left as an
/// `Element::Inductor`, whose branch row pins zero volts: a short, which is what
/// zero inductance is.
fn of(element: &Element, before: History, k: Coefficients) -> Option<Companion> {
    match *element {
        Element::Capacitor { c, .. } if c > 0.0 => Some(Companion {
            g: k.a0 * c,
            i: -k.a1 * before.q + k.b1 * before.f,
        }),
        Element::Inductor { l, .. } if l > 0.0 => {
            let a0l = k.a0 * l;
            Some(Companion {
                g: 1.0 / a0l,
                i: (k.a1 * before.q - k.b1 * before.f) / a0l,
            })
        }
        _ => None,
    }
}

/// The tangent of a diode at junction voltage `v`, as `i = g * v - i_eq`.
///
/// Same shape as a recursive companion, so the stamper places it with no special case.
/// `GMIN` floors the conductance, and because `i_eq = g * v - i(v)` is built from the same `g`
/// the leak cancels at the fixed point: it changes the path the iteration takes, never the answer it lands on.
fn diode_tangent(is: f64, n: f64, v: f64) -> Companion {
    let g = diode_conductance(is, n, v) + GMIN;
    Companion { g, i: g * v - diode_current(is, n, v) }
}

/// The tangent of `element` at junction voltage `v`, or `None` when it has none.
///
/// The one place that turns a diode into a linear element,
/// so the operating point and the time step cannot disagree about the sign or the floor.
pub(crate) fn diode_companion(element: &Element, v: f64) -> Option<Companion> {
    let Element::Diode { is, n, .. } = *element else { return None };
    Some(diode_tangent(is, n, v))
}

/// The netlist to solve for one step, with every diode held at `junction`.
///
/// Each replaced element's own slot becomes its conductance,
/// so slot indices are untouched and `ShortCircuit { element }` still names the element you drew.
/// The matching current sources are all appended after the last original element,
/// for the same reason. `junction` has one slot per element, like `history`; only a diode's slot is read.
pub fn step_netlist(
    netlist: &Netlist,
    history: &[History],
    k: Coefficients,
    junction: &[f64],
) -> Netlist {
    replaced(netlist, |slot, element| {
        diode_companion(element, junction[slot]).or_else(|| of(element, history[slot], k))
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

/// The history after the step, read from the solved vector.
///
/// The current is recovered from the same companion the step was built with, so
/// the state and the solution cannot drift apart by one step
/// which is the failure mode of keeping a separate "previous current" array.
pub fn history_after(
    netlist: &Netlist,
    before: &[History],
    x: &[f64],
    k: Coefficients,
) -> Vec<History> {
    netlist
        .elements
        .iter()
        .enumerate()
        .map(|(slot, element)| {
            let Some(companion) = of(element, before[slot], k) else {
                return History { q: 0.0, f: 0.0 };
            };
            let (a, b) = element.nodes();
            let v = x[a] - x[b];
            let i = companion.current(v);
            match *element {
                Element::Capacitor { c, .. } => History {
                    q: v * c,
                    f: i,
                },
                Element::Inductor { l, .. } => History {
                    q: i * l,
                    f: v,
                },
                _ => History { q: 0.0, f: 0.0 }
            }
        })
        .collect()
}

/// The current through every element at one solved instant, in netlist order.
///
/// That branch rows belong to the netlist the step solved, not to the one that was drawn:
/// a positive inductor is a conductance there and has no row.
/// The replacement rule below is the same `of` that built the step,
/// so the counter and the matrix cannot disagree about which row is a source's
pub(crate) fn currents_at(
    netlist: &Netlist,
    x: &[f64],
    before: &[History],
    k: Coefficients,
) -> Vec<f64> {
    let mut branch = netlist.num_nodes;
    netlist
        .elements
        .iter()
        .enumerate()
        .map(|(slot, element)| {
            let (a, b) = element.nodes();
            let v = x[a] - x[b];
            let companion = of(element, before[slot], k);
            // A diode is always replaced in a step, even though `of` does not know about it.
            let replaced = companion.is_some() || matches!(element, Element::Diode { .. });
            
            match *element {
                // The only currents `x` carries directly.
                Element::VoltageSource { .. } | Element::Inductor { .. } if !replaced => {
                    let current = x[branch];
                    branch += 1;
                    current
                }
                Element::Resistor { r, .. } => v / r,
                Element::Diode { is, n, .. } => diode_current(is, n, v),
                Element::CurrentSource { i, .. } => i,
                // A reactive element: the stamper placed a conductance,
                // so the terminal current is the companion's, not the resistor's.
                _ => companion.map_or(0.0, |comp| comp.current(v)),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests;