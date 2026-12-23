//! What an element is, electrically.
//!
//! The assembler only ever asks three questions of a linearised element:
//! what conductance it presents, what current it injects, and whether it owns a branch row.
//! Every device answers them here, so adding a device is one file.
//! Nothing here knows about time: a step arrives as four coefficients and a history,
//! which is all the time a solved instant has left in it.

use crate::netlist::{Element, Netlist};

/// A conductance no device may fall below.
///
/// A reverse-biased diode's incremental conductance underflows to zero within a few tens of volts,
/// and `1/0` is not a resistance the stamper will accept.
/// One picosiemens is small enough to be leakage and large enough to stay finite.
pub const GMIN: f64 = 1e-12;

/// The linear stand-in for one element at one step.
///
/// The element's terminal current, positive from `a` to `b`, is `g * v - i`,
/// with `v` the voltage across it — the same sign convention the stamper
/// already uses for `CurrentSource`, so nothing negates anything.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Companion {
    pub g: f64,
    pub i: f64,
}

impl Companion {
    /// The terminal current of the element it stands in for, positive `a` to `b`.
    ///
    /// The same expression that wrote the companion reads it back,
    /// so the element's current and the matrix cannot disagree by a sign.
    pub(crate) fn current(&self, v: f64) -> f64 {
        self.g * v - self.i
    }
}

/// The linear stand-in for one three-terminal nonlinear element at one guess.
///
/// Terminal currents leaving each node into the device are
/// `g * (v - v_guess) + i_guess = g * v + rhs`, so `g` and `rhs` stamp into
/// the node rows directly. The rows and columns sum to zero, which is what
/// makes the constant term independent of the common-mode voltage.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerminalTangent {
    pub nodes: [usize; 3],
    pub g: [[f64; 3]; 3],
    pub rhs: [f64; 3],
}

/// How one integration method weights the state at this step.
///
/// Moved here from the solver because it is the input a device needs, not a property of the method that produced it:
/// `a2` is zero for every method this crate ships and is kept for the one that will not be.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    pub a0: f64,
    pub a1: f64,
    pub a2: f64,
    pub b1: f64,
}

/// What a reactive element remembers between steps.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct History {
    pub q: f64,
    pub f: f64,
}

impl Element {
    /// This element's tangent at `junction`, as `i = g * v - i_eq`.
    ///
    /// Same shape as a recursive companion, so the stamper places it with no special case.
    /// `GMIN` floors the conductance,
    /// and because `i_eq = g * v - i(v)` is built from the same `g` that leak cancels at the fixed point:
    /// it changes the path the iteration takes, never the answer it lands on.
    pub fn tangent(&self, junction: f64) -> Option<Companion> {
        let (is, n) = self.junction_parameters()?;
        let g = crate::diode_conductance(is, n, junction) + GMIN;
        Some(Companion {
            g,
            i: g * junction - crate::diode_current(is, n, junction),
        })
    }

    /// The Shockley parameters `(is, n)` of a diode or LED, or `None` for an
    /// element whose law is not a single junction.
    fn junction_parameters(&self) -> Option<(f64, f64)> {
        match *self {
            Element::Diode { is, n, .. } => Some((is, n)),
            Element::Led { color, .. } => {
                Some((color.saturation_current(), crate::led::LED_IDEALITY))
            }
            _ => None,
        }
    }

    /// This element's three-terminal tangent at `state`, for a BJT or MOSFET.
    ///
    /// `state` is the pair of controlling junction voltages: `[vbe, vbc]` for
    /// a BJT and `[vgs, vds]` for a MOSFET, both in the polarity's normalised
    /// orientation.
    pub fn terminal_tangent(&self, state: [f64; 2]) -> Option<TerminalTangent> {
        match self {
            Element::Bjt {
                collector,
                base,
                emitter,
                polarity,
                params,
            } => Some(crate::bjt::tangent(
                [*collector, *base, *emitter],
                *polarity,
                params,
                state,
            )),
            Element::Mosfet {
                drain,
                gate,
                source,
                polarity,
                params,
            } => Some(crate::mosfet::tangent(
                [*drain, *gate, *source],
                *polarity,
                params,
                state,
            )),
            _ => None,
        }
    }

    /// The companion for `k` at `before`, or `None` when there is no state to
    /// remember.
    ///
    /// A zero-farad capacitor is skipped rather than turned into an infinite
    /// resistance — it is an open circuit, and it is already one because a
    /// capacitor stamps nothing. A zero-henry inductor is skipped too, and left
    /// as an `Element::Inductor`, whose branch row pins zero volts: a short,
    /// which is what zero inductance is.
    pub fn companion(&self, k: Coefficients, before: History) -> Option<Companion> {
        match *self {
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
            },
            _ => None,
        }
    }

    /// The current through this element at a solved instant, positive `a` to `b`.
    ///
    /// `companion` is what the step was built with, or `None`.
    /// A diode or LED reads its own exponential at the solved voltage, not the tangent's linear form:
    /// the tangent is what the iteration walks on, the exponential is where it lands.
    pub fn terminal_current(&self, v: f64, companion: Option<Companion>) -> f64 {
        match *self {
            Element::Resistor { r, .. } => v / r,
            Element::Diode { .. } | Element::Led { .. } => {
                let (is, n) = self
                    .junction_parameters()
                    .expect("matched a junction element");
                crate::diode_current(is, n, v)
            }
            Element::CurrentSource { i, .. } => i,
            _ => companion.map_or(0.0, |comp| comp.current(v))
        }
    }
}

/// The current through every element at one solved instant, in netlist order.
///
/// Branch rows belong to the netlist the step solved, not to the one that was drawn:
/// a positive inductor is a conductance there and has no row, while a zero-henry one is a short and keeps one.
/// The walk asks `branch_voltage` — the same question `num_branches` counts
/// with — and reads a row only when the step did not replace the element.
pub fn currents(netlist: &Netlist, x: &[f64], before: &[History], k: Coefficients) -> Vec<f64> {
    let mut branch = netlist.num_nodes;
    netlist
        .elements
        .iter()
        .enumerate()
        .map(|(slot, element)| {
            let (a, b) = element.nodes();
            let v = x[a] - x[b];
            let companion = element.companion(k, before[slot]);
            if companion.is_none() && element.branch_voltage().is_some() {
                let current = x[branch];
                branch += 1;
                return current;
            }
            match element {
                Element::Bjt {
                    collector,
                    base,
                    emitter,
                    polarity,
                    params,
                } => crate::bjt::collector_current(
                    *polarity,
                    params,
                    x[*collector],
                    x[*base],
                    x[*emitter],
                ),
                Element::Mosfet {
                    drain,
                    gate,
                    source,
                    polarity,
                    params,
                } => crate::mosfet::drain_current(
                    *polarity,
                    params,
                    x[*drain],
                    x[*gate],
                    x[*source],
                ),
                _ => element.terminal_current(v, companion),
            }
        })
        .collect()
}

/// The history after the step, read from the solved vector.
///
/// The current is recovered from the same companion the step was built with,
/// so the state and the solution cannot drift apart by one step — which is the
/// failure mode of keeping a separate "previous current" array.
pub fn history(netlist: &Netlist, before: &[History], x: &[f64], k: Coefficients) -> Vec<History> {
    netlist
        .elements
        .iter()
        .enumerate()
        .map(|(slot, element)| {
            let Some(companion) = element.companion(k, before[slot]) else {
                return History::default();
            };
            let (a, b) = element.nodes();
            let v = x[a] - x[b];
            let i = companion.current(v);
            match *element {
                Element::Capacitor { c, .. } => History { q: v * c, f: i },
                Element::Inductor { l, .. } => History { q: i * l, f: v },
                _ => History::default(),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests;