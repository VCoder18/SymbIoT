//! The circuit description the solver consumes.

use serde::{Deserialize, Serialize};

use crate::bjt::{BjtParams, BjtPolarity};
use crate::error::SolveError;
use crate::led::LedColor;
use crate::mosfet::{MosfetParams, MosfetPolarity};
use crate::waveform::Waveform;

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
    /// It has no conductance of its own, so a linear solve must refuse it rather than silently drop it.
    Diode { a: usize, b: usize, is: f64, n: f64 },
    /// A light-emitting diode: the diode law with the colour's forward voltage
    /// pinned at 20 mA, from `a` to `b`.
    ///
    /// Derived parameters keep the element the same size as a diode and leave
    /// no model value that could be outside its valid range.
    Led { a: usize, b: usize, color: LedColor },
    /// A source holding `v` volts. With a `waveform`, `v` is the level the shape swings around and the held value is `v + waveform.value(t)`.
    ///
    /// The shape is boxed because this enum is closed once per element on every Newton iteration of every step,
    /// and a bare shape would more than double the size of every element in the vector that step rebuilds (40 bytes -> 88, measured). 
    VoltageSource { 
        a: usize,
        b: usize,
        v: f64,
        /// Absent for a plain source: the shape is what makes this one change with time.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        waveform: Option<Box<Waveform>>,
    },
    /// A source pushing `i` amps from `a` to `b`, with the same waveform rule.
    CurrentSource {
        a: usize,
        b: usize,
        i: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        waveform: Option<Box<Waveform>>,
    },
    /// A bipolar junction transistor: Ebers–Moll with Early effect.
    ///
    /// Parameters are boxed on the same measured size rule as the source
    /// waveform: an inline parameter struct would grow every element in the
    /// vector that each Newton pass rebuilds.
    Bjt {
        collector: usize,
        base: usize,
        emitter: usize,
        polarity: BjtPolarity,
        params: Box<BjtParams>,
    },
    /// A MOSFET: level-1 square-law channel with a source–drain body diode.
    /// Bulk is tied to the source, so the device has three terminals.
    Mosfet {
        drain: usize,
        gate: usize,
        source: usize,
        polarity: MosfetPolarity,
        params: Box<MosfetParams>,
    },
}

impl Element {
    /// The two nets this element connects, in `(a, b)` order.
    pub fn nodes(&self) -> (usize, usize) {
        match self {
            Element::Resistor { a, b, .. }
            | Element::Capacitor { a, b, .. }
            | Element::Inductor { a, b, .. }
            | Element::Diode { a, b, .. }
            | Element::Led { a, b, .. }
            | Element::VoltageSource { a, b, .. }
            | Element::CurrentSource { a, b, .. } => (*a, *b),
            Element::Bjt {
                collector, emitter, ..
            } => (*collector, *emitter),
            Element::Mosfet { drain, source, .. } => (*drain, *source),
        }
    }

    /// Every net this element connects, in terminal order, plus how many of
    /// the three slots are used.
    ///
    /// BJT order is `[collector, base, emitter]`; MOSFET order is
    /// `[drain, gate, source]`; a two-terminal element fills `[a, b, 0]`.
    pub fn terminals(&self) -> ([usize; 3], usize) {
        match self {
            Element::Resistor { a, b, .. }
            | Element::Capacitor { a, b, .. }
            | Element::Inductor { a, b, .. }
            | Element::Diode { a, b, .. }
            | Element::Led { a, b, .. }
            | Element::VoltageSource { a, b, .. }
            | Element::CurrentSource { a, b, .. } => ([*a, *b, 0], 2),
            Element::Bjt {
                collector,
                base,
                emitter,
                ..
            } => ([*collector, *base, *emitter], 3),
            Element::Mosfet {
                drain,
                gate,
                source,
                ..
            } => ([*drain, *gate, *source], 3),
        }
    }

    /// The shape this element follows in time, if it follows one.
    pub fn waveform(&self) -> Option<&Waveform> {
        match self {
            Element::VoltageSource { waveform, .. } | Element::CurrentSource { waveform, .. } => {
                waveform.as_deref()
            }
            _ => None,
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

    /// This element at one instant: a waveform is folded into the source's value and then forgotten,
    /// because a solved instant has no time left in it.
    fn at(&self, t: f64) -> Element {
        match self {
            Element::VoltageSource { a, b, v, waveform } => Element::VoltageSource {
                a: *a,
                b: *b,
                v: v + waveform.as_deref().map_or(0.0, |wave| wave.value(t)),
                waveform: None,
            },
            Element::CurrentSource { a, b, i, waveform } => Element::CurrentSource {
                a: *a,
                b: *b,
                i: i + waveform.as_deref().map_or(0.0, |wave| wave.value(t)),
                waveform: None,
            },
            other => other.clone(),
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
            let (nodes, count) = element.terminals();
            for &node in &nodes[..count] {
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
            match element {
                Element::Bjt { params, .. } if !params.is_valid() => {
                    return Err(SolveError::InvalidModel { element: index });
                }
                Element::Mosfet { params, .. } if !params.is_valid() => {
                    return Err(SolveError::InvalidModel { element: index });
                }
                _ => {}
            }

            if let Some(waveform) = element.waveform() {
                if !waveform.is_valid() {
                    return Err(SolveError::InvalidModel { element: index });
                }
            }
        }
        Ok(())
    }

    /// The same circuit at one instant.
    ///
    /// The result has the same nets, the same element count and the same slots in the same order,
    /// and no waveform anywhere: every source is replaced by teh number it holds at `t`.
    /// A caller who keeps the instant's indiced keeps every index it had,
    /// which is what lets the history and the solution vectors survive a step.
    pub fn at(&self, t: f64) -> Netlist {
        let mut instant = Netlist {
            num_nodes: self.num_nodes,
            elements: Vec::with_capacity(self.elements.len()),
        };
        self.at_into(t, &mut instant);
        instant
    }

    /// [`Netlist::at`] into a netlist the caller already owns.
    ///
    /// Same guarantee, one allocation: the vector is cleared and refilled,
    /// so its capacity survives the step.
    /// A transient solves once per step, and a fresh netlist per step would be a fresh allocation per step for no answer.
    pub fn at_into(&self, t: f64, out: &mut Netlist) {
        out.num_nodes = self.num_nodes;
        out.elements.clear();
        out.elements
            .extend(self.elements.iter().map(|element| element.at(t)));
    }

    /// The first instant after `t` at which any source's shape bends.
    ///
    /// The smallest corner over every element that carries a waveform,
    /// so a caller that lands on each answer in turn never steps across a bend.
    /// `None` when nothing here moves with time, or when the only shapes are smooth ones.
    pub fn next_corner_after(&self, t: f64) -> Option<f64> {
        self.elements
            .iter()
            .filter_map(|element| element.waveform())
            .filter_map(|shape| shape.next_corner_after(t))
            .min_by(f64::total_cmp)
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
