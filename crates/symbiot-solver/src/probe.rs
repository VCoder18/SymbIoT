//! Turning a solved frame into a measurement.

use symbiot_core::{led_brightness, Element, Netlist};

use crate::run::Frame;
use crate::time::Time;

/// One thing an insrument can point at.
///
/// A probe is a reader and nothing else: it cannot change a run, and it names what the editor and the netlist already name
/// a net, or a slot in `netlist.elements`. Resolving a component id to that slot is the editor's job, not the probe's.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Probe {
    /// The potential of `net` relative to ground, in volts.
    NetVoltage(usize),
    /// The voltage across an element, `v(a) - v(b)`, in volts.
    ElementVoltage(usize),
    /// The current through an element, positive from `a` to `b`, in amps.
    ElementCurrent(usize),
    /// The relative light output of an LED slot, 0.0 dark to 1.0 at its rated
    /// current. `None` when the slot is absent or is not an LED.
    LedBrightness(usize),
}

impl Probe {
    /// This probe's value in one frame, or `None` when it names something the netlist or the frame does not have.
    pub fn read(&self, netlist: &Netlist, frame: &Frame) -> Option<f64> {
        match self {
            Probe::NetVoltage(net) => frame.x.get(*net).copied(),
            Probe::ElementVoltage(element) => {
                let (a, b) = netlist.elements.get(*element)?.nodes();
                Some(*frame.x.get(a)? - *frame.x.get(b)?)
            }
            Probe::ElementCurrent(element) => frame.currents.get(*element).copied(),
            Probe::LedBrightness(element) => {
                if !matches!(netlist.elements.get(*element), Some(Element::Led { .. })) {
                    return None;
                }
                frame
                    .currents
                    .get(*element)
                    .map(|current| led_brightness(*current))
            }
        }
    }
}

/// One probe read at every frame of a run.
#[derive(Debug, Clone, PartialEq)]
pub struct Trace {
    pub probe: Probe,
    pub samples: Vec<(Time, f64)>,
}

/// Sample `probe` once per frame, in order.
///
/// A frame the probe cannot read is skipped rather than guessed at,
/// so a trace is only as long as the frames that actually answered.
pub fn capture(netlist: &Netlist, probe: Probe, frames: &[Frame]) -> Trace {
    Trace {
        probe,
        samples: frames
            .iter()
            .filter_map(|frame| probe.read(netlist, frame).map(|value| (frame.t, value)))
            .collect(),
    }
}

#[cfg(test)]
mod tests;