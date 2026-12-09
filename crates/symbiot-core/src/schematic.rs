//! The schematic the user draws: components with pins, wires between pins.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};

use crate::error::SolveError;
use crate::netlist::{Element, Netlist};
use crate::waveform::Waveform;

/// A component's id, as the editor assigns it. Never a matrix index.
pub type ComponentId = String;

/// One pin on one component.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Pin {
    pub component: ComponentId,
    pub index: u8,
}

/// What a component is, without saying where it sits.
///
/// Pin 0 is the first terminal the element's docs name: for a source that is the
/// positive one, and `v(pin 0) - v(pin 1) = value`.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Resistor,
    Capacitor,
    Inductor,
    VoltageSource,
    CurrentSource,
    Ground,
}

impl Kind {
    pub fn pins(&self) -> u8 {
        match self {
            Kind::Ground => 1,
            _ => 2,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Component {
    pub id: ComponentId,
    pub kind: Kind,
    /// Ohms, farads, henries, volts, or amps, depending on the kind.
    pub value: f64,
    /// The shape a source follows in time. `value` is then the level it swings around,
    // so `None` is a source that holds `value` forever.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub waveform: Option<Waveform>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Wire {
    pub a: Pin,
    pub b: Pin,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Schematic {
    pub components: Vec<Component>,
    pub wires: Vec<Wire>,
}

/// The netlist plus the pin-to-net map the editor needs to colour nets, place
/// probes and read a value back by component.
#[derive(Debug, Clone)]
pub struct Built {
    pub netlist: Netlist,
    pub pin_to_net: HashMap<Pin, usize>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BuildError {
    DuplicateId(ComponentId),
    UnknownComponent(ComponentId),
    PinOutOfRange(Pin),
    UnconnectedPin(Pin),
    NoGround,
    /// A shape on a component that has no value to shape.
    /// Dropping silently would make the drawing and the run disagree about the same part.
    WaveformOnPassive(ComponentId),
    Solve(SolveError),
}

impl std::fmt::Display for BuildError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            BuildError::DuplicateId(id) => write!(f, "component id {id} appears twice"),
            BuildError::UnknownComponent(id) => write!(f, "no component with id {id}"),
            BuildError::PinOutOfRange(pin) => write!(f, "component {} has no pin {}", pin.component, pin.index),
            BuildError::UnconnectedPin(pin) => write!(f, "pin {} of {} is not wired to anything", pin.index, pin.component),
            BuildError::NoGround => write!(f, "the schematic has no ground symbol"),
            BuildError::WaveformOnPassive(id) => write!(f, "component {id} carries a waveform but is not a source"),
            BuildError::Solve(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for BuildError {}

struct Sets {
    parent: Vec<usize>,
}

impl Sets {
    fn new(size: usize) -> Self {
        Self {
            parent: (0..size).collect(),
        }
    }

    fn find(&mut self, mut pin: usize) -> usize {
        while self.parent[pin] != pin {
            self.parent[pin] = self.parent[self.parent[pin]];
            pin = self.parent[pin];
        }
        pin
    }

    fn union(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.parent[b] = a;
        }
    }
}

/// Resolves wires into nets and produces the netlist the solver consumes.
///
/// Nets are renumbered densely from `0` and every ground symbol's net becomes
/// `0`. Numbering follows component order, so the same schematic always yields
/// the same indices.
pub fn build(schematic: &Schematic) -> Result<Built, BuildError> {
    let mut position: HashMap<&str, usize> = HashMap::with_capacity(schematic.components.len());
    let mut offsets = Vec::with_capacity(schematic.components.len());
    let mut pins = 0usize;

    for (at, component) in schematic.components.iter().enumerate() {
        if position.insert(component.id.as_str(), at).is_some() {
            return Err(BuildError::DuplicateId(component.id.clone()));
        }
        offsets.push(pins);
        pins += component.kind.pins() as usize;
    }

    let mut sets = Sets::new(pins);
    let mut touched = vec![false; pins];

    for wire in &schematic.wires {
        let a = slot(schematic, &position, &offsets, &wire.a)?;
        let b = slot(schematic, &position, &offsets, &wire.b)?;
        sets.union(a, b);
        touched[a] = true;
        touched[b] = true;
    }

    for (at, component) in schematic.components.iter().enumerate() {
        if component.kind == Kind::Ground {
            continue;
        }
        for pin in 0..component.kind.pins() {
            if !touched[offsets[at] + pin as usize] {
                return Err(BuildError::UnconnectedPin(Pin {
                    component: component.id.clone(),
                    index: pin,
                }));
            }
        }
    }

    let grounds: Vec<usize> = schematic
        .components
        .iter()
        .enumerate()
        .filter(|(_, c)| c.kind == Kind::Ground)
        .map(|(at, _)| offsets[at])
        .collect();

    let ground_root = match grounds.split_first() {
        Some((first, rest)) => {
            for other in rest {
                sets.union(*first, *other);
            }
            sets.find(*first)
        }
        None => return Err(BuildError::NoGround),
    };

    let mut number: HashMap<usize, usize> = HashMap::new();
    let mut next = 1usize;
    for pin in 0..pins {
        let root = sets.find(pin);
        if root == ground_root {
            continue;
        }
        number.entry(root).or_insert_with(|| {
            let assigned = next;
            next += 1;
            assigned
        });
    }

    let net_of = |sets: &mut Sets, slot: usize| -> usize {
        let root = sets.find(slot);
        if root == ground_root {
            0
        } else {
            number[&root]
        }
    };

    let mut pin_to_net = HashMap::with_capacity(pins);
    for (at, component) in schematic.components.iter().enumerate() {
        for pin in 0..component.kind.pins() {
            pin_to_net.insert(
                Pin {
                    component: component.id.clone(),
                    index: pin,
                },
                net_of(&mut sets, offsets[at] + pin as usize),
            );
        }
    }

    let mut elements = Vec::new();
    for (at, component) in schematic.components.iter().enumerate() {
        if component.kind == Kind::Ground {
            continue;
        }
        let a = net_of(&mut sets, offsets[at]);
        let b = net_of(&mut sets, offsets[at] + 1);
        let value = component.value;
        // A shape with no source to shape is a drawing and a run disagreeing about the same part,
        // so it is refused rather than dropped.
        let source = matches!(component.kind, Kind::VoltageSource | Kind::CurrentSource);
        if component.waveform.is_some() && !source {
            return Err(BuildError::WaveformOnPassive(component.id.clone()));
        }
        let waveform = component.waveform.map(Box::new);
        elements.push(match component.kind {
            Kind::Resistor => Element::Resistor { a, b, r: value },
            Kind::Capacitor => Element::Capacitor { a, b, c: value },
            Kind::Inductor => Element::Inductor { a, b, l: value },
            Kind::VoltageSource => Element::VoltageSource { a, b, v: value, waveform },
            Kind::CurrentSource => Element::CurrentSource { a, b, i: value, waveform },
            Kind::Ground => continue,
        });
    }

    let netlist = Netlist {
        num_nodes: next,
        elements,
    };
    netlist.validate().map_err(BuildError::Solve)?;

    Ok(Built {
        netlist,
        pin_to_net,
    })
}

fn slot(
    schematic: &Schematic,
    position: &HashMap<&str, usize>,
    offsets: &[usize],
    pin: &Pin,
) -> Result<usize, BuildError> {
    let at = position
        .get(pin.component.as_str())
        .ok_or_else(|| BuildError::UnknownComponent(pin.component.clone()))?;
    let offset = offsets[*at];
    if pin.index >= schematic.components[*at].kind.pins() {
        return Err(BuildError::PinOutOfRange(pin.clone()));
    }
    Ok(offset + pin.index as usize)
}

#[cfg(test)]
mod tests;
