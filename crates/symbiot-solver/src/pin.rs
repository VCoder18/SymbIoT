//! The digital pin's electrical model and input comparator.
//!
//! A pin is a Norton equivalent in two reserved netlist slots: a resistor to
//! ground and a current source injecting `V / R` into the pin net. State changes
//! are ordinary `Simulation::set_element` edits, so the solver never learns what
//! an MCU is.

use symbiot_core::{Element, Netlist, SolveError};

use crate::session::{EditError, Simulation};

/// Midpoint of the 25–40 Ω output driver range.
pub const DEFAULT_RON: f64 = 30.0;
/// A typical ATmega328P internal pull-up.
pub const DEFAULT_R_PULLUP: f64 = 30_000.0;
/// The 5 V ATmega328P supply.
pub const DEFAULT_VCC: f64 = 5.0;
/// Declared high-impedance approximation: 5 pA at 5 V.
pub const HIGH_Z_RESISTANCE: f64 = 1e12;

/// What the digital side is doing on a pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PinDrive {
    Low,
    High,
    Input,
    InputPullUp,
}

/// The electrical parameters of one pin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PinModel {
    pub vcc: f64,
    pub ron: f64,
    pub r_pullup: f64,
}

impl PinModel {
    pub const DEFAULT: PinModel = PinModel {
        vcc: DEFAULT_VCC,
        ron: DEFAULT_RON,
        r_pullup: DEFAULT_R_PULLUP,
    };

    /// Checks every parameter before a pin can reach the matrix.
    fn validate(&self) -> Result<(), PinError> {
        let valid = |value: f64| value.is_finite() && value > 0.0;
        let currents_finite = (self.vcc / self.ron).is_finite()
            && (self.vcc / self.r_pullup).is_finite();
        if valid(self.vcc) && valid(self.ron) && valid(self.r_pullup) && currents_finite {
            Ok(())
        } else {
            Err(PinError::InvalidModel)
        }
    }

    /// Resistance to ground and injected current for one drive state.
    fn electrical(&self, drive: PinDrive) -> (f64, f64) {
        match drive {
            PinDrive::Low => (self.ron, 0.0),
            PinDrive::High => (self.ron, self.vcc / self.ron),
            PinDrive::Input => (HIGH_Z_RESISTANCE, 0.0),
            PinDrive::InputPullUp => (self.r_pullup, self.vcc / self.r_pullup),
        }
    }
}

/// A latching input comparator: high above 0.6 Vcc, low below 0.3 Vcc, hold between.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Comparator {
    high: f64,
    low: f64,
    latched_high: bool,
}

impl Comparator {
    pub fn new(vcc: f64) -> Result<Self, PinError> {
        if !vcc.is_finite() || vcc <= 0.0 {
            return Err(PinError::InvalidModel);
        }
        Ok(Comparator {
            high: 0.6 * vcc,
            low: 0.3 * vcc,
            latched_high: false,
        })
    }

    pub fn high_threshold(&self) -> f64 {
        self.high
    }

    pub fn low_threshold(&self) -> f64 {
        self.low
    }

    pub fn is_high(&self) -> bool {
        self.latched_high
    }

    /// Samples one voltage and returns the latched digital read.
    pub fn sample(&mut self, voltage: f64) -> bool {
        if self.latched_high {
            if voltage < self.low {
                self.latched_high = false;
            }
        } else if voltage > self.high {
            self.latched_high = true;
        }
        self.latched_high
    }
}

/// One attached pin: its netlist slots, current drive and input comparator.
#[derive(Debug, Clone)]
pub struct PinDriver {
    node: usize,
    resistor_slot: usize,
    source_slot: usize,
    model: PinModel,
    drive: PinDrive,
    comparator: Comparator,
}

impl PinDriver {
    /// Appends this pin's resistor and current-source slots to `netlist`.
    ///
    /// The initial drive is stamped before the simulation is built; later
    /// changes go through [`PinDriver::set_drive`].
    pub fn attach(
        netlist: &mut Netlist,
        node: usize,
        model: PinModel,
        initial: PinDrive,
    ) -> Result<Self, PinError> {
        model.validate()?;
        if node == 0 {
            return Err(PinError::GroundNode);
        }
        if node >= netlist.num_nodes {
            return Err(PinError::NodeOutOfRange {
                node,
                nodes: netlist.num_nodes,
            });
        }
        let comparator = Comparator::new(model.vcc)?;
        let (r, i) = model.electrical(initial);
        // Validate on a copy so a refused stamp leaves the caller's netlist untouched.
        let mut candidate = netlist.clone();
        let resistor_slot = candidate.elements.len();
        candidate
            .elements
            .push(Element::Resistor { a: node, b: 0, r });
        let source_slot = candidate.elements.len();
        candidate.elements.push(Element::CurrentSource {
            a: node,
            b: 0,
            i,
            waveform: None,
        });
        candidate.validate().map_err(PinError::Solve)?;
        *netlist = candidate;
        Ok(PinDriver {
            node,
            resistor_slot,
            source_slot,
            model,
            drive: initial,
            comparator,
        })
    }

    pub fn node(&self) -> usize {
        self.node
    }

    pub fn drive(&self) -> PinDrive {
        self.drive
    }

    pub fn read(&self) -> bool {
        self.comparator.is_high()
    }

    /// What a logic rule sees on this pin: a driven level, or the comparator latch.
    pub fn logical_read(&self) -> bool {
        match self.drive {
            PinDrive::High => true,
            PinDrive::Low => false,
            PinDrive::Input | PinDrive::InputPullUp => self.comparator.is_high(),
        }
    }

    /// Samples the pin's voltage into its comparator and returns the latched read.
    pub fn sample(&mut self, voltage: f64) -> bool {
        self.comparator.sample(voltage)
    }

    /// Applies a new digital drive state to the running circuit.
    pub fn set_drive(&mut self, sim: &mut Simulation, drive: PinDrive) -> Result<(), PinError> {
        if drive == self.drive {
            return Ok(());
        }
        let (r, i) = self.model.electrical(drive);
        self.apply_norton(sim, r, i)?;
        self.drive = drive;
        Ok(())
    }

    /// Stamps an arbitrary Norton equivalent on this pin's two slots.
    fn apply_norton(&mut self, sim: &mut Simulation, r: f64, i: f64) -> Result<(), PinError> {
        let node = self.node;
        sim.set_element(
            self.resistor_slot,
            Element::Resistor { a: node, b: 0, r },
        )
        .map_err(PinError::Edit)?;
        sim.set_element(
            self.source_slot,
            Element::CurrentSource {
                a: node,
                b: 0,
                i,
                waveform: None,
            },
        )
        .map_err(PinError::Edit)?;
        Ok(())
    }
}

/// Why the pin model refused an attach or edit.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PinError {
    GroundNode,
    NodeOutOfRange { node: usize, nodes: usize },
    InvalidModel,
    Solve(SolveError),
    Edit(EditError),
}

impl std::fmt::Display for PinError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            PinError::GroundNode => write!(f, "a pin cannot be attached to ground"),
            PinError::NodeOutOfRange { node, nodes } => {
                write!(f, "pin net {node} is outside the circuit's {nodes} nets")
            }
            PinError::InvalidModel => write!(f, "a pin parameter is not positive and finite"),
            PinError::Solve(error) => write!(f, "the circuit cannot be stamped: {error}"),
            PinError::Edit(error) => write!(f, "the pin edit was refused: {error}"),
        }
    }
}

impl std::error::Error for PinError {}

#[cfg(test)]
mod tests;
