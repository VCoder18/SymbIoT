//! The owner that couples one AVR core to one composite analog run.

use std::collections::HashMap;
use std::fmt;

use symbiot_avr::{Cpu, Pin, PinEvent, PinState, Port};
use symbiot_core::Netlist;
use symbiot_solver::{
    CoSim, CoSimError, Composite, CompositeSetup, Event, Integrator, LogicRule, NewtonOptions,
    PinDrive, PinDriver, PinEdge, Stop, Time,
};

use crate::clock::{cycles_to_reach, time_of};

/// One AVR pin paired with its attached analog driver.
///
/// Binding order defines composite pin indices: the first binding is pin 0.
pub struct PinBinding {
    pub pin: Pin,
    pub driver: PinDriver,
}

/// Everything needed to open a coupled board run.
///
/// `window` bounds how far the core runs ahead of the analog clock before its
/// events are solved; a shorter window tightens comparator feedback at the cost
/// of more coupling passes. `edges` and `pins` address the bindings by their
/// array index.
pub struct BoardSetup {
    pub cpu: Cpu,
    pub bindings: Vec<PinBinding>,
    pub rules: Vec<LogicRule>,
    pub edges: Vec<PinEdge>,
    pub watches: Vec<Event>,
    pub dt_max: Time,
    pub window: Time,
}

/// Why a board refused to open.
#[derive(Debug, Clone, PartialEq)]
pub enum BoardError {
    CoSim(CoSimError),
    DuplicatePin(Pin),
    ZeroWindow,
}

impl fmt::Display for BoardError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            BoardError::CoSim(error) => write!(f, "the coupled board refused the run: {error}"),
            BoardError::DuplicatePin(pin) => write!(f, "pin {pin:?} is bound more than once"),
            BoardError::ZeroWindow => write!(f, "the board window must be greater than zero"),
        }
    }
}

impl std::error::Error for BoardError {}

impl From<CoSimError> for BoardError {
    fn from(error: CoSimError) -> Self {
        BoardError::CoSim(error)
    }
}

/// One AVR core and one composite run sharing a clock.
pub struct Board<'a> {
    cpu: Cpu,
    composite: Composite<'a>,
    bound: Vec<Pin>,
    nodes: Vec<usize>,
    lookup: HashMap<Pin, usize>,
    window: Time,
}

impl<'a> Board<'a> {
    /// Opens a board over `netlist`, whose bound pins are already attached.
    ///
    /// Bound pins whose driver starts in a different state from the core's
    /// reset state get a zero-time sync edge before any caller edge, so the
    /// analog side starts in the same drive state the core reports.
    pub fn new(
        netlist: &Netlist,
        setup: BoardSetup,
        method: &'a dyn Integrator,
        options: NewtonOptions,
    ) -> Result<Self, BoardError> {
        let BoardSetup {
            cpu,
            bindings,
            rules,
            edges,
            watches,
            dt_max,
            window,
        } = setup;
        if window == Time::ZERO {
            return Err(BoardError::ZeroWindow);
        }
        let mut pins = Vec::with_capacity(bindings.len());
        let mut bound = Vec::with_capacity(bindings.len());
        let mut nodes = Vec::with_capacity(bindings.len());
        let mut lookup = HashMap::with_capacity(bindings.len());
        let mut initial = Vec::new();
        for (index, binding) in bindings.into_iter().enumerate() {
            let PinBinding { pin, driver } = binding;
            if lookup.insert(pin, index).is_some() {
                return Err(BoardError::DuplicatePin(pin));
            }
            let drive = drive_of(cpu.pin_state(pin));
            if driver.drive() != drive {
                initial.push(PinEdge {
                    pin: index,
                    at: Time::ZERO,
                    drive,
                });
            }
            nodes.push(driver.node());
            pins.push(driver);
            bound.push(pin);
        }
        let mut scheduled = initial;
        scheduled.extend(edges);
        let composite = Composite::new(
            netlist,
            CompositeSetup {
                pins,
                rules,
                edges: scheduled,
                watches,
                dt_max,
            },
            method,
            options,
        )?;
        Ok(Board {
            cpu,
            composite,
            bound,
            nodes,
            lookup,
            window,
        })
    }

    /// The analog clock: the instant both sides last shared.
    pub fn time(&self) -> Time {
        self.composite.time()
    }

    /// Cycles the AVR core has executed in total.
    pub fn cycles(&self) -> u64 {
        self.cpu.cycles
    }

    pub fn cpu(&self) -> &Cpu {
        &self.cpu
    }

    pub fn composite(&self) -> &Composite<'a> {
        &self.composite
    }

    /// Advances to `deadline`, stepping through watched crossings on the way.
    pub fn run_to(&mut self, deadline: Time) -> Result<(), CoSimError> {
        loop {
            if self.advance_to(deadline)? == Stop::Reached {
                return Ok(());
            }
        }
    }

    /// Schedules every bound pin event the core produced at its exact instant.
    fn schedule_events(&mut self, events: Vec<PinEvent>) -> Result<(), CoSimError> {
        for event in events {
            let index = self.lookup.get(&event.pin).copied();
            if let Some(pin) = index {
                self.composite.schedule_edge(PinEdge {
                    pin,
                    at: time_of(event.at),
                    drive: drive_of(event.state),
                })?;
            }
        }
        Ok(())
    }

    /// Feeds the latest comparator sample and analog frame into the core.
    ///
    /// Only the newest frame matters: the core does not run again until after
    /// this call, so every earlier sample would be overwritten before it could
    /// influence a fetch. Bound Port C pins PC0..PC5 carry ADC channels 0..5,
    /// so their solved node voltages become the converter's inputs.
    fn feed_reads(&mut self) {
        if let Some(read) = self.composite.reads().last() {
            let high = read.high.clone();
            for (index, pin) in self.bound.iter().enumerate() {
                self.cpu.set_pin(*pin, high[index]);
            }
        }
        let Some(frame) = self.composite.frames().last() else {
            return;
        };
        for (index, pin) in self.bound.iter().enumerate() {
            if pin.port == Port::C && pin.bit < 6 {
                self.cpu
                    .set_analog_voltage(pin.bit, frame.x[self.nodes[index]]);
            }
        }
    }
}

impl CoSim for Board<'_> {
    /// Advances the core and analog run toward `deadline`.
    ///
    /// In each window the core runs up to `window` cycles ahead, its pin
    /// events are scheduled on the composite at exact nanoseconds, and the
    /// composite solves to the end of that window (or stops at a watched
    /// threshold). Comparator samples from the newest frame are fed back into
    /// `PINx` before the next window. A sleeping core with no wake source is
    /// idle: its cycle count stops while the analog run still advances to the
    /// deadline.
    fn advance_to(&mut self, deadline: Time) -> Result<Stop, CoSimError> {
        let now = self.composite.time();
        if deadline < now {
            return Err(CoSimError::DeadlineBehind {
                deadline,
                clock: now,
            });
        }
        // The first call records frame 0, applies zero-time edges and settles.
        self.composite.advance_to(now)?;
        self.feed_reads();
        loop {
            let now = self.composite.time();
            if now >= deadline {
                return Ok(Stop::Reached);
            }
            if self.cpu.is_idle() {
                let stop = self.composite.advance_to(deadline)?;
                self.feed_reads();
                return Ok(stop);
            }
            let window_end = now.as_nanos().saturating_add(self.window.as_nanos());
            let target = Time::from_nanos(window_end).min(deadline);
            let mut analog_target = target;
            if cycles_to_reach(target) > self.cpu.cycles {
                let budget = cycles_to_reach(target) - self.cpu.cycles;
                let run = self.cpu.run_cycles(budget);
                self.schedule_events(run.events)?;
                let cpu_time = time_of(self.cpu.cycles);
                analog_target = cpu_time.max(target).min(deadline);
            }
            let stop = self.composite.advance_to(analog_target)?;
            self.feed_reads();
            if let Stop::Threshold { t, node } = stop {
                return Ok(Stop::Threshold { t, node });
            }
        }
    }
}

fn drive_of(state: PinState) -> PinDrive {
    match state {
        PinState::Low => PinDrive::Low,
        PinState::High => PinDrive::High,
        PinState::Input => PinDrive::Input,
        PinState::InputPullUp => PinDrive::InputPullUp,
    }
}
