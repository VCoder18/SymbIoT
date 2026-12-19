//! The core composite: event-split stepping, local logic settle and watched
//! crossings in one control flow.
//!
//! One owner holds the analog run, the attached pins, the sorted scheduled-edge
//! queue, the logic rules and the armed crossing watches. Every analog step is
//! cut at the next scheduled pin edge, `Simulation::run_until` locates any armed
//! watched crossing, comparators sample once per solved frame, due edges apply
//! at their exact instant, and logic settles at frame 0 and thereafter only when
//! a comparator latch or a pin drive actually changed.

use symbiot_core::Netlist;

use crate::cosim::{CoSim, CoSimError, Stop};
use crate::event::{Event, EventHit};
use crate::integrator::Integrator;
use crate::logic::{settle_validated, validate_rules, LogicRule};
use crate::newton::NewtonOptions;
use crate::pin::{PinDrive, PinDriver};
use crate::run::{Frame, VecRecorder};
use crate::session::Simulation;
use crate::time::Time;

/// One scheduled digital edge, resolved to a pin index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PinEdge {
    pub pin: usize,
    pub at: Time,
    pub drive: PinDrive,
}

/// One scheduled edge the run reached, stamped at its instant.
///
/// Every due edge is recorded, even when the pin already held that drive, so a
/// caller can count delivered edges against what it scheduled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PinChangeRecord {
    pub t: Time,
    pub pin: usize,
    pub drive: PinDrive,
}

/// One comparator sample taken after a solved frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PinRead {
    pub t: Time,
    pub high: Vec<bool>,
}

/// One root-found watched crossing, in the order the run stopped at it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WatchHit {
    pub event: usize,
    pub t: Time,
}

/// The digital side of a composite run.
pub struct CompositeSetup {
    pub pins: Vec<PinDriver>,
    pub rules: Vec<LogicRule>,
    pub edges: Vec<PinEdge>,
    pub watches: Vec<Event>,
    pub dt_max: Time,
}

/// The composite runner.
pub struct Composite<'a> {
    sim: Simulation<'a>,
    pins: Vec<PinDriver>,
    rules: Vec<LogicRule>,
    edges: Vec<PinEdge>,
    next_edge: usize,
    watches: Vec<Event>,
    dt_max: Time,
    frames: Vec<Frame>,
    reads: Vec<PinRead>,
    pin_changes: Vec<PinChangeRecord>,
    watch_hits: Vec<WatchHit>,
    steps: usize,
}

impl<'a> Composite<'a> {
    /// Opens a composite run over `netlist`, whose pins are already attached.
    ///
    /// Edges are ordered deterministically by `(at, pin)`, keeping input order
    /// between edges that tie on both. Rules and watches are validated before
    /// any frame is solved.
    pub fn new(
        netlist: &Netlist,
        setup: CompositeSetup,
        method: &'a dyn Integrator,
        options: NewtonOptions,
    ) -> Result<Self, CoSimError> {
        validate(netlist, &setup)?;
        let CompositeSetup {
            pins,
            rules,
            mut edges,
            watches,
            dt_max,
        } = setup;
        edges.sort_by_key(|edge| (edge.at, edge.pin));
        let sim = Simulation::new(netlist, dt_max, method, options)?;
        Ok(Composite {
            sim,
            pins,
            rules,
            edges,
            next_edge: 0,
            watches,
            dt_max,
            frames: Vec::new(),
            reads: Vec::new(),
            pin_changes: Vec::new(),
            watch_hits: Vec::new(),
            steps: 0,
        })
    }

    pub fn time(&self) -> Time {
        self.sim.time()
    }

    pub fn frames(&self) -> &[Frame] {
        &self.frames
    }

    pub fn reads(&self) -> &[PinRead] {
        &self.reads
    }

    pub fn pin_changes(&self) -> &[PinChangeRecord] {
        &self.pin_changes
    }

    pub fn watch_hits(&self) -> &[WatchHit] {
        &self.watch_hits
    }

    /// Solved analog segments taken, excluding frame 0.
    pub fn steps(&self) -> usize {
        self.steps
    }

    /// Schedules one more pin edge while the run is open.
    ///
    /// Future edges join the queue ordered by `(at, pin)`, after any edge
    /// already queued at the same instant and pin. An edge at the current
    /// clock applies immediately once the run has started; before frame 0 it
    /// waits for `start` like a setup edge.
    pub fn schedule_edge(&mut self, edge: PinEdge) -> Result<(), CoSimError> {
        if edge.pin >= self.pins.len() {
            return Err(CoSimError::UnknownScheduledPin {
                pin: edge.pin,
                pins: self.pins.len(),
            });
        }
        let clock = self.sim.time();
        if edge.at < clock {
            return Err(CoSimError::PastEdge {
                at: edge.at,
                clock,
            });
        }
        let mut index = self.next_edge;
        while index < self.edges.len()
            && (self.edges[index].at, self.edges[index].pin) <= (edge.at, edge.pin)
        {
            index += 1;
        }
        self.edges.insert(index, edge);
        if edge.at == clock && !self.frames.is_empty() {
            let changed = self.apply_due_edges()?;
            if changed && !self.rules.is_empty() {
                settle_validated(&self.rules, &mut self.pins, &mut self.sim)?;
            }
        }
        Ok(())
    }

    /// Runs until `deadline`, processing every threshold stop on the way.
    pub fn run_to(&mut self, deadline: Time) -> Result<(), CoSimError> {
        loop {
            if self.advance_to(deadline)? == Stop::Reached {
                return Ok(());
            }
        }
    }

    /// Records frame 0, applies edges due at zero and settles once.
    fn start(&mut self) -> Result<(), CoSimError> {
        let mut sink = VecRecorder::default();
        self.sim.advance_to(Time::ZERO, &mut sink)?;
        self.record_frames(sink.frames);
        self.apply_due_edges()?;
        if !self.rules.is_empty() {
            settle_validated(&self.rules, &mut self.pins, &mut self.sim)?;
        }
        Ok(())
    }

    /// The next step target: a step at most `dt_max`, never past `deadline`
    /// and never across a scheduled edge.
    fn next_target(&self, deadline: Time) -> Time {
        let clock = self.sim.time();
        let mut target = (clock + self.dt_max).min(deadline);
        if let Some(edge) = self.edges.get(self.next_edge) {
            if edge.at > clock && edge.at < target {
                target = edge.at;
            }
        }
        target
    }

    /// Applies every scheduled edge due at or before the clock and reports
    /// whether any pin drive actually changed.
    fn apply_due_edges(&mut self) -> Result<bool, CoSimError> {
        let mut changed = false;
        while let Some(edge) = self.edges.get(self.next_edge).copied() {
            let t = self.sim.time();
            if edge.at > t {
                break;
            }
            if self.pins[edge.pin].drive() != edge.drive {
                self.pins[edge.pin].set_drive(&mut self.sim, edge.drive)?;
                changed = true;
            }
            self.pin_changes.push(PinChangeRecord {
                t,
                pin: edge.pin,
                drive: edge.drive,
            });
            self.next_edge += 1;
        }
        Ok(changed)
    }

    /// Samples every pin on each fresh frame, keeps the frames and reads, and
    /// reports whether any comparator latch changed.
    fn record_frames(&mut self, fresh: Vec<Frame>) -> bool {
        let mut latch_changed = false;
        for frame in fresh {
            let mut high = Vec::with_capacity(self.pins.len());
            for pin in &mut self.pins {
                let before = pin.read();
                let node = pin.node();
                let after = pin.sample(frame.x[node]);
                latch_changed |= after != before;
                high.push(after);
            }
            self.reads.push(PinRead { t: frame.t, high });
            self.frames.push(frame);
        }
        latch_changed
    }

    /// Takes one solved segment toward `deadline`, returning a threshold stop
    /// when one of the armed watches found a crossing.
    fn step(&mut self, deadline: Time) -> Result<Option<Stop>, CoSimError> {
        let target = self.next_target(deadline);
        let mut sink = VecRecorder::default();
        let hit = {
            let before = self.frames.last().expect("start recorded frame 0");
            self.sim.run_until(target, &self.watches, before, &mut sink)?
        };
        let latch_changed = self.record_frames(sink.frames);
        self.steps += 1;
        let edges_changed = self.apply_due_edges()?;
        if !self.rules.is_empty() && (latch_changed || edges_changed) {
            settle_validated(&self.rules, &mut self.pins, &mut self.sim)?;
        }
        let Some(EventHit { event, at }) = hit else {
            return Ok(None);
        };
        self.watch_hits.push(WatchHit { event, t: at });
        Ok(Some(Stop::Threshold {
            t: at,
            node: self.watches[event].node,
        }))
    }
}

/// Refuses an unusable setup before the simulation opens or any frame is solved.
fn validate(netlist: &Netlist, setup: &CompositeSetup) -> Result<(), CoSimError> {
    for (index, edge) in setup.edges.iter().enumerate() {
        if edge.pin >= setup.pins.len() {
            return Err(CoSimError::UnknownPin {
                edge: index,
                pin: edge.pin,
                pins: setup.pins.len(),
            });
        }
    }
    validate_rules(&setup.rules, &setup.pins)?;
    for (index, watch) in setup.watches.iter().enumerate() {
        if watch.node >= netlist.num_nodes {
            return Err(CoSimError::UnknownWatch {
                watch: index,
                node: watch.node,
                nodes: netlist.num_nodes,
            });
        }
        if !watch.level.is_finite() || watch.tolerance == Some(Time::ZERO) {
            return Err(CoSimError::InvalidWatch { watch: index });
        }
    }
    Ok(())
}

impl CoSim for Composite<'_> {
    /// Advances toward `deadline`, stopping early at a watched threshold
    /// crossing. Scheduled edges are owned by the composite and applied in
    /// place at their exact instants; a deadline missed by them is still
    /// reached in this call.
    fn advance_to(&mut self, deadline: Time) -> Result<Stop, CoSimError> {
        let clock = self.sim.time();
        if deadline < clock {
            return Err(CoSimError::DeadlineBehind { deadline, clock });
        }
        if self.frames.is_empty() {
            self.start()?;
        }
        while self.sim.time() < deadline {
            if let Some(stop) = self.step(deadline)? {
                return Ok(stop);
            }
        }
        Ok(Stop::Reached)
    }
}

#[cfg(test)]
mod tests;
