//! Transient simulation: the circuit, integrated forward in time.
//!
//! `symbiot-core` answers "what is the operating point now"; this crate answers
//! "what happens next". Matrix work and element physics stay in core. The time
//! loop, the integration coefficients and the element history live here.

mod companion;
mod composite;
mod cosim;
mod event;
mod integrator;
mod logic;
mod newton;
mod pin;
mod probe;
mod run;
mod session;
mod state;
mod time;

use symbiot_core::{Netlist, SolveError};

pub use composite::{Composite, CompositeSetup, PinChangeRecord, PinEdge, PinRead, WatchHit};
pub use cosim::{CoSim, CoSimError, Stop};
pub use event::{Edge, Event, EventHit, RunError};
pub use integrator::{BackwardEuler, Integrator, Trapezoidal};
pub use logic::{settle, LogicRule, SettleError, SETTLE_PASS_CAP};
pub use symbiot_core::Coefficients;
pub use newton::{solve_nonlinear, NewtonOptions};
pub use pin::{
    Comparator, PinDrive, PinDriver, PinError, PinModel, DEFAULT_RON, DEFAULT_R_PULLUP,
    DEFAULT_VCC, HIGH_Z_RESISTANCE,
};
pub use probe::{capture, Probe, Trace};
pub use run::{Frame, Plan, Recorder, VecRecorder};
pub use session::{EditError, Simulation};
pub use time::Time;

/// Integrates `netlist` for `plan.steps` steps, handing each solved instant to
/// `recorder`, with the default Newton budget.
///
/// Frame 0 is the initial condition, before any solve: every net at 0 V and an
/// uncharged set of reactive elements. Each later frame is the solution one
/// `plan.dt` after the one before it.
///
/// A step is a pure transition — `history` takes the old state and returns
/// a new one — so a step-size policy that rejects a step can retry from the state
/// it started with. Nothing in the loop mutates history in place.
pub fn simulate(
    netlist: &Netlist,
    plan: Plan,
    method: &dyn Integrator,
    recorder: &mut dyn Recorder,
) -> Result<(), SolveError> {
    simulate_with(netlist, plan, method, NewtonOptions::default(), recorder)
}

/// [`simulate`], with the iteration budget and tolerances the caller chose.
///
/// The settling rule matters as much as the step: a frame is recorded only after the step's last iteration settled,
/// so an exhausted budget leaves the recorder with the frames it already had and nothing half-converged.
///
/// One call, one run: [`Simulation`] built, advanced and dropped.
/// It is a wrapper so that a caller with no interest in teh state between batches keeps one line,
/// and so that the frames a run produces do not depend on which of the two entry points asked for them.
pub fn simulate_with(
    netlist: &Netlist,
    plan: Plan,
    method: &dyn Integrator,
    options: NewtonOptions,
    recorder: &mut dyn Recorder,
) -> Result<(), SolveError> {
    Simulation::new(netlist, plan.dt, method, options)?.advance(plan.steps, recorder)
}

/// Backward Euler at a fixed step, returning the frames themselves: the plain
/// `(netlist, dt, steps)` entry point the Tauri command speaks.
///
/// New code should call [`simulate`] with a [`Plan`]; this exists so the IPC
/// keeps one signature while [`Frame`] grows.
pub fn solve_transient(
    netlist: &Netlist,
    dt: f64,
    steps: usize,
) -> Result<Vec<Frame>, SolveError> {
    if !dt.is_finite() || dt <= 0.0 {
        return Err(SolveError::InvalidTimestep);
    }

    let mut recorder = VecRecorder::default();
    simulate(
        netlist,
        Plan {
            dt: Time::from_seconds(dt),
            steps,
        },
        &BackwardEuler,
        &mut recorder,
    )?;
    Ok(recorder.frames)
}

#[cfg(test)]
mod tests;