//! Transient simulation: the circuit, integrated forward in time.
//!
//! `symbiot-core` answers "what is the operating point now"; this crate answers
//! "what happens next". Matrix work and element physics stay in core. The time
//! loop, the integration coefficients and the element history live here.

mod companion;
mod integrator;
mod newton;
mod probe;
mod state;
mod time;
mod run;

use symbiot_core::{Netlist, SolveError};

pub use integrator::{BackwardEuler, Coefficients, Integrator, Trapezoidal};
pub use newton::{solve_nonlinear, NewtonOptions};
pub use probe::{capture, Probe, Trace};
pub use run::{Frame, Plan, Recorder, VecRecorder};
pub use time::Time;

/// Integrates `netlist` for `plan.steps` steps, handing each solved instant to
/// `recorder`, with the default Newton budget.
///
/// Frame 0 is the initial condition, before any solve: every net at 0 V and an
/// uncharged set of reactive elements. Each later frame is the solution one
/// `plan.dt` after the one before it.
///
/// A step is a pure transition — `history_after` takes the old state and returns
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
pub fn simulate_with(
    netlist: &Netlist,
    plan: Plan,
    method: &dyn Integrator,
    options: NewtonOptions,
    recorder: &mut dyn Recorder,
) -> Result<(), SolveError> {
    netlist.validate()?;

    let dt = plan.dt.as_seconds();
    if !dt.is_finite() || dt <= 0.0 {
        return Err(SolveError::InvalidTimestep);
    }
    let coefficients = method.coefficients(dt);

    let mut t = Time::ZERO;
    let mut history = state::cold(netlist.elements.len());

    // One slot per element, as the history vector is. Only a diode's slot is read,
    // and it starts at zero, so frame 0 really is the circuit at rest.
    let mut junction = vec![0.0_f64; netlist.elements.len()];

    // The circuit as it stands at the step being solved.
    // Built once and refilled, because a fresh netlist per step would be a fresh allocation per step.
    let mut instant = netlist.clone();

    // The first frame has to be as wide as the solved ones,
    // and a reactive element that became a conductance lost its branch row, so the width
    // comes from the companion netlist, not from the original.
    let cold_step = companion::step_netlist(netlist, &history, coefficients, &junction);
    recorder.record(Frame {
        t,
        x: vec![0.0; netlist.num_nodes + cold_step.num_branches()],
        currents: vec![0.0; netlist.elements.len()],
    });

    for _ in 0..plan.steps {
        // The step lands on its end instant,
        // so that is the instant the osurces are read at: one evaluation per step, stamped as a constant.
        // An edge that falls inside a step therefore applies to the whole step,
        // which is at most one `dt` early, the price of a uniform step, piad until a breakpoint can move the clock.
        t = t + plan.dt;
        netlist.at_into(t.as_seconds(), &mut instant);

        let x = newton::solve_with(&instant, &mut junction, options, |guess| {
            companion::step_netlist(&instant, &history, coefficients, guess)
        })?;
        // Read the currents before the history moves:
        // they belong to the step that was jsut solved, not the state that it leaves behind.
        let currents = companion::currents_at(&instant, &x, &history, coefficients);
        history = companion::history_after(&instant, &history, &x, coefficients);
        recorder.record(Frame { t, x, currents });
    }

    Ok(())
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