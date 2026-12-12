//! A run the window keeps between paints.
//!
//! A scope cannot re-integrate from zero for every paint: the frames it already dre are gone from the engine,
//! and a run that restarted would show the circuit's past as if it were its future.
//! So the engine's handle is held here,
//! keyed an id the view was handed, and every paint asks it for the steps since the last one.
//!
//! Nothing here computes. The batch size and the buffer are the view's, because that is where they are tested,
//! and because a paint is the view's unit and not the engine's.
//! Here a run is opened, advanced and closed,
//! and each frame is narrowed to the channels taht view asked for before it goes over the wire.

use std::collections::HashMap;
use std::sync::Mutex;

use serde::Serialize;
use symbiot_core::{build, Schematic};
use symbiot_solver::{BackwardEuler, NewtonOptions, Simulation, Time, VecRecorder};

/// One method for every run.
///
/// A row is a pure function of the width, so one shared method cannot make two runs disagree,
/// and a `static` is what lets a handle outlive the command that opened it:
/// the handle borrows its method for as long as it lives.
static METHOD: BackwardEuler = BackwardEuler;

/// Every tun this window has open, and the id to hand the next one.
#[derive(Default)]
pub struct Runs {
    next: u64,
    open: HashMap<u64, Held>,
}

/// One open run, and the width its frames are.
///
/// The width is measured once, at opening, and never changes:
/// the engine refuses an edit that would change it,
/// so a held run cannot be handed a frame the view has no room for.
struct Held {
    sim: Simulation<'static>,
    width: usize,
}

/// What the view needs before the first step: which run it holds, how wide a frame is,
/// the circuit at rest, and where every pin landed.
#[derive(Serialize)]
pub struct Opened {
    pub id: u64,
    pub width: usize,
    pub x0: Vec<f64>,
    pub pin_to_net: HashMap<String, usize>,
}

/// One frame narrowed to the channels this view draws.
///
/// The solution vector is as wide as the circuit; a trace is two or three of those numbers.
/// Projecting here, rather than sending the vector and letting the view index it,
/// is the difference between a batch of a few hundred numbers and a batch of a few hundred thousand.
#[derive(Serialize)]
pub struct Sample {
    pub t_nanos: u64,
    pub v: Vec<f64>,
}

/// The frames one paint asked for, and the width they were read from.
#[derive(Serialize)]
pub struct Batch {
    pub width: usize,
    pub samples: Vec<Sample>,
}

/// The runs, behind the lock Tauri's managed state needs.
#[derive(Default)]
pub struct RunState(Mutex<Runs>);

#[tauri::command]
pub fn run_open(
    state: tauri::State<'_, RunState>,
    schematic: Schematic,
    dt: f64,
) -> Result<Opened, String> {
    if !dt.is_finite() || dt <= 0.0 {
        return Err("the step must be a finite, positive number of seconds".into());
    }

    let built = build(&schematic).map_err(|error| error.to_string())?;
    let mut sim = Simulation::new(
        &built.netlist,
        Time::from_seconds(dt),
        &METHOD,
        NewtonOptions::default()
    )
    .map_err(|error| error.to_string())?;

    // Frame 0 is the circuit at rest. Asking for no steps hands it over once and moves nothing,
    // which is also how a frame's width is neasured without knowing the companion counts branches.
    let mut recorder = VecRecorder::default();
    sim.advance(0, &mut recorder)
        .map_err(|error| error.to_string())?;
    let x0 = recorder
        .frames
        .into_iter()
        .next()
        .map(|frame| frame.x)
        .unwrap_or_default();
    let width = x0.len();

    let mut runs = state
        .0
        .lock()
        .map_err(|_| "the run table is poisoned".to_string())?;
    let id = runs.next;
    runs.next += 1;
    runs.open.insert(id, Held { sim, width });

    Ok(Opened {
        id,
        width,
        x0,
        pin_to_net: built
            .pin_to_net
            .into_iter()
            .map(|(pin, net)| (format!("{}:{}", pin.component, pin.index), net))
            .collect(),
    })
}

#[tauri::command]
pub fn run_advance(
    state: tauri::State<'_, RunState>,
    id: u64,
    steps: usize,
    channels: Vec<usize>,
) -> Result<Batch, String> {
    let mut runs = state
        .0
        .lock()
        .map_err(|_| "the run table is poisoned".to_string())?;
    let held = runs
        .open
        .get_mut(&id)
        .ok_or_else(|| format!("run id {id} is not open"))?;
    // Checked before the step, not after it: a channel that does not exist is a mistake in the view,
    // and the run must not move on because of one.
    if let Some(&channel) = channels.iter().find(|&&channel| channel >= held.width) {
        return Err(format!(
            "channel {channel} is outside a {}-wide frame",
            held.width
        ));
    }

    let mut recorder = VecRecorder::default();
    held.sim
        .advance(steps, &mut recorder)
        .map_err(|error| error.to_string())?;

    Ok(Batch {
        width: held.width,
        samples: recorder
            .frames
            .into_iter()
            .map(|frame| Sample {
                t_nanos: frame.t.as_nanos(),
                v: channels.iter().map(|&channel| frame.x[channel]).collect(),
            })
            .collect(),
    })
}

#[tauri::command]
pub fn run_close(state: tauri::State<'_, RunState>, id: u64) {
    if let Ok(mut runs) = state.0.lock() {
        runs.open.remove(&id);
    }
}