use std::collections::HashMap;

use serde::Serialize;
use symbiot_core::{build, solve_dc, Netlist, Schematic};
use symbiot_solver::{solve_transient, Frame};
mod runs;

use runs::{run_advance, run_close, run_open, RunState};

/// What the canvas needs to colour nets and to read a voltage at a pin.
#[derive(Serialize)]
struct Solved {
    voltages: Vec<f64>,
    pin_to_net: HashMap<String, usize>,
}

/// A frame as the wire carries it: nanoseconds, not `Time`,
/// because the clock type is the engine's and the canvas only formats it.
#[derive(Serialize)]
struct WireFrame {
    t_nanos: u64,
    x: Vec<f64>,
    currents: Vec<f64>,
}

impl From<Frame> for WireFrame {
    fn from(frame: Frame) -> Self {
        WireFrame {
            t_nanos: frame.t.as_nanos(),
            x: frame.x,
            currents: frame.currents,
        }
    }
}

#[tauri::command]
fn solve_schematic(schematic: Schematic) -> Result<Solved, String> {
    let built = build(&schematic).map_err(|error| error.to_string())?;
    let voltages = solve_dc(&built.netlist.at(0.0)).map_err(|error| error.to_string())?;
    let pin_to_net = built
        .pin_to_net
        .into_iter()
        .map(|(pin, net)| (format!("{}:{}", pin.component, pin.index), net))
        .collect();
    Ok(Solved { voltages, pin_to_net })
}

#[tauri::command]
fn run_transient(netlist: Netlist, dt: f64, steps: usize) -> Result<Vec<WireFrame>, String> {
    let frames = solve_transient(&netlist, dt, steps).map_err(|e| e.to_string())?;
    Ok(frames.into_iter().map(WireFrame::from).collect())
}

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    tauri::Builder::default()
        .plugin(tauri_plugin_opener::init())
        .manage(RunState::default())
        .invoke_handler(tauri::generate_handler![
            solve_schematic,
            run_transient,
            run_open,
            run_advance,
            run_close
        ])
        .run(tauri::generate_context!())
        .expect("error running Tauri application");
}