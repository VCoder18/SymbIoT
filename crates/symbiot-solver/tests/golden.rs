//! The P2a harness: every case in `tests/golden/`, run by every method, judged against its own analytic reference.
//!
//! A case is data — a netlist, a step, a reference shape, and one tolerance per method
//! - so adding a circuit is adding a file. The reference is always a closed form, never a stored sample:
//! a stored sample cannot say whether the engine or the sample is wrong.

use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

use serde::Deserialize;
use symbiot_core::Netlist;
use symbiot_solver::{simulate, BackwardEuler, Integrator, Plan, Time, Trapezoidal, VecRecorder};

/// The cases the harness knows about. A file that is not named here is not run
/// so a case is either judged or absent - never silently skipped.
const CASES: [&str; 5] = [
    "diode_charge",
    "diode_forward",
    "rc_charge",
    "rl_current",
    "rlc_series",
];

/// Where the value under test is read from.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Probe {
    /// Index into the solution vector: ground at 0, then nets, then branches.
    index: usize,
    /// Applied to the solution entry before comparing: `-1000.0` reads a source's delivered current in mA
    /// (the solution reports amps, with the opposite sign).
    /// Defaults to 1, the raw SI value.
    #[serde(default = "positive")]
    scale: f64,
}

fn positive() -> f64 {
    1.0
}

/// What the circuit should do, in closed form.
#[derive(Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Analytic {
    /// `final_value * (1 - exp(-t / tau))` at the last frame: a step into one pole.
    FirstOrder { final_value: f64, tau_nanos: f64 },
    /// The first overshoot of a second-order step:
    /// `final_value * (a + exp(-pi z / sqrt(1 - z^2)))`
    Overshoot { final_value: f64, damping_ratio: f64 },
    /// The junction of a diode fed from `supply_volts` through `r` ohms:
    /// the root of `(supply - v)/r = is * (exp(v / nVt) - 1)`, found by bisection.
    DiodeNode {
        supply_volts: f64,
        r: f64,
        is: f64,
        n: f64,
    }
}

/// The junction of a diode fed from `supply_volts` through `r` ohms, in closed form:
/// the root of `(supply - v)/r = is * (exp(v / nVt) - 1)`, 
/// bracketed between the supply and ground and bisected.
/// Newton finds the same root by a different method, so a bisection that cannot share its bug is the reference.
fn diode_junction(supply_volts: f64, r: f64, is: f64, n: f64) -> f64 {
    let residual = |v: f64| (supply_volts - v) / r - symbiot_core::diode_current(is, n, v);
    let (mut low, mut high) = (supply_volts.min(0.0), supply_volts.max(0.0));
    for _ in 0..200 {
        let mid = 0.5 * (low + high);
        if residual(mid) > 0.0 {
            low = mid;
        } else {
            high = mid;
        }
    }
    0.5 * (low + high)
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Case {
    name: String,
    note: String,
    netlist: Netlist,
    dt_nanos: f64,
    steps: usize,
    probe: Probe,
    analytic: Analytic,
    /// Relative error allowed per method. A method with no entry is measured and printed but not judged.
    /// - that is how "trapezoidal only" is said.
    tolerance: BTreeMap<String, f64>,
}

impl Case {
    fn load(name: &str) -> Case {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("tests/golden")
            .join(format!("{name}.json"));
        let text = fs::read_to_string(&path).unwrap_or_else(|error| panic!("{}: {error}", path.display()));
        serde_json::from_str(&text).unwrap_or_else(|error| panic!("{}: {error}", path.display()))
    }

    fn run(&self, method: &dyn Integrator) -> Vec<Vec<f64>> {
        let mut recorder = VecRecorder::default();
        simulate(
            &self.netlist,
            Plan {
                // The case files are in nanonseconds that is what `Time` counts;
                // `from_seconds` is the only door in, so the conversion happens once, here,
                // and rounds straight back to the integer
                dt: Time::from_seconds(self.dt_nanos * 1e-9),
                steps: self.steps,
            },
            method,
            &mut recorder,
        )
        .unwrap_or_else(|error| panic!("{}: {error}", self.name));
        let frames: Vec<Vec<f64>> = recorder.frames.into_iter().map(|frame| frame.x).collect();
        assert_eq!(frames.len(), self.steps + 1, "{}: frame count", self.name);
        frames
    }

    fn reference(&self) -> f64 {
        match self.analytic {
            Analytic::FirstOrder {
                final_value,
                tau_nanos,
            } => {
                let t = self.steps as f64 * self.dt_nanos as f64 / tau_nanos as f64;
                final_value * (1.0 - (-t).exp())
            }
            Analytic::Overshoot {
                final_value,
                damping_ratio,
            } => {
                let root = (1.0 - damping_ratio * damping_ratio).sqrt();
                let decay = (-std::f64::consts::PI * damping_ratio / root).exp();
                final_value * (1.0 + decay)
            }
            Analytic::DiodeNode {
                supply_volts,
                r,
                is,
                n,
            } => diode_junction(supply_volts, r, is, n),
        }
    }

    fn measured(&self, frames: &[Vec<f64>]) -> f64 {
        let read = |frame: &[f64]| self.probe.scale * frame[self.probe.index];
        match self.analytic {
            Analytic::FirstOrder { .. } | Analytic::DiodeNode { .. } => read(&frames[self.steps]),
            Analytic::Overshoot { .. } => frames
                .iter()
                .map(|frame| read(frame))
                .fold(f64::NEG_INFINITY, f64::max),
        }
    }
}

/// Both methods, with the names the case files use.
fn methods() -> [(&'static str, &'static dyn Integrator); 2] {
    [
        ("backward_euler", &BackwardEuler),
        ("trapezoidal", &Trapezoidal)
    ]
}

/// Measured value, reference value, and the relative error between them.
fn judge(case: &Case, method: &dyn Integrator) -> (f64, f64, f64) {
    let frames = case.run(method);
    let measured = case.measured(&frames);
    let reference = case.reference();
    (
        measured,
        reference,
        (measured - reference).abs() / reference.abs(),
    )
}

// The tests live in the case folder, not beside this file: any `.rs` directly in
// `tests/` becomes a target of its own, so a sibling `tests.rs` would be compiled
// twice and its `use crate::{…}` would not resolve in the second copy.
#[path = "golden/tests.rs"]
mod tests;