use super::*;

use crate::integrator::BackwardEuler;
use crate::run::{Plan, VecRecorder};
use symbiot_core::{Element, Waveform};

/// A diode across a charged capacitor, driven by a square wave: a stored state,
/// a junction guess and a source that moves with the clock — the three things a
/// step carries, on one circuit.
fn circuit() -> Netlist {
    Netlist {
        num_nodes: 4,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 2.5,
                waveform: Some(Box::new(Waveform::Square {
                    amplitude: 2.5,
                    frequency: 1e5,
                    duty: 0.5,
                })),
            },
            Element::Resistor { a: 1, b: 2, r: 1e3 },
            Element::Capacitor { a: 2, b: 0, c: 1e-6 },
            Element::Resistor { a: 2, b: 3, r: 100.0 },
            Element::Diode { a: 3, b: 0, is: 1e-14, n: 1.0 },
        ],
    }
}

/// One microsecond: ten steps to a period of the square above.
fn step() -> Time {
    Time::from_seconds(1e-6)
}

/// The frames reduced to their bits, so "the same" means bit-identical and not
/// merely close enough for a float.
fn bits(frames: &[Frame]) -> Vec<(u64, Vec<u64>, Vec<u64>)> {
    frames
        .iter()
        .map(|frame| {
            (
                frame.t.as_nanos(),
                frame.x.iter().map(|value| value.to_bits()).collect(),
                frame.currents.iter().map(|value| value.to_bits()).collect(),
            )
        })
        .collect()
}

/// One run, advanced in the batch sizes given, from a fresh netlist each time.
fn run_in_batches(batches: &[usize]) -> Vec<Frame> {
    let netlist = circuit();
    let mut sim = Simulation::new(&netlist, step(), &BackwardEuler, NewtonOptions::default())
        .expect("the fixture circuit is valid");
    let mut sink = VecRecorder::default();
    for &steps in batches {
        sim.advance(steps, &mut sink).expect("every step settles");
    }
    sink.frames
}

#[test]
fn one_big_advance_matches_the_same_steps_in_batches() {
    let total = 60;
    let pattern = [1, 2, 3, 4, 10, 40];
    assert_eq!(pattern.iter().sum::<usize>(), total);

    let whole = run_in_batches(&[total]);
    let one_at_a_time = run_in_batches(&[1; 60]);
    let mixed = run_in_batches(&pattern);

    assert_eq!(whole.len(), total + 1, "the initial condition plus one frame per step");
    assert_eq!(bits(&whole), bits(&one_at_a_time));
    assert_eq!(bits(&whole), bits(&mixed));
}

#[test]
fn the_first_advance_records_the_initial_condition_once() {
    let netlist = circuit();
    let mut sim =
        Simulation::new(&netlist, step(), &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut sink = VecRecorder::default();

    sim.advance(0, &mut sink).unwrap();
    assert_eq!(sink.frames.len(), 1, "a run holds its first frame before its first step");
    assert_eq!(sink.frames[0].t, Time::ZERO);
    assert!(sink.frames[0].x.iter().all(|value| *value == 0.0));
    assert!(sink.frames[0].currents.iter().all(|value| *value == 0.0));
    assert_eq!(sim.time(), Time::ZERO);

    sim.advance(3, &mut sink).unwrap();
    let stamps: Vec<u64> = sink.frames.iter().map(|frame| frame.t.as_nanos()).collect();
    assert_eq!(stamps, vec![0, 1_000, 2_000, 3_000]);
    assert_eq!(sim.time(), Time::from_seconds(3e-6));
}

#[test]
fn two_runs_over_one_netlist_keep_their_own_state() {
    let netlist = circuit();
    let mut first =
        Simulation::new(&netlist, step(), &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut second =
        Simulation::new(&netlist, step(), &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut a = VecRecorder::default();
    let mut b = VecRecorder::default();

    // Interleaved and at different clocks: neither run may see the other's progress,
    // and neither may reach back into the netlist they were both built on.
    for _ in 0..5 {
        first.advance(2, &mut a).unwrap();
        second.advance(1, &mut b).unwrap();
    }

    assert_eq!(bits(&a.frames), bits(&run_in_batches(&[10])));
    assert_eq!(bits(&b.frames), bits(&run_in_batches(&[5])));
}

#[test]
fn simulate_is_the_handle_asked_once() {
    let netlist = circuit();
    let mut from_wrapper = VecRecorder::default();

    crate::simulate(
        &netlist,
        Plan {
            dt: step(),
            steps: 25,
        },
        &BackwardEuler,
        &mut from_wrapper,
    )
    .unwrap();

    assert_eq!(bits(&from_wrapper.frames), bits(&run_in_batches(&[25])));
}

#[test]
fn a_step_that_does_not_settle_is_not_a_step() {
    let netlist = circuit();
    let budget = NewtonOptions {
        max_iterations: 0,
        ..NewtonOptions::default()
    };
    let mut sim = Simulation::new(&netlist, step(), &BackwardEuler, budget).unwrap();
    let mut sink = VecRecorder::default();

    assert!(matches!(
        sim.advance(5, &mut sink),
        Err(SolveError::NoConvergence { .. })
    ));
    assert_eq!(sink.frames.len(), 1, "frame 0 only: nothing half-converged was recorded");
    assert_eq!(sim.time(), Time::ZERO, "a step that produced no frame has not happened");

    // Asking again fails from the same place, so a caller that caught the error
    // is not quietly walked forward by retrying.
    assert!(sim.advance(1, &mut sink).is_err());
    assert_eq!(sink.frames.len(), 1);
    assert_eq!(sim.time(), Time::ZERO);
}

#[test]
fn a_run_refuses_what_a_single_call_refuses() {
    let netlist = circuit();
    assert_eq!(
        Simulation::new(&netlist, Time::ZERO, &BackwardEuler, NewtonOptions::default()).err(),
        Some(SolveError::InvalidTimestep)
    );

    let empty = Netlist {
        num_nodes: 0,
        elements: vec![],
    };
    assert_eq!(
        Simulation::new(&empty, step(), &BackwardEuler, NewtonOptions::default()).err(),
        Some(SolveError::NoGround)
    );
}

/// A resistor in series with each stage and a capacitor from each net down: a
/// lumped line, which is a dense matrix with no structure for the solver to
/// exploit. It is the shape the cost question is asked about.
fn ladder(stages: usize) -> Netlist {
    let mut elements = vec![Element::VoltageSource {
        a: 1,
        b: 0,
        v: 1.0,
        waveform: None,
    }];
    for node in 1..=stages {
        elements.push(Element::Resistor {
            a: node,
            b: node + 1,
            r: 1e3,
        });
        elements.push(Element::Capacitor {
            a: node + 1,
            b: 0,
            c: 1e-9,
        });
    }
    Netlist {
        num_nodes: stages + 2,
        elements,
    }
}

/// Counts what it is handed and keeps nothing, so the measurement is the solve
/// and not the recording.
#[derive(Default)]
struct Counting(usize);

impl Recorder for Counting {
    fn record(&mut self, _frame: Frame) {
        self.0 += 1;
    }
}

/// Steps per second at four sizes.
///
/// Ignored: this measures and asserts nothing, so it is not part of the gate.
/// Run it when the number matters:
///
/// ```text
/// cargo test -p symbiot-solver steps_per_second -- --ignored --nocapture
/// ```
#[test]
#[ignore = "a measurement, not a gate"]
fn steps_per_second() {
    for stages in [48, 98, 198, 498] {
        let netlist = ladder(stages);
        let rows = netlist.num_nodes + netlist.num_branches();
        let steps = 20;

        let whole = seconds_per_step(&netlist, steps, false);
        let single = seconds_per_step(&netlist, steps, true);

        println!(
            "{rows:>4} rows: {:>8.3} ms/step as one batch, {:>8.3} ms/step one at a time, {:.0} steps/s",
            whole * 1e3,
            single * 1e3,
            1.0 / whole
        );
    }
}

/// Seconds per step for one run of `steps`, either in one call or in calls of
/// one: the best of three, because a single run of twenty steps is mostly noise.
///
/// The difference between the two columns is what a batch boundary costs. If it
/// is not noise, the seam is doing work it should not be doing.
fn seconds_per_step(netlist: &Netlist, steps: usize, one_at_a_time: bool) -> f64 {
    (0..3)
        .map(|_| one_pass(netlist, steps, one_at_a_time))
        .fold(f64::INFINITY, f64::min)
}

fn one_pass(netlist: &Netlist, steps: usize, one_at_a_time: bool) -> f64 {
    let mut sim = Simulation::new(
        netlist,
        Time::from_seconds(1e-7),
        &BackwardEuler,
        NewtonOptions::default(),
    )
    .unwrap();
    let mut counting = Counting::default();

    let started = std::time::Instant::now();
    if one_at_a_time {
        for _ in 0..steps {
            sim.advance(1, &mut counting).unwrap();
        }
    } else {
        sim.advance(steps, &mut counting).unwrap();
    }
    started.elapsed().as_secs_f64() / steps as f64
}
