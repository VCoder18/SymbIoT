use super::*;

use crate::event::Edge;
use crate::integrator::BackwardEuler;
use crate::run::{Plan, VecRecorder};
use symbiot_core::{Element, LedColor, MosfetParams, MosfetPolarity, Waveform};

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

    // Interleaved and at different clocks: neither run may see the other's
    // progress, and each runs its own copy of the circuit, so an edit to one is
    // not an edit to the other and not an edit to the netlist they came from.
    for _ in 0..5 {
        first.advance(2, &mut a).unwrap();
        second.advance(1, &mut b).unwrap();
    }

    first
        .set_element(
            0,
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 1.0,
                waveform: None,
            },
        )
        .unwrap();
    first.advance(1, &mut a).unwrap();

    assert_eq!(bits(&b.frames), bits(&run_in_batches(&[5])));
    assert_ne!(
        bits(&a.frames),
        bits(&run_in_batches(&[11])),
        "the edit changed the first run"
    );
    assert_eq!(
        second.netlist().elements[0].branch_voltage(),
        Some(2.5),
        "the second run still holds the circuit it was built on"
    );
    assert!(netlist.elements[0].waveform().is_some());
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

    assert_eq!(
        sim.advance(5, &mut sink),
        Err(SolveError::NoConvergence {
            node: None,
            iteration: 0,
        })
    );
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

/// A source driving a resistor and a capacitor: one stored state and one level,
/// with no waveform, so every run of it is on the `dt` grid.
fn rc() -> Netlist {
    Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 5.0,
                waveform: None,
            },
            Element::Resistor { a: 1, b: 2, r: 1e3 },
            Element::Capacitor { a: 2, b: 0, c: 1e-6 },
        ],
    }
}

/// One source with an edge at 3.65 us, between two steps of a microsecond, and
/// the resistor that gives it something to drive.
fn edging_source() -> Netlist {
    Netlist {
        num_nodes: 2,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 2.5,
                waveform: Some(Box::new(Waveform::Pulse {
                    amplitude: 2.5,
                    period: 20e-6,
                    delay: 3.65e-6,
                    rise: 0.0,
                    width: 5e-6,
                    fall: 0.0,
                })),
            },
            Element::Resistor { a: 1, b: 0, r: 1e3 },
        ],
    }
}

#[test]
fn reaching_a_grid_point_is_the_same_as_stepping_to_it() {
    let dt = Time::from_seconds(1e-6);

    let mut stepped = VecRecorder::default();
    let mut sim = Simulation::new(&rc(), dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    sim.advance(12, &mut stepped).unwrap();

    let mut reached = VecRecorder::default();
    let mut other = Simulation::new(&rc(), dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    other
        .advance_to(Time::from_seconds(12e-6), &mut reached)
        .unwrap();

    let mut chunked = VecRecorder::default();
    let mut third = Simulation::new(&rc(), dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    for deadline in [4e-6, 9e-6, 12e-6] {
        third
            .advance_to(Time::from_seconds(deadline), &mut chunked)
            .unwrap();
    }

    assert_eq!(reached.frames.len(), 13, "the initial condition plus twelve steps");
    assert_eq!(bits(&stepped.frames), bits(&reached.frames));
    assert_eq!(bits(&stepped.frames), bits(&chunked.frames));
    assert_eq!(third.time(), Time::from_seconds(12e-6));
}

#[test]
fn a_partial_step_lands_on_the_deadline() {
    let dt = Time::from_seconds(1e-6);
    let deadline = Time::from_seconds(2.5e-6);

    let mut sink = VecRecorder::default();
    let mut sim = Simulation::new(&rc(), dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    sim.advance_to(deadline, &mut sink).unwrap();

    let stamps: Vec<u64> = sink.frames.iter().map(|frame| frame.t.as_nanos()).collect();
    assert_eq!(stamps, vec![0, 1_000, 2_000, 2_500]);
    assert_eq!(sim.time(), deadline);

    // Splitting the same deadline changes nothing, down to the bits.
    let mut split = VecRecorder::default();
    let mut other = Simulation::new(&rc(), dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    other.advance_to(Time::from_seconds(1e-6), &mut split).unwrap();
    other.advance_to(deadline, &mut split).unwrap();
    assert_eq!(bits(&sink.frames), bits(&split.frames));

    // A deadline already behind the clock is not a step backwards and not a frame.
    sim.advance_to(Time::from_seconds(1e-6), &mut sink).unwrap();
    assert_eq!(sink.frames.len(), 4);
    assert_eq!(sim.time(), deadline);
}

#[test]
fn a_corner_lands_exactly_and_the_level_changes_there() {
    let dt = Time::from_seconds(1e-6);
    let mut sim =
        Simulation::new(&edging_source(), dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut sink = VecRecorder::default();

    let edge = sim.next_corner_after().expect("the pulse has an edge");
    assert_eq!(edge, Time::from_seconds(3.65e-6));
    sim.advance_to(edge, &mut sink).unwrap();

    let stamps: Vec<u64> = sink.frames.iter().map(|frame| frame.t.as_nanos()).collect();
    assert_eq!(stamps, vec![0, 1_000, 2_000, 3_000, 3_650]);
    assert_eq!(sink.frames[3].x[1], 0.0, "low before the edge");
    assert_eq!(sink.frames[4].x[1], 5.0, "high at the edge, not one step late");

    // The falling edge is a corner too, and the run lands on it. Which level the
    // instant of the fall carries is decided by the last bit of the subtraction
    // (guide 12's note), so the claim is the one that matters: the step before it
    // is high and the step after it is low, because nothing straddles the edge.
    let fall = sim.next_corner_after().expect("the fall is a corner too");
    assert_eq!(fall, Time::from_seconds(8.65e-6));
    sim.advance_to(fall, &mut sink).unwrap();
    let before_fall = &sink.frames[sink.frames.len() - 2];
    assert_eq!(before_fall.t, Time::from_seconds(7.65e-6));
    assert_eq!(before_fall.x[1], 5.0, "high right up to the fall");

    sim.advance_to(Time::from_seconds(9.65e-6), &mut sink).unwrap();
    let after_fall = sink.frames.last().unwrap();
    assert_eq!(after_fall.t, Time::from_seconds(9.65e-6));
    assert_eq!(after_fall.x[1], 0.0, "low on the first step past the fall");

    // Nothing bends again until the next cycle, and a circuit with no waveform
    // has no corner at all.
    assert_eq!(sim.next_corner_after(), Some(Time::from_seconds(23.65e-6)));
    let still = Simulation::new(&rc(), dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    assert_eq!(still.next_corner_after(), None);
}

#[test]
fn editing_a_value_at_the_clock_is_the_same_as_starting_with_it() {
    let dt = Time::from_seconds(1e-6);
    let doubled = Element::Resistor { a: 1, b: 2, r: 2e3 };

    let mut edited = Simulation::new(&rc(), dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut a = VecRecorder::default();
    // At the clock, before any step: frame 0 only.
    edited.advance_to(Time::ZERO, &mut a).unwrap();
    edited.set_element(1, doubled.clone()).unwrap();
    edited.advance(5, &mut a).unwrap();

    let mut drawn = rc();
    drawn.elements[1] = doubled;
    let mut fresh = Simulation::new(&drawn, dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut b = VecRecorder::default();
    fresh.advance(5, &mut b).unwrap();

    // Not "close": an edit one step early or one step late would part company
    // with the circuit drawn that way in the first step.
    assert_eq!(bits(&a.frames), bits(&b.frames));

    // And the edit is not a no-op: the run that was never edited charges through
    // the other resistance, and the frames say so.
    let mut untouched = Simulation::new(&rc(), dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut c = VecRecorder::default();
    untouched.advance(5, &mut c).unwrap();
    assert_ne!(bits(&a.frames), bits(&c.frames));
}

#[test]
fn an_edit_cannot_reshape_the_run() {
    let dt = Time::from_seconds(1e-6);
    let mut sim = Simulation::new(&rc(), dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut sink = VecRecorder::default();

    assert_eq!(
        sim.set_element(9, Element::Resistor { a: 1, b: 2, r: 1e3 }),
        Err(EditError::NoSuchElement { slot: 9, count: 3 })
    );
    assert_eq!(
        sim.set_element(1, Element::Capacitor { a: 1, b: 2, c: 1e-9 }),
        Err(EditError::Reshapes { slot: 1 }),
        "a resistor cannot become a capacitor under a run"
    );
    assert_eq!(
        sim.set_element(1, Element::Resistor { a: 1, b: 0, r: 1e3 }),
        Err(EditError::Reshapes { slot: 1 }),
        "another pair of nets is another circuit"
    );
    assert_eq!(
        sim.set_element(1, Element::Resistor { a: 1, b: 2, r: 0.0 }),
        Err(EditError::Invalid(SolveError::ShortCircuit { element: 1 }))
    );

    // An inductor's value decides whether it has a branch row, so the same slot
    // and the same nets can still change the width of a frame.
    let coil = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 1.0,
                waveform: None,
            },
            Element::Resistor { a: 1, b: 2, r: 100.0 },
            Element::Inductor { a: 2, b: 0, l: 3e-3 },
        ],
    };
    let mut coil_run = Simulation::new(&coil, dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    assert_eq!(
        coil_run.set_element(2, Element::Inductor { a: 2, b: 0, l: 0.0 }),
        Err(EditError::Reshapes { slot: 2 })
    );

    // A refused edit leaves the run exactly where it was: the frames after the
    // refusals are the frames of a run that never saw them.
    sim.advance(5, &mut sink).unwrap();
    let mut fresh = Simulation::new(&rc(), dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut other = VecRecorder::default();
    fresh.advance(5, &mut other).unwrap();
    assert_eq!(bits(&sink.frames), bits(&other.frames));

    // The edit a run can take is the one that moves a number.
    sim.set_element(1, Element::Resistor { a: 1, b: 2, r: 2e3 }).unwrap();
    assert_eq!(sim.netlist().elements.len(), 3);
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

/// Opening a held run asks for no steps: that has to hand the initial condition
/// and move nothing, because it is how the run learns its frame's width and where
/// its trace starts. A zero-step ask is not a step that happened, so the frames
/// after it are the frames of a run that never asked.
#[test]
fn asking_for_no_steps_hands_the_initial_condition_and_moves_nothing() {
    let netlist = circuit();

    let mut straight = VecRecorder::default();
    Simulation::new(&netlist, step(), &BackwardEuler, NewtonOptions::default())
        .unwrap()
        .advance(5, &mut straight)
        .unwrap();

    let mut sim = Simulation::new(&netlist, step(), &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut paused = VecRecorder::default();
    sim.advance(0, &mut paused).unwrap();

    assert_eq!(sim.time(), Time::ZERO);
    assert_eq!(paused.frames.len(), 1);

    sim.advance(5, &mut paused).unwrap();

    assert_eq!(bits(&paused.frames), bits(&straight.frames));
}

/// A host that holds a run between calls answers them on whichever thread takes
/// the next one, so the handle has to be movable across threads. That is a
/// property of the type and not of a call, so it is asserted where it is decided:
/// this fails to compile, not at run time, if the handle stops being `Send`.
#[test]
fn a_run_can_move_between_threads() {
    fn movable<T: Send>() {}

    movable::<Simulation<'static>>();
}

/// A 1 ms RC charging to 5 V: the voltage crosses 2.5 V at `τ · ln 2`.
fn charging() -> Netlist {
    Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1e3 },
            Element::Capacitor { a: 2, b: 0, c: 1e-6 },
        ],
    }
}

/// The frame a fresh run hands over: every net at 0 V, and therefore the state
/// its first step starts from.
fn at_rest(sim: &mut Simulation<'_>) -> Frame {
    let mut recorder = VecRecorder::default();
    sim.advance(0, &mut recorder).expect("a run opens");
    recorder.frames.remove(0)
}

#[test]
fn a_run_stops_where_the_voltage_crosses() {
    let mut sim = Simulation::new(&charging(), step(), &BackwardEuler, NewtonOptions::default())
        .unwrap();
    let before = at_rest(&mut sim);
    let hit = sim
        .run_until(
            Time::from_seconds(5e-3),
            &[Event::crosses(2, 2.5, Edge::Rising)],
            &before,
            &mut VecRecorder::default(),
        )
        .unwrap()
        .expect("2.5 V is crossed while charging to 5 V");

    assert_eq!(hit.event, 0);
    let expected = 1e-3 * std::f64::consts::LN_2;
    let at = hit.at.as_seconds();
    assert!(
        (at - expected).abs() < 0.02 * expected,
        "stopped at {at} s, expected about {expected} s",
    );
    // At or after the crossing, never before it.
    assert_eq!(sim.time(), hit.at);
}

#[test]
fn a_run_with_no_crossing_reaches_its_deadline() {
    let mut sim = Simulation::new(&charging(), step(), &BackwardEuler, NewtonOptions::default())
        .unwrap();
    let before = at_rest(&mut sim);
    let hit = sim
        .run_until(
            Time::from_seconds(1e-4),
            &[Event::crosses(2, 4.9, Edge::Rising)],
            &before,
            &mut VecRecorder::default(),
        )
        .unwrap();
    assert!(hit.is_none());
    assert_eq!(sim.time(), Time::from_seconds(1e-4));
}

#[test]
fn an_event_on_a_missing_net_is_refused_by_name() {
    let mut sim = Simulation::new(&charging(), step(), &BackwardEuler, NewtonOptions::default())
        .unwrap();
    let before = at_rest(&mut sim);
    let error = sim
        .run_until(
            Time::from_seconds(1e-4),
            &[Event::crosses(9, 2.5, Edge::Rising)],
            &before,
            &mut VecRecorder::default(),
        )
        .unwrap_err();
    assert_eq!(error, RunError::UnknownNode { event: 0, node: 9 });
}

#[test]
fn an_event_without_the_state_it_starts_from_is_refused() {
    let mut sim = Simulation::new(&charging(), step(), &BackwardEuler, NewtonOptions::default())
        .unwrap();
    let mut sink = VecRecorder::default();
    // A frame of the right instant but too short: the event watches net 2.
    let short = Frame { t: Time::ZERO, x: vec![0.0], currents: Vec::new() };
    let error = sim
        .run_until(
            Time::from_seconds(1e-4),
            &[Event::crosses(2, 2.5, Edge::Rising)],
            &short,
            &mut sink,
        )
        .unwrap_err();

    assert_eq!(error, RunError::ShortState { event: 0, node: 2, len: 1 });
    // Refused before the walk: no frame 0, no move, so the caller can fix the
    // argument and re-enter without a duplicate first frame.
    assert!(sink.frames.is_empty());
    assert_eq!(sim.time(), Time::ZERO);
}

#[test]
fn a_level_already_behind_the_clock_is_not_crossed_again() {
    // One time constant: the capacitor is at about 3.16 V, already above the
    // level. A run that used a stale zero state would see 0 -> 3.16 V and report
    // a rising crossing on its first step.
    let mut sim = Simulation::new(&charging(), step(), &BackwardEuler, NewtonOptions::default())
        .unwrap();
    let mut recorder = VecRecorder::default();
    sim.advance(1_000, &mut recorder).unwrap();
    let before = recorder.frames.last().unwrap().clone();

    let hit = sim
        .run_until(
            Time::from_seconds(2e-3),
            &[Event::crosses(2, 2.5, Edge::Rising)],
            &before,
            &mut VecRecorder::default(),
        )
        .unwrap();

    assert!(hit.is_none(), "the run was already above the level");
    assert_eq!(sim.time(), Time::from_seconds(2e-3));
}

#[test]
fn a_frame_from_another_instant_is_refused() {
    let mut sim = Simulation::new(&charging(), step(), &BackwardEuler, NewtonOptions::default())
        .unwrap();
    let before = at_rest(&mut sim);
    sim.advance(1, &mut VecRecorder::default()).unwrap();

    let error = sim
        .run_until(
            Time::from_seconds(2e-3),
            &[Event::crosses(2, 2.5, Edge::Rising)],
            &before,
            &mut VecRecorder::default(),
        )
        .unwrap_err();

    assert_eq!(
        error,
        RunError::FrameNotAtClock { frame: Time::ZERO, clock: sim.time() }
    );
}

#[test]
fn the_earliest_of_several_crossings_in_one_step_is_committed() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 0.0,
                waveform: Some(Box::new(Waveform::Triangle {
                    amplitude: 4.0,
                    frequency: 100.0,
                })),
            },
            Element::VoltageSource {
                a: 2,
                b: 0,
                v: 0.0,
                waveform: Some(Box::new(Waveform::Triangle {
                    amplitude: 4.0,
                    frequency: 97.65625,
                })),
            },
        ],
    };
    let dt = Time::from_nanos(250_000);
    let mut sim = Simulation::new(&netlist, dt, &BackwardEuler, NewtonOptions::default()).unwrap();
    let mut recorder = VecRecorder::default();
    sim.advance(17, &mut recorder).unwrap();
    let before = recorder.frames.last().unwrap().clone();
    let tolerance = Time::from_nanos(100);

    let hit = sim
        .run_until(
            Time::from_nanos(4_500_000),
            &[
                Event::crosses(2, 3.0, Edge::Rising).within(tolerance),
                Event::crosses(1, 3.0, Edge::Rising).within(tolerance),
            ],
            &before,
            &mut VecRecorder::default(),
        )
        .unwrap()
        .expect("both watched crossings fall inside this step");

    assert_eq!(hit.event, 1, "the earlier listed later source must lose");
    assert_eq!(hit.at, Time::from_nanos(4_375_000));
    assert_eq!(sim.time(), hit.at);
}

#[test]
fn an_edit_cannot_move_a_transistor_terminal() {
    let mosfet = |kp: f64, gate: usize| Element::Mosfet {
        drain: 2,
        gate,
        source: 0,
        polarity: MosfetPolarity::Nmos,
        params: Box::new(MosfetParams {
            kp,
            vto: 1.0,
            lambda: 0.0,
            body_is: 1e-12,
        }),
    };
    let netlist = Netlist {
        num_nodes: 4,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1e3 },
            mosfet(1e-3, 3),
        ],
    };
    let dt = Time::from_seconds(1e-6);
    let mut sim = Simulation::new(&netlist, dt, &BackwardEuler, NewtonOptions::default()).unwrap();

    assert_eq!(
        sim.set_element(2, mosfet(1e-3, 1)),
        Err(EditError::Reshapes { slot: 2 }),
        "the gate net is part of the circuit even when drain and source stay put"
    );
    assert_eq!(sim.set_element(2, mosfet(2e-3, 3)), Ok(()));
}

#[test]
fn an_led_colour_edit_is_a_value_edit_not_a_reshape() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 220.0 },
            Element::Led { a: 2, b: 0, color: LedColor::Red },
        ],
    };
    let dt = Time::from_seconds(1e-6);
    let mut sim = Simulation::new(&netlist, dt, &BackwardEuler, NewtonOptions::default()).unwrap();

    assert_eq!(
        sim.set_element(2, Element::Led { a: 2, b: 0, color: LedColor::Blue }),
        Ok(())
    );
    assert_eq!(
        sim.set_element(2, Element::Led { a: 1, b: 0, color: LedColor::Blue }),
        Err(EditError::Reshapes { slot: 2 })
    );
}

#[test]
fn an_event_bisection_with_an_led_reseeds_and_lands() {
    let netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource { a: 1, b: 0, v: 5.0, waveform: None },
            Element::Resistor { a: 1, b: 2, r: 1e3 },
            Element::Capacitor { a: 2, b: 0, c: 1e-6 },
            Element::Led { a: 2, b: 0, color: LedColor::Red },
        ],
    };
    let mut sim = Simulation::new(&netlist, step(), &BackwardEuler, NewtonOptions::default())
        .unwrap();
    let before = at_rest(&mut sim);
    let hit = sim
        .run_until(
            Time::from_seconds(1e-3),
            &[Event::crosses(2, 1.0, Edge::Rising)],
            &before,
            &mut VecRecorder::default(),
        )
        .unwrap()
        .expect("1.0 V is crossed while charging");

    // Below the LED knee the branch barely leaks, so the crossing is the RC
    // one-time-constant level ln(5/4) ms.
    let expected = 1e-3 * (5.0_f64 / 4.0).ln();
    let at = hit.at.as_seconds();
    assert!(
        (at - expected).abs() < 0.02 * expected,
        "stopped at {at} s, expected about {expected} s",
    );
    assert_eq!(sim.time(), hit.at);
}
