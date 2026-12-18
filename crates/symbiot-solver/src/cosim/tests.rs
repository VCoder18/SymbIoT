use symbiot_core::SolveError;

use super::*;
use crate::event::RunError;
use crate::logic::SettleError;
use crate::pin::PinError;
use crate::session::EditError;

struct Fixed(Stop);

impl CoSim for Fixed {
    fn advance_to(&mut self, _deadline: Time) -> Result<Stop, CoSimError> {
        Ok(self.0)
    }
}

#[test]
fn the_seam_reports_reached_and_threshold_stops() {
    let stops = [
        Stop::Reached,
        Stop::Threshold {
            t: Time::from_nanos(10),
            node: 2,
        },
    ];
    for stop in stops {
        let mut runner: Box<dyn CoSim> = Box::new(Fixed(stop));
        assert_eq!(runner.advance_to(Time::from_nanos(100)).unwrap(), stop);
    }
}

#[test]
fn errors_keep_the_cause() {
    let pin = CoSimError::from(PinError::InvalidModel);
    assert!(pin.to_string().contains("positive and finite"));

    let edit = CoSimError::from(PinError::Edit(EditError::NoSuchElement {
        slot: 3,
        count: 2,
    }));
    assert!(edit.to_string().contains("element 3 does not exist"));

    let solve = CoSimError::from(SolveError::InvalidTimestep);
    assert!(solve.to_string().contains("failed to settle"));

    let run = CoSimError::from(RunError::InvalidEvent { event: 1 });
    assert!(run.to_string().contains("event 1"));

    let settle = CoSimError::from(SettleError::UnknownPin {
        rule: 0,
        pin: 3,
        pins: 2,
    });
    assert!(settle.to_string().contains("rule 0 names pin 3"));
}

#[test]
fn a_deadline_behind_names_both_instants() {
    let behind = CoSimError::DeadlineBehind {
        deadline: Time::from_nanos(5),
        clock: Time::from_nanos(9),
    };
    assert_eq!(
        behind.to_string(),
        "deadline 5 ns is behind the coupled clock 9 ns"
    );
}
