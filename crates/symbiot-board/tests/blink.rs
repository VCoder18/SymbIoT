//! A blink sketch driving an LED through a 1 kΩ resistor to ground.
//!
//! The hand-assembled blink program toggles PB5 on the exact cycle grid from
//! `crates/symbiot-avr/tests/blink.rs`. Here the pin is wired to a red LED:
//! when the core drives high, the LED current must match `(5 - Vf) / R` within
//! 5 %, and when it drives low the LED is dark.

mod support;

use support::{open, setup};
use symbiot_avr::{Cpu, Pin, Port};
use symbiot_board::{time_of, PinBinding};
use symbiot_core::{Element, LedColor, Netlist};
use symbiot_solver::{BackwardEuler, PinDrive, PinDriver, PinModel, Probe, Time};

const PERIOD: u64 = 4 * 0x1000 + 4;
const R_LED: f64 = 1000.0;

fn blink_program() -> Vec<u16> {
    vec![0xE200, 0xB904, 0xB903, 0xE080, 0xE190, 0x9701, 0xF7F1, 0xCFFA]
}

#[test]
fn the_blink_sketch_drives_the_led_at_the_ohms_law_current() {
    let mut netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::Resistor {
                a: 1,
                b: 2,
                r: R_LED,
            },
            Element::Led {
                a: 2,
                b: 0,
                color: LedColor::Red,
            },
        ],
    };
    let driver = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::Input).unwrap();
    let pin = Pin::new(Port::B, 5);
    let cpu = Cpu::new(blink_program());
    let setup = setup(
        cpu,
        vec![PinBinding { pin, driver }],
        Time::from_nanos(50_000),
        Time::from_nanos(100_000),
    );
    let method = BackwardEuler;
    let mut board = open(&netlist, setup, &method);

    board.run_to(time_of(2 * PERIOD)).unwrap();

    // DDRB puts the pin low at cycle 2 and the first toggle raises it at 3.
    let changes = board.composite().pin_changes();
    assert_eq!(changes[0].drive, PinDrive::Low);
    assert_eq!(changes[0].t, Time::from_nanos(125));
    assert_eq!(changes[1].drive, PinDrive::High);
    assert_eq!(changes[1].t, Time::from_nanos(187));

    let frames = board.composite().frames();
    let lit = frames
        .iter()
        .find(|frame| {
            frame.t >= Time::from_nanos(100_000) && frame.t < Time::from_nanos(1_000_000)
        })
        .expect("a settled frame while the LED is lit");
    let vf = lit.x[2];
    let current = lit.currents[0];
    let expected = (5.0 - LedColor::Red.forward_voltage()) / R_LED;
    assert!(
        (current - expected).abs() <= 0.05 * expected,
        "LED current {current} is not within 5% of (5 - 1.8) / {R_LED} = {expected}"
    );
    assert!((1.5..2.3).contains(&vf), "unexpected LED forward voltage {vf}");
    let lit_brightness = Probe::LedBrightness(1).read(&netlist, lit).unwrap();
    assert!(lit_brightness > 0.0, "the lit LED read dark");

    let dark = frames
        .iter()
        .find(|frame| {
            frame.t >= Time::from_nanos(1_100_000) && frame.t < Time::from_nanos(1_900_000)
        })
        .expect("a settled frame while the LED is dark");
    assert!(
        dark.currents[0].abs() < 1e-6,
        "the LED leaked {} A while the pin was low",
        dark.currents[0]
    );
    assert_eq!(Probe::LedBrightness(1).read(&netlist, dark), Some(0.0));
}
