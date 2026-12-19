//! `analogWrite(127)` as real timer edges into an RC filter.
//!
//! Timer0 runs in fast PWM mode, prescale 64, OCR0A = 127: 128 counts high and
//! 128 low, a 50 % duty train. The 10 kΩ / 1 µF filter averages the edges
//! themselves; the time-weighted capacitor voltage over the last 10 ms must
//! settle within 2 % of 50 % of Vcc.

mod support;

use support::{open, setup, words};
use symbiot_avr::{Cpu, Pin, Port};
use symbiot_board::PinBinding;
use symbiot_core::{Element, Netlist};
use symbiot_solver::{BackwardEuler, PinDrive, PinDriver, PinModel, Time};

fn analog_write_127() -> Vec<u16> {
    words(
        "\
        LDI r16, 0x40
        OUT 0x0a, r16      ; DDRD: PD6 (OC0A) output
        LDI r16, 0x83
        OUT 0x24, r16      ; TCCR0A: COM0A1 | WGM01 | WGM00
        LDI r16, 127
        OUT 0x27, r16      ; OCR0A: 127 -> 128/256 high
        LDI r16, 0x03
        OUT 0x25, r16      ; TCCR0B: prescale 64
loop:   RJMP loop
",
    )
}

fn average_voltage(frames: &[symbiot_solver::Frame], from: Time, to: Time, node: usize) -> f64 {
    let samples: Vec<(f64, f64)> = frames
        .iter()
        .filter(|frame| frame.t >= from && frame.t <= to)
        .map(|frame| (frame.t.as_seconds(), frame.x[node]))
        .collect();
    assert!(samples.len() > 10, "not enough frames to average");
    let area: f64 = samples
        .windows(2)
        .map(|pair| 0.5 * (pair[0].1 + pair[1].1) * (pair[1].0 - pair[0].0))
        .sum();
    area / (samples.last().unwrap().0 - samples[0].0)
}

#[test]
fn pwm_edges_into_an_rc_filter_average_to_fifty_percent_of_vcc() {
    let mut netlist = Netlist {
        num_nodes: 3,
        elements: vec![
            Element::Resistor {
                a: 1,
                b: 2,
                r: 10_000.0,
            },
            Element::Capacitor {
                a: 2,
                b: 0,
                c: 1e-6,
            },
        ],
    };
    let driver = PinDriver::attach(&mut netlist, 1, PinModel::DEFAULT, PinDrive::Input).unwrap();
    let pin = Pin::new(Port::D, 6);
    let cpu = Cpu::new(analog_write_127());
    let setup = setup(
        cpu,
        vec![PinBinding { pin, driver }],
        Time::from_nanos(50_000),
        Time::from_nanos(500_000),
    );
    let method = BackwardEuler;
    let mut board = open(&netlist, setup, &method);

    let deadline = Time::from_nanos(60_000_000);
    board.run_to(deadline).unwrap();

    let changes = board.composite().pin_changes().len();
    assert!(
        changes > 100,
        "the filter must be driven by real edges, not a duty value (saw {changes})"
    );
    let average = average_voltage(
        board.composite().frames(),
        Time::from_nanos(50_000_000),
        deadline,
        2,
    );
    assert!(
        (average - 2.5).abs() <= 0.02 * 2.5,
        "RC average {average} V is not within 2% of 2.5 V"
    );
}
