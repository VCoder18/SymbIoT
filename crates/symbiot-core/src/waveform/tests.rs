use super::*;

#[test]
fn a_sine_follows_the_angle_it_is_given() {
    let wave = Waveform::Sine {
        amplitude: 5.0,
        frequency: 1000.0,
        phase: 0.0,
    };
    assert!(wave.value(0.0).abs() < 1e-12);
    assert!(
        (wave.value(0.25e-3) - 5.0).abs() < 1e-12,
        "{}",
        wave.value(0.25e-3)
    );
    assert!(wave.value(0.5e-3).abs() < 1e-12);
}

#[test]
fn a_square_switches_at_its_duty_point() {
    let wave = Waveform::Square {
        amplitude: 2.0,
        frequency: 1000.0,
        duty: 0.25,
    };
    assert_eq!(wave.value(0.0), 2.0);
    assert_eq!(wave.value(0.2e-3), 2.0);
    assert_eq!(wave.value(0.3e-3), -2.0);
    // One whole period later the shape has started again.
    assert_eq!(wave.value(1.0e-3), 2.0);
}

#[test]
fn a_triangle_ramps_up_then_down() {
    let wave = Waveform::Triangle {
        amplitude: 4.0,
        frequency: 1000.0,
    };
    assert_eq!(wave.value(0.0), -4.0);
    assert_eq!(wave.value(0.125e-3), -2.0);
    assert!(wave.value(0.25e-3).abs() < 1e-12);
    assert_eq!(wave.value(0.5e-3), 4.0);
    assert!(wave.value(0.75e-3).abs() < 1e-12);
}

#[test]
fn a_pulse_rises_holds_falls_and_waits() {
    // 1 kHz, 100 us rise, 300 us high, 100 us fall, 500 us off.
    let wave = Waveform::Pulse {
        amplitude: 1.0,
        delay: 0.0,
        rise: 100e-6,
        fall: 100e-6,
        width: 300e-6,
        period: 1e-3,
    };
    assert_eq!(wave.value(0.0), -1.0);
    assert!(wave.value(50e-6).abs() < 1e-12, "{}", wave.value(50e-6));
    assert_eq!(wave.value(200e-6), 1.0);
    // Inside the hold, not on its edge: an instant that lands exactly on a corner
    // is decided by the last bit of the subtraction, so a test pins the plateau.
    assert_eq!(wave.value(390e-6), 1.0);
    assert!(wave.value(450e-6).abs() < 1e-12, "{}", wave.value(450e-6));
    assert_eq!(wave.value(600e-6), -1.0);
    // The next cycle repeats it: 1.2 ms is a cycle plus 200 us, on the hold.
    assert_eq!(wave.value(1.2e-3), 1.0);
}

#[test]
fn a_pulse_waits_for_its_delay() {
    let wave = Waveform::Pulse {
        amplitude: 1.0,
        delay: 2e-3,
        rise: 0.0,
        fall: 0.0,
        width: 1e-3,
        period: 4e-3,
    };
    assert_eq!(wave.value(0.0), -1.0);
    assert_eq!(wave.value(1.9e-3), -1.0);
    // A zero rise and fall is a square edge, not a division by zero.
    assert_eq!(wave.value(2.0e-3), 1.0);
    assert_eq!(wave.value(2.5e-3), 1.0);
    assert_eq!(wave.value(3.5e-3), -1.0);
}

#[test]
fn a_waveform_that_does_not_move_is_not_one() {
    let still = Waveform::Square {
        amplitude: 1.0,
        frequency: 0.0,
        duty: 0.5,
    };
    assert!(!still.is_valid());

    let wide = Waveform::Square {
        amplitude: 1.0,
        frequency: 1e3,
        duty: 1.5,
    };
    assert!(!wide.is_valid());

    let broken = Waveform::Sine {
        amplitude: f64::NAN,
        frequency: 1e3,
        phase: 0.0,
    };
    assert!(!broken.is_valid());
}

#[test]
fn a_pulse_longer_than_its_period_is_not_one() {
    let overrun = Waveform::Pulse {
        amplitude: 1.0,
        delay: 0.0,
        rise: 100e-6,
        fall: 100e-6,
        width: 900e-6,
        period: 1e-3,
    };
    assert!(!overrun.is_valid());

    let exact = Waveform::Pulse {
        amplitude: 1.0,
        delay: 0.0,
        rise: 100e-6,
        fall: 100e-6,
        width: 800e-6,
        period: 1e-3,
    };
    assert!(exact.is_valid());
}

#[test]
fn a_waveform_survives_a_round_trip() {
    let wave = Waveform::Square {
        amplitude: 2.5,
        frequency: 1000.0,
        duty: 0.5,
    };
    let json = serde_json::to_string(&wave).unwrap();
    assert_eq!(
        json,
        r#"{"kind":"square","amplitude":2.5,"frequency":1000.0,"duty":0.5}"#
    );
    assert_eq!(serde_json::from_str::<Waveform>(&json).unwrap(), wave);
}
