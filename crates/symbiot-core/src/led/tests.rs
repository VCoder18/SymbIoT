use super::*;

use crate::diode_current;

const EVERY_COLOR: [LedColor; 7] = [
    LedColor::Red,
    LedColor::Orange,
    LedColor::Amber,
    LedColor::Yellow,
    LedColor::Green,
    LedColor::Blue,
    LedColor::White,
];

#[test]
fn forward_voltages_match_the_colour_table() {
    let expected = [
        (LedColor::Red, 1.8),
        (LedColor::Orange, 2.0),
        (LedColor::Amber, 2.05),
        (LedColor::Yellow, 2.0),
        (LedColor::Green, 2.2),
        (LedColor::Blue, 3.2),
        (LedColor::White, 3.0),
    ];
    for (color, volts) in expected {
        assert_eq!(color.forward_voltage(), volts, "{color:?}");
    }
}

#[test]
fn every_colour_passes_the_rated_current_at_its_forward_voltage() {
    for color in EVERY_COLOR {
        let current = diode_current(
            color.saturation_current(),
            LED_IDEALITY,
            color.forward_voltage(),
        );
        assert!(
            (current - LED_RATED_CURRENT).abs() < 1e-9,
            "{color:?} passed {current} A"
        );
    }
}

#[test]
fn a_higher_forward_voltage_needs_a_smaller_saturation_current() {
    // Red is the lowest drop and blue the highest in the table.
    assert!(LedColor::Red.saturation_current() > LedColor::Blue.saturation_current());
    assert!(LedColor::Red.saturation_current() > 0.0);
}

#[test]
fn brightness_is_full_at_rated_current_and_dark_without_forward_current() {
    assert_eq!(led_brightness(LED_RATED_CURRENT), 1.0);
    assert_eq!(led_brightness(0.0), 0.0);
    assert_eq!(led_brightness(-0.005), 0.0);
    assert_eq!(led_brightness(f64::NAN), 0.0);
}

#[test]
fn brightness_follows_the_logarithm_between_the_floor_and_saturation() {
    let half = 1.0 + 0.2 * 0.5_f64.ln();
    assert!((led_brightness(0.010) - half).abs() < 1e-12);
    assert_eq!(led_brightness(0.100), 1.0);
    assert_eq!(led_brightness(1e-5), 0.0);
}
