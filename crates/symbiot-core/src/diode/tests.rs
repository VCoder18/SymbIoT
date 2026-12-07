use super::*;

const IS: f64 = 1e-12;
const N: f64 = 1.0;

#[test]
fn a_diode_at_zero_volts_carries_no_current() {
    assert_eq!(diode_current(IS, N, 0.0), 0.0);
}

#[test]
fn the_conductance_at_zero_volts_is_is_over_vt() {
    let expected = IS / THERMAL_VOLTAGE;
    assert!((diode_conductance(IS, N, 0.0) - expected).abs() < expected * 1e-12);
}

#[test]
fn a_reverse_bias_larger_than_a_few_vt_undershoots_the_saturation_current() {
    // `exp` cannot go below zero, so the current approaches `-is` and stops.
    let v = -10.0;
    let i = diode_current(IS, N, v);
    assert!((-IS..0.0).contains(&i), "{i}");
}

#[test]
fn a_step_smaller_than_two_vt_is_not_limited() {
    let v_old = 0.5;
    let v_new = v_old + 1.5 * THERMAL_VOLTAGE;
    assert_eq!(diode_limit(IS, N, v_old, v_new), v_new);
}

#[test]
fn a_step_from_rest_lands_below_the_critical_voltage() {
    // This is the step that would otherwise be 5 V, or infinity.
    let limited = diode_limit(IS, N, 0.0, 5.0);
    let critical = diode_critical_voltage(IS, N);
    assert!(limited < critical, "{limited} against {critical}");
    assert!(diode_current(IS, N, limited).is_finite());
}

#[test]
fn a_forward_step_from_a_positive_voltage_is_compressed_too() {
    let v_old = 0.55;
    let limited = diode_limit(IS, N, v_old, 1.0);
    assert!(limited > v_old, "{limited} did not advance");
    assert!(limited < 0.7, "{limited} did not advance far enough to be useful");
}
