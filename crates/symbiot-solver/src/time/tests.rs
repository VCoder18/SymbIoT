use super::*;

#[test]
fn a_millisecond_is_one_million_nanoseconds() {
    assert_eq!(Time::from_seconds(1e-3).as_nanos(), 1_000_000);
}

#[test]
fn the_step_sizes_the_engine_uses_survive_the_round_trip() {
    // Every step in this crate is a whole number of nanoseconds,
    // so the integrator never sees a rounded `h` and the closed-form pins stay exact.
    for seconds in [1e-4, 1e-7, 1e-8, 1e-9] {
        let round_trip = Time::from_seconds(seconds).as_seconds();
        assert!(
            (round_trip - seconds).abs() <= seconds * 1e-15,
            "{} s came back as {} s",
            seconds,
            round_trip
        );
    }
}

#[test]
fn time_adds_and_orders() {
    let one = Time::from_seconds(1e-3);
    let two = Time::from_seconds(2e-3);
    assert_eq!(one + two, Time::from_seconds(3e-3));
    assert!(one < two);
    assert_eq!(Time::ZERO.as_nanos(), 0);
    assert_eq!(Time::ZERO.as_seconds(), 0.0);
}

#[test]
fn a_clock_subtracts_without_going_backwards() {
    let one = Time::from_seconds(1e-3);
    let two = Time::from_seconds(2e-3);
    assert_eq!(two - one, Time::from_seconds(1e-3));
    assert_eq!(one - two, Time::ZERO, "an instant behind the clock is no time away");
    assert_eq!(Time::from_nanos(1_500).as_nanos(), 1_500);
    assert_eq!(Time::from_nanos(1_500).as_seconds(), 1.5e-6);
}
