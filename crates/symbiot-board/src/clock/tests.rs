use super::*;

#[test]
fn sixteen_megahertz_is_sixty_two_and_a_half_nanoseconds_per_cycle() {
    assert_eq!(CPU_HZ, 16_000_000);
    assert_eq!(time_of(0), Time::ZERO);
    assert_eq!(time_of(1), Time::from_nanos(62));
    assert_eq!(time_of(2), Time::from_nanos(125));
    assert_eq!(time_of(16), Time::from_nanos(1000));
    assert_eq!(time_of(16_000), Time::from_nanos(1_000_000));
}

#[test]
fn cycles_to_reach_is_the_ceiling_of_the_cycle_time() {
    assert_eq!(cycles_to_reach(Time::ZERO), 0);
    assert_eq!(cycles_to_reach(Time::from_nanos(1)), 1);
    assert_eq!(cycles_to_reach(Time::from_nanos(62)), 1);
    assert_eq!(cycles_to_reach(Time::from_nanos(63)), 2);
    assert_eq!(cycles_to_reach(Time::from_nanos(1_000_000)), 16_000);
}

#[test]
fn reaching_the_time_of_a_cycle_returns_that_cycle() {
    for cycles in (0..=500).chain([16_000, 1_000_000, 1_000_000_000]) {
        assert_eq!(
            cycles_to_reach(time_of(cycles)),
            cycles,
            "round trip failed at cycle {cycles}"
        );
    }
}

#[test]
fn time_of_saturates_instead_of_wrapping() {
    assert_eq!(
        time_of(u64::MAX),
        Time::from_nanos(u64::MAX),
        "the nanosecond count saturates at u64::MAX"
    );
}
