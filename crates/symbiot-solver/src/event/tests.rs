use super::*;

#[test]
fn a_rising_edge_is_only_rising() {
    let rising = Event::crosses(1, 2.5, Edge::Rising);
    assert!(rising.crossed(2.4, 2.5));
    assert!(!rising.crossed(2.5, 2.4));
    assert!(!rising.crossed(2.0, 2.4));
}

#[test]
fn a_level_met_exactly_does_not_cross_twice() {
    let rising = Event::crosses(1, 2.5, Edge::Rising);
    assert!(!rising.crossed(2.5, 2.5));
    assert!(!rising.crossed(2.6, 2.5));
}
