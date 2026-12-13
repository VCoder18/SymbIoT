//! What a reactive element remembers between steps.

pub(crate) use symbiot_core::History;

/// One cold slot per element, in netlist order.
///
/// Elements that store nothing get a slot too, so a slot index is always an element index.
/// That costs one pair of zeroes per resistor and buys the loop no map lookup an no branch on "is this reactive".
pub fn cold(count: usize) -> Vec<History> {
    vec![History { q: 0.0, f: 0.0 }; count]
}
