//! Cycle-to-time conversion for an ATmega328P at 16 MHz.

use symbiot_solver::Time;

/// The ATmega328P clock rate on an Arduino Uno: 16 MHz.
pub const CPU_HZ: u64 = 16_000_000;

/// The nanosecond instant at the end of `cycles` CPU cycles.
///
/// One cycle is 62.5 ns, so odd counts land on the floor half-nanosecond.
/// The result saturates at `u64::MAX` ns.
pub fn time_of(cycles: u64) -> Time {
    let nanos = (u128::from(cycles) * 125) / 2;
    Time::from_nanos(nanos.min(u128::from(u64::MAX)) as u64)
}

/// The smallest CPU cycle count whose [`time_of`] reaches or passes `time`.
///
/// This is the ceiling of `time * 16 MHz / 1e9`; it satisfies
/// `cycles_to_reach(time_of(c)) == c` for every `c` below saturation.
pub fn cycles_to_reach(time: Time) -> u64 {
    let nanos = u128::from(time.as_nanos());
    let cycles = (nanos * 2).div_ceil(125);
    cycles.min(u128::from(u64::MAX)) as u64
}

#[cfg(test)]
mod tests;
