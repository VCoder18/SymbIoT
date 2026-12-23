//! LED colour presets and the forward-current brightness readout.
//!
//! An LED is a diode whose saturation current is chosen so that the Shockley
//! law passes the rated current at the colour's typical forward voltage.
//! The ideality factor is the usual fit for an LED junction.

use serde::{Deserialize, Serialize};

use crate::diode::THERMAL_VOLTAGE;

/// Emission coefficient of the LED junction.
pub const LED_IDEALITY: f64 = 2.0;

/// Current at which each colour's forward voltage is quoted, and the current
/// that reads as full brightness.
pub const LED_RATED_CURRENT: f64 = 0.020;

/// Typical indicator colours, with forward voltages quoted at 20 mA.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LedColor {
    Red,
    Orange,
    Amber,
    Yellow,
    Green,
    Blue,
    White,
}

impl LedColor {
    /// Typical forward voltage in volts at [`LED_RATED_CURRENT`].
    pub fn forward_voltage(self) -> f64 {
        match self {
            LedColor::Red => 1.8,
            LedColor::Orange => 2.0,
            LedColor::Amber => 2.05,
            LedColor::Yellow => 2.0,
            LedColor::Green => 2.2,
            LedColor::Blue => 3.2,
            LedColor::White => 3.0,
        }
    }

    /// Saturation current that makes the Shockley law pass
    /// [`LED_RATED_CURRENT`] at [`forward_voltage`](Self::forward_voltage).
    pub fn saturation_current(self) -> f64 {
        let exponent = self.forward_voltage() / (LED_IDEALITY * THERMAL_VOLTAGE);
        LED_RATED_CURRENT / (exponent.exp() - 1.0)
    }
}

/// Relative light output for a forward current, from 0.0 (dark) to 1.0
/// (rated current and above).
///
/// The logarithmic curve keeps small currents visible as a real indicator
/// does; a linear ramp would look almost dark until it reached the rated
/// current. The lower clamp is the same curve's floor, and zero, negative and
/// NaN current read as dark.
pub fn led_brightness(current: f64) -> f64 {
    if current <= 0.0 || current.is_nan() {
        return 0.0;
    }
    (1.0 + 0.2 * (current / LED_RATED_CURRENT).ln()).clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests;
