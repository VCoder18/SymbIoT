//! The shape a source follows in itme.

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

/// A periodic stimulus, evaluated at one instant.
///
/// Every variant swings between `-amplitude` and `+amplitude`, about zero,
/// and the source adds its own level to the result.
/// Keeping the centre on the source rather than in each variant is what makes a "a DC source" and "a source that swings" the same type with teh shape switched off
/// and it leaves no field dead: `v` is always the level, `amplitude` is always the swing.
///
/// So a square that goes 0 V -> 5 V is `v: 2.5, Square { amplitude: 2.5, ... }`,
/// not a source with two levels
///
/// `Copy` on purpose: a shape is a handful numbers, so an element that carries one can still be copied without allocating and the matcher stays free of borrows.
/// a piecewise-linear table would need a heap; it arrives when something asks for it, and it is an addition, not a change.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Waveform {
    /// `amplitude * sin(2*pi*frequency*t + phase)`.
    Sine {
        amplitude: f64,
        frequency: f64,
        phase: f64,
    },
    /// `+amplitude` for the first `duty` of each period, `-amplitude` for the rest.
    Square {
        amplitude: f64,
        frequency: f64,
        duty: f64,
    },
    /// A straight ramp: `-amplitude` at the start of each period, `+amplitude` at the halfway point, back to `-amplitude` one period later.
    Triangle {
        amplitude: f64,
        frequency: f64,
    },
    /// A trapezoid: `-amplitude` until `delay`, up over `rise`, hald at `+amplitude` for `width`, down over `fall`, then `-amplitude` until the period ends.
    Pulse {
        amplitude: f64,
        period: f64,
        delay: f64,
        rise: f64,
        width: f64,
        fall: f64,
    },
}

impl Waveform {
    /// The shape's value at `t` seconds, in `[-amplitude, +amplitude]`.
    pub fn value(&self, t: f64) -> f64 {
        match *self {
            Waveform::Sine {
                amplitude,
                frequency,
                phase,
            } => amplitude * (2.0 * PI * frequency * t + phase).sin(),
            Waveform::Square {
                amplitude,
                frequency,
                duty,
            } => {
                // `rem_euclid` so a negative instant has a period too: `%` would let the first half of a period be the wrong half.
                if (t * frequency).rem_euclid(1.0) < duty {
                    amplitude
                } else {
                    -amplitude
                }
            }
            Waveform::Triangle { 
                amplitude,
                frequency
            } => {
                let phase = (t * frequency).rem_euclid(1.0);
                let ramp = if phase < 0.5 {
                    4.0 * phase - 1.0
                } else {
                    3.0 - 4.0 * phase
                };
                ramp * amplitude
            }
            Waveform::Pulse {
                amplitude,
                period,
                delay,
                rise,
                width,
                fall,
            } => pulse_at(amplitude, delay, rise, fall, width, period, t)
        }
    }

    /// The first instant strictly after `after` at which the shape bends.
    ///
    /// A bend is where the step on one side is not the same step as the one on the other:
    /// a level change, a peak, the end of a ramp.
    /// A sine has none - it is smooth everywhere, and its resolution is the step size not a corner.
    ///
    /// Strictly after, so a caller that lands on each answer in turn never lands on the same corner twice.
    /// A corner it reached through this method is skipped exactly,
    /// because the answer and the next question are built from the same expression;
    /// an instant passed in from elsewhere taht falls within one float ulp of a corner may be treated as at it.
    pub fn next_corner_after(&self, after: f64) -> Option<f64> {
        if !self.is_valid() || !after.is_finite() {
            return None;
        }
        match *self {
            Waveform::Sine { .. } => None,
            Waveform::Square {
                frequency,
                duty,
                ..
            } => {
                let period = 1.0 / frequency;
                let start = (after / period).floor() * period;
                first_after(
                    after,
                    &[
                        start + duty * period,
                        start + period,
                        start + period + duty * period,
                    ]
                )
            }
            Waveform::Triangle { frequency, .. } => {
                let period = 1.0 / frequency;
                let start = (after / period).floor() * period;
                first_after(after, &[start + 0.5 * period, start + period])
            }
            Waveform::Pulse {
                period,
                delay,
                rise,
                width,
                fall,
                ..
            } => {
                if after < delay {
                    return Some(delay);
                }
                let start = delay + ((after - delay) / period).floor() * period;
                let hold = start + rise + width;
                first_after(
                    after,
                    &[
                        start + rise,
                        hold,
                        hold + fall,
                        start + period,
                    ]
                )
            }
        }
    }

    /// Whether every parameter can produce a finite valueat every instant.
    ///
    /// A zero frequency is rejected rather than read as "constant":
    /// a waveform that does not move is a DC source, and a triangle at 0 Hz would sit at `-amplitude` forever,
    /// which is nobody's intent.
    pub fn is_valid(&self) -> bool {
        match *self {
            Waveform::Sine {
                amplitude,
                frequency,
                phase,
            } => {
                amplitude.is_finite()
                    && frequency.is_finite()
                    && phase.is_finite()
                    && frequency > 0.0
            }
            Waveform::Square {
                amplitude,
                frequency,
                duty,
            } => {
                amplitude.is_finite()
                    && frequency.is_finite()        
                    && frequency > 0.0
                    && (0.0..=1.0).contains(&duty)
            }
            Waveform::Triangle {
                amplitude,
                frequency,
            } => {
                amplitude.is_finite()
                    && frequency.is_finite()
                    && frequency > 0.0
            }
            Waveform::Pulse {
                amplitude,
                period,
                delay,
                rise,
                width,
                fall,
            } => {
                // The three segments cannot overrun the period:
                // a shape longer than its own cycle owuld wrap and read the rise and fall.
                amplitude.is_finite()
                    && delay.is_finite()
                    && delay >= 0.0
                    && rise.is_finite()
                    && rise >= 0.0
                    && fall.is_finite()
                    && fall >= 0.0
                    && width.is_finite()
                    && width >= 0.0
                    && period.is_finite()
                    && period > 0.0
                    && rise + width + fall <= period
            }
        }
    }
}

/// The smallest candidate strictly after `after`, or `None` when every candidate has already been reached.
///
/// `total_cmp` rather than `<`: the candidates are floats the caller will land on,
/// so the order has to be a total order even if one of them is a NaN.
fn first_after(after: f64, candidates: &[f64]) -> Option<f64> {
    candidates
        .iter()
        .copied()
        .filter(|corner| *corner > after)
        .min_by(f64::total_cmp)
}

/// One trace of the trapezoid, split out so the match arm above stays readable.
fn pulse_at(
    amplitude: f64,
    delay: f64,
    rise: f64,
    fall: f64,
    width: f64,
    period: f64,
    t: f64
) -> f64 {
    let since = t - delay;
    if since < 0.0 {
        return -amplitude;
    }
    let cycle = since.rem_euclid(period);
    let high_to = rise + width;
    if rise > 0.0 && cycle < rise {
        // Rising: -A at `delay`, +A where the hold begins.
        amplitude * (-1.0 + 2.0 * cycle / rise)
    } else if cycle < high_to {
        amplitude
    } else if fall > 0.0 && cycle < high_to + fall {
        // Falling: +A at `delay`, +A where the hold begins.
        amplitude * (1.0 - 2.0 * (cycle - high_to) / fall)
    } else {
        -amplitude
    }
}

#[cfg(test)]
mod tests;