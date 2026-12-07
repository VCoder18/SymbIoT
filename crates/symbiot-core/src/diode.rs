//! The diode law, and the limiting that keeps a Newton step inside it.
//!
//! One exponential is the whole device: `i(v) = is * (exp(v / Vt) - 1)`
//! Taken natively, the first Newton step from 0V overshoots past every physical voltage, `exp` overflows to infinity, and the iteration turns its own answer into NaN.
//! `limit` is the standard remedy: it caps how far one step may move the junction voltage
//! so the iteration walks up the curve instead of jumping over it.

/// Therma voltage `kT/q` at 300K, in volts.
///
/// A constant, not a parameter: the diode model carries `is` and `n` only, and temperature is not simulated.
/// When it is, this becomes a field.
pub const THERMAL_VOLTAGE: f64 = 0.025_852;

/// `is * (exp(v / nVt) - 1)`, the current from `a` to `b`.
pub fn diode_current(is: f64, n: f64, v: f64) -> f64 {
    let vt = n * THERMAL_VOLTAGE;
    is * ((v / vt).exp() - 1.0)
}

/// `di/dv` at `v`: the conductance the next Newton step linearises around.
///
/// It is `i` shifted by `is`, so it never goes to zero for a finite `v`
/// but it underflows long before a real reverse bias ends, which is why the caller floors it.
pub fn diode_conductance(is: f64, n: f64, v: f64) -> f64 {
    let vt = n * THERMAL_VOLTAGE;
    is / vt * (v / vt).exp()
}

/// The voltage above which an unclamped step is meaningless.
///
/// at `vcrit` teh exponential has bent far enough that a step which ignores the curvature lands somewhere unphysical;
/// Every implementation since the original clamps there, so this is the same threshold `nVt * ln(nVt / (is * sqrt(2)))`.
pub fn diode_critical_voltage(is: f64, n: f64) -> f64 {
    let vt = n * THERMAL_VOLTAGE;
    vt * (vt / (std::f64::consts::SQRT_2 * is)).ln()
}

/// The junction voltage the next iteration may use, given where it is now.
///
/// A small move is returned untouched: below `vcrit` teh exponential is gentle enough that damping it would only slow convergence.
/// A large move is compressed logarithmically, which is what turns "0.137 V, then 0.2 V, then 0.3 V ..." into a walk up the curve.
pub fn diode_limit(is: f64, n: f64, v_old: f64, v_new: f64) -> f64 {
    let vt = n * THERMAL_VOLTAGE;
    if v_new <= diode_critical_voltage(is, n) || (v_new - v_old).abs() <= 2.0 * vt {
        return v_new;
    }
    if v_old > 0.0 {
        let argument = 1.0 + (v_new - v_old) / vt;
        if argument > 0.0 {
            v_old + vt * argument.ln()
        } else {
            diode_critical_voltage(is, n)
        }
    } else {
        vt * (v_new / vt).ln()
    }
}

#[cfg(test)]
mod tests;