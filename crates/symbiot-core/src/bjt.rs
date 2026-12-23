//! The bipolar junction transistor: Ebers–Moll transport with Early effect.
//!
//! The law is written in the NPN orientation and the polarity sign scales
//! voltages and currents, so NPN and PNP share one set of equations and one
//! Jacobian.

use serde::{Deserialize, Serialize};

use crate::device::{TerminalTangent, GMIN};
use crate::diode::{diode_conductance, diode_current};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BjtPolarity {
    Npn,
    Pnp,
}

impl BjtPolarity {
    /// +1 for NPN, -1 for PNP: normalised voltage `v_n = sign * v`.
    pub fn sign(self) -> f64 {
        match self {
            BjtPolarity::Npn => 1.0,
            BjtPolarity::Pnp => -1.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BjtParams {
    pub is: f64,
    pub beta_f: f64,
    pub beta_r: f64,
    pub early_voltage: f64,
}

impl BjtParams {
    pub fn is_valid(&self) -> bool {
        [self.is, self.beta_f, self.beta_r, self.early_voltage]
            .iter()
            .all(|value| value.is_finite())
            && self.is > 0.0
            && self.beta_f > 0.0
            && self.beta_r > 0.0
            && self.early_voltage > 0.0
    }
}

/// Normalised terminal currents `[collector, base, emitter]` and their
/// Jacobian against normalised terminal voltages `[collector, base, emitter]`.
fn law(params: &BjtParams, vbe: f64, vbc: f64) -> ([f64; 3], [[f64; 3]; 3]) {
    let (is, beta_f, beta_r, early_voltage) =
        (params.is, params.beta_f, params.beta_r, params.early_voltage);
    let i_f = diode_current(is, 1.0, vbe);
    let i_r = diode_current(is, 1.0, vbc);
    // The floor is added to the tangent only; the offset current below still
    // uses the true law, so it cancels at the fixed point like the diode's.
    let g_f = diode_conductance(is, 1.0, vbe) + GMIN;
    let g_r = diode_conductance(is, 1.0, vbc) + GMIN;

    let ict = i_f - i_r;
    let early = 1.0 + (vbe - vbc) / early_voltage;
    let ic = ict * early - i_r / beta_r;
    let ib = i_f / beta_f + i_r / beta_r;
    let ie = -(ic + ib);

    let dic_dbe = g_f * early + ict / early_voltage;
    let dic_dbc = -g_r * early - ict / early_voltage - g_r / beta_r;
    let dib_dbe = g_f / beta_f;
    let dib_dbc = g_r / beta_r;

    // vbe = vb - ve and vbc = vb - vc turn the two junction partials into
    // the three terminal rows; row sums and column sums are zero.
    let g = [
        [-dic_dbc, dic_dbe + dic_dbc, -dic_dbe],
        [-dib_dbc, dib_dbe + dib_dbc, -dib_dbe],
        [
            dic_dbc + dib_dbc,
            -(dic_dbe + dic_dbc + dib_dbe + dib_dbc),
            dic_dbe + dib_dbe,
        ],
    ];
    ([ic, ib, ie], g)
}

/// Linearises the BJT at `state = [vbe_n, vbc_n]`.
pub(crate) fn tangent(
    nodes: [usize; 3],
    polarity: BjtPolarity,
    params: &BjtParams,
    state: [f64; 2],
) -> TerminalTangent {
    let sign = polarity.sign();
    let [vbe, vbc] = state;
    let (currents, g) = law(params, vbe, vbc);

    // Emitter at zero normalised volts fixes the other two from the junctions.
    let v_normalised = [vbe - vbc, vbe, 0.0];
    let mut physical_currents = [0.0; 3];
    let mut physical_voltages = [0.0; 3];
    for k in 0..3 {
        physical_currents[k] = sign * currents[k];
        physical_voltages[k] = sign * v_normalised[k];
    }
    let mut rhs = [0.0; 3];
    for (row, value) in rhs.iter_mut().enumerate() {
        *value = (0..3).map(|col| g[row][col] * physical_voltages[col]).sum::<f64>()
            - physical_currents[row];
    }
    TerminalTangent {
        nodes,
        g,
        rhs,
    }
}

/// Collector current reported at a solved instant, positive into the collector.
pub(crate) fn collector_current(
    polarity: BjtPolarity,
    params: &BjtParams,
    collector: f64,
    base: f64,
    emitter: f64,
) -> f64 {
    let sign = polarity.sign();
    let vbe = sign * (base - emitter);
    let vbc = sign * (base - collector);
    let (currents, _) = law(params, vbe, vbc);
    sign * currents[0]
}

#[cfg(test)]
mod tests;
