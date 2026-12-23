//! The MOSFET: level-1 square-law channel with a body diode.
//!
//! Bulk is tied to the source, so the device has three terminals and the body
//! diode sits between source and drain. The law is written in the NMOS
//! orientation and the polarity sign maps NMOS and PMOS onto it.

use serde::{Deserialize, Serialize};

use crate::device::{TerminalTangent, GMIN};
use crate::diode::{diode_conductance, diode_current};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MosfetPolarity {
    Nmos,
    Pmos,
}

impl MosfetPolarity {
    /// +1 for NMOS, -1 for PMOS: normalised voltage `v_n = sign * v`.
    pub fn sign(self) -> f64 {
        match self {
            MosfetPolarity::Nmos => 1.0,
            MosfetPolarity::Pmos => -1.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MosfetParams {
    pub kp: f64,
    /// Signed threshold voltage, SPICE style: positive NMOS, negative PMOS.
    pub vto: f64,
    pub lambda: f64,
    /// Saturation current of the source–drain body diode.
    pub body_is: f64,
}

impl MosfetParams {
    pub fn is_valid(&self) -> bool {
        [self.kp, self.vto, self.lambda, self.body_is]
            .iter()
            .all(|value| value.is_finite())
            && self.kp > 0.0
            && self.lambda >= 0.0
            && self.body_is > 0.0
    }
}

struct Channel {
    id: f64,
    gm: f64,
    gds: f64,
}

/// Forward-orientation square law: `u = vgs`, `w = vds`, both normalised.
fn channel_forward(u: f64, w: f64, kp: f64, vto: f64, lambda: f64) -> Channel {
    let vov = u - vto;
    if vov <= 0.0 {
        return Channel {
            id: 0.0,
            gm: 0.0,
            gds: 0.0,
        };
    }
    if w < vov {
        Channel {
            id: kp * (vov * w - 0.5 * w * w),
            gm: kp * w,
            gds: kp * (vov - w),
        }
    } else {
        let half_k = 0.5 * kp * vov * vov;
        Channel {
            id: half_k * (1.0 + lambda * w),
            gm: kp * vov * (1.0 + lambda * w),
            gds: half_k * lambda,
        }
    }
}

/// Normalised terminal currents `[drain, gate, source]` and their Jacobian
/// against normalised terminal voltages `[drain, gate, source]`.
fn law(params: &MosfetParams, vto_n: f64, vgs: f64, vds: f64) -> ([f64; 3], [[f64; 3]; 3]) {
    let (kp, lambda, body_is) = (params.kp, params.lambda, params.body_is);

    let mut g = [[0.0; 3]; 3];
    let id;

    if vds >= 0.0 {
        let channel = channel_forward(vgs, vds, kp, vto_n, lambda);
        id = channel.id;
        g[0] = [channel.gds, channel.gm, -(channel.gm + channel.gds)];
        g[2] = [-channel.gds, -channel.gm, channel.gm + channel.gds];
    } else {
        // Reverse mode: swap drain and source roles so the channel is symmetric.
        let reversed = channel_forward(vgs - vds, -vds, kp, vto_n, lambda);
        id = -reversed.id;
        g[0] = [
            reversed.gm + reversed.gds,
            -reversed.gm,
            -reversed.gds,
        ];
        g[2] = [
            -(reversed.gm + reversed.gds),
            reversed.gm,
            reversed.gds,
        ];
    }

    // Normalised body diode: anode at source, cathode at drain, so its
    // forward voltage is v_source - v_drain = -vds.
    let body_voltage = -vds;
    let body_current = diode_current(body_is, 1.0, body_voltage);
    let body_conductance = diode_conductance(body_is, 1.0, body_voltage) + GMIN;
    g[0][0] += body_conductance;
    g[0][2] -= body_conductance;
    g[2][0] -= body_conductance;
    g[2][2] += body_conductance;

    let drain = id - body_current;
    let source = -drain;
    ([drain, 0.0, source], g)
}

/// Linearises the MOSFET at `state = [vgs_n, vds_n]`.
pub(crate) fn tangent(
    nodes: [usize; 3],
    polarity: MosfetPolarity,
    params: &MosfetParams,
    state: [f64; 2],
) -> TerminalTangent {
    let sign = polarity.sign();
    let [vgs, vds] = state;
    let (currents, g) = law(params, sign * params.vto, vgs, vds);

    // Source at zero normalised volts fixes drain and gate from the state.
    let v_normalised = [vds, vgs, 0.0];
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

/// Drain current reported at a solved instant, positive into the drain.
pub(crate) fn drain_current(
    polarity: MosfetPolarity,
    params: &MosfetParams,
    drain: f64,
    gate: f64,
    source: f64,
) -> f64 {
    let sign = polarity.sign();
    let vgs = sign * (gate - source);
    let vds = sign * (drain - source);
    let (currents, _) = law(params, sign * params.vto, vgs, vds);
    sign * currents[0]
}

#[cfg(test)]
mod tests;
