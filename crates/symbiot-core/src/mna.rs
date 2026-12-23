//! Modified nodal analysis: turn a netlist into a matrix and a right-hand side.

use crate::device::TerminalTangent;
use crate::error::SolveError;
use crate::linalg::{self, LinearSolver};
use crate::netlist::{Element, Netlist};

/// Solves the DC operating point with the default linear solver.
///
/// Node 0 is ground at 0 V. The result is indexed by net, followed by one branch
/// current per branch-carrying element in netlist order — positive from `a` to
/// `b` inside the element, so a source delivering power reads negative.
pub fn solve_dc(netlist: &Netlist) -> Result<Vec<f64>, SolveError> {
    let mut assembly = Assembly::default();
    assembly.refill(netlist)?;
    assembly.solve()
}

/// Solves the DC operating point with a caller-chosen linear solver.
///
/// Ground is the reference, not an equation, so its row is eliminated: the
/// matrix is one row shorter than the solution and every index shifts down by
/// one on the way in.
pub fn solve_dc_with(
    netlist: &Netlist,
    linear: &dyn LinearSolver,
) -> Result<Vec<f64>, SolveError> {
    netlist.validate()?;

    let mut assembly = Assembly::default();
    assembly.refill(netlist)?;
    let compact = linear
        .solve(&assembly.matrix, &assembly.rhs)
        .map_err(SolveError::into_solution_index)?;
    Ok(with_ground(compact))
}

/// The matrix and right-hand side of one circuit, owned so they can be refilled.
///
/// A run stamps the same circuit a thousand times. The allocation is not the
/// answer, so it is kept and zeroed instead of rebuilt, and the factorisation is
/// kept for as long as the stamped values are identical — which is every step of
/// a linear circuit at a fixed step size, and no iteration of a Newton loop that
/// is moving a junction.
#[derive(Debug, Default)]
pub struct Assembly {
    matrix: Vec<Vec<f64>>,
    rhs: Vec<f64>,
    /// The values `factor` was built from, or `None` when there is no factor.
    factored_from: Option<Vec<Vec<f64>>>,
    factor: Option<linalg::Factor>,
    #[cfg(test)]
    factorisations: usize,
}

impl Assembly {
    /// Empties and stamps `netlist`, growing the storage only when the width changes.
    ///
    /// Refuses what the matrix cannot hold: a diode, LED or transistor needs a
    /// tangent and a waveform needs a time, so either reaching here would be
    /// stamped as an open circuit or as a level and read back as an answer.
    pub fn refill(&mut self, netlist: &Netlist) -> Result<(), SolveError> {
        self.refill_with(netlist, None)
    }

    /// Refills a netlist whose three-terminal nonlinear elements are covered
    /// by `tangents`, one slot per element like history.
    ///
    /// Two-terminal tangents (diodes and LEDs) have already replaced their own
    /// slot with a resistor and current source, so either here is still refused.
    pub fn refill_linearised(
        &mut self,
        netlist: &Netlist,
        tangents: &[Option<TerminalTangent>],
    ) -> Result<(), SolveError> {
        self.refill_with(netlist, Some(tangents))
    }

    fn refill_with(
        &mut self,
        netlist: &Netlist,
        tangents: Option<&[Option<TerminalTangent>]>,
    ) -> Result<(), SolveError> {
        netlist.validate()?;

        for (index, element) in netlist.elements.iter().enumerate() {
            if matches!(element, Element::Diode { .. } | Element::Led { .. }) {
                return Err(SolveError::Nonlinear { element: index });
            }
            if matches!(element, Element::Bjt { .. } | Element::Mosfet { .. }) {
                let covered = tangents
                    .and_then(|stamps| stamps.get(index))
                    .is_some_and(Option::is_some);
                if !covered {
                    return Err(SolveError::Nonlinear { element: index });
                }
            }
            if element.waveform().is_some() {
                return Err(SolveError::TimeVarying { element: index });
            }
        }

        let size = netlist.num_nodes - 1 + netlist.num_branches();
        if self.matrix.len() != size {
            self.matrix = vec![vec![0.0_f64; size]; size];
            self.rhs = vec![0.0_f64; size];
            self.factored_from = None;
            self.factor = None;
        } else {
            for row in &mut self.matrix {
                row.fill(0.0);
            }
            self.rhs.fill(0.0);
        }

        stamp_admittances(netlist, &mut self.matrix);
        stamp_injections(netlist, &mut self.rhs);
        stamp_branches(netlist, &mut self.matrix, &mut self.rhs);
        if let Some(stamps) = tangents {
            for (index, element) in netlist.elements.iter().enumerate() {
                if matches!(element, Element::Bjt { .. } | Element::Mosfet { .. }) {
                    let tangent = stamps[index].as_ref().expect("checked above");
                    stamp_terminal_tangent(&mut self.matrix, &mut self.rhs, tangent);
                }
            }
        }

        Ok(())
    }

    /// Solves what `refill` stamped, with ground prepended.
    ///
    /// The factor is reused only when the stamped matrix is **identical** to the
    /// one it was built from. Comparing values is what makes the reuse safe with
    /// no invalidation rules: a diode's tangent changes per iteration, a shorter
    /// `dt` changes every companion, and both fail the comparison and refactor.
    pub fn solve(&mut self) -> Result<Vec<f64>, SolveError> {
        let current = self.factored_from.as_ref() == Some(&self.matrix);
        let compact = match self.factor.as_ref() {
            Some(factor) if current => factor.substitute(&self.rhs),
            _ => {
                let factor =
                    linalg::factor(&self.matrix).map_err(SolveError::into_solution_index)?;
                let x = factor.substitute(&self.rhs);
                self.factor = Some(factor);
                self.factored_from = Some(self.matrix.clone());
                #[cfg(test)]
                {
                    self.factorisations += 1;
                }
                x
            }
        };
        Ok(with_ground(compact))
    }

    #[cfg(test)]
    fn factorisations(&self) -> usize {
        self.factorisations
    }
}

/// The matrix row for a solution index. Ground has no row: `x[0]` is 0 V by
/// definition, so every other index moves down by one.
fn row_of(index: usize) -> Option<usize> {
    if index == 0 {
        None
    } else {
        Some(index - 1)
    }
}

/// The compact solution is the full one without its ground slot.
fn with_ground(compact: Vec<f64>) -> Vec<f64> {
    let mut full = Vec::with_capacity(compact.len() + 1);
    full.push(0.0);
    full.extend(compact);
    full
}

fn stamp_admittances(netlist: &Netlist, matrix: &mut [Vec<f64>]) {
    for element in &netlist.elements {
        if let Element::Resistor { a, b, r } = element {
            stamp_conductance(matrix, *a, *b, 1.0 / r);
        }
    }
}

fn stamp_injections(netlist: &Netlist, rhs: &mut [f64]) {
    for element in &netlist.elements {
        let Element::CurrentSource { a, b, i, .. } = element else {
            continue;
        };
        if let Some(row) = row_of(*a) {
            rhs[row] += *i;
        }
        if let Some(row) = row_of(*b) {
            rhs[row] -= *i;
        }
    }
}

fn stamp_terminal_tangent(
    matrix: &mut [Vec<f64>],
    rhs: &mut [f64],
    tangent: &TerminalTangent,
) {
    for (row_terminal, &node) in tangent.nodes.iter().enumerate() {
        let Some(row) = row_of(node) else {
            continue;
        };
        for (col_terminal, &other) in tangent.nodes.iter().enumerate() {
            if let Some(col) = row_of(other) {
                matrix[row][col] += tangent.g[row_terminal][col_terminal];
            }
        }
        rhs[row] += tangent.rhs[row_terminal];
    }
}

fn stamp_conductance(matrix: &mut [Vec<f64>], a: usize, b: usize, g: f64) {
    // Both diagonals rise by g and both off-diagonals fall by g.
    // A term whose nets include ground has no row to land in and drops out.
    for (net, other, sign) in [(a, a, 1.0), (b, b, 1.0), (a, b, -1.0), (b, a, -1.0)] {
        if let Some(row) = row_of(net) {
            if let Some(col) = row_of(other) {
                matrix[row][col] += sign * g;
            }
        }
    }
}

/// Adds one current unknown per branch-carrying element, in netlist order,
/// plus the constraint row that pins the voltage across it.
fn stamp_branches(netlist: &Netlist, matrix: &mut [Vec<f64>], rhs: &mut [f64]) {
    let mut ordinal = 0;
    for element in &netlist.elements {
        let Some(voltage) = element.branch_voltage() else {
            continue;
        };
        let (a, b) = element.nodes();
        // solution index `num_nodes + ordinal`; the matrix is one row shorter.
        let branch = netlist.num_nodes - 1 + ordinal;
        stamp_branch(matrix, rhs, a, b, branch, voltage);
        ordinal += 1;
    }
}

fn stamp_branch(
    matrix: &mut [Vec<f64>],
    rhs: &mut [f64],
    a: usize,
    b: usize,
    branch: usize,
    voltage: f64,
) {
    // The current leaves `a` through the element and enters `b`; the same two
    // entries read the node voltages back into the constraint row.
    for (net, sign) in [(a, 1.0), (b, -1.0)] {
        if let Some(row) = row_of(net) {
            matrix[row][branch] += sign;
            matrix[branch][row] += sign;
        }
    }
    rhs[branch] += voltage;
}

#[cfg(test)]
mod tests;