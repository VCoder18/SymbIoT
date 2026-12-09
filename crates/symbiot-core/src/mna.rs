//! Modified nodal analysis: turn a netlist into a matrix and a right-hand side.

use crate::error::SolveError;
use crate::linalg::{DenseSolver, LinearSolver};
use crate::netlist::{Element, Netlist};

/// Solves the DC operating point with the default linear solver.
///
/// Node 0 is ground at 0 V. The result is indexed by net, followed by one branch
/// current per branch-carrying element in netlist order — positive from `a` to
/// `b` inside the element, so a source delivering power reads negative.
pub fn solve_dc(netlist: &Netlist) -> Result<Vec<f64>, SolveError> {
    solve_dc_with(netlist, &DenseSolver)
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

    // Neither a diode nor a waveform source has a value the matrix can hold at the point of stamping:
    // a diode needs a tangent at a junction voltage, and a waveform needs a time.
    // Stamping nothing would read as an open circuit or as the source's level and return a number that looks like an answer,
    // so the linear path refuses both and the caller supplies the missing dimension
    // a linearised diode, or an instant from `Netlist::at`
    for (index, element) in netlist.elements.iter().enumerate() {
        if matches!(element, Element::Diode { .. }) {
            return Err(SolveError::Nonlinear { element: index });
        }
        if element.waveform().is_some() {
            return Err(SolveError::TimeVarying { element: index });
        }
    }

    let size = netlist.num_nodes - 1 + netlist.num_branches();
    let mut matrix = vec![vec![0.0_f64; size]; size];
    let mut rhs = vec![0.0_f64; size];

    stamp_admittances(netlist, &mut matrix);
    stamp_injections(netlist, &mut rhs);
    stamp_branches(netlist, &mut matrix, &mut rhs);

    let compact = linear
        .solve(&matrix, &rhs)
        .map_err(SolveError::into_solution_index)?;
    Ok(with_ground(compact))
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