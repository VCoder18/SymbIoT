//! Dense linear solve.

use crate::error::SolveError;

/// Pivots at or below this magnitude are treated as zero.
///
/// The threshold is absolute, not relative to the column scale, so a circuit
/// whose conductances are all far below 1e-12 S (tens of GΩ) is reported as
/// singular even though it is solvable. Deliberately unchanged here; making it
/// relative is a numerics change and belongs with P2.
const PIVOT_EPSILON: f64 = 1e-12;

/// The seam between assembling a circuit and solving the matrix it produced.
///
/// A solver reports `Singular` with a matrix row index.
/// The caller translates it to a solution index, because the matrix has no ground row.
pub trait LinearSolver {
    /// Solves `matrix * x = rhs`. Both arguments are read, not consumed, so a
    /// caller that wants to keep its assembly can.
    fn solve(&self, matrix: &[Vec<f64>], rhs: &[f64]) -> Result<Vec<f64>, SolveError>;
}

/// The reference implementation: dense Gaussian elimination with partial pivoting.
///
/// The trait is the seam for a caller that brings its own solver, and this is the
/// implementation the product paths use.
pub struct DenseSolver;

impl LinearSolver for DenseSolver {
    fn solve(&self, matrix: &[Vec<f64>], rhs: &[f64]) -> Result<Vec<f64>, SolveError> {
        Ok(factor(matrix)?.substitute(rhs))
    }
}

/// One elimination, kept: the reduced matrix and the row order it ended in.
///
/// Only the lower triangle's multipliers and the upper triangle's entries are
/// stored, so one factor can serve any number of right-hand sides — which is
/// what a time step with a fixed `dt` and no diode is.
#[derive(Debug)]
pub(crate) struct Factor {
    lu: Vec<Vec<f64>>,
    /// `perm[position]` is the row of the original matrix that sat there after
    /// the swaps. Substitution applies the same order to the right-hand side.
    perm: Vec<usize>,
}

/// Eliminates `matrix` once. Partial pivoting, same threshold as before.
pub(crate) fn factor(matrix: &[Vec<f64>]) -> Result<Factor, SolveError> {
    let n = matrix.len();
    let mut lu = matrix.to_vec();
    let mut perm: Vec<usize> = (0..n).collect();

    for col in 0..n {
        let mut pivot = col;
        let mut max = lu[col][col].abs();
        for (r, row) in lu.iter().enumerate().take(n).skip(col + 1) {
            if row[col].abs() > max {
                max = row[col].abs();
                pivot = r;
            }
        }
        if max < PIVOT_EPSILON {
            return Err(SolveError::Singular { index: col });
        }
        if pivot != col {
            lu.swap(col, pivot);
            perm.swap(col, pivot);
        }

        let pv = lu[col][col];
        for r in (col + 1)..n {
            let multiplier = lu[r][col] / pv;
            // The multiplier goes back into the slot it was read from.
            // `row[col] - multiplier * pv` is near zero, not exactly zero, and a
            // forward substitution that read that residue instead of the
            // multiplier would be wrong by an epsilon the back substitution
            // then multiplies.
            lu[r][col] = multiplier;
            let (head, tail) = lu.split_at_mut(r);
            let pivot_row = &head[col];
            for (v, p) in tail[0][(col + 1)..]
                .iter_mut()
                .zip(&pivot_row[(col + 1)..])
            {
                *v -= multiplier * p;
            }
        }
    }

    Ok(Factor { lu, perm })
}

impl Factor {
    /// Solves with the stored elimination for a new right-hand side.
    pub(crate) fn substitute(&self, rhs: &[f64]) -> Vec<f64> {
        let n = self.lu.len();
        let mut b: Vec<f64> = (0..n).map(|row| rhs[self.perm[row]]).collect();

        for col in 0..n {
            for r in (col + 1)..n {
                b[r] -= self.lu[r][col] * b[col];
            }
        }

        let mut x = vec![0.0_f64; n];
        for i in (0..n).rev() {
            let mut sum = b[i];
            for (j, value) in x.iter().enumerate().take(n).skip(i + 1) {
                sum -= self.lu[i][j] * value;
            }
            x[i] = sum / self.lu[i][i];
        }
        x
    }
}
