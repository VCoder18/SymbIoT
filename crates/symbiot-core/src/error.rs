/// A failure the solver reports instead of panicking or returning NaN.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SolveError {
    NoGround,
    /// `element` names a net outside `0..num_nodes`; stamping it would panic.
    NodeOutOfRange { element: usize, node: usize },
    /// Zero or non-finite resistance has no conductance, and stamping it would
    /// return NaN as if it were an answer.
    ShortCircuit { element: usize },
    /// No usable pivot at `index`: a net is floating, or two sources disagree.
    /// Indices below `num_nodes` are nets; the rest are branch currents.
    Singular { index: usize },
    /// `dt` must be positive and finite for the companion model to exist.
    InvalidTimestep,
    /// A diode, LED or transistor reached a linear solve without a tangent.
    /// It has no fixed circumstance, so stamping it would mean silently
    /// treating it as open.
    Nonlinear { element: usize },
    /// A device parameter is not a positive finite number.
    InvalidModel { element: usize },
    /// A source still carrying a waveform reached a solve that has no time.
    /// Its value belongs to an isntant nobody chose,
    /// so stamping it would answer for a time that was never named.
    TimeVarying { element: usize },
    /// The iteration moved on for its whole budget without settling.
    /// `node` is the non-ground net whose solved voltage moved most on the
    /// last pass (`None` when no pass ran or there is no non-ground net);
    /// `iteration` is how many passes ran.
    NoConvergence { node: Option<usize>, iteration: usize },
}

impl SolveError {
    /// The matrix is the solution vector without ground's row, so matrix row `r`
    /// names solution index `r + 1`. Only `Singular` carries a row number.
    pub(crate) fn into_solution_index(self) -> Self {
        match self {
            SolveError::Singular { index } => SolveError::Singular { index: index + 1 },
            other => other,
        }
    }
}

impl std::fmt::Display for SolveError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SolveError::NoGround => write!(f, "no ground node: the circuit is empty"),
            SolveError::NodeOutOfRange { element, node } => write!(
                f,
                "element {element} connects to node {node}, which does not exist"
            ),
            SolveError::ShortCircuit { element } => {
                write!(f, "element {element} has zero or non-finite resistance")
            }
            SolveError::Singular { index } => write!(
                f,
                "singular matrix at index {index}: a node is floating or a source is shorted"
            ),
            SolveError::InvalidTimestep => {
                write!(f, "timestep must be a positive finite number")
            }
                        SolveError::Nonlinear { element } => write!(
                f,
                "element {element} is nonlinear: solve the operating point with Newton, not MNA"
            ),
            SolveError::InvalidModel { element } => write!(
                f,
                "element {element} has a model parameter that is not positive and finite"
            ),
            SolveError::TimeVarying { element } => write!(
                f,
                "element {element} has a waveform: evaluate the circuit at an instant with Netlist::at(t)` first"
            ),
            SolveError::NoConvergence {
                node: Some(node),
                iteration,
            } => write!(
                f,
                "the iteration did not converge at node {node} after {iteration} iterations"
            ),
            SolveError::NoConvergence {
                node: None,
                iteration,
            } => write!(
                f,
                "the iteration did not converge after {iteration} iterations"
            ),
        }
    }
}

impl std::error::Error for SolveError {}

#[cfg(test)]
mod tests;
