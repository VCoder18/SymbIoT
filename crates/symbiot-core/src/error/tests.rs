use super::*;

#[test]
fn a_convergence_failure_names_the_offending_node_and_iteration() {
    let error = SolveError::NoConvergence {
        node: Some(2),
        iteration: 100,
    };
    assert_eq!(
        error.to_string(),
        "the iteration did not converge at node 2 after 100 iterations"
    );
}

#[test]
fn a_convergence_failure_without_a_pass_names_no_node() {
    let error = SolveError::NoConvergence {
        node: None,
        iteration: 0,
    };
    assert_eq!(
        error.to_string(),
        "the iteration did not converge after 0 iterations"
    );
}
