use super::*;

fn params() -> BjtParams {
    BjtParams {
        is: 1e-12,
        beta_f: 100.0,
        beta_r: 2.0,
        early_voltage: 80.0,
    }
}

fn assert_tangent_matches(
    tangent: &TerminalTangent,
    voltages: [f64; 3],
    expected: [f64; 3],
) {
    for (row, (expected_current, g_row)) in expected.iter().zip(tangent.g).enumerate() {
        let linear: f64 = g_row.iter().zip(voltages).map(|(g, v)| g * v).sum::<f64>()
            - tangent.rhs[row];
        assert!(
            (linear - expected_current).abs() < 1e-12,
            "row {row}: linear {linear} law {expected_current}"
        );
    }
}

#[test]
fn forward_active_currents_match_the_ebers_moll_law() {
    let p = params();
    let vbe = 0.6;
    let vbc = -4.0;
    let (currents, _) = law(&p, vbe, vbc);

    let i_f = diode_current(p.is, 1.0, vbe);
    let i_r = diode_current(p.is, 1.0, vbc);
    let early = 1.0 + (vbe - vbc) / p.early_voltage;
    let expected_ic = (i_f - i_r) * early - i_r / p.beta_r;
    let expected_ib = i_f / p.beta_f + i_r / p.beta_r;

    assert!((currents[0] - expected_ic).abs() < 1e-12, "ic = {}", currents[0]);
    assert!((currents[1] - expected_ib).abs() < 1e-12, "ib = {}", currents[1]);
    assert!((currents[2] + expected_ic + expected_ib).abs() < 1e-15);
    assert!((currents[0] + currents[1] + currents[2]).abs() < 1e-15);
}

#[test]
fn the_terminal_jacobian_has_zero_row_and_column_sums() {
    let p = params();
    let (_, g) = law(&p, 0.65, -3.0);
    for (row, values) in g.iter().enumerate() {
        let row_sum: f64 = values.iter().sum();
        assert!(row_sum.abs() < 1e-12, "row {row} sum {row_sum}");
    }
    for col in 0..3 {
        let col_sum: f64 = g.iter().map(|row| row[col]).sum();
        assert!(col_sum.abs() < 1e-9, "col {col} sum {col_sum}");
    }
}

#[test]
fn the_tangent_reproduces_the_current_at_its_own_state() {
    let p = params();
    let state = [0.62, -2.5];
    let tangent = tangent([1, 2, 3], BjtPolarity::Npn, &p, state);
    let (normalised, _) = law(&p, state[0], state[1]);

    // Reconstruct the physical operating point: emitter 0, base vbe,
    // collector vbe - vbc.
    let voltages = [state[0] - state[1], state[0], 0.0];
    assert_tangent_matches(&tangent, voltages, normalised);
}

#[test]
fn a_pnp_tangent_reproduces_its_physical_currents() {
    let p = params();
    let state = [0.62, -2.5];
    let tangent = tangent([1, 2, 3], BjtPolarity::Pnp, &p, state);
    let (normalised, _) = law(&p, state[0], state[1]);
    let voltages = [-(state[0] - state[1]), -state[0], 0.0];
    assert_tangent_matches(&tangent, voltages, normalised.map(|value| -value));
}

#[test]
fn a_pnp_mirrors_an_npn_at_negated_voltages() {
    let p = params();
    let npn = collector_current(BjtPolarity::Npn, &p, 5.0, 0.6, 0.0);
    let pnp = collector_current(BjtPolarity::Pnp, &p, -5.0, -0.6, 0.0);
    assert!(npn > 0.0, "npn ic = {npn}");
    assert!((pnp + npn).abs() < 1e-15, "pnp {pnp} against -npn {npn}");
}

#[test]
fn swapping_collector_and_emitter_swaps_the_terminal_currents() {
    let mut p = params();
    p.early_voltage = 1e12;
    let (normal, _) = law(&p, -4.0, 0.6);
    let mut swapped = p;
    swapped.beta_f = p.beta_r;
    swapped.beta_r = p.beta_f;
    let (mirrored, _) = law(&swapped, 0.6, -4.0);
    // Swapping junctions and betas turns the collector into the emitter.
    assert!((normal[2] - mirrored[0]).abs() < 1e-12, "{} against {}", normal[2], mirrored[0]);
    assert!((normal[0] - mirrored[2]).abs() < 1e-12, "{} against {}", normal[0], mirrored[2]);
    assert!((normal[1] - mirrored[1]).abs() < 1e-12, "{} against {}", normal[1], mirrored[1]);
}

#[test]
fn the_jacobian_agrees_with_a_finite_difference() {
    let p = params();
    let vbe = 0.6;
    let vbc = -3.0;
    let (_, g) = law(&p, vbe, vbc);
    let h = 1e-7;
    let (plus_be, _) = law(&p, vbe + h, vbc);
    let (minus_be, _) = law(&p, vbe - h, vbc);
    let (plus_bc, _) = law(&p, vbe, vbc + h);
    let (minus_bc, _) = law(&p, vbe, vbc - h);

    let d_be: Vec<f64> = (0..3).map(|k| (plus_be[k] - minus_be[k]) / (2.0 * h)).collect();
    let d_bc: Vec<f64> = (0..3).map(|k| (plus_bc[k] - minus_bc[k]) / (2.0 * h)).collect();
    // Terminal columns: collector changes vbc only, base changes both,
    // emitter changes vbe only.
    for (row, g_row) in g.iter().enumerate() {
        assert!((g_row[0] + d_bc[row]).abs() < 1e-6, "col c row {row}");
        assert!((g_row[1] - (d_be[row] + d_bc[row])).abs() < 1e-6, "col b row {row}");
        assert!((g_row[2] + d_be[row]).abs() < 1e-6, "col e row {row}");
    }
}
