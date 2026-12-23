use super::*;

fn params() -> MosfetParams {
    MosfetParams {
        kp: 1e-3,
        vto: 1.0,
        lambda: 0.02,
        body_is: 1e-15,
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
fn cutoff_carries_no_channel_current() {
    let p = params();
    let channel = channel_forward(0.5, 2.0, p.kp, p.vto, p.lambda);
    assert_eq!(channel.id, 0.0);
    assert_eq!(channel.gm, 0.0);
    assert_eq!(channel.gds, 0.0);
}

#[test]
fn triode_follows_the_square_law() {
    let p = params();
    let channel = channel_forward(2.0, 0.5, p.kp, p.vto, 0.0);
    // vov = 1.0: id = kp * (vov*vds - vds^2/2).
    assert!((channel.id - 1e-3 * (1.0 * 0.5 - 0.125)).abs() < 1e-15, "{}", channel.id);
    assert!((channel.gm - 1e-3 * 0.5).abs() < 1e-15);
    assert!((channel.gds - 1e-3 * (1.0 - 0.5)).abs() < 1e-15);
}

#[test]
fn saturation_includes_channel_length_modulation() {
    let p = params();
    let channel = channel_forward(2.0, 3.0, p.kp, p.vto, p.lambda);
    let expected = 0.5 * 1e-3 * 1.0 * 1.0 * (1.0 + 0.02 * 3.0);
    assert!((channel.id - expected).abs() < 1e-15, "{}", channel.id);
    assert!((channel.gm - 1e-3 * 1.0 * 1.06).abs() < 1e-15);
    assert!((channel.gds - 0.5 * 1e-3 * 1.0 * 0.02).abs() < 1e-15);
}

#[test]
fn the_body_diode_conducts_from_source_to_drain() {
    let p = params();
    let mut off = p;
    off.body_is = 1e-12;
    // Source at 1 V, drain at 0 V, gate at 1 V: channel off, body diode forward.
    let drain = drain_current(MosfetPolarity::Nmos, &off, 0.0, 1.0, 1.0);
    let expected = -diode_current(off.body_is, 1.0, 1.0);
    assert!((drain - expected).abs() < 1e-9 * expected.abs(), "drain {drain} expected {expected}");
}

#[test]
fn reverse_vds_uses_the_reversed_channel() {
    let p = params();
    let (forward, _) = law(&p, p.vto, 3.1, 0.1);
    let (reverse, _) = law(&p, p.vto, 3.0, -0.1);
    let body_forward = diode_current(p.body_is, 1.0, -0.1);
    let body_reverse = diode_current(p.body_is, 1.0, 0.1);
    // The channel contribution is the forward channel with roles swapped;
    // only the tiny body diode differs.
    let expected_reverse = -(forward[0] - body_forward) - body_reverse;
    assert!((reverse[0] - expected_reverse).abs() < 1e-12, "{} against {expected_reverse}", reverse[0]);
}

#[test]
fn a_pmos_tangent_reproduces_its_physical_currents() {
    let mut p = params();
    p.vto = -1.0;
    let state = [3.0, 1.0];
    let tangent = tangent([1, 2, 3], MosfetPolarity::Pmos, &p, state);
    let (normalised, _) = law(&p, -p.vto, state[0], state[1]);
    let voltages = [-state[1], -state[0], 0.0];
    assert_tangent_matches(&tangent, voltages, normalised.map(|value| -value));
}

#[test]
fn a_pmos_mirrors_an_nmos_at_negated_voltages() {
    let p = params();
    let nmos = drain_current(MosfetPolarity::Nmos, &p, 2.0, 3.0, 0.0);
    let mut p_pmos = p;
    p_pmos.vto = -p.vto;
    let pmos = drain_current(MosfetPolarity::Pmos, &p_pmos, -2.0, -3.0, 0.0);
    assert!(nmos > 0.0);
    assert!((pmos + nmos).abs() < 1e-15, "pmos {pmos} against -nmos {nmos}");
}

#[test]
fn the_tangent_reproduces_the_current_at_its_own_state() {
    let p = params();
    let state = [3.0, 2.0];
    let tangent = tangent([1, 2, 3], MosfetPolarity::Nmos, &p, state);
    let (normalised, _) = law(&p, p.vto, state[0], state[1]);
    let voltages = [state[1], state[0], 0.0];
    assert_tangent_matches(&tangent, voltages, normalised);

    for (row, values) in tangent.g.iter().enumerate() {
        let row_sum: f64 = values.iter().sum();
        let col_sum: f64 = tangent.g.iter().map(|r| r[row]).sum();
        assert!(row_sum.abs() < 1e-9, "row {row} sum {row_sum}");
        assert!(col_sum.abs() < 1e-9, "col {row} sum {col_sum}");
    }
}

#[test]
fn the_channel_jacobian_agrees_with_a_finite_difference() {
    let p = params();
    let (vgs, vds) = (3.0, 1.0);
    let (_, g) = law(&p, p.vto, vgs, vds);
    let h = 1e-7;
    let (plus_vgs, _) = law(&p, p.vto, vgs + h, vds);
    let (minus_vgs, _) = law(&p, p.vto, vgs - h, vds);
    let (plus_vds, _) = law(&p, p.vto, vgs, vds + h);
    let (minus_vds, _) = law(&p, p.vto, vgs, vds - h);
    for (row, g_row) in g.iter().enumerate() {
        let d_vgs = (plus_vgs[row] - minus_vgs[row]) / (2.0 * h);
        let d_vds = (plus_vds[row] - minus_vds[row]) / (2.0 * h);
        // gate is vgs, drain and source share vds and vgs.
        assert!((g_row[0] - d_vds).abs() < 1e-6, "drain col row {row}: {} vs {d_vds}", g_row[0]);
        assert!((g_row[1] - d_vgs).abs() < 1e-6, "gate col row {row}: {} vs {d_vgs}", g_row[1]);
        assert!((g_row[2] + d_vgs + d_vds).abs() < 1e-6, "source col row {row}");
    }
}
