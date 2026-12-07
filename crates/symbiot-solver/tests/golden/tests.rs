use crate::{judge, methods, Case, CASES};

#[test]
fn every_case_matches_its_reference_within_its_bound() {
    for name in CASES {
        let case = Case::load(name);
        for (label, method) in methods() {
            let Some(bound) = case.tolerance.get(label) else {
                continue;
            };
            let (measured, reference, relative) = judge(&case, method);
            assert!(
                relative <= *bound,
                "{} / {label}: {measured:.6} against {reference:.6}, relative error \
                 {relative:.3e} over the {bound:.1e} bound\n  {}",
                case.name,
                case.note,
            );
        }
    }
}

#[test]
fn the_error_table_prints() {
    // `cargo test -p symbiot-solver --test golden -- --nocapture`
    println!(
        "\n{:<12} {:<15} {:>13} {:>13} {:>10} {:>8}",
        "case", "method", "measured", "reference", "rel error", "bound"
    );
    for name in CASES {
        let case = Case::load(name);
        for (label, method) in methods() {
            let (measured, reference, relative) = judge(&case, method);
            let bound = match case.tolerance.get(label) {
                Some(bound) => format!("{bound:.1e}"),
                None => "reported".to_string(),
            };
            println!(
                "{:<12} {:<15} {:>13.6} {:>13.6} {:>10.2e} {:>8}",
                case.name, label, measured, reference, relative, bound
            );
        }
    }
}