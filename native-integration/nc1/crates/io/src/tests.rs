#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::*;

const SAMPLE: &str = include_str!("../../../fixtures/analytic-angle.nc1");

fn row(face: &str, suffix: &str, x: f64, y: f64, radius: f64) -> String {
    format!(
        "  {face} {x:9.2}{suffix} {y:9.2} {radius:9.2} {:9.2} {:9.2} {:9.2} {:9.2}",
        0., 0., 0., 0.
    )
}
fn contour(block: &str, suffix: &str) -> String {
    format!(
        "{block}\n{}\n{}\n{}\n{}\n",
        row("u", suffix, 275., 20., -10.),
        row(" ", " ", 285., 30., 10.),
        row(" ", " ", 275., 40., 0.),
        row(" ", " ", 275., 20., 0.)
    )
}
fn with_block(block: &str) -> String {
    SAMPLE.replace("EN\n", &format!("{block}EN\n"))
}

#[test]
fn si_skip_is_explicit_and_preserves_records_without_skipping_other_blocks() {
    let row = "  v    85.830u    70.740    0.00   6rTEST-01";
    let source = with_block(&format!("SI\n{row}\n"));
    assert!(
        read_nc1(source.as_bytes())
            .unwrap_err()
            .message
            .contains("Skip SI")
    );
    let inspected = read_nc1_for_import(source.as_bytes(), true, false).unwrap();
    assert_eq!(
        inspected.machining,
        read_nc1(SAMPLE.as_bytes()).unwrap().machining
    );
    assert_eq!(inspected.skipped_si.len(), 1);
    assert_eq!(inspected.skipped_si[0].row, row);
    assert_eq!(
        source.lines().nth(inspected.skipped_si[0].line - 1),
        Some(row)
    );
    for invalid in [
        format!("SI\n{row}\nZZ\n"),
        "SI\n".into(),
        "SI\n  v\n".into(),
    ] {
        assert!(read_nc1_for_import(with_block(&invalid).as_bytes(), true, false).is_err());
    }
}

#[test]
fn reads_analytic_header_bo_comments_and_crlf() {
    let a = read_nc1(SAMPLE.as_bytes()).unwrap();
    let b = read_nc1(SAMPLE.replace('\n', "\r\n").as_bytes()).unwrap();
    assert_eq!(a, b);
    assert_eq!(a.header.length_mm, 350.);
    assert_eq!(a.header.shape, Shape::L);
    assert!(!a.geometry_verified);
    assert_eq!(a.comments.len(), 1);
    assert!(matches!(
        a.machining.first(),
        Some(Machining::BO {
            face: Face::U,
            x_mm: 275.,
            y_mm: 25.,
            diameter_mm: 18.,
            reference: Some(DimensionReference::O),
            ..
        })
    ));
}

#[test]
fn signed_arcs_angle_u_and_mode_specific_references_survive() {
    for suffix in [" ", "o"] {
        let text = with_block(&format!("{}{}", contour("AK", "o"), contour("IK", suffix)));
        let result = read_nc1(text.as_bytes()).unwrap();
        assert_eq!(result.machining.len(), 3);
        for record in result.machining.iter().skip(1) {
            let points = match record {
                Machining::AK { points, .. } | Machining::IK { points, .. } => points,
                _ => panic!("contour"),
            };
            assert_eq!(points.first().unwrap().x_mm, 275.); // No second L-X mirror.
            assert_eq!(points.first().unwrap().radius_mm, -10.);
            assert_eq!(points.get(1).unwrap().radius_mm, 10.);
            assert_eq!(points.last().unwrap().x_mm, 275.);
        }
    }
}

#[test]
fn unknown_or_unsupported_machining_is_never_dropped() {
    for block in ["SI\n", "PU\n", "ZZ\n", "AK\n", "BO\n", "IK\n", "ST\n"] {
        assert!(read_nc1(with_block(block).as_bytes()).is_err(), "{block}");
    }
    let valid = contour("AK", "o");
    for bad in [
        valid.replacen("     0.00", "     1.00", 1),
        valid.replacen("u ", "h ", 1),
        valid.replacen("o ", "v ", 1),
    ] {
        assert!(read_nc1(with_block(&bad).as_bytes()).is_err());
    }
    assert!(
        read_nc1(with_block(&format!("BO\n{}\n", row("v", "u", 30., 20., 18.))).as_bytes())
            .is_err()
    );
}

#[test]
fn structural_and_numeric_errors_are_rejected() {
    for bad in [
        SAMPLE.replace("EN\n", ""),
        format!("{SAMPLE}BO\n"),
        SAMPLE.repeat(2),
        SAMPLE.replace("350.00", "   NaN"),
        SAMPLE.replace("350.00", "   inf"),
        SAMPLE.replace("350.00", "  0.00"),
        SAMPLE.replace("  1\n", "  1.5\n"),
        SAMPLE.replace("  L\n", "  X\n"),
        SAMPLE.replace("  L\n", "  M\n"),
        SAMPLE.replace("** analytic", "**DSTV-UNKNOWN=1 analytic"),
        SAMPLE.replace("  G350", "\tG350"),
        SAMPLE.replace("  G350", "  G35é"),
        format!("{}\n{SAMPLE}", "x".repeat(81)),
    ] {
        assert!(read_nc1(bad.as_bytes()).is_err(), "accepted {bad:?}");
    }
    let error = read_nc1(with_block("ZZ\n").as_bytes()).unwrap_err();
    assert!(error.line > 25);
    assert!(error.to_string().contains("unsupported block"));
}

#[test]
fn tube_radius_metadata_is_explicit_and_consistent() {
    let tube = SAMPLE
        .replace("  L\n", "  M\n")
        .replace("       8.00", "      12.00");
    let tube = tube.replace("ST\n", "ST\n**DSTV-NC-VERSION-8-AUSSENRADIUS=12.00\n");
    // U face's tube reference is O too; same raw drill row is valid.
    let inspection = read_nc1(tube.as_bytes()).unwrap();
    assert_eq!(inspection.header.outside_radius_mm, Some(12.));
    for bad in [
        tube.replace("=12.00", "=9.00"),
        tube.replace("=12.00", "=NaN"),
        tube.replace("**DSTV-NC-VERSION-8-AUSSENRADIUS=12.00\n", ""),
        tube.replace(
            "=12.00\n",
            "=12.00\n**DSTV-NC-VERSION-8-AUSSENRADIUS=12.00\n",
        ),
        tube.replace("  M\n", "  L\n"),
    ] {
        assert!(read_nc1(bad.as_bytes()).is_err());
    }
}

#[test]
fn channel_header_and_all_drill_face_references_are_preserved() {
    let channel = SAMPLE.replace("  L\n", "  U\n");
    let bo = |face: &str, suffix: &str| {
        // Drilling has no contour/bevel columns.
        let full = row(face, suffix, 90., 30., 12.);
        format!("BO\n{}\n", full.get(..34).unwrap())
    };
    let channel = channel.replace(
        "EN\n",
        &format!("{}{}{}EN\n", bo("v", "u"), bo("o", "o"), bo("h", "s")),
    );
    let result = read_nc1(channel.as_bytes()).unwrap();
    assert_eq!(result.header.shape, Shape::U);
    assert_eq!(result.machining.len(), 4);
    for record in result.machining {
        assert!(matches!(record, Machining::BO { .. }));
    }
}

#[test]
fn standard_references_are_transverse_u_o_s_not_physical_face_links() {
    for suffix in ["u", "o", "s", " "] {
        let result = read_nc1(with_block(&contour("AK", suffix)).as_bytes()).unwrap();
        assert!(!result.geometry_verified);
    }
    for suffix in ["v", "h", "x"] {
        assert!(read_nc1(with_block(&contour("AK", suffix)).as_bytes()).is_err());
    }
}

#[test]
fn hostile_bytes_and_resource_caps_return_errors_without_panics() {
    for index in 0..SAMPLE.len() {
        for byte in [0, 9, 127, 255] {
            let mut bytes = SAMPLE.as_bytes().to_vec();
            bytes[index] = byte;
            assert!(std::panic::catch_unwind(|| read_nc1(&bytes)).is_ok());
        }
    }
    assert!(read_nc1(&vec![b' '; MAX_NC1_BYTES + 1]).is_err());
    assert!(read_nc1("\n".repeat(MAX_RECORDS + 1).as_bytes()).is_err());
}
