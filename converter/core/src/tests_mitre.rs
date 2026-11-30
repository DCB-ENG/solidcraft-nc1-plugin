#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::*;
use mitre_geometry::{EndPlane, TOL};

fn end(x: f64, y: f64, z: f64) -> EndPlane {
    EndPlane { x_at_zero_mm: x, dx_dy: y, dx_dz: z }
}
fn stock(ends: [EndPlane; 2]) -> kernel::Body {
    mitre_geometry::stock(120.0, 220.0, 12.0, 8.0, 10.0, -60.0, 0.0, ends).unwrap()
}
fn shear_stock(length: f64, sy: f64, sz: f64) -> kernel::Body {
    let b = i_profiles::stock(120.0, 220.0, 12.0, 8.0, 10.0, length, Vec3::new(0.0, -60.0, 0.0)).unwrap();
    kernel::transform_matrix(&b, [[1.0, 0.0, 0.0, 0.0], [sy, 1.0, 0.0, 0.0], [sz, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]).unwrap()
}

#[test]
fn mitre_rational_bound_rejects_interior_error_with_unchanged_endpoints() {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let good = vec![[10.0, 0.0, 1.0], [10.0 * w, 10.0 * w, w], [0.0, 10.0, 1.0]];
    assert!(mitre_geometry::circle(&good, 10.0, TOL, &mut 262_144).is_ok());
    let mut reversed = good.clone();
    reversed.reverse();
    assert!(mitre_geometry::circle(&reversed, 10.0, TOL, &mut 262_144).unwrap().iter().all(|(_, s, _)| *s < 0.0));
    let mut bad = good;
    bad[1][0] += 0.2;
    assert!(mitre_geometry::circle(&bad, 10.0, TOL, &mut 262_144).is_err());
    assert!(mitre_geometry::circle(&bad, 10.0, TOL, &mut 1).is_err());
}

#[test]
fn mitre_loft_matches_independent_affine_stock_and_short_no_full_section() {
    for (length, sy, sz) in [
        (900.0, 0.0, 0.25),
        (450.0, -0.4, 0.0),
        (80.0, 0.0, 0.5),
        (450.0, 0.0, 1.0),
        (450.0, 0.0, -1.0),
        (450.0, 1.0, 0.0),
        (450.0, -1.0, 0.0),
        (900.0, 0.0, 65_f64.to_radians().tan()),
        (900.0, 0.0, -65_f64.to_radians().tan()),
        (900.0, 65_f64.to_radians().tan(), 0.0),
        (900.0, -65_f64.to_radians().tan(), 0.0),
    ] {
        let independent = shear_stock(length, sy, sz);
        let reconstructed = stock([end(0.0, sy, sz), end(length, sy, sz)]);
        println!("Independent affine vs loft: length={length}, y slope={sy}, z slope={sz}");
        verify::equivalent_mitre(&independent, &reconstructed).unwrap();
        assert!(verify::equivalent(&independent, &reconstructed).is_err());
    }
}

#[test]
fn mitre_whole_boundary_checks_both_different_cuts_and_rejects_changed_stock() {
    let ends = [end(80.0, 0.0, -0.25), end(800.0, 0.0, 0.4)];
    let b = stock(ends);
    verify::equivalent_mitre(&b, &b).unwrap();
    let shifted = stock([ends[0], end(800.05, 0.0, 0.4)]);
    assert!(verify::equivalent_mitre(&b, &shifted).is_err());
    let wrong_root = mitre_geometry::stock(120.0, 220.0, 12.0, 8.0, 10.1, -60.0, 0.0, ends).unwrap();
    assert!(verify::equivalent_mitre(&b, &wrong_root).is_err());
    assert!(
        mitre_geometry::stock(120.0, 220.0, 12.0, 8.0, 10.0, -60.0, 0.0, [end(100.0, 0.0, 1.0), end(200.0, 0.0, -1.0)]).is_err()
    );
    assert!(stock(ends).validity().is_empty());
    let mixed = stock([end(80.0, 0.0, -0.25), end(800.0, -0.4, 0.0)]);
    let c = Conversion {
        body: mixed,
        name: "Different simple cut views at the two ends".into(),
        orientation: Orientation::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
        verification: VerificationOptions::default(),
    };
    c.export(&options()).unwrap();
    assert!(end(0.0, 0.25, 0.25).plane().is_ok());
    assert!(end(0.0, 65.01_f64.to_radians().tan(), 0.0).plane().is_err());
}

#[test]
fn mitre_unbounded_boolean_approximation_cannot_pass_even_self_comparison() {
    let b = i_profiles::stock(120.0, 220.0, 12.0, 8.0, 10.0, 900.0, Vec3::new(0.0, -60.0, 0.0)).unwrap();
    let a = end(80.0, 0.0, -0.25).plane().unwrap();
    let z = end(800.0, 0.0, 0.4).plane().unwrap();
    let b = kernel::half_space(&b, &a, true).unwrap().0.unwrap();
    let b = kernel::half_space(&b, &z, false).unwrap().0.unwrap();
    let result = verify::equivalent_mitre(&b, &b);
    println!("Pinned Boolean accuracy gate: {result:?}");
    assert!(result.is_err(), "Analytic support/curve disagreement must fail even on identical bodies");
}

fn options() -> ExportOptions {
    ExportOptions {
        part_mark: "MITRE_TEST".into(),
        grade: "TEST_ONLY".into(),
        quantity: 1,
        profile: "I220x120x12x8".into(),
        mode: Mode::Strict,
        orientation_confirmed: true,
    }
}

#[test]
fn mitre_recognition_and_decoded_output_preserve_both_ends_and_the_common_datum() {
    for (length, sy, sz) in [(900.0, 0.0, 0.25), (450.0, -0.4, 0.0), (80.0, 0.0, 0.5)] {
        let c = Conversion {
            body: shear_stock(length, sy, sz),
            name: "Independent affine fixture".into(),
            orientation: Orientation::default(),
            source_frame: None,
            sampling: Default::default(),
            sampled_splines: false,
            verification: VerificationOptions::default(),
        };
        let a = c.analyze().unwrap();
        assert_eq!(a.family, "I");
        let m = a.mitres.as_ref().unwrap();
        assert!((m.minimum_generator_length_mm - length).abs() < 0.002);
        assert!((a.length_mm - (length + sy.abs() * 120.0 + sz.abs() * 220.0)).abs() < 0.002);
        for mode in [Mode::Strict, Mode::Procam] {
            let mut o = options();
            o.mode = mode;
            let text = c.export(&o).unwrap();
            assert!(!text.contains("\r\nAK\r\n"));
            let rows: Vec<_> = text.split("\r\n").collect();
            assert_eq!(rows[9], "  I");
            assert!((rows[18].trim().parse::<f64>().unwrap() + sz.atan().to_degrees()).abs() < 0.001);
            let shifted = text.replacen(rows[10], &format!("{:11.2}", a.length_mm + 0.1), 1);
            assert!(mitre_geometry::verify_output(&c.body, &a, &shifted).is_err());
        }
    }
    for (w, h, tf, tw, r, name) in [(149.0, 298.0, 8.0, 5.5, 13.0, "310UB32.0"), (203.0, 203.0, 11.0, 7.3, 11.4, "200UC46.2")] {
        let b = i_profiles::stock(w, h, tf, tw, r, 450.0, Vec3::new(0.0, -w / 2.0, 0.0)).unwrap();
        let b = kernel::transform_matrix(
            &b,
            [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.25, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        )
        .unwrap();
        let c = Conversion {
            body: b,
            name: "Nominal I fixture with independently sheared ends".into(),
            orientation: Orientation::default(),
            source_frame: None,
            sampling: Default::default(),
            sampled_splines: false,
            verification: VerificationOptions::default(),
        };
        assert_eq!(c.analyze().unwrap().suggested_profile, name);
        let mut o = options();
        o.profile = name.into();
        c.export(&o).unwrap();
    }
}

#[test]
fn mitre_step_representation_and_holes_are_checked_before_output() {
    let ends = [end(55.0, 0.0, -0.25), end(440.0, 0.0, 0.1)];
    // Sharp I roots keep this browser STEP fixture fully analytic plane surfaces.
    let mut b = mitre_geometry::stock(120.0, 220.0, 12.0, 8.0, 0.0, -60.0, 0.0, ends).unwrap();
    for (base, axis, r, depth) in [
        (Vec3::new(120.0, -5.0, 85.0), Vec3::Y, 7.0, 10.0),
        (Vec3::new(220.0, 39.0, -1.0), Vec3::Z, 6.0, 14.0),
        (Vec3::new(330.0, -38.0, 207.0), Vec3::Z, 5.0, 14.0),
    ] {
        let tool = kernel::cylinder(base, axis, r, depth).unwrap();
        b = kernel::boolean(&b, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    }
    let step = kernel::step_export(&[&b], "Independent sharp-root two-end mitre").unwrap();
    let c = Conversion::from_step_detected(&step).unwrap();
    let a = c.analyze().unwrap();
    assert!(a.mitres.is_some());
    assert_eq!(a.holes.len(), 3);
    for mode in [Mode::Strict, Mode::Procam] {
        let mut o = options();
        o.mode = mode;
        let nc = c.export(&o).unwrap();
        assert_eq!(nc.matches("\r\nBO\r\n").count(), 1);
    }
    let rev = Conversion::from_step(&step, Orientation { length_axis: Axis::NegX, up_axis: Axis::Z }).unwrap();
    assert_eq!(rev.analyze().unwrap().holes.len(), 3);
    rev.export(&options()).unwrap();
    // Outer web entrance circle clears the start by 0.1 mm, but the cut
    // penetrates the drill at the far wall. Full-cylinder clearance must fail.
    let b = mitre_geometry::stock(120.0, 220.0, 12.0, 8.0, 0.0, -60.0, 0.0, [end(55.0, 0.4, 0.0), end(440.0, 0.0, 0.0)]).unwrap();
    let tool = kernel::cylinder(Vec3::new(60.5, -5.0, 85.0), Vec3::Y, 7.0, 10.0).unwrap();
    let b = kernel::boolean(&b, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    let c = Conversion {
        body: b,
        name: "Partial drill at a mitred end".into(),
        orientation: Orientation::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
        verification: VerificationOptions::default(),
    };
    assert!(c.export(&options()).is_err());
}

fn residual_stock(height: f64) -> kernel::Body {
    let b = i_profiles::stock(120.0, 220.0, 12.0, 8.0, 0.0, 1200.0, Vec3::new(0.0, -60.0, 0.0)).unwrap();
    let slope = 60_f64.to_radians().tan();
    let cut = end(-height * slope, 0.0, slope).plane().unwrap();
    kernel::half_space(&b, &cut, true).unwrap().0.unwrap()
}

#[test]
fn mitre_residual_facet_is_verified_larger_refused_and_compound_preserved() {
    let b = residual_stock(0.01);
    let c = Conversion {
        body: b,
        name: "Independent planar 60-degree cut with square residual".into(),
        orientation: Orientation::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
        verification: VerificationOptions::default(),
    };
    let a = c.analyze().unwrap();
    assert!((a.mitres.as_ref().unwrap().angles_deg[0] + 60.0).abs() < 1e-8);
    c.export(&options()).unwrap();
    let bad = Conversion {
        body: residual_stock(0.04),
        name: "Excessive residual".into(),
        orientation: Orientation::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
        verification: VerificationOptions::default(),
    };
    assert!(bad.export(&options()).is_err());
    let compound = Conversion {
        body: shear_stock(900.0, 0.01, 1.7320508075688772),
        name: "Real compound".into(),
        orientation: Orientation::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
        verification: VerificationOptions::default(),
    };
    assert!(compound.analyze().unwrap().mitres.unwrap().compound_ends.iter().all(|v| *v));
    compound.export(&options()).unwrap();
    let tiny = Conversion {
        body: shear_stock(900.0, 1e-7, 1.7320508075688772),
        name: "Bounded numerical cross tilt".into(),
        orientation: Orientation::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
        verification: VerificationOptions::default(),
    };
    tiny.export(&options()).unwrap();
}

#[test]
fn mitre_spline_step_passes_both_modes_reversal_and_actual_rounded_output() {
    let step = include_str!("../../examples/mitre_spline_60.step");
    for orientation in [Orientation::default(), Orientation { length_axis: Axis::NegX, up_axis: Axis::Z }] {
        let c = Conversion::from_step(step, orientation).unwrap();
        let a = c.analyze().unwrap();
        assert!((a.inner_radius_mm - 10.0).abs() < 0.002);
        assert!((a.mitres.as_ref().unwrap().angles_deg[0].abs() - 60.0).abs() < 1e-8);
        for mode in [Mode::Strict, Mode::Procam] {
            let mut o = options();
            o.mode = mode;
            let text = c.export(&o).unwrap();
            assert!(!text.contains("\r\nAK\r\n"));
            let rows: Vec<_> = text.split("\r\n").collect();
            assert!(mitre_geometry::verify_output(&c.body, &a, &text.replacen(rows[18], "    -59.900", 1)).is_err());
        }
    }
}

#[test]
fn adjustable_mitre_tolerance_is_bounded_typed_and_not_global() {
    assert_eq!(serde_json::from_str::<VerificationOptions>("{}").unwrap().mitre_tolerance_mm, 0.02);
    assert!(serde_json::from_str::<VerificationOptions>(r#"{"unknown":1}"#).is_err());
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0, 0.0, 0.0019, 1.0001] {
        assert!(VerificationOptions::new(value).is_err());
        assert!(
            Conversion::from_step_with_verification(
                "not STEP",
                Orientation::default(),
                VerificationOptions { mitre_tolerance_mm: value }
            )
            .err()
            .unwrap()
            .contains("tolerance")
        );
    }
    assert!(VerificationOptions::new(0.002).is_ok());
    assert!(VerificationOptions::new(1.0).is_ok());
    let ends = [end(80.0, 0.0, -0.25), end(800.0, 0.0, 0.4)];
    let a = stock(ends);
    let b = stock([ends[0], end(800.05, 0.0, 0.4)]);
    assert!(verify::equivalent_mitre_with_tolerance(&a, &b, 0.02).is_err());
    verify::equivalent_mitre_with_tolerance(&a, &b, 0.1).unwrap();
    assert!(verify::equivalent_mitre_with_tolerance(&a, &b, 0.02).is_err());
}

#[test]
fn adjustable_tolerance_rechecks_rounded_output_and_records_the_selected_value() {
    let original = i_profiles::stock(120.0, 220.0, 12.0, 8.0, 10.0, 900.0, Vec3::new(0.0, -60.0, 0.0)).unwrap();
    let a = end(80.0, 0.0, -0.25).plane().unwrap();
    let z = end(800.0, 0.0, 0.4).plane().unwrap();
    let b = kernel::half_space(&original, &a, true).unwrap().0.unwrap();
    let b = kernel::half_space(&b, &z, false).unwrap().0.unwrap();
    let mut c = Conversion {
        body: b,
        name: "Independent traced intersection".into(),
        orientation: Orientation::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
        verification: VerificationOptions::default(),
    };
    assert!(c.export(&options()).is_err());
    c.verification = VerificationOptions::new(0.5).unwrap();
    let analysis = c.analyze().unwrap();
    assert_eq!(analysis.mitres.as_ref().unwrap().comparison_mm, 0.5);
    for mode in [Mode::Strict, Mode::Procam] {
        let mut o = options();
        o.mode = mode;
        let text = c.export(&o).unwrap();
        assert!(text.contains("**MITRE-COMPARISON-TOLERANCE-MM=0.5"));
        let no_record = text.replace("**MITRE-COMPARISON-TOLERANCE-MM=0.5\r\n", "");
        assert!(mitre_geometry::verify_output(&c.body, &analysis, &no_record).is_err());
        let rows: Vec<_> = text.split("\r\n").collect();
        let changed = text.replacen(rows[10], &format!("{:11.2}", analysis.length_mm + 2.0), 1);
        assert!(mitre_geometry::verify_output(&c.body, &analysis, &changed).is_err());
    }
    c.verification = VerificationOptions::default();
    assert!(c.analyze().is_err());
}

#[test]
fn adjustable_mitre_tolerance_preserves_square_bytes_and_unknown_cut_rejection() {
    let step = sample_step_for("RHS", true).unwrap();
    let default = Conversion::from_step(&step, Orientation::default()).unwrap();
    let custom =
        Conversion::from_step_with_verification(&step, Orientation::default(), VerificationOptions::new(1.0).unwrap()).unwrap();
    let mut o = options();
    o.profile = default.analyze().unwrap().suggested_profile;
    assert!(custom.analyze().unwrap().mitres.is_none());
    for mode in [Mode::Strict, Mode::Procam] {
        o.mode = mode;
        assert_eq!(default.export(&o).unwrap(), custom.export(&o).unwrap());
    }
    let member = stock([end(80.0, 0.0, -0.25), end(800.0, 0.0, 0.4)]);
    let notch = kernel::box_solid(Vec3::new(400.0, 40.0, 210.0), Vec3::new(420.0, 61.0, 221.0)).unwrap();
    let changed = kernel::boolean(&member, &notch, kernel::BoolOp::Cut).unwrap().unwrap();
    let unsupported = Conversion {
        body: changed,
        name: "Unknown cope remains unsupported".into(),
        orientation: Orientation::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
        verification: VerificationOptions::new(1.0).unwrap(),
    };
    assert!(unsupported.export(&options()).is_err());
}

#[test]
fn imported_i_root_trim_allowance_preserves_tight_stock_planes_and_rounded_output() {
    let ends = [end(80.0, 0.0, -0.25), end(800.0, 0.0, 0.4)];
    let tool = kernel::cylinder(Vec3::new(400.0, -5.0, 85.0), Vec3::Y, 7.0, 10.0).unwrap();
    let drilled = |body: kernel::Body| kernel::boolean(&body, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    let original = drilled(i_profiles::stock(120.0, 220.0, 12.0, 8.0, 10.0, 900.0, Vec3::new(0.0, -60.0, 0.0)).unwrap());
    let cut = kernel::half_space(&original, &ends[0].plane().unwrap(), true).unwrap().0.unwrap();
    let cut = kernel::half_space(&cut, &ends[1].plane().unwrap(), false).unwrap().0.unwrap();
    // An independent Boolean trace exported as STEP reproduces approximate end
    // trim curves without borrowing the user's private beam as a fixture.
    let step = kernel::step_export(&[&cut], "Independent imported root trim").unwrap();
    let c = Conversion::from_step(&step, Orientation::default()).unwrap();
    let a = c.analyze().unwrap();
    assert_eq!(a.holes.len(), 1);
    let info = a.mitres.as_ref().unwrap();
    let root = info.root_trim.as_ref().expect("Approximate source trim needs a recorded allowance");
    assert_eq!(info.comparison_mm, 0.02);
    assert_eq!(root.allowance_mm, 0.5);
    assert!(root.maximum_bound_mm > 0.02 && root.maximum_bound_mm <= 0.5);
    assert!(verify::equivalent_mitre(&c.body, &drilled(stock(ends))).is_err());
    let wrong_root = drilled(mitre_geometry::stock(120.0, 220.0, 12.0, 8.0, 10.1, -60.0, 0.0, ends).unwrap());
    let roots = [[14.0, 22.0, 10.0], [14.0, 198.0, 10.0], [-14.0, 198.0, 10.0], [-14.0, 22.0, 10.0]];
    assert!(verify::equivalent_i_mitre(&c.body, &wrong_root, 0.02, ends, roots).is_err());
    let shifted = drilled(stock([ends[0], end(800.05, 0.0, 0.4)]));
    assert!(verify::equivalent_i_mitre(&c.body, &shifted, 0.02, ends, roots).is_err());
    for mode in [Mode::Strict, Mode::Procam] {
        let mut o = options();
        o.mode = mode;
        let text = c.export(&o).unwrap();
        assert!(text.contains("**I-ROOT-TRIM-ALLOWANCE-MM=0.5\r\n"));
        assert!(!text.contains("**MITRE-COMPARISON-TOLERANCE-MM="));
        let no_record = text.replace("**I-ROOT-TRIM-ALLOWANCE-MM=0.5\r\n", "");
        assert!(mitre_geometry::verify_output(&c.body, &a, &no_record).is_err());
        let changed_drill = text.replace("     14.00", "     14.10");
        assert_ne!(changed_drill, text);
        assert!(mitre_geometry::verify_output(&c.body, &a, &changed_drill).is_err());
        let rows: Vec<_> = text.split("\r\n").collect();
        for (i, value) in [(10, a.length_mm + 0.05), (15, a.inner_radius_mm + 0.1), (18, info.angles_deg[0] + 0.1)] {
            let changed = text.replacen(rows[i], &format!("{value:11.3}"), 1);
            assert!(mitre_geometry::verify_output(&c.body, &a, &changed).is_err(), "Tampered header field {i}");
        }
    }
}
