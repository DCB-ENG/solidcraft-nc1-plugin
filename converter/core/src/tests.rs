#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::*;
fn options(mode: Mode) -> ExportOptions {
    ExportOptions {
        part_mark: "TEST_01".into(),
        grade: "C350".into(),
        quantity: 2,
        profile: "RHS150x100x6".into(),
        mode,
        orientation_confirmed: true,
    }
}

#[test]
fn many_angle_slots_retain_all_cuts_after_balanced_reconstruction() {
    let text = sample_step_for("EA", false).unwrap();
    let mut body = kernel::step_import(&text).unwrap().bodies.remove(0).body;
    // Six independently placed through-leg openings exercise several join
    // rounds, including an odd final piece. Alternate both cutting faces.
    let slots: Vec<_> = (0..6)
        .map(|i| angle_slots::EdgeSlot {
            face: if i % 2 == 0 { 'u' } else { 'v' },
            left_mm: 40.0 + i as f64 * 55.0,
            right_mm: 48.0 + i as f64 * 55.0,
            center_y_mm: 60.0,
            radius_mm: 4.0,
        })
        .collect();
    for slot in &slots {
        let tool = slot.cutter(90.0, 8.0, Vec3::ZERO, 1.0, 1.0).unwrap();
        body = kernel::boolean(&body, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    }
    let text = kernel::step_export(&[&body], "Independent six-slot angle").unwrap();
    let conversion = Conversion::from_step(&text, Orientation::default()).unwrap();
    let a = conversion.analyze_workshop().unwrap();
    assert_eq!(a.edge_slots.len(), slots.len());
    for slot in &slots {
        assert!(a.edge_slots.iter().any(|s| s.face == slot.face
            && (s.left_mm - slot.left_mm).abs() < 0.002
            && (s.right_mm - slot.right_mm).abs() < 0.002
            && (s.center_y_mm - slot.center_y_mm).abs() < 0.002
            && (s.radius_mm - slot.radius_mm).abs() < 0.002));
    }
    for mode in [Mode::Strict, Mode::Procam] {
        let mut request = options(mode);
        request.profile = a.suggested_profile.clone();
        let nc1 = conversion.export(&request).unwrap();
        assert_eq!(nc1.split("\r\n").filter(|s| *s == "AK").count(), 2);
    }
}

#[test]
fn rounded_angle_edge_slots_preserve_contours_and_u_mirroring() {
    let text = sample_step_for("UA_SLOTS", false).unwrap();
    let c = Conversion::from_step(&text, Orientation::default()).unwrap();
    let a = c.analyze_workshop().unwrap();
    assert_eq!(a.edge_slots.len(), 2);
    assert!(a.holes.is_empty());
    let u = a.ak_contours.iter().find(|c| c.face == 'u').unwrap();
    assert!(u.points_mm.iter().any(|p| (p[0] - 334.0).abs() < 0.002 && (p[1] - 55.0).abs() < 0.002));
    assert_eq!(u.radii_mm.iter().filter(|r| **r > 0.0).count(), 2);
    let reversed = Conversion::from_step(&text, Orientation { length_axis: Axis::NegX, up_axis: Axis::Z })
        .unwrap()
        .analyze_workshop()
        .unwrap();
    let u = reversed.ak_contours.iter().find(|c| c.face == 'u').unwrap();
    assert!(u.points_mm.iter().any(|p| (p[0] - 104.0).abs() < 0.002));
    for mode in [Mode::Strict, Mode::Procam] {
        let mut o = options(mode);
        o.profile = a.suggested_profile.clone();
        let nc1 = c.export_writer_parity(&o).unwrap();
        assert!(!nc1.contains("\r\nBO\r\n"));
        assert_eq!(nc1.split("\r\n").filter(|s| *s == "AK").count(), 2);
    }
    let extra = kernel::box_solid(Vec3::new(175.0, 70.0, -1.0), Vec3::new(185.0, 100.0, 11.0)).unwrap();
    let changed = kernel::boolean(&c.body, &extra, kernel::BoolOp::Cut).unwrap().unwrap();
    let altered = kernel::step_export(&[&changed], "Unknown rectangular notch beside recognised slots").unwrap();
    let changed = Conversion::from_step(&altered, Orientation::default()).unwrap();
    assert!(changed.analyze_workshop().is_err(), "Recognised slots must not hide an additional rectangular notch");
    let mut o = options(Mode::Strict);
    o.profile = a.suggested_profile;
    assert!(changed.export_writer_parity(&o).is_err());
}

#[test]
fn orientation_detection_verifies_z_length_angle_and_preserves_explicit_confirmation() {
    let original = kernel::step_import(&sample_step_for("UA", true).unwrap()).unwrap().bodies.remove(0).body;
    // Local length X -> world Z; local vertical Z -> world X.
    let rotated = kernel::transform_matrix(
        &original,
        [[0.0, 0.0, 1.0, 0.0], [0.0, -1.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
    )
    .unwrap();
    let step = kernel::step_export(&[&rotated], "Independent Z-length angle").unwrap();
    assert!(Conversion::from_step(&step, Orientation::default()).unwrap().analyze_workshop().is_err());
    let c = Conversion::from_step_detected(&step).unwrap();
    let a = c.analyze_workshop().unwrap();
    assert!(matches!(a.orientation.length_axis, Axis::Z));
    assert!(matches!(a.orientation.up_axis, Axis::X));
    assert!((a.length_mm - 450.0).abs() < 0.001);
    assert!((a.height_mm - 150.0).abs() < 0.001);
    assert!((a.holes.iter().find(|h| h.face == 'u').unwrap().x_mm - 280.0).abs() < 0.001);
    let mut o = options(Mode::Strict);
    o.profile = a.suggested_profile;
    o.orientation_confirmed = false;
    assert!(c.export_writer_parity(&o).is_err());
    o.orientation_confirmed = true;
    assert!(c.export_writer_parity(&o).is_ok());
}

#[test]
fn orientation_detection_never_accepts_unknown_cuts_assemblies_or_spline_records() {
    let stock = stock(100.0, 150.0, 6.0, 12.0, 350.0, 0.0, 0.0, 0.0).unwrap();
    let notch = kernel::box_solid(Vec3::new(90.0, -60.0, 40.0), Vec3::new(110.0, -40.0, 90.0)).unwrap();
    let modified = kernel::boolean(&stock, &notch, kernel::BoolOp::Cut).unwrap().unwrap();
    let step = kernel::step_export(&[&modified], "Independent notch").unwrap();
    let c = Conversion::from_step_detected(&step).unwrap();
    assert!(c.analyze_workshop().is_err());
    assert!(c.export_writer_parity(&options(Mode::Strict)).is_err());
    let assembly = kernel::step_export(&[&stock, &stock], "Independent assembly").unwrap();
    assert!(Conversion::from_step_detected(&assembly).is_err());
    let unsupported = "ISO-10303-21; B_SPLINE_SURFACE_WITH_KNOTS";
    assert!(Conversion::from_step_detected(unsupported).err().unwrap().contains("B_SPLINE_SURFACE"));
}

#[test]
fn plain_rounded_step_is_verified_and_exports_separate_modes() {
    let step = sample_step(false).unwrap();
    let c = Conversion::from_step(&step, Orientation::default()).unwrap();
    let a = c.analyze_workshop().unwrap();
    assert!((a.length_mm - 350.0).abs() < 1e-6);
    assert!((a.wall_mm - 6.0).abs() < 1e-6);
    assert!((a.outer_radius_mm - 12.0).abs() < 1e-6);
    assert!(a.holes.is_empty());
    let strict = c.export_writer_parity(&options(Mode::Strict)).unwrap();
    let compatibility = c.export_writer_parity(&options(Mode::Procam)).unwrap();
    assert_eq!(strict.split("\r\n").filter(|s| *s == "AK").count(), 1);
    assert_eq!(compatibility.split("\r\n").filter(|s| *s == "AK").count(), 4);
    assert!(strict.ends_with("EN") && !strict.ends_with("\n"));
    assert!(strict.contains("**DSTV-NC-VERSION-8-AUSSENRADIUS=12.00"));
}
#[test]
fn through_drill_is_two_wall_holes_with_unmirrored_opposite_y() {
    let step = sample_step(true).unwrap();
    let c = Conversion::from_step(&step, Orientation::default()).unwrap();
    let a = c.analyze_workshop().unwrap();
    assert_eq!(a.holes.len(), 2, "{a:?}");
    for hole in &a.holes {
        assert!((hole.x_mm - 100.0).abs() < 0.001 && (hole.y_mm - 90.0).abs() < 0.001 && (hole.diameter_mm - 18.0).abs() < 0.001);
    }
    assert!(a.holes.iter().any(|h| h.face == 'v') && a.holes.iter().any(|h| h.face == 'h'));
    assert!(c.export_writer_parity(&options(Mode::Strict)).unwrap().contains("\r\nBO\r\n"));
}
#[test]
fn stock_must_be_current_geometry_and_unknown_cuts_cannot_disappear() {
    let original = stock(100.0, 150.0, 6.0, 12.0, 350.0, 0.0, 0.0, 0.0).unwrap();
    let notch = kernel::box_solid(Vec3::new(90.0, -60.0, 40.0), Vec3::new(110.0, -40.0, 90.0)).unwrap();
    let modified = kernel::boolean(&original, &notch, kernel::BoolOp::Cut).unwrap().unwrap();
    let step = kernel::step_export(&[&modified], "Independent analytic notch").unwrap();
    let c = Conversion::from_step(&step, Orientation::default()).unwrap();
    assert!(c.analyze_workshop().is_err());
    assert!(c.export_writer_parity(&options(Mode::Strict)).is_err());
    let assembly = kernel::step_export(&[&original, &original], "Independent two-body fixture").unwrap();
    assert!(Conversion::from_step(&assembly, Orientation::default()).is_err());
}
#[test]
fn orientation_is_explicit_and_metadata_cannot_inject_records() {
    let step = sample_step(false).unwrap();
    let c = Conversion::from_step(&step, Orientation::default()).unwrap();
    let mut o = options(Mode::Strict);
    o.orientation_confirmed = false;
    assert!(c.export_writer_parity(&o).is_err());
    o.orientation_confirmed = true;
    o.grade = "C350\r\nBO".into();
    assert!(c.export_writer_parity(&o).is_err());
    o.grade = "C350".into();
    o.profile = "UB150x100x6".into();
    assert!(c.export_writer_parity(&o).is_err());
    o.profile = "RHS150x101x6".into();
    assert!(c.export_writer_parity(&o).is_err());
    assert!(Conversion::from_step(&step, Orientation { length_axis: Axis::X, up_axis: Axis::NegX }).is_err());
    let reversed = Conversion::from_step(&step, Orientation { length_axis: Axis::NegX, up_axis: Axis::Z }).unwrap();
    assert!((reversed.analyze_workshop().unwrap().length_mm - 350.0).abs() < 1e-6);
}

#[test]
fn sharp_shs_and_reoriented_drills_use_actual_geometry() {
    let shs = stock(60.0, 60.0, 4.0, 0.0, 400.0, 20.0, 30.0, 40.0).unwrap();
    let step = kernel::step_export(&[&shs], "Independent sharp SHS").unwrap();
    let a = Conversion::from_step(&step, Orientation::default()).unwrap().analyze_workshop().unwrap();
    assert_eq!(a.family, "SHS");
    assert_eq!(a.outer_radius_mm, 0.0);
    let drilled = sample_step(true).unwrap();
    let a = Conversion::from_step(&drilled, Orientation { length_axis: Axis::NegX, up_axis: Axis::Y })
        .unwrap()
        .analyze_workshop()
        .unwrap();
    assert_eq!(a.holes.len(), 2);
    assert!(
        a.holes.iter().all(|h| (h.x_mm - 250.0).abs() < 0.001 && (h.y_mm - 90.0).abs() < 0.001 && matches!(h.face, 'o' | 'u')),
        "{a:?}"
    );
}

#[test]
fn blind_holes_and_different_equal_volume_geometry_are_refused() {
    let original = stock(100.0, 150.0, 6.0, 12.0, 350.0, 0.0, 0.0, 0.0).unwrap();
    let blind = kernel::cylinder(Vec3::new(100.0, -51.0, 15.0), Vec3::Y, 9.0, 4.0).unwrap();
    let cut = kernel::boolean(&original, &blind, kernel::BoolOp::Cut).unwrap().unwrap();
    let step = kernel::step_export(&[&cut], "Independent blind hole").unwrap();
    assert!(Conversion::from_step(&step, Orientation::default()).unwrap().analyze_workshop().is_err());
    let make = |x| {
        let tool = kernel::cylinder(Vec3::new(x, -51.0, 15.0), Vec3::Y, 9.0, 102.0).unwrap();
        kernel::boolean(&original, &tool, kernel::BoolOp::Cut).unwrap().unwrap()
    };
    let (a, b) = (make(100.0), make(130.0));
    assert!((kernel::measure(&a).unwrap().volume - kernel::measure(&b).unwrap().volume).abs() < 0.01);
    assert!(super::verify::equivalent(&a, &b).is_err(), "equal volume and bounds cannot substitute for matching hole geometry");
}

#[test]
fn channels_and_angles_preserve_dimensions_rounding_and_all_working_faces() {
    for (family, h, w, t, web, root, toe, holes, ak) in [
        ("PFC", 160.0, 80.0, 10.0, 7.0, 12.0, 3.0, 3, 3),
        ("EA", 90.0, 90.0, 8.0, 8.0, 10.0, 3.0, 2, 2),
        ("UA", 150.0, 90.0, 10.0, 10.0, 12.0, 4.0, 2, 2),
    ] {
        for drilled in [false, true] {
            let step = sample_step_for(family, drilled).unwrap();
            let c = Conversion::from_step(&step, Orientation::default()).unwrap();
            let a = c.analyze_workshop().unwrap();
            assert_eq!(a.family, family);
            for (actual, expected) in [
                (a.height_mm, h),
                (a.width_mm, w),
                (a.wall_mm, t),
                (a.web_mm, web),
                (a.inner_radius_mm, root),
                (a.toe_radius_mm, toe),
            ] {
                assert!((actual - expected).abs() < 0.001, "{a:?}");
            }
            assert_eq!(a.holes.len(), if drilled { holes } else { 0 });
            let shape = if family == "PFC" { 'U' } else { 'L' };
            for mode in [Mode::Strict, Mode::Procam] {
                let mut o = options(mode);
                o.profile = a.suggested_profile.clone();
                let nc1 = c.export_writer_parity(&o).unwrap();
                assert!(nc1.contains(&format!("\r\n  {shape}\r\n")));
                assert_eq!(nc1.split("\r\n").filter(|line| *line == "AK").count(), ak);
                assert!(!nc1.contains("AUSSENRADIUS"));
            }
        }
    }
}

#[test]
fn angle_u_hole_mirrors_x_and_unequal_angle_keeps_ea_designation_override() {
    for (family, l) in [("EA", 400.0), ("UA", 450.0)] {
        let c = Conversion::from_step(&sample_step_for(family, true).unwrap(), Orientation::default()).unwrap();
        let a = c.analyze_workshop().unwrap();
        let u = a.holes.iter().find(|h| h.face == 'u').unwrap();
        assert!((u.x_mm - (l - 170.0)).abs() < 0.001);
        assert!((u.y_mm - 54.0).abs() < 0.001);
        assert!(a.working_faces.iter().find(|f| f.face == 'u').unwrap().x_reversed);
        let v = a.holes.iter().find(|h| h.face == 'v').unwrap();
        assert!((v.x_mm - 90.0).abs() < 0.001);
        if family == "UA" {
            let mut o = options(Mode::Strict);
            o.profile = "EA150x90x10".into();
            assert!(c.export_writer_parity(&o).is_ok());
        }
    }
}

#[test]
fn channel_flange_holes_have_separate_o_and_u_faces_and_distinct_thicknesses() {
    let c = Conversion::from_step(&sample_step_for("PFC", true).unwrap(), Orientation::default()).unwrap();
    let a = c.analyze_workshop().unwrap();
    for (face, x, y) in [('v', 90.0, 96.0), ('u', 170.0, 48.0), ('o', 270.0, 48.0)] {
        let hole = a.holes.iter().find(|h| h.face == face).unwrap();
        assert!((hole.x_mm - x).abs() < 0.001 && (hole.y_mm - y).abs() < 0.001);
    }
    assert_eq!(a.web_mm, 7.0);
    assert_eq!(a.wall_mm, 10.0);
    assert!(!a.working_faces.iter().find(|f| f.face == 'h').unwrap().machining);
}

#[test]
fn unsupported_channel_cuts_and_overlapping_toe_radii_cannot_disappear() {
    let original =
        open_profiles::make_stock("PFC", 80.0, 160.0, 10.0, 7.0, &[0.0, 0.0, 3.0, 12.0, 12.0, 3.0, 0.0, 0.0], 450.0, Vec3::ZERO)
            .unwrap();
    let notch = kernel::box_solid(Vec3::new(80.0, 45.0, 150.0), Vec3::new(110.0, 85.0, 165.0)).unwrap();
    let changed = kernel::boolean(&original, &notch, kernel::BoolOp::Cut).unwrap().unwrap();
    let step = kernel::step_export(&[&changed], "Independent channel edge notch").unwrap();
    assert!(Conversion::from_step(&step, Orientation::default()).unwrap().analyze_workshop().is_err());
    assert!(open_profiles::make_stock("EA", 75.0, 75.0, 4.6, 4.6, &[0.0, 0.0, 5.0, 8.0, 5.0, 0.0], 350.0, Vec3::ZERO).is_err());
}

#[test]
fn open_profile_origins_follow_reversed_members_and_both_heel_orientations() {
    for (family, length) in [("PFC", 450.0), ("EA", 400.0), ("UA", 450.0)] {
        let text = sample_step_for(family, true).unwrap();
        let a = Conversion::from_step(&text, Orientation { length_axis: Axis::NegX, up_axis: Axis::Z })
            .unwrap()
            .analyze_workshop()
            .unwrap();
        let v = a.holes.iter().find(|h| h.face == 'v').unwrap();
        assert!((v.x_mm - (length - 90.0)).abs() < 0.001);
        let u = a.holes.iter().find(|h| h.face == 'u').unwrap();
        assert!((u.x_mm - if family == "PFC" { length - 170.0 } else { 170.0 }).abs() < 0.001);
        assert_eq!(a.working_faces.iter().find(|f| f.face == 'v').unwrap().view, 'v');
        if family != "PFC" {
            assert!(a.working_faces.iter().find(|f| f.face == 'u').unwrap().origin.x.abs() < 0.001);
            let flipped = Conversion::from_step(&text, Orientation { length_axis: Axis::X, up_axis: Axis::NegZ })
                .unwrap()
                .analyze_workshop()
                .unwrap();
            assert_eq!(flipped.working_faces.iter().find(|f| f.face == 'u').unwrap().view, 'u');
            assert!((flipped.holes.iter().find(|h| h.face == 'u').unwrap().x_mm - (length - 170.0)).abs() < 0.001);
        }
    }
}
