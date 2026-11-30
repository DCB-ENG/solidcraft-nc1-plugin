#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::*;
fn fixture() -> kernel::Body {
    let stock = stock(100.0, 150.0, 6.0, 12.0, 520.0, 80.0, 0.0, 0.0).unwrap();
    // Independent exact affine construction, avoiding the pinned Boolean
    // intersection's unbounded curve approximations on rounded tube corners.
    kernel::transform_matrix(&stock, [[1.0, 0.0, 0.0, 0.0], [0.5, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
        .unwrap()
}
fn conversion(body: kernel::Body) -> Conversion {
    Conversion {
        body,
        name: "independent profiled tube".into(),
        orientation: Orientation::default(),
        verification: VerificationOptions::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
    }
}
fn options() -> ExportOptions {
    ExportOptions {
        part_mark: "TUBE_TEST".into(),
        grade: "TEST_ONLY".into(),
        quantity: 1,
        profile: "RHS150x100x6".into(),
        mode: Mode::Procam,
        orientation_confirmed: true,
    }
}
#[test]
fn tube_projected_ends_keep_four_physical_faces_radius_and_coordinates() {
    let c = conversion(fixture());
    let a = c.analyze().unwrap();
    assert_eq!(a.family, "RHS");
    assert_eq!(a.ak_contours.len(), 4);
    assert!((a.length_mm - 570.0).abs() < 0.003);
    assert!((a.outer_radius_mm - 12.0).abs() < 0.002);
    for contour in &a.ak_contours {
        assert_eq!(contour.points_mm.first(), contour.points_mm.last());
    }
    let text = c.export(&options()).unwrap();
    let dense = coordinate_mapping::write(&a, &options()).unwrap();
    let compact = tube_profiles::compact_planar_ends(&a).unwrap();
    tube_profiles::verify_standard_output(&compact, &text).unwrap();
    assert!(text.len() < dense.len());
    assert_eq!(dense.split("\r\nAK").next(), text.split("\r\nAK").next());
    for (full, short) in a.ak_contours.iter().zip(&compact.ak_contours) {
        let extents = |points: &[[f64; 2]], axis: usize| {
            let values = points.iter().map(|point| point[axis]);
            (values.clone().fold(f64::INFINITY, f64::min), values.fold(f64::NEG_INFINITY, f64::max))
        };
        assert_eq!(extents(&full.points_mm, 0), extents(&short.points_mm, 0));
        assert_eq!(extents(&full.points_mm, 1), extents(&short.points_mm, 1));
    }
    assert_eq!(text.split("\r\n").filter(|s| *s == "AK").count(), 4);
    assert!(text.contains("**DSTV-NC-VERSION-8-AUSSENRADIUS=12.00"));
    assert!(text.contains("**END-WALL-BEVEL-ANGLES-NOT-ENCODED"));
    // At the flat web faces the analytic plane x=80+0.5*y fixes X.
    // Both faces retain the same upward q; neither is transversely mirrored.
    for (face, x) in [('v', 0.0), ('h', 50.0)] {
        let contour = a.ak_contours.iter().find(|c| c.face == face).unwrap();
        assert!(contour.points_mm.iter().any(|p| (p[0] - x).abs() < 0.003 && (p[1] - 12.0).abs() < 0.003));
        assert!(contour.points_mm.iter().any(|p| (p[0] - x).abs() < 0.003 && (p[1] - 138.0).abs() < 0.003));
    }
    let mut o = options();
    o.mode = Mode::Strict;
    assert!(c.export(&o).unwrap_err().contains("non-V"));
    o = options();
    o.orientation_confirmed = false;
    assert!(c.export(&o).is_err());
}
#[test]
fn tube_header_mitres_write_angles_and_four_finished_faces() {
    let c = conversion(fixture());
    let text = c.export_tube_header_mitres(&options()).unwrap();
    let lines: Vec<_> = text.split("\r\n").collect();
    assert_eq!(lines[15].trim(), "12.00");
    assert_eq!(lines[20].trim(), "26.565");
    assert_eq!(lines[21].trim(), "26.565");
    assert_eq!(lines[27..].chunks(6).map(|block| block[0]).collect::<Vec<_>>(), ["AK", "AK", "AK", "AK", "EN"]);
    let points = |start: usize| {
        lines[start..start + 5]
            .iter()
            .map(|row| [row[4..13].trim().parse::<f64>().unwrap(), row[15..24].trim().parse::<f64>().unwrap()])
            .collect::<Vec<_>>()
    };
    assert_eq!(points(28), [[47., 0.], [570., 0.], [570., 150.], [47., 150.], [47., 0.]]);
    assert_eq!(points(40), [[0., 0.], [523., 0.], [523., 150.], [0., 150.], [0., 0.]]);
    let across = [[50., 0.], [570., 0.], [520., 100.], [0., 100.], [50., 0.]];
    assert_eq!(points(34), across);
    assert_eq!(points(46), across);
    let preparation =
        |row: usize| [lines[row][35..44].trim().parse::<f64>().unwrap(), lines[row][45..54].trim().parse::<f64>().unwrap()];
    assert_eq!(preparation(29), [-26.57, 6.0]);
    assert_eq!(preparation(31), [26.57, 0.0]);
    assert_eq!(preparation(41), [26.57, 0.0]);
    assert_eq!(preparation(43), [-26.57, 6.0]);
    for row in [28, 30, 32, 34, 35, 36, 37, 38, 40, 42, 44, 46, 47, 48, 49, 50] {
        assert_eq!(preparation(row), [0.0; 2]);
    }
    let mut strict = options();
    strict.mode = Mode::Strict;
    assert!(c.export_tube_header_mitres(&strict).is_err());
    assert!(
        conversion(stock(100.0, 150.0, 6.0, 12.0, 500.0, 0.0, 0.0, 0.0).unwrap()).export_tube_header_mitres(&options()).is_err()
    );
}
#[test]
fn tube_output_tampering_and_unknown_blind_mid_cuts_are_refused() {
    let c = conversion(fixture());
    let a = c.analyze().unwrap();
    let text = c.export(&options()).unwrap();
    let expected = tube_profiles::compact_planar_ends(&a).unwrap();
    tube_profiles::verify_standard_output(&expected, &text).unwrap();
    for changed in [
        text.replacen("AK", "IK", 1),
        text.replacen("  h ", "  v ", 1),
        text.replacen("12.00", "13.00", 1),
        text.replace("\r\nEN", "\r\nBO\r\nEN"),
        text.replace("BEVEL-ANGLES-NOT-ENCODED", "UNRECOGNISED"),
    ] {
        assert!(tube_profiles::verify_standard_output(&expected, &changed).is_err());
    }
    let blind = kernel::cylinder(Vec3::new(300.0, -51.0, 0.0), Vec3::Y, 8.0, 4.0).unwrap();
    let body = kernel::boolean(&fixture(), &blind, kernel::BoolOp::Cut).unwrap().unwrap();
    assert!(conversion(body).export(&options()).is_err());
    let side = kernel::box_solid(Vec3::new(300.0, -51.0, 55.0), Vec3::new(320.0, -40.0, 80.0)).unwrap();
    let body = kernel::boolean(&fixture(), &side, kernel::BoolOp::Cut).unwrap().unwrap();
    assert!(conversion(body).export(&options()).is_err());
    let hidden = kernel::cylinder(Vec3::new(63.0, -41.0, 0.0), Vec3::new(-1.0, -1.0, 0.0), 3.0, 6.0).unwrap();
    let body = kernel::boolean(&fixture(), &hidden, kernel::BoolOp::Cut).unwrap().unwrap();
    assert!(
        conversion(body).export(&options()).is_err(),
        "a blind pocket opening into the existing end component must not disappear"
    );
}
#[test]
fn tube_rolled_spline_stock_matches_the_retained_solid_and_frame() {
    let angle = 0.63;
    let b = kernel::transform(&fixture(), Vec3::ZERO, Vec3::ZERO, Vec3::X, angle).unwrap();
    let step = kernel::step_export(&[&b], "independent rolled tube profile").unwrap();
    // Straight spline stock is now supported. Its verified import must retain
    // the same physical cutting envelopes as the original independent solid.
    let imported = Conversion::from_step_detected(&step).unwrap();
    let imported_analysis = imported.analyze().unwrap();
    imported.export(&options()).unwrap();
    let mut strict = options();
    strict.mode = Mode::Strict;
    assert!(imported.export(&strict).is_err());
    let frame = tube_profiles::alignment(&b).unwrap().unwrap();
    let normalized = kernel::transform_matrix(&b, frame.matrix()).unwrap();
    let mut c = conversion(normalized);
    c.source_frame = Some(frame);
    let a = c.analyze().unwrap();
    assert_eq!(imported_analysis.family, a.family);
    for (v, w) in [
        (a.length_mm, imported_analysis.length_mm),
        (a.width_mm, imported_analysis.width_mm),
        (a.height_mm, imported_analysis.height_mm),
        (a.wall_mm, imported_analysis.wall_mm),
        (a.outer_radius_mm, imported_analysis.outer_radius_mm),
    ] {
        assert!((v - w).abs() < 0.002);
    }
    for original in &a.ak_contours {
        let imported = imported_analysis.ak_contours.iter().find(|c| c.face == original.face).unwrap();
        for (from, to) in [(&original.points_mm, &imported.points_mm), (&imported.points_mm, &original.points_mm)] {
            for p in from {
                let p = Vec2::new(p[0], p[1]);
                let deviation = to
                    .windows(2)
                    .map(|w| {
                        let a = Vec2::new(w[0][0], w[0][1]);
                        let b = Vec2::new(w[1][0], w[1][1]);
                        let d = b - a;
                        let t = if d.dot(d) > 0. { ((p - a).dot(d) / d.dot(d)).clamp(0., 1.) } else { 0. };
                        p.dist(a + d * t)
                    })
                    .fold(f64::INFINITY, f64::min);
                assert!(deviation < tube_profiles::PROFILE_TOLERANCE);
            }
        }
    }
    let frame = a.source_frame.as_ref().unwrap();
    assert!(frame.length.dot(frame.up).abs() < 1e-9);
    assert!(frame.length.cross(frame.transverse).dot(frame.up) > 1.0 - 1e-9);
    assert!((a.length_mm - 570.0).abs() < 0.003);
    assert!(c.preview().unwrap()["triangles"].as_array().unwrap().len() > 0);
    c.export(&options()).unwrap();
}

#[test]
fn tube_face_end_choices_transform_geometry_and_world_frame_together() {
    let original = conversion(fixture()).analyze().unwrap();
    for (reverse_length, reverse_up) in [(false, true), (true, false), (true, true)] {
        let mut c = conversion(fixture());
        c.reorient_tube(reverse_length, reverse_up).unwrap();
        let a = c.analyze().unwrap();
        assert!((a.length_mm - original.length_mm).abs() < 0.003);
        let (sx, sz) = (if reverse_length { -1.0 } else { 1.0 }, if reverse_up { -1.0 } else { 1.0 });
        let sy = sx * sz;
        let frame = a.source_frame.as_ref().unwrap();
        assert!(frame.length.dist(Vec3::X * sx) < 1e-9);
        assert!(frame.up.dist(Vec3::Z * sz) < 1e-9);
        assert!(frame.transverse.dist(Vec3::Y * sy) < 1e-9);
        assert!(frame.length.cross(frame.transverse).dot(frame.up) > 1.0 - 1e-9);
        for contour in &original.ak_contours {
            let wide = matches!(contour.face, 'v' | 'h');
            let swap = if wide { sy < 0.0 } else { sz < 0.0 };
            let face = if swap {
                match contour.face {
                    'v' => 'h',
                    'h' => 'v',
                    'o' => 'u',
                    _ => 'o',
                }
            } else {
                contour.face
            };
            let expected = a.ak_contours.iter().find(|p| p.face == face).unwrap();
            for p in &contour.points_mm {
                let x = if sx < 0.0 { original.length_mm - p[0] } else { p[0] };
                let q = if (wide && sz < 0.0) || (!wide && sy < 0.0) {
                    (if wide { original.height_mm } else { original.width_mm }) - p[1]
                } else {
                    p[1]
                };
                assert!(expected.points_mm.iter().any(|v| (v[0] - x).abs() < 0.003 && (v[1] - q).abs() < 0.003));
            }
        }
        c.export(&options()).unwrap();
        let mut strict = options();
        strict.mode = Mode::Strict;
        assert!(c.export(&strict).is_err());
        c.reorient_tube(reverse_length, reverse_up).unwrap();
        assert!((c.analyze().unwrap().length_mm - original.length_mm).abs() < 0.003);
    }
    let mut plain = conversion(stock(100.0, 150.0, 6.0, 12.0, 500.0, 0.0, 0.0, 0.0).unwrap());
    let preview = plain.preview().unwrap();
    assert!(plain.reorient_tube(false, true).is_err());
    assert_eq!(preview, plain.preview().unwrap());
}
