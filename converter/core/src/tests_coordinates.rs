#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::*;
fn conv(body: kernel::Body) -> Conversion {
    Conversion {
        body,
        name: "Independent coordinate fixture".into(),
        orientation: Orientation::default(),
        verification: VerificationOptions::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
    }
}
fn options(a: &Analysis, mode: Mode) -> ExportOptions {
    ExportOptions {
        part_mark: "COORD_TEST".into(),
        grade: "TEST_ONLY".into(),
        quantity: 1,
        profile: a.suggested_profile.clone(),
        mode,
        orientation_confirmed: true,
    }
}
fn hole(a: &Analysis, face: char) -> &Hole {
    a.holes.iter().find(|h| h.face == face).unwrap()
}
fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 0.002, "{a} != {b}");
}
fn guide(a: &Analysis, face: char) -> &FaceGuide {
    a.working_faces.iter().find(|g| g.face == face).unwrap()
}
fn check_frame(a: &Analysis) {
    let f = a.coordinate_system.as_ref().unwrap();
    close(f.x.cross(f.y).dot(f.z), 1.0);
    for g in &a.working_faces {
        assert!(g.q_direction.dist(if matches!(g.face, 'v' | 'h') { f.y } else { f.z }) < 1e-9);
        assert_eq!(g.x_reversed, f.x.x < 0.0);
    }
}
#[test]
fn standard_rhs_asymmetric_top_bottom_drills_and_shared_origins() {
    let mut body = stock(100.0, 150.0, 6.0, 12.0, 350.0, 0.0, 0.0, 0.0).unwrap();
    for p in [Vec3::new(140.0, -17.0, -76.0), Vec3::new(210.0, 23.0, 68.0)] {
        let tool = kernel::cylinder(p, Vec3::Z, 6.0, 8.0).unwrap();
        body = kernel::boolean(&body, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    }
    let c = conv(body);
    let a = c.analyze().unwrap();
    check_frame(&a);
    close(hole(&a, 'u').x_mm, 140.0);
    close(hole(&a, 'u').y_mm, 67.0);
    close(hole(&a, 'o').x_mm, 210.0);
    close(hole(&a, 'o').y_mm, 27.0);
    for face in ['v', 'h', 'o', 'u'] {
        close(guide(&a, face).origin.x, 0.0);
    }
    for face in ['o', 'u'] {
        close(guide(&a, face).origin.y, 50.0);
        assert_eq!(guide(&a, face).q_direction, -Vec3::Y);
    }
    for mode in [Mode::Strict, Mode::Procam] {
        let text = c.export(&options(&a, mode)).unwrap();
        for row in text
            .split("\r\n")
            .filter(|s| s.len() > 24 && s.starts_with("  ") && s.as_bytes().get(2).is_some_and(|f| b"vhou".contains(f)))
        {
            assert!([b'u', b' '].contains(&row.as_bytes()[13]));
        }
    }
}
#[test]
fn standard_channels_and_angles_have_one_right_handed_piece_x_on_all_faces() {
    for family in ["PFC", "UA"] {
        let imported = kernel::step_import(&sample_step_for(family, true).unwrap()).unwrap();
        let original = &imported.bodies[0].body;
        for sy in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                let body = kernel::transform_matrix(
                    original,
                    [[1.0, 0.0, 0.0, 0.0], [0.0, sy, 0.0, 0.0], [0.0, 0.0, sz, 0.0], [0.0, 0.0, 0.0, 1.0]],
                )
                .unwrap();
                let c = conv(body);
                let a = c.analyze().unwrap();
                check_frame(&a);
                let reversed = if family == "PFC" { sy > 0.0 } else { sy * sz > 0.0 };
                close(hole(&a, 'v').x_mm, if reversed { a.length_mm - 90.0 } else { 90.0 });
                let source_u_x = if family == "PFC" && sz < 0.0 { 270.0 } else { 170.0 };
                close(hole(&a, 'u').x_mm, if reversed { a.length_mm - source_u_x } else { source_u_x });
                close(hole(&a, 'v').y_mm, a.height_mm * if family == "PFC" && sz < 0.0 { 0.4 } else { 0.6 });
                close(hole(&a, 'u').y_mm, a.width_mm * 0.6);
                if family == "UA" {
                    // This independently specified sample is extruded from a
                    // heel at model (Y,Z)=(0,0), including after reflection.
                    close(guide(&a, 'u').origin.z, 0.0);
                    assert_eq!(guide(&a, 'u').view, if sz > 0.0 { 'u' } else { 'o' });
                }
                for mode in [Mode::Strict, Mode::Procam] {
                    c.export(&options(&a, mode)).unwrap();
                }
            }
        }
    }
}
#[test]
fn standard_angle_slot_outgoing_arcs_keep_their_physical_cut_and_ccw_winding() {
    let c = Conversion::from_step_detected(&sample_step_for("UA_SLOTS", false).unwrap()).unwrap();
    let a = c.analyze().unwrap();
    check_frame(&a);
    for contour in &a.ak_contours {
        let area: f64 = contour.points_mm.windows(2).map(|p| p[0][0] * p[1][1] - p[1][0] * p[0][1]).sum();
        assert!(area > 0.0);
        assert_eq!(contour.radii_mm.iter().filter(|r| **r < 0.0).count(), 2);
        let expected = if contour.face == 'v' { 180.0 } else { 340.0 };
        assert!(contour.points_mm.iter().any(|p| (p[0] - expected).abs() < 0.002));
    }
    for mode in [Mode::Strict, Mode::Procam] {
        c.export(&options(&a, mode)).unwrap();
    }
}
#[test]
fn standard_i_stock_drills_and_plate_frames_remain_in_the_specification_axes() {
    let c = Conversion::from_step_detected(&sample_step_for("UB", true).unwrap()).unwrap();
    let a = c.analyze().unwrap();
    check_frame(&a);
    assert_eq!(a.coordinate_system.as_ref().unwrap().z, -Vec3::Y);
    for g in a.working_faces.iter().filter(|g| matches!(g.face, 'o' | 'u')) {
        assert_eq!(g.q_direction, -Vec3::Y);
    }
    for mode in [Mode::Strict, Mode::Procam] {
        c.export(&options(&a, mode)).unwrap();
    }
    let p = plate::PlateConversion::from_step(&plate::sample("PLATE_RECT", false).unwrap(), Orientation::default()).unwrap();
    let a = p.analyze().unwrap();
    assert_eq!(a["working_faces"][0]["q_direction"], serde_json::json!([0.0, 0.0, 1.0]));
}
