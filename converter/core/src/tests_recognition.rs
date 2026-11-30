#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::*;

// Explicit independent outline: do not reuse the recognizer's corner builder.
fn angle(drilled: bool) -> kernel::Body {
    let p = |y, z| Vec2::new(y, z);
    let line = |a, b| Seg2::Line { a, b };
    let outline = Loop2 {
        segs: vec![
            line(p(0., 0.), p(150., 0.)),
            line(p(150., 0.), p(150., 5.)),
            Seg2::Arc { center: p(145., 5.), radius: 5., start: 0., sweep: std::f64::consts::FRAC_PI_2 },
            line(p(145., 10.), p(20., 10.)),
            Seg2::Arc {
                center: p(20., 20.),
                radius: 10.,
                start: -std::f64::consts::FRAC_PI_2,
                sweep: -std::f64::consts::FRAC_PI_2,
            },
            line(p(10., 20.), p(10., 145.)),
            Seg2::Arc { center: p(5., 145.), radius: 5., start: 0., sweep: std::f64::consts::FRAC_PI_2 },
            line(p(5., 150.), p(0., 150.)),
            line(p(0., 150.), p(0., 0.)),
        ],
    };
    let mut b = kernel::extrude(&Plane::YZ, &[region2(outline)], 0., 100.).unwrap().remove(0);
    if drilled {
        for (base, axis) in [(Vec3::new(50., -1., 100.), Vec3::Y), (Vec3::new(50., 100., -1.), Vec3::Z)] {
            let tool = kernel::cylinder(base, axis, 20., 12.).unwrap();
            b = kernel::boolean(&b, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
        }
    }
    b
}
fn options(mode: Mode, confirmed: bool) -> ExportOptions {
    ExportOptions {
        part_mark: "ANGLE_TEST".into(),
        grade: "TEST_ONLY".into(),
        quantity: 1,
        profile: "EA150x150x10".into(),
        mode,
        orientation_confirmed: confirmed,
    }
}
fn check(c: &Conversion, drilled: bool) {
    let a = c.analyze().unwrap();
    assert_eq!(a.family, "EA");
    for (actual, expected) in [
        (a.length_mm, 100.),
        (a.width_mm, 150.),
        (a.height_mm, 150.),
        (a.wall_mm, 10.),
        (a.inner_radius_mm, 10.),
        (a.toe_radius_mm, 5.),
    ] {
        assert!((actual - expected).abs() < 0.002, "{actual} vs {expected}");
    }
    assert_eq!(a.holes.len(), if drilled { 2 } else { 0 });
    for h in &a.holes {
        assert!((h.x_mm - 50.).abs() < 0.002);
        assert!((h.diameter_mm - 40.).abs() < 0.002);
    }
    for mode in [Mode::Strict, Mode::Procam] {
        assert!(c.export(&options(mode, false)).is_err());
        let nc1 = c.export(&options(mode, true)).unwrap();
        assert_eq!(nc1.matches(" 40.00").count(), if drilled { 2 } else { 0 });
    }
}
#[test]
fn recognition_half_thickness_toes_use_complete_quadrants_in_all_heel_orientations() {
    for drilled in [false, true] {
        let b = angle(drilled);
        for (sy, sz) in [(1., 1.), (-1., 1.), (1., -1.), (-1., -1.)] {
            let body =
                kernel::transform_matrix(&b, [[1., 0., 0., 0.], [0., sy, 0., 0.], [0., 0., sz, 0.], [0., 0., 0., 1.]]).unwrap();
            let step = kernel::step_export(&[&body], "Independent quarter-circle angle").unwrap();
            let c = Conversion::from_step_detected(&step).unwrap();
            check(&c, drilled);
        }
    }
}
#[test]
fn recognition_half_thickness_toes_detect_world_y_and_reversed_length() {
    let b = kernel::transform_matrix(&angle(true), [[0., 1., 0., 0.], [-1., 0., 0., 0.], [0., 0., 1., 0.], [375., 0., -75., 1.]])
        .unwrap();
    let step = kernel::step_export(&[&b], "Independent placed quarter-circle angle").unwrap();
    let original = Conversion::from_step(&step, Orientation::default()).unwrap();
    let (c, checks) = Conversion::detect_axes_with_diagnostics(original).unwrap();
    assert!(matches!(c.orientation.length_axis, Axis::Y));
    assert!(matches!(c.orientation.up_axis, Axis::Z));
    assert_eq!(checks.len(), 3);
    assert!(checks[0].error.is_some());
    assert!(checks[2].error.is_none());
    check(&c, true);
    let reversed = Conversion::from_step(&step, Orientation { length_axis: Axis::NegY, up_axis: Axis::Z }).unwrap();
    check(&reversed, true);
}
#[test]
fn recognition_quadrant_filter_cannot_hide_extra_cuts_and_preserves_all_frame_failures() {
    let tool = kernel::cylinder(Vec3::new(25., 5., 5.), Vec3::Z, 2., 3.).unwrap();
    let b = kernel::boolean(&angle(false), &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    let step = kernel::step_export(&[&b], "Angle with unsupported blind bore").unwrap();
    let original = Conversion::from_step(&step, Orientation::default()).unwrap();
    let (c, checks) = Conversion::detect_axes_with_diagnostics(original).unwrap();
    assert_eq!(checks.len(), 6);
    assert!(checks.iter().all(|check| check.error.is_some()));
    for mode in [Mode::Strict, Mode::Procam] {
        assert!(c.export(&options(mode, true)).is_err());
    }
}

#[test]
fn recognition_display_cache_never_supplies_export_geometry() {
    let step = sample_step(false).unwrap();
    let original = Conversion::from_step(&step, Orientation::default()).unwrap();
    let (inner, recognition_checks, display_analysis) = Conversion::detect_axes_with_analysis(original).unwrap();
    assert!(display_analysis.is_some());
    let mut browser = BrowserConversion { inner, recognition_checks, display_analysis };
    let first = browser.analyze().unwrap();
    assert_eq!(browser.analyze().unwrap(), first);
    // Deliberately poison display metadata from this privileged unit test.
    // Production callers cannot modify it, and output must still read the solid.
    browser.display_analysis.as_mut().unwrap().length_mm = 9999.;
    let request = serde_json::json!({"part_mark":"CACHE_TEST","grade":"TEST_ONLY","quantity":1,
        "profile":"RHS150x100x6","mode":"strict","orientation_confirmed":true});
    let nc1 = browser.export_nc1(&request.to_string()).unwrap();
    assert_eq!(nc1.split("\r\n").nth(10).unwrap().trim(), "350.00");
}
