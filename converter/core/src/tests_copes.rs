#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::*;
use std::f64::consts::PI;
fn options(a: &Analysis, mode: Mode) -> ExportOptions {
    ExportOptions {
        part_mark: "COPE_TEST".into(),
        grade: "TEST_ONLY".into(),
        quantity: 1,
        profile: a.suggested_profile.clone(),
        mode,
        orientation_confirmed: true,
    }
}
fn cut(b: kernel::Body, tool: kernel::Body) -> kernel::Body {
    kernel::boolean(&b, &tool, kernel::BoolOp::Cut).unwrap().unwrap()
}
/// Independent construction: two rectangular cutters and a round drill produce
/// the finished relief. Never calls the production cope cutter/reconstructor.
fn independent_cope(
    mut b: kernel::Body,
    w: f64,
    h: f64,
    l: f64,
    start: bool,
    top: bool,
    d: f64,
    depth: f64,
    r: f64,
) -> kernel::Body {
    let floor = h - depth;
    let mut tools =
        vec![kernel::box_solid(Vec3::new(-1.0, -w / 2.0 - 1.0, floor), Vec3::new(d - r, w / 2.0 + 1.0, h + 1.0)).unwrap()];
    if r > 0.0 {
        tools.push(kernel::box_solid(Vec3::new(d - r, -w / 2.0 - 1.0, floor + r), Vec3::new(d, w / 2.0 + 1.0, h + 1.0)).unwrap());
        tools.push(kernel::cylinder(Vec3::new(d - r, -w / 2.0 - 1.0, floor + r), Vec3::Y, r, w + 2.0).unwrap());
    }
    for t in tools {
        let t = kernel::transform_matrix(
            &t,
            [
                [if start { 1.0 } else { -1.0 }, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, if top { 1.0 } else { -1.0 }, 0.0],
                [if start { 0.0 } else { l }, 0.0, if top { 0.0 } else { h }, 1.0],
            ],
        )
        .unwrap();
        b = cut(b, t);
    }
    b
}
fn conv(b: kernel::Body) -> Conversion {
    Conversion {
        body: b,
        name: "independent coped I".into(),
        orientation: Orientation::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
        verification: VerificationOptions::default(),
    }
}
#[test]
fn cope_first_analytic_recognition() {
    for kind in ["COPE_SINGLE", "COPE_ROUND", "COPE_DOUBLE"] {
        let step = sample_step_for(kind, false).unwrap();
        let c = Conversion::from_step(&step, Orientation::default()).unwrap();
        let a = c.analyze().unwrap();
        assert_eq!(a.family, "I");
        assert_eq!(a.end_copes.len(), if kind == "COPE_DOUBLE" { 4 } else { 1 });
        assert_eq!(a.ak_contours.len(), 3);
        assert!(a.mitres.is_none());
        for mode in [Mode::Strict, Mode::Procam] {
            let text = c
                .export(&ExportOptions {
                    part_mark: "COPE_TEST".into(),
                    grade: "TEST_ONLY".into(),
                    quantity: 1,
                    profile: a.suggested_profile.clone(),
                    mode,
                    orientation_confirmed: true,
                })
                .unwrap();
            assert_eq!(text.matches("\r\nAK\r\n").count(), 3);
            assert!(!text.contains("\r\nIK\r\n"));
        }
    }
}

#[test]
fn cope_independent_nominal_ub_uc_and_volume() {
    for (w, h, tf, tw, r, name) in [(149.0, 298.0, 8.0, 5.5, 13.0, "310UB32.0"), (203.0, 203.0, 11.0, 7.3, 11.4, "200UC46.2")] {
        let l = 800.0;
        let b = i_profiles::stock(w, h, tf, tw, r, l, Vec3::new(0.0, -w / 2.0, 0.0)).unwrap();
        let b = independent_cope(b, w, h, l, true, true, 80.0, 60.0, 6.0);
        let b = independent_cope(b, w, h, l, false, false, 70.0, 55.0, 4.0);
        let stock_area = 2.0 * w * tf + (h - 2.0 * tf) * tw + (4.0 - PI) * r * r;
        let removed = |d: f64, depth: f64, relief: f64| {
            d * (w * tf + (depth - tf) * tw + 2.0 * (1.0 - PI / 4.0) * r * r) - tw * (1.0 - PI / 4.0) * relief * relief
        };
        let expected = stock_area * l - removed(80.0, 60.0, 6.0) - removed(70.0, 55.0, 4.0);
        assert!((b.volume_at(0.002).unwrap() - expected).abs() / expected < 1e-4);
        let step = kernel::step_export(&[&b], "Independent boxes and cylinder end copes").unwrap();
        let c = Conversion::from_step(&step, Orientation::default()).unwrap();
        let a = c.analyze().unwrap();
        assert_eq!(a.suggested_profile, name);
        assert_eq!(a.end_copes.len(), 2);
        for mode in [Mode::Strict, Mode::Procam] {
            c.export(&options(&a, mode)).unwrap();
        }
    }
}
#[test]
fn cope_drills_and_signed_axes_keep_current_coordinates() {
    let step = sample_step_for("COPE_ROUND", true).unwrap();
    for (orientation, end, face, q) in [
        (Orientation::default(), CopeEnd::End, 'o', 95.0),
        (Orientation { length_axis: Axis::NegX, up_axis: Axis::Z }, CopeEnd::Start, 'o', 95.0),
        (Orientation { length_axis: Axis::X, up_axis: Axis::NegZ }, CopeEnd::End, 'u', 125.0),
    ] {
        let c = Conversion::from_step(&step, orientation).unwrap();
        let a = c.analyze().unwrap();
        assert_eq!(a.end_copes[0].end, end);
        assert_eq!(a.end_copes[0].face, face);
        assert!((a.end_copes[0].length_mm - 85.0).abs() < 0.002);
        let web = a.holes.iter().find(|p| p.face == 'v').unwrap();
        assert!((web.y_mm - q).abs() < 0.002);
        assert!((web.x_mm - if matches!(orientation.length_axis, Axis::NegX) { 370.0 } else { 230.0 }).abs() < 0.002);
        c.export(&options(&a, Mode::Strict)).unwrap();
    }
}
#[test]
fn cope_unknown_partial_blind_and_root_cuts_fail_closed() {
    let stock = i_profiles::stock(120.0, 220.0, 12.0, 8.0, 10.0, 600.0, Vec3::new(0.0, -60.0, 0.0)).unwrap();
    let valid = independent_cope(stock.clone(), 120.0, 220.0, 600.0, true, true, 75.0, 50.0, 0.0);
    let bad = [
        cut(stock.clone(), kernel::box_solid(Vec3::new(-1.0, 15.0, 170.0), Vec3::new(75.0, 61.0, 221.0)).unwrap()),
        cut(stock.clone(), kernel::box_solid(Vec3::new(-1.0, -61.0, 214.0), Vec3::new(75.0, 61.0, 221.0)).unwrap()),
        cut(valid.clone(), kernel::box_solid(Vec3::new(250.0, -5.0, 90.0), Vec3::new(270.0, 5.0, 110.0)).unwrap()),
        cut(valid.clone(), kernel::cylinder(Vec3::new(250.0, -5.0, 100.0), Vec3::Y, 5.0, 5.0).unwrap()),
        cut(valid.clone(), kernel::cylinder(Vec3::new(35.0, -5.0, 100.0), Vec3::Y, 5.0, 10.0).unwrap()),
        independent_cope(stock, 120.0, 220.0, 600.0, true, true, 75.0, 36.0, 18.0),
    ];
    for b in bad {
        let c = conv(b);
        assert!(c.analyze().is_err());
        assert!(
            c.export(&ExportOptions {
                part_mark: "BAD".into(),
                grade: "TEST_ONLY".into(),
                quantity: 1,
                profile: "I220x120x12x8".into(),
                mode: Mode::Strict,
                orientation_confirmed: true
            })
            .is_err()
        );
    }
}
#[test]
fn cope_rounded_output_rejects_changed_web_flange_relief_and_records() {
    let step = sample_step_for("COPE_DOUBLE", false).unwrap();
    let c = Conversion::from_step(&step, Orientation::default()).unwrap();
    let a = c.analyze().unwrap();
    let text = c.export(&options(&a, Mode::Strict)).unwrap();
    let mut cases = vec![
        text.replacen("-6.00", " 0.00", 1),
        text.replace("\r\nEN", "\r\nSI\r\nEN"),
        text.replacen("    515.00", "    514.80", 1),
        text.replacen("    170.00", "    169.80", 1),
    ];
    let mut lines = text.split("\r\n").map(str::to_string).collect::<Vec<_>>();
    let top = lines.iter().enumerate().filter(|(_, s)| s.as_str() == "AK").nth(1).unwrap().0 + 1;
    lines[top].replace_range(4..13, "     0.00");
    cases.push(lines.join("\r\n"));
    for changed in cases {
        assert_ne!(changed, text);
        assert!(end_copes::verify_output(&c.body, &a, &changed).is_err());
    }
}
#[test]
fn cope_long_member_reconstructs_locally_and_preserves_datum() {
    let l = 2600.0;
    let b = i_profiles::stock(120.0, 220.0, 12.0, 8.0, 10.0, l, Vec3::new(0.0, -60.0, 0.0)).unwrap();
    let b = independent_cope(b, 120.0, 220.0, l, true, true, 75.0, 50.0, 6.0);
    let b = cut(b, kernel::cylinder(Vec3::new(350.0, -5.0, 100.0), Vec3::Y, 7.0, 10.0).unwrap());
    let c = conv(b);
    let a = c.analyze().unwrap();
    assert!((a.length_mm - l).abs() < 0.002);
    assert_eq!(a.end_copes.len(), 1);
    assert_eq!(a.working_faces[0].origin.x, 0.0);
    c.export(&options(&a, Mode::Strict)).unwrap();
}
#[test]
fn cope_exports_recheck_current_body_confirmation_and_designation() {
    let step = sample_step_for("COPE_SINGLE", false).unwrap();
    let mut c = Conversion::from_step(&step, Orientation::default()).unwrap();
    let a = c.analyze().unwrap();
    let mut o = options(&a, Mode::Strict);
    o.orientation_confirmed = false;
    assert!(c.export(&o).is_err());
    o.orientation_confirmed = true;
    o.profile = "I220x120x12x10".into();
    assert!(c.export(&o).is_err());
    o.profile = a.suggested_profile;
    let tool = kernel::box_solid(Vec3::new(200.0, -5.0, 70.0), Vec3::new(230.0, 5.0, 90.0)).unwrap();
    c.body = cut(c.body, tool);
    assert!(c.export(&o).is_err());
}
#[test]
fn cope_combined_mitre_and_insufficient_web_are_refused() {
    let b = mitre_geometry::stock(
        120.0,
        220.0,
        12.0,
        8.0,
        10.0,
        -60.0,
        0.0,
        [EndPlane { x_at_zero_mm: 30.0, dx_dy: 0.0, dx_dz: -0.1 }, EndPlane { x_at_zero_mm: 600.0, dx_dy: 0.0, dx_dz: 0.0 }],
    )
    .unwrap();
    let b = independent_cope(b, 120.0, 220.0, 600.0, false, true, 75.0, 50.0, 0.0);
    assert!(conv(b).analyze().is_err());
    let mk = |face, depth_mm| EndCope { end: CopeEnd::Start, face, length_mm: 75.0, depth_mm, relief_radius_mm: 0.0 };
    assert!(end_copes::validate(&[mk('o', 120.0), mk('u', 100.0)], 600.0, 220.0, 12.0, 10.0).is_err());
}
