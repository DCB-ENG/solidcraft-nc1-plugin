#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::*;

fn body(w: f64, h: f64, tf: f64, tw: f64, r: f64) -> kernel::Body {
    i_profiles::stock(w, h, tf, tw, r, 450.0, Vec3::new(0.0, -w / 2.0, 0.0)).unwrap()
}
fn drill(b: kernel::Body, base: Vec3, axis: Vec3, r: f64, depth: f64) -> kernel::Body {
    let tool = kernel::cylinder(base, axis, r, depth).unwrap();
    kernel::boolean(&b, &tool, kernel::BoolOp::Cut).unwrap().unwrap()
}
fn conv(b: kernel::Body) -> Conversion {
    Conversion {
        body: b,
        name: "independent I fixture".into(),
        orientation: Orientation::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
        verification: VerificationOptions::default(),
    }
}
fn options(profile: &str, mode: Mode) -> ExportOptions {
    ExportOptions {
        part_mark: "I_TEST".into(),
        grade: "TEST_ONLY".into(),
        quantity: 1,
        profile: profile.into(),
        mode,
        orientation_confirmed: true,
    }
}

#[test]
fn i_stock_measures_ub_uc_and_sharp_custom_sections() {
    for (w, h, tf, tw, r, designation) in [
        (149.0, 298.0, 8.0, 5.5, 13.0, "310UB32.0"),
        (203.0, 203.0, 11.0, 7.3, 11.4, "200UC46.2"),
        (95.0, 180.0, 9.0, 6.0, 0.0, "I180.00x95.00x9.00x6.00"),
    ] {
        let a = conv(body(w, h, tf, tw, r)).analyze().unwrap();
        assert_eq!(a.family, "I");
        assert_eq!(a.suggested_profile, designation);
        assert!((a.web_mm - tw).abs() < 0.002);
        assert!((a.wall_mm - tf).abs() < 0.002);
        assert_eq!(a.working_faces.iter().filter(|f| f.machining).count(), 3);
    }
}

#[test]
fn asymmetric_i_holes_have_explicit_web_and_flange_frames_without_x_mirroring() {
    let b = body(120.0, 220.0, 12.0, 8.0, 10.0);
    let b = drill(b, Vec3::new(75.0, -5.0, 85.0), Vec3::Y, 7.0, 10.0);
    let b = drill(b, Vec3::new(170.0, 39.0, -1.0), Vec3::Z, 6.0, 14.0);
    let b = drill(b, Vec3::new(290.0, -38.0, 207.0), Vec3::Z, 5.0, 14.0);
    let c = conv(b);
    let a = c.analyze().unwrap();
    for (face, x, q, d) in [('v', 75.0, 85.0, 14.0), ('u', 170.0, 21.0, 12.0), ('o', 290.0, 98.0, 10.0)] {
        let hole = a.holes.iter().find(|h| h.face == face).unwrap();
        assert!((hole.x_mm - x).abs() < 0.002);
        assert!((hole.y_mm - q).abs() < 0.002);
        assert!((hole.diameter_mm - d).abs() < 0.002);
    }
    for mode in [Mode::Strict, Mode::Procam] {
        let output = c.export(&options("I220x120x12x8", mode)).unwrap();
        assert!(output.contains("\r\n  I\r\n"));
        assert_eq!(output.matches("\r\nAK\r\n").count(), 3);
        assert!(output.contains("  v     75.00u     85.00     14.00"));
        assert!(output.contains("  u    170.00s     21.00     12.00"));
        assert!(output.contains("  o    290.00s     98.00     10.00"));
        assert!(!output.contains("AUSSENRADIUS"));
        assert!(output.ends_with("\r\nEN"));
    }
}

#[test]
fn ub610x125_step_with_32_round_web_holes() {
    let (width, depth, flange, web, radius, length) = (229.0, 612.0, 19.6, 11.9, 14.0, 6000.0);
    let stations =
        [150.0, 240.0, 330.0, 410.0, 490.0, 580.0, 670.0, 760.0, 5240.0, 5330.0, 5420.0, 5510.0, 5590.0, 5670.0, 5760.0, 5850.0];
    let mut beam = i_profiles::stock(width, depth, flange, web, radius, length, Vec3::new(0.0, -width / 2.0, 0.0)).unwrap();
    for x in stations {
        for z in [175.0, 437.0] {
            beam = drill(beam, Vec3::new(x, -web / 2.0 - 1.0, z), Vec3::Y, 11.0, web + 2.0);
        }
    }
    let step = kernel::step_export(&[&beam], "610UB125 drilled web test").unwrap();
    let section = Conversion::recognized_step(&step).unwrap();
    assert_eq!(section.analysis().suggested_profile, "610UB125");
    assert_eq!(section.analysis().holes.len(), 32);
    for mode in [Mode::Strict, Mode::Procam] {
        let output = section.export(&options("610UB125", mode)).unwrap();
        let holes: Vec<_> = output.split("\r\nBO\r\n").nth(1).unwrap().lines().take_while(|line| *line != "EN").collect();
        let mut positions: Vec<_> = holes
            .iter()
            .map(|hole| {
                assert_eq!(&hole[..4], "  v ");
                assert_eq!(hole[25..34].trim(), "22.00");
                let coordinate = |range: std::ops::Range<usize>| hole[range].trim().parse::<f64>().unwrap();
                [coordinate(4..13), coordinate(15..24)]
            })
            .collect();
        positions.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        assert_eq!(positions, stations.into_iter().flat_map(|x| [[x, 175.0], [x, 437.0]]).collect::<Vec<_>>());
    }
}

#[test]
fn i_designations_match_measured_dimensions_and_never_trust_the_body_name() {
    let mut c = conv(body(149.0, 298.0, 8.0, 5.5, 13.0));
    c.name = "200UC46.2".into();
    for name in ["310UB32.0", "UB310*32", "I298x149x8x5.5"] {
        assert!(c.export(&options(name, Mode::Strict)).is_ok());
    }
    for name in ["200UC46.2", "UB310*40", "I298x149x9x5.5", "RHS298x149x8"] {
        assert!(c.export(&options(name, Mode::Strict)).is_err());
    }
    let mut o = options("310UB32.0", Mode::Strict);
    o.orientation_confirmed = false;
    assert!(c.export(&o).is_err());
    c.body = body(149.0, 298.0, 8.0, 6.5, 13.0);
    assert!(c.export(&options("310UB32.0", Mode::Strict)).is_err());
}

#[test]
fn i_blind_root_overlapping_and_extra_cut_geometry_is_refused() {
    let b = body(120.0, 220.0, 12.0, 8.0, 10.0);
    let blind = drill(b.clone(), Vec3::new(110.0, 40.0, -1.0), Vec3::Z, 5.0, 7.0);
    assert!(conv(blind).analyze().is_err());
    let root = drill(b.clone(), Vec3::new(110.0, 14.0, -1.0), Vec3::Z, 6.0, 14.0);
    assert!(conv(root).analyze().is_err());
    let one = drill(b.clone(), Vec3::new(110.0, 40.0, -1.0), Vec3::Z, 6.0, 14.0);
    let overlap = drill(one, Vec3::new(116.0, 40.0, -1.0), Vec3::Z, 6.0, 14.0);
    assert!(conv(overlap).analyze().is_err());
    let notched = drill(b, Vec3::new(0.0, 40.0, -1.0), Vec3::Z, 8.0, 14.0);
    assert!(conv(notched).analyze().is_err());
}

#[test]
fn i_current_boundary_verification_rejects_extra_material_at_equal_section_planes() {
    let a = body(120.0, 220.0, 12.0, 8.0, 10.0);
    let shifted = i_profiles::stock(120.0, 220.0, 12.0, 8.0, 10.0, 200.0, Vec3::new(100.0, -57.0, 0.0)).unwrap();
    // A local web/flange extension must not disappear behind the stock bounds.
    let combined = kernel::boolean(&a, &shifted, kernel::BoolOp::Union).unwrap().unwrap();
    let c = conv(combined);
    assert!(c.analyze().is_err());
}

#[test]
fn i_step_roundtrip_signed_axes_and_rolled_stock_preserve_all_drills() {
    for family in ["UB", "UC"] {
        let text = sample_step_for(family, true).unwrap();
        let c = Conversion::from_step_detected(&text).unwrap();
        let a = c.analyze().unwrap();
        assert_eq!(a.family, "I");
        assert_eq!(a.holes.len(), 3);
        let rev =
            Conversion::from_step(&text, Orientation { length_axis: Axis::NegX, up_axis: Axis::Z }).unwrap().analyze().unwrap();
        let u = rev.holes.iter().find(|h| h.face == 'u').unwrap();
        assert!((u.x_mm - 280.0).abs() < 0.002);
        assert!((u.y_mm - (a.width_mm / 2.0 + 39.0)).abs() < 0.002);
        let rolled = kernel::transform_matrix(
            &c.body,
            [[1.0, 0.0, 0.0, 0.0], [0.0, 0.0, -1.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        )
        .unwrap();
        let step = kernel::step_export(&[&rolled], "Independent rolled I").unwrap();
        let detected = Conversion::from_step_detected(&step).unwrap().analyze().unwrap();
        assert_eq!(detected.family, "I");
        assert_eq!(detected.holes.len(), 3);
    }
    // Independently lengthen only the far stock end in STEP. The existing hole
    // trims stay untouched, so this tests long-member reconstruction against
    // imported boundaries rather than an expectation built by that code path.
    let short = sample_step_for("UB", true).unwrap();
    let end_point = "CARTESIAN_POINT('',(450.0,";
    assert!(short.contains(end_point));
    let long = short.replace(end_point, "CARTESIAN_POINT('',(2450.0,");
    let c = Conversion::from_step(&long, Orientation::default()).unwrap();
    let a = c.analyze().unwrap();
    assert!((a.length_mm - 2450.0).abs() < 0.002);
    assert_eq!(a.holes.len(), 3);
    assert!(c.export(&options("I220x120x12x8", Mode::Strict)).unwrap().contains("\r\n    2450.00\r\n"));
}
