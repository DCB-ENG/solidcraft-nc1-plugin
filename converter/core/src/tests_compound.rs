#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::*;

fn end(x: f64, y: f64, z: f64) -> EndPlane {
    EndPlane { x_at_zero_mm: x, dx_dy: y, dx_dz: z }
}
fn conversion(body: kernel::Body) -> Conversion {
    Conversion {
        body,
        name: "Independent compound fixture".into(),
        orientation: Orientation::default(),
        verification: VerificationOptions::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
    }
}
fn options(mode: Mode) -> ExportOptions {
    ExportOptions {
        part_mark: "COMPOUND_TEST".into(),
        grade: "TEST_ONLY".into(),
        quantity: 1,
        profile: "I220x120x12x8".into(),
        mode,
        orientation_confirmed: true,
    }
}
fn independent_sharp(ends: [EndPlane; 2]) -> kernel::Body {
    let b = i_profiles::stock(120., 220., 12., 8., 0., 800., Vec3::new(0., -60., 0.)).unwrap();
    let b = kernel::half_space(&b, &ends[0].plane().unwrap(), true).unwrap().0.unwrap();
    kernel::half_space(&b, &ends[1].plane().unwrap(), false).unwrap().0.unwrap()
}

#[test]
fn compound_affine_rounded_roots_all_signs_match_loft_and_decoded_nc1() {
    for (sy, sz) in [(0.25, 0.2), (-0.25, 0.2), (0.25, -0.2), (-0.25, -0.2), (1., 1.)] {
        let b = i_profiles::stock(120., 220., 12., 8., 10., 450., Vec3::new(0., -60., 0.)).unwrap();
        let b = kernel::transform_matrix(&b, [[1., 0., 0., 0.], [sy, 1., 0., 0.], [sz, 0., 1., 0.], [0., 0., 0., 1.]]).unwrap();
        let rebuilt = mitre_geometry::stock(120., 220., 12., 8., 10., -60., 0., [end(0., sy, sz), end(450., sy, sz)]).unwrap();
        verify::equivalent_mitre(&b, &rebuilt).unwrap();
        let c = conversion(b);
        let a = c.analyze().unwrap();
        let m = a.mitres.as_ref().unwrap();
        assert_eq!(m.compound_ends, [true, true]);
        assert!((a.length_mm - (450. + sy.abs() * 120. + sz.abs() * 220.)).abs() < 0.002);
        assert!((m.minimum_generator_length_mm - 450.).abs() < 0.002);
        assert!((m.inclinations_deg[0] - sy.hypot(sz).atan().to_degrees()).abs() < 1e-8);
        for mode in [Mode::Strict, Mode::Procam] {
            let text = c.export(&options(mode)).unwrap();
            assert!(!text.contains("\r\nAK\r\n"));
            let rows: Vec<_> = text.split("\r\n").collect();
            assert!((rows[18].trim().parse::<f64>().unwrap() + sz.atan().to_degrees()).abs() < 0.00051);
            assert!((rows[20].trim().parse::<f64>().unwrap() - sy.atan().to_degrees()).abs() < 0.00051);
            let changed = text.replacen(rows[20], &format!("{:11.3}", sy.atan().to_degrees() + 0.1), 1);
            assert!(mitre_geometry::verify_output(&c.body, &a, &changed).is_err());
        }
    }
}

#[test]
fn compound_independent_two_end_clips_preserve_three_drills_datum_and_reversal() {
    let ends = [end(80., 0.25, -0.2), end(540., -0.15, 0.3)];
    let mut b = independent_sharp(ends);
    for (base, axis, r, depth) in [
        (Vec3::new(140., -5., 85.), Vec3::Y, 7., 10.),
        (Vec3::new(280., 39., -1.), Vec3::Z, 6., 14.),
        (Vec3::new(380., -38., 207.), Vec3::Z, 5., 14.),
    ] {
        let tool = kernel::cylinder(base, axis, r, depth).unwrap();
        b = kernel::boolean(&b, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    }
    let step = kernel::step_export(&[&b], "Independent two-plane compound clips with drills").unwrap();
    for orientation in [Orientation::default(), Orientation { length_axis: Axis::NegX, up_axis: Axis::Z }] {
        let c = Conversion::from_step(&step, orientation).unwrap();
        let a = c.analyze().unwrap();
        let m = a.mitres.as_ref().unwrap();
        assert_eq!(m.compound_ends, [true, true]);
        assert_eq!(a.holes.len(), 3);
        assert!((a.length_mm - 594.).abs() < 0.002);
        assert!((m.minimum_generator_length_mm - 436.).abs() < 0.002);
        if matches!(orientation.length_axis, Axis::X) {
            assert!((m.datum.x - 21.).abs() < 0.002);
            assert!(a.holes.iter().any(|h| h.face == 'v' && (h.x_mm - 119.).abs() < 0.002));
        } else {
            assert!((m.datum.x + 615.).abs() < 0.002);
            assert!(a.holes.iter().any(|h| h.face == 'v' && (h.x_mm - 475.).abs() < 0.002));
        }
        for mode in [Mode::Strict, Mode::Procam] {
            let text = c.export(&options(mode)).unwrap();
            assert_eq!(text.matches("\r\nBO\r\n").count(), 1);
            let rows: Vec<_> = text.split("\r\n").collect();
            let changed = text.replacen(rows[21], &format!("{:11.3}", rows[21].trim().parse::<f64>().unwrap() + 0.1), 1);
            assert!(mitre_geometry::verify_output(&c.body, &a, &changed).is_err());
        }
    }
}

#[test]
fn compound_clearance_checks_far_wall_and_domain_refuses_crossing_steep_and_extra_cuts() {
    let b = independent_sharp([end(55., 0.4, 0.2), end(540., 0., 0.)]);
    let tool = kernel::cylinder(Vec3::new(80., -5., 85.), Vec3::Y, 7., 10.).unwrap();
    let b = kernel::boolean(&b, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    assert!(conversion(b).export(&options(Mode::Strict)).is_err());
    assert!(end(0., 1., 1.).plane().is_ok());
    assert!(end(0., 60_f64.to_radians().tan(), 60_f64.to_radians().tan()).plane().is_err());
    assert!(end(0., 0., 65_f64.to_radians().tan()).plane().is_ok());
    assert!(end(f64::NAN, 0.25, 0.25).plane().is_err());
    assert!(end(0., f64::INFINITY, 0.25).plane().is_err());
    assert!(mitre_geometry::stock(120., 220., 12., 8., 0., -60., 0., [end(80., 0.5, 0.5), end(120., -0.5, -0.5)]).is_err());
    let b = independent_sharp([end(80., 0.25, -0.2), end(540., -0.15, 0.3)]);
    let tool = kernel::box_solid(Vec3::new(250., 40., 210.), Vec3::new(270., 61., 221.)).unwrap();
    let b = kernel::boolean(&b, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    let mut c = conversion(b);
    c.verification = VerificationOptions::new(1.).unwrap();
    assert!(c.export(&options(Mode::Procam)).is_err());
}

#[test]
fn compound_uncertified_loft_surface_step_remains_refused() {
    // The pinned loft's proposed cylinder support alone is not a whole-net
    // certificate. This known export must not bypass the strict source gate.
    let b = mitre_geometry::stock(120., 220., 12., 8., 10., -60., 0., [end(80., 0.25, -0.2), end(540., -0.15, 0.3)]).unwrap();
    let text = kernel::step_export(&[&b], "Known uncertified loft net").unwrap();
    assert!(Conversion::from_step_detected(&text).err().unwrap().contains("whole-surface certificate"));
}

#[test]
fn compound_assembly_rotated_occurrences_keep_individual_geometry_and_nc1() {
    let b = independent_sharp([end(80., 0.25, -0.2), end(540., -0.15, 0.3)]);
    let angle = 37_f64.to_radians();
    let (s, c) = angle.sin_cos();
    let identity = [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]];
    let rotated = [[c, s, 0., 0.], [-s, c, 0., 0.], [0., 0., 1., 0.], [700., 200., 100., 1.]];
    let products = vec![
        kernel::ExportProduct {
            name: "Compound assembly".into(),
            bodies: vec![],
            children: vec![(1, identity, "Cut beam:1".into()), (1, rotated, "Cut beam:2".into())],
        },
        kernel::ExportProduct {
            name: "Compound I".into(),
            bodies: vec![kernel::ExportBody { name: "Compound beam".into(), body: &b, color: None }],
            children: vec![],
        },
    ];
    let text = kernel::step_export_products(&products, 0, &kernel::StepHeader::default()).unwrap();
    let a = assembly::StepAssembly::from_step(&text, VerificationOptions::default()).unwrap();
    assert_eq!(a.parts().as_array().unwrap().len(), 2);
    let standalone = conversion(b);
    for index in 0..2 {
        assert_eq!(a.analyze_part(index).unwrap()["mitres"]["compound_ends"], serde_json::json!([true, true]));
        for mode in [Mode::Strict, Mode::Procam] {
            let o = options(mode);
            assert_eq!(a.export_part(index, &o, &marking::ExportFeatures::default()).unwrap(), standalone.export(&o).unwrap());
        }
    }
}
