#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::*;
fn options(profile: String) -> ExportOptions {
    ExportOptions {
        part_mark: "FEATURE_TEST".into(),
        grade: "TEST_ONLY".into(),
        quantity: 1,
        profile,
        mode: Mode::Strict,
        orientation_confirmed: true,
    }
}
#[test]
fn shaped_bo_corner_centres_and_rotation_roundtrip() {
    let lp = rectangle(60.0, 40.0, 5.0);
    let mut shifted = lp.clone();
    shifted.segs.rotate_left(3);
    for code in ["AK", "IK"] {
        let mut a = Vec::new();
        let mut b = Vec::new();
        section_cuts::contour(&mut a, code, 'v', &lp, 3).unwrap();
        section_cuts::contour(&mut b, code, 'v', &shifted, 3).unwrap();
        assert_eq!(a, b, "Cyclic contour starts must not change NC1 bytes");
    }
    for (d, b, h, angle) in [(12.0, 24.0, 0.0, 25.0), (0.0, 25.0, 20.0, 0.0), (8.0, 20.0, 14.0, 37.0), (12.0, 0.0, 30.0, 0.0)] {
        let shape = through_holes::ShapedHole { x_mm: 60.0, q_mm: 50.0, diameter_mm: d, b_mm: b, h_mm: h, angle_deg: angle };
        let lp = shape.outline().unwrap();
        let found = through_holes::identify(&lp).unwrap();
        let row = through_holes::row('v', &found, 4).unwrap();
        assert_eq!(row.len(), 72);
        let decoded = through_holes::decode(&row).unwrap();
        verify::equivalent_plate_regions(&region2(lp), &region2(decoded), 0.0).unwrap();
    }
}
#[test]
fn section_windows_and_end_notches_reconstruct_all_four_families() {
    for family in ["RHS", "PFC", "UA", "I"] {
        let text = section_cuts::sample(family).unwrap();
        let c = Conversion::from_step(&text, Orientation::default()).unwrap();
        let a = c.analyze().unwrap_or_else(|e| panic!("{family}: {e}"));
        assert!(a.section_cuts.is_some());
        let nc = c.export(&options(a.suggested_profile)).unwrap_or_else(|e| panic!("{family} export: {e}"));
        assert!(nc.contains("l "));
        assert!(nc.contains("\r\nBO\r\n"));
        assert!(nc.contains("\r\nAK\r\n"));
    }
    let mut body = stock(100.0, 150.0, 6.0, 12.0, 280.0, 0.0, 0.0, 0.0).unwrap();
    let a = coordinate_mapping::standard(recognize::analyze(&body, "four faces", Orientation::default(), 0.02).unwrap()).unwrap();
    for (face, x, q) in [('v', 50.0, 35.0), ('h', 100.0, 80.0), ('o', 150.0, 30.0), ('u', 210.0, 60.0)] {
        let g = a.working_faces.iter().find(|g| g.face == face).unwrap();
        let shape = through_holes::ShapedHole { x_mm: x, q_mm: q, diameter_mm: 8.0, b_mm: 12.0, h_mm: 0.0, angle_deg: 0.0 };
        body = kernel::boolean(&body, &face_geometry::tool(g, &shape.outline().unwrap(), 6.0).unwrap(), kernel::BoolOp::Cut)
            .unwrap()
            .unwrap();
    }
    let source = kernel::step_export(&[&body], "four independent wall slots").unwrap();
    let c = Conversion::from_step(&source, Orientation::default()).unwrap();
    let a = c.analyze().unwrap();
    let text = c.export(&options(a.suggested_profile)).unwrap();
    for (face, x, q) in [('v', 50.0, 35.0), ('h', 100.0, 80.0), ('o', 150.0, 30.0), ('u', 210.0, 60.0)] {
        let row = text.split("\r\n").find(|r| r.len() == 72 && r.chars().nth(2) == Some(face)).unwrap();
        assert!((row[4..13].trim().parse::<f64>().unwrap() - x).abs() < 0.002);
        assert!((row[15..24].trim().parse::<f64>().unwrap() - q).abs() < 0.002);
    }
}
#[test]
fn explicit_marks_recheck_material_and_preserve_plain_output() {
    let body = stock(100.0, 150.0, 6.0, 12.0, 280.0, 0.0, 0.0, 0.0).unwrap();
    let c = Conversion {
        body,
        name: "marks".into(),
        orientation: Orientation::default(),
        verification: VerificationOptions::default(),
        source_frame: None,
        sampling: Default::default(),
        sampled_splines: false,
    };
    let o = options(c.analyze().unwrap().suggested_profile);
    let marks = marking::ExportFeatures {
        shaped_holes: false,
        markings: vec![
            marking::Marking::Text {
                face: 'v',
                x_mm: 35.0,
                q_mm: 40.0,
                angle_deg: 0.0,
                height_mm: 6,
                reserved_width_mm: 50.0,
                text: "PART-01".into(),
            },
            marking::Marking::Powder {
                face: 'o',
                points_mm: vec![[100.0, 30.0], [120.0, 30.0], [120.0, 50.0], [100.0, 50.0], [100.0, 30.0]],
                radii_mm: vec![0.0; 5],
                stroke_mm: 1.0,
            },
        ],
    };
    let nc = c.export_with_features(&o, &marks).unwrap();
    assert!(nc.contains("\r\nSI\r\n"));
    assert!(nc.contains("\r\nPU\r\n"));
    assert_eq!(c.export(&o).unwrap(), c.export_with_features(&o, &marking::ExportFeatures::default()).unwrap());
    let bad = marking::ExportFeatures {
        markings: vec![marking::Marking::Text {
            face: 'v',
            x_mm: 30.0,
            q_mm: 1.0,
            angle_deg: 0.0,
            height_mm: 6,
            reserved_width_mm: 40.0,
            text: "NO".into(),
        }],
        shaped_holes: false,
    };
    assert!(c.export_with_features(&o, &bad).is_err());
    let text = section_cuts::sample("RHS").unwrap();
    let cut = Conversion::from_step(&text, Orientation::default()).unwrap();
    let over_hole = marking::ExportFeatures {
        markings: vec![marking::Marking::Text {
            face: 'v',
            x_mm: 165.0,
            q_mm: 75.0,
            angle_deg: 0.0,
            height_mm: 30,
            reserved_width_mm: 40.0,
            text: "NO".into(),
        }],
        shaped_holes: false,
    };
    assert!(cut.export_with_features(&options(cut.analyze().unwrap().suggested_profile), &over_hole).is_err());
}
#[test]
fn blind_section_cuts_and_malformed_mark_requests_fail_closed() {
    let stock = stock(100.0, 150.0, 6.0, 12.0, 280.0, 0.0, 0.0, 0.0).unwrap();
    let tool = kernel::box_solid(Vec3::new(80.0, -51.0, -10.0), Vec3::new(100.0, -47.0, 10.0)).unwrap();
    let body = kernel::boolean(&stock, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    let text = kernel::step_export(&[&body], "blind rectangular pocket").unwrap();
    assert!(Conversion::from_step(&text, Orientation::default()).unwrap().analyze().is_err());
    let c = Conversion::from_step(&sample_step(false).unwrap(), Orientation::default()).unwrap();
    let o = options(c.analyze().unwrap().suggested_profile);
    for mark in [
        marking::Marking::Text {
            face: 'v',
            x_mm: 40.0,
            q_mm: 40.0,
            angle_deg: 0.0,
            height_mm: 6,
            reserved_width_mm: 40.0,
            text: "BAD\nEN".into(),
        },
        marking::Marking::Powder {
            face: 'v',
            points_mm: vec![[40.0, 40.0], [60.0, 60.0], [40.0, 60.0], [60.0, 40.0], [40.0, 40.0]],
            radii_mm: vec![0.0; 5],
            stroke_mm: 1.0,
        },
    ] {
        assert!(c.export_with_features(&o, &marking::ExportFeatures { markings: vec![mark], shaped_holes: false }).is_err());
    }
    let valid = serde_json::to_string(&o).unwrap();
    assert!(marking::parse_export_request(&valid.replace("{", "{\"shaped_holes\":true,\"shaped_holes\":false,")).is_err());
    assert!(marking::parse_export_request(&valid.replace("{", "{\"unknown_machining\":true,")).is_err());
}
#[test]
fn plate_shaped_holes_are_explicit_and_plain_plate_contract_stays_intact() {
    let c = plate::PlateConversion::from_step(&plate::sample("PLATE_CUTOUT", false).unwrap(), Orientation::default()).unwrap();
    let o = options("PL10*100".into());
    let old = c.export(&o).unwrap();
    assert!(old.contains("\r\nIK\r\n"));
    let nc = c.export_with_features(&o, &marking::ExportFeatures { markings: vec![], shaped_holes: true }).unwrap();
    assert!(!nc.contains("\r\nIK\r\n"));
    assert!(nc.contains("l "));
    assert!(nc.contains("\r\nBO\r\n"));
    let decoded = plate_writer::decode(&nc).unwrap();
    assert_eq!(decoded.region.holes.len(), 1);
    let row = nc.split("\r\n").find(|s| s.len() == 72).unwrap();
    assert_eq!(row[4..13].trim(), "40.00");
    assert_eq!(row[15..24].trim(), "30.00");
    assert_eq!(row[44..53].trim(), "50.00");
    assert_eq!(row[54..63].trim(), "35.00");
}
