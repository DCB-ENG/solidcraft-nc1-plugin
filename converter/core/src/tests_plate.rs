#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::{plate::*, *};
fn options(mode: Mode) -> ExportOptions {
    ExportOptions {
        part_mark: "PLATE_TEST".into(),
        grade: "TEST_ONLY".into(),
        quantity: 1,
        profile: "PL10*100".into(),
        mode,
        orientation_confirmed: true,
    }
}
fn dxf(entities: &str) -> String {
    format!("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n{entities}0\nENDSEC\n0\nEOF\n")
}
fn poly(points: &[(f64, f64, f64)]) -> String {
    let mut s = format!("0\nLWPOLYLINE\n8\nCUT\n90\n{}\n70\n1\n", points.len());
    for (x, y, b) in points {
        s += &format!("10\n{x}\n20\n{y}\n42\n{b}\n");
    }
    s
}
fn dxfo() -> DxfOptions {
    DxfOptions { units: "mm".into(), cutting_layer: "CUT".into(), cutting_layers: vec![], thickness_mm: 10.0 }
}
fn rect() -> String {
    poly(&[(0.0, 0.0, 0.0), (200.0, 0.0, 0.0), (200.0, 100.0, 0.0), (0.0, 100.0, 0.0)])
}
#[test]
fn full_sheet_plate_step_and_dxf_preserve_profile_and_holes() {
    let outer = Loop2 {
        segs: vec![
            Seg2::Line { a: Vec2::ZERO, b: Vec2::new(3000.0, 0.0) },
            Seg2::Line { a: Vec2::new(3000.0, 0.0), b: Vec2::new(3000.0, 1400.0) },
            Seg2::Arc { center: Vec2::new(2900.0, 1400.0), radius: 100.0, start: 0.0, sweep: std::f64::consts::FRAC_PI_2 },
            Seg2::Line { a: Vec2::new(2900.0, 1500.0), b: Vec2::new(0.0, 1500.0) },
            Seg2::Line { a: Vec2::new(0.0, 1500.0), b: Vec2::ZERO },
        ],
    };
    let region = Region2 { outer, holes: vec![Loop2::circle(Vec2::new(2800.1254, 1280.6253), 12.5031).reversed()] };
    let body = build(&region, 10.0, 0.0).unwrap();
    let step = kernel::step_export(&[&body], "3000 x 1500 plate, radius and drill").unwrap();
    let polyline = poly(&[
        (0.0, 0.0, 0.0),
        (3000.0, 0.0, 0.0),
        (3000.0, 1400.0, (std::f64::consts::PI / 8.0).tan()),
        (2900.0, 1500.0, 0.0),
        (0.0, 1500.0, 0.0),
    ]);
    let drawing = dxf(&(polyline + "0\nCIRCLE\n8\nCUT\n10\n2800.1254\n20\n1280.6253\n40\n12.5031\n"));
    let inputs = [PlateConversion::detected_step(&step).unwrap(), PlateConversion::from_dxf(&drawing, &dxfo()).unwrap()];
    let batch = plate_batch::DxfBatch::from_dxf(&drawing, &dxfo()).unwrap();
    for plate in [&inputs[0], &inputs[1], batch.part(0).unwrap()] {
        let analysis = plate.analyze().unwrap();
        assert_eq!(analysis["suggested_profile"], "PL10*1500");
        assert_eq!(analysis["holes"].as_array().unwrap().len(), 1);
        for mode in [Mode::Strict, Mode::Procam] {
            let o = ExportOptions { profile: "PL10*1500".into(), ..options(mode) };
            let nc1 = plate.export(&o).unwrap();
            let decoded = plate_writer::decode(&nc1).unwrap();
            assert_eq!([decoded.length_mm, decoded.width_mm], [3000.0, 1500.0]);
            verify::equivalent_plate_regions(&region, &decoded.region, 0.0).unwrap();
            assert!(nc1.contains("\r\nBO\r\n") && nc1.lines().all(|line| line.len() <= 80));
        }
    }
}
#[test]
fn plate_rectangle_drill_step_dxf_same_coordinates_and_modes() {
    // STEP fixture built independently by box and Boolean drill, not DXF reader.
    let body = kernel::box_solid(Vec3::ZERO, Vec3::new(200.0, 10.0, 100.0)).unwrap();
    let drill = kernel::cylinder(Vec3::new(40.0, -1.0, 30.0), Vec3::Y, 8.0, 12.0).unwrap();
    let body = kernel::boolean(&body, &drill, kernel::BoolOp::Cut).unwrap().unwrap();
    let step = kernel::step_export(&[&body], "independent plate drill").unwrap();
    let s = PlateConversion::from_step(&step, Orientation::default()).unwrap();
    let d = PlateConversion::from_dxf(&dxf(&(rect() + "0\nCIRCLE\n8\nCUT\n10\n40\n20\n30\n40\n8\n")), &dxfo()).unwrap();
    let measured = d.plate().unwrap().region;
    let mut same_area_wrong_hole = measured.clone();
    same_area_wrong_hole.holes[0] = Loop2::circle(Vec2::new(50.0, 30.0), 8.0).reversed();
    assert!(verify::equivalent_plate_regions(&measured, &same_area_wrong_hole, 0.0005).is_err());
    for c in [&s, &d] {
        let p = c.plate().unwrap();
        assert!((p.region.area() - (20000.0 - 64.0 * std::f64::consts::PI)).abs() < 0.002);
        assert_eq!(p.thickness_mm, 10.0);
        for mode in [Mode::Strict, Mode::Procam] {
            let text = c.export(&options(mode)).unwrap();
            assert!(text.contains("\r\n  B\r\n"));
            assert!(text.contains("40.00"));
            assert!(text.contains("30.00"));
            assert!(text.contains("16.00"));
            assert!(!text.replace("\r\n", "").contains('\n'));
            assert!(text.lines().all(|l| l.len() <= 80));
            assert_eq!(text.split("\r\n").filter(|l| *l == "AK").count(), 1);
            assert_eq!(text.split("\r\n").filter(|l| *l == "BO").count(), 1);
            assert_eq!(text.split("\r\n").nth(14).unwrap().trim(), "10.00");
        }
    }
}
#[test]
fn plate_arcs_cutout_and_signed_ik() {
    let outer = poly(&[(0.0, 0.0, 0.0), (150.0, 0.0, 1.0), (150.0, 100.0, 0.0), (0.0, 100.0, 0.0)]);
    let inner = poly(&[(40.0, 30.0, 0.0), (70.0, 30.0, 1.0), (70.0, 50.0, 0.0), (40.0, 50.0, 0.0)]);
    let c = PlateConversion::from_dxf(&dxf(&(outer + &inner)), &dxfo()).unwrap();
    let p = c.plate().unwrap();
    assert!((p.length_mm - 200.0).abs() < 0.002);
    assert_eq!(p.region.holes.len(), 1);
    let step = kernel::step_export(&[&build(&p.region, 10.0, 0.0).unwrap()], "analytic line arc cutout plate").unwrap();
    let s = PlateConversion::from_step(&step, Orientation::default()).unwrap();
    for c in [&c, &s] {
        for mode in [Mode::Strict, Mode::Procam] {
            let text = c.export(&options(mode)).unwrap();
            assert!(text.contains("\r\nIK\r\n"));
            assert!(!text.contains("\r\nBO\r\n"));
            let decoded = super::plate_writer::decode(&text).unwrap();
            assert!((decoded.region.area() - p.region.area()).abs() < 0.002);
            let ik = text.split("\r\nIK\r\n").nth(1).unwrap();
            assert_eq!(ik.as_bytes()[13], if matches!(mode, Mode::Strict) { b'u' } else { b' ' });
            assert!(ik.contains("-10.00"), "Internal arcs must follow the standard's clockwise contour in both output modes");
        }
    }
}
#[test]
fn plate_dxf_unicode_annotations_do_not_change_cutting_geometry() {
    // Synthetic UTF-8 text on an explicitly excluded layer. This is text DXF,
    // not a binary file, and the labels must never become cutting or SI records.
    let cut = rect() + "0\nCIRCLE\n8\nCUT\n10\n40\n20\n30\n40\n8\n";
    let drawing = dxf(&(cut.clone() + "0\nTEXT\n8\nNOTES\n10\n40\n20\n10\n40\n3\n1\nØ16 — vérifier\n"));
    let plain = PlateConversion::from_dxf(&dxf(&cut), &dxfo()).unwrap();
    let annotated = PlateConversion::from_dxf(&drawing, &dxfo()).unwrap();
    let batch = plate_batch::DxfBatch::from_dxf(&drawing, &dxfo()).unwrap();
    assert_eq!(batch.part_count(), 1);
    for mode in [Mode::Strict, Mode::Procam] {
        let expected = plain.export(&options(mode)).unwrap();
        assert!(expected.is_ascii());
        assert_eq!(annotated.export(&options(mode)).unwrap(), expected);
        assert_eq!(batch.part(0).unwrap().export(&options(mode)).unwrap(), expected);
    }
    let selected_notes =
        DxfOptions { cutting_layer: String::new(), cutting_layers: vec!["CUT".into(), "NOTES".into()], ..dxfo() };
    assert!(PlateConversion::from_dxf(&drawing, &selected_notes).err().unwrap().contains("Unsupported"));
    assert!(plate_batch::DxfBatch::from_dxf(&drawing, &selected_notes).is_err());
    // Unicode acceptance is for text values, not replacement of numeric data.
    assert!(PlateConversion::from_dxf(&dxf(&cut.replace("40\n8\n", "40\n８\n")), &dxfo()).is_err());
    assert!(PlateConversion::from_dxf(&format!("AutoCAD Binary DXF\r\n{drawing}"), &dxfo()).is_err());
    assert!(PlateConversion::from_dxf(&format!("{}\n{drawing}", " ".repeat(2 * 1024 * 1024)), &dxfo()).is_err());
}
#[test]
fn plate_dxf_refusals_are_explicit() {
    for bad in [
        rect() + "0\nSPLINE\n8\nCUT\n",
        rect() + "0\nINSERT\n8\nCUT\n",
        rect()
            + &poly(&[(20.0, 20.0, 0.0), (50.0, 20.0, 0.0), (50.0, 50.0, 0.0), (20.0, 50.0, 0.0)])
            + &poly(&[(25.0, 25.0, 0.0), (30.0, 25.0, 0.0), (30.0, 30.0, 0.0), (25.0, 30.0, 0.0)]),
        poly(&[(0.0, 0.0, 0.0), (100.0, 100.0, 0.0), (0.0, 100.0, 0.0), (100.0, 0.0, 0.0)]),
        rect().replace("70\n1", "70\n0"),
        rect().replace("20\n100", "20\nNaN"),
        rect() + "0\nLINE\n8\nCUT\n10\n12\n20\n13\n11\n25\n21\n15\n",
    ] {
        assert!(PlateConversion::from_dxf(&dxf(&bad), &dxfo()).is_err(), "{bad}");
    }
    let mut o = dxfo();
    o.units = "inch".into();
    assert!(PlateConversion::from_dxf(&dxf(&rect()), &o).is_err());
    o = dxfo();
    o.thickness_mm = 0.0;
    assert!(PlateConversion::from_dxf(&dxf(&rect()), &o).is_err());
    let c = PlateConversion::from_dxf(&dxf(&rect()), &dxfo()).unwrap();
    let mut o = options(Mode::Strict);
    o.orientation_confirmed = false;
    assert!(c.export(&o).is_err());
    o.orientation_confirmed = true;
    o.grade = "A\r\nBO".into();
    assert!(c.export(&o).is_err());
}
#[test]
fn plate_blind_pocket_bevel_assembly_refused_and_rounding_preserved() {
    let body = kernel::box_solid(Vec3::ZERO, Vec3::new(200.0, 10.0, 100.0)).unwrap();
    let tool = kernel::cylinder(Vec3::new(40.0, -1.0, 30.0), Vec3::Y, 8.0, 6.0).unwrap();
    let blind = kernel::boolean(&body, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    let text = kernel::step_export(&[&blind], "blind pocket").unwrap();
    assert!(PlateConversion::from_step(&text, Orientation::default()).is_err());
    let text = kernel::step_export(&[&body, &body], "assembly").unwrap();
    assert!(PlateConversion::from_step(&text, Orientation::default()).is_err());
    let plane = Plane::new(Vec3::ZERO, Vec3::X, Vec3::Z).unwrap();
    let region = Region2 {
        outer: Loop2::polygon(&[Vec2::ZERO, Vec2::new(200.0, 0.0), Vec2::new(200.0, 100.0), Vec2::new(0.0, 100.0)]),
        holes: vec![],
    };
    let bevel = kernel::extrude_tapered(&plane, &region, 10.0, 1.0, 5.0_f64.to_radians()).unwrap();
    let text = kernel::step_export(&[&bevel], "tapered square plate sides").unwrap();
    assert!(PlateConversion::from_step(&text, Orientation::default()).is_err());
    let c = PlateConversion::from_dxf(&dxf(&(rect() + "0\nCIRCLE\n8\nCUT\n10\n40.0049\n20\n30\n40\n8\n")), &dxfo()).unwrap();
    let check_precision = |c: &PlateConversion| {
        let p = c.plate().unwrap();
        let two = super::plate_writer::write(&p, &options(Mode::Strict)).unwrap();
        let rounded = super::plate_writer::decode(&two).unwrap();
        let source = build(&p.region, p.thickness_mm, 0.0).unwrap();
        let target = build(&rounded.region, rounded.thickness_mm, 0.0).unwrap();
        assert!(
            verify::equivalent_plate(&source, &target).is_err(),
            "two-decimal loss must still fail the original total budget"
        );
        for mode in [Mode::Strict, Mode::Procam] {
            let text = c.export(&options(mode)).unwrap();
            assert_ne!(text, two);
            let rounded = super::plate_writer::decode(&text).unwrap();
            verify::equivalent_plate(&source, &build(&rounded.region, rounded.thickness_mm, 0.0).unwrap()).unwrap();
            assert!(
                text.split("\r\n")
                    .filter(|l| l.starts_with("  v ") || l.starts_with("    ") && l.len() > 11)
                    .all(|l| l.len() == 74 || l.len() == 34)
            );
        }
    };
    check_precision(&c);
    let combined =
        PlateConversion::from_dxf(&dxf(&(rect() + "0\nCIRCLE\n8\nCUT\n10\n40.00108\n20\n30\n40\n8.00108\n")), &dxfo()).unwrap();
    check_precision(&combined);
}
#[test]
fn plate_multiple_exact_layers_preserve_all_cuts_and_refuse_ambiguous_selection() {
    let inner = poly(&[(40.0, 30.0, 0.0), (90.0, 30.0, 0.0), (90.0, 65.0, 0.0), (40.0, 65.0, 0.0)]);
    let text = dxf(&(rect() + &inner.replace("8\nCUT", "8\nINTERIOR") + "0\nSPLINE\n8\nTEXT\n"));
    let mut o = dxfo();
    o.cutting_layer.clear();
    o.cutting_layers = vec!["CUT".into(), "INTERIOR".into()];
    let c = PlateConversion::from_dxf(&text, &o).unwrap();
    assert_eq!(c.plate().unwrap().region.holes.len(), 1);
    let legacy = PlateConversion::from_dxf(&dxf(&(rect() + &inner)), &dxfo()).unwrap();
    for mode in [Mode::Strict, Mode::Procam] {
        assert_eq!(c.export(&options(mode)).unwrap(), legacy.export(&options(mode)).unwrap());
    }
    for layers in [vec!["CUT", "MISSING"], vec!["CUT", "CUT"], vec!["CUT", ""], vec!["CUT", "INTERIOR", "TEXT"]] {
        o.cutting_layers = layers.into_iter().map(String::from).collect();
        assert!(PlateConversion::from_dxf(&text, &o).is_err());
    }
    o.cutting_layers = vec!["CUT".into()];
    o.cutting_layer = "CUT".into();
    assert!(PlateConversion::from_dxf(&text, &o).is_err());
    let json = r#"{"units":"mm","cutting_layers":["CUT","INTERIOR"],"thickness_mm":10}"#;
    let o: DxfOptions = serde_json::from_str(json).unwrap();
    PlateConversion::from_dxf(&text, &o).unwrap();
}
#[test]
fn plate_import_never_applies_section_stock_alignment() {
    let mut holes = vec![
        Loop2::polygon(&[Vec2::new(10.0, 10.0), Vec2::new(190.0, 10.0), Vec2::new(190.0, 90.0), Vec2::new(10.0, 90.0)])
            .reversed(),
    ];
    for x in [5.0, 195.0] {
        for y in [20.0, 40.0, 60.0, 80.0] {
            holes.push(Loop2::circle(Vec2::new(x, y), 1.0).reversed());
        }
    }
    let region = Region2 {
        outer: Loop2::polygon(&[Vec2::ZERO, Vec2::new(200.0, 0.0), Vec2::new(200.0, 100.0), Vec2::new(0.0, 100.0)]),
        holes,
    };
    let b = build(&region, 10.0, 0.0).unwrap();
    let step = kernel::step_export(&[&b], "plate with ring and eight drills; not tube stock").unwrap();
    let c = PlateConversion::from_step(&step, Orientation::default()).unwrap();
    let p = c.plate().unwrap();
    assert!((p.length_mm - 200.0).abs() < 0.002);
    assert!((p.width_mm - 100.0).abs() < 0.002);
    assert_eq!(p.region.holes.len(), 9);
}
#[test]
fn plate_signed_bulges_inch_units_layer_selection_and_direction() {
    let clockwise = poly(&[(0.0, 0.0, 0.0), (0.0, 100.0, 0.0), (150.0, 100.0, -1.0), (150.0, 0.0, 0.0)]);
    let c = PlateConversion::from_dxf(&dxf(&(clockwise + "0\nSPLINE\n8\nANNOTATION\n")), &dxfo()).unwrap();
    assert!((c.plate().unwrap().length_mm - 200.0).abs() < 0.002);
    c.export(&options(Mode::Strict)).unwrap();
    let inches = poly(&[(0.0, 0.0, 0.0), (8.0, 0.0, 0.0), (8.0, 4.0, 0.0), (0.0, 4.0, 0.0)]);
    let text = dxf(&inches).replace("$INSUNITS\n70\n4", "$INSUNITS\n70\n1");
    let mut o = dxfo();
    o.units = "inch".into();
    let c = PlateConversion::from_dxf(&text, &o).unwrap();
    assert!((c.plate().unwrap().length_mm - 203.2).abs() < 1e-7);
    let body = kernel::box_solid(Vec3::new(20.0, 3.0, 50.0), Vec3::new(220.0, 13.0, 150.0)).unwrap();
    let step = kernel::step_export(&[&body], "translated plate with reversed X").unwrap();
    let c = PlateConversion::from_step(&step, Orientation { length_axis: Axis::NegX, up_axis: Axis::Z }).unwrap();
    let text = c.export(&options(Mode::Strict)).unwrap();
    assert_eq!(super::plate_writer::decode(&text).unwrap().origin, Vec3::ZERO);
}
#[test]
fn plate_refuses_touching_loops_unsupported_groups_and_gaps() {
    for entities in [
        rect() + "0\nCIRCLE\n8\nCUT\n10\n8\n20\n30\n40\n8\n",
        rect() + "0\nCIRCLE\n8\nCUT\n10\n40\n20\n30\n40\n8\n0\nCIRCLE\n8\nCUT\n10\n56\n20\n30\n40\n8\n",
        rect().replace("90\n4", "90\n4\n999\nunknown cutting data"),
        rect().replace("70\n1", "70\n1\n38\n2"),
        rect().replace("70\n1", "70\n1\n230\n-1"),
        rect().replace("70\n1", "70\n1\n42\n1"),
        rect() + "0\nELLIPSE\n8\nCUT\n",
        "0\nLINE\n8\nCUT\n10\n0\n20\n0\n11\n100\n21\n0\n0\nLINE\n8\nCUT\n10\n100.001\n20\n0\n11\n0\n21\n0\n".into(),
    ] {
        assert!(PlateConversion::from_dxf(&dxf(&entities), &dxfo()).is_err(), "{entities}");
    }
}

#[test]
fn dxf_batch_assigns_holes_localises_and_preserves_single_writer() {
    use crate::plate_batch::DxfBatch;
    let shape = |x: f64| {
        poly(&[(x, 0.0, 0.0), (x + 80.0, 0.0, 0.0), (x + 80.0, 50.0, 0.0), (x, 50.0, 0.0)])
            + &format!("0\nCIRCLE\n8\nCUT\n10\n{}\n20\n20\n40\n5\n", x + 20.0)
    };
    let a = shape(-100.0);
    let b = shape(150.0);
    assert!(PlateConversion::from_dxf(&dxf(&(a.clone() + &b)), &dxfo()).is_err());
    let batch = DxfBatch::from_dxf(&dxf(&(a.clone() + &b)), &dxfo()).unwrap();
    let reversed = DxfBatch::from_dxf(&dxf(&(b + &a)), &dxfo()).unwrap();
    let summaries = batch.analyses().unwrap();
    assert_eq!(summaries.as_array().unwrap().len(), 2);
    assert_eq!(summaries[0]["drawing_bounds_mm"], serde_json::json!([-100.0, 0.0, -20.0, 50.0]));
    for i in 0..2 {
        let plate = batch.part(i).unwrap().plate().unwrap();
        assert!(plate.origin.x.abs() < 0.001);
        assert_eq!(plate.region.holes.len(), 1);
        for mode in [Mode::Strict, Mode::Procam] {
            let mut options = options(mode);
            options.profile = batch.part(i).unwrap().analyze().unwrap()["suggested_profile"].as_str().unwrap().into();
            let output = batch.part(i).unwrap().export(&options).unwrap();
            assert_eq!(output, reversed.part(i).unwrap().export(&options).unwrap());
            let decoded = super::plate_writer::decode(&output).unwrap();
            assert_eq!(decoded.region.holes.len(), 1);
            let (center, radius) = circle(&decoded.region.holes[0]).unwrap();
            assert!(center.dist(Vec2::new(20.0, 20.0)) < 0.001);
            assert!((radius - 5.0).abs() < 0.001);
        }
    }
    assert!(batch.part(2).is_err());
}
#[test]
fn dxf_batch_refuses_touching_overlapping_nested_unknown_and_invalid_parts() {
    use crate::plate_batch::DxfBatch;
    let rect = |x: f64, y: f64, w: f64, h: f64| poly(&[(x, y, 0.0), (x + w, y, 0.0), (x + w, y + h, 0.0), (x, y + h, 0.0)]);
    for entities in [
        rect(0.0, 0.0, 80.0, 50.0) + &rect(80.0, 0.0, 80.0, 50.0),
        rect(0.0, 0.0, 80.0, 50.0) + &rect(60.0, 20.0, 80.0, 50.0),
        rect(0.0, 0.0, 80.0, 50.0) + &rect(5.0, 5.0, 50.0, 30.0) + &rect(10.0, 10.0, 20.0, 10.0),
        rect(0.0, 0.0, 80.0, 50.0) + &rect(80.005, 0.0, 80.0, 50.0),
        rect(0.0, 0.0, 80.0, 50.0) + &rect(120.0, 0.0, 5.0, 4.0),
        rect(0.0, 0.0, 80.0, 50.0) + "0\nSPLINE\n8\nCUT\n",
        (0..17).map(|i| rect(i as f64 * 100.0, 0.0, 80.0, 50.0)).collect::<String>(),
    ] {
        assert!(DxfBatch::from_dxf(&dxf(&entities), &dxfo()).is_err(), "{entities}");
    }
}
#[test]
fn dxf_batch_inch_units_and_per_part_confirmation() {
    use crate::plate_batch::DxfBatch;
    let text = dxf(&(poly(&[(0.0, 0.0, 0.0), (3.0, 0.0, 0.0), (3.0, 2.0, 0.0), (0.0, 2.0, 0.0)])
        + &poly(&[(5.0, 0.0, 0.0), (8.0, 0.0, 0.0), (8.0, 2.0, 0.0), (5.0, 2.0, 0.0)])))
    .replace("70\n4\n", "70\n1\n");
    let mut dx = dxfo();
    dx.units = "inch".into();
    let batch = DxfBatch::from_dxf(&text, &dx).unwrap();
    for i in 0..2 {
        let part = batch.part(i).unwrap();
        assert!((part.plate().unwrap().length_mm - 76.2).abs() < 0.001);
        let mut o = options(Mode::Strict);
        o.orientation_confirmed = false;
        assert!(part.export(&o).is_err());
    }
}

#[test]
fn plate_dense_analytic_outline_rechecks_without_relaxing_precision() {
    // Independent high-complexity sketch: 384 alternating radii and two holes.
    // Exceeds both former 256-face / 1024-edge caps; stays under 512 spans.
    let points = (0..384)
        .map(|i| {
            let angle = i as f64 * std::f64::consts::TAU / 384.0;
            let r = if i % 2 == 0 { 90.0 } else { 87.0 };
            Vec2::new(r * angle.cos(), r * angle.sin())
        })
        .collect::<Vec<_>>();
    let outer = Loop2::polygon(&points);
    let region = Region2 {
        outer,
        holes: vec![Loop2::circle(Vec2::ZERO, 12.0).reversed(), Loop2::circle(Vec2::new(30.0, 0.0), 4.0).reversed()],
    };
    let body = build(&region, 8.0, 0.0).unwrap();
    assert!(body.face_count() > 256 && body.face_count() <= 512);
    assert!(body.edge_count() > 1024 && body.edge_count() <= 2048);
    let step = kernel::step_export(&[&body], "dense analytic plate regression").unwrap();
    let c = PlateConversion::from_step(&step, Orientation::default()).unwrap();
    let plate = c.plate().unwrap();
    assert_eq!(plate.region.outer.segs.len(), 384);
    assert_eq!(plate.region.holes.len(), 2);
    assert_eq!(plate.thickness_mm, 8.0);
    for mode in [Mode::Strict, Mode::Procam] {
        let mut o = options(mode);
        o.profile = c.analyze().unwrap()["suggested_profile"].as_str().unwrap().into();
        let output = c.export(&o).unwrap();
        let decoded = super::plate_writer::decode(&output).unwrap();
        assert_eq!(decoded.region.outer.segs.len(), 384);
        assert_eq!(decoded.region.holes.len(), 2);
        for change in 0..5 {
            let mut changed = plate.clone();
            match change {
                0 => {
                    changed.region.holes.pop();
                }
                1 => changed.region.holes.push(Loop2::circle(Vec2::new(-30.0, 0.0), 4.0).reversed()),
                2 => changed.region.holes[0] = Loop2::circle(Vec2::ZERO, 12.01).reversed(),
                3 => changed.region.holes[1] = Loop2::circle(Vec2::new(31.0, 0.0), 4.0).reversed(),
                _ => {
                    let offset = Vec2::new(0.01, 0.0);
                    if let Seg2::Line { a, b } = changed.region.outer.segs[20] {
                        changed.region.outer.segs[20] = Seg2::Line { a: a + offset, b };
                    }
                    if let Seg2::Line { a, b } = changed.region.outer.segs[19] {
                        changed.region.outer.segs[19] = Seg2::Line { a, b: b + offset };
                    }
                }
            }
            let text = super::plate_writer::write_precision(&changed, &o, 5).unwrap();
            assert!(c.verify_output(&plate, &text).is_err(), "Changed dense plate cut {change} must not pass");
        }
        let wrong_thickness = output.replacen("    8.00", "    8.01", 1);
        assert_ne!(wrong_thickness, output);
        assert!(c.verify_output(&plate, &wrong_thickness).is_err());
    }
    let dense = Loop2::polygon(
        &(0..512)
            .map(|i| {
                let angle = i as f64 * std::f64::consts::TAU / 512.0;
                Vec2::new(90.0 * angle.cos(), 90.0 * angle.sin())
            })
            .collect::<Vec<_>>(),
    );
    let excessive = Region2 { outer: dense, holes: vec![] };
    assert!(PlateConversion::from_region(&excessive, 8.0).err().unwrap().contains("512 faces / 2048 edges"));
    let large = kernel::box_solid(Vec3::ZERO, Vec3::new(3200.0, 8.0, 1500.0)).unwrap();
    let step = kernel::step_export(&[&large], "oversize plate still refused").unwrap();
    assert!(PlateConversion::from_step(&step, Orientation::default()).err().unwrap().contains("3400 mm limit"));
}
