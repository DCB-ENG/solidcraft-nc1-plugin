#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
use super::*;
use kernel::prismatic_section_edges;
const TOL: f64 = 1e-7;

#[test]
fn bounded_projection_keeps_long_lines_and_refuses_invalid_or_unprovable_budgets() {
    let b = kernel::box_solid(Vec3::ZERO, Vec3::new(9000.0, 150.0, 300.0)).unwrap();
    let indices: Vec<_> = (0..b.edge_count()).collect();
    let tight = b.planar_edges_with_tolerance(&Plane::XY, &indices, 0.00001);
    assert_eq!(tight.iter().filter(|edge| edge.is_some()).count(), 8);
    assert!(tight.iter().flatten().flatten().all(|s| matches!(s, Seg2::Line { .. })));
    for budget in [0.0, -1.0, f64::NAN, f64::INFINITY, 1.0, 1e-20] {
        assert!(b.planar_edges_with_tolerance(&Plane::XY, &indices, budget).iter().all(Option::is_none));
    }
    assert!(b.planar_edges_with_tolerance(&Plane::XY, &[usize::MAX], 0.00001)[0].is_none());
    assert_eq!(b.planar_edges(&Plane::XY, &indices).iter().filter(|edge| edge.is_some()).count(), 8);
}

#[test]
fn section_curves_rational_sweep_declines_mixed_weights_and_twisted_controls() {
    // Independent RHS generated from nominal dimensions, then re-encoded as
    // eight rational spline corner surfaces by sampled_stock_fixture.py.
    let text = include_str!("../../examples/section_reader_rhs_spline.step");
    let plane = Plane::new(Vec3::new(175., 0., 0.), Vec3::Y, Vec3::Z).unwrap();
    let read = |text: &str| {
        let imported = kernel::step_import(text).unwrap();
        prismatic_section_edges(&imported.bodies[0].body, &plane).unwrap()
    };
    assert!(read(text).is_some());
    let weights = text.replacen("RATIONAL_B_SPLINE_SURFACE(((1.0,1.0)", "RATIONAL_B_SPLINE_SURFACE(((1.0,0.9)", 1);
    assert_ne!(weights, text);
    assert!(read(&weights).is_none());
    let row = text.split_once("B_SPLINE_SURFACE(2,1,((#").unwrap().1;
    let id = row.split_once(",#").unwrap().1.split(')').next().unwrap();
    let prefix = format!("#{id}=CARTESIAN_POINT('',(");
    let coordinates = text.split_once(&prefix).unwrap().1.split_once(");").unwrap().0;
    let coordinates = coordinates.strip_suffix(')').unwrap();
    let values: Vec<f64> = coordinates.split(',').map(|n| n.parse().unwrap()).collect();
    let original = format!("{prefix}{coordinates}));");
    let changed = format!("{prefix}{},{},{}));", values[0], values[1] + 0.2, values[2]);
    let twisted = text.replacen(&original, &changed, 1);
    assert_ne!(twisted, text);
    assert!(read(&twisted).is_none());
}

#[test]
fn section_curves_box_keeps_all_four_actual_sides_and_declines_end_station() {
    let b = kernel::box_solid(Vec3::ZERO, Vec3::new(20., 10., 8.)).unwrap();
    let p = Plane::new(Vec3::new(7., 0., 0.), Vec3::Y, Vec3::Z).unwrap();
    let edges = prismatic_section_edges(&b, &p).unwrap().unwrap();
    assert_eq!(edges.len(), 4);
    for point in [Vec2::ZERO, Vec2::new(10., 0.), Vec2::new(10., 8.), Vec2::new(0., 8.)] {
        assert_eq!(edges.iter().filter(|s| s.start().dist(point) < TOL || s.end().dist(point) < TOL).count(), 2);
    }
    assert!(prismatic_section_edges(&b, &Plane::YZ).unwrap().is_none());
    assert!(b.validity().is_empty());
}

#[test]
fn section_curves_hollow_cylinder_preserves_both_complete_circles() {
    let outer = kernel::cylinder(Vec3::ZERO, Vec3::X, 6., 30.).unwrap();
    let tool = kernel::cylinder(Vec3::new(-1., 0., 0.), Vec3::X, 3., 32.).unwrap();
    let b = kernel::boolean(&outer, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    let p = Plane::new(Vec3::new(12., 0., 0.), Vec3::Y, Vec3::Z).unwrap();
    let edges = prismatic_section_edges(&b, &p).unwrap().unwrap();
    for r in [3., 6.] {
        let sweep: f64 = edges
            .iter()
            .filter_map(|s| match s {
                Seg2::Arc { radius, sweep, .. } if (*radius - r).abs() < TOL => Some(sweep.abs()),
                _ => None,
            })
            .sum();
        assert!((sweep - std::f64::consts::TAU).abs() < 1e-8);
    }
    assert!(prismatic_section_edges(&b, &Plane::XZ).unwrap().is_none());
}

#[test]
fn section_curves_remote_bore_and_freeform_surfaces_use_general_reader() {
    let b = kernel::box_solid(Vec3::ZERO, Vec3::new(40., 10., 10.)).unwrap();
    let tool = kernel::cylinder(Vec3::new(30., -1., 5.), Vec3::Y, 2., 12.).unwrap();
    let b = kernel::boolean(&b, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
    let p = Plane::new(Vec3::new(5., 0., 0.), Vec3::Y, Vec3::Z).unwrap();
    assert!(prismatic_section_edges(&b, &p).unwrap().is_none());
    let sphere = kernel::sphere(Vec3::ZERO, 10.).unwrap();
    assert!(prismatic_section_edges(&sphere, &p).unwrap().is_none());
}
