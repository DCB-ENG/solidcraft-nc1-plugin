//! Local test/fixture helper; the browser calls the same library.
use step_dstv_core::*;
fn run() -> std::result::Result<(), String> {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut take_flag = |flag: &str| {
        if let Some(i) = args.iter().position(|s| s == flag) {
            args.remove(i);
            true
        } else {
            false
        }
    };
    let tube_reverse_length = take_flag("--tube-reverse-length");
    let tube_reverse_up = take_flag("--tube-reverse-up");
    let plate_orientation = if let Some(i) = args.iter().position(|s| s == "--plate-orientation") {
        if !matches!(args.first().map(String::as_str), Some("plate-analyze" | "plate-convert")) {
            return Err("--plate-orientation applies only to plate-analyze/plate-convert.".into());
        }
        let path = args.get(i + 1).ok_or("Give a plate orientation JSON path.")?;
        let json = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        let orientation = serde_json::from_str::<Orientation>(&json).map_err(|e| e.to_string())?;
        args.drain(i..=i + 1);
        orientation
    } else {
        Orientation::default()
    };
    if (tube_reverse_length || tube_reverse_up)
        && !matches!(args.first().map(String::as_str), Some("analyze" | "convert" | "convert-explicit"))
    {
        return Err("Tube face/end flags apply only to profiled-tube analyze/convert commands.".into());
    }
    let verification = if let Some(i) = args.iter().position(|s| s == "--mitre-tolerance") {
        let value = args.get(i + 1).ok_or("Give --mitre-tolerance a value in mm.")?.parse::<f64>().map_err(|e| e.to_string())?;
        args.drain(i..=i + 1);
        VerificationOptions::new(value)?
    } else {
        VerificationOptions::default()
    };
    match args.first().map(String::as_str) {
        Some("assembly-sample") => {
            print!("{}", assembly::sample(args.get(1).is_some_and(|s| s == "blocked"))?);
        }
        Some(command @ ("assembly-analyze" | "assembly-convert")) => {
            let text = std::fs::read_to_string(args.get(1).ok_or("Give STEP path")?).map_err(|e| e.to_string())?;
            let a = assembly::StepAssembly::from_step(&text, verification)?;
            if command == "assembly-analyze" {
                println!("{}", a.parts());
            } else {
                let index = args.get(2).ok_or("Give member index")?.parse::<usize>().map_err(|e| e.to_string())?;
                let request =
                    std::fs::read_to_string(args.get(3).ok_or("Give export options path")?).map_err(|e| e.to_string())?;
                let (options, features) = marking::parse_export_request(&request)?;
                print!("{}", a.export_part(index, &options, &features)?);
            }
        }
        Some("features-convert") => {
            let text = std::fs::read_to_string(args.get(1).ok_or("Give STEP path")?).map_err(|e| e.to_string())?;
            let request =
                std::fs::read_to_string(args.get(2).ok_or("Give export request JSON path")?).map_err(|e| e.to_string())?;
            let (options, features) = marking::parse_export_request(&request)?;
            let c = Conversion::from_step_detected(&text)?;
            print!("{}", c.export_with_features(&options, &features)?);
        }
        Some(command @ ("batch-analyze" | "batch-convert")) => {
            let text = std::fs::read_to_string(args.get(1).ok_or("Give DXF path")?).map_err(|e| e.to_string())?;
            let json = std::fs::read_to_string(args.get(2).ok_or("Give DXF options path")?).map_err(|e| e.to_string())?;
            let batch = plate_batch::DxfBatch::from_dxf(&text, &serde_json::from_str(&json).map_err(|e| e.to_string())?)?;
            if command == "batch-analyze" {
                println!("{}", batch.analyses()?);
            } else {
                let index = args.get(3).ok_or("Give part index")?.parse::<usize>().map_err(|e| e.to_string())?;
                let request =
                    std::fs::read_to_string(args.get(4).ok_or("Give export options path")?).map_err(|e| e.to_string())?;
                let (options, features) = marking::parse_export_request(&request)?;
                print!("{}", batch.part(index)?.export_with_features(&options, &features)?);
            }
        }
        Some("plate-sample") => {
            print!(
                "{}",
                plate::sample(args.get(1).map(String::as_str).unwrap_or("PLATE_RECT"), args.get(2).is_some_and(|s| s == "dxf"))?
            );
        }
        Some(command @ ("plate-analyze" | "plate-convert")) => {
            let path = args.get(1).ok_or("Give a plate STEP or DXF path")?;
            let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
            let c = if path.to_ascii_lowercase().ends_with(".dxf") {
                let json = std::fs::read_to_string(
                    args.get(2)
                        .ok_or("DXF needs an options JSON path: units, cutting_layers (or cutting_layer), thickness_mm")?,
                )
                .map_err(|e| e.to_string())?;
                plate::PlateConversion::from_dxf(&text, &serde_json::from_str(&json).map_err(|e| e.to_string())?)?
            } else {
                plate::PlateConversion::from_step(&text, plate_orientation)?
            };
            if command == "plate-analyze" {
                println!("{}", serde_json::to_string_pretty(&c.analyze()?).map_err(|e| e.to_string())?);
            } else {
                let json =
                    std::fs::read_to_string(args.last().ok_or("Give export options JSON path")?).map_err(|e| e.to_string())?;
                let (options, features) = marking::parse_export_request(&json)?;
                print!("{}", c.export_with_features(&options, &features)?);
            }
        }
        Some("inspect-json") => {
            let text = std::fs::read_to_string(args.get(1).ok_or("Give a STEP path.")?).map_err(|e| e.to_string())?;
            if text.len() > 10 * 1024 * 1024 {
                return Err("Read-only inspection is limited to 10 MiB of STEP.".into());
            }
            let imported = solidcraft_kernel::step_import(&text).map_err(|e| e.to_string())?;
            let mut bodies = Vec::new();
            for item in &imported.bodies {
                if item.body.face_count() > 512 {
                    return Err("Read-only inspection is limited to 512 faces per body.".into());
                }
                let mesh = item.body.tessellate(0.02).map_err(|e| e.to_string())?;
                let mut faces = Vec::new();
                for face in 0..item.body.face_count() {
                    let surface = match solidcraft_kernel::face_surface(&item.body, face) {
                        Some(solidcraft_kernel::FaceSurface::Plane { normal, point }) => {
                            serde_json::json!({"kind":"plane", "normal":normal, "point":point})
                        }
                        Some(solidcraft_kernel::FaceSurface::Cylinder { origin, axis, radius }) => {
                            serde_json::json!({"kind":"cylinder", "origin":origin, "axis":axis, "radius":radius,
                                "finite_extent":solidcraft_kernel::cylinder_face(&item.body, &mesh, face)})
                        }
                        other => serde_json::json!({"kind":"other", "description":format!("{other:?}")}),
                    };
                    let remove: Vec<_> = (0..item.body.face_count()).filter(|f| *f != face).collect();
                    let sheet = solidcraft_kernel::remove_faces(&item.body, &remove).map_err(|e| e.to_string())?;
                    let bb = sheet.outline_bounds();
                    let plane = sheet.planar_face(0);
                    let spans = plane.map(|p| sheet.planar_edges(&p, &(0..sheet.edge_count()).collect::<Vec<_>>()));
                    faces.push(serde_json::json!({"index":face,"surface":surface,"bounds":{"min":bb.min,"max":bb.max},"plane":plane,"spans":spans}));
                }
                bodies.push(serde_json::json!({"name":item.name, "closed":item.closed,
                    "mesh":{"positions":mesh.positions,"triangles":mesh.triangles,"tri_face":mesh.tri_face,"edges":mesh.edges,"edge_faces":mesh.edge_faces},
                    "validity_issues":item.body.validity(), "mesh_bounds":mesh.bounds(), "faces":faces}));
            }
            println!(
                "{}",
                serde_json::to_string_pretty(&serde_json::json!({"geometry_verified":false,
                    "purpose":"Read-only surface diagnostics; not NC1 export approval.",
                    "warnings":imported.warnings,"bodies":bodies}))
                .map_err(|e| e.to_string())?
            );
        }
        Some("sample-sections") => {
            let text = std::fs::read_to_string(args.get(1).ok_or("Give STEP path")?).map_err(|e| e.to_string())?;
            let imported = solidcraft_kernel::step_import(&text).map_err(|e| e.to_string())?;
            let b = &imported.bodies.first().ok_or("No body")?.body;
            let b = if args.get(2).is_some_and(|a| a == "y") {
                solidcraft_kernel::transform_matrix(b, [[0., -1., 0., 0.], [1., 0., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]])
                    .map_err(|e| e.to_string())?
            } else {
                b.clone()
            };
            println!("{}", section_sampling::inspect(&b)?);
        }
        Some("raw-preview") => {
            let text = std::fs::read_to_string(args.get(1).ok_or("Give a STEP path.")?).map_err(|e| e.to_string())?;
            println!("{}", step_preview::preview_step(&text)?);
        }
        Some("preview") => {
            let text = std::fs::read_to_string(args.get(1).ok_or("Give a STEP path.")?).map_err(|e| e.to_string())?;
            println!("{}", Conversion::from_step(&text, Orientation::default())?.preview()?);
        }
        Some("analyze") => {
            let text = std::fs::read_to_string(args.get(1).ok_or("Give a STEP path.")?).map_err(|e| e.to_string())?;
            let mut c = if args.get(2).is_some_and(|s| s == "explicit") {
                Conversion::from_step_with_verification(&text, Orientation::default(), verification)?
            } else {
                Conversion::from_step_detected_with_verification(&text, verification)?
            };
            if tube_reverse_length || tube_reverse_up {
                c.reorient_tube(tube_reverse_length, tube_reverse_up)?;
            }
            let analysis = c.analyze()?;
            println!("{}", serde_json::to_string_pretty(&analysis).map_err(|e| e.to_string())?);
        }
        Some("inspect") => {
            let text = std::fs::read_to_string(args.get(1).ok_or("Give a STEP path.")?).map_err(|e| e.to_string())?;
            let imported = solidcraft_kernel::step_import(&text).map_err(|e| e.to_string())?;
            println!("warnings: {:?}; bodies: {}", imported.warnings, imported.bodies.len());
            for (index, item) in imported.bodies.iter().enumerate() {
                println!("body {index}: {}; closed={}; faces={}", item.name, item.closed, item.body.face_count());
                for face in 0..item.body.face_count() {
                    println!("  {face}: {:?}", solidcraft_kernel::face_surface(&item.body, face));
                }
            }
            for (length, up) in [
                (Axis::X, Axis::Z),
                (Axis::X, Axis::Y),
                (Axis::Y, Axis::Z),
                (Axis::Y, Axis::X),
                (Axis::Z, Axis::Y),
                (Axis::Z, Axis::X),
            ] {
                let orientation = Orientation { length_axis: length, up_axis: up };
                let result = Conversion::from_step(&text, orientation).and_then(|c| c.analyze());
                println!("{orientation:?}: {result:?}");
            }
        }
        Some("sample") => {
            print!(
                "{}",
                sample_step_for(args.get(2).map(String::as_str).unwrap_or("RHS"), args.get(1).is_some_and(|s| s == "holes"))?
            );
        }
        Some(command @ ("convert" | "convert-explicit" | "convert-tube-header" | "writer-parity")) => {
            let path = args.get(1).ok_or("Give a STEP path.")?;
            let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
            let mut c = if command == "convert-explicit" {
                Conversion::from_step_with_verification(&text, Orientation::default(), verification)?
            } else {
                Conversion::from_step_detected_with_verification(&text, verification)?
            };
            if tube_reverse_length || tube_reverse_up {
                c.reorient_tube(tube_reverse_length, tube_reverse_up)?;
            }
            let analysis = c.analyze()?;
            let mode = match args.get(2).map(String::as_str).unwrap_or("strict") {
                "strict" => Mode::Strict,
                "procam" => Mode::Procam,
                _ => return Err("Mode must be strict or procam.".into()),
            };
            let options = ExportOptions {
                part_mark: args.get(4).cloned().unwrap_or_else(|| "TEST_01".into()),
                grade: args.get(5).cloned().unwrap_or_else(|| "C350".into()),
                quantity: args.get(6).map(|v| v.parse().map_err(|_| "Invalid quantity")).transpose()?.unwrap_or(2),
                profile: args.get(3).cloned().unwrap_or(analysis.suggested_profile),
                mode,
                orientation_confirmed: true,
            };
            if command == "writer-parity" {
                eprintln!("Historical serialization parity only; not a standard-coordinate or machine-acceptance check.");
            }
            print!(
                "{}",
                match command {
                    "writer-parity" => c.export_writer_parity(&options)?,
                    "convert-tube-header" => c.export_tube_header_mitres(&options)?,
                    _ => c.export(&options)?,
                }
            );
        }
        _ => {
            return Err(
                "Use probe sample [plain|holes] [RHS|PFC|EA|UA|UB|UC], probe inspect[-json] <path>, probe analyze <path> [explicit], or probe convert <path> [strict|procam] [designation]. Analyze/convert accept --mitre-tolerance <mm> (0.002–1.000; default 0.020).".into()
            );
        }
    }
    Ok(())
}
fn main() {
    if let Err(error) = run() {
        eprintln!("{error}");
        std::process::exit(1);
    }
}
