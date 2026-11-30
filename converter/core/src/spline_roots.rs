//! Narrow STEP evidence reader for rational, longitudinally extruded root nets.
//! The kernel remains the STEP importer. Its sampled analytic classification only
//! proposes a cylinder: positive-weight Bernstein bounds certify the whole net.
use super::*;
use std::collections::BTreeMap;

/// Reserved in every mitre comparison, including the decoded NC1 comparison.
pub(crate) const SURFACE_BUDGET: f64 = 0.0001;

#[derive(Debug)]
enum Value {
    Atom(String),
    List(Vec<Value>),
}
impl Value {
    fn list(&self) -> Result<&[Value]> {
        match self {
            Self::List(v) => Ok(v),
            _ => Err("Expected a STEP list.".into()),
        }
    }
    fn number(&self) -> Result<f64> {
        let Self::Atom(s) = self else {
            return Err("Expected a STEP number.".into());
        };
        let n: f64 = s.replace(['D', 'd'], "E").parse().map_err(err)?;
        if n.is_finite() { Ok(n) } else { Err("Non-finite STEP control data.".into()) }
    }
    fn integer(&self) -> Result<usize> {
        let n = self.number()?;
        if !(0.0..=8192.0).contains(&n) || n.fract() != 0.0 {
            return Err("Invalid STEP degree/multiplicity.".into());
        }
        Ok(n as usize)
    }
    fn reference(&self) -> Result<usize> {
        let Self::Atom(s) = self else {
            return Err("Expected a STEP reference.".into());
        };
        s.strip_prefix('#').ok_or("Expected a STEP reference.")?.parse().map_err(err)
    }
}

fn value(bytes: &[u8], at: &mut usize, depth: usize, work: &mut usize) -> Result<Value> {
    *work = work.checked_sub(1).ok_or("STEP root evidence exceeds its parsing budget.")?;
    if depth > 24 {
        return Err("STEP root evidence exceeds its nesting budget.".into());
    }
    while bytes.get(*at).is_some_and(u8::is_ascii_whitespace) {
        *at += 1;
    }
    if bytes.get(*at) == Some(&b'(') {
        *at += 1;
        let mut out = Vec::new();
        loop {
            while bytes.get(*at).is_some_and(u8::is_ascii_whitespace) {
                *at += 1;
            }
            if bytes.get(*at) == Some(&b')') {
                *at += 1;
                return Ok(Value::List(out));
            }
            if !out.is_empty() {
                if bytes.get(*at) != Some(&b',') {
                    return Err("Malformed STEP root list.".into());
                }
                *at += 1;
            }
            out.push(value(bytes, at, depth + 1, work)?);
        }
    }
    let start = *at;
    if bytes.get(*at) == Some(&b'\'') {
        *at += 1;
        loop {
            match bytes.get(*at) {
                Some(b'\'') if bytes.get(*at + 1) == Some(&b'\'') => *at += 2,
                Some(b'\'') => {
                    *at += 1;
                    break;
                }
                Some(_) => *at += 1,
                None => return Err("Unterminated STEP string.".into()),
            }
        }
    } else {
        while bytes.get(*at).is_some_and(|c| !b",() \t\r\n".contains(c)) {
            *at += 1;
        }
    }
    if *at == start {
        return Err("Empty STEP control value.".into());
    }
    Ok(Value::Atom(String::from_utf8(bytes[start..*at].to_vec()).map_err(err)?))
}

fn component(record: &str, name: &str) -> Result<Value> {
    let needle = format!("{name}(");
    let mut at = record.find(&needle).ok_or_else(|| format!("Root evidence requires {name}."))? + name.len();
    value(record.as_bytes(), &mut at, 0, &mut 32768)
}

/// Strip comments and quoted text from entity discovery, retaining the quoted
/// strings inside each record. Duplicate IDs, excessive entities and incomplete
/// records fail closed. The bounded parser runs before any control-net allocation.
fn records(text: &str) -> Result<BTreeMap<usize, String>> {
    let b = text.as_bytes();
    let mut i = 0;
    let mut out = BTreeMap::new();
    while i < b.len() {
        if b[i..].starts_with(b"/*") {
            i += 2;
            while i < b.len() && !b[i..].starts_with(b"*/") {
                i += 1;
            }
            if i == b.len() {
                return Err("Unterminated STEP comment.".into());
            }
            i += 2;
        } else if b[i] == b'\'' {
            i += 1;
            while i < b.len() {
                if b[i] == b'\'' {
                    i += 1;
                    if b.get(i) == Some(&b'\'') {
                        i += 1;
                    } else {
                        break;
                    }
                } else {
                    i += 1;
                }
            }
        } else if b[i] == b'#' {
            i += 1;
            let start = i;
            while b.get(i).is_some_and(u8::is_ascii_digit) {
                i += 1;
            }
            let id: usize = text[start..i].parse().map_err(err)?;
            while b.get(i).is_some_and(u8::is_ascii_whitespace) {
                i += 1;
            }
            if b.get(i) != Some(&b'=') {
                return Err("Malformed STEP entity.".into());
            }
            i += 1;
            let start = i;
            let mut quote = false;
            while i < b.len() {
                if b[i] == b'\'' {
                    quote = !quote;
                }
                if b[i] == b';' && !quote {
                    break;
                }
                i += 1;
            }
            if i == b.len() {
                return Err("Incomplete STEP entity.".into());
            }
            if out.insert(id, text[start..i].trim().to_ascii_uppercase()).is_some() || out.len() > 50000 {
                return Err("Duplicate STEP entity or entity work budget exceeded.".into());
            }
            i += 1;
        } else {
            i += 1;
        }
    }
    Ok(out)
}

fn point(records: &BTreeMap<usize, String>, v: &Value) -> Result<Vec3> {
    let p = component(records.get(&v.reference()?).ok_or("Missing STEP control point.")?, "CARTESIAN_POINT")?;
    let p = p.list()?.get(1).ok_or("Missing STEP coordinates.")?.list()?;
    if p.len() != 3 {
        return Err("Root controls must be 3D.".into());
    }
    let p = Vec3::new(p[0].number()?, p[1].number()?, p[2].number()?);
    if p.x.abs().max(p.y.abs()).max(p.z.abs()) > 1e7 {
        return Err("Root control magnitude exceeds its numerical budget.".into());
    }
    Ok(p)
}

type H = [f64; 3];
fn bezier(mut c: Vec<H>, degree: usize, mult: &[Value], knots: &[Value]) -> Result<Vec<Vec<H>>> {
    if knots.len() != mult.len() || !(2..=64).contains(&knots.len()) || !(1..=9).contains(&degree) || c.len() > 64 {
        return Err("Root knot/degree/control budget exceeded.".into());
    }
    let values: Vec<_> = knots.iter().map(Value::number).collect::<Result<_>>()?;
    let counts: Vec<_> = mult.iter().map(Value::integer).collect::<Result<_>>()?;
    if values.windows(2).any(|p| p[0] >= p[1])
        || counts[0] != degree + 1
        || counts[counts.len() - 1] != degree + 1
        || counts[1..counts.len() - 1].iter().any(|m| *m == 0 || *m > degree)
        || counts.iter().sum::<usize>() != c.len() + degree + 1
    {
        return Err("Only finite, increasing, clamped root knots are supported.".into());
    }
    let mut u: Vec<_> = values.iter().zip(&counts).flat_map(|(t, n)| std::iter::repeat_n(*t, *n)).collect();
    for (t, s) in values[1..values.len() - 1].iter().zip(&counts[1..counts.len() - 1]) {
        for _ in *s..degree {
            let k = u.iter().rposition(|v| v <= t).ok_or("Invalid root knot span.")?;
            let s = u.iter().filter(|v| *v == t).count();
            let mut q = vec![[0.0; 3]; c.len() + 1];
            q[..=k - degree].copy_from_slice(&c[..=k - degree]);
            q[k - s + 1..].copy_from_slice(&c[k - s..]);
            for i in k - degree + 1..=k - s {
                let alpha = (*t - u[i]) / (u[i + degree] - u[i]);
                if !alpha.is_finite() || !(0.0..=1.0).contains(&alpha) {
                    return Err("Unstable root knot insertion.".into());
                }
                q[i] = std::array::from_fn(|j| alpha * c[i][j] + (1.0 - alpha) * c[i - 1][j]);
            }
            c = q;
            u.insert(k + 1, *t);
        }
    }
    Ok((0..c.len() - degree).step_by(degree).map(|i| c[i..=i + degree].to_vec()).collect())
}

pub(crate) fn certify(text: &str, body: &kernel::Body) -> Result<()> {
    if text.len() > 10 * 1024 * 1024 || body.face_count() > 512 {
        return Err("Spline certificate input exceeds its geometry budget.".into());
    }
    if !text.to_ascii_uppercase().contains("B_SPLINE_SURFACE") {
        return Ok(());
    }
    let records = records(text)?;
    if records.values().any(|r| ["MAPPED_ITEM(", "TRANSFORMATION", "CONVERSION_BASED_UNIT("].iter().any(|kind| r.contains(kind)))
    {
        return Err("Spline certificates currently require direct, untransformed millimetre STEP solids.".into());
    }
    let units: Vec<_> = records.values().filter(|r| r.contains("LENGTH_UNIT(")).collect();
    if units.len() != 1
        || !units[0].chars().filter(|c| !c.is_ascii_whitespace()).collect::<String>().contains("SI_UNIT(.MILLI.,.METRE.)")
    {
        return Err("Spline certificates currently require explicit millimetre length units.".into());
    }
    let surfaces: Vec<_> = records.iter().filter(|(_, s)| s.contains("B_SPLINE_SURFACE")).collect();
    if surfaces.is_empty() || surfaces.len() > 4 {
        return Err("Spline support is limited to four certified longitudinal I-section roots.".into());
    }
    let mut used = Vec::new();
    for (id, record) in surfaces {
        let base = component(record, "B_SPLINE_SURFACE")?;
        let base = base.list()?;
        if base.len() != 7 || base[1].integer()? != 1 {
            return Err(
                "Spline roots require a degree-one longitudinal direction; other surfaces need a kernel control-net API.".into(),
            );
        }
        let degree = base[0].integer()?;
        let rows = base[2].list()?;
        if !(2..=64).contains(&rows.len()) {
            return Err("Root control count exceeds its budget.".into());
        }
        let weights = component(record, "RATIONAL_B_SPLINE_SURFACE")?;
        let weights = weights.list()?.first().ok_or("Missing root weights.")?.list()?;
        if weights.len() != rows.len() {
            return Err("Root control/weight dimensions disagree.".into());
        }
        let mut points = Vec::new();
        let mut ws = Vec::new();
        for (row, weight) in rows.iter().zip(weights) {
            let row = row.list()?;
            let weight = weight.list()?;
            if row.len() != 2 || weight.len() != 2 {
                return Err("Root longitudinal net must have two columns.".into());
            }
            let (a, b) = (point(&records, &row[0])?, point(&records, &row[1])?);
            let (wa, wb) = (weight[0].number()?, weight[1].number()?);
            if wa <= 1e-12 || wb <= 1e-12 || (wa - wb).abs() > wa * 1e-12 {
                return Err("Root weights must be positive and equal along each generator.".into());
            }
            points.push((a, b));
            ws.push(wa);
        }
        let delta = points[0].1 - points[0].0;
        let axis = [delta.x, delta.y, delta.z]
            .iter()
            .position(|v| v.abs() > mitre_geometry::TOL)
            .filter(|i| (0..3).all(|j| j == *i || coord(delta, j).abs() < 1e-10))
            .ok_or("Spline root is not a principal-axis extrusion.")?;
        if points.iter().any(|(a, b)| {
            (0..3).any(|i| i != axis && (coord(*a, i) - coord(*b, i)).abs() > 1e-10)
                || coord(*b - *a, axis) * coord(delta, axis) <= 0.0
        }) {
            return Err("Spline root generators twist or reverse; the complete surface cannot be certified.".into());
        }
        let mut source_faces = Vec::new();
        for (face_id, record) in &records {
            if record.starts_with("ADVANCED_FACE(") {
                let face = component(record, "ADVANCED_FACE")?;
                if face.list()?.get(2).ok_or("Missing face surface.")?.reference()? == *id {
                    source_faces.push(*face_id);
                }
            }
        }
        if source_faces.len() != 1 {
            return Err("Spline root must be referenced by exactly one STEP face.".into());
        }
        let sources = body.face_sources().ok_or("Kernel import has no STEP face identity for the spline certificate.")?;
        let candidates: Vec<_> = sources
            .iter()
            .enumerate()
            .filter_map(|(f, source)| {
                let Some(kernel::FaceSource::Imported { face, .. }) = source else {
                    return None;
                };
                if *face != source_faces[0] as u64 {
                    return None;
                }
                match kernel::face_surface(body, f)? {
                    kernel::FaceSurface::Cylinder { origin, axis: n, radius }
                        if coord(n.into(), axis).abs() > 1.0 - 1e-12
                            && (perp(points[0].0, axis).dist(perp(origin, axis)) - radius).abs() < SURFACE_BUDGET =>
                    {
                        Some((f, origin, radius))
                    }
                    _ => None,
                }
            })
            .collect();
        if candidates.len() != 1 {
            return Err("Spline root does not identify one analytic cylinder support.".into());
        }
        let (face, origin, radius) = candidates[0];
        if used.contains(&face) {
            return Err("Ambiguous duplicate spline root evidence.".into());
        }
        used.push(face);
        let knot_data = component(record, "B_SPLINE_SURFACE_WITH_KNOTS")?;
        let k = knot_data.list()?;
        if k.len() != 5
            || k[1].list()?.len() != 2
            || k[3].list()?.len() != 2
            || k[1].list()?.iter().any(|v| v.integer() != Ok(2))
            || k[3].list()?[0].number()? >= k[3].list()?[1].number()?
        {
            return Err("Root longitudinal knots must be one clamped linear span.".into());
        }
        let maxw = ws.iter().copied().fold(0.0, f64::max);
        let controls: Vec<_> = points
            .iter()
            .zip(ws)
            .map(|((p, _), w)| {
                let p = perp(*p, axis) - perp(origin, axis);
                let w = w / maxw;
                [p.x * w, p.y * w, w]
            })
            .collect();
        let spans = bezier(controls, degree, k[0].list()?, k[2].list()?)?;
        let mut work = 262144;
        let mut sweep: f64 = 0.0;
        for span in spans {
            for (_, angle, _) in mitre_geometry::circle(&span, radius, SURFACE_BUDGET * 0.5, &mut work)
                .map_err(|e| format!("Spline root #{id} failed its whole-surface certificate: {e}"))?
            {
                if sweep != 0.0 && sweep.signum() != angle.signum() {
                    return Err("Spline root reverses angular direction.".into());
                }
                sweep += angle;
            }
        }
        if (sweep.abs() - std::f64::consts::FRAC_PI_2).abs() > 1e-6 {
            return Err("Spline root must be one injective quarter-circle extrusion.".into());
        }
    }
    Ok(())
}
/// Stock sampling handles the transverse shape. Here only establish that each
/// spline is a direct, longitudinal ruled stock surface: the two columns have
/// the same transverse controls and weights. No sampled face fit approves stock.
pub(crate) fn prismatic_stock(text: &str, body: &kernel::Body) -> Result<()> {
    let records = records(text)?;
    if records.values().any(|r| ["MAPPED_ITEM(", "TRANSFORMATION", "CONVERSION_BASED_UNIT("].iter().any(|k| r.contains(k))) {
        return Err("Sampled spline stock requires direct millimetre solids.".into());
    }
    let units: Vec<_> = records.values().filter(|r| r.contains("LENGTH_UNIT(")).collect();
    if units.len() != 1
        || !units[0].chars().filter(|c| !c.is_ascii_whitespace()).collect::<String>().contains("SI_UNIT(.MILLI.,.METRE.)")
    {
        return Err("Sampled spline stock requires explicit millimetres.".into());
    }
    let surfaces: Vec<_> = records.iter().filter(|(_, r)| r.contains("B_SPLINE_SURFACE")).collect();
    if surfaces.is_empty() || surfaces.len() > 32 {
        return Err("Sampled spline stock exceeds its surface budget.".into());
    }
    let sources = body.face_sources().ok_or("Missing STEP face identities")?;
    let mut common_axis = None;
    for (id, record) in surfaces {
        let base = component(record, "B_SPLINE_SURFACE")?;
        let base = base.list()?;
        if base.len() != 7 || base[1].integer()? != 1 {
            return Err("Stock spline is not linear along its length.".into());
        }
        let rows = base[2].list()?;
        let degree = base[0].integer()?;
        if !(2..=64).contains(&rows.len()) || !(1..=8).contains(&degree) {
            return Err("Stock spline control count exceeds its budget.".into());
        }
        let weights = component(record, "RATIONAL_B_SPLINE_SURFACE")?;
        let weights = weights.list()?.first().ok_or("Missing stock weights")?.list()?;
        if rows.len() != weights.len() {
            return Err("Stock control/weight dimensions disagree.".into());
        }
        let mut points = vec![];
        let mut ws = vec![];
        for (row, weight) in rows.iter().zip(weights) {
            let row = row.list()?;
            let weight = weight.list()?;
            if row.len() != 2 || weight.len() != 2 {
                return Err("Stock spline needs two longitudinal columns.".into());
            }
            let (a, b) = (point(&records, &row[0])?, point(&records, &row[1])?);
            let (wa, wb) = (weight[0].number()?, weight[1].number()?);
            if wa <= 1e-12 || wb <= 1e-12 || (wa - wb).abs() > wa * 1e-12 {
                return Err("Stock spline weights vary along length or are non-positive.".into());
            }
            points.push((a, b));
            ws.push(wa);
        }
        let delta = points[0].1 - points[0].0;
        let axis = (0..3)
            .find(|&i| coord(delta, i).abs() > 0.002 && (0..3).all(|j| j == i || coord(delta, j).abs() < 1e-8))
            .ok_or("Stock spline has no principal longitudinal direction")?;
        if common_axis.is_some_and(|a| a != axis) {
            return Err("Stock splines have inconsistent length directions.".into());
        }
        common_axis = Some(axis);
        if points.iter().any(|(a, b)| {
            (0..3).any(|i| i != axis && (coord(*a, i) - coord(*b, i)).abs() > 1e-8)
                || coord(*b - *a, axis) * coord(delta, axis) <= 0.
        }) {
            return Err("Stock spline twists, tapers or reverses along the member.".into());
        }
        let k = component(record, "B_SPLINE_SURFACE_WITH_KNOTS")?;
        let k = k.list()?;
        if k.len() != 5
            || k[1].list()?.len() != 2
            || k[3].list()?.len() != 2
            || k[1].list()?.iter().any(|v| v.integer() != Ok(2))
            || k[3].list()?[0].number()? >= k[3].list()?[1].number()?
        {
            return Err("Stock spline longitudinal knots are not one clamped linear span.".into());
        }
        // Validate complete transverse knot/control structure; recognition uses
        // the actual section curves, not a nominal circle substituted here.
        let maxw = ws.iter().copied().fold(0., f64::max);
        let controls = points
            .iter()
            .zip(ws)
            .map(|((p, _), w)| {
                let q = perp(*p, axis);
                [q.x * w / maxw, q.y * w / maxw, w / maxw]
            })
            .collect();
        bezier(controls, degree, k[0].list()?, k[2].list()?)?;
        let ids: Vec<_> = records
            .iter()
            .filter_map(|(fid, r)| {
                if !r.starts_with("ADVANCED_FACE(") {
                    return None;
                }
                Some((fid, r))
            })
            .map(|(fid, r)| -> Result<Option<usize>> {
                Ok((component(r, "ADVANCED_FACE")?.list()?.get(2).ok_or("Missing surface reference")?.reference()? == *id)
                    .then_some(*fid))
            })
            .collect::<Result<Vec<_>>>()?
            .into_iter()
            .flatten()
            .collect();
        if ids.len() != 1 {
            return Err("A stock spline must belong to exactly one source face.".into());
        }
        let faces: Vec<_> = sources
            .iter()
            .enumerate()
            .filter_map(|(f, s)| matches!(s,Some(kernel::FaceSource::Imported{face,..}) if *face==ids[0] as u64).then_some(f))
            .collect();
        if faces.len() != 1
            || !matches!(kernel::face_surface(body,faces[0]),Some(kernel::FaceSurface::Cylinder{axis:n,..}) if coord(n.into(),axis).abs()>1.-1e-9)
        {
            return Err("A spline is not a proposed longitudinal stock blend.".into());
        }
    }
    Ok(())
}
fn coord(v: Vec3, i: usize) -> f64 {
    match i {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}
fn perp(v: Vec3, i: usize) -> Vec2 {
    match i {
        0 => Vec2::new(v.y, v.z),
        1 => Vec2::new(v.x, v.z),
        _ => Vec2::new(v.x, v.y),
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::panic)]
    use super::*;
    #[test]
    fn root_net_certificate_checks_interior_weights_knots_and_identity() {
        let text = include_str!("../../examples/mitre_spline_60.step");
        let imported = kernel::step_import(text).unwrap();
        let body = &imported.bodies[0].body;
        certify(text, body).unwrap();
        let records = records(text).unwrap();
        let root = records.values().find(|r| r.contains("B_SPLINE_SURFACE(")).unwrap();
        let data = component(root, "B_SPLINE_SURFACE").unwrap();
        let middle = data.list().unwrap()[2].list().unwrap()[1].list().unwrap();
        let mut bad = text.to_string();
        for reference in middle {
            let id = reference.reference().unwrap();
            let p = point(&records, reference).unwrap();
            let old = format!("#{id}={};", records[&id]);
            assert!(bad.contains(&old));
            bad = bad.replace(&old, &format!("#{id}=CARTESIAN_POINT('',({},{},{}));", p.x, p.y + 0.2, p.z));
        }
        let failure = certify(&bad, body).unwrap_err();
        assert!(failure.contains("whole-surface certificate"), "{failure}");
        assert!(
            certify(&text.replace("RATIONAL_B_SPLINE_SURFACE(((1.0,1.0)", "RATIONAL_B_SPLINE_SURFACE(((-1.0,-1.0)"), body)
                .is_err()
        );
        assert!(certify(&text.replace("((3,3),(2,2)", "((3,2),(2,2)"), body).is_err());
        assert!(certify(&text.replace("SI_UNIT(.MILLI.,.METRE.)", "SI_UNIT($,.METRE.)"), body).is_err());
        assert!(certify(&text.replace("#5=(LENGTH_UNIT()", "#99999=MAPPED_ITEM('',#1,#1);\n#5=(LENGTH_UNIT()"), body).is_err());
        assert!(certify(text, &i_profiles::stock(120.0, 220.0, 12.0, 8.0, 10.0, 450.0, Vec3::ZERO).unwrap()).is_err());
    }
    #[test]
    fn root_knot_insertion_preserves_the_full_rational_quarter() {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let controls = vec![
            [1.0, 0.0, 1.0],
            [(1.0 + w) * 0.5, w * 0.5, (1.0 + w) * 0.5],
            [w * 0.5, (1.0 + w) * 0.5, (1.0 + w) * 0.5],
            [0.0, 1.0, 1.0],
        ];
        let mult = Value::List(vec![Value::Atom("3".into()), Value::Atom("1".into()), Value::Atom("3".into())]);
        let knots = Value::List(vec![Value::Atom("0".into()), Value::Atom("0.5".into()), Value::Atom("1".into())]);
        let spans = bezier(controls, 2, mult.list().unwrap(), knots.list().unwrap()).unwrap();
        assert_eq!(spans.len(), 2);
        let mut sweep = 0.0;
        for span in spans {
            for (_, s, _) in mitre_geometry::circle(&span, 1.0, 1e-7, &mut 262144).unwrap() {
                sweep += s;
            }
        }
        assert!((sweep - std::f64::consts::FRAC_PI_2).abs() < 1e-10);
        assert!(records("#1=FOO();#1=BAR();").is_err());
        assert!(records("#1=FOO(").is_err());
    }
}
