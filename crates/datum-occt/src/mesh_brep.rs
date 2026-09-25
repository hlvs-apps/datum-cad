//! Materialize the fast internal mesh as a normal OCCT B-rep on demand.
use crate::{err, insertion_sweep, OcctBackend};
use datum_core::geom::{GeometryError, GeometryResult, Handle, TriMesh};
fn error(e: impl std::fmt::Display) -> GeometryError {
    GeometryError::new(format!("solid materialization: {e}"))
}

struct Shell {
    mesh: TriMesh,
    volume: f64,
    min: [f64; 3],
    max: [f64; 3],
    voids: Vec<usize>,
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: [f64; 3]) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}

// Solid angle avoids parity ambiguities at edges/vertices of a ray cast. Shells
// are disjoint boundaries of an already-validated manifold, so the test point
// on a void shell never lies on its enclosing outer shell.
fn contains(shell: &Shell, point: [f64; 3]) -> bool {
    let mut sum = 0.;
    let mut correction = 0.;
    for face in &shell.mesh.tris {
        let [a, b, c] = face.map(|i| sub(shell.mesh.positions[i as usize], point));
        let [la, lb, lc] = [norm(a), norm(b), norm(c)];
        let angle = 2.
            * dot(a, cross(b, c))
                .atan2(la * lb * lc + dot(a, b) * lc + dot(b, c) * la + dot(c, a) * lb);
        let term = angle - correction;
        let next = sum + term;
        correction = (next - sum) - term;
        sum = next;
    }
    sum.abs() > std::f64::consts::TAU
}

fn shells(solid: &manifold_csg::Manifold) -> GeometryResult<Vec<Shell>> {
    insertion_sweep::checked(solid.clone())?;
    if solid.is_empty() {
        return Err(error("cannot export an empty solid"));
    }
    let components = solid.decompose();
    if components.len() > 4096 {
        return Err(error("more than 4096 boundary shells"));
    }
    let mut result = Vec::with_capacity(components.len());
    for component in components {
        let volume = component.volume();
        if !volume.is_finite() || volume == 0. {
            return Err(error("degenerate boundary shell"));
        }
        let mesh = insertion_sweep::triangles(&component)?;
        let bounds = component
            .bounding_box()
            .ok_or_else(|| error("empty boundary shell"))?;
        result.push(Shell {
            mesh,
            volume,
            min: bounds.min(),
            max: bounds.max(),
            voids: Vec::new(),
        });
    }
    let mut work = 0usize;
    for i in 0..result.len() {
        if result[i].volume > 0. {
            continue;
        }
        let mut owner = None;
        for j in 0..result.len() {
            if result[j].volume <= 0.
                || (0..3).any(|k| {
                    result[j].min[k] > result[i].min[k] || result[j].max[k] < result[i].max[k]
                })
            {
                continue;
            }
            work = work.saturating_add(result[j].mesh.tris.len());
            if work > 50_000_000 {
                return Err(error("void classification exceeds the work limit"));
            }
            if contains(&result[j], result[i].mesh.positions[0])
                && owner.is_none_or(|k: usize| result[j].volume < result[k].volume)
            {
                owner = Some(j);
            }
        }
        let owner = owner.ok_or_else(|| error("a void has no enclosing positive shell"))?;
        result[owner].voids.push(i);
    }
    if !result.iter().any(|s| s.volume > 0.) {
        return Err(error("no positively oriented outer shell"));
    }
    Ok(result)
}

// Collapse only edges below OCCT's kernel resolution, with an explicit bound on
// EVERY original vertex displacement (including transitive weld chains). Linear
// interpolation gives the same bound throughout each triangle. Degenerate faces
// are checked to collapse onto incident surviving faces; a changed boundary-shell count is refused.
fn kernel_boundary(
    solid: &manifold_csg::Manifold,
    tolerance: f64,
) -> GeometryResult<manifold_csg::Manifold> {
    let budget = 1e-7_f64.min(tolerance / 1024.);
    let mut mesh = insertion_sweep::triangles(solid)?;
    let mut parents: Vec<usize> = (0..mesh.positions.len()).collect();
    fn root(parents: &mut [usize], mut i: usize) -> usize {
        while parents[i] != i {
            parents[i] = parents[parents[i]];
            i = parents[i];
        }
        i
    }
    let mut collapsed = 0;
    for face in &mesh.tris {
        for edge in 0..3 {
            let a = face[edge] as usize;
            let b = face[(edge + 1) % 3] as usize;
            if norm(sub(mesh.positions[a], mesh.positions[b])) > budget {
                continue;
            }
            let a = root(&mut parents, a);
            let b = root(&mut parents, b);
            if a != b {
                parents[a.max(b)] = a.min(b);
                collapsed += 1;
            }
        }
    }
    if collapsed == 0 {
        return Ok(solid.clone());
    }
    let mut displacement: f64 = 0.;
    for i in 0..parents.len() {
        let representative = root(&mut parents, i);
        displacement =
            displacement.max(norm(sub(mesh.positions[i], mesh.positions[representative])));
    }
    if !displacement.is_finite() || displacement > budget {
        return Err(error(
            "kernel edge cleanup exceeds its reserved precision budget",
        ));
    }
    for face in &mut mesh.tris {
        for i in face {
            *i = parents[*i as usize] as u32;
        }
    }
    // A collapsed long fin must not disappear merely because its vertices move
    // little. Every removed face's image must be covered by a surviving face.
    let mut surviving_edges = std::collections::BTreeSet::new();
    let mut surviving_vertices = std::collections::BTreeSet::new();
    for t in &mesh.tris {
        if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
            continue;
        }
        for i in 0..3 {
            surviving_vertices.insert(t[i]);
            surviving_edges.insert((t[i].min(t[(i + 1) % 3]), t[i].max(t[(i + 1) % 3])));
        }
    }
    for t in &mesh.tris {
        if t[0] != t[1] && t[1] != t[2] && t[2] != t[0] {
            continue;
        }
        let lo = *t.iter().min().ok_or_else(|| error("empty face"))?;
        let hi = *t.iter().max().ok_or_else(|| error("empty face"))?;
        let covered = if lo == hi {
            surviving_vertices.contains(&lo)
        } else {
            surviving_edges.contains(&(lo, hi))
        };
        if !covered {
            return Err(error(
                "kernel edge cleanup would remove an uncovered boundary feature",
            ));
        }
    }
    mesh.tris
        .retain(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0]);
    let cleaned = insertion_sweep::from_triangles(&mesh)?;
    let signature = |s: &manifold_csg::Manifold| {
        let parts = s.decompose();
        (
            parts.iter().filter(|p| p.volume() > 0.).count(),
            parts.iter().filter(|p| p.volume() < 0.).count(),
        )
    };
    if cleaned.is_empty() || signature(&cleaned) != signature(solid) {
        return Err(error("kernel edge cleanup would remove a boundary shell"));
    }
    if std::env::var_os("DATUM_SWEEP_TRACE").is_some() {
        eprintln!("solid materialization: collapsed {collapsed} sub-resolution edges; maximum displacement {displacement:.12}mm / {budget:.12}mm");
    }
    Ok(cleaned)
}

impl OcctBackend {
    pub(crate) fn native(&mut self, h: Handle) -> GeometryResult<Handle> {
        if let Some(&native) = self.native_meshes.get(&h.0) {
            return Ok(native);
        }
        let Some(mesh) = self.meshes.get(&h.0) else {
            return Ok(h);
        };
        let boundary = kernel_boundary(&mesh.solid, mesh.tolerance)?;
        let parts = shells(&boundary)?;
        let mut handles = Vec::new();
        for part in &parts {
            if part.volume < 0. {
                continue;
            }
            let mut positions = Vec::new();
            let mut indices = Vec::new();
            let mut ends = Vec::new();
            for shell in std::iter::once(part).chain(part.voids.iter().map(|&i| &parts[i])) {
                let offset = (positions.len() / 3) as u32;
                positions.extend(shell.mesh.positions.iter().flatten().copied());
                indices.extend(shell.mesh.tris.iter().flatten().map(|&i| i + offset));
                ends.push((indices.len() / 3) as u32);
            }
            handles.push(
                self.ctx
                    .pin_mut()
                    .solid_from_mesh(&positions, &indices, &ends)
                    .map_err(err)?,
            );
        }
        let native = if handles.len() == 1 {
            Handle(handles[0])
        } else {
            Handle(self.ctx.pin_mut().compound(&handles).map_err(err)?)
        };
        self.inherit_precision(native, &[h]);
        self.native_meshes.insert(h.0, native);
        Ok(native)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::geom::GeometryBackend;
    use manifold_csg::Manifold;
    fn roundtrip(name: &str, solid: Manifold, expected: f64) {
        let path = std::env::temp_dir().join(format!(
            "datum_native_sweep_{name}_{}.step",
            std::process::id()
        ));
        let mut backend = OcctBackend::new();
        let h = backend.store_mesh(solid, 0.1).unwrap();
        assert!(backend.solid_is_valid(h).unwrap());
        backend.write_step(h, &path).unwrap();
        let (read, _) = backend.import_step(&path).unwrap();
        assert!(backend.solid_is_valid(read).unwrap());
        let actual = backend.volume(read).unwrap();
        assert!(
            (actual - expected).abs() < 1e-6,
            "{name}: {actual} != {expected}"
        );
        std::fs::remove_file(path).unwrap();
    }
    #[test]
    fn native_boundary_collapses_only_bounded_micro_edges() {
        let mut points = Vec::new();
        for x in [0., 10.] {
            for y in [0., 10.] {
                for z in [0., 10.] {
                    points.push([x, y, z]);
                }
            }
        }
        points.push([10.000000003, 0., 0.]);
        let input = Manifold::hull_pts(&points);
        let cleaned = kernel_boundary(&input, 0.1).unwrap();
        assert!((input.volume() - cleaned.volume()).abs() < 1e-5);
        let mut b = OcctBackend::new();
        let h = b.store_mesh(input, 0.1).unwrap();
        assert!(b.solid_is_valid(h).unwrap());
        // A complete microscopic body cannot silently disappear during cleanup.
        let tiny = Manifold::cube(1e-8, 1e-8, 1e-8, false);
        assert!(kernel_boundary(&tiny, 0.1).is_err());
    }
    #[test]
    fn native_boundary_rejects_disappearing_long_thin_protrusion() {
        let body = Manifold::cube(10., 10., 10., false);
        let fin = Manifold::cube(10., 2e-8, 2e-8, false).translate(10., 5., 5.);
        let input = body.union(&fin);
        assert_eq!(input.decompose().len(), 1);
        assert!(input.bounding_box().unwrap().max()[0] > 19.9);
        let result = kernel_boundary(&input, 0.1);
        assert!(result.is_err());
        assert!(result
            .err()
            .unwrap()
            .message
            .contains("uncovered boundary feature"));
    }
    #[test]
    fn ordinary_step_writer_preserves_mesh_voids_and_nested_solids() {
        let outer = Manifold::cube(20., 20., 20., false);
        let hole = Manifold::cube(16., 16., 16., false).translate(2., 2., 2.);
        let island = Manifold::cube(8., 8., 8., false).translate(6., 6., 6.);
        let inner = Manifold::cube(2., 2., 2., false).translate(9., 9., 9.);
        roundtrip(
            "nested",
            outer.difference(&hole).union(&island.difference(&inner)),
            4408.,
        );
    }
    #[test]
    fn ordinary_step_writer_preserves_disconnected_solids() {
        let a = Manifold::cube(2., 3., 4., false);
        roundtrip("parts", a.union(&a.translate(10., 0., 0.)), 48.);
    }
    #[test]
    fn materialized_mesh_uses_normal_cad_operations() {
        let mut b = OcctBackend::new();
        let h = b
            .store_mesh(Manifold::cube(10., 10., 10., false), 0.1)
            .unwrap();
        assert_eq!(b.centroid(h).unwrap(), [5., 5., 5.]);
        let other = b.box3(2., 2., 2.).unwrap();
        let other = b.translate(other, 15., 0., 0.).unwrap();
        assert!((b.distance(h, other).unwrap() - 5.).abs() < 1e-8);
        let rounded = b.fillet(h, 1.).unwrap();
        assert!(b.volume(rounded).unwrap() < 1000.);
        let bevel = b.chamfer(h, 1.).unwrap();
        assert!(b.volume(bevel).unwrap() < 1000.);
        let offset = b.offset_shape(h, 0.5).unwrap();
        assert!(b.volume(offset).unwrap() > 1000.);
        assert!(!b
            .project_hlr(h, 1., -1., 1., 0., 0., 1.)
            .unwrap()
            .is_empty());
    }
    #[test]
    fn mesh_compound_keeps_overlapping_members_separate() {
        let mut b = OcctBackend::new();
        let a = b
            .store_mesh(Manifold::cube(2., 2., 2., false), 0.1)
            .unwrap();
        let c = b.translate(a, 1., 0., 0.).unwrap();
        let compound = b.compound(&[a, c]).unwrap();
        assert!((b.volume(compound).unwrap() - 16.).abs() < 1e-8);
        let fused = b.fuse(a, c).unwrap();
        assert!((b.volume(fused).unwrap() - 12.).abs() < 1e-8);
    }
}

#[cfg(test)]
mod camera_benchmark {
    use super::*;
    use datum_core::geom::GeometryBackend;
    #[test]
    #[ignore = "explicit camera file; run inside the 20 GB test scope"]
    fn raw_camera_native_step_export() {
        use std::io::{Read, Write};
        let cache = std::env::var("DATUM_CAMERA_RAW_MESH").expect("DATUM_CAMERA_RAW_MESH");
        let mut backend = OcctBackend::new();
        let mesh = if std::path::Path::new(&cache).exists() {
            let mut f = std::fs::File::open(&cache).unwrap();
            let mut bytes = [0u8; 8];
            f.read_exact(&mut bytes).unwrap();
            let n = u64::from_le_bytes(bytes) as usize;
            f.read_exact(&mut bytes).unwrap();
            let t = u64::from_le_bytes(bytes) as usize;
            assert!(n <= 6_000_000 && t <= 2_000_000);
            let mut mesh = TriMesh::default();
            for _ in 0..n {
                let mut p = [0.; 3];
                for x in &mut p {
                    f.read_exact(&mut bytes).unwrap();
                    *x = f64::from_le_bytes(bytes);
                }
                mesh.positions.push(p);
            }
            for _ in 0..t {
                let mut tri = [0; 3];
                for x in &mut tri {
                    let mut b = [0; 4];
                    f.read_exact(&mut b).unwrap();
                    *x = u32::from_le_bytes(b);
                }
                mesh.tris.push(tri);
            }
            mesh
        } else {
            let input = std::env::var("DATUM_CAMERA_STEP_INPUT").expect("DATUM_CAMERA_STEP_INPUT");
            let (camera, _) = backend.import_step(std::path::Path::new(&input)).unwrap();
            let camera = backend
                .translate(camera, 63.762974562867, 34.950197819675, -118.004727092991)
                .unwrap();
            let cutter = backend
                .swept_volume(camera, [0., 0., 1.], 76.073151868947, 0.3, 0.1)
                .unwrap();
            let base = backend
                .box3(137.126551864459, 153.938150404282, 66.073151868947)
                .unwrap();
            let fixture = backend.cut(base, cutter).unwrap();
            let mesh = backend.triangulate(fixture, 0.01).unwrap();
            let mut f = std::fs::File::create(&cache).unwrap();
            f.write_all(&(mesh.positions.len() as u64).to_le_bytes())
                .unwrap();
            f.write_all(&(mesh.tris.len() as u64).to_le_bytes())
                .unwrap();
            for p in &mesh.positions {
                for x in p {
                    f.write_all(&x.to_le_bytes()).unwrap();
                }
            }
            for t in &mesh.tris {
                for x in t {
                    f.write_all(&x.to_le_bytes()).unwrap();
                }
            }
            mesh
        };
        let solid = insertion_sweep::from_triangles(&mesh).unwrap();
        let expected = solid.volume();
        let h = backend.store_mesh(solid, 0.1).unwrap();
        let started = std::time::Instant::now();
        let native = backend.native(h).unwrap();
        eprintln!("raw camera native {:.3}s", started.elapsed().as_secs_f64());
        let output = std::env::var("DATUM_CAMERA_STEP").expect("DATUM_CAMERA_STEP");
        let path = std::path::Path::new(&output);
        let started = std::time::Instant::now();
        backend.write_step(native, path).unwrap();
        eprintln!(
            "raw camera STEP {:.3}s bytes {}",
            started.elapsed().as_secs_f64(),
            std::fs::metadata(path).unwrap().len()
        );
        let (read, _) = backend.import_step(path).unwrap();
        assert!(backend.solid_is_valid(read).unwrap());
        assert!((backend.volume(read).unwrap() - expected).abs() < expected * 1e-7);
    }
    #[test]
    #[ignore = "explicit camera file; run inside the 20 GB test scope"]
    fn camera_native_step_export() {
        let input = std::env::var("DATUM_CAMERA_STL").expect("DATUM_CAMERA_STL");
        let output = std::env::var("DATUM_CAMERA_STEP").expect("DATUM_CAMERA_STEP");
        let bytes = std::fs::read(input).unwrap();
        let mut mesh = TriMesh::default();
        for record in bytes[84..].chunks_exact(50) {
            let start = mesh.positions.len() as u32;
            for p in record[12..48].chunks_exact(12) {
                let xyz: Vec<f64> = p
                    .chunks_exact(4)
                    .map(|x| f32::from_le_bytes(x.try_into().unwrap()) as f64)
                    .collect();
                mesh.positions.push([xyz[0], xyz[1], xyz[2]]);
            }
            mesh.tris.push([start, start + 1, start + 2]);
        }
        let solid = insertion_sweep::from_triangles(&mesh).unwrap();
        let expected = solid.volume();
        let mut backend = OcctBackend::new();
        let h = backend.store_mesh(solid, 0.1).unwrap();
        let start = std::time::Instant::now();
        let native = backend.native(h).unwrap();
        eprintln!(
            "native materialization: {:.3}s",
            start.elapsed().as_secs_f64()
        );
        assert!(backend.solid_is_valid(native).unwrap());
        let start = std::time::Instant::now();
        backend
            .write_step(h, std::path::Path::new(&output))
            .unwrap();
        eprintln!(
            "STEP export: {:.3}s, {} bytes",
            start.elapsed().as_secs_f64(),
            std::fs::metadata(&output).unwrap().len()
        );
        let start = std::time::Instant::now();
        let (read, _) = backend.import_step(std::path::Path::new(&output)).unwrap();
        eprintln!("STEP read: {:.3}s", start.elapsed().as_secs_f64());
        assert!(backend.solid_is_valid(read).unwrap());
        let actual = backend.volume(read).unwrap();
        assert!(
            (actual - expected).abs() < expected * 1e-6,
            "{actual} != {expected}"
        );
        eprintln!("valid STEP roundtrip: volume {actual:.6} mm3");
    }
}
