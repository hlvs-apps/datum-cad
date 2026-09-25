//! Bounded, non-voxel insertion envelopes using certified surface meshes and
//! convex-tool Minkowski sums. No sampled positions, convexification of the part,
//! Boolean fuzz inflation, or mesh simplification is used.
use crate::OcctBackend;
use datum_core::geom::{GeometryError, GeometryResult, Handle, TriMesh};
use manifold_csg::{Manifold, MeshGL64};
use std::io::Write;
use std::path::Path;

pub(crate) struct MeshSolid {
    pub solid: Manifold,
    pub tolerance: f64,
}

fn failure(message: impl std::fmt::Display) -> GeometryError {
    GeometryError::new(format!("swept_volume: {message}"))
}

pub(crate) fn checked(solid: Manifold) -> GeometryResult<Manifold> {
    solid.status().map_err(failure)?;
    if solid.num_tri() > 2_000_000 {
        return Err(failure("result exceeds the 2000000-triangle work limit"));
    }
    Ok(solid)
}

pub(crate) fn from_triangles(mesh: &TriMesh) -> GeometryResult<Manifold> {
    let vertices: Vec<f64> = mesh.positions.iter().flatten().copied().collect();
    let indices: Vec<u64> = mesh.tris.iter().flatten().map(|&i| u64::from(i)).collect();
    let input = MeshGL64::new(&vertices, 3, &indices)
        .map_err(failure)?
        .merge();
    checked(Manifold::from_meshgl64(&input).map_err(failure)?)
}

pub(crate) fn triangles(solid: &Manifold) -> GeometryResult<TriMesh> {
    solid.status().map_err(failure)?;
    let (points, stride, indices) = solid.to_mesh_f64();
    let mut tris = Vec::with_capacity(indices.len() / 3);
    for t in indices.chunks_exact(3) {
        tris.push([
            u32::try_from(t[0]).map_err(failure)?,
            u32::try_from(t[1]).map_err(failure)?,
            u32::try_from(t[2]).map_err(failure)?,
        ]);
    }
    Ok(TriMesh {
        positions: points
            .chunks_exact(stride)
            .map(|p| [p[0], p[1], p[2]])
            .collect(),
        tris,
    })
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

// Circumscribe a ball, then hull its two translated endpoints to obtain a convex
// capsule. Plane distances prove the inner radius; vertex distances prove the
// outer radius. Increasing the polygon count spends accuracy, never tolerance.
fn capsule(vector: [f64; 3], radius: f64, allowance: f64) -> GeometryResult<(Manifold, f64)> {
    for resolution in [4, 8, 12, 16, 24, 32, 48, 64, 96, 128] {
        let sphere = Manifold::sphere(1., resolution);
        let mesh = triangles(&sphere)?;
        let mut inner = f64::INFINITY;
        let mut outer: f64 = 0.;
        for p in &mesh.positions {
            outer = outer.max(dot(*p, *p).sqrt());
        }
        for t in &mesh.tris {
            let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
            let n = cross(sub(b, a), sub(c, a));
            inner = inner.min(dot(n, a).abs() / dot(n, n).sqrt());
        }
        let scale = radius / inner;
        let excess = scale * outer - radius;
        if !excess.is_finite() || excess > allowance {
            continue;
        }
        let mut points = Vec::with_capacity(2 * mesh.positions.len());
        for p in mesh.positions {
            let a = p.map(|x| x * scale);
            points.push(a);
            points.push([a[0] + vector[0], a[1] + vector[1], a[2] + vector[2]]);
        }
        return Ok((checked(Manifold::hull_pts(&points))?, excess));
    }
    Err(failure(
        "clearance/tolerance ratio exceeds the convex-tool resolution limit",
    ))
}

// The tool is convex by construction. Do not ask the generic Minkowski
// dispatcher to infer that from nearly coplanar capsule facets: its strict
// floating dihedral test can select the quadratic non-convex/non-convex path.
// Distribute the known convex tool over boundary triangles explicitly. Eager
// binary reduction keeps only O(log batches) intermediate solids alive.
fn convex_minkowski(input: &Manifold, tool: &Manifold) -> GeometryResult<Manifold> {
    let source = triangles(input)?;
    let tool = triangles(tool)?;
    if source
        .tris
        .len()
        .saturating_mul(tool.positions.len())
        .saturating_mul(3)
        > 250_000_000
    {
        return Err(failure(
            "convex sweep exceeds the 250000000-point work limit",
        ));
    }
    let mut levels: Vec<Option<Manifold>> = Vec::new();
    let trace = std::env::var_os("DATUM_SWEEP_TRACE").is_some();
    if trace {
        eprintln!(
            "swept_volume: {} source triangles, {} convex-tool vertices",
            source.tris.len(),
            tool.positions.len()
        );
    }
    for (batch, group) in source.tris.chunks(1024).enumerate() {
        // Hull construction is independent. Reassign primitive IDs SERIALly
        // afterwards: Manifold uses their relative order to break Boolean ties.
        let batches = std::thread::scope(|scope| {
            let jobs: Vec<_> = group
                .chunks(256)
                .map(|chunk| {
                    let positions = &source.positions;
                    let tool_points = &tool.positions;
                    scope.spawn(move || -> GeometryResult<Vec<Manifold>> {
                        let mut cells = Vec::with_capacity(chunk.len());
                        let mut points = Vec::with_capacity(3 * tool_points.len());
                        for triangle in chunk {
                            points.clear();
                            for index in triangle {
                                let p = positions[*index as usize];
                                for q in tool_points {
                                    points.push([p[0] + q[0], p[1] + q[1], p[2] + q[2]]);
                                }
                            }
                            cells.push(checked(Manifold::hull_pts(&points))?);
                        }
                        Ok(cells)
                    })
                })
                .collect();
            let results: Vec<_> = jobs
                .into_iter()
                .map(|job| {
                    job.join()
                        .map_err(|_| failure("convex hull worker failed"))
                        .and_then(|r| r)
                })
                .collect();
            results.into_iter().collect::<GeometryResult<Vec<_>>>()
        })?;
        let batches: Vec<Vec<Manifold>> = batches
            .into_iter()
            .map(|cells| cells.into_iter().map(|solid| solid.as_original()).collect())
            .collect();
        // Four bounded Boolean workers; native Manifold parallelism is disabled.
        let solids = std::thread::scope(|scope| {
            let jobs: Vec<_> = batches
                .into_iter()
                .map(|cells| scope.spawn(move || checked(Manifold::batch_union(&cells))))
                .collect();
            // Join ALL jobs before returning an error, including after a panic.
            let results: Vec<_> = jobs
                .into_iter()
                .map(|job| {
                    job.join()
                        .map_err(|_| failure("convex sweep worker failed"))
                        .and_then(|r| r)
                })
                .collect();
            results.into_iter().collect::<GeometryResult<Vec<_>>>()
        })?;
        for mut solid in solids {
            let mut level = 0;
            loop {
                if level == levels.len() {
                    levels.push(Some(solid));
                    break;
                }
                match levels[level].take() {
                    Some(previous) => {
                        solid = checked(previous.union(&solid))?;
                        level += 1;
                    }
                    None => {
                        levels[level] = Some(solid);
                        break;
                    }
                }
            }
        }
        if trace && (batch + 1) % 16 == 0 {
            eprintln!(
                "swept_volume: swept {} / {} triangles",
                (batch + 1) * 1024,
                source.tris.len()
            );
        }
    }
    let mut result = input.clone();
    for solid in levels.into_iter().rev().flatten() {
        result = checked(result.union(&solid))?;
    }
    Ok(result)
}

impl OcctBackend {
    pub(crate) fn mesh_compatible(&self, h: Handle) -> GeometryResult<bool> {
        if self.meshes.contains_key(&h.0) {
            return Ok(true);
        }
        self.ctx.planar_solid(h.0).map_err(crate::err)
    }

    pub(crate) fn store_mesh(&mut self, solid: Manifold, tolerance: f64) -> GeometryResult<Handle> {
        let solid = checked(solid)?;
        // Mesh handles occupy the other end of the address space. Native operations
        // materialize and cache a regular OCCT handle before crossing the FFI.
        let h = usize::MAX - self.meshes.len();
        self.meshes.insert(h, MeshSolid { solid, tolerance });
        self.export_precision.insert(h, tolerance);
        Ok(Handle(h))
    }

    pub(crate) fn mesh_operand(&mut self, h: Handle, budget: f64) -> GeometryResult<Manifold> {
        if let Some(m) = self.meshes.get(&h.0) {
            return Ok(m.solid.clone());
        }
        let (mesh, _) = self.certified_triangulate(h, budget)?;
        from_triangles(&mesh)
    }

    pub(crate) fn mesh_tolerance(&self, handles: &[Handle]) -> Option<f64> {
        handles
            .iter()
            .filter_map(|h| self.export_precision.get(&h.0).copied())
            .reduce(f64::min)
    }

    pub(crate) fn inherit_precision(&mut self, result: Handle, inputs: &[Handle]) -> Handle {
        if let Some(tolerance) = self.mesh_tolerance(inputs) {
            self.export_precision.insert(result.0, tolerance);
        }
        result
    }

    pub(crate) fn insertion_sweep(
        &mut self,
        h: Handle,
        direction: [f64; 3],
        travel: f64,
        clearance: f64,
        tolerance: f64,
    ) -> GeometryResult<Handle> {
        let norm = direction[0].hypot(direction[1]).hypot(direction[2]);
        if !norm.is_finite()
            || norm <= 0.
            || !direction.iter().all(|x| x.is_finite())
            || !travel.is_finite()
            || travel <= 0.
            || !clearance.is_finite()
            || clearance < 0.
            || !tolerance.is_finite()
            || tolerance < 0.00001
        {
            return Err(failure("invalid direction, travel, clearance or tolerance"));
        }
        let vector = direction.map(|x| x / norm * travel);
        let (mesh, surface_error) = self.certified_triangulate(h, tolerance / 4.)?;
        let input = from_triangles(&mesh)?;
        if !input.volume().is_finite() || input.volume() <= 0. {
            return Err(failure(
                "source must be a closed solid with positive orientation and volume",
            ));
        }
        // Reserve explicit headroom for floating arithmetic and STL conversion.
        // The dominant analytical bound is 2*surface_error + tool_excess.
        let guard = tolerance / 32.;
        if input.epsilon() > guard / 16. {
            return Err(failure("model coordinate scale exceeds the numerical error budget; move it closer to the origin"));
        }
        let (tool, excess) = capsule(
            vector,
            clearance + surface_error + guard,
            tolerance * 0.875 - 2. * surface_error - guard,
        )?;
        if std::env::var_os("DATUM_SWEEP_TRACE").is_some() {
            eprintln!("swept_volume: surface bound {surface_error:.9}mm, capsule excess {excess:.9}mm, construction bound {:.9}mm / {tolerance:.9}mm", 2.*surface_error+guard+excess);
        }
        let result = convex_minkowski(&input, &tool)?;
        if result.epsilon() > guard / 16. || 2. * surface_error + guard + excess > tolerance * 0.875
        {
            return Err(failure(
                "sweep cannot satisfy the requested numerical error budget",
            ));
        }
        if result.is_empty() || result.volume() <= 0. {
            return Err(failure("sweep produced no positive solid"));
        }
        // A new construction allowance does not relax precision promised by an
        // earlier operation. Keep the tightest budget in both mesh storage and
        // native-export metadata, so either STL serialization path enforces it.
        let export_tolerance = self
            .mesh_tolerance(&[h])
            .map_or(tolerance, |inherited| inherited.min(tolerance));
        self.store_mesh(result, export_tolerance)
    }
}

// Check the topology a coordinate-welding STL reader sees, rather than only
// the indexed topology stored by the mesh kernel. Each vertex link must be a
// single directed cycle: this checks both edge incidence/orientation and fans.
fn validate_stl_topology(mesh: &TriMesh) -> GeometryResult<()> {
    use std::collections::{BTreeMap, BTreeSet};
    let mut vertices = BTreeMap::new();
    let mut ids = Vec::with_capacity(mesh.positions.len());
    let mut links: Vec<Vec<(usize, usize)>> = Vec::new();
    for p in &mesh.positions {
        let key = p.map(|x| if x == 0. { 0 } else { (x as f32).to_bits() });
        let next = vertices.len();
        let id = *vertices.entry(key).or_insert(next);
        if id == links.len() {
            links.push(Vec::new());
        }
        ids.push(id);
    }
    for t in &mesh.tris {
        let [a, b, c] = t.map(|i| ids[i as usize]);
        let [p, q, r] = t.map(|i| mesh.positions[i as usize]);
        let normal = cross(sub(q, p), sub(r, p));
        if a == b || b == c || c == a || normal[0].hypot(normal[1]).hypot(normal[2]) <= 0. {
            return Err(failure("STL rounding leaves a degenerate triangle"));
        }
        links[a].push((b, c));
        links[b].push((c, a));
        links[c].push((a, b));
    }
    for link in links {
        if link.is_empty() {
            continue;
        }
        let mut next = BTreeMap::new();
        let mut incoming = BTreeSet::new();
        for (a, b) in link {
            if next.insert(a, b).is_some() || !incoming.insert(b) {
                return Err(failure("STL rounding leaves non-manifold edges"));
            }
        }
        if incoming.iter().any(|v| !next.contains_key(v)) {
            return Err(failure("STL rounding leaves an open boundary"));
        }
        let first = *next
            .keys()
            .next()
            .ok_or_else(|| failure("empty STL vertex fan"))?;
        let mut current = first;
        for step in 0..next.len() {
            current = *next
                .get(&current)
                .ok_or_else(|| failure("broken STL vertex fan"))?;
            if current == first && step + 1 < next.len() {
                return Err(failure(
                    "STL rounding leaves coincident disconnected vertex fans",
                ));
            }
        }
        if current != first {
            return Err(failure("STL vertex fan is not closed"));
        }
    }
    Ok(())
}

pub(crate) fn prepare_stl(solid: &MeshSolid) -> GeometryResult<TriMesh> {
    let mut mesh = triangles(&solid.solid)?;
    // STL stores f32. Reject scales that would spend the reserved export budget.
    for p in &mesh.positions {
        let q = p.map(|x| f64::from(x as f32));
        let d = sub(*p, q);
        if !q.iter().all(|x| x.is_finite()) || dot(d, d).sqrt() > solid.tolerance / 32. {
            return Err(failure("STL float precision exceeds the tolerance budget"));
        }
    }
    // Round BEFORE topology cleanup. Rounding during serialization can collapse
    // microscopic edges and turn a closed f64 mesh into a non-manifold STL.
    // Manifold removes the resulting zero-length edges/zero-area triangles at
    // its numerical epsilon; no modelling tolerance or simplification is used.
    // STL has no vertex indices. Present disconnected triangle corners to the
    // merger, exactly as an STL reader will: indexed input is already closed,
    // so its distinct vertices that round to the same position would NOT weld.
    let mut corners = TriMesh {
        positions: Vec::with_capacity(mesh.tris.len() * 3),
        tris: Vec::with_capacity(mesh.tris.len()),
    };
    for triangle in &mesh.tris {
        let start = corners.positions.len() as u32;
        for &i in triangle {
            corners
                .positions
                .push(mesh.positions[i as usize].map(|x| f64::from(x as f32)));
        }
        corners.tris.push([start, start + 1, start + 2]);
    }
    let rounded = from_triangles(&corners)?;
    mesh = triangles(&rounded)?;
    if mesh.tris.is_empty() {
        return Err(failure("STL precision collapses the entire solid"));
    }
    for p in &mesh.positions {
        if p.iter().any(|x| *x != f64::from(*x as f32)) {
            return Err(failure(
                "STL cleanup produced non-representable coordinates",
            ));
        }
    }
    validate_stl_topology(&mesh)?;
    Ok(mesh)
}

pub(crate) fn write_stl(solid: &MeshSolid, path: &Path) -> GeometryResult<usize> {
    write_stl_meshes(&[prepare_stl(solid)?], path)
}

pub(crate) fn write_stl_meshes(meshes: &[TriMesh], path: &Path) -> GeometryResult<usize> {
    let count: usize = meshes.iter().map(|m| m.tris.len()).sum();
    if count == 0 || count > 2_000_000 {
        return Err(failure("empty or oversized STL"));
    }
    if meshes.len() > 1 {
        // STL has no member identities: readers weld equal coordinates across
        // every member. Validate that combined topology without changing it.
        let mut combined = TriMesh {
            positions: Vec::new(),
            tris: Vec::with_capacity(count),
        };
        for mesh in meshes {
            let offset = u32::try_from(combined.positions.len()).map_err(failure)?;
            combined.positions.extend_from_slice(&mesh.positions);
            for triangle in &mesh.tris {
                let mut rebased = [0; 3];
                for (target, &index) in rebased.iter_mut().zip(triangle) {
                    *target = index
                        .checked_add(offset)
                        .ok_or_else(|| failure("combined STL vertex index overflow"))?;
                }
                combined.tris.push(rebased);
            }
        }
        validate_stl_topology(&combined)?;
    }
    let mut out = std::io::BufWriter::new(std::fs::File::create(path).map_err(failure)?);
    out.write_all(&[0u8; 80]).map_err(failure)?;
    out.write_all(&(count as u32).to_le_bytes())
        .map_err(failure)?;
    for mesh in meshes {
        for t in &mesh.tris {
            let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
            let normal = cross(sub(b, a), sub(c, a));
            let length = normal[0].hypot(normal[1]).hypot(normal[2]);
            if !length.is_finite() || length <= 0. {
                return Err(failure("STL cleanup left a degenerate triangle"));
            }
            for x in normal {
                out.write_all(&((x / length) as f32).to_le_bytes())
                    .map_err(failure)?;
            }
            for i in t {
                for x in mesh.positions[*i as usize] {
                    out.write_all(&(x as f32).to_le_bytes()).map_err(failure)?;
                }
            }
            out.write_all(&[0u8; 2]).map_err(failure)?;
        }
    }
    out.flush().map_err(failure)?;
    Ok(count)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    #[test]
    fn repeated_sweep_retains_the_tightest_export_precision() {
        use datum_core::geom::GeometryBackend;
        for (first_budget, second_budget) in [(0.00001, 0.1), (0.1, 0.00001)] {
            let mut backend = OcctBackend::new();
            let base = backend.box3(2., 3., 4.).unwrap();
            let first = backend
                .swept_volume(base, [0., 0., 1.], 1., 0., first_budget)
                .unwrap();
            let second = backend
                .swept_volume(first, [0., 0., 1.], 1., 0., second_budget)
                .unwrap();
            assert_eq!(backend.mesh_tolerance(&[second]), Some(0.00001));
            assert_eq!(backend.meshes[&second.0].tolerance, 0.00001);
            let translated = backend.translate(second, 1000.00002, 0., 0.).unwrap();
            let error = prepare_stl(&backend.meshes[&translated.0]).unwrap_err();
            assert!(error.message.contains("precision"), "{error:?}");
        }
    }

    #[test]
    fn compound_stl_rejects_members_touching_only_after_rounding() {
        let prepare = |origin| {
            prepare_stl(&MeshSolid {
                solid: Manifold::cube(1., 1., 1., false).translate(origin, origin, origin),
                tolerance: 0.1,
            })
            .unwrap()
        };
        let a = prepare(100.);
        let b = prepare(101.000001);
        let path = std::env::temp_dir().join(format!(
            "datum_stl_compound_fans_{}.stl",
            std::process::id()
        ));
        // Each rounded member passed validation, but their coincident corner
        // would have two disconnected fans in the actual serialized STL.
        assert!(write_stl_meshes(&[a, b], &path).is_err());
        assert!(!path.exists(), "invalid STL must not be published");

        // Separate members remain separate; validation must not union them or
        // reject all compound exports.
        let members = [prepare(100.), prepare(102.)];
        let expected: usize = members.iter().map(|m| m.tris.len()).sum();
        assert_eq!(write_stl_meshes(&members, &path).unwrap(), expected);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn stl_rounding_removes_collapsed_edges_before_serialization() {
        let body = Manifold::cube(1., 1., 1., false).translate(100., 100., 100.);
        // The bump is real in f64, but its depth is below one f32 ULP at x=101.
        let bump = Manifold::cube(0.000001, 0.3, 0.3, false).translate(101., 100.2, 100.2);
        let solid = MeshSolid {
            solid: checked(body.union(&bump)).unwrap(),
            tolerance: 0.1,
        };
        let path =
            std::env::temp_dir().join(format!("datum_stl_rounding_{}.stl", std::process::id()));
        let count = write_stl(&solid, &path).unwrap();
        let bytes = std::fs::read(&path).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(bytes.len(), 84 + count * 50);
        let mut vertices = BTreeMap::new();
        let mut edges: BTreeMap<(usize, usize), (usize, i32)> = BTreeMap::new();
        for triangle in bytes[84..].chunks_exact(50) {
            let mut ids = Vec::new();
            for p in triangle[12..48].chunks_exact(12) {
                let key: Vec<u32> = p
                    .chunks_exact(4)
                    .map(|v| {
                        let x = f32::from_le_bytes(v.try_into().unwrap());
                        if x == 0. {
                            0
                        } else {
                            x.to_bits()
                        }
                    })
                    .collect();
                let next = vertices.len();
                ids.push(*vertices.entry(key).or_insert(next));
            }
            for k in 0..3 {
                let a = ids[k];
                let b = ids[(k + 1) % 3];
                assert_ne!(a, b, "collapsed STL edge");
                let entry = edges.entry((a.min(b), a.max(b))).or_default();
                entry.0 += 1;
                entry.1 += if a < b { 1 } else { -1 };
            }
        }
        assert!(
            edges.values().all(|&e| e == (2, 0)),
            "STL must be closed and consistently oriented"
        );
        // Two separate solids may touch only after f32 conversion. Their edges
        // still have incidence two, but the welded vertex has two disconnected
        // fans. Reject it before creating the output file.
        let a = Manifold::cube(1., 1., 1., false).translate(100., 100., 100.);
        let b = Manifold::cube(1., 1., 1., false).translate(101.000001, 101.000001, 101.000001);
        let touching = MeshSolid {
            solid: Manifold::compose(&[a, b]),
            tolerance: 0.1,
        };
        let rejected =
            std::env::temp_dir().join(format!("datum_stl_fans_{}.stl", std::process::id()));
        assert!(write_stl(&touching, &rejected).is_err());
        assert!(!rejected.exists(), "invalid STL must not be published");
    }
}
