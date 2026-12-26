//! Triangles: for the user, for STL files and for the search for collisions.

use std::fmt::Write as _;
use std::io::Write as _;
use std::sync::{Arc, PoisonError};

use occt_parallel::work;
use occt_topo::brep::tool::pnt;
use occt_topo::brep_tools::clean;
use occt_topo::{Builder, Explorer, Face, Location, Shape, ShapeEnum, Vertex};

use crate::booleans::compound_of;
use crate::brep::pose_of;
use crate::context::{private_copy, OcctCtx};
use crate::error::{called, fail, Answer, Result};
use crate::integral::area_integral;
use crate::mesh_bounds::{flat, tolerance, Curved};
use crate::meshed::{
    faces_missing, for_faces, mesh, mesh_coarsely, triangles_of, MeshedFace, Triangles,
};
use crate::skins::corners_of;

fn require_deflection(deflection: f64) -> Answer<()> {
    if !(deflection > 0.0 && deflection.is_finite()) {
        fail!("linear deflection must be positive and finite");
    }
    Ok(())
}

/// The largest coordinate (mm) of a corner of `s`, without its sign.
fn farthest_coordinate(s: &Shape) -> f64 {
    let corners =
        Explorer::find(s, ShapeEnum::Vertex).map(|v| pnt(&Vertex::from_shape_unchecked(v)));
    corners.fold(0.0, |most, p| {
        most.max(p.x().abs()).max(p.y().abs()).max(p.z().abs())
    })
}

/// The triangles of `s`, within `deflection` (mm) of its surface: measured on every triangle, not taken from the mesher.
/// What it leaves off by more is split. Where the lines of the edges are what is off, or a face got no triangles, the
/// whole shape is meshed again, finer. A bound that is not reached is an error, and so is a hole.
fn triangles_within(s: &Shape, deflection: f64) -> Answer<Triangles> {
    const ROUNDS: usize = 8;
    let own = private_copy(s)?;
    // Far from the origin points are only known so well, and no splitting brings a triangle nearer than that.
    let known = farthest_coordinate(&own) * 4.0 * f64::EPSILON;
    if known > deflection {
        fail!(whole "mesh: the triangulation stays {known:.4} mm from the surface, over the deflection {deflection:.4} mm: \
             so far from the origin no point is known better");
    }
    let mut asked = deflection;
    let mut strayed = 0.0;
    for round in 0..ROUNDS {
        work::tick();
        if round > 0 {
            clean(&own, false)?;
        }
        mesh(&own, asked)?;
        let faces = MeshedFace::all(&own)?;
        strayed = for_faces(&faces, |face| face.split_to(deflection))?
            .into_iter()
            .fold(0.0, f64::max);
        let missing = faces_missing(&own)?;
        if strayed <= deflection && (missing == 0 || round >= 4) {
            let out = triangles_of(&own)?;
            if out.triangles.is_empty() {
                fail!(whole "the shape has no triangles, so there is nothing to write");
            }
            if missing > 0 {
                let all = Explorer::find(&own, ShapeEnum::Face).count();
                fail!(whole "the kernel could not mesh {missing} of {all} faces: the mesh would have holes there");
            }
            return Ok(out);
        }
        asked *= if missing > 0 {
            0.5
        } else {
            (0.9 * deflection / strayed).clamp(0.25, 0.9)
        };
    }
    fail!(whole "mesh: the triangulation stays {strayed:.4} mm from the surface, over the deflection {deflection:.4} mm, \
         after {ROUNDS} refinements")
}

impl OcctCtx {
    /// `triangles_within` for a shape of the arena, which keeps the last ones: an export writes several files of one shape.
    fn triangles(&self, h: usize, deflection: f64) -> Answer<Arc<Triangles>> {
        require_deflection(deflection)?;
        let kept = self.triangles_of_slot(h)?;
        let mut kept = kept.lock().unwrap_or_else(PoisonError::into_inner);
        match &*kept {
            Some((of, triangles)) if *of == deflection => Ok(triangles.clone()),
            _ => {
                let made = Arc::new(triangles_within(self.shape(h)?, deflection)?);
                *kept = Some((deflection, made.clone()));
                Ok(made)
            }
        }
    }

    /// How many faces each shape has: what meshing it costs. 0 for a stale handle.
    pub fn face_counts(&self, hs: &[usize]) -> Result<Vec<usize>> {
        called("face_counts", || {
            Ok(hs.iter().map(|&h| self.cost(&[h])).collect())
        })
    }

    /// The triangles of `h`: their corners, and which three make each.
    pub fn triangulate(
        &mut self,
        h: usize,
        deflection: f64,
        out_positions: &mut Vec<f64>,
        out_indices: &mut Vec<u32>,
    ) -> Result<()> {
        called("triangulate", || {
            self.triangles(h, deflection)?
                .write_to(out_positions, out_indices);
            Ok(())
        })
    }

    /// Writes an STL file; how many triangles it has.
    pub fn write_stl(&self, h: usize, path: &str, deflection: f64) -> Result<usize> {
        called("STL", || {
            let mesh = self.triangles(h, deflection)?;
            let written = std::fs::File::create(path).and_then(|file| write_text(&mesh, file));
            if let Err(e) = written {
                fail!("write failed: {e}");
            }
            Ok(mesh.triangles.len())
        })
    }

    /// The mesh that collisions are looked for on. It is made of a copy of `h` where it stands by
    /// itself, and `out_pose` (row-major 3x4) tells where `h` is. By face, `out_faces` gets `[1
    /// proven, normal, inplane, tol]`: how far the face and its triangles may be apart. The result
    /// is how far they were seen to be (mm).
    pub fn collision_mesh(
        &self,
        h: usize,
        deflection: f64,
        out_positions: &mut Vec<f64>,
        out_indices: &mut Vec<u32>,
        out_pose: &mut Vec<f64>,
        out_faces: &mut Vec<f64>,
        out_tri_faces: &mut Vec<u32>,
    ) -> Result<f64> {
        called("collision_mesh", || {
            let s = self.shape(h)?;
            let mesh =
                CollisionMesh::of(&private_copy(&s.located(Location::default()))?, deflection)?;
            out_pose.extend(pose_of(s.location())?);
            mesh.triangles.write_to(out_positions, out_indices);
            out_faces.extend(mesh.bands);
            out_tri_faces.extend(mesh.triangles.faces);
            Ok(mesh.off)
        })
    }

    /// The same of the solids of `h` alone.
    pub fn solids_collision_mesh(
        &self,
        h: usize,
        deflection: f64,
        out_positions: &mut Vec<f64>,
        out_indices: &mut Vec<u32>,
        out_pose: &mut Vec<f64>,
        out_faces: &mut Vec<f64>,
        out_tri_faces: &mut Vec<u32>,
    ) -> Result<f64> {
        called("solids_collision_mesh", || {
            let s = self.shape(h)?;
            if !Explorer::find(s, ShapeEnum::Solid).more() {
                fail!("the shape has no solid");
            }
            let own = private_copy(&s.located(Location::default()))?;
            let solids = compound_of(Explorer::find(&own, ShapeEnum::Solid))?;
            let mesh = CollisionMesh::of(&solids, deflection)?;
            out_pose.extend(pose_of(s.location())?);
            mesh.triangles.write_to(out_positions, out_indices);
            out_faces.extend(mesh.bands);
            out_tri_faces.extend(mesh.triangles.faces);
            Ok(mesh.off)
        })
    }
}

impl Triangles {
    fn write_to(&self, positions: &mut Vec<f64>, indices: &mut Vec<u32>) {
        positions.extend(self.corners.iter().flat_map(|p| [p.x(), p.y(), p.z()]));
        indices.extend_from_slice(self.triangles.as_flattened());
    }
}

/// An STL file as text, with seven digits for each number.
fn write_text(mesh: &Triangles, file: impl std::io::Write) -> std::io::Result<()> {
    fn put(text: &mut String, p: [f64; 3]) {
        for x in p {
            work::tick();
            // As C writes `% 12e`: a sign or a space, and an exponent of two digits at least.
            let number = format!("{x:.6e}");
            let (digits, power) = number.split_once('e').unwrap_or((&number, "0"));
            let (sign, power) = match power.strip_prefix('-') {
                Some(power) => ('-', power),
                None => ('+', power),
            };
            let space = if digits.starts_with('-') { " " } else { "  " };
            let _ = write!(text, "{space}{digits}e{sign}{power:0>2}");
        }
        text.push('\n');
    }
    // A corner is written about six times.
    let mut corners = String::new();
    let mut ends = vec![0];
    for p in &mesh.corners {
        work::tick();
        put(&mut corners, [p.x(), p.y(), p.z()]);
        ends.push(corners.len());
    }
    let mut out = std::io::BufWriter::with_capacity(1 << 20, file);
    out.write_all(b"solid \n")?;
    let mut line = String::new();
    for t in &mesh.triangles {
        work::tick();
        let [a, b, c] = t.map(|n| mesh.corners[n as usize].xyz());
        let normal = (b - a).crossed(c - b);
        let size = normal.modulus();
        let normal = if size > 0.0 {
            normal * (1.0 / size)
        } else {
            normal
        };
        line.clear();
        put(&mut line, normal.to_array());
        out.write_all(b" facet normal")?;
        out.write_all(line.as_bytes())?;
        out.write_all(b"   outer loop\n")?;
        for n in t.map(|n| n as usize) {
            work::tick();
            out.write_all(b"     vertex")?;
            out.write_all(&corners.as_bytes()[ends[n]..ends[n + 1]])?;
        }
        out.write_all(b"   endloop\n endfacet\n")?;
    }
    out.write_all(b"endsolid\n")?;
    out.flush()
}

// ---- collisions ----------------------------------------------------------------------------------------

/// How far (mm) a face may be from its triangles: `datum_core::collide::MAX_MESH_DEVIATION_MM`. A mesh that is farther
/// off is not used.
pub(crate) const COLLISION_LIMIT: f64 = 0.0125;

struct CollisionMesh {
    triangles: Triangles,
    /// By face `[1 proven, normal, inplane, tol]`, or four times 0.
    bands: Vec<f64>,
    off: f64,
}

/// What is known of one face.
struct FaceMesh {
    off: f64,
    band: [f64; 4],
}

impl CollisionMesh {
    /// Of `s`, which is a private copy where it stands by itself.
    fn of(s: &Shape, deflection: f64) -> Answer<CollisionMesh> {
        require_deflection(deflection)?;
        mesh_coarsely(s, deflection)?;
        let faces = MeshedFace::all(s)?;
        let known: std::collections::BTreeMap<usize, FaceMesh> = faces
            .iter()
            .map(|face| face.mesh.addr())
            .zip(for_faces(&faces, FaceMesh::of)?)
            .collect();
        let mut out = CollisionMesh {
            triangles: triangles_of(s)?,
            bands: Vec::new(),
            off: 0.0,
        };
        for face in Explorer::find(s, ShapeEnum::Face) {
            work::tick();
            let face = MeshedFace::of(&face)?.and_then(|face| known.get(&face.mesh.addr()));
            // (It would leave a hole.)
            let Some(face) = face else {
                fail!("a face could not be meshed");
            };
            out.off = out.off.max(face.off);
            out.bands.extend(face.band);
        }
        if out.triangles.triangles.is_empty() {
            fail!("the shape produced no triangles");
        }
        Ok(out)
    }
}

impl FaceMesh {
    fn of(face: &MeshedFace) -> Answer<FaceMesh> {
        let seen = most(&face.strayed()?);
        // What the mesher saw itself: at the same places, but between points of the same parameters.
        let told = face.mesh.read().deflection;
        if let Some(flat) = flat(face)? {
            let tol = tolerance(face);
            return Ok(FaceMesh {
                off: seen.max(told.min(flat.normal + flat.inplane + tol)),
                band: [1.0, flat.normal, flat.inplane, tol],
            });
        }
        let mut off = seen.max(told);
        if off > COLLISION_LIMIT {
            if let Some(proven) = hold(face, COLLISION_LIMIT)? {
                off = proven;
            }
        }
        Ok(FaceMesh {
            off,
            band: [0.0; 4],
        })
    }
}

fn most(of: &[f64]) -> f64 {
    of.iter().copied().fold(0.0, f64::max)
}

/// Splits triangles of a curved face until all are proven to be within `limit` of it. The bound that is proven then;
/// `None` where there is none.
pub(crate) fn hold(face: &MeshedFace, limit: f64) -> Answer<Option<f64>> {
    for pass in 0.. {
        work::tick();
        let Some(curved) = Curved::of(face)? else {
            return Ok(None);
        };
        let Some(bounds) = curved.bounds(limit)? else {
            return Ok(None);
        };
        let bad: Vec<usize> = (0..bounds.len()).filter(|&t| bounds[t] > limit).collect();
        if bad.is_empty() || pass >= 8 || !face.split(&bad)? {
            let bound = most(&bounds);
            if pass > 0 {
                // (What the mesher said is about triangles that are gone.)
                face.mesh.write().deflection = bound;
            }
            return Ok(Some(bound));
        }
    }
    unreachable!("the loop has no end of its own")
}

// ---- triangles that are there already ------------------------------------------------------------------

/// The triangles of the faces of `h` that belong to no solid, nine numbers each. None when one of
/// these faces is no triangle.
pub fn mesh_triangles(ctx: &OcctCtx, h: usize) -> Result<Vec<f64>> {
    called("mesh_triangles", || {
        let mut out = Vec::new();
        for face in Explorer::new(ctx.at(h)?, ShapeEnum::Face, ShapeEnum::Solid) {
            work::tick();
            let Some(corners) = corners_of(&face)? else {
                return Ok(Vec::new());
            };
            for corner in &corners {
                work::tick();
                out.extend(occt_topo::brep::tool::pnt(corner).xyz().to_array());
            }
        }
        Ok(out)
    })
}

/// Whether every face of `h` belongs to a solid.
pub fn all_solid(ctx: &OcctCtx, h: usize) -> Result<bool> {
    called("all_solid", || {
        Ok(!Explorer::new(ctx.at(h)?, ShapeEnum::Face, ShapeEnum::Solid).more())
    })
}

/// How many faces have no triangles once those smaller than `area` (mm²) lost theirs.
pub fn missing_without_small_faces(
    ctx: &OcctCtx,
    h: usize,
    deflection: f64,
    area: f64,
) -> Result<usize> {
    called("missing_without_small_faces", || {
        let own = private_copy(ctx.shape(h)?)?;
        mesh_coarsely(&own, deflection)?;
        for face in Explorer::find(&own, ShapeEnum::Face) {
            work::tick();
            if area_integral(&face)?.value < area {
                Builder.update_face_triangulation(&Face::from_shape_unchecked(face), None, true)?;
            }
        }
        faces_missing(&own)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::context::empty_ctx;

    fn text(corners: &[[f64; 3]], triangles: Vec<[u32; 3]>) -> String {
        let corners = corners.iter().map(|p| occt_gp::Pnt::new(p[0], p[1], p[2]));
        let mesh = Triangles {
            corners: corners.collect(),
            triangles,
            faces: Vec::new(),
        };
        let mut out = Vec::new();
        write_text(&mesh, &mut out).unwrap();
        String::from_utf8(out).unwrap()
    }

    #[test]
    fn an_stl_file_has_the_numbers_as_c_writes_them() {
        let written = text(
            &[[0.0, -0.0, 1.5], [12.0, 0.0, 1.5], [0.0, 1.25e-7, 1.5]],
            vec![[0, 1, 2]],
        );
        let right = "solid \n facet normal  0.000000e+00 -0.000000e+00  1.000000e+00\n   outer loop\n     \
                     vertex  0.000000e+00 -0.000000e+00  1.500000e+00\n     \
                     vertex  1.200000e+01  0.000000e+00  1.500000e+00\n     \
                     vertex  0.000000e+00  1.250000e-07  1.500000e+00\n   endloop\n endfacet\nendsolid\n";
        assert_eq!(written, right);
    }

    #[test]
    fn an_stl_file_does_not_depend_on_the_threads() {
        let mut ctx = empty_ctx();
        let ctx = ctx.pin_mut().get_mut();
        let block = ctx.box3(20.0, 14.0, 9.0).unwrap();
        let ball = ctx.sphere(17.0).unwrap();
        let drill = ctx.cylinder(5.0, 40.0).unwrap();
        let body = ctx.fuse(block, ball).unwrap();
        let body = ctx.cut(body, drill).unwrap();
        let written = |threads: usize| {
            occt_parallel::set_threads(threads);
            let mesh = triangles_within(ctx.shape(body).unwrap(), 0.01).unwrap();
            let mut out = Vec::new();
            write_text(&mesh, &mut out).unwrap();
            out
        };
        let one = written(1);
        assert!(one.len() > 100_000);
        for threads in [2, 5, 16] {
            assert!(written(threads) == one, "{threads} threads");
        }
    }

    /// A ball: how far its triangles are from it is known by a formula, everywhere.
    #[test]
    fn a_collision_mesh_of_a_ball_is_within_what_it_says() {
        let mut ctx = empty_ctx();
        for diameter in [3.0, 40.0, 300.0] {
            let ball = ctx.pin_mut().get_mut().sphere(diameter).unwrap();
            let own = private_copy(ctx.shape(ball).unwrap()).unwrap();
            let mesh = CollisionMesh::of(&own, 0.005).unwrap();
            assert!(mesh.off <= COLLISION_LIMIT, "{diameter}: {}", mesh.off);
            for t in &mesh.triangles.triangles {
                work::tick();
                let [a, b, c] = t.map(|n| mesh.triangles.corners[n as usize].xyz());
                for (u, v) in [(0.5, 0.5), (0.5, 0.0), (0.0, 0.5), (1.0 / 3.0, 1.0 / 3.0)] {
                    let p = a + (b - a) * u + (c - a) * v;
                    let off = (0.5 * diameter - p.modulus()).abs();
                    assert!(off <= mesh.off + 1e-9, "{diameter}: {off} > {}", mesh.off);
                }
            }
        }
    }
}
