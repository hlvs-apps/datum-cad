//! Free-form faces, and solids made of them.

use std::sync::Arc;

use occt_bndbase::uv_bounds::uv_bounds;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_brepbuilder::make_solid::MakeSolid;
use occt_brepbuilder::MakeFace;
use occt_brepbuilder2::brep_lib::orient_closed_solid;
use occt_geom::{BSplineSurface, HSurface, Surface};
use occt_gp::precision::confusion;
use occt_gp::Pnt;
use occt_offset::MakeThickSolid;
use occt_parallel::work;
use occt_sewing::Sewing;
use occt_topo::brep::tool::{is_closed, surface, surface_transformed};
use occt_topo::{Explorer, Face, Shape, ShapeEnum, Shell};

use crate::brep::is_valid;
use crate::context::{private_copy, OcctCtx};
use crate::error::{called, fail, Answer, Result};
use crate::history::{faces_of, FaceHist};
use crate::primitives::{finite, sound_solid};
use crate::volumes::area_of;

/// The most poles of a patch in one direction, and the most patches of one solid.
const MOST_POLES: usize = 64;
const MOST_PATCHES: usize = 256;

/// How far apart (mm) the borders of two patches may be that are sewn.
const SEAM: f64 = 1e-6;

/// The knots of a clamped spline of this degree over 0 to 1 with `poles` poles, and how often each counts.
fn clamped_knots(poles: usize, degree: usize) -> (Vec<f64>, Vec<i32>) {
    let spans = poles - degree;
    let knots = (0..=spans).map(|i| i as f64 / spans as f64).collect();
    let mut counts = vec![1; spans + 1];
    counts[0] = degree as i32 + 1;
    counts[spans] = degree as i32 + 1;
    (knots, counts)
}

/// The face that `made` holds, when it is there and valid.
fn sound_face(made: MakeFace, why: &str) -> Answer<Face> {
    if !made.is_done() {
        fail!("{why}");
    }
    let face = made.face_result()?;
    if !is_valid(face)? {
        fail!("{why}");
    }
    Ok(face.clone())
}

impl OcctCtx {
    /// The kind of surface of every face of `h`: 0 plane, 1 cylinder, 2 cone, 3 sphere, 4 torus, 5 Bezier,
    /// 6 B-spline, 7 revolution, 8 extrusion, 9 offset, 10 other.
    pub fn face_surface_types(&mut self, h: usize, out: &mut Vec<u8>) -> Result<()> {
        called("face_surface_types", || {
            for face in faces_of(self.shape(h)?).iter() {
                work::tick();
                let face = Face::from_shape_unchecked(face.clone());
                out.push(BRepAdaptorSurface::new(&face, true)?.get_type() as u8);
            }
            Ok(())
        })
    }

    /// The spline surface with this net of poles (x, y and z each, `cols` in a row), of degree 3 or
    /// less, as a face.
    pub fn surface_patch(&mut self, cols: usize, poles: &[f64]) -> Result<usize> {
        called("surface_patch", || {
            let (poles, rest) = poles.as_chunks::<3>();
            let rows = poles.len().checked_div(cols).unwrap_or(0);
            let sizes = 2..=MOST_POLES;
            if !rest.is_empty()
                || poles.len() != rows * cols
                || !sizes.contains(&rows)
                || !sizes.contains(&cols)
            {
                fail!("invalid control net dimensions");
            }
            if !finite(poles.as_flattened()) {
                fail!("non-finite control point");
            }
            // The net comes row by row; the surface has v within u.
            let net = (0..cols).flat_map(|u| (0..rows).map(move |v| poles[v * cols + u]));
            let net: Vec<Pnt> = net.map(|[x, y, z]| Pnt::new(x, y, z)).collect();
            let (du, dv) = ((cols - 1).min(3), (rows - 1).min(3));
            let ((u, u_counts), (v, v_counts)) = (clamped_knots(cols, du), clamped_knots(rows, dv));
            let (du, dv) = (du as i32, dv as i32);
            let patch = BSplineSurface::new(
                &net, rows, &u, &v, &u_counts, &v_counts, du, dv, false, false,
            )?;
            let patch: HSurface = Arc::new(Surface::BSpline(patch));
            let made = MakeFace::surface(&patch, confusion())?;
            let face = sound_face(made, "the control net produces an invalid face")?.into_shape();
            if area_of(&face)? <= confusion() * confusion() {
                fail!("the control net produces a face without area");
            }
            self.push(face, FaceHist::New)
        })
    }

    /// The part of face `h` between these parts, 0 to 1, of its ranges in u and v.
    pub fn trim_surface(&mut self, h: usize, u0: f64, u1: f64, v0: f64, v1: f64) -> Result<usize> {
        called("trim_surface", || {
            let face = face_of(self.at(h)?)?;
            let part = |a: f64, b: f64| 0.0 <= a && a < b && b <= 1.0;
            if !part(u0, u1) || !part(v0, v1) {
                fail!("needs increasing bounds between zero and one");
            }
            let Some(whole) = surface_transformed(&face)? else {
                fail!("the face has no surface");
            };
            let (a, b, c, d) = uv_bounds(&face)?;
            let (u, v) = (|t: f64| a + t * (b - a), |t: f64| c + t * (d - c));
            let made = MakeFace::surface_bounds(&whole, u(u0), u(u1), v(v0), v(v1), confusion())?;
            let why = "could not construct a valid face within the requested surface bounds";
            let cut = sound_face(made, why)?.oriented(face.orientation());
            self.push(cut.into_shape(), FaceHist::Same(h))
        })
    }

    /// The solid that `faces` bound, sewn together.
    pub fn stitch(&mut self, faces: &[usize]) -> Result<usize> {
        called("stitch", || {
            if !(2..=MOST_PATCHES).contains(&faces.len()) {
                fail!("needs 2 to {MOST_PATCHES} patches");
            }
            let mut sewing = Sewing::new(SEAM, true, true, true, false);
            sewing.set_max_tolerance(SEAM);
            let mut patches = Vec::new();
            for &h in faces {
                work::tick();
                let patch = private_copy(face_of(self.at(h)?)?.as_shape())?;
                sewing.add(&patch)?;
                patches.push((h, patch));
            }
            sewing.perform()?;
            let (free, several) = (sewing.nb_free_edges(), sewing.nb_multiple_edges());
            let deleted = sewing.nb_deleted_faces();
            if (free, several, deleted) != (0, 0, 0) {
                fail!(
                    "sewing left {free} free edges, {several} non-manifold edges and {deleted} \
                     deleted faces"
                );
            }
            let sewn = sewing.sewed_shape().clone();
            if sewn.is_null() || sewn.shape_type() != ShapeEnum::Shell || !is_closed(&sewn) {
                fail!("the patches do not form one closed shell");
            }
            if faces_of(&sewn).extent() != faces.len() {
                fail!("the shell does not contain every supplied patch exactly once");
            }
            let mut solid = MakeSolid::from_shells(&[Shell::from_shape_unchecked(sewn)])?
                .solid()
                .clone();
            if !orient_closed_solid(&mut solid)? {
                fail!("the sewn shell has no consistent inside and outside");
            }
            let solid = sound_solid(solid.into_shape())?;
            let hist = FaceHist::of_builder(&solid, &patches, |face| vec![sewing.modified(face)]);
            self.push(solid, hist)
        })
    }

    /// Face `face` made a solid of this thickness (mm), to the side of its normal.
    pub fn thicken(&mut self, face: usize, distance: f64) -> Result<usize> {
        called("thicken", || {
            if !distance.is_finite() || distance == 0.0 {
                fail!("needs a finite offset that is not zero");
            }
            let patch = private_copy(face_of(self.at(face)?)?.as_shape())?;
            let mut thick = MakeThickSolid::new();
            thick.make_thick_solid_by_simple(&patch, distance)?;
            if !thick.is_done() {
                fail!("could not offset and close the patch");
            }
            let solid = sound_solid(thick.shape().clone())?;
            // The patch is one wall of the solid, as it was or built anew on the same surface.
            let on = |face: &Shape| surface(&Face::from_shape_unchecked(face.clone())).0;
            let hist = FaceHist::table(&solid, &[(face, patch)], |patch, take| {
                let Some(patch) = on(patch) else { return };
                for wall in Explorer::find(&solid, ShapeEnum::Face) {
                    work::tick();
                    if on(&wall).is_some_and(|wall| Arc::ptr_eq(&wall, &patch)) {
                        take(&wall);
                    }
                }
            });
            self.push(solid, hist)
        })
    }
}

/// `s`, when it is a face.
fn face_of(s: &Shape) -> Answer<Face> {
    if s.is_null() || s.shape_type() != ShapeEnum::Face {
        fail!("needs a surface face");
    }
    Ok(Face::from_shape_unchecked(s.clone()))
}
