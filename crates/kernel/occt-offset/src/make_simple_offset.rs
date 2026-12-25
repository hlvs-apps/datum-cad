// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_MakeSimpleOffset.{hxx,cxx}`: the parallel shell of a shape without any intersection, and the solid between
//! both.

use std::sync::Arc;

use occt_brepadaptor::{BRepAdaptorCurve2d, BRepAdaptorSurface};
use occt_brepbuilder::{MakeEdge, MakeFace};
use occt_brepbuilder2::brep_lib::build_curves3d;
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepbuilder2::modifier::Modifier;
use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_geom::{Curve, GeomSurface, HCurve, HSurface, Surface, TrimmedCurve};
use occt_geomfill::profiler::GeomFillGenerator;
use occt_gp::{precision, Dir2d, Pnt2d};
use occt_sewing::Quilt;
use occt_shapeanalysis::shape_analysis::FreeBounds;
use occt_shapeanalysis::shape_build::ShapeBuildReShape;
use occt_shapefix::edge::ShapeFixEdge;
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::{
    top_exp, topods, Builder, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, Location, Orientation, Shape,
    ShapeEnum, Shell,
};

use crate::error::{Error, Result, SimpleOffsetStatus};
use crate::shape_maps::DataMapOfShapeShape;
use crate::simple_offset::SimpleOffset;

/// `BRepOffset_MakeSimpleOffset`. The fields are the members of the C++ class, in its order.
pub struct MakeSimpleOffset {
    input_shape: Shape,
    offset_value: f64,
    tolerance: f64,
    is_build_solid: bool,
    max_angle: f64,
    error: SimpleOffsetStatus,
    is_done: bool,
    /// Vertex of a free border: the edge from it to its image. All keys are FORWARD.
    map_ve: DataMapOfShapeShape,
    builder: Modifier,
    reshape: ShapeBuildReShape,
    res_shape: Shape,
}

impl Default for MakeSimpleOffset {
    fn default() -> Self {
        Self::new()
    }
}

impl MakeSimpleOffset {
    pub fn new() -> Self {
        Self::from_shape(&Shape::default(), 0.0)
    }

    pub fn from_shape(the_input_shape: &Shape, the_offset_value: f64) -> Self {
        Self {
            input_shape: the_input_shape.clone(),
            offset_value: the_offset_value,
            tolerance: precision::confusion(),
            is_build_solid: false,
            max_angle: 0.0,
            error: SimpleOffsetStatus::Ok,
            is_done: false,
            map_ve: DataMapOfShapeShape::new(),
            builder: Modifier::default(),
            reshape: ShapeBuildReShape::new(),
            res_shape: Shape::default(),
        }
    }

    pub fn initialize(&mut self, the_input_shape: &Shape, the_offset_value: f64) {
        self.input_shape = the_input_shape.clone();
        self.offset_value = the_offset_value;
        self.clear();
    }

    fn clear(&mut self) {
        self.is_done = false;
        self.error = SimpleOffsetStatus::Ok;
        self.max_angle = 0.0;
        self.map_ve.clear();
        self.reshape.clear();
    }

    pub fn get_error(&self) -> SimpleOffsetStatus {
        self.error
    }

    pub fn get_error_message(&self) -> &'static str {
        self.error.message()
    }

    pub fn get_build_solid_flag(&self) -> bool {
        self.is_build_solid
    }

    /// Whether the result is the solid between the shape and its parallel shell.
    pub fn set_build_solid_flag(&mut self, the_build_flag: bool) {
        self.is_build_solid = the_build_flag;
    }

    pub fn get_offset_value(&self) -> f64 {
        self.offset_value
    }

    pub fn set_offset_value(&mut self, the_offset_value: f64) {
        self.offset_value = the_offset_value;
    }

    pub fn get_tolerance(&self) -> f64 {
        self.tolerance
    }

    pub fn set_tolerance(&mut self, the_value: f64) {
        self.tolerance = the_value;
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }

    pub fn get_result_shape(&self) -> &Shape {
        &self.res_shape
    }

    /// `BRepOffset_MakeSimpleOffset::GetSafeOffset`: the largest offset for which the tolerances of the result are
    /// expected to stay below `the_expected_toler`.
    pub fn get_safe_offset(&mut self, the_expected_toler: f64) -> f64 {
        if self.input_shape.is_null() {
            return 0.0;
        }
        if self.max_angle == 0.0 {
            self.compute_max_angle();
        }
        let max_tol = bt::max_tolerance(&self.input_shape, ShapeEnum::Vertex);
        let exp_offset = (the_expected_toler - max_tol) / (2.0 * self.max_angle);
        if exp_offset < 0.0 {
            0.0
        } else {
            exp_offset
        }
    }

    /// `BRepOffset_MakeSimpleOffset::Perform`. Ask `is_done` and `get_error` afterwards.
    pub fn perform(&mut self) -> Result<()> {
        self.clear();
        if self.input_shape.is_null() {
            self.error = SimpleOffsetStatus::NullInputShape;
            return Ok(());
        }
        if self.max_angle == 0.0 {
            self.compute_max_angle();
        }
        self.builder.init(&self.input_shape);
        let mapper = SimpleOffset::new(&self.input_shape, self.offset_value, self.tolerance)?;
        self.builder.perform(&mapper)?;
        if !self.builder.is_done() {
            self.error = SimpleOffsetStatus::ErrorOffsetComputation;
            return Ok(());
        }
        self.res_shape = self.builder.modified_shape(&self.input_shape)?.clone();

        // The images of degenerated edges are degenerated.
        for x in Explorer::find(&self.input_shape, ShapeEnum::Edge) {
            if bt::degenerated(&topods::edge(&x)?) {
                Builder.degenerated(&topods::edge(self.builder.modified_shape(&x)?)?, true)?;
            }
        }
        if self.is_build_solid && !self.build_missing_walls()? {
            return Ok(());
        }
        self.is_done = true;
        Ok(())
    }

    /// `BRepOffset_MakeSimpleOffset::ComputeMaxAngle`: the largest angle between two faces at an edge.
    fn compute_max_angle(&mut self) {
        compute_max_angle_on_shape(&self.input_shape, &mut self.max_angle);
    }

    /// `BRepOffset_MakeSimpleOffset::BuildMissingWalls`: makes the solid. False when there is an error.
    fn build_missing_walls(&mut self) -> Result<bool> {
        let bb = Builder;
        let new_faces = bb.make_compound();
        // One wall for each edge of the closed free borders.
        let fb = FreeBounds::from_shape_shared(&self.input_shape, false, false, false);
        for w in Explorer::find(fb.get_closed_wires(), ShapeEnum::Wire) {
            for e in Explorer::find(&w, ShapeEnum::Edge) {
                let new_face = self.build_wall_face(&topods::edge(&e)?)?;
                if new_face.is_null() {
                    self.error = SimpleOffsetStatus::ErrorWallFaceComputation;
                    return Ok(false);
                }
                bb.add(&new_faces, &new_face)?;
            }
        }

        let mut sfe = ShapeFixEdge::new();
        sfe.set_context(Some(self.reshape.clone()));
        for e in Explorer::find(&new_faces, ShapeEnum::Edge) {
            sfe.fix_same_parameter(&topods::edge(&e)?, 0.0);
        }
        if let Some(context) = sfe.context() {
            self.reshape = context.clone();
        }

        let res_compound = bb.make_compound();
        for s in [&self.input_shape, &self.res_shape, new_faces.as_shape()] {
            for f in Explorer::find(s, ShapeEnum::Face) {
                bb.add(&res_compound, &f)?;
            }
        }
        let res_compound = self.reshape.apply(&res_compound, ShapeEnum::Shape);

        let mut quilt = Quilt::new();
        quilt.add(&res_compound)?;
        let mut res_shell = Shell::default();
        for s in Explorer::find(&quilt.shells()?, ShapeEnum::Shell) {
            if !res_shell.is_null() {
                self.error = SimpleOffsetStatus::ErrorInvalidNbShells;
                return Ok(false);
            }
            res_shell = topods::shell(&s)?;
        }
        if res_shell.is_null() || !bt::is_closed(&res_shell) {
            self.error = SimpleOffsetStatus::ErrorNonClosedShell;
            return Ok(false);
        }
        let res_solid = bb.make_solid();
        bb.add(&res_solid, &res_shell)?;
        self.res_shape = res_solid.into_shape();
        Ok(true)
    }

    /// `BRepOffset_MakeSimpleOffset::BuildWallFace`: the wall between an edge and its image. Null when a side of it
    /// cannot be made.
    fn build_wall_face(&mut self, the_orig_edge: &Edge) -> Result<Face> {
        // The border is the edge, wall 1, the image backwards, wall 2.
        let new_edge = topods::edge(self.builder.modified_shape(the_orig_edge)?)?.oriented(Orientation::Reversed);
        let (new_v1, new_v2) = top_exp::vertices(&new_edge, false);
        let orig_copy = the_orig_edge.oriented(Orientation::Forward);
        let (v1, v2) = top_exp::vertices(&orig_copy, false);
        let mut walls = Vec::new();
        for (v, new_v) in [(v2, new_v2), (v1, new_v1)] {
            let forward_v = v.oriented(Orientation::Forward);
            if let Some(wall) = self.map_ve.seek(&forward_v) {
                walls.push(topods::edge(wall)?);
            } else {
                let me = MakeEdge::from_vertices(&forward_v, &new_v.oriented(Orientation::Reversed))?;
                if !me.is_done() {
                    return Ok(Face::default());
                }
                let wall = me.edge()?.clone();
                self.map_ve.bind(&forward_v, wall.as_shape().clone());
                walls.push(wall);
            }
        }
        let (wall1, wall2) = (walls[0].clone(), walls[1].oriented(Orientation::Reversed));

        let bb = Builder;
        let wire = bb.make_wire();
        bb.add(&wire, &orig_copy)?;
        bb.add(&wire, &wall1)?;
        bb.add(&wire, &new_edge)?;
        bb.add(&wire, &wall2)?;
        build_curves3d(&wire, 1.0e-5, Continuity::C1, 14, 0)?;

        // A plane wall, if there is one. C++ goes on when this throws.
        if let Ok((_, Some(face))) = make_face_wire(&wire, true) {
            return Ok(face);
        }

        // A ruled surface.
        let null = || Error::NullObject("BRepOffset_MakeSimpleOffset::BuildWallFace");
        let trimmed = |e: &Edge| -> Result<HCurve> {
            let (c, f, l) = bt::curve_transformed(e)?;
            Ok(Arc::new(Curve::Trimmed(TrimmedCurve::with_defaults(c.ok_or_else(null)?, f, l)?)))
        };
        let mut thrusec = GeomFillGenerator::new();
        thrusec.add_curve(&trimmed(the_orig_edge)?)?;
        thrusec.add_curve(&trimmed(&new_edge)?)?;
        thrusec.perform(precision::p_confusion())?;
        let surf: HSurface = Arc::new(Surface::BSpline(thrusec.into_surface().ok_or_else(null)?));
        let (uf, ul, vf, vl) = surf.bounds();
        let loc = Location::default();
        let conf = precision::confusion();
        let line = |x: f64, y: f64, d: Dir2d| -> Option<HCurve2d> {
            Some(Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(x, y), d))))
        };
        bb.update_edge_pcurve(the_orig_edge, line(0.0, vf, Dir2d::DX), Some(&surf), &loc, conf)?;
        bb.update_edge_pcurve(&new_edge, line(0.0, vl, Dir2d::DX), Some(&surf), &loc, conf)?;
        let line1 = line(ul, 0.0, Dir2d::DY);
        let line2 = line(uf, 0.0, Dir2d::DY);
        if wall1.is_same(&wall2) {
            bb.update_edge_pcurves(&wall1, line1, line2, Some(&surf), &loc, conf)?;
            bb.update_edge_curve(&wall1, Some(Arc::new(surf.u_iso(uf)?)), &loc, conf)?;
            bb.range(&wall1, vf, vl, false)?;
        } else {
            for w in [&wall1, &wall2] {
                bb.same_parameter(w, false)?;
                bb.same_range(w, false)?;
            }
            for (w, l, u) in [(&wall1, line1, ul), (&wall2, line2, uf)] {
                bb.update_edge_pcurve(w, l, Some(&surf), &loc, conf)?;
                bb.range_on_surface(w, Some(&surf), &loc, vf, vl)?;
                bb.update_edge_curve(w, Some(Arc::new(surf.u_iso(u)?)), &loc, conf)?;
                bb.range(w, vf, vl, true)?;
            }
        }
        Ok(MakeFace::surface_wire(&surf, &wire, true)?.face_result()?.clone())
    }

    /// `BRepOffset_MakeSimpleOffset::Generated`: the image of a subshape of the input.
    pub fn generated(&mut self, the_shape: &Shape) -> Result<Shape> {
        let res = self.builder.modified_shape(the_shape)?;
        if res.is_null() {
            return Ok(res.clone());
        }
        Ok(self.reshape.apply(res, ShapeEnum::Shape))
    }

    /// `BRepOffset_MakeSimpleOffset::Modified`: what the shape was replaced by when the walls were made. Null when it
    /// was not.
    pub fn modified(&mut self, the_shape: &Shape) -> Shape {
        match self.reshape.status_shape(the_shape, false) {
            (0, _) => Shape::default(),
            (_, res) => res,
        }
    }
}

/// `tgtfaces`: raises `the_res_angle` to the largest angle between both faces at points along the edge.
fn tgtfaces(ed: &Edge, f1: &Face, f2: &Face, couture: bool, the_res_angle: &mut f64) -> Result<()> {
    if bt::curve_on_surface(ed, f1).0.is_none() || bt::curve_on_surface(ed, f2).0.is_none() {
        return Ok(());
    }
    let hs1 = BRepAdaptorSurface::new(f1, false)?;
    let hs2 = if couture { hs1.clone() } else { BRepAdaptorSurface::new(f2, false)? };
    let mut e = ed.oriented(Orientation::Forward);
    let c2d1 = BRepAdaptorCurve2d::new(&e, f1)?;
    if couture {
        e.set_orientation(Orientation::Reversed);
    }
    let c2d2 = BRepAdaptorCurve2d::new(&e, f2)?;
    let sides = [(&c2d1, &hs1, f1), (&c2d2, &hs2, f2)];
    let (mut f, mut l) = bt::range(&e);
    // The ends may be singular points of the surfaces.
    let eps = (l - f) / 100.0;
    f += eps;
    l -= eps;
    let nbpnt = 23;
    'points: for i in 0..=nbpnt {
        let u = f + (l - f) * f64::from(i) / f64::from(nbpnt);
        let mut normals = [occt_gp::Vec3::default(); 2];
        for (n, (c2d, hs, face)) in normals.iter_mut().zip(sides) {
            let p = c2d.value(u)?;
            let d = hs.d1(p.x(), p.y())?;
            *n = d.d1u.crossed(&d.d1v);
            let norm = n.magnitude();
            if !(norm > 1.0e-12) {
                continue 'points;
            }
            n.divide(norm);
            if face.orientation() == Orientation::Reversed {
                n.reverse();
            }
        }
        let current_ang = normals[0].angle(&normals[1])?;
        if *the_res_angle < current_ang {
            *the_res_angle = current_ang;
        }
    }
    Ok(())
}

/// `ComputeMaxAngleOnShape`
fn compute_max_angle_on_shape(s: &Shape, the_res_angle: &mut f64) {
    let mut m = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(s, ShapeEnum::Edge, ShapeEnum::Face, &mut m);
    for (e, faces) in m.iter() {
        let Some(f1) = faces.first() else {
            continue;
        };
        let other = faces.iter().find(|f| !f.is_same(f1));
        // Without another face the edge may be a seam.
        let couture = other.is_none()
            && Explorer::find(f1, ShapeEnum::Edge).any(|c| e.is_same(&c) && e.orientation() != c.orientation());
        let f2 = match other {
            Some(f2) => f2,
            None if couture => f1,
            None => continue,
        };
        let (Ok(e), Ok(f1), Ok(f2)) = (topods::edge(e), topods::face(f1), topods::face(f2)) else {
            continue;
        };
        if bt::continuity_faces(&e, &f1, &f2) <= Continuity::C0 {
            // C++ catches what this throws.
            let _ = tgtfaces(&e, &f1, &f2, couture, the_res_angle);
        }
    }
}
