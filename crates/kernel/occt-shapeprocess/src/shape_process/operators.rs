// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeProcess_OperLibrary: the operators. Each reads its parameters from the context and leaves its result there.

use std::f64::consts::PI;

use occt_brepbuilder::brep_lib::update_tolerances;
use occt_brepbuilder2::brep_lib::regularity::encode_regularity;
use occt_brepbuilder2::modifier::{Modification, Modifier, NewSurface};
use occt_geom::Shape as Continuity;
use occt_shapeanalysis::prelude::*;
use occt_shapefix::{shapefix, ShapeFixFixSmallFace, ShapeFixFixSmallSolid, ShapeFixShape, ShapeFixShapeTolerance, ShapeFixSplitCommonVertex, ShapeFixWireframe};
use occt_shapeupgrade::{BezierModes, ContinuityOptions, ShapeDivide};

use super::{Operation, ShapeContext};
use crate::shape_custom::{Answer, BSplineRestriction, ConvertToBSpline, ConvertToRevolution, DirectModification, NewCurve, Restriction, RestrictionParameters, SweptToElementary};
use crate::Result;

/// ApplyModifier: the modification goes through the parts of compounds one by one, and what became of the parts into
/// `map`. Vertices without new geometry stay the ones of the shape.
fn apply_modifier(s: &Shape, ctx: &mut ShapeContext, m: &dyn Modification, map: &mut IndexedDataMapOfShape<Shape>) -> Result<Shape> {
    let sf = s.oriented(Orientation::Forward);
    if sf.shape_type() == ShapeEnum::Compound {
        let mut modified = false;
        let c = Builder.make_compound();
        for child in TIter::of(&sf) {
            let part = child.located(Location::default());
            let mut res = match map.seek(&part) {
                Some(r) => r.oriented(part.orientation()),
                None => {
                    // The parts are recorded without messages; these follow with the whole.
                    let said = std::mem::take(&mut ctx.said);
                    let r = apply_modifier(&part, ctx, m, map);
                    ctx.said = said;
                    let r = r?;
                    bind(map, &part, r.clone());
                    r
                }
            };
            modified |= !res.is_same(&part);
            res.set_location(child.location().clone());
            Builder.add(&c, &res)?;
        }
        if !modified {
            return Ok(s.clone());
        }
        bind(map, &sf, c.as_shape().clone());
        return Ok(c.as_shape().oriented(s.orientation()));
    }
    let mut md = Modifier::new(&sf);
    md.mutable_input = true;
    md.perform(m)?;
    ctx.record_modifier(&sf, &md)?;
    Ok(md.modified_shape(&sf)?.oriented(s.orientation()))
}

/// A modification that says for which faces and edges it has something new. The names are for a surface or a curve that was
/// something else and for one that was a spline already.
struct Telling<'a> {
    modification: &'a dyn Modification,
    said: HMessages,
    surface: [&'static str; 2],
    curve: Option<[&'static str; 2]>,
}

impl Modification for Telling<'_> {
    fn new_surface(&self, f: &Face) -> Answer<NewSurface> {
        let new = self.modification.new_surface(f)?;
        if new.is_some() {
            let old = bt::surface(f).0;
            let is_spline = old.is_some_and(|s| match &*s {
                Surface::RectangularTrimmed(t) => matches!(&**t.basis_surface(), Surface::BSpline(_)),
                s => matches!(s, Surface::BSpline(_)),
            });
            self.said.send(f, self.surface[usize::from(is_spline)]);
        }
        Ok(new)
    }

    fn new_curve(&self, e: &Edge) -> Answer<NewCurve> {
        let new = self.modification.new_curve(e)?;
        if let (Some(_), Some(names)) = (&new, &self.curve) {
            let old = bt::curve(e).0;
            let is_spline = old.as_ref().is_some_and(|c| match &**c {
                Curve::Trimmed(t) => matches!(&**t.basis_curve(), Curve::BSpline(_)),
                c => matches!(c, Curve::BSpline(_)),
            });
            if old.is_some() || names[0] == names[1] {
                self.said.send(e, names[usize::from(is_spline)]);
            }
        }
        Ok(new)
    }

    fn new_point(&self, v: &Vertex) -> Answer<(Pnt, f64)> {
        self.modification.new_point(v)
    }

    fn new_curve2d(&self, e: &Edge, f: &Face, new_e: &Edge, new_f: Option<&Face>) -> Answer<(Option<HCurve2d>, f64)> {
        self.modification.new_curve2d(e, f, new_e, new_f)
    }

    fn new_parameter(&self, v: &Vertex, e: &Edge) -> Answer<(f64, f64)> {
        self.modification.new_parameter(v, e)
    }

    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, new_e: &Edge, new_f1: &Face, new_f2: &Face) -> occt_brepbuilder2::Result<Continuity> {
        self.modification.continuity(e, f1, f2, new_e, new_f1, new_f2)
    }
}

fn modify(ctx: &mut ShapeContext, m: &dyn Modification, surface: [&'static str; 2], curve: Option<[&'static str; 2]>) -> Result<bool> {
    let m = &Telling { modification: m, said: ctx.said.clone(), surface, curve };
    let mut map = IndexedDataMapOfShape::new();
    let res = apply_modifier(&ctx.result().clone(), ctx, m, &mut map)?;
    ctx.record_map(&map)?;
    ctx.set_result(&res);
    Ok(true)
}

fn divide(ctx: &mut ShapeContext, mut tool: ShapeDivide) -> Result<bool> {
    if let Some(t) = ctx.real("MaxTolerance") {
        tool.max_tol = t;
    }
    split(ctx, tool)
}

fn split(ctx: &mut ShapeContext, mut tool: ShapeDivide) -> Result<bool> {
    tool.messages = Some(ctx.said.clone());
    if !tool.perform(true)? && tool.status(Status::Fail) {
        return Ok(false);
    }
    ctx.record(tool.context());
    ctx.set_result(tool.result());
    Ok(true)
}

/// A new shape and the context of the tool that made it.
fn changed(ctx: &mut ShapeContext, new: &Shape, reshape: &HReShape) -> bool {
    if !new.is_equal(ctx.result()) {
        ctx.record(reshape);
        ctx.set_result(new);
    }
    true
}

pub(super) fn perform(op: Operation, ctx: &mut ShapeContext) -> Result<bool> {
    let whole = ctx.result().clone();
    ctx.said = HMessages::new();
    match op {
        Operation::DirectFaces => modify(ctx, &DirectModification, ["DirectModification.NewSurface.MSG0"; 2], None),
        Operation::ElementaryToRevolution => modify(ctx, &ConvertToRevolution, ["ConvertToRevolution.NewSurface.MSG0"; 2], None),
        Operation::SweptToElementary => modify(ctx, &SweptToElementary, ["SweptToElementary.NewSurface.MSG0"; 2], None),
        Operation::SurfaceToBSpline => {
            let m = ConvertToBSpline {
                extrusion: ctx.boolean("LinearExtrusionMode").unwrap_or(true),
                revolution: ctx.boolean("RevolutionMode").unwrap_or(true),
                offset: ctx.boolean("OffsetMode").unwrap_or(true),
                plane: false,
            };
            modify(ctx, &m, ["ConvertToBSpline.NewSurface.MSG0"; 2], Some(["ConvertToBSpline.NewCurve.MSG0"; 2]))
        }
        Operation::BSplineRestriction => {
            let m = BSplineRestriction::new(restriction(ctx));
            let surface = ["BSplineRestriction.NewSurface.MSG0", "BSplineRestriction.NewSurface.MSG1"];
            modify(ctx, &m, surface, Some(["BSplineRestriction.NewCurve.MSG0", "BSplineRestriction.NewCurve.MSG1"]))
        }
        Operation::SameParameter => {
            shapefix::same_parameter(&whole, ctx.boolean("Force").unwrap_or(false), ctx.real("Tolerance3d").unwrap_or(CONFUSION), Some(&ctx.said))?;
            ctx.record(&HReShape::new());
            Ok(true)
        }
        Operation::SetTolerance => {
            if let (true, Some(v)) = (ctx.integer("Mode").unwrap_or(0) > 0, ctx.real("Value")) {
                let ratio = ctx.real("Ratio").unwrap_or(1.);
                if ratio >= 1. {
                    ShapeFixShapeTolerance::new().limit_tolerance(&whole, v / ratio, v * ratio, ShapeEnum::Shape);
                }
            }
            update_tolerances(&whole, true).map_err(occt_brepbuilder2::Error::from)?;
            if let Some(r) = ctx.real("Regularity") {
                encode_regularity(&whole, r)?;
            }
            Ok(true)
        }
        Operation::SplitAngle => divide(ctx, ShapeDivide::angle(&whole, ctx.real("Angle").unwrap_or(2. * PI))),
        Operation::SplitContinuity => {
            let c = |name| ctx.continuity(name).unwrap_or(Continuity::C1);
            let options = ContinuityOptions {
                curve3d: c("CurveContinuity"),
                curve2d: c("Curve2dContinuity"),
                surface: c("SurfaceContinuity"),
                tolerance3d: ctx.real("Tolerance3d").unwrap_or(1e-7),
                tolerance2d: ctx.real("Tolerance2d").unwrap_or(1e-9),
            };
            divide(ctx, ShapeDivide::continuity(&whole, options))
        }
        Operation::SplitClosedFaces => {
            let mut tool = ShapeDivide::closed(&whole, ctx.integer("NbSplitPoints").unwrap_or(1));
            if let Some(t) = ctx.real("CloseTolerance") {
                tool.precision = t;
            }
            tool.segment_mode = ctx.boolean("SegmentSurfaceMode").unwrap_or(true);
            divide(ctx, tool)
        }
        Operation::SplitClosedEdges => split(ctx, ShapeDivide::closed_edges(&whole)),
        Operation::ToBezier => {
            let tool = to_bezier(ctx, &whole);
            divide(ctx, tool)
        }
        Operation::FixWireGaps | Operation::DropSmallEdges => {
            let reshape = HReShape::new();
            let mut f = ShapeFixWireframe::from_shape(&whole);
            f.root.messages = Some(ctx.said.clone());
            f.root.set_context(Some(reshape.clone()));
            f.root.set_precision(ctx.real("Tolerance3d").unwrap_or(CONFUSION));
            if op == Operation::FixWireGaps {
                f.fix_wire_gaps()?;
                return Ok(changed(ctx, &f.shape(), &reshape));
            }
            if f.fix_small_edges()? {
                ctx.record(&reshape);
            }
            Ok(true)
        }
        Operation::FixFaceSize => {
            let reshape = HReShape::new();
            let mut f = ShapeFixFixSmallFace::new();
            f.root.messages = Some(ctx.said.clone());
            f.root.set_context(Some(reshape.clone()));
            f.init(&whole);
            if let Some(t) = ctx.real("Tolerance") {
                f.root.set_precision(t);
            }
            f.perform()?;
            Ok(changed(ctx, &f.shape(), &reshape))
        }
        Operation::DropSmallSolids => {
            let mut f = ShapeFixFixSmallSolid::new();
            f.messages = Some(ctx.said.clone());
            if let Some(m) = ctx.integer("FixMode") {
                f.set_fix_mode(m);
            }
            if let Some(t) = ctx.real("VolumeThreshold") {
                f.set_volume_threshold(t);
            }
            if let Some(t) = ctx.real("WidthFactorThreshold") {
                f.set_width_factor_threshold(t);
            }
            let reshape = HReShape::new();
            let merges = ctx.boolean("MergeSolids").unwrap_or(false);
            let new = if merges { f.merge(&whole, &reshape)? } else { f.remove(&whole, &reshape)? };
            Ok(changed(ctx, &new, &reshape))
        }
        Operation::FixShape => fix_shape(ctx),
        Operation::SplitCommonVertex => {
            let reshape = HReShape::new();
            let mut f = ShapeFixSplitCommonVertex::new();
            f.root.messages = Some(ctx.said.clone());
            f.root.set_context(Some(reshape.clone()));
            f.init(&whole);
            f.perform()?;
            Ok(changed(ctx, &f.shape(), &reshape))
        }
    }
}

fn restriction(ctx: &ShapeContext) -> Restriction {
    let d = RestrictionParameters::default();
    let on = |name, default| ctx.boolean(name).unwrap_or(default);
    Restriction {
        approx_surface: on("SurfaceMode", true),
        approx_curve3d: on("Curve3dMode", true),
        approx_curve2d: on("Curve2dMode", true),
        tol3d: ctx.real("Tolerance3d").unwrap_or(0.01),
        tol2d: ctx.real("Tolerance2d").unwrap_or(1e-6),
        continuity3d: ctx.continuity("Continuity3d").unwrap_or(Continuity::C1),
        continuity2d: ctx.continuity("Continuity2d").unwrap_or(Continuity::C2),
        max_degree: ctx.integer("RequiredDegree").unwrap_or(9),
        max_segments: ctx.integer("RequiredNbSegments").unwrap_or(10000),
        priority_degree: on("PreferDegree", true),
        convert_rational: on("RationalToPolynomial", false),
        parameters: RestrictionParameters {
            max_degree: ctx.integer("MaxDegree").unwrap_or(d.max_degree),
            max_segments: ctx.integer("MaxNbSegments").unwrap_or(d.max_segments),
            offset_surface: on("OffsetSurfaceMode", d.offset_surface),
            offset_curve3d: on("OffsetCurve3dMode", d.offset_curve3d),
            offset_curve2d: on("OffsetCurve2dMode", d.offset_curve2d),
            extrusion: on("LinearExtrusionMode", d.extrusion),
            revolution: on("RevolutionMode", d.revolution),
            segment_surface: on("SegmentSurfaceMode", d.segment_surface),
            curve3d: on("ConvCurve3dMode", d.curve3d),
            curve2d: on("ConvCurve2dMode", d.curve2d),
            bezier_surface: on("BezierMode", d.bezier_surface),
            plane: on("PlaneMode", d.plane),
            cone: on("ConicalSurfMode", d.cone),
            cylinder: on("CylindricalSurfMode", d.cylinder),
            torus: on("ToroidalSurfMode", d.torus),
            sphere: on("SphericalSurfMode", d.sphere),
        },
    }
}

fn to_bezier(ctx: &ShapeContext, s: &Shape) -> ShapeDivide {
    let on = |name, default| ctx.boolean(name).unwrap_or(default);
    let (mode_3d, mode_surface) = (on("Curve3dMode", false), on("SurfaceMode", false));
    let modes = BezierModes {
        mode_2d: on("Curve2dMode", false),
        mode_3d,
        mode_surface,
        line_3d: on("Line3dMode", true),
        circle_3d: on("Circle3dMode", true),
        conic_3d: on("Conic3dMode", true),
        plane: on("PlaneMode", true),
        revolution: on("RevolutionMode", true),
        extrusion: on("ExtrusionMode", true),
        bspline: on("BSplineMode", true),
    };
    let mut tool = ShapeDivide::to_bezier(s, modes);
    tool.segment_mode = on("SegmentSurfaceMode", true);
    if let Some(t) = ctx.real("MinCurveLength") {
        tool.min_tol = t;
    }
    if let Some(m) = ctx.boolean("EdgeMode") {
        tool.edge_mode = i32::from(m);
    }
    tool
}

fn fix_shape(ctx: &mut ShapeContext) -> Result<bool> {
    let mut sfs = ShapeFixShape::new();
    sfs.set_messages(Some(ctx.said.clone()));
    let mode = |name| ctx.integer(name).unwrap_or(-1);
    let on = |name, default| ctx.boolean(name).unwrap_or(default);
    sfs.set_precision(ctx.real("Tolerance3d").unwrap_or(CONFUSION));
    sfs.set_min_tolerance(ctx.real("MinTolerance3d").unwrap_or(CONFUSION));
    sfs.set_max_tolerance(ctx.real("MaxTolerance3d").unwrap_or(CONFUSION));
    sfs.modes.fix_free_shell = mode("FixFreeShellMode");
    sfs.modes.fix_free_face = mode("FixFreeFaceMode");
    sfs.modes.fix_free_wire = mode("FixFreeWireMode");
    sfs.modes.fix_same_parameter = mode("FixSameParameterMode");
    sfs.modes.fix_solid = mode("FixSolidMode");
    sfs.modes.fix_vertex_position = ctx.integer("FixVertexPositionMode").unwrap_or(0);
    sfs.modes.fix_vertex_tol = mode("FixVertexToleranceMode");
    let solid = sfs.fix_solid_tool();
    solid.fix_shell_mode = mode("FixShellMode");
    solid.fix_shell_orientation_mode = mode("FixShellOrientationMode");
    solid.create_open_solid_mode = on("CreateOpenSolidMode", true);
    let shell = sfs.fix_shell_tool();
    shell.fix_face_mode = mode("FixFaceMode");
    shell.set_non_manifold_flag(ctx.non_manifold);
    shell.fix_orientation_mode = mode("FixFaceOrientationMode");
    let f = &mut sfs.fix_face_tool().modes;
    f.fix_wire = mode("FixWireMode");
    f.fix_orientation = mode("FixOrientationMode");
    f.fix_add_natural_bound = mode("FixAddNaturalBoundMode");
    f.fix_missing_seam = mode("FixMissingSeamMode");
    f.fix_small_area_wire = mode("FixSmallAreaWireMode");
    f.remove_small_area_face = mode("RemoveSmallAreaFaceMode");
    f.fix_intersecting_wires = mode("FixIntersectingWiresMode");
    f.fix_loop_wires = mode("FixLoopWiresMode");
    f.fix_split_face = mode("FixSplitFaceMode");
    let sfw = sfs.fix_wire_tool();
    sfw.by_sectors = ctx.by_sectors.clone();
    let w = &mut sfw.modes;
    w.modify_topology = on("ModifyTopologyMode", false);
    w.modify_geometry = on("ModifyGeometryMode", true);
    w.closed_wire = on("ClosedWireMode", true);
    w.preference_pcurve = on("PreferencePCurveMode", true);
    w.fix_reorder = mode("FixReorderMode");
    w.fix_small = mode("FixSmallMode");
    w.fix_connected = mode("FixConnectedMode");
    w.fix_edge_curves = mode("FixEdgeCurvesMode");
    w.fix_degenerated = mode("FixDegeneratedMode");
    w.fix_lacking = mode("FixLackingMode");
    w.fix_self_intersection = mode("FixSelfIntersectionMode");
    w.modify_remove_loop = mode("RemoveLoopMode");
    w.fix_reversed_2d = mode("FixReversed2dMode");
    w.fix_remove_pcurve = mode("FixRemovePCurveMode");
    w.fix_remove_curve3d = mode("FixRemoveCurve3dMode");
    w.fix_add_pcurve = mode("FixAddPCurveMode");
    w.fix_add_curve3d = mode("FixAddCurve3dMode");
    w.fix_shifted = mode("FixShiftedMode");
    w.fix_seam = mode("FixSeamMode");
    w.fix_same_parameter = mode("FixEdgeSameParameterMode");
    w.fix_notched_edges = mode("FixNotchedEdgesMode");
    w.fix_tails = ctx.integer("FixTailMode").unwrap_or(0);
    w.fix_self_intersecting_edge = mode("FixSelfIntersectingEdgeMode");
    w.fix_intersecting_edges = mode("FixIntersectingEdgesMode");
    w.fix_non_adjacent_intersecting_edges = mode("FixNonAdjacentIntersectingEdgesMode");
    let tails = w.fix_tails;
    sfw.set_max_tail_angle(ctx.real("MaxTailAngle").unwrap_or(0.) * (PI / 180.));
    sfw.set_max_tail_width(ctx.real("MaxTailWidth").unwrap_or(-1.));
    // With tails to fix the shape is fixed without them first.
    for tails in if tails == 1 { vec![0, 1] } else { vec![tails] } {
        sfs.fix_wire_tool().modes.fix_tails = tails;
        sfs.init(ctx.result());
        sfs.perform()?;
        let new = sfs.shape();
        if !new.is_equal(ctx.result()) || !ctx.said.is_empty() {
            ctx.record(&sfs.context().unwrap_or_default());
            ctx.set_result(&new);
        }
    }
    Ok(true)
}
