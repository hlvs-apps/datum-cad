// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepFill_Draft`: a skin that leaves a wire at a fixed angle to a direction, up to a length, a surface or a shape.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_bnd::geom_bnd_lib::add_curve_range;
use occt_bnd::geom_bnd_surface::{add_surface, add_surface_range};
use occt_bnd::{brep_bnd_lib, BndBox};
use occt_bop::{Builder as BopBuilder, History, Operation, Section};
use occt_bopds::bopalgo::pave_filler::{GlueEnum, PaveFiller};
use occt_brepadaptor::wire_explorer::WireExplorer;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder::make_face::MakeFace;
use occt_brepbuilder2::brep_lib::regularity::cslib_normal;
use occt_brepbuilder2::make_wire::MakeWire;
use occt_brepextrema::DistShapeShape;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Curve, GeomAdaptorCurve, GeomAdaptorSurface, GeomSurface, HCurve, HSurface, Line, Plane, RectangularTrimmedSurface, Shape as GeomShape, Surface, TrimmedCurve};
use occt_geomfill::location::LocationDraft;
use occt_gp::precision::{confusion, infinite};
use occt_gp::{Ax1, Ax3, Dir, Pln, Pnt, Trsf, Vec3, XYZ};
use occt_sewing::Sewing;
use occt_topo::brep::tool;
use occt_topo::top_abs::{Orientation, ShapeEnum, State};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::top_loc::Location;
use occt_topo::top_tools::{IndexedDataMapOfShapeListOfShape, MapOfShape};
use occt_topo::topods::{self, Builder, Edge, Shape, Shell, Wire};

use crate::enums::{ApproxStyle, TransitionStyle};
use crate::helpers::{children, not_null, orient_closed_solid_shell};
use crate::location_law::LocationLaw;
use crate::section_law::ShapeLaw;
use crate::sweep::{ShapeGrid, Sweep, TapeMap};
use crate::{Error, Result};

const FAILED: Error = Error::Construction("BRepFill_Draft");

fn sub_shapes(s: &Shape, kind: ShapeEnum) -> Vec<Shape> {
    let mut it = Explorer::new(s, kind, ShapeEnum::Shape);
    let mut v = Vec::new();
    while it.more() {
        v.push(it.current().clone());
        it.next();
    }
    v
}

fn bounds(b: &BndBox) -> Result<(f64, f64, f64, f64, f64, f64)> {
    b.get().map_err(|_| Error::Failure("Bnd_Box::Get: void box"))
}

/// `ComputeTrsf`: the coordinates with the origin in the middle of the wire and `d` upwards, and the box of the wire there.
fn compute_trsf(w: &Wire, d: &Dir) -> Result<(BndBox, Trsf)> {
    let mut bary = XYZ::new(0.0, 0.0, 0.0);
    let mut nb = 0;
    let mut exp = WireExplorer::new(w)?;
    while exp.more() {
        bary += tool::pnt(exp.current_vertex()).xyz();
        nb += 1;
        exp.next()?;
    }
    bary.divide(f64::from(nb));
    let mut tf = Trsf::default();
    tf.set_transformation_to(&Ax3::from_pnt_dir(Pnt::from_xyz(bary), *d));
    let mut b = BndBox::new();
    let mut exp = WireExplorer::new(&w.located(Location::new(&tf)))?;
    while exp.more() {
        let c = BRepAdaptorCurve::new(exp.current())?;
        let curve = c.geom_curve().curve().ok_or(Error::NullObject("BRepAdaptor_Curve: an edge without a 3D curve"))?;
        let moved: HCurve = Arc::new(curve.transformed(c.trsf())?);
        add_curve_range(&GeomAdaptorCurve::new(&moved)?, c.first_parameter(), c.last_parameter(), 0.1, &mut b)?;
        exp.next()?;
    }
    Ok((b, tf))
}

/// `Longueur`: how far the skin has to reach to pass `sbox`, and the middle of its far side. `d` is turned when the wire
/// lies above it.
fn reach(wbox: &BndBox, sbox: &BndBox, d: &mut Dir) -> Result<(f64, Pnt)> {
    let (_, _, wzmin, _, _, wzmax) = bounds(wbox)?;
    let (xmin, ymin, zmin, xmax, ymax, zmax) = bounds(sbox)?;
    let mut p = Pnt::new((xmin + xmax) / 2.0, (ymin + ymax) / 2.0, zmax);
    if zmax < wzmin {
        *d = d.reversed();
        p.set_z(zmin);
        return Ok((wzmax - zmin, p));
    }
    Ok((zmax - wzmin, p))
}

/// `GoodOrientation`: whether the wire turns to the left around `d`.
fn good_orientation(b: &BndBox, law: &mut LocationLaw, d: &Dir) -> Result<bool> {
    let (xmin, ymin, zmin, xmax, ymax, zmax) = bounds(b)?;
    let diagonal = Vec3::from_points(&Pnt::new(xmin, ymin, zmin), &Pnt::new(xmax, ymax, zmax));
    let (_, l) = law.curvilinear_bounds(law.nb_law())?;
    let nb = (4.0 + 10.0 * (diagonal.magnitude() / l)) as i32;
    let step = l / f64::from(nb);
    let mut points = Vec::with_capacity(nb as usize + 1);
    let mut bary = XYZ::new(0.0, 0.0, 0.0);
    for ii in 0..=nb {
        let (ind, t) = law.parameter(f64::from(ii) * step)?;
        let p = law.law(ind)?.get_curve().ok_or(Error::Failure("GeomFill_LocationLaw::GetCurve"))?.value(t)?;
        bary += p.xyz();
        points.push(p);
    }
    bary.divide(points.len() as f64);
    let centre = Pnt::from_xyz(bary);
    let normal = Vec3::from_dir(d);
    let mut angle = 0.0;
    let mut before = Vec3::from_points(&centre, &points[0]);
    for p in &points[1..] {
        let r = Vec3::from_points(&centre, p);
        angle += before.angle_with_ref(&r, &normal)?;
        before = r;
    }
    Ok(angle >= 0.0)
}

/// `BRepFill_Draft`.
pub struct Draft {
    dir: Dir,
    angle: f64,
    angmin: f64,
    angmax: f64,
    tol: f64,
    loc: Option<LocationLaw>,
    faces: ShapeGrid,
    sections: ShapeGrid,
    top: Shape,
    shape: Shape,
    shell: Shell,
    wire: Wire,
    cont: GeomShape,
    style: TransitionStyle,
    is_internal: bool,
    done: bool,
}

impl Draft {
    /// The skin of a wire, of the outline of a face, or of the free border of a shell.
    pub fn new(s: &Shape, dir: &Dir, angle: f64) -> Result<Self> {
        let wire = match not_null(s)?.shape_type() {
            ShapeEnum::Wire => topods::wire(s)?,
            ShapeEnum::Face => topods::wire(children(s).first().ok_or(FAILED)?)?,
            ShapeEnum::Shell => {
                let mut map = IndexedDataMapOfShapeListOfShape::new();
                top_exp::map_shapes_and_ancestors(s, ShapeEnum::Edge, ShapeEnum::Face, &mut map);
                let mut free = Vec::new();
                for (e, faces) in map.iter() {
                    let e = topods::edge(e)?;
                    if !tool::degenerated(&e) && faces.len() == 1 {
                        free.push(e);
                    }
                }
                if free.is_empty() {
                    return Err(FAILED);
                }
                let mut mw = MakeWire::new();
                mw.add_list(&free)?;
                mw.wire().map_err(|_| FAILED)?.clone()
            }
            _ => return Err(FAILED),
        };
        if !wire.closed() {
            let (f, l) = top_exp::wire_vertices(&wire);
            if f.is_same(&l) {
                wire.set_closed(true);
            }
        }
        Ok(Self {
            dir: *dir,
            angle: angle.abs(),
            angmin: 0.01,
            angmax: 3.0,
            tol: 1.0e-4,
            loc: None,
            faces: ShapeGrid::new(0, 0),
            sections: ShapeGrid::new(0, 0),
            top: s.clone(),
            shape: Shape::default(),
            shell: Shell::default(),
            wire,
            cont: GeomShape::C1,
            style: TransitionStyle::Right,
            is_internal: false,
            done: false,
        })
    }

    /// `SetOptions`: how corners are made, and between which angles there are corners.
    pub fn set_options(&mut self, style: TransitionStyle, angle_min: f64, angle_max: f64) {
        self.style = style;
        self.angmin = angle_min;
        self.angmax = angle_max;
    }

    pub fn set_draft(&mut self, is_internal: bool) {
        self.is_internal = is_internal;
    }

    /// `Perform(LengthMax)`.
    pub fn perform_length(&mut self, length_max: f64) -> Result<()> {
        let (wbox, _) = compute_trsf(&self.wire, &self.dir)?;
        let section = self.init(length_max, &wbox)?;
        self.build_shell(section, None, false)?;
        self.sewing()?;
        Ok(())
    }

    /// `Perform(Surface, KeepInsideSurface)`.
    pub fn perform_surface(&mut self, surface: &HSurface, keep_inside_surface: bool) -> Result<()> {
        let (wbox, trsf) = compute_trsf(&self.wire, &self.dir)?;
        let mut sbox = BndBox::new();
        add_surface(&GeomAdaptorSurface::new(&Arc::new(surface.transformed(&trsf)?))?, 0.1, &mut sbox)?;
        let (l, _) = reach(&wbox, &sbox, &mut self.dir)?;
        let section = self.init(l / self.angle.cos().abs(), &wbox)?;
        self.build_shell(section, Some(surface), !keep_inside_surface)?;
        self.sewing()?;
        Ok(())
    }

    /// `Perform(StopShape, KeepOutSide)`.
    pub fn perform_shape(&mut self, stop_shape: &Shape, keep_outside: bool) -> Result<()> {
        let (wbox, trsf) = compute_trsf(&self.wire, &self.dir)?;
        let mut sbox = BndBox::new();
        for f in sub_shapes(stop_shape, ShapeEnum::Face) {
            let f = topods::face(&f)?;
            let (umin, umax, vmin, vmax) = brep_bnd_lib::uv_bounds(&f)?;
            let s = tool::surface_transformed(&f)?.ok_or(FAILED)?.transformed(&trsf)?;
            let mut b = BndBox::new();
            add_surface_range(&GeomAdaptorSurface::new(&Arc::new(s))?, umin, umax, vmin, vmax, 0.1, &mut b)?;
            sbox.add(&b);
        }
        let (l, mut pt) = reach(&wbox, &sbox, &mut self.dir)?;
        let l = l / self.angle.cos().abs();
        pt.transform(&trsf.inverted()?);
        let plane: HSurface = Arc::new(Surface::Plane(Plane::from_pln(&Pln::from_pnt_dir(pt, self.dir))));
        let stop: HSurface = Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::new(plane, -l, l, -l, l, true, true)?));
        let section = self.init(l * 1.01, &wbox)?;
        self.build_shell(section, Some(&stop), false)?;
        self.fuse(stop_shape, keep_outside)?;
        self.sewing()?;
        Ok(())
    }

    /// `Init`: the law of the frames along the wire, and the straight line that sweeps the skin.
    fn init(&mut self, length: f64, wbox: &BndBox) -> Result<ShapeLaw> {
        let mut law = LocationDraft::new(&self.dir, self.angle)?;
        let mut loc = LocationLaw::draft_law(&self.wire, &law)?;
        let good = good_orientation(wbox, &mut loc, &self.dir)?;
        if self.is_internal ^ !good {
            self.angle = -self.angle;
            law.set_angle(self.angle)?;
            loc = LocationLaw::draft_law(&self.wire, &law)?;
        }
        loc.clean_law(self.angmin)?;

        // The line runs along the binormal, to the side of the direction.
        let first = loc.law_mut(1)?;
        let (f, l) = first.get_domain();
        let (m, _) = first.d0((f + l) / 2.0)?.ok_or(Error::Failure("GeomFill_LocationDraft::D0"))?;
        let mut d = Dir::DY;
        if self.dir.angle(&Dir::from_xyz(m.column(2)?)?) > PI / 2.0 {
            d = d.reversed();
        }
        let line: HCurve = Arc::new(Curve::Line(Line::new(Ax1::new(Pnt::new(0.0, 0.0, 0.0), d))));
        let trimmed: HCurve = Arc::new(Curve::Trimmed(TrimmedCurve::new(line, 0.0, length, true, true)?));
        let edge = MakeEdge::curve(&trimmed)?.edge()?.clone();
        let mut mw = MakeWire::new();
        mw.add_edge(&edge)?;
        self.loc = Some(loc);
        ShapeLaw::from_wire(mw.wire()?, true)
    }

    /// `BuildShell`: the skin, cut at the surface.
    fn build_shell(&mut self, mut section: ShapeLaw, surf: Option<&HSurface>, keep_outside: bool) -> Result<()> {
        let loc = self.loc.as_mut().ok_or(FAILED)?;
        let mut sweep = Sweep::new(&mut section, loc, true);
        sweep.set_tolerance(self.tol, 1.0, 1.0e-5, 1.0e-2);
        sweep.set_angular_control(self.angmin, self.angmax);
        sweep.build(&mut MapOfShape::new(), &mut TapeMap::new(), &mut TapeMap::new(), self.style, self.cont, ApproxStyle::Location, 11, 30)?;
        let r = sweep.into_result();
        self.done = r.is_done;
        if !self.done {
            return Ok(());
        }
        self.shape = r.shape;
        self.shell = topods::shell(&self.shape)?;
        self.faces = r.faces;
        self.sections = r.sections;

        let f = topods::face(sub_shapes(&self.shape, ShapeEnum::Face).first().ok_or(FAILED)?)?;
        let sf = BRepAdaptorSurface::new(&f, true)?;
        let d = sf.d1(sf.first_u_parameter(), sf.first_v_parameter())?;
        let mut v = d.d1u.crossed(&d.d1v);
        if f.orientation() == Orientation::Reversed {
            v = v.reversed();
        }
        let mut out = true;
        if v.magnitude() > 1.0e-10 {
            out = self.dir.angle(&Dir::from_vec(v)?) > PI / 2.0;
        }
        if out == self.is_internal {
            self.shell = self.shell.reversed();
            self.shape = self.shape.reversed();
        }
        if let Some(s) = surf {
            let end = MakeFace::surface(s, confusion())?.face_result()?.clone();
            self.fuse(end.as_shape(), keep_outside)?;
        }
        Ok(())
    }

    /// `Fuse`: what is left of the skin on this side of the stop shape. False: nothing was cut.
    fn fuse(&mut self, stop_shape: &Shape, keep_outside: bool) -> Result<bool> {
        let bb = Builder;
        let as_solid = |s: &Shape| -> Result<Shape> {
            let solid = bb.make_solid();
            bb.add(solid.as_shape(), s)?;
            Ok(solid.into_shape())
        };
        let is_solid = self.shape.shape_type() == ShapeEnum::Solid;
        let sol1 = if is_solid { self.shape.clone() } else { as_solid(&self.shape)? };
        let sol2 = match stop_shape.shape_type() {
            ShapeEnum::Compound => {
                let first = children(stop_shape).first().cloned().ok_or(Error::NoSuchObject("TopoDS_Iterator::Value"))?;
                return self.fuse(&first, keep_outside);
            }
            ShapeEnum::Solid => stop_shape.clone(),
            ShapeEnum::Shell => as_solid(stop_shape)?,
            ShapeEnum::Face => {
                let shell = bb.make_shell();
                bb.add(shell.as_shape(), stop_shape)?;
                shell.set_closed(tool::is_closed(shell.as_shape()));
                as_solid(shell.as_shape())?
            }
            _ => return Ok(false),
        };

        let args = vec![sol1.clone(), sol2.clone()];
        let intersect = || {
            let mut pf = PaveFiller::new();
            pf.set_arguments(args.clone());
            pf.perform();
            (!pf.has_errors()).then_some(pf)
        };
        let Some(pf) = intersect() else { return Ok(false) };
        let mut builder = BopBuilder::new();
        builder.set_arguments(args.clone());
        builder.perform_with_filler(pf);

        // (OCCT makes the section from the same intersection.)
        let Some(pf) = intersect() else { return Ok(false) };
        let mut section = Section::new();
        section.set_arguments(args.clone());
        section.perform_with_filler(pf);
        let edges = sub_shapes(section.shape(), ShapeEnum::Edge);
        if edges.is_empty() {
            return Ok(false);
        }
        let mut state1 = State::Out;
        if stop_shape.shape_type() != ShapeEnum::Solid && self.goes_through(&edges)? {
            state1 = State::In;
        }
        let state2 = if keep_outside { State::Out } else { State::In };

        if builder.has_errors() {
            return Ok(false);
        }
        let mut result = None;
        let mut history = History::new();
        if state1 == State::Out {
            // The parts of the skin that are not needed go first.
            builder.build_bop_op(&args[..1], &args[1..], Operation::Cut, None);
            let mut cut = None;
            if !builder.has_errors() {
                let parts = sub_shapes(builder.shape(), ShapeEnum::Solid);
                cut = parts.first().cloned();
                if parts.len() > 1 {
                    let mut dmin = infinite();
                    for s in &parts {
                        if let Some(d) = self.distance(s)? {
                            if d < dmin {
                                dmin = d;
                                cut = Some(s.clone());
                            }
                        }
                    }
                }
            }
            if let Some(cut) = cut {
                merge_from(&mut history, &sol1, &builder);
                let mut gluer = BopBuilder::new();
                gluer.set_arguments(vec![cut.clone(), sol2.clone()]);
                gluer.set_glue(GlueEnum::Shift);
                gluer.perform();
                gluer.build_bop(&[cut], state1, &args[1..], state2, None);
                if !gluer.has_errors() {
                    if let Some(h) = gluer.history() {
                        history.merge(h);
                    }
                    if !sub_shapes(gluer.shape(), ShapeEnum::Solid).is_empty() {
                        result = Some(gluer.shape().clone());
                    }
                }
            }
        }
        let result = match result {
            Some(r) => r,
            None => {
                history.clear();
                builder.build_bop(&args[..1], state1, &args[1..], state2, None);
                if builder.has_errors() {
                    return Ok(false);
                }
                if let Some(h) = builder.history() {
                    history.merge(h);
                }
                builder.shape().clone()
            }
        };
        if is_solid {
            self.shape = result;
        } else if let Some(s) = sub_shapes(&result, ShapeEnum::Shell).first() {
            self.shape = s.clone();
        }
        for grid in [&mut self.faces, &mut self.sections] {
            for ii in 1..=grid.nb_cols() {
                if let Some(s) = history.modified(grid.get(1, ii)).first() {
                    grid.set(1, ii, s.clone());
                }
            }
        }
        Ok(true)
    }

    fn distance(&self, s: &Shape) -> Result<Option<f64>> {
        let d = DistShapeShape::new(self.wire.as_shape(), s, ExtFlag::MinMax, ExtAlgo::Grad, 1)?;
        Ok(if d.is_done() { Some(d.value()?) } else { None })
    }

    /// Whether the stop shape looks along the direction where it cuts the skin next to the wire.
    fn goes_through(&self, section: &[Shape]) -> Result<bool> {
        let mut nearest = None;
        let mut dmin = infinite();
        for e in section {
            if let Some(d) = self.distance(e)? {
                if d < dmin {
                    dmin = d;
                    nearest = Some(topods::edge(e)?);
                    if dmin < confusion() {
                        break;
                    }
                }
            }
        }
        let Some(e): Option<Edge> = nearest else { return Ok(false) };
        let no_curve = || Error::NullObject("BRep_Tool::CurveOnSurface: section edge without a second curve");
        let (pcurve, surface, _, f, l) = tool::curve_on_surface_index(&e, 2).ok_or_else(no_curve)?;
        let (pcurve, surface) = (pcurve.ok_or_else(no_curve)?, surface.ok_or_else(no_curve)?);
        // (At a singular point OCCT asks the second derivatives before it goes on.)
        for t in [(f + l) / 2.0, (3.0 * f + l) / 4.0, (f + 3.0 * l) / 4.0] {
            let uv = pcurve.d0(t)?;
            let d = surface.d1(uv.x(), uv.y())?;
            if let Some(n) = cslib_normal(&d.d1u, &d.d1v, 1.0e-12)? {
                return Ok(self.dir.angle(&n) < PI / 2.0);
            }
        }
        Ok(false)
    }

    /// `Sewing`: the skin and the shape it stands on, as one.
    fn sewing(&mut self) -> Result<bool> {
        if self.top.shape_type() == ShapeEnum::Wire || !self.done {
            return Ok(false);
        }
        let mut sew = Sewing::new(5.0 * self.tol, true, true, false, false);
        sew.add(&self.shape)?;
        sew.add(&self.top)?;
        sew.perform()?;
        if sew.nb_contigous_edges() <= 0 {
            return Ok(false);
        }
        let mut res = sew.sewed_shape().clone();
        if res.shape_type() == ShapeEnum::Compound {
            let parts = children(&res);
            let [one] = &parts[..] else { return Ok(false) };
            res = one.clone();
        } else if !matches!(res.shape_type(), ShapeEnum::Shell | ShapeEnum::Solid) {
            return Ok(false);
        }
        self.shape = res;
        for grid in [&mut self.faces, &mut self.sections] {
            for ii in 1..=grid.nb_cols() {
                if sew.is_modified(grid.get(1, ii)) {
                    let s = sew.modified(grid.get(1, ii));
                    grid.set(1, ii, s);
                }
            }
        }
        if self.shape.closed() {
            self.shape = orient_closed_solid_shell(&self.shape)?;
        }
        Ok(true)
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// The skin, or the skin with the shape it stands on.
    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    /// `Shell`: the skin alone, before it was cut.
    pub fn shell(&self) -> &Shell {
        &self.shell
    }

    /// `Generated`: the face that stands on an edge of the wire.
    pub fn generated(&self, s: &Shape) -> Result<Option<Shape>> {
        let Some(loc) = &self.loc else { return Ok(None) };
        for ii in 1..=loc.nb_law() {
            if s.is_same(loc.edge(ii)?) {
                return Ok(Some(self.faces.get(1, ii).clone()));
            }
        }
        Ok(None)
    }
}

/// `BRepTools_History::Merge(args, algo)`: what became of the parts of `s`.
fn merge_from(history: &mut History, s: &Shape, algo: &BopBuilder) {
    let mut h = History::new();
    for kind in [ShapeEnum::Vertex, ShapeEnum::Edge, ShapeEnum::Face, ShapeEnum::Solid] {
        for x in sub_shapes(s, kind) {
            for g in algo.generated(&x) {
                h.add_generated(&x, g);
            }
            for m in algo.modified(&x) {
                h.add_modified(&x, m);
            }
            if algo.is_deleted(&x) {
                h.remove(&x);
            }
        }
    }
    history.merge(&h);
}
