// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_Solid: repairs the shells of a solid and turns them so that the solid is finite.

use occt_classify::brep_class3d::SolidClassifier;
use occt_classify::fclass2d::FClass2d;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{get_face_uv_bounds, FreeBounds};
use occt_topo::{IndexedDataMapOfShapeListOfShape, State};

use crate::root::ShapeFixRoot;
use crate::shell::ShapeFixShell;
use crate::{Error, Result};

const TURNED: &str = "FixAdvSolid.FixOrientation.MSG20";
const OPEN_SHELL: &str = "FixAdvSolid.FixShell.MSG10";

#[derive(Default)]
pub struct ShapeFixSolid {
    pub root: ShapeFixRoot,
    pub fix_shell_mode: i32,
    pub fix_shell_orientation_mode: i32,
    /// Solids of open shells are made too.
    pub create_open_solid_mode: bool,
    solid: Shape,
    shape: Shape,
    fix_shell: ShapeFixShell,
    status: i32,
}

fn solid_of(shell: &Shape) -> Result<Solid> {
    let s = Builder.make_solid();
    Builder.add(&s, shell)?;
    Ok(s)
}

/// The state of the point at infinity.
fn infinite_state(solid: &Solid) -> Result<State> {
    let mut c = SolidClassifier::new(solid)?;
    c.perform_infinite_point()?;
    Ok(c.state())
}

fn has_edges(s: &Shape) -> bool {
    first_of(s, ShapeEnum::Edge).is_some()
}

/// The solid of a shell that seems to be turned inside out, turned round; `None` if it is not. OCCT asks the classifier only
/// once. Where faces touch each other it may find the point at infinity inside of the shell and of the turned one; then the
/// volume says which is right.
fn turned_solid(shell: &Shape) -> Result<Option<Solid>> {
    let turned = solid_of(&shell.reversed())?;
    let is_right = match infinite_state(&turned) {
        Ok(State::In) => occt_gprop::volume_properties(&turned, false, false).map_or(true, |v| v.mass() >= 0.),
        _ => true,
    };
    Ok(is_right.then_some(turned))
}

/// Shells with the shells that lie in them, and the state at infinity of each: 1 inside, 2 outside, 0 not known.
#[derive(Default)]
struct Nesting {
    holes: IndexedDataMapOfShape<Vec<Shape>>,
    status: IndexedDataMapOfShape<i32>,
}

/// Where a shell is of which the first vertices lie on another one, as a bore that touches the walls of its box from inside:
/// the middles of its edges and points inside of its faces are looked at, too. OCCT takes it for outside.
fn state_of_touching(shell: &Shape, classifier: &mut SolidClassifier) -> Result<State> {
    let mut state_at = |p: &Pnt| -> Result<Option<State>> {
        classifier.perform(p, CONFUSION)?;
        Ok(Some(classifier.state()).filter(|s| matches!(s, State::In | State::Out)))
    };
    for e in Explorer::find(shell, ShapeEnum::Edge) {
        let (Some(c), first, last) = curve3d(&as_e(&e)) else { continue };
        if let Some(state) = state_at(&c.value(0.5 * (first + last))?)? {
            return Ok(state);
        }
    }
    const NB: i32 = 6;
    for f in Explorer::find(shell, ShapeEnum::Face) {
        let f = as_f(&f);
        let Some(s) = surface_of(&f) else { continue };
        let (u1, u2, v1, v2) = get_face_uv_bounds(&f)?;
        let inside = FClass2d::new(&f, P_CONFUSION)?;
        for (i, j) in (1..NB).flat_map(|i| (1..NB).map(move |j| (i, j))) {
            let at = |a: f64, b: f64, i: i32| a + (b - a) * f64::from(i) / f64::from(NB);
            let p = Pnt2d::new(at(u1, u2, i), at(v1, v2, j));
            if inside.perform(&p, true)? == State::In {
                if let Some(state) = state_at(&s.value(p.x(), p.y())?)? {
                    return Ok(state);
                }
            }
        }
    }
    Ok(State::Out)
}

/// One turn of CollectSolids: which other shells lie on the finite side of shell `i`.
fn holes_of_shell(i: usize, shells: &[Shape], n: &mut Nesting, map_holes: &mut MapOfShape) -> Result<()> {
    let shell1 = &shells[i];
    let mut classifier = SolidClassifier::new(solid_of(shell1)?.as_shape())?;
    let st = match n.status.seek(shell1) {
        Some(&st) => st,
        None => {
            classifier.perform_infinite_point()?;
            let st = match classifier.state() {
                State::In => 1,
                State::Out => 2,
                _ => 0,
            };
            bind(&mut n.status, shell1, st);
            st
        }
    };
    let inf = match st {
        0 => return Ok(()),
        1 => State::In,
        _ => State::Out,
    };
    for (j, shell2) in shells.iter().enumerate() {
        if i == j || !bt::is_closed(shell2) || map_holes.contains(shell2) {
            continue;
        }
        if n.holes.seek(shell2).is_some_and(|l| l.iter().any(|x| x.is_same(shell1))) {
            continue;
        }
        // Up to ten vertices, until one is clearly inside or outside.
        let mut state = State::Unknown;
        let mut numon = 0;
        let mut vertices = IndexedMapOfShape::new();
        for v in Explorer::find(shell2, ShapeEnum::Vertex) {
            if vertices.extent() >= 10 {
                break;
            }
            vertices.add(&v);
        }
        for v in vertices.iter() {
            if !(state == State::Unknown || (state == State::On && numon < 3)) {
                break;
            }
            classifier.perform(&point_of(&as_v(v))?, CONFUSION)?;
            state = classifier.state();
            if state == State::On {
                numon += 1;
            }
        }
        if numon == 3 && state == State::On {
            state = state_of_touching(shell2, &mut classifier)?;
        }
        if state != inf {
            if let Some(l) = n.holes.change_seek(shell1) {
                l.push(shell2.clone());
            }
            map_holes.add(shell2);
        }
    }
    Ok(())
}

/// CollectSolids: which shells are holes in which.
fn collect_solids(shells: &[Shape]) -> Nesting {
    let mut n = Nesting::default();
    let mut map_holes = MapOfShape::new();
    for s in shells {
        bind(&mut n.holes, s, Vec::new());
    }
    for (i, s) in shells.iter().enumerate() {
        if !bt::is_closed(s) || !has_edges(s) {
            continue;
        }
        // What the classifier cannot do leaves the shell without holes, as the C++ catches the exception.
        let _ = holes_of_shell(i, shells, &mut n, &mut map_holes);
    }
    // A shell in a hole is a solid again.
    for (s, holes) in n.holes.iter() {
        if map_holes.contains(s) {
            continue;
        }
        for h in holes {
            if map_holes.contains(h) {
                for x in n.holes.seek(h).into_iter().flatten() {
                    map_holes.remove(x);
                }
            }
        }
    }
    let mut sorted = IndexedDataMapOfShape::new();
    for s in shells {
        if let (false, Some(l)) = (map_holes.contains(s), n.holes.seek(s)) {
            sorted.add(s, l.clone());
        }
    }
    Nesting { holes: sorted, status: n.status }
}

/// CreateSolids: solids of the shells of a shape, with their holes.
fn create_solids(shape: &Shape) -> Result<(bool, IndexedMapOfShape)> {
    let b = Builder;
    let mut is_done = false;
    let shells: Vec<Shape> = Explorer::find(shape, ShapeEnum::Shell).collect();
    let nesting = collect_solids(&shells);
    let mut shell_solid: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
    for (shell, holes) in nesting.holes.iter() {
        if !bt::is_closed(shell) || !has_edges(shell) {
            shell_solid.add(shell, shell.clone());
            is_done = true;
            continue;
        }
        let mut solid = solid_of(shell)?;
        let inf = match nesting.status.seek(shell) {
            Some(1) => State::In,
            Some(0) => State::Unknown,
            Some(_) => State::Out,
            None => match infinite_state(&solid) {
                Ok(s) => s,
                Err(_) => {
                    shell_solid.add(shell, solid.as_shape().clone());
                    continue;
                }
            },
        };
        if inf == State::In {
            if let Some(turned) = turned_solid(shell)? {
                is_done = true;
                solid = turned;
            }
        }
        for h in holes {
            let inf = match nesting.status.seek(h) {
                Some(1) => State::In,
                Some(_) => State::Out,
                None => infinite_state(&solid_of(h)?)?,
            };
            if inf == State::Out {
                is_done = true;
                b.add(&solid, &h.reversed())?;
            } else {
                b.add(&solid, h)?;
            }
        }
        shell_solid.add(shell, solid.as_shape().clone());
    }

    // Solids that share a face make a CompSolid.
    let mut face_shells = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(shape, ShapeEnum::Face, ShapeEnum::Shell, &mut face_shells);
    for (_, lshells) in face_shells.iter() {
        if lshells.len() < 2 {
            continue;
        }
        let comp = b.make_compsolid();
        is_done = shape.shape_type() != ShapeEnum::CompSolid || is_done;
        let mut nb_sol = 0;
        for sh in lshells {
            if let Some(s) = shell_solid.seek(sh) {
                for x in Explorer::find(s, ShapeEnum::Solid) {
                    b.add(&comp, &x)?;
                    nb_sol += 1;
                }
            }
        }
        if nb_sol > 1 {
            for sh in lshells {
                if let Some(s) = shell_solid.change_seek(sh) {
                    *s = comp.as_shape().clone();
                }
            }
        }
    }
    let mut map_solids = IndexedMapOfShape::new();
    for s in shell_solid.values() {
        map_solids.add(s);
    }
    is_done = map_solids.extent() > 1 || is_done;
    Ok((is_done, map_solids))
}

impl ShapeFixSolid {
    pub fn new() -> Self {
        ShapeFixSolid {
            fix_shell_mode: -1,
            fix_shell_orientation_mode: -1,
            fix_shell: ShapeFixShell::new(),
            status: encode_status(Status::Ok),
            ..Default::default()
        }
    }
    pub fn from_solid(solid: &Solid) -> Self {
        let mut s = Self::new();
        s.init(solid);
        s
    }
    pub fn init(&mut self, solid: &Solid) {
        self.solid = solid.as_shape().clone();
        self.shape = solid.as_shape().clone();
    }
    pub fn set_context(&mut self, context: Option<HReShape>) {
        self.root.set_context(context);
    }
    pub fn context(&self) -> Option<HReShape> {
        self.root.context().cloned()
    }
    pub fn set_messages(&mut self, m: Option<HMessages>) {
        self.root.messages = m.clone();
        self.fix_shell.set_messages(m);
    }
    pub fn set_precision(&mut self, preci: f64) {
        self.root.set_precision(preci);
        self.fix_shell.set_precision(preci);
    }
    pub fn set_min_tolerance(&mut self, mintol: f64) {
        self.root.set_min_tolerance(mintol);
        self.fix_shell.set_min_tolerance(mintol);
    }
    pub fn set_max_tolerance(&mut self, maxtol: f64) {
        self.root.set_max_tolerance(maxtol);
        self.fix_shell.set_max_tolerance(maxtol);
    }
    pub fn fix_shell_tool(&mut self) -> &mut ShapeFixShell {
        &mut self.fix_shell
    }
    pub fn solid(&self) -> &Shape {
        &self.solid
    }
    pub fn shape(&self) -> &Shape {
        &self.shape
    }
    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    pub fn perform(&mut self) -> Result<bool> {
        let b = Builder;
        let mut status = false;
        let ctx = self.root.context().cloned().unwrap_or_else(HReShape::new);
        self.root.set_context(Some(ctx.clone()));
        self.fix_shell.set_context(Some(ctx.clone()));

        let s = ctx.apply(&self.shape);
        let mut nb_shells = 0;
        for sh in Explorer::find(&s, ShapeEnum::Shell) {
            if ShapeFixRoot::need_fix(self.fix_shell_mode, true) {
                self.fix_shell.init(&as_shell(&sh));
                if self.fix_shell.perform()? {
                    status = true;
                    self.status |= encode_status(Status::Done1);
                }
                nb_shells += self.fix_shell.nb_shells();
            } else {
                nb_shells += 1;
            }
        }
        if !ShapeFixRoot::need_fix(self.fix_shell_orientation_mode, true) {
            self.shape = ctx.apply(&self.shape);
            return Ok(status);
        }

        if nb_shells == 1 {
            let mut tmp = ctx.apply(&self.shape);
            let mut is_closed = false;
            if let Some(sh) = first_of(&tmp, ShapeEnum::Shell) {
                let sfb = FreeBounds::from_shape_shared(&sh, false, true, false)?;
                is_closed = !has_edges(sfb.get_closed_wires()) && !has_edges(sfb.get_open_wires());
                sh.set_closed(is_closed);
            }
            let first = first_child(&tmp).map(|x| x.oriented(tmp.orientation().compose(x.orientation())));
            if is_closed || self.create_open_solid_mode {
                if let Some(sh) = first.filter(|x| x.shape_type() == ShapeEnum::Shell) {
                    let sol = self.solid_from_shell(&as_shell(&sh))?;
                    if self.status(Status::Done2) {
                        self.root.warn(&self.shape, TURNED);
                        ctx.replace(&tmp, &sol);
                        tmp = sol.as_shape().clone();
                    }
                }
                self.solid = tmp;
            } else {
                // The shell is not closed: it stands for itself.
                status = true;
                self.status |= encode_status(Status::Done3);
                let sh = first_child(&tmp).ok_or(Error::NullObject("ShapeFix_Solid::Perform: no shell"))?;
                ctx.replace(&tmp, &sh);
                self.root.warn(&self.shape, OPEN_SHELL);
            }
        } else {
            let res = ctx.apply(&self.shape);
            let open_solids = res.shape_type() == ShapeEnum::Shell && self.create_open_solid_mode;
            let (done, solids) = create_solids(&res)?;
            if done {
                self.root.warn(&self.shape, TURNED);
            }
            if done && solids.extent() == 1 {
                let s = solids.find_key(1);
                self.solid = if open_solids { solid_of(s)?.as_shape().clone() } else { s.clone() };
                if !open_solids && self.solid.shape_type() == ShapeEnum::Shell {
                    self.root.warn(&self.shape, OPEN_SHELL);
                }
                ctx.replace(&res, &self.solid);
            } else if done && solids.extent() > 1 {
                self.root.warn(&self.shape, "FixAdvSolid.FixOrientation.MSG30");
                let comp = b.make_compound();
                for s in solids.iter() {
                    if open_solids {
                        s.set_closed(false);
                        b.add(&comp, solid_of(s)?.as_shape())?;
                    } else {
                        if res.shape_type() == ShapeEnum::Shell {
                            self.root.warn(&self.shape, OPEN_SHELL);
                        }
                        b.add(&comp, s)?;
                    }
                }
                ctx.replace(&res, &comp);
            }
        }
        self.shape = ctx.apply(&self.shape);
        Ok(status)
    }

    /// SolidFromShell: the solid that a shell bounds, with the shell turned when the solid would be infinite.
    pub fn solid_from_shell(&mut self, shell: &Shell) -> Result<Solid> {
        if !shell.free() {
            shell.set_free(true);
        }
        let solid = solid_of(shell)?;
        if infinite_state(&solid).is_ok_and(|s| s == State::In) {
            if let Some(turned) = turned_solid(shell)? {
                self.status |= encode_status(Status::Done2);
                return Ok(turned);
            }
        }
        Ok(solid)
    }
}
