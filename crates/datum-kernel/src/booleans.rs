//! Booleans and compounds.

use occt_bndbase::uv_bounds::uv_bounds;
use occt_bop::{BooleanOperation, BopAlertKind, Operation};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_brepbuilder::MakeSolid;
use occt_brepbuilder2::brep_lib::orient_closed_solid;
use occt_classify::brep_class3d::{outer_shell, SolidClassifier};
use occt_classify::fclass2d::FClass2d;
use occt_geom::SurfaceType;
use occt_gp::precision::confusion;
use occt_gp::{Pnt2d, Vec3};
use occt_parallel::work;
use occt_prim::prism::MakePrism;
use occt_topo::brep::tool::pnt;
use occt_topo::top_exp::map_shapes;
use occt_topo::topods::Iterator as Children;
use occt_topo::{
    Builder, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Solid, State, Vertex,
};

use crate::batch::side_by_side;
use crate::brep::is_valid;
use crate::context::{private_copy, OcctCtx};
use crate::error::{called, fail, message, Answer, Result};
use crate::groups::{boolean_of_solids, may_overlap_itself, Made};
use crate::history::{faces_of, FaceHist};
use crate::integral::Integral;
use crate::pairs::{seen_shared, Doubt};
use crate::primitives::{finite, valid_positive_solid};
use crate::skins::remedy_for;
use crate::volumes::{area_of, has_open_surface, measured_volume_of, signed_volume, volume_of};

/// The operation with this number at the bridge, and its name.
fn operation(op: u8) -> Answer<(Operation, &'static str)> {
    Ok(match op {
        0 => (Operation::Cut, "cut"),
        1 => (Operation::Common, "intersect"),
        2 => (Operation::Fuse, "fuse"),
        _ => fail!("an unknown boolean"),
    })
}

/// One boolean of the first of `operands` with the others, at once. It reads its operands and does not
/// change them.
///
/// The C++ side holds each result against its operands (points, crossings of its own) and draws lines into
/// them where the kernel lost one. Here the kernel has to be right.
pub(crate) fn boolean(kind: Operation, operands: &[Shape]) -> Answer<Made> {
    match operands {
        [first, others @ ..] if !others.is_empty() => boolean_of_solids(kind, first, others),
        _ => fail!("a boolean needs at least two parts"),
    }
}

/// Two faces that are nowhere farther apart than this (mm) cannot be told from one. A track and the parts that are made to fit
/// it often are: their curves come from the same points, by other ways. Which of the two lies outside may change along them,
/// and where it does the lines in which they cross are not certain.
const AS_ONE: f64 = 1e-5;

/// What the kernel finds wrong itself: it looks at its own pieces, and for every line in which two faces cross.
fn what_is_wrong(op: &BooleanOperation) -> Option<String> {
    let errors = op.report().errors();
    errors.iter().find_map(|e| match e.kind {
        BopAlertKind::WrongPieces => {
            Some("the pieces of its faces do not fit together".to_string())
        }
        BopAlertKind::IntersectionOfPairOfShapesFailed => {
            let why = e.why.as_deref().unwrap_or("it does not say why");
            Some(format!("where two faces cross is not known ({why})"))
        }
        _ => None,
    })
}

/// The boolean of all `objects` with all `tools`, at once.
pub(crate) fn boolean_of_groups(
    kind: Operation,
    objects: Vec<Shape>,
    tools: Vec<Shape>,
) -> Answer<BooleanOperation> {
    let build = |objects, tools, as_one: Option<f64>| {
        let mut op = BooleanOperation::with_multi(objects, tools, kind);
        op.set_non_destructive(true);
        if let Some(near) = as_one {
            op.set_fuzzy_value(near);
        }
        op.build();
        op
    };
    let mut op = build(objects.clone(), tools.clone(), None);
    if what_is_wrong(&op).is_some() {
        let again = build(objects.clone(), tools.clone(), Some(AS_ONE));
        if again.is_done() {
            op = again;
        }
    }
    if let Some(what) = what_is_wrong(&op) {
        let operands: Vec<&Shape> = objects.iter().chain(&tools).collect();
        fail!(
            code "E0417",
            "the geometry kernel returned a wrong solid: {what}{}",
            remedy_for(&operands)
        );
    }
    if !op.is_done() {
        let errors = op.report().errors();
        let kinds: Vec<&str> = errors.iter().map(|e| e.kind.as_str()).collect();
        fail!("the boolean failed ({})", kinds.join(", "));
    }
    if op.shape().is_null() {
        fail!("produced a null shape");
    }
    Ok(op)
}

/// How far the volume of a result may lie outside of what its operands allow, as a part of their volumes
/// together.
const VOLUME_OFF: f64 = 1e-6;

/// The least and the most volume that the result of a boolean may have by those of its operands.
fn allowed(kind: Operation, volumes: &[f64]) -> (f64, f64) {
    let sum: f64 = volumes.iter().sum();
    let largest = volumes.iter().copied().fold(0.0, f64::max);
    let smallest = volumes.iter().copied().fold(f64::INFINITY, f64::min);
    match kind {
        Operation::Cut => (f64::max(0.0, 2.0 * volumes[0] - sum), volumes[0]),
        Operation::Fuse => (largest, sum),
        _ => (0.0, smallest),
    }
}

/// An error when a `result` of this volume is outside of the `range` that the operands, of the volume `sum` together,
/// allow. `unsure` is how far all the volumes may be off together. `remedy` ends the message.
fn require_within(
    (low, high): (f64, f64),
    sum: f64,
    unsure: f64,
    result: f64,
    remedy: impl FnOnce() -> &'static str,
) -> Answer<()> {
    let outside = f64::max(low - result, result - high);
    // (An error nobody knows is infinite, and allows everything.)
    if outside > VOLUME_OFF * sum + unsure {
        fail!(
            code "E0417",
            "the geometry kernel returned a wrong solid: its volume is {result:.3} mm^3, and the operands allow \
             only {low:.3} to {high:.3} mm^3{}",
            remedy()
        );
    }
    Ok(())
}

/// [`require_within`] for a boolean of shapes that are in no slot of the arena. An operand whose volume is none of
/// its material allows everything.
pub(crate) fn require_volume_of(kind: Operation, operands: &[Shape], result: &Shape) -> Answer<()> {
    let Ok(result) = measured_volume_of(result) else {
        return Ok(());
    };
    let mut volumes = Vec::with_capacity(operands.len());
    let mut unsure = result.error;
    for s in operands {
        work::tick();
        if has_open_surface(s) || may_overlap_itself(s)? {
            return Ok(());
        }
        match measured_volume_of(s) {
            Ok(volume) if volume.value > 0.0 => {
                volumes.push(volume.value);
                unsure += volume.error;
            }
            _ => return Ok(()),
        }
    }
    require_within(
        allowed(kind, &volumes),
        volumes.iter().sum(),
        unsure,
        result.value,
        || "",
    )
}

/// The result of a boolean on its way into the arena.
struct Boolean {
    shape: Shape,
    /// Where its faces come from.
    hist: FaceHist,
    /// `None`: a surface that is open, or a body whose volume cannot be measured.
    volume: Option<Integral>,
}

impl OcctCtx {
    /// The boolean of the shapes `parts`. It pushes nothing, so batches run it on several threads.
    fn boolean_of(&self, kind: Operation, parts: &[usize]) -> Answer<Boolean> {
        let shapes = parts.iter().map(|&h| Ok(self.at(h)?.clone()));
        let shapes = shapes.collect::<Answer<Vec<Shape>>>()?;
        let op = boolean(kind, &shapes)?;
        let shape = op.shape().clone();
        let open = has_open_surface(&shape);
        if open && !shapes.iter().any(has_open_surface) {
            let of_mesh = |s: &Shape| Explorer::new(s, ShapeEnum::Face, ShapeEnum::Solid).more();
            let remedy = if shapes.iter().any(of_mesh) {
                ". An operand is the surface of a mesh (an STL has no solid), which the kernel cuts and \
                 does not close: import that part as STEP"
            } else {
                ""
            };
            fail!(code "E0417", "the geometry kernel returned a wrong solid: an open surface{remedy}");
        }
        // (Whoever asks for a volume that cannot be measured gets the error.)
        let volume = if open {
            None
        } else {
            measured_volume_of(&shape).ok()
        };
        if let Some(volume) = volume {
            self.require_volume(kind, parts, &shapes, volume, op.of_operands())?;
        }
        let operands: Vec<(usize, Shape)> = parts.iter().copied().zip(shapes).collect();
        let hist = FaceHist::of_builder(&shape, &operands, |face| op.modified(face));
        Ok(Boolean {
            shape,
            hist,
            volume,
        })
    }

    /// An error when a `result` of this volume contradicts its operands: a cut has a - b to a, a fuse the
    /// largest operand to their sum, an intersect at most the smallest. An operand whose volume is none of its
    /// material allows everything.
    fn require_volume(
        &self,
        kind: Operation,
        parts: &[usize],
        shapes: &[Shape],
        result: Integral,
        made: Option<&BooleanOperation>,
    ) -> Answer<()> {
        let mut volumes = Vec::with_capacity(parts.len());
        let mut unsure = result.error;
        for (&h, s) in parts.iter().zip(shapes) {
            work::tick();
            if has_open_surface(s) || may_overlap_itself(s)? {
                return Ok(());
            }
            match self.measured_volume(h) {
                Ok(volume) if volume.value > 0.0 => {
                    volumes.push(volume.value);
                    unsure += volume.error;
                }
                _ => return Ok(()),
            }
        }
        let sum: f64 = volumes.iter().sum();
        let mut range = allowed(kind, &volumes);
        if let ([a, b], Some(made)) = (shapes, made) {
            // What it says that the two share, and what they do share.
            let said = match kind {
                Operation::Cut => volumes[0] - result.value,
                Operation::Fuse => sum - result.value,
                _ => result.value,
            };
            let (least, doubt) = seen_shared(&self.operands, a, b, said, made)?;
            match kind {
                Operation::Common => range.0 = 0.99 * least,
                _ => range.1 -= 0.99 * least,
            }
            // (A cut and a fuse of parts that only touch say so rightly: only a crossing that was found is against them.)
            let found = |doubt: &Doubt| matches!(doubt, Doubt::Crossing(_));
            if let Some(doubt) = doubt.filter(|d| matches!(kind, Operation::Common) || found(d)) {
                let what = match kind {
                    Operation::Common => "an empty one",
                    _ => "one as if the operands shared nothing",
                };
                fail!(
                    code "E0417",
                    "the geometry kernel returned a wrong solid: {what}, and the faces of the operands \
                     {doubt}{}",
                    remedy_for(&[a, b])
                );
            }
        }
        require_within(range, sum, unsure, result.value, || {
            remedy_for(&shapes.iter().collect::<Vec<_>>())
        })
    }

    fn push_made(&mut self, made: Boolean) -> Answer<usize> {
        let h = self.push(made.shape, made.hist)?;
        if let Some(volume) = made.volume {
            self.volume_of_slot(h)?.get_or_init(|| volume);
        }
        Ok(h)
    }

    fn push_boolean(&mut self, op: u8, parts: &[usize]) -> Result<usize> {
        let name = operation(op).map_or("boolean", |(_, name)| name);
        called(name, || {
            let made = self.boolean_of(operation(op)?.0, parts)?;
            self.push_made(made)
        })
    }

    pub fn cut(&mut self, a: usize, b: usize) -> Result<usize> {
        self.push_boolean(0, &[a, b])
    }

    pub fn intersect(&mut self, a: usize, b: usize) -> Result<usize> {
        self.push_boolean(1, &[a, b])
    }

    pub fn fuse(&mut self, a: usize, b: usize) -> Result<usize> {
        self.push_boolean(2, &[a, b])
    }

    /// The union of all `parts` in one operation, which intersects every pair of faces once. (Fused one after
    /// the other, the faces of the first would be intersected with each later one again.)
    pub fn fuse_many(&mut self, parts: &[usize]) -> Result<usize> {
        self.push_boolean(2, parts)
    }

    /// The first of `parts` with the others: `op` 0 cut, 1 intersect, 2 fuse. (The C++ side takes less trouble
    /// over the volume of the result than in the functions above.)
    pub fn construct(&mut self, op: u8, parts: &[usize]) -> Result<usize> {
        self.push_boolean(op, parts)
    }

    /// How dear work on these shapes is: the number of their faces. Nothing for a stale handle, which the work
    /// itself tells.
    pub(crate) fn cost(&self, handles: &[usize]) -> usize {
        let faces = |s: &Shape| Explorer::find(s, ShapeEnum::Face).count();
        let shapes = handles.iter().filter_map(|&h| self.at(h).ok());
        shapes.map(faces).sum()
    }

    /// The booleans `ops[k]` of `a[k]` and `b[k]`, on up to `threads` threads. The results are pushed in the
    /// order of the pairs once all are there. By pair, `ok` gets 1 and `handles` the next handle, or `ok` gets 0
    /// and `errors` the message.
    pub fn booleans(
        &mut self,
        ops: &[u8],
        a: &[usize],
        b: &[usize],
        threads: usize,
        ok: &mut Vec<u8>,
        handles: &mut Vec<usize>,
        errors: &mut Vec<String>,
    ) -> Result<()> {
        called("booleans", || {
            if a.len() != b.len() || a.len() != ops.len() {
                fail!("the pair lists differ in length");
            }
            let ops = ops.iter().map(|&op| operation(op));
            let ops = ops.collect::<Answer<Vec<_>>>()?;
            self.freeze_operands(&[a, b].concat());
            let this = &*self;
            let costs: Vec<usize> = a.iter().zip(b).map(|(&a, &b)| this.cost(&[a, b])).collect();
            let made = side_by_side(&costs, threads, |k| {
                let (kind, name) = ops[k];
                message(name, || this.boolean_of(kind, &[a[k], b[k]]))
            });
            for one in made {
                work::tick();
                let pushed = one.and_then(|made| message("booleans", || self.push_made(made)));
                ok.push(u8::from(pushed.is_ok()));
                match pushed {
                    Ok(h) => {
                        handles.push(h);
                        errors.push(String::new());
                    }
                    Err(why) => errors.push(why),
                }
            }
            Ok(())
        })
    }

    /// `cut` of every pair, and the volume and the area of what is left, on up to `threads` threads. Nothing is
    /// pushed. By pair, `codes` gets 1 when it was cut and 3 when not, and then [`VolumeArea::told`]; `errors`
    /// the message of the cut and then those.
    pub fn cut_measures(
        &mut self,
        a: &[usize],
        b: &[usize],
        threads: usize,
        codes: &mut Vec<f64>,
        errors: &mut Vec<String>,
    ) -> Result<()> {
        called("cut_measures", || {
            if a.len() != b.len() {
                fail!("the pair lists differ in length");
            }
            let this = &*self;
            let costs: Vec<usize> = a.iter().zip(b).map(|(&a, &b)| this.cost(&[a, b])).collect();
            let measured = side_by_side(&costs, threads, |k| {
                let rest = message("cut", || this.boolean_of(Operation::Cut, &[a[k], b[k]]))?;
                let volume = || {
                    rest.volume
                        .map_or_else(|| volume_of(&rest.shape), |v| Ok(v.value))
                };
                Ok::<_, String>(VolumeArea::of(volume, || Ok(&rest.shape)))
            });
            for one in measured {
                work::tick();
                let (code, why, rest) = match one {
                    Ok(rest) => (MEASURED, String::new(), Some(rest)),
                    Err(why) => (FAILED, why, None),
                };
                codes.push(code);
                errors.push(why);
                VolumeArea::told(rest, codes, errors);
            }
            Ok(())
        })
    }

    /// The volume and the area of every shape of `h`, on up to `threads` threads, as
    /// [`VolumeArea::told`] writes them.
    pub fn shape_measures(
        &mut self,
        h: &[usize],
        threads: usize,
        codes: &mut Vec<f64>,
        errors: &mut Vec<String>,
    ) -> Result<()> {
        called("shape_measures", || {
            let this = &*self;
            let costs: Vec<usize> = h.iter().map(|&h| this.cost(&[h])).collect();
            let measured = side_by_side(&costs, threads, |k| {
                VolumeArea::of(|| Ok(this.measured_volume(h[k])?.value), || this.at(h[k]))
            });
            for one in measured {
                work::tick();
                VolumeArea::told(Some(one), codes, errors);
            }
            Ok(())
        })
    }

    /// A compound of `parts`, which it shares.
    pub fn compound(&mut self, parts: &[usize]) -> Result<usize> {
        called("compound", || {
            if parts.is_empty() {
                fail!("needs at least one part");
            }
            let shapes = parts.iter().map(|&h| self.shape(h).cloned());
            let whole = compound_of(shapes.collect::<Answer<Vec<_>>>()?)?;
            self.push(whole, FaceHist::Shared(parts.to_vec()))
        })
    }

    /// The members of compound `h`, each pushed.
    pub fn compound_children(&mut self, h: usize) -> Result<Vec<usize>> {
        called("compound_children", || {
            let whole = self.shape(h)?;
            if whole.shape_type() != ShapeEnum::Compound {
                fail!("not a compound");
            }
            let members = Children::of(whole).collect();
            self.push_pieces(h, members)
        })
    }

    /// The solids of `h`, each pushed; `h` whole when it has none (the shell of an STL).
    pub fn solids_of(&mut self, h: usize) -> Result<Vec<usize>> {
        called("solids_of", || {
            let whole = self.shape(h)?;
            let mut solids: Vec<Shape> = Explorer::find(whole, ShapeEnum::Solid).collect();
            if solids.is_empty() {
                solids.push(whole.clone());
            }
            self.push_pieces(h, solids)
        })
    }

    /// Pushes parts of shape `whole`.
    fn push_pieces(&mut self, whole: usize, parts: Vec<Shape>) -> Answer<Vec<usize>> {
        let piece = FaceHist::pieces(whole);
        (parts.into_iter().map(|part| self.push(part, piece()))).collect()
    }

    /// What `h` sweeps over as it moves by (`dx`, `dy`, `dz`): itself, and what each of its faces that look
    /// ahead leaves behind. (The kernel draws no solid.) An error for a curved face that looks ahead in one
    /// place and back in another: drawn along it runs through itself.
    pub fn prism_solid(&mut self, h: usize, dx: f64, dy: f64, dz: f64) -> Result<usize> {
        called("prism_solid", || {
            if !finite(&[dx, dy, dz]) {
                fail!("the sweep vector must be finite");
            }
            let along = Vec3::new(dx, dy, dz);
            if along.magnitude() < 1e-9 {
                fail!("the sweep vector is degenerate (zero length sweeps nothing)");
            }
            // (Of a copy: the kernel writes the curves on the new walls into the edges it draws.)
            let body = private_copy(self.shape(h)?)?;
            if !Explorer::find(&body, ShapeEnum::Face).more() {
                fail!("the solid has no boundary faces to sweep");
            }
            let mut parts = vec![body.clone()];
            let mut most = volume_of(&body)?;
            for face in Explorer::find(&body, ShapeEnum::Face) {
                work::tick();
                match looks(&Face::from_shape_unchecked(face.clone()), &along)? {
                    Looks::Ahead => {
                        let wall = MakePrism::new(&face, &along, false, true)?.shape;
                        let wall = valid_positive_solid(wall)?;
                        most += volume_of(&wall)?;
                        parts.push(wall);
                    }
                    Looks::BothWays => fail!(
                        code "E0417",
                        "a curved face looks both ahead and back along the sweep, and drawn along it \
                         runs through itself"
                    ),
                    Looks::Aside | Looks::Back => {}
                }
            }
            let (swept, volume) = match parts.len() {
                1 => fail!("the solid has no face that looks along the sweep"),
                _ => {
                    let swept = boolean(Operation::Fuse, &parts)?.shape().clone();
                    let volume = volume_of(&swept)?;
                    (swept, volume)
                }
            };
            if !is_valid(&swept)? {
                fail!("the swept solid is invalid");
            }
            let least = volume_of(&body)?;
            if !may_overlap_itself(&body)?
                && f64::max(least - volume, volume - most) > VOLUME_OFF * most
            {
                fail!(
                    code "E0417",
                    "the geometry kernel returned a wrong solid: its volume is {volume:.3} mm^3, and the \
                     body and its faces allow only {least:.3} to {most:.3} mm^3"
                );
            }
            self.push(swept, FaceHist::Unknown)
        })
    }

    /// How many pieces of material `h` is: its solids fused, each outer shell once, and every shell
    /// or face outside of a solid.
    pub fn connected_pieces(&mut self, h: usize) -> Result<usize> {
        called("connected_pieces", || {
            let whole = self.shape(h)?;
            let sheets = Explorer::new(whole, ShapeEnum::Shell, ShapeEnum::Solid).count()
                + Explorer::new(whole, ShapeEnum::Face, ShapeEnum::Shell).count();
            let mut solids: Vec<Shape> = Explorer::find(whole, ShapeEnum::Solid).collect();
            if solids.len() > 1 {
                // Those that overlap or share a face are one piece.
                let merged = boolean(Operation::Fuse, &solids)?;
                solids = Explorer::find(merged.shape(), ShapeEnum::Solid).collect();
            }
            let pieces = solids.iter().map(lumps).sum::<Answer<usize>>()?;
            Ok(sheets + pieces)
        })
    }

    /// Whether shape `body` is one valid solid and nothing else.
    pub fn valid_single_solid(&mut self, body: usize) -> Result<bool> {
        called("valid_single_solid", || {
            let body = self.at(body)?;
            if body.is_null() {
                return Ok(false);
            }
            let mut solids = IndexedMapOfShape::new();
            map_shapes(body, ShapeEnum::Solid, &mut solids);
            let [solid] = solids.keys() else {
                return Ok(false);
            };
            let alone = faces_of(body).extent() == faces_of(solid).extent();
            Ok(alone && is_valid(body)? && signed_volume(solid)? > 0.0)
        })
    }
}

/// Where a face looks, against a direction.
#[derive(Clone, Copy, PartialEq)]
enum Looks {
    Ahead,
    Back,
    Aside,
    BothWays,
}

/// In how many places of its range in u, and in v, a curved face is asked where it looks.
const PLACES: usize = 24;

/// A face whose normal is this near (cosine) to a right angle with the direction looks aside.
const ASIDE: f64 = 1e-9;

fn looks(face: &Face, along: &Vec3) -> Answer<Looks> {
    let surface = BRepAdaptorSurface::new(face, true)?;
    let out = if face.orientation() == Orientation::Reversed {
        -1.0
    } else {
        1.0
    };
    let (u0, u1, v0, v1) = uv_bounds(face)?;
    let flat = surface.get_type() == SurfaceType::Plane;
    let places = if flat { 1 } else { PLACES };
    let within = FClass2d::new(face, confusion())?;
    let mut looks = Looks::Aside;
    for i in 0..places * places {
        work::tick();
        // In the middle of each cell: at its border the surface may have no normal.
        let at = |k: usize, a: f64, b: f64| a + (b - a) * (k as f64 + 0.5) / places as f64;
        let (u, v) = (at(i % places, u0, u1), at(i / places, v0, v1));
        if !flat && within.perform(&Pnt2d::new(u, v), true)? == State::Out {
            continue;
        }
        let near = surface.d1(u, v)?;
        let normal = near.d1u.crossed(&near.d1v);
        let ahead = out * normal.dot(along) / (normal.magnitude() * along.magnitude());
        let here = match ahead {
            a if a > ASIDE => Looks::Ahead,
            a if a < -ASIDE => Looks::Back,
            _ => continue,
        };
        if looks != Looks::Aside && looks != here {
            return Ok(Looks::BothWays);
        }
        looks = here;
    }
    Ok(looks)
}

/// How many separate bodies the shells of `solid` bound: one, and one more for each shell that is no cavity.
fn lumps(solid: &Shape) -> Answer<usize> {
    let shells: Vec<Shape> = Children::of(solid)
        .filter(|s| s.shape_type() == ShapeEnum::Shell)
        .collect();
    if shells.len() < 2 {
        return Ok(1);
    }
    let Some(outer) = outer_shell(&Solid::from_shape_unchecked(solid.clone()))? else {
        fail!("a solid without an outer shell");
    };
    let mut filled = MakeSolid::from_shells(std::slice::from_ref(&outer))?
        .solid()
        .clone();
    orient_closed_solid(&mut filled)?;
    let mut place = SolidClassifier::new(&filled)?;
    let mut bodies = 1;
    for shell in shells.iter().filter(|s| !s.is_same(&outer)) {
        work::tick();
        let Some(corner) = Explorer::find(shell, ShapeEnum::Vertex)
            .peekable()
            .peek()
            .cloned()
        else {
            continue;
        };
        place.perform(&pnt(&Vertex::from_shape_unchecked(corner)), 1e-6)?;
        bodies += usize::from(place.state() == State::Out);
    }
    Ok(bodies)
}

/// A compound of these shapes.
pub(crate) fn compound_of(shapes: impl IntoIterator<Item = Shape>) -> Answer<Shape> {
    let whole = Builder.make_compound();
    for s in shapes {
        work::tick();
        Builder.add(&whole, &s)?;
    }
    Ok(whole.into_shape())
}

/// The codes of a batch's numbers: not asked for, measured, failed.
const NOT_MEASURED: f64 = 0.0;
const MEASURED: f64 = 1.0;
const FAILED: f64 = 3.0;

/// The volume and the area of one shape of a batch, or why each could not be measured.
struct VolumeArea([std::result::Result<f64, String>; 2]);

impl VolumeArea {
    fn of<'a>(
        volume: impl FnOnce() -> Answer<f64>,
        shape: impl FnOnce() -> Answer<&'a Shape>,
    ) -> VolumeArea {
        VolumeArea([
            message("volume", volume),
            message("surface_area", || area_of(shape()?)),
        ])
    }

    /// Onto the results of a batch, for each of the two its code and its value, and its message.
    fn told(measured: Option<VolumeArea>, codes: &mut Vec<f64>, errors: &mut Vec<String>) {
        let two = measured.map_or([None, None], |VolumeArea(two)| two.map(Some));
        for one in two {
            work::tick();
            let (code, value, why) = match one {
                None => (NOT_MEASURED, 0.0, String::new()),
                Some(Ok(value)) => (MEASURED, value, String::new()),
                Some(Err(why)) => (FAILED, 0.0, why),
            };
            codes.extend([code, value]);
            errors.push(why);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_result_is_held_between_what_its_operands_allow() {
        assert_eq!(allowed(Operation::Cut, &[10.0, 3.0]), (7.0, 10.0));
        assert_eq!(allowed(Operation::Cut, &[10.0, 3.0, 9.0]), (0.0, 10.0));
        assert_eq!(allowed(Operation::Fuse, &[3.0, 10.0, 2.0]), (10.0, 15.0));
        assert_eq!(allowed(Operation::Common, &[10.0, 3.0]), (0.0, 3.0));
    }

    #[test]
    fn a_cut_or_a_fuse_that_acts_as_if_nothing_were_shared_where_faces_cross_is_e0417() {
        let mut owned = crate::context::empty_ctx();
        let mut ctx = owned.pin_mut();
        let a = ctx.box3(10.0, 10.0, 10.0).unwrap();
        let b = ctx.box3(10.0, 10.0, 10.0).unwrap();
        let b = ctx.translate(b, 5.0, 5.0, 5.0).unwrap();
        let shapes = [ctx.at(a).unwrap().clone(), ctx.at(b).unwrap().clone()];
        // (What the boolean would give had it lost all the lines, and what is right.)
        for (kind, lost, right) in [
            (Operation::Cut, 1000.0, 875.0),
            (Operation::Fuse, 2000.0, 1875.0),
        ] {
            let made = boolean(kind, &shapes).unwrap();
            let held = |value| {
                let volume = Integral { value, error: 0.0 };
                ctx.require_volume(kind, &[a, b], &shapes, volume, made.of_operands())
            };
            held(right).unwrap();
            let error = format!("{:?}", held(lost).expect_err("they cross"));
            assert!(
                error.contains("E0417") && error.contains("as if the operands shared nothing"),
                "{error}"
            );
        }
    }
}
