//! Booleans and compounds.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use occt_bop::{BooleanOperation, Operation};
use occt_topo::topods::Iterator as Children;
use occt_topo::{Builder, Explorer, Shape, ShapeEnum};

use crate::batch::side_by_side;
use crate::context::OcctCtx;
use crate::error::{called, fail, message, not_yet, Answer, Result};
use crate::history::FaceHist;
use crate::volumes::{area_of, volume_of};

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
/// The C++ side holds each result against its operands (volumes, points, crossings of its own) and draws
/// lines into them where the kernel lost one. Here the kernel has to be right.
pub(crate) fn boolean(kind: Operation, operands: &[Shape]) -> Answer<BooleanOperation> {
    let [first, others @ ..] = operands else {
        fail!("a boolean needs at least two parts");
    };
    if others.is_empty() {
        fail!("a boolean needs at least two parts");
    }
    boolean_of_groups(kind, vec![first.clone()], others.to_vec())
}

/// The boolean of all `objects` with all `tools`, at once.
pub(crate) fn boolean_of_groups(
    kind: Operation,
    objects: Vec<Shape>,
    tools: Vec<Shape>,
) -> Answer<BooleanOperation> {
    let mut op = BooleanOperation::with_multi(objects, tools, kind);
    op.set_non_destructive(true);
    op.build();
    if !op.is_done() {
        let why: Vec<&str> = op
            .report()
            .errors()
            .iter()
            .map(|e| e.kind.as_str())
            .collect();
        fail!("the boolean failed ({})", why.join(", "));
    }
    if op.shape().is_null() {
        fail!("produced a null shape");
    }
    Ok(op)
}

impl OcctCtx {
    /// The boolean of the shapes `parts`, and where its faces come from. It pushes nothing, so batches run it
    /// on several threads.
    fn boolean_of(&self, kind: Operation, parts: &[usize]) -> Answer<(Shape, FaceHist)> {
        let shapes = parts.iter().map(|&h| Ok(self.at(h)?.clone()));
        let shapes = shapes.collect::<Answer<Vec<Shape>>>()?;
        let op = boolean(kind, &shapes)?;
        let operands: Vec<(usize, Shape)> = parts.iter().copied().zip(shapes).collect();
        let hist = FaceHist::of_builder(op.shape(), &operands, |face| op.modified(face).to_vec());
        Ok((op.shape().clone(), hist))
    }

    fn push_boolean(&mut self, op: u8, parts: &[usize]) -> Result<usize> {
        let name = operation(op).map_or("boolean", |(_, name)| name);
        called(name, || {
            let (made, hist) = self.boolean_of(operation(op)?.0, parts)?;
            self.push(made, hist)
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
    /// over the volume of the result than in the functions above. Here nobody measures it.)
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
                let pushed =
                    one.and_then(|(shape, hist)| message("booleans", || self.push(shape, hist)));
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
                Ok::<_, String>(VolumeArea::of(|| Ok(&rest.0)))
            });
            for one in measured {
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
            for one in side_by_side(&costs, threads, |k| VolumeArea::of(|| this.at(h[k]))) {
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

    /// What solid `h` sweeps over as it moves by (`dx`, `dy`, `dz`): the union of itself at both
    /// ends and of each of its faces drawn along.
    pub fn prism_solid(&mut self, h: usize, dx: f64, dy: f64, dz: f64) -> Result<usize> {
        not_yet("prism_solid")
    }

    /// How many pieces of material `h` is: its solids fused, each outer shell once, and every shell
    /// or face outside of a solid.
    pub fn connected_pieces(&mut self, h: usize) -> Result<usize> {
        not_yet("connected_pieces")
    }

    /// Whether shape `body` is one valid solid and nothing else.
    pub fn valid_single_solid(&mut self, body: usize) -> Result<bool> {
        not_yet("valid_single_solid")
    }
}

/// A compound of these shapes.
pub(crate) fn compound_of(shapes: impl IntoIterator<Item = Shape>) -> Answer<Shape> {
    let whole = Builder.make_compound();
    for s in shapes {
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
    fn of<'a>(shape: impl Fn() -> Answer<&'a Shape>) -> VolumeArea {
        VolumeArea([
            message("volume", || volume_of(shape()?)),
            message("surface_area", || area_of(shape()?)),
        ])
    }

    /// Onto the results of a batch, for each of the two its code and its value, and its message.
    fn told(measured: Option<VolumeArea>, codes: &mut Vec<f64>, errors: &mut Vec<String>) {
        let two = measured.map_or([None, None], |VolumeArea(two)| two.map(Some));
        for one in two {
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
