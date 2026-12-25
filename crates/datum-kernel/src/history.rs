//! Which face of an operand each face of a result was taken over from.

use std::sync::{Arc, OnceLock};

use occt_parallel::work;
use occt_topo::top_exp::map_shapes;
use occt_topo::{IndexedMapOfShape, Shape, ShapeEnum};

use crate::context::OcctCtx;
use crate::error::{called, Answer, Result};

/// The faces of a shape in the order that names them everywhere at the bridge: that of the kernel's
/// face map (its places count from 1).
pub(crate) fn faces_of(s: &Shape) -> IndexedMapOfShape {
    let mut faces = IndexedMapOfShape::new();
    if !s.is_null() {
        map_shapes(s, ShapeEnum::Face, &mut faces);
    }
    faces
}

/// Where the faces of a shape of the arena come from. An operand is a handle. It is older than its
/// result, so it is there as long as the result is.
#[derive(Default)]
pub(crate) enum FaceHist {
    /// Not known: an import, a shape read back.
    #[default]
    Unknown,
    /// The operation made every face.
    New,
    /// The faces of this shape in its order: a move, a mirror.
    Same(usize),
    /// Every face is one of these shapes'. Which one is looked up when somebody asks, so that grouping
    /// shapes costs nothing.
    Shared(Vec<usize>),
    /// Every face is one of this compound's, out of which the shape was taken.
    Piece(usize, IndexOnce),
    Table(Table),
}

/// The face map of a shape once a piece of it was looked up: a compound may have thousands of pieces with
/// a few of its faces each. It is kept with the first piece.
type IndexOnce = Arc<OnceLock<IndexedMapOfShape>>;

/// By face: the place of its operand among the operands, and its place among the faces of that one.
/// `None`: the operation made it.
pub(crate) struct Table {
    operands: Vec<usize>,
    faces: Vec<Option<(u32, u32)>>,
}

impl FaceHist {
    /// The pieces of shape `whole`, one history for each.
    pub(crate) fn pieces(whole: usize) -> impl Fn() -> FaceHist {
        let index = IndexOnce::default();
        move || FaceHist::Piece(whole, Arc::clone(&index))
    }

    /// This history with other names for its operands. `None` when one of them has no other name.
    pub(crate) fn renamed(self, name: impl Fn(usize) -> Option<usize>) -> Option<FaceHist> {
        let all = |operands: Vec<usize>| operands.into_iter().map(&name).collect::<Option<_>>();
        Some(match self {
            FaceHist::Unknown => FaceHist::Unknown,
            FaceHist::New => FaceHist::New,
            FaceHist::Same(of) => FaceHist::Same(name(of)?),
            FaceHist::Piece(of, index) => FaceHist::Piece(name(of)?, index),
            FaceHist::Shared(operands) => FaceHist::Shared(all(operands)?),
            FaceHist::Table(t) => FaceHist::Table(Table {
                operands: all(t.operands)?,
                faces: t.faces,
            }),
        })
    }

    /// The history of `result`: `images` calls its second argument with every face of the result that a
    /// face of an operand became. An operand is its handle and the shape that the operation was given.
    ///
    /// Of two operands with a face in the same place, whose faces became one, the first is named. So the
    /// table does not depend on the order in which the kernel tells its history.
    pub(crate) fn table(
        result: &Shape,
        operands: &[(usize, Shape)],
        images: impl Fn(&Shape, &mut dyn FnMut(&Shape)),
    ) -> FaceHist {
        let made = faces_of(result);
        let mut faces: Vec<Option<(u32, u32)>> = vec![None; made.extent()];
        for (i, (_, operand)) in operands.iter().enumerate() {
            work::tick();
            for (k, face) in faces_of(operand).iter().enumerate() {
                work::tick();
                images(face, &mut |image| {
                    let place = made.find_index(image).checked_sub(1);
                    if let Some(from @ None) = place.and_then(|place| faces.get_mut(place)) {
                        *from = Some((i as u32, k as u32));
                    }
                });
            }
        }
        FaceHist::Table(Table {
            operands: operands.iter().map(|(h, _)| *h).collect(),
            faces,
        })
    }

    /// The history of the result of a builder that tells what it `modified`: a boolean, a fillet, a
    /// shell. A face was taken over where it is still there or the builder made others of it.
    pub(crate) fn of_builder(
        result: &Shape,
        operands: &[(usize, Shape)],
        modified: impl Fn(&Shape) -> Vec<Shape>,
    ) -> FaceHist {
        FaceHist::table(result, operands, |face, take| {
            take(face);
            modified(face).iter().for_each(take);
        })
    }
}

/// The kinds of a history at the bridge (`FaceHist::Kind` in `shim.h`).
const UNKNOWN: u8 = 0;
const NEW: u8 = 1;
const SAME: u8 = 2;
const TABLE: u8 = 4;

impl OcctCtx {
    /// How many faces shape `h` has.
    pub fn face_total(&self, h: usize) -> Result<usize> {
        called("face_total", || Ok(faces_of(self.at(h)?).extent()))
    }

    /// The history of shape `h`: its kind (0 unknown, 1 all faces are new, 2 those of the one operand in
    /// its order, 4 a table), its operands and, for a table, two numbers for each face: the place of its
    /// operand and its place among the faces of that one, or `u32::MAX` twice for a new face.
    pub fn face_history(
        &self,
        h: usize,
        operands: &mut Vec<usize>,
        faces: &mut Vec<u32>,
    ) -> Result<u8> {
        called("face_history", || {
            let shape = self.at(h)?;
            let mut tell = |table: &Table| {
                operands.extend(&table.operands);
                let none = (u32::MAX, u32::MAX);
                let rows = table.faces.iter().map(|from| from.unwrap_or(none));
                faces.extend(rows.flat_map(|(operand, face)| [operand, face]));
                TABLE
            };
            Ok(match self.hist(h)? {
                FaceHist::Unknown => UNKNOWN,
                FaceHist::New => NEW,
                FaceHist::Same(of) => {
                    operands.push(*of);
                    SAME
                }
                FaceHist::Table(table) => tell(table),
                FaceHist::Piece(of, index) => {
                    let whole = self.at(*of)?;
                    tell(&piece(
                        shape,
                        *of,
                        index.get_or_init(|| occt_parallel::aside(|| faces_of(whole))),
                    ))
                }
                FaceHist::Shared(of) => {
                    let parts = of.iter().map(|&h| Ok((h, self.at(h)?.clone())));
                    let parts = parts.collect::<Answer<Vec<_>>>()?;
                    match FaceHist::table(shape, &parts, |face, take| take(face)) {
                        FaceHist::Table(table) => tell(&table),
                        _ => UNKNOWN,
                    }
                }
            })
        })
    }
}

/// The faces of `shape` in the face map `index` of shape `whole`, which it is a piece of.
fn piece(shape: &Shape, whole: usize, index: &IndexedMapOfShape) -> Table {
    let faces = faces_of(shape);
    let place = |face| Some((0, index.find_index(face).checked_sub(1)? as u32));
    Table {
        operands: vec![whole],
        faces: faces.iter().map(place).collect(),
    }
}
