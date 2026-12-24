//! Printed threads as the TARGET'S OWN ISO thread (LANGUAGE.md §11.4, `datum export --target
//! fusion` without `--printed-threads`): the part is lowered from the plain view
//! (`datum_core::printed_thread::plain_view`: each thread its plain cylinder / bore, see
//! [`crate::lower::part`]), and every thread placed in it gets one [`Thread`] feature at the
//! end of the component — found by walking the part's shape tree from its root to the
//! thread's builder, composing every `move` / `rotate` and each copy of a pattern.
//!
//! A thread reached through a `mirror` (a mirrored right-hand thread is left-hand, which an
//! ISO metric thread feature is not) or past the walk's budget keeps its plain cylinder /
//! bore and is named in a `W0914`. The walk is [`datum_core::tree_walk`].

use std::collections::{BTreeMap, BTreeSet};

use datum_core::assembly::Transform;
use datum_core::diag::Diagnostic;
use datum_core::geom::GeometryBackend;
use datum_core::ir::{Design, Shape, ShapeId, ShapeKind, ThreadKind};
use datum_core::tree_walk::{self, Frame};

use super::cx::LowerCx;
use crate::model::{ComponentId, FeatureKind, Thread};

/// The most steps the placement walk of one part takes.
const WALK_BUDGET: usize = 200_000;

/// Where a thread stands in its part. A `mirror` loses it: the threads below one are untraced.
#[derive(Clone, Copy)]
struct Unmirrored(Option<Transform>);

impl Frame for Unmirrored {
    type Key = <Option<Transform> as Frame>::Key;

    fn key(&self) -> Self::Key {
        self.0.key()
    }

    fn below(&self, shape: &Shape, step: Option<Transform>) -> Self {
        match shape.kind {
            ShapeKind::Mirror { .. } => Unmirrored(None),
            _ => Unmirrored(self.0.below(shape, step)),
        }
    }
}

/// The threads of the part rooted at `root`: each placed copy (its index in
/// [`Design::threads`] and its builder frame in the part's frame), in walk order, and the
/// threads that could not be placed (sorted).
pub(crate) fn placed_threads(
    design: &Design,
    root: ShapeId,
) -> (Vec<(usize, Transform)>, Vec<usize>) {
    let by_shape: BTreeMap<ShapeId, usize> = design
        .threads
        .iter()
        .enumerate()
        .map(|(k, t)| (t.shape, k))
        .collect();
    let mut placed: Vec<(usize, Transform)> = Vec::new();
    let mut untraced: BTreeSet<usize> = BTreeSet::new();
    if by_shape.is_empty() {
        return (placed, Vec::new());
    }
    let mut found: BTreeSet<(usize, <Unmirrored as Frame>::Key)> = BTreeSet::new();
    let start = Unmirrored(Some(Transform::IDENTITY));
    let mut budget = WALK_BUDGET;
    let whole = tree_walk::walk(design, root, start, &mut budget, |id, at| {
        let Some(&k) = by_shape.get(&id) else {
            return true;
        };
        match at.0 {
            Some(f) => {
                if found.insert((k, at.key())) {
                    placed.push((k, f));
                }
            }
            None => {
                untraced.insert(k);
            }
        }
        false
    });
    if !whole {
        // Every thread not yet placed is untraced.
        for k in by_shape.values() {
            if !placed.iter().any(|(p, _)| p == k) {
                untraced.insert(*k);
            }
        }
    }
    (placed, untraced.into_iter().collect())
}

/// Append one [`Thread`] feature per thread placed in the part rooted at `root` to
/// `component` (after every body feature), and a `W0914` per thread that keeps its plain
/// cylinder / bore. A thread whose cylinder / bore the part does not have — its builder is in
/// the part's tree, but a later cut or intersect took it away (a part split in two halves:
/// each hole is in one of them) — is not this part's, and gets no feature here
/// ([`in_part`]).
pub(crate) fn add_thread_features<B: GeometryBackend>(
    cx: &mut LowerCx<'_, B>,
    component: ComponentId,
    root: ShapeId,
) {
    let design = cx.design();
    let (mut placed, untraced) = placed_threads(design, root);
    if !placed.is_empty() {
        let faces = datum_core::geom::lower_shape_to(design, cx.backend, root)
            .ok()
            .and_then(|(h, _)| cx.backend.describe_brep(h).ok())
            .map(|brep| cylinders(&brep));
        // Unknown (the part did not lower): every thread stays; the target's check names one
        // it does not find.
        if let Some(faces) = faces {
            placed.retain(|(k, frame)| in_part(&design.threads[*k], frame, &faces));
        }
    }
    for (n, (k, frame)) in placed.iter().enumerate() {
        let t = &design.threads[*k];
        let r = datum_core::printed_thread::radii_of(
            datum_core::printed_thread::feature_kind(t),
            datum_core::printed_thread::Basis::Iso,
            t.d,
            t.pitch,
        );
        let z = frame.z_axis();
        let len = z.iter().map(|v| v * v).sum::<f64>().sqrt();
        let axis = z.map(|v| v / len);
        let spec = Thread {
            internal: t.kind == ThreadKind::Hole,
            d: t.d,
            pitch: t.pitch,
            length: t.length,
            origin: frame.apply([0.0, 0.0, 0.0]),
            axis,
            radius: if t.kind == ThreadKind::Hole {
                r.bottom
            } else {
                r.major
            },
        };
        let base = format!("thread {} {}", spec.designation(), n + 1);
        let name = cx.unique_name(component, &base, true);
        cx.builder
            .feature(component, &name, FeatureKind::Thread(spec));
    }
    for k in untraced {
        let t = &design.threads[k];
        cx.diagnostics.push(
            Diagnostic::warning(
                format!(
                    "this printed M{} x {} thread is exported as its plain {} without a thread \
                     feature: it lies under a `mirror` (a mirrored thread is left-hand) or its \
                     place in the part cannot be traced — export with `--printed-threads` for \
                     the printed thread",
                    t.d,
                    t.pitch,
                    if t.kind == ThreadKind::Hole {
                        "bore"
                    } else {
                        "cylinder"
                    }
                ),
                t.span,
            )
            .with_code("W0914"),
        );
    }
}

/// One cylindrical face of a part: its radius, axis point and unit axis, and the positions of
/// its vertices (mm).
struct Cylinder {
    radius: f64,
    origin: [f64; 3],
    axis: [f64; 3],
    vertices: Vec<[f64; 3]>,
}

/// Every cylindrical face of `brep`.
fn cylinders(brep: &datum_core::geom::BrepDesc) -> Vec<Cylinder> {
    use datum_core::geom::BrepSurface;
    brep.faces
        .iter()
        .filter_map(|f| match &f.surface {
            BrepSurface::Cylinder { frame, radius } => {
                let vertices = f
                    .loops
                    .iter()
                    .flat_map(|l| &l.coedges)
                    .filter_map(|c| brep.edges.get(c.edge))
                    .flat_map(|e| [e.start, e.end])
                    .filter_map(|v| brep.vertices.get(v).map(|v| v.point))
                    .collect();
                Some(Cylinder {
                    radius: *radius,
                    origin: frame.origin,
                    axis: frame.z,
                    vertices,
                })
            }
            _ => None,
        })
        .collect()
}

/// Whether the part has the plain cylinder / bore of thread `t` placed at `frame`: a
/// cylindrical face of its radius on its axis that overlaps its thread zone — the face the
/// target's thread feature goes on, found by the same test the Fusion script makes
/// (`thread` in the prelude: radius within 1e-4 mm, axis parallel within 1e-6, on the axis
/// within 1e-4 mm, a zone of `-pitch ..= length` for a hole, `0 ..= length` for a screw).
fn in_part(t: &datum_core::ir::ThreadFeature, frame: &Transform, faces: &[Cylinder]) -> bool {
    let r = datum_core::printed_thread::radii_of(
        datum_core::printed_thread::feature_kind(t),
        datum_core::printed_thread::Basis::Iso,
        t.d,
        t.pitch,
    );
    let radius = if t.kind == ThreadKind::Hole {
        r.bottom
    } else {
        r.major
    };
    let (lo, hi) = if t.kind == ThreadKind::Hole {
        (-t.pitch, t.length)
    } else {
        (0.0, t.length)
    };
    let o = frame.apply([0.0, 0.0, 0.0]);
    let z = frame.z_axis();
    let n = z.iter().map(|v| v * v).sum::<f64>().sqrt();
    let a = z.map(|v| v / n);
    let dot = |p: [f64; 3], q: [f64; 3]| p[0] * q[0] + p[1] * q[1] + p[2] * q[2];
    let sub = |p: [f64; 3], q: [f64; 3]| [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
    faces.iter().any(|f| {
        if (f.radius - radius).abs() > 1e-4 {
            return false;
        }
        let u = f.axis;
        let cross = [
            u[1] * a[2] - u[2] * a[1],
            u[2] * a[0] - u[0] * a[2],
            u[0] * a[1] - u[1] * a[0],
        ];
        if dot(cross, cross).sqrt() > 1e-6 {
            return false;
        }
        let q = sub(f.origin, o);
        let t = dot(q, a);
        let off = sub(q, a.map(|v| v * t));
        if dot(off, off).sqrt() > 1e-4 {
            return false;
        }
        let along = f.vertices.iter().map(|p| dot(sub(*p, o), a));
        let (t0, t1) = along.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), s| {
            (a.min(s), b.max(s))
        });
        t1.min(hi) - t0.max(lo) > 1e-9
    })
}
