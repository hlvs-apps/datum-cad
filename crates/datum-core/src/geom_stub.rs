//! Stubbed geometry builders and measurement accessors over the IR.
//!
//! In M0 there is ZERO OCCT. The geometry builders (`cylinder`, `bore_hole`,
//! `union`) return SYMBOLIC stub shapes — nodes in the build graph, not real
//! b-reps. The measurement accessors read the parametric IR:
//! - `datum_z`, `mesh`, `center_distance` are statically derivable from the IR.
//! - `clearance` needs real geometry, so in M0 it only ever appears inside an
//!   `obligation(...)` and is recorded as deferred (never computed here).
//!
//! These are LIBRARY FUNCTIONS over the IR, invoked by the evaluator when it
//! encounters the corresponding call expressions. Signatures are frozen.
//!
//! `mesh(...)` is NOT here: resolving it requires interface bookkeeping the
//! evaluator owns (it returns a reference to a provided interface, not geometry),
//! so the evaluator handles it directly. The pure-geometry stubs live here.

use crate::ir::{Bevel, Design, Quantity, ShapeId, ShapeKind};
use crate::span::Span;
use crate::units::Dimension;

/// Build a symbolic Z-axis datum. In M0 this is a zero-input [`ShapeKind::Axis`]
/// node — a named construction-history reference, not geometry. Returns the new
/// shape's id.
pub fn datum_z(design: &mut Design, span: Span) -> ShapeId {
    design.add_shape(ShapeKind::Axis, span, Vec::new())
}

/// Build a symbolic cylinder shape of the given diameter and height about an
/// axis. Returns the new shape's id, mutating `design` to record it.
///
/// The cylinder records its parametric dimensions so derived accessors (e.g.
/// `center_distance`) can read them back without geometry.
pub fn cylinder(
    design: &mut Design,
    diameter: Quantity,
    height: Quantity,
    axis: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::Cylinder { diameter, height }, span, vec![axis])
}

/// Drill a symbolic bore of the given diameter through `blank` about an axis.
/// Returns the new shape's id. The result is construction-history-linked to the
/// blank it was drilled into (so `.inner`/`.axis` faces resolve through it).
pub fn bore_hole(
    design: &mut Design,
    blank: ShapeId,
    bore_diameter: Quantity,
    axis: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::BoreHole {
            bore: bore_diameter,
        },
        span,
        vec![blank, axis],
    )
}

/// Symbolically union two or more shapes. Returns the new shape's id, linked to
/// all its inputs.
pub fn union(design: &mut Design, inputs: &[ShapeId], span: Span) -> ShapeId {
    design.add_shape(ShapeKind::Union, span, inputs.to_vec())
}

/// Symbolically extrude a 2D [`crate::sketch::Sketch`] `profile` `height` mm along
/// `+Z`, with an optional total `twist` (radians). Returns the new shape's id. The
/// profile is embedded in the IR; the backend turns it into geometry on lowering.
pub fn extrude(
    design: &mut Design,
    profile: crate::sketch::Sketch,
    height: Quantity,
    twist: Quantity,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::Extrude {
            profile,
            height,
            twist,
        },
        span,
        Vec::new(),
    )
}

/// Symbolically revolve a 2D [`crate::sketch::Sketch`] `profile` `angle` radians
/// about the `+Z` axis. Returns the new shape's id.
pub fn revolve(
    design: &mut Design,
    profile: crate::sketch::Sketch,
    angle: Quantity,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::Revolve { profile, angle }, span, Vec::new())
}

/// Symbolically loft (skin) through ordered `(profile, z)` sections. Returns the
/// new shape's id.
pub fn loft(
    design: &mut Design,
    sections: Vec<(crate::sketch::Sketch, Quantity)>,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::Loft { sections }, span, Vec::new())
}

/// Symbolically build a PACKAGING POCKET (an insertion cavity) for `part_shape`.
/// Records the `clearance` and the optional insertion `bevel`; the part the cavity
/// is cut for is the single input (`inputs[0]`), so the lowering can read its
/// bounding box from construction history. Returns the new shape's id.
///
/// The geometry (block − cavity, plus the optional frustum lead-in cut) is built on
/// LOWERING, from existing primitives (`box3`/`cut`/`loft`) — this builder only
/// records the IR node.
pub fn pocket(
    design: &mut Design,
    part_shape: ShapeId,
    clearance: Quantity,
    bevel: Option<Bevel>,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::Pocket { clearance, bevel },
        span,
        vec![part_shape],
    )
}

/// Build an involute gear blank (`spur_gear` / `helical_gear`). Records the gear's
/// parametric dimensions so the backend can extrude the real tooth profile and so
/// derived accessors (pitch diameter, `center_distance`) read them back without
/// geometry. The gear is built on the Z axis; `helix_angle` is zero for a spur gear.
#[allow(clippy::too_many_arguments)]
pub fn gear(
    design: &mut Design,
    module: Quantity,
    teeth: Quantity,
    pressure_angle: Quantity,
    width: Quantity,
    helix_angle: Quantity,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::Gear {
            module,
            teeth,
            pressure_angle,
            width,
            helix_angle,
        },
        span,
        Vec::new(),
    )
}

/// The outer (pitch) diameter a shape presents, read from the parametric IR.
/// A cylinder reports its own diameter; a bore_hole reports the diameter of the
/// blank it was drilled into (its construction-history parent); a union reports
/// the largest of its inputs. Returns `None` for shapes with no diameter (an
/// axis).
///
/// This is the symbolic, pre-kernel read that makes `center_distance` derivable
/// without geometry.
///
/// Walked with an explicit worklist and a visited set rather than native
/// recursion: the evaluator builds the IR in dependency order so it is acyclic
/// by construction, but this accessor runs DURING evaluation — before
/// [`crate::check`]'s acyclicity guard — so a future IR producer that introduced
/// a cycle must not be able to make it stack-overflow. On a revisit we simply
/// stop descending that branch.
pub fn pitch_diameter(design: &Design, shape: ShapeId) -> Option<Quantity> {
    let mut visited = vec![false; design.shapes.len()];
    let mut worklist = vec![shape];
    let mut best: Option<Quantity> = None;

    while let Some(id) = worklist.pop() {
        let Some(s) = design.shapes.get(id.0) else {
            continue;
        };
        if visited[id.0] {
            continue;
        }
        visited[id.0] = true;

        match &s.kind {
            ShapeKind::Cylinder { diameter, .. } => {
                best = Some(match best {
                    Some(b) if b.value >= diameter.value => b,
                    _ => *diameter,
                });
            }
            ShapeKind::Gear { module, teeth, .. } => {
                // A gear's PITCH diameter is module * teeth (what meshing center
                // distance is derived from — not the larger tip diameter).
                let pd = module.value * teeth.value;
                best = Some(match best {
                    Some(b) if b.value >= pd => b,
                    _ => Quantity::new(pd, Dimension::Length),
                });
            }
            ShapeKind::BoreHole { .. } => {
                // The blank is the first input; follow it for the outer size.
                if let Some(&blank) = s.inputs.first() {
                    worklist.push(blank);
                }
            }
            ShapeKind::Union => {
                // The outer size is the largest of the unioned inputs.
                worklist.extend(s.inputs.iter().copied());
            }
            // A sketch-derived solid (extrude/revolve/loft) is not a round pitch
            // body — it has no meaningful PITCH diameter, so it does not contribute
            // to a `center_distance` derivation (the manufacturability analyzer reads
            // its radial/planar extent directly from the sketch instead). A pocket is
            // a cavity, not a pitch body, so it likewise contributes nothing.
            ShapeKind::Extrude { .. }
            | ShapeKind::Revolve { .. }
            | ShapeKind::Loft { .. }
            | ShapeKind::Pocket { .. }
            | ShapeKind::Axis
            | ShapeKind::Opaque => {}
        }
    }
    best
}

/// The derived center distance between two gear-like shapes, read from the
/// parametric IR. For two pitch cylinders the nominal center distance is the sum
/// of their pitch radii: `(d_a + d_b) / 2`. This is statically derivable, so it
/// is a known dimensioned value — used by `ensure(center_distance == ...)`.
///
/// Returns `None` if either shape has no readable pitch diameter (then
/// `center_distance` is undefined and the caller reports a localized error;
/// in M0 the reference pitch cylinders always have a readable diameter).
pub fn center_distance(design: &Design, a: ShapeId, b: ShapeId) -> Option<Quantity> {
    let da = pitch_diameter(design, a)?;
    let db = pitch_diameter(design, b)?;
    // Radii sum; both diameters are Lengths so the result is a Length.
    Some(Quantity::new(
        (da.value + db.value) / 2.0,
        Dimension::Length,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn span() -> Span {
        Span::new(0, 0)
    }

    #[test]
    fn cylinder_records_its_diameter() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(34.0), Quantity::mm(6.0), ax, span());
        let dia = pitch_diameter(&d, cyl).expect("a cylinder has a diameter");
        assert_eq!(dia.dim, Dimension::Length);
        assert_eq!(dia.value, 34.0);
    }

    #[test]
    fn bore_hole_reports_the_blank_outer_diameter() {
        // Drilling a hole does not change the outer (pitch) diameter.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let blank = cylinder(&mut d, Quantity::mm(34.0), Quantity::mm(6.0), ax, span());
        let body = bore_hole(&mut d, blank, Quantity::mm(8.0), ax, span());
        let dia = pitch_diameter(&d, body).expect("bore reports the blank outer diameter");
        assert_eq!(dia.value, 34.0);
    }

    #[test]
    fn center_distance_is_the_sum_of_pitch_radii() {
        // module 2mm, z1 17 -> d1 34mm; z2 31 -> d2 62mm. Center distance = 48mm.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let g1 = cylinder(&mut d, Quantity::mm(34.0), Quantity::mm(6.0), ax, span());
        let g2 = cylinder(&mut d, Quantity::mm(62.0), Quantity::mm(6.0), ax, span());
        let cd = center_distance(&d, g1, g2).expect("derivable from pitch diameters");
        assert_eq!(cd.dim, Dimension::Length);
        assert_eq!(cd.value, 48.0);
    }

    #[test]
    fn axis_has_no_pitch_diameter() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        assert!(pitch_diameter(&d, ax).is_none());
    }
}
