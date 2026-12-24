//! Filled AREAS of a flat drawing: closed loops of lines and exact arcs, each area an outer loop
//! with the holes in it. [`check_areas`] proves that every hole lies in its area and that the
//! areas are clear of each other, so that each of them is one face of its own.

use cavalier_contours::polyline::{PlineContainsResult, PlineSource, PlineSourceMut, Polyline};

use crate::geom::{arc_through, OutlinePoint};

/// Loops whose boxes are further apart than this (mm) need no closer look. It is above the
/// 1e-5 mm within which the contour library calls two loops touching.
const CLEAR: f64 = 1e-4;

/// A loop with its box `[min x, min y, max x, max y]`.
struct Boxed<'a> {
    line: &'a Polyline,
    bounds: [f64; 4],
}

impl<'a> Boxed<'a> {
    fn new(line: &'a Polyline) -> Self {
        let bounds = match line.extents() {
            Some(b) => [b.min_x, b.min_y, b.max_x, b.max_y],
            // No box: never taken for clear.
            None => [
                f64::NEG_INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::INFINITY,
            ],
        };
        Boxed { line, bounds }
    }

    /// Where `other` lies: in this loop, round it, apart, or touching or crossing it.
    fn relation(&self, other: &Boxed) -> PlineContainsResult {
        let (a, b) = (self.bounds, other.bounds);
        if (0..2).any(|k| a[k + 2] + CLEAR < b[k] || b[k + 2] + CLEAR < a[k]) {
            return PlineContainsResult::Disjoint;
        }
        self.line.contains(other.line)
    }

    fn holds(&self, other: &Boxed) -> bool {
        self.relation(other) == PlineContainsResult::Pline2InsidePline1
    }
}

/// Whether `line` encloses something and never crosses or touches itself.
pub(crate) fn is_simple(line: &Polyline) -> bool {
    line.area() != 0.0 && !line.scan_for_self_intersect()
}

/// The first of `holes` that is not inside `outer` or not apart from an earlier one.
fn bad_hole(outer: &Boxed, holes: &[Boxed]) -> Option<usize> {
    (0..holes.len()).find(|&i| {
        !outer.holds(&holes[i])
            || holes[..i]
                .iter()
                .any(|h| h.relation(&holes[i]) != PlineContainsResult::Disjoint)
    })
}

/// Whether every one of `holes` lies inside `outer` and apart from the others, none touching.
pub(crate) fn holes_fit(outer: &Polyline, holes: &[Polyline]) -> bool {
    let holes: Vec<Boxed> = holes.iter().map(Boxed::new).collect();
    bad_hole(&Boxed::new(outer), &holes).is_none()
}

/// `outline` as a polyline of the contour library, whose arcs turn half a circle at most: a
/// longer one is two pieces.
fn polyline(outline: &[OutlinePoint]) -> Result<Polyline, String> {
    let mut out = Polyline::new_closed();
    for (i, v) in outline.iter().enumerate() {
        let end = outline[(i + 1) % outline.len()].at;
        if ![v.at.0, v.at.1].iter().all(|c| c.is_finite()) {
            return Err(format!("vertex {i} is not finite"));
        }
        let Some(through) = v.arc_through else {
            out.add(v.at.0, v.at.1, 0.0);
            continue;
        };
        let (c, r, from, sweep) = arc_through(v.at, through, end)
            .ok_or_else(|| format!("the arc leaving vertex {i} is degenerate"))?;
        if sweep.abs() <= std::f64::consts::PI {
            out.add(v.at.0, v.at.1, (sweep / 4.0).tan());
            continue;
        }
        let bulge = (sweep / 8.0).tan();
        let (sin, cos) = (from + sweep / 2.0).sin_cos();
        out.add(v.at.0, v.at.1, bulge);
        out.add(c.0 + r * cos, c.1 + r * sin, bulge);
    }
    Ok(out)
}

/// Check the filled `areas` of one flat drawing, each its outer loop followed by the holes in
/// it: no loop crosses itself, every hole lies inside its area and apart from the other holes,
/// and two areas are apart or one lies in a hole of the other (the ring of an `@`). Nothing may
/// touch: areas that touch are one face, not two. `Err` names the first fault, areas and holes
/// counted from 1.
pub fn check_areas(areas: &[Vec<Vec<OutlinePoint>>]) -> Result<(), String> {
    let mut lines: Vec<Vec<Polyline>> = Vec::with_capacity(areas.len());
    for (a, loops) in areas.iter().enumerate() {
        let mut out = Vec::with_capacity(loops.len());
        for (k, l) in loops.iter().enumerate() {
            let line = polyline(l).map_err(|e| format!("{}: {e}", loop_name(a, k)))?;
            if !is_simple(&line) {
                return Err(format!(
                    "{} is degenerate or crosses itself",
                    loop_name(a, k)
                ));
            }
            out.push(line);
        }
        lines.push(out);
    }
    let mut done: Vec<(Boxed, Vec<Boxed>)> = Vec::with_capacity(areas.len());
    for (a, loops) in lines.iter().enumerate() {
        let Some((outer, holes)) = loops.split_first() else {
            return Err(format!("area {} has no outline", a + 1));
        };
        let outer = Boxed::new(outer);
        let holes: Vec<Boxed> = holes.iter().map(Boxed::new).collect();
        if let Some(h) = bad_hole(&outer, &holes) {
            return Err(format!(
                "{} is not inside its area, clear of its other holes",
                loop_name(a, h + 1)
            ));
        }
        for (b, (other, others)) in done.iter().enumerate() {
            let clear = match outer.relation(other) {
                PlineContainsResult::Disjoint => true,
                PlineContainsResult::Pline1InsidePline2 => others.iter().any(|h| h.holds(&outer)),
                PlineContainsResult::Pline2InsidePline1 => holes.iter().any(|h| h.holds(other)),
                PlineContainsResult::Intersected | PlineContainsResult::InvalidInput => false,
            };
            if !clear {
                return Err(format!("area {} touches or overlaps area {}", a + 1, b + 1));
            }
        }
        done.push((outer, holes));
    }
    Ok(())
}

/// Loop `k` of area `a` in a message, counted from 1.
fn loop_name(a: usize, k: usize) -> String {
    match k {
        0 => format!("the outline of area {}", a + 1),
        _ => format!("hole {k} of area {}", a + 1),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{circle_outline, rounded_rect_outline};

    fn circle(x: f64, y: f64, r: f64) -> Vec<OutlinePoint> {
        circle_outline((x, y), r).to_vec()
    }

    fn poly(points: &[(f64, f64)]) -> Vec<OutlinePoint> {
        points
            .iter()
            .map(|&at| OutlinePoint {
                at,
                arc_through: None,
            })
            .collect()
    }

    fn square(x: f64, y: f64, s: f64) -> Vec<OutlinePoint> {
        poly(&[(x, y), (x + s, y), (x + s, y + s), (x, y + s)])
    }

    /// Three quarters of a circle of radius `r` about the origin, closed by a corner at the
    /// centre: its arc turns 270 degrees.
    fn pac(r: f64) -> Vec<OutlinePoint> {
        let mut out = poly(&[(r, 0.0), (0.0, -r), (0.0, 0.0)]);
        out[0].arc_through = Some((-r, 0.0));
        out
    }

    // Value: protects=areas that lie apart, or one in a hole of another at any depth, in either
    // order and winding, are accepted, and everything that touches or overlaps is named;
    // fails_when=an area in a hole is refused, or two touching letters pass and Fusion makes one
    // profile of them; seam=check_areas; no_claim=the kernel's faces
    #[test]
    fn areas_are_apart_or_nested_in_a_hole() {
        let ring = |r: f64| vec![circle(0.0, 0.0, r), circle(0.0, 0.0, r - 1.0)];
        let mut clockwise = square(-5.0, -5.0, 1.0);
        clockwise.reverse();
        for ok in [
            vec![vec![square(0.0, 0.0, 1.0)], vec![square(2.0, 0.0, 1.0)]],
            vec![ring(9.0), ring(6.0), vec![circle(0.5, 0.0, 2.0)]],
            vec![vec![circle(0.5, 0.0, 2.0)], ring(9.0), ring(6.0)],
            vec![vec![square(0.0, 0.0, 1.0)], vec![clockwise]],
            // in the open quarter of the 270 degree arc, whose box it lies in
            vec![vec![pac(5.0)], vec![square(1.0, -3.0, 1.5)]],
            vec![vec![
                rounded_rect_outline(8.0, 4.0, 2.0),
                circle(0.0, 0.0, 1.0),
            ]],
        ] {
            assert_eq!(check_areas(&ok), Ok(()), "{ok:?}");
        }
        for (bad, says) in [
            (
                vec![vec![square(0.0, 0.0, 1.0)], vec![square(1.0, 0.0, 1.0)]],
                "area 2 touches or overlaps area 1",
            ),
            (
                vec![vec![circle(0.0, 0.0, 1.0)], vec![circle(2.0, 0.0, 1.0)]],
                "area 2 touches or overlaps area 1",
            ),
            // in the filled part, not in the hole
            (
                vec![ring(9.0), vec![circle(8.5, 0.0, 0.2)]],
                "area 2 touches or overlaps area 1",
            ),
            (
                vec![vec![circle(8.5, 0.0, 0.2)], ring(9.0)],
                "area 2 touches or overlaps area 1",
            ),
            (
                vec![vec![pac(5.0)], vec![square(-3.0, 1.0, 1.5)]],
                "area 2 touches or overlaps area 1",
            ),
            (
                vec![vec![square(0.0, 0.0, 1.0), square(3.0, 0.0, 0.5)]],
                "hole 1 of area 1 is not inside its area",
            ),
            (
                vec![vec![
                    square(0.0, 0.0, 9.0),
                    square(1.0, 1.0, 2.0),
                    square(2.0, 2.0, 2.0),
                ]],
                "hole 2 of area 1 is not inside its area",
            ),
            (
                vec![vec![poly(&[
                    (0.0, 0.0),
                    (1.0, 1.0),
                    (1.0, 0.0),
                    (0.0, 1.0),
                ])]],
                "the outline of area 1 is degenerate or crosses itself",
            ),
            (vec![vec![]], "area 1 has no outline"),
        ] {
            let e = check_areas(&bad).expect_err(says);
            assert!(e.starts_with(says), "{e}");
        }
    }
}
