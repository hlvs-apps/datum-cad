// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Which way a wire goes round the poles of its surface. Not a part of OCCT.
//!
//! At a pole, where one side of a surface is a single point, a wire passes from one edge to the next without going anywhere, and
//! on the surface it may go round to either side. OCCT takes the wire as it finds it, and the face becomes what is on the other
//! side, or lies over itself.

use occt_gp::ccmp;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{ShapeAnalysisEdge, ShapeAnalysisSurface};

use crate::wire_steps::{shifted, update_edge_uv_points};
use crate::Result;

/// How a surface goes round its poles, where one side of it is a single point: the pole of a ball, the tip of a cone.
#[derive(Clone, Copy)]
pub(crate) struct Turning {
    /// Whether it is `u` that goes round, not `v`.
    by_u: bool,
    /// By how much.
    turn: f64,
}

impl Turning {
    /// `None`: the surface has no pole.
    pub fn of(surf: &mut ShapeAnalysisSurface, prec: f64) -> Result<Option<Self>> {
        const TURN: f64 = 2. * std::f64::consts::PI;
        let s = surf.surface().clone();
        Ok(match &*s {
            Surface::Sphere(_) | Surface::Cone(_) | Surface::Torus(_) | Surface::Revolution(_) => Some(Self { by_u: true, turn: TURN }),
            Surface::BSpline(_) | Surface::Bezier(_) => {
                let (u1, u2, v1, v2) = s.bounds();
                for i in 1..=surf.nb_singularities(prec)? {
                    let Some((.., is_side_of_u)) = surf.singularity(i)? else { continue };
                    if !is_side_of_u && surf.is_u_closed(prec)? {
                        return Ok(Some(Self { by_u: true, turn: u2 - u1 }));
                    }
                    if is_side_of_u && surf.is_v_closed(prec)? {
                        return Ok(Some(Self { by_u: false, turn: v2 - v1 }));
                    }
                }
                None
            }
            _ => None,
        })
    }

    /// How far round a point is, and how far up between the poles. Seen from outside, up is to the left of round.
    fn at(self, p: &Pnt2d) -> (f64, f64) {
        if self.by_u { (p.x(), p.y()) } else { (p.y(), -p.x()) }
    }

    /// The way round, in `u` and `v`.
    fn round(self, by: f64) -> (f64, f64) {
        if self.by_u { (by, 0.) } else { (0., by) }
    }

    /// The same place as `to`, but reached from `from` round the other side of the pole.
    pub fn the_long_way(self, from: &Pnt2d, to: &Pnt2d) -> Pnt2d {
        let (du, dv) = self.round(-(self.at(to).0 - self.at(from).0).signum() * self.turn);
        Pnt2d::new(to.x() + du, to.y() + dv)
    }
}

/// Two edges leave a pole in the same direction if there is less than this part of a turn between them.
const SAME_DIRECTION: f64 = 0.0016;

/// Of so many ways to go round the poles one is chosen.
const MOST_WAYS: usize = 64;

/// How far round a face goes at a pole at which its edges are at `borders`: where, and whether the face begins there or ends. At
/// `seams` it has to be on both sides. Several answers, the likeliest first, if borders lie so near to each other that their
/// curves may be off by more. Empty: no face has these borders.
fn sector_widths(mut borders: Vec<(f64, bool)>, seams: &[f64], turn: f64) -> Vec<f64> {
    if borders.is_empty() {
        return vec![turn];
    }
    for b in &mut borders {
        b.0 = b.0.rem_euclid(turn);
    }
    borders.sort_by(|a, b| occt_gp::ccmp(a.0, b.0));
    let nb = borders.len();
    let next = |i: usize| (i + 1) % nb;
    let from = |a: f64, b: f64| (b - a).rem_euclid(turn);
    let near = SAME_DIRECTION * turn;
    // Neighbours that touch may lie the other way round.
    let is_touching = |&i: &usize| borders[i].1 != borders[next(i)].1 && from(borders[i].0, borders[next(i)].0) < near;
    let touching: Vec<usize> = (0..nb).filter(is_touching).take(3).collect();
    let mut all = Vec::new();
    for swaps in 0..1_usize << touching.len() {
        let mut begins: Vec<bool> = borders.iter().map(|b| b.1).collect();
        for (k, &i) in touching.iter().enumerate() {
            if swaps >> k & 1 == 1 {
                begins.swap(i, next(i));
            }
        }
        if (0..nb).any(|i| begins[i] == begins[next(i)]) {
            continue;
        }
        let sectors: Vec<(f64, f64)> = (0..nb).filter(|&i| begins[i]).map(|i| {
            let width = from(borders[i].0, borders[next(i)].0);
            (borders[i].0, if width == 0. && swaps > 0 && nb == 2 { turn } else { width })
        }).collect();
        let is_inside = |&s: &f64| sectors.iter().any(|&(begin, width)| from(begin, s) < width + near || from(s, begin) < near);
        let sum = sectors.iter().map(|s| s.1).sum();
        if seams.iter().all(is_inside) && !all.contains(&sum) {
            all.push(sum);
        }
    }
    all
}

/// On which border of its face a pole is between two edges: 1 the upper, -1 the lower, 0 if they come from both sides of it.
fn border_at_pole(before: &Edge, after: &Edge, face: &Face, turning: Turning) -> Result<f64> {
    let sae = ShapeAnalysisEdge::new();
    let ((Some(c), a, b), (Some(d), f, l)) = (sae.pcurve_face(before, face, true), sae.pcurve_face(after, face, true)) else {
        return Ok(0.);
    };
    let up = |p: Pnt2d| turning.at(&p).1;
    let from = up(c.value(b)?) - up(c.value(0.5 * (a + b))?);
    let to = up(d.value(f)?) - up(d.value(0.5 * (f + l))?);
    Ok(if from * to > 0. { from.signum() } else { 0. })
}

/// How far round it is from `by` to the nearest whole turn.
fn rest(by: f64, turn: f64) -> f64 {
    by - turn * (by / turn).round()
}

/// A wire as it passes the poles of its surface.
struct Passes<'a> {
    edges: &'a [Edge],
    turn: f64,
    /// Where round the poles each edge begins and ends.
    ends: Vec<(f64, f64)>,
    /// At which border of the face an edge begins at a pole, as `border_at_pole` says it. 0: none.
    poles: Vec<f64>,
    /// The edges that begin at the same pole at the same border.
    groups: Vec<Vec<usize>>,
    /// Whether the face may go on above and below the wire: over a pole that is not on it, or to another wire.
    goes_on: [bool; 2],
}

impl<'a> Passes<'a> {
    /// `None`: nothing can be said, because of a gap or an edge without a curve or without length.
    fn of(edges: &'a [Edge], face: &Face, surf: &mut ShapeAnalysisSurface, turning: Turning, prec: f64) -> Result<Option<Self>> {
        let sae = ShapeAnalysisEdge::new();
        let nb = edges.len();
        let (mut ends, mut poles) = (Vec::with_capacity(nb), Vec::with_capacity(nb));
        // How far up each edge begins, is in its middle, and ends. The poles on the wire.
        let mut heights = Vec::with_capacity(nb);
        let mut touched: Vec<(Pnt, f64)> = Vec::new();
        for (i, e) in edges.iter().enumerate() {
            let v = sae.first_vertex(e);
            let (Some(c), a, b) = sae.pcurve_face(e, face, true) else { return Ok(None) };
            if bt::degenerated(e) || v.is_null() {
                return Ok(None);
            }
            let [start, mid, end] = [c.value(a)?, c.value(0.5 * (a + b))?, c.value(b)?].map(|p| turning.at(&p));
            ends.push((start.0, end.0));
            heights.push([start.1, mid.1, end.1]);
            let mut pole = 0.;
            let (point, tol) = (point_of(&v)?, prec.max(tol_of(&v)?));
            if surf.degenerated_values(point, tol)?.is_some() {
                touched.push((point, tol));
                let before = &edges[if i == 0 { nb - 1 } else { i - 1 }];
                pole = border_at_pole(before, e, face, turning)?;
                // Where the edge before does not come to the vertex, the wire has a gap.
                if pole == 0. || !sae.last_vertex(before).is_same(&v) {
                    return Ok(None);
                }
            }
            poles.push(pole);
        }

        let mut groups: Vec<Vec<usize>> = Vec::new();
        for i in (0..nb).filter(|&i| poles[i] != 0.) {
            let is_there = |g: &&mut Vec<usize>| poles[g[0]] == poles[i] && (heights[g[0]][0] - heights[i][0]).abs() < P_CONFUSION;
            match groups.iter_mut().find(is_there) {
                Some(group) => group.push(i),
                None => groups.push(vec![i]),
            }
        }

        let is_alone = TIter::of(face).filter(|w| w.shape_type() == ShapeEnum::Wire).count() == 1;
        let mut singularities = Vec::new();
        for i in 1..=surf.nb_singularities(prec)? {
            singularities.extend(surf.singularity(i)?);
        }
        let goes_on = [1., -1.].map(|side| {
            let reach = heights.iter().flatten().map(|h| side * h).fold(f64::NEG_INFINITY, f64::max);
            !is_alone || singularities.iter().any(|s| {
                let [p, q] = [s.2, s.3].map(|p| side * turning.at(&p).1);
                (p - q).abs() < P_CONFUSION && p > reach && touched.iter().all(|(at, tol)| at.distance(&s.1) > *tol)
            })
        });
        Ok(Some(Self { edges, turn: turning.turn, ends, poles, groups, goes_on }))
    }

    fn before(&self, i: usize) -> usize {
        if i == 0 { self.edges.len() - 1 } else { i - 1 }
    }

    /// From the end of the edge before to the beginning of an edge.
    fn jump(&self, i: usize) -> f64 {
        self.ends[i].0 - self.ends[self.before(i)].1
    }

    fn is_near(&self, by: f64) -> bool {
        rest(by, self.turn).abs() <= SAME_DIRECTION * self.turn
    }

    /// Whether the edge before is the same one, on its way to the pole.
    fn is_seam(&self, i: usize) -> bool {
        self.edges.len() > 1 && self.is_near(self.jump(i)) && self.edges[i].is_partner(&self.edges[self.before(i)])
    }

    /// The way in which the wire goes along a pole, 1 or -1, if the face is on the left (`side` 1) or on the right (-1) of it:
    /// below a pole at the upper border a face on the left goes on at a smaller `u`.
    fn way(&self, side: f64, group: &[usize]) -> f64 {
        -side * self.poles[group[0]]
    }

    /// How far round the face goes at each pole. `None`: on this side is no face with this border.
    fn sectors(&self, side: f64) -> Option<Vec<f64>> {
        let mut all = vec![Vec::new()];
        for group in &self.groups {
            // An edge that the wire goes to the pole and back is no border: the face is on both sides of it.
            let mut arriving: Vec<usize> = group.iter().map(|&i| self.before(i)).collect();
            let mut leaving = group.clone();
            let mut seams = Vec::new();
            leaving.retain(|&i| {
                let is_same = |&j: &usize| i != j && self.edges[i].is_partner(&self.edges[j]) && self.is_near(self.ends[i].0 - self.ends[j].1);
                let back = arriving.iter().position(is_same);
                seams.extend(back.map(|k| self.ends[arriving.remove(k)].1));
                back.is_none()
            });
            // Below the upper border a sector begins where an edge leaves the pole and ends where one arrives.
            let begins = self.way(side, group) < 0.;
            let borders = leaving.iter().map(|&i| (self.ends[i].0, begins)).chain(arriving.iter().map(|&j| (self.ends[j].1, !begins)));
            let widths = sector_widths(borders.collect(), &seams, self.turn);
            all = all.iter().flat_map(|w: &Vec<f64>| widths.iter().map(|&x| [&w[..], &[x]].concat())).take(MOST_WAYS).collect();
        }
        // A wire comes back to the u where it began, or goes once round, and the face goes on beyond it.
        let along: f64 = self.ends.iter().map(|(a, b)| b - a).sum();
        all.into_iter().find(|widths| {
            let sum: f64 = self.groups.iter().zip(widths).map(|(g, w)| self.way(side, g) * w).sum();
            let lap = ((along + sum) / self.turn).round();
            lap == 0. || (lap.abs() == 1. && self.goes_on[usize::from(side * lap < 0.)])
        })
    }

    /// Whether the jumps that the file has are those round these sectors.
    fn is_told(&self, side: f64, widths: &[f64], given: &[Option<f64>]) -> bool {
        self.groups.iter().zip(widths).all(|(group, w)| {
            let (seams, others): (Vec<usize>, Vec<usize>) = group.iter().partition(|&&i| self.is_seam(i));
            let jumps = others.iter().map(|&i| given[i]).sum::<Option<f64>>();
            let must = self.way(side, group) * (w - self.turn * seams.len() as f64);
            // A file is free to begin its curves where it likes: only nothing or a whole turn says something.
            self.is_near(must) && jumps.is_some_and(|jumps| (jumps - must).abs() < SAME_DIRECTION * self.turn)
        })
    }

    /// From edge to edge, as it has to be round these sectors.
    fn jumps(&self, side: f64, widths: &[f64]) -> Vec<f64> {
        let turn = self.turn;
        let mut must: Vec<f64> = (0..self.edges.len()).map(|i| rest(self.jump(i), turn)).collect();
        for (group, width) in self.groups.iter().zip(widths) {
            let way = self.way(side, group);
            for &i in group {
                must[i] = if self.is_seam(i) { must[i] + way * turn } else { way * (way * self.jump(i)).rem_euclid(turn) };
            }
            // Edges need not come in the order in which they lie round the pole. All together go round as far as the face does.
            let mut order: Vec<usize> = group.iter().copied().filter(|&i| !self.is_seam(i)).collect();
            order.sort_by(|&i, &j| ccmp(must[j].abs(), must[i].abs()));
            let too_far = ((group.iter().map(|&i| way * must[i]).sum::<f64>() - width) / turn).round();
            for &i in order.iter().take(too_far.max(0.) as usize) {
                must[i] -= way * turn;
            }
            if let (true, Some(&i)) = (too_far < 0., order.last()) {
                must[i] -= too_far * way * turn;
            }
        }
        must
    }
}

/// Turns the wire of a face on a turned surface round at the poles to the side on which its face is. `true`: it went the
/// other way. Into `long` come the edges before and after a pole at which it still does: the edge without length between
/// them has to go the long way round.
///
/// The face lies to the left of the wire, and it goes round each pole from one edge to the next. If there is no face like that,
/// the file says the wrong side: the face lies to the right, and the wire is turned round later.
///
/// `given`: what [`given_jumps`] found. A file is free to begin its curves where it likes. Where it has all of them and nothing
/// or a whole turn lies between them at the poles, they count, not on which side it says that the face is.
pub(crate) fn turn_at_poles(
    edges: &[Edge],
    face: &Face,
    surf: &mut ShapeAnalysisSurface,
    turning: Turning,
    prec: f64,
    given: &[Option<f64>],
    long: &mut Vec<(Edge, Edge)>,
) -> Result<bool> {
    let Some(passes) = Passes::of(edges, face, surf, turning, prec)? else { return Ok(false) };
    let found: Vec<(f64, Vec<f64>)> = [1., -1.].into_iter().filter_map(|side| Some((side, passes.sectors(side)?))).collect();
    let told = found.iter().find(|(side, widths)| passes.is_told(*side, widths, given));
    let Some((side, widths)) = told.or(found.first()) else { return Ok(false) };
    let must = passes.jumps(*side, widths);

    let (nb, turn) = (edges.len(), turning.turn);
    let is_wrong = |i: usize| passes.poles[i] != 0. && (must[i] - passes.jump(i)).abs() > 0.1 * turn;
    if !(0..nb).any(is_wrong) {
        return Ok(false);
    }
    // A wire that goes round does not end where it began: one jump then stays as it is.
    let is_ordinary = |i: usize| {
        passes.poles[i] != 0. && !passes.is_near(passes.jump(i)) && !edges[i].is_partner(&edges[passes.before(i)])
    };
    let first = (0..nb).find(|&i| is_ordinary(i)).or_else(|| (0..nb).find(|&i| is_wrong(i))).unwrap_or(0);
    let (sae, sbe) = (ShapeAnalysisEdge::new(), ShapeBuildEdge);
    let (mut by, mut any) = (0., false);
    let mut turned = vec![0.; nb];
    for i in (first + 1..nb).chain(0..first) {
        by += must[i] - passes.jump(i);
        let turns = (by / turn).round() * turn;
        if turns != 0. {
            if let (Some(c), _, _) = sae.pcurve_face(&edges[i], face, true) {
                let (du, dv) = turning.round(turns);
                sbe.replace_pcurve(&edges[i], shifted(&c, du, dv)?, face);
                update_edge_uv_points(&edges[i], face)?;
                turned[i] = turns;
                any = true;
            }
        }
    }
    let stays = |&i: &usize| passes.poles[i] != 0. && (must[i] - passes.jump(i) - turned[i] + turned[passes.before(i)]).abs() > 0.1 * turn;
    long.extend((0..nb).filter(stays).map(|i| (edges[passes.before(i)].clone(), edges[i].clone())));
    Ok(any)
}

/// How far round it is from the end of the edge before to the beginning of each edge, if both had their curve on the surface
/// before the healing.
pub(crate) fn given_jumps(edges: &[Edge], face: &Face, turning: Turning, is_given: impl Fn(&Edge) -> bool) -> Result<Vec<Option<f64>>> {
    let sae = ShapeAnalysisEdge::new();
    let mut ends = Vec::with_capacity(edges.len());
    for e in edges {
        ends.push(match sae.pcurve_face(e, face, true) {
            (Some(c), a, b) if is_given(e) => Some((turning.at(&c.value(a)?).0, turning.at(&c.value(b)?).0)),
            _ => None,
        });
    }
    let before = ends.iter().cycle().skip(edges.len().saturating_sub(1));
    Ok(ends.iter().zip(before).map(|(e, b)| Some(e.as_ref()?.0 - b.as_ref()?.1)).collect())
}

#[cfg(test)]
mod tests {
    use super::sector_widths;

    #[test]
    fn sectors_of_faces_at_a_pole() {
        let turn = 8.;
        let widths = |borders: &[(f64, bool)], seams: &[f64]| sector_widths(borders.to_vec(), seams, turn);
        // All round, with or without a seam. From 1 to 4, and what is left of that, over the place where the turn ends.
        assert_eq!(widths(&[], &[3.]), [8.]);
        assert_eq!(widths(&[(1., true), (4., false)], &[]), [3.]);
        assert_eq!(widths(&[(4., true), (1., false)], &[]), [5.]);
        // Whole turns make no difference.
        assert_eq!(widths(&[(4. - 16., true), (1. + 8., false)], &[]), [5.]);
        // A seam has the face on both sides.
        assert_eq!(widths(&[(4., true), (1., false)], &[0.]), [5.]);
        assert!(widths(&[(1., true), (4., false)], &[6.]).is_empty());
        // Two sectors. No face begins twice and does not end between.
        assert_eq!(widths(&[(1., true), (5., true), (2., false), (7., false)], &[]), [3.]);
        assert!(widths(&[(1., true), (2., true), (5., false), (7., false)], &[]).is_empty());
        // Where two borders touch there is nothing between them, or all the rest.
        assert_eq!(widths(&[(3., true), (3., false)], &[]), [0., 8.]);
    }
}
