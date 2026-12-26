//! Where a line crosses a face.

use std::sync::OnceLock;

use occt_bnd::{brep_bnd_lib, BndBox};
use occt_geom::geom2d::GeomCurve2d;
use occt_gp::Lin;
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Explorer, Face, Orientation, ShapeEnum, Vertex};

use super::body::{Body, Node, Part, Piece, Sheet};
use super::geometry::At;
use super::vec3::{cross, dot, length, sub, times, V};
use crate::Result;

/// A face to be crossed by many lines. (Its surface as far as the outline goes: what is cut out of that counts as well,
/// for only the caller knows how near an edge is still on the face.)
pub struct Crosser {
    face: Face,
    part: Part,
    /// Where the surface is drawn together into a corner: the corner, and how far off the surface ends there. A line may
    /// pass between the two.
    tips: OnceLock<Vec<(V, f64)>>,
}

/// A part of a line, with two directions square to it.
#[derive(Clone, Copy, Debug)]
pub struct Line {
    from: V,
    way: V,
    aside: [V; 2],
    /// From where to where (mm).
    reach: [f64; 2],
}

#[derive(Clone, Copy, Debug)]
pub struct Crossing {
    /// Along the line (mm).
    pub at: f64,
    /// On the surface.
    pub parameters: At,
}

/// What a line does at a face.
#[derive(Clone, Debug)]
pub enum Met {
    /// It goes through at these places, in no order.
    Crosses(Vec<Crossing>),
    /// It touches the face or runs along it, so that nobody can say how often it goes through. One that runs this far (mm)
    /// beside it may be told.
    Touches(f64),
}

/// A piece smaller than this (mm) that may still be crossed more than once is touched.
const POINT: f64 = 1e-6;
/// How exactly (mm) a crossing lies on the line.
const ON_THE_LINE: f64 = 1e-10;
/// Two crossings nearer to each other than this (mm) are one, found from two pieces.
const SAME: f64 = 1e-7;
/// So many pieces are looked at for one line.
const MOST: usize = 20_000;

impl Line {
    /// `l` between two of its parameters.
    pub fn new(l: &Lin, reach: [f64; 2]) -> Line {
        let (p, d) = (l.location(), l.direction());
        Line { reach, ..Line::from([p.x(), p.y(), p.z()], [d.x(), d.y(), d.z()]) }
    }

    /// All that lies ahead of `from`.
    fn from(from: V, way: V) -> Line {
        // Square to the axis that it is farthest from.
        let k = (0..3).min_by(|&i, &j| way[i].abs().total_cmp(&way[j].abs())).unwrap_or(0);
        let way = times(way, 1.0 / length(way));
        let mut other = [0.0; 3];
        other[k] = 1.0;
        let a = cross(way, other);
        let a = times(a, 1.0 / length(a));
        Line { from, way, aside: [a, cross(way, a)], reach: [0.0, f64::INFINITY] }
    }

    /// How far a way leads aside.
    fn aside(&self, v: V) -> [f64; 2] {
        self.aside.map(|a| dot(a, v))
    }
}

impl Crosser {
    pub fn new(face: &Face) -> Result<Crosser> {
        Ok(Crosser { face: face.clone(), part: Part::without_outline(face)?, tips: OnceLock::new() })
    }

    /// A box that holds the face.
    pub fn around(&self) -> BndBox {
        let mut around = BndBox::default();
        match brep_bnd_lib::add(self.face.as_shape(), &mut around, false) {
            Ok(()) => around,
            Err(_) => BndBox::default(),
        }
    }

    fn tips(&self) -> Result<&[(V, f64)]> {
        if let Some(tips) = self.tips.get() {
            return Ok(tips);
        }
        let _aside = occt_parallel::work::Aside::begin();
        let mut tips = Vec::new();
        for e in Explorer::find(self.face.as_shape(), ShapeEnum::Edge) {
            let e = Edge::from_shape_unchecked(e);
            if !bt::degenerated(&e) {
                continue;
            }
            let (Some(border), from, to, _) = bt::curve_on_surface(&e, &self.face) else { continue };
            let Some(sheet) = self.part.sheets(0)?.first() else { continue };
            for v in Explorer::find(e.as_shape(), ShapeEnum::Vertex).take(1) {
                let p = bt::pnt(&Vertex::from_shape_unchecked(v));
                let corner = [p.x(), p.y(), p.z()];
                let mut off: f64 = 0.0;
                for k in 0..=8 {
                    let at = border.d0(from + (to - from) * k as f64 / 8.0)?;
                    off = off.max(length(sub(sheet.geometry.jet([at.x(), at.y()])?.p, corner)));
                }
                if off > SAME {
                    tips.push((corner, off));
                }
            }
        }
        Ok(self.tips.get_or_init(|| tips))
    }

    /// Where `line` goes through the surface.
    pub fn crossings(&self, line: &Line) -> Result<Met> {
        for (corner, off) in self.tips()? {
            let out = sub(*corner, line.from);
            let [x, y] = line.aside(out);
            let at = dot(line.way, out);
            if x.hypot(y) <= 1.5 * off && at >= line.reach[0] - off && at <= line.reach[1] + off {
                return Ok(Met::Touches(3.0 * off));
            }
        }
        let mut found: Vec<Crossing> = Vec::new();
        let mut open: Vec<&Node> = self.part.pieces(0)?.iter().collect();
        let mut looks = 0;
        while let Some(node) = open.pop() {
            occt_parallel::tick();
            looks += 1;
            if misses(node, line) {
                continue;
            }
            let (Some(piece), Some(sheet)) = (node.piece(), node.piece().and_then(|p| self.part.sheet(p))) else {
                open.extend(self.part.below(node, 0)?);
                continue;
            };
            if once_at_most(node, piece, line) {
                match settle(sheet, piece, line)? {
                    Settled::At(crossing) => {
                        let same = |c: &Crossing| (c.at - crossing.at).abs() < SAME;
                        if crossing.at >= line.reach[0] && crossing.at <= line.reach[1] && !found.iter().any(same) {
                            found.push(crossing);
                        }
                        continue;
                    }
                    Settled::Beside => continue,
                    Settled::Unknown => {}
                }
            }
            // (Where two parts of a spline meet with one normal nothing is touched: the parts themselves tell the crossing.)
            if node.reach < POINT && !self.part.bends_at(sheet, piece.middle)? {
                continue;
            }
            if node.reach < POINT || looks > MOST {
                return Ok(Met::Touches(2.0 * POINT));
            }
            let across = piece.across(node, false);
            open.extend(self.part.below(node, across)?);
        }
        Ok(Met::Crosses(found))
    }
}

impl Body {
    /// Whether `p`, which is on none of its faces, lies in the solid that this is. Nothing where no line from there tells: all
    /// pass too near an edge, or the faces that a line meets do not turn in and out one after the other.
    pub fn holds(&self, p: V) -> Result<Option<bool>> {
        // (None of them stands square on what is usual in a part.)
        const WAYS: [V; 6] = [
            [0.5377, 0.6213, 0.5701],
            [-0.7031, 0.3391, 0.6205],
            [0.2113, -0.8931, 0.3971],
            [-0.4423, -0.5219, -0.7294],
            [0.8327, -0.2741, -0.4811],
            [-0.1409, 0.7703, -0.6219],
        ];
        for way in WAYS {
            let line = Line::from(p, way);
            let Some(mut met) = self.met(&line)? else { continue };
            met.sort_by(|a, b| a.0.total_cmp(&b.0));
            // From inside the line goes out first, then in and out again.
            let inside = met.len() % 2 == 1;
            let turns = met.iter().rev().enumerate().all(|(k, (_, out))| *out == (k % 2 == 0));
            if turns {
                return Ok(Some(inside));
            }
        }
        Ok(None)
    }

    /// Where the line goes through its faces, and whether it goes out there. Nothing where that is not certain.
    fn met(&self, line: &Line) -> Result<Option<Vec<(f64, bool)>>> {
        let mut met = Vec::new();
        let mut open: Vec<&Node> = self.root().into_iter().collect();
        let mut looks = 0;
        while let Some(node) = open.pop() {
            occt_parallel::tick();
            if self.part_of(node).is_some_and(|part| part.parameters < 2) || misses(node, line) {
                continue;
            }
            let (Some(piece), Some(part)) = (node.piece(), self.part_of(node)) else {
                open.extend(self.below(node, 0)?);
                continue;
            };
            let Some(sheet) = part.sheet(piece).filter(|sheet| sheet.geometry.parameters() == 2) else { continue };
            if once_at_most(node, piece, line) {
                match settle(sheet, piece, line)? {
                    Settled::At(crossing) => {
                        let Some(on_face) = part.is_clear(sheet, crossing.parameters, CLEAR)? else { return Ok(None) };
                        // (On the border of two pieces it is found from both.)
                        let again = |(at, _): &(f64, bool)| (at - crossing.at).abs() < SAME;
                        if !on_face || crossing.at < 0.0 || met.iter().any(again) {
                            continue;
                        }
                        let jet = sheet.geometry.jet(crossing.parameters)?;
                        let turned = part.shape.orientation() == Orientation::Reversed;
                        let out = dot(cross(jet.d[0], jet.d[1]), line.way) > 0.0;
                        met.push((crossing.at, out != turned));
                        continue;
                    }
                    Settled::Beside => continue,
                    Settled::Unknown => {}
                }
            }
            looks += 1;
            if node.reach < POINT || looks > MOST {
                return Ok(None);
            }
            let across = piece.across(node, false);
            open.extend(self.below(node, across)?);
        }
        Ok(Some(met))
    }
}

/// A crossing nearer to an edge than this (mm) may belong to the face behind it.
const CLEAR: f64 = 1e-5;

/// Whether the line passes a piece for certain.
fn misses(node: &Node, line: &Line) -> bool {
    let out = sub(node.centre, line.from);
    let axes = &node.axes[..node.count];
    // Along the line it lies outside of the part that is asked for.
    let spread: f64 = axes.iter().map(|a| dot(line.way, *a).abs()).sum::<f64>() + node.off;
    let at = dot(line.way, out);
    if at + spread < line.reach[0] || at - spread > line.reach[1] {
        return true;
    }
    // Seen along the line it is a point, and the piece a parallelogram with a margin.
    let middle = line.aside(out);
    let sides: [[f64; 2]; 3] = [0, 1, 2].map(|k| axes.get(k).map_or([0.0; 2], |a| line.aside(*a)));
    let clear = |n: [f64; 2]| {
        let size = n[0].hypot(n[1]);
        let over = |v: [f64; 2]| (n[0] * v[0] + n[1] * v[1]).abs();
        size > 0.0 && over(middle) > sides.iter().map(|s| over(*s)).sum::<f64>() + (node.off + 1e-12) * size
    };
    clear(middle) || sides.iter().any(|s| clear([-s[1], s[0]]))
}

/// Whether no two places of the piece can lie on one line of this direction: its derivatives, seen along the line, turn too
/// little.
fn once_at_most(node: &Node, piece: &Piece, line: &Line) -> bool {
    let sides = [0, 1].map(|k| line.aside(node.axes[k]));
    let size = sides.map(|s| s[0].hypot(s[1]));
    if size[0] <= 0.0 || size[1] <= 0.0 {
        return false;
    }
    let turn = (piece.bend.turn(0) / size[0]).hypot(piece.bend.turn(1) / size[1]);
    // The least that a way of length 1 in both parameters leads aside.
    let cos = (sides[0][0] * sides[1][0] + sides[0][1] * sides[1][1]) / (size[0] * size[1]);
    let least = (1.0 - cos.abs()).max(0.0).sqrt();
    least > 1.5 * turn + 1e-9
}

enum Settled {
    At(Crossing),
    /// The crossing lies outside of the piece.
    Beside,
    Unknown,
}

/// The crossing of a piece that has one at most.
fn settle(sheet: &Sheet, piece: &Piece, line: &Line) -> Result<Settled> {
    let mut s = [0.0f64; 2];
    let mut last = f64::INFINITY;
    for _ in 0..30 {
        let at = [0, 1].map(|i| piece.middle[i] + s[i] * piece.half[i]);
        let jet = sheet.geometry.jet(at)?;
        let out = sub(jet.p, line.from);
        let off = line.aside(out);
        let far = off[0].hypot(off[1]);
        // (On to the last digit: a point of the face itself is to be told as one.)
        if far == 0.0 || (far <= ON_THE_LINE && far >= 0.5 * last) {
            if s.iter().any(|s| s.abs() > 1.0 + 1e-6) {
                return Ok(Settled::Beside);
            }
            // (Where the piece ends at the border of the face the crossing lies on that, not a last digit beside it.)
            let parameters = [0, 1].map(|i| piece.middle[i] + s[i].clamp(-1.0, 1.0) * piece.half[i]);
            return Ok(Settled::At(Crossing { at: dot(line.way, out), parameters }));
        }
        last = far;
        let [u, v] = [0, 1].map(|i| line.aside(jet.d[i]).map(|x| x * piece.half[i]));
        let area = u[0] * v[1] - u[1] * v[0];
        if area.abs() < 1e-300 {
            return Ok(Settled::Unknown);
        }
        let step = [(off[1] * v[0] - off[0] * v[1]) / area, (off[0] * u[1] - off[1] * u[0]) / area];
        for i in 0..2 {
            s[i] += step[i];
        }
        // (Far outside nobody knows how the surface turns.)
        if s.iter().any(|x| x.is_nan() || x.abs() > 2.0) {
            return Ok(Settled::Unknown);
        }
    }
    Ok(Settled::Unknown)
}
