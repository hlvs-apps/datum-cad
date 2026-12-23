//! The little plane geometry a sheet is laid out with, mm.

pub(super) type Point = (f64, f64);
pub(super) type Line = [Point; 2];

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Rect {
    pub x: f64,
    pub y: f64,
    pub w: f64,
    pub h: f64,
}

impl Rect {
    /// Larger by so much on every side, or smaller.
    pub fn grown(self, by: f64) -> Rect {
        Rect {
            x: self.x - by,
            y: self.y - by,
            w: self.w + 2.0 * by,
            h: self.h + 2.0 * by,
        }
    }

    pub fn contains(&self, (x, y): Point) -> bool {
        (self.x..=self.x + self.w).contains(&x) && (self.y..=self.y + self.h).contains(&y)
    }

    fn corners(&self) -> [Point; 4] {
        let (right, below) = (self.x + self.w, self.y + self.h);
        [
            (self.x, self.y),
            (right, self.y),
            (right, below),
            (self.x, below),
        ]
    }

    fn overlaps(&self, other: &Rect) -> bool {
        self.x <= other.x + other.w
            && other.x <= self.x + self.w
            && self.y <= other.y + other.h
            && other.y <= self.y + self.h
    }
}

/// The room a body takes on the paper: the convex hull of its lines.
#[derive(Clone, Debug)]
pub(super) struct Outline {
    /// Round it once; one point or two for a body without an area.
    points: Vec<Point>,
    pub around: Rect,
}

impl Outline {
    /// `None` without a point.
    pub fn of(points: impl IntoIterator<Item = Point>) -> Option<Outline> {
        let mut points: Vec<Point> = points.into_iter().collect();
        points.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        points.dedup();
        let half = |points: &mut dyn Iterator<Item = &Point>| {
            let mut out: Vec<Point> = Vec::new();
            for &p in points {
                while let [.., a, b] = out[..] {
                    if turn(a, b, p) > 0.0 {
                        break;
                    }
                    out.pop();
                }
                out.push(p);
            }
            out.pop();
            out
        };
        let mut hull = half(&mut points.iter());
        hull.extend(half(&mut points.iter().rev()));
        if hull.is_empty() {
            hull = points;
        }
        Some(Outline {
            around: around(&hull)?,
            points: hull,
        })
    }

    /// Every point of it somewhere else.
    pub fn map(&self, to: impl Fn(Point) -> Point) -> Option<Outline> {
        Outline::of(self.points.iter().map(|p| to(*p)))
    }

    fn edges(&self) -> impl Iterator<Item = Line> + '_ {
        let next = self.points.iter().cycle().skip(1);
        self.points.iter().zip(next).map(|(a, b)| [*a, *b])
    }

    /// 0 inside.
    pub fn distance(&self, p: Point) -> f64 {
        let inside = self.points.len() > 2 && {
            let sides = || self.edges().map(|[a, b]| turn(a, b, p));
            sides().all(|t| t >= 0.0) || sides().all(|t| t <= 0.0)
        };
        if inside {
            return 0.0;
        }
        (self.edges().map(|e| distance(p, e))).fold(f64::INFINITY, f64::min)
    }

    /// Whether any of the line is in it.
    pub fn meets(&self, line: Line) -> bool {
        self.around.overlaps(&around_line(line))
            && (self.edges().any(|e| cross(e, line)) || self.distance(line[0]) == 0.0)
    }

    pub fn meets_rect(&self, rect: &Rect) -> bool {
        self.around.overlaps(rect)
            && (self.points.iter().any(|p| rect.contains(*p))
                || self.distance((rect.x, rect.y)) == 0.0
                || self.edges().any(|e| line_meets_rect(e, rect)))
    }
}

pub(super) fn line_meets_rect(line: Line, rect: &Rect) -> bool {
    let [a, b, c, d] = rect.corners();
    rect.contains(line[0])
        || [[a, b], [b, c], [c, d], [d, a]]
            .iter()
            .any(|e| cross(*e, line))
}

/// The box around the points.
pub(super) fn around(points: &[Point]) -> Option<Rect> {
    let first = *points.first()?;
    let (min, max) = points.iter().fold((first, first), |(min, max), p| {
        (
            (min.0.min(p.0), min.1.min(p.1)),
            (max.0.max(p.0), max.1.max(p.1)),
        )
    });
    Some(Rect {
        x: min.0,
        y: min.1,
        w: max.0 - min.0,
        h: max.1 - min.1,
    })
}

fn around_line([a, b]: Line) -> Rect {
    Rect {
        x: a.0.min(b.0),
        y: a.1.min(b.1),
        w: (a.0 - b.0).abs(),
        h: (a.1 - b.1).abs(),
    }
}

/// Twice the area of the triangle: which way one turns at `b` from `a` to `c`.
fn turn(a: Point, b: Point, c: Point) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

/// Whether the two lines cross; not when one only ends on the other.
pub(super) fn cross([a, b]: Line, [c, d]: Line) -> bool {
    turn(a, b, c) * turn(a, b, d) < 0.0 && turn(c, d, a) * turn(c, d, b) < 0.0
}

pub(super) fn length([a, b]: Line) -> f64 {
    (b.0 - a.0).hypot(b.1 - a.1)
}

/// The point at the share `t` of a line.
pub(super) fn along([a, b]: Line, t: f64) -> Point {
    (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1))
}

/// From a point to a line.
pub(super) fn distance(p: Point, line: Line) -> f64 {
    let [a, b] = line;
    let along_it = (p.0 - a.0) * (b.0 - a.0) + (p.1 - a.1) * (b.1 - a.1);
    let square = length(line).powi(2);
    let t = if square > 0.0 { along_it / square } else { 0.0 };
    length([p, along(line, t.clamp(0.0, 1.0))])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_outline_knows_what_is_in_it() {
        let points = [
            (0.0, 0.0),
            (5.0, 5.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (0.0, 10.0),
        ];
        let square = Outline::of(points).unwrap();
        assert_eq!(square.points.len(), 4);
        assert_eq!(square.distance((5.0, 5.0)), 0.0);
        assert_eq!(square.distance((13.0, 14.0)), 5.0);
        assert!(square.meets([(-5.0, 5.0), (15.0, 5.0)]));
        assert!(square.meets([(4.0, 5.0), (6.0, 5.0)]));
        assert!(!square.meets([(-5.0, 5.0), (5.0, 16.0)]));
        let rect = |x, y, w, h| Rect { x, y, w, h };
        assert!(square.meets_rect(&rect(-5.0, 4.0, 30.0, 2.0)));
        assert!(square.meets_rect(&rect(4.0, 4.0, 1.0, 1.0)));
        assert!(square.meets_rect(&rect(-5.0, -5.0, 30.0, 30.0)));
        assert!(!square.meets_rect(&rect(11.0, 0.0, 5.0, 5.0)));

        let line = Outline::of([(0.0, 0.0), (10.0, 0.0)]).unwrap();
        assert_eq!(line.distance((5.0, 3.0)), 3.0);
        assert_eq!(Outline::of([(1.0, 1.0)]).unwrap().distance((1.0, 3.0)), 2.0);
        assert!(Outline::of([]).is_none());
    }
}
