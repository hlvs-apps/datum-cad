// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! MAT2d_MiniPath with MAT2d_Connexion: the shortest connections that join all lines of a figure, as a tree, and the
//! walk round it.

use std::collections::BTreeMap;

use occt_extrema2::ext_cc2d::ExtCC2d;
use occt_extrema2::ext_pc2d::ExtPC2d;
use occt_geom::Geom2dAdaptorCurve;
use occt_gp::{Pnt2d, Vec2d};

use super::Geometry;
use crate::bisector::Rules;
use crate::{Error, Result};

/// MAT2d_Connexion: a segment from an item of one line to an item of another.
#[derive(Clone, Copy, Debug, Default)]
pub struct Connexion {
    pub first_line: i32,
    pub second_line: i32,
    pub item_on_first: i32,
    pub item_on_second: i32,
    pub distance: f64,
    pub parameter_on_first: f64,
    pub parameter_on_second: f64,
    pub point_on_first: Pnt2d,
    pub point_on_second: Pnt2d,
}

impl Connexion {
    pub fn reversed(&self) -> Connexion {
        Connexion {
            first_line: self.second_line,
            second_line: self.first_line,
            item_on_first: self.item_on_second,
            item_on_second: self.item_on_first,
            distance: self.distance,
            parameter_on_first: self.parameter_on_second,
            parameter_on_second: self.parameter_on_first,
            point_on_first: self.point_on_second,
            point_on_second: self.point_on_first,
        }
    }

    /// IsAfter: this one starts behind `c2` on their first line; with equal starts the turn decides.
    pub fn is_after(&self, c2: &Connexion, sense: f64) -> bool {
        if self.first_line != c2.first_line {
            return false;
        }
        if self.item_on_first != c2.item_on_first {
            return self.item_on_first > c2.item_on_first;
        }
        if self.parameter_on_first > c2.parameter_on_first {
            return true;
        }
        if self.parameter_on_first == c2.parameter_on_first {
            let vect1 = Vec2d::from_points(&c2.point_on_first, &c2.point_on_second);
            let vect2 = Vec2d::from_points(&self.point_on_first, &self.point_on_second);
            return vect1.crossed(&vect2) * sense > 0.;
        }
        false
    }
}

/// The index of a connection in [`MiniPath::pool`]: the tree and the table of fathers share them.
pub type ConnexionId = usize;

/// MAT2d_MiniPath
#[derive(Clone, Debug)]
pub struct MiniPath {
    /// The connections that handles point at in OCCT.
    pub pool: Vec<Connexion>,
    connexions: BTreeMap<i32, Vec<ConnexionId>>,
    father: BTreeMap<i32, ConnexionId>,
    path: Vec<Connexion>,
    direction: f64,
    ind_start: i32,
}

const NO_LINE: Error = Error::NoSuchObject("MAT2d_MiniPath: no connexion of the line");

impl MiniPath {
    /// Perform(Figure, IndStart, Sense): the tree from the line `ind_start` on.
    pub fn new(figure: &[Vec<Geometry>], ind_start: i32, sense: bool, rules: Rules) -> Result<MiniPath> {
        let nb_lines = figure.len();
        let mut m = MiniPath {
            pool: Vec::new(),
            connexions: BTreeMap::new(),
            father: BTreeMap::new(),
            path: Vec::new(),
            direction: if sense { -1. } else { 1. },
            ind_start,
        };
        // The shortest connection of every two lines.
        let mut table = vec![vec![Connexion::default(); nb_lines]; nb_lines];
        for i in 0..nb_lines {
            for j in i + 1..nb_lines {
                table[i][j] = minimum_l1_l2(figure, i, j)?;
                table[j][i] = table[i][j].reversed();
            }
        }

        // The nearest line outside the set joins it until none is left.
        let mut set1 = vec![ind_start];
        let mut set2: Vec<i32> = (1..=nb_lines as i32).filter(|&i| i != ind_start).collect();
        while !set2.is_empty() {
            occt_parallel::tick();
            let mut dist = f64::MAX;
            let mut best: Option<(usize, Connexion)> = None;
            for &line1 in &set1 {
                for (j, &line2) in set2.iter().enumerate() {
                    let c = &table[line1 as usize - 1][line2 as usize - 1];
                    if c.distance < dist {
                        dist = c.distance;
                        best = Some((j, *c));
                    }
                }
            }
            let (mut j, mut c) = best.ok_or(Error::Failure("MAT2d_MiniPath: a line without a distance"))?;
            if c.item_on_first == 0 && rules == Rules::Repaired {
                // Nothing but parallel curves between the two sets. OCCT leaves these out, and goes on with an empty
                // connection.
                let mut nearest = f64::MAX;
                for &line1 in &set1 {
                    for (k, &line2) in set2.iter().enumerate() {
                        if let Some(p) = parallel_l1_l2(figure, line1 as usize - 1, line2 as usize - 1)? {
                            if p.distance < nearest {
                                nearest = p.distance;
                                (j, c) = (k, p);
                            }
                        }
                    }
                }
            }
            set1.push(set2.remove(j));
            m.append(c);
        }
        m.run_on_connexions()?;
        Ok(m)
    }

    /// Append: the connection takes its place among those of its first line.
    fn append(&mut self, c: Connexion) {
        self.pool.push(c);
        let id = self.pool.len() - 1;
        let (pool, direction) = (&self.pool, self.direction);
        let seq = self.connexions.entry(c.first_line).or_default();
        let after = seq.iter().position(|&i| pool[i].is_after(&c, direction)).unwrap_or(seq.len());
        seq.insert(after, id);
        self.father.insert(c.second_line, id);
    }

    /// Path(): the walk round the tree.
    pub fn path(&self) -> &[Connexion] {
        &self.path
    }
    /// ConnexionsFrom(i); None where IsConnexionsFrom is false.
    pub fn connexions_from(&self, line: i32) -> Option<&Vec<ConnexionId>> {
        self.connexions.get(&line)
    }
    pub fn set_connexions_from(&mut self, line: i32, c: Vec<ConnexionId>) {
        self.connexions.insert(line, c);
    }
    pub fn is_root(&self, line: i32) -> bool {
        line == self.ind_start
    }
    /// Father(ILine): the connection that arrives at the line.
    pub fn father(&self, line: i32) -> Result<ConnexionId> {
        self.father.get(&line).copied().ok_or(NO_LINE)
    }

    /// RunOnConnexions: fills the path from the tree.
    pub fn run_on_connexions(&mut self) -> Result<()> {
        let mut path = Vec::new();
        for &id in self.connexions.get(&self.ind_start).ok_or(NO_LINE)? {
            let c = self.pool[id];
            path.push(c);
            self.explo_sons(&mut path, &c, 0)?;
            path.push(c.reversed());
        }
        self.path = path;
        Ok(())
    }

    /// ExploSons: the connections of the line a connection arrives at, from there on round the line.
    fn explo_sons(&self, result: &mut Vec<Connexion>, c_ref: &Connexion, depth: usize) -> Result<()> {
        if depth > self.pool.len() {
            return Err(Error::Failure("MAT2d_MiniPath: the connexions are no tree"));
        }
        let Some(sons) = self.connexions.get(&c_ref.second_line) else { return Ok(()) };
        let crr = c_ref.reversed();
        for &id in sons {
            let c = self.pool[id];
            if c.is_after(&crr, self.direction) {
                result.push(c);
                self.explo_sons(result, &c, depth + 1)?;
                result.push(c.reversed());
            }
        }
        for &id in sons {
            let c = self.pool[id];
            if c.is_after(&crr, self.direction) {
                break;
            }
            result.push(c);
            self.explo_sons(result, &c, depth + 1)?;
            result.push(c.reversed());
        }
        Ok(())
    }
}

/// The tolerance that Extrema_ExtPC2d and Extrema_ExtCC2d have by default.
const TOL_F: f64 = 1.0e-10;

/// MinimumL1L2: the shortest connection of two lines (indices from 0).
fn minimum_l1_l2(figure: &[Vec<Geometry>], il1: usize, il2: usize) -> Result<Connexion> {
    let mut best = Connexion {
        first_line: il1 as i32 + 1,
        second_line: il2 as i32 + 1,
        ..Connexion::default()
    };
    let mut dist = f64::MAX;
    let mut take = |d: f64, items: (usize, usize), params: (f64, f64), points: (Pnt2d, Pnt2d)| {
        dist = d;
        best.item_on_first = items.0 as i32 + 1;
        best.item_on_second = items.1 as i32 + 1;
        (best.parameter_on_first, best.parameter_on_second) = params;
        (best.point_on_first, best.point_on_second) = points;
    };
    let mut dist_2 = f64::MAX;
    for (ic1, g1) in figure[il1].iter().enumerate() {
        for (ic2, g2) in figure[il2].iter().enumerate() {
            let items = (ic1, ic2);
            match (g1, g2) {
                (Geometry::Point(p1), Geometry::Point(p2)) => {
                    let d = p1.square_distance(p2);
                    if d <= dist_2 {
                        dist_2 = d;
                        take(d, items, (0., 0.), (*p1, *p2));
                    }
                }
                (Geometry::Point(p), Geometry::Curve(c)) | (Geometry::Curve(c), Geometry::Point(p)) => {
                    let a = Geom2dAdaptorCurve::new(c)?;
                    let ext = ExtPC2d::new(p, &a, TOL_F)?;
                    if ext.is_done() {
                        for i in 1..=ext.nb_ext()? {
                            let d = ext.square_distance(i)?;
                            if d < dist_2 {
                                dist_2 = d;
                                let pc = ext.point(i)?;
                                if g1.is_point() {
                                    take(d, items, (0., pc.parameter()), (*p, pc.value()));
                                } else {
                                    take(d, items, (pc.parameter(), 0.), (pc.value(), *p));
                                }
                            }
                        }
                    }
                }
                (Geometry::Curve(c1), Geometry::Curve(c2)) => {
                    let a1 = Geom2dAdaptorCurve::new(c1)?;
                    let a2 = Geom2dAdaptorCurve::new(c2)?;
                    let ext = ExtCC2d::new(&a1, &a2, TOL_F, TOL_F)?;
                    if ext.is_done() && !ext.is_parallel()? {
                        for i in 1..=ext.nb_ext()? {
                            let d = ext.square_distance(i)?;
                            if d < dist_2 {
                                dist_2 = d;
                                let (p1, p2) = ext.points(i)?;
                                take(d, items, (p1.parameter(), p2.parameter()), (p1.value(), p2.value()));
                            }
                        }
                    }
                }
            }
        }
    }
    best.distance = dist.sqrt();
    Ok(best)
}

/// The shortest common perpendicular of parallel curves of two lines, at an end of one of them.
fn parallel_l1_l2(figure: &[Vec<Geometry>], il1: usize, il2: usize) -> Result<Option<Connexion>> {
    let mut best: Option<Connexion> = None;
    for (ic1, g1) in figure[il1].iter().enumerate() {
        for (ic2, g2) in figure[il2].iter().enumerate() {
            let (Geometry::Curve(c1), Geometry::Curve(c2)) = (g1, g2) else { continue };
            let (a1, a2) = (Geom2dAdaptorCurve::new(c1)?, Geom2dAdaptorCurve::new(c2)?);
            let ext = ExtCC2d::new(&a1, &a2, TOL_F, TOL_F)?;
            if !ext.is_done() || !ext.is_parallel()? {
                continue;
            }
            for (a, b, swapped) in [(&a1, &a2, false), (&a2, &a1, true)] {
                for u in [a.first_parameter(), a.last_parameter()] {
                    let p = a.d0(u)?;
                    let ext = ExtPC2d::new(&p, b, TOL_F)?;
                    if !ext.is_done() {
                        continue;
                    }
                    for i in 1..=ext.nb_ext()? {
                        let q = ext.point(i)?;
                        let distance = ext.square_distance(i)?.sqrt();
                        if best.as_ref().is_some_and(|c| c.distance <= distance) {
                            continue;
                        }
                        let c = Connexion {
                            first_line: il1 as i32 + 1,
                            second_line: il2 as i32 + 1,
                            item_on_first: ic1 as i32 + 1,
                            item_on_second: ic2 as i32 + 1,
                            distance,
                            parameter_on_first: u,
                            parameter_on_second: q.parameter(),
                            point_on_first: p,
                            point_on_second: q.value(),
                        };
                        best = Some(if swapped {
                            Connexion {
                                parameter_on_first: q.parameter(),
                                parameter_on_second: u,
                                point_on_first: q.value(),
                                point_on_second: p,
                                ..c
                            }
                        } else {
                            c
                        });
                    }
                }
            }
        }
    }
    Ok(best)
}
