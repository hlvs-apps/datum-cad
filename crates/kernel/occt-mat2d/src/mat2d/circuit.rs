// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! MAT2d_Circuit: the elements of all contours in one ring. Salient corners get a point element, open lines are walked
//! there and back, and the shortest connections join the contours.

use std::collections::BTreeMap;
use std::sync::Arc;

use occt_geom::geom2d::GeomCurve2d;
use occt_gp::{precision, Dir2d, Vec2d};
use occt_int2d::GInter;

use super::mini_path::{Connexion, ConnexionId, MiniPath};
use super::{at, at_mut, Geometry};
use crate::bisector::{JoinType, Rules};
use crate::offset_adaptor::offset_adaptor;
use crate::{Error, Result};

/// MAT2d_Circuit. Items, lines and curves are counted from 1 as in OCCT.
#[derive(Clone, Debug)]
pub struct Circuit {
    direction: f64,
    geom_elements: Vec<Geometry>,
    connexion_map: BTreeMap<i32, Connexion>,
    link_ref_equi: BTreeMap<(i32, i32), Vec<i32>>,
    lines_length: Vec<i32>,
    join_type: JoinType,
    is_open_result: bool,
}

/// The product and the cosine of the tangents at the end of one curve and the start of the next.
fn cross_prod(g1: &Geometry, g2: &Geometry) -> Result<(f64, f64)> {
    let (c1, c2) = (g1.trimmed()?, g2.trimmed()?);
    let dir1 = Dir2d::from_vec(&c1.dn(c1.last_parameter(), 1)?)?;
    let dir2 = Dir2d::from_vec(&c2.dn(c2.first_parameter(), 1)?)?;
    Ok((dir1.crossed(&dir2), dir1.dot(&dir2)))
}

/// Side: the side of the line its connection leaves to, 1 or -1.
fn side(c1: &Connexion, line: &[Geometry]) -> Result<f64> {
    let vect1 = Vec2d::new(
        c1.point_on_second.x() - c1.point_on_first.x(),
        c1.point_on_second.y() - c1.point_on_first.y(),
    );
    let curve = at(line, c1.item_on_first)?.trimmed()?;
    let vect2 = curve.dn(c1.parameter_on_first, 1)?;
    Ok(if vect1.crossed(&vect2) > 0. { -1. } else { 1. })
}

/// Inserts a copy of the item at `i` behind `after` and removes the item at `i` (both from 1 on).
fn move_behind(v: &mut Vec<ConnexionId>, i: usize, after: usize) {
    let c = v[i - 1];
    v.insert(after, c);
    v.remove(i - 1);
}

impl Circuit {
    /// Perform(FigItem, IsClosed, IndRefLine, Trigo). `trigo`: the map is computed on the left of the lines.
    pub fn new(
        join_type: JoinType,
        is_open_result: bool,
        mut fig: Vec<Vec<Geometry>>,
        is_closed: &[bool],
        ind_ref_line: i32,
        trigo: bool,
        rules: Rules,
    ) -> Result<Circuit> {
        let mut c = Circuit {
            direction: if trigo { 1. } else { -1. },
            geom_elements: Vec::new(),
            connexion_map: BTreeMap::new(),
            link_ref_equi: BTreeMap::new(),
            lines_length: Vec::new(),
            join_type,
            is_open_result,
        };
        const EMPTY: Error = Error::NoSuchObject("MAT2d_Circuit: a line without curves");

        let mut open = Vec::with_capacity(fig.len());
        for (i, line) in fig.iter().enumerate() {
            let p1 = line.first().ok_or(EMPTY)?.trimmed()?.start_point()?;
            let p2 = line.last().ok_or(EMPTY)?.trimmed()?.end_point()?;
            open.push(!(*at(is_closed, i as i32 + 1)? || p1.is_equal(&p2, precision::confusion())));
        }

        // Points at the salient corners of a closed line, and at the ends and corners of an open one.
        for (line, &is_open) in fig.iter_mut().zip(&open) {
            if is_open {
                init_open(line)?;
            } else {
                c.insert_corner(line)?;
            }
            c.lines_length.push(line.len() as i32);
        }

        if fig.len() == 1 {
            if open[0] {
                c.double_line(&mut fig[0], &mut Vec::new(), None, &mut [])?;
                c.lines_length[0] = fig[0].len() as i32;
            }
            c.geom_elements = std::mem::take(&mut fig[0]);
            let nb = c.geom_elements.len() as i32;
            c.update_link(1, 1, 1, nb);
            c.lines_length.push(nb);
            return Ok(c);
        }

        // Several lines: the connections that join them.
        let mut road = MiniPath::new(&fig, ind_ref_line, trigo, rules)?;
        for (i, line) in fig.iter_mut().enumerate() {
            if open[i] {
                let index = i as i32 + 1;
                let father = if road.is_root(index) { None } else { Some(road.father(index)?) };
                let from = road.connexions_from(index).cloned();
                let has_from = from.is_some();
                let mut from = from.unwrap_or_default();
                c.double_line(line, &mut from, father, &mut road.pool)?;
                if has_from {
                    road.set_connexions_from(index, from);
                }
                c.lines_length[i] = line.len() as i32;
            }
        }
        // The path again, as doubling the lines moved the connections.
        road.run_on_connexions()?;
        c.construct_circuit(&fig, ind_ref_line, &road)?;
        Ok(c)
    }

    /// IsSharpCorner: the corner between two curves is salient, seen from the side of the map.
    fn is_sharp_corner(&self, g1: &Geometry, g2: &Geometry, direction: f64) -> Result<bool> {
        let (mut pro_vec, mut dot_prod) = cross_prod(g1, g2)?;
        const DU: f64 = precision::confusion();
        const TOL_ANG: f64 = 1.0e-8;
        let (c1, c2) = (g1.trimmed()?, g2.trimmed()?);
        let near = |nb_test: i32| -> Result<(f64, f64)> {
            let u1 = c1.last_parameter() - nb_test as f64 * DU;
            let u2 = c2.first_parameter() + nb_test as f64 * DU;
            let dir1 = Dir2d::from_vec(&c1.dn(u1, 1)?)?;
            let dir2 = Dir2d::from_vec(&c2.dn(u2, 1)?)?;
            Ok((dir1.crossed(&dir2), dir1.dot(&dir2)))
        };
        match self.join_type {
            JoinType::Arc => {
                for nb_test in 1..=10 {
                    if pro_vec * direction < -TOL_ANG {
                        return Ok(true);
                    }
                    if pro_vec * direction > TOL_ANG {
                        return Ok(false);
                    }
                    if dot_prod > 0. {
                        return Ok(false);
                    }
                    (pro_vec, dot_prod) = near(nb_test)?;
                }
                // The contour turns back. The corner is salient if the parallels on the side of the map do not cross.
                let tol = precision::confusion();
                let mil_c1 = (c1.last_parameter() + c1.first_parameter()) * 0.5;
                let mil_c2 = (c2.last_parameter() + c2.first_parameter()) * 0.5;
                let p = c1.d0(c1.last_parameter())?;
                let p1 = c1.d0(mil_c1)?;
                let p2 = c2.d0(mil_c2)?;
                let (d1, d2) = (p1.distance(&p), p2.distance(&p));
                let mut d = if d2 < d1 { d2 } else { d1 };
                d /= 10.;
                if direction < 0. {
                    d = -d;
                }
                let oc1 = offset_adaptor(g1.curve()?, d, mil_c1, c1.last_parameter())?;
                let oc2 = offset_adaptor(g2.curve()?, d, c2.first_parameter(), mil_c2)?;
                let mut inter = GInter::new();
                inter.perform(&oc1, &oc2, tol, tol)?;
                Ok(!inter.is_done() || inter.is_empty()?)
            }
            JoinType::Intersection => {
                if pro_vec.abs() <= TOL_ANG && dot_prod < 0. {
                    for nb_test in 1..=10 {
                        (pro_vec, _) = near(nb_test)?;
                        if pro_vec * direction < -TOL_ANG {
                            return Ok(true);
                        }
                        if pro_vec * direction > TOL_ANG {
                            return Ok(false);
                        }
                    }
                }
                Ok(false)
            }
            JoinType::Tangent => Ok(false),
        }
    }

    /// The items `first..=last` of a line join the ring.
    fn add_items(&mut self, line: &[Geometry], ind_line: i32, first: i32, last: i32) -> Result<()> {
        let next = self.geom_elements.len() as i32 + 1;
        self.update_link(next, ind_line, first, last);
        for i in first..=last {
            // Two lines without a common perpendicular have a connection from item 0 (with sharp corners there are no
            // point elements). A sequence of OCCT answers its first item then.
            self.geom_elements.push(at(line, i.max(1))?.clone());
        }
        Ok(())
    }

    /// ConstructCircuit: the pieces of the lines between two connections, in the order of the path.
    fn construct_circuit(&mut self, fig: &[Vec<Geometry>], ind_ref_line: i32, road: &MiniPath) -> Result<()> {
        let path = road.path();
        let mut prev = *at(path, 1)?;
        self.add_items(at(fig, ind_ref_line)?, ind_ref_line, 1, prev.item_on_first)?;
        self.connexion_map.insert(self.geom_elements.len() as i32 + 1, prev);
        for cur in &path[1..] {
            let line = at(fig, cur.first_line)?;
            let nb = line.len() as i32;
            if self.pass_by_last(&prev, cur) {
                self.add_items(line, cur.first_line, prev.item_on_second, nb)?;
                if nb > 1 {
                    self.add_items(line, cur.first_line, 1, cur.item_on_first)?;
                }
            } else {
                self.add_items(line, cur.first_line, prev.item_on_second, cur.item_on_first)?;
            }
            self.connexion_map.insert(self.geom_elements.len() as i32 + 1, *cur);
            prev = *cur;
        }

        // From the last connection to the end of the line of reference.
        let line = at(fig, ind_ref_line)?;
        let nb = line.len() as i32;
        if nb == 1 {
            self.connexion_map.insert(1, prev);
            self.connexion_map.remove(&(self.geom_elements.len() as i32 + 1));
        } else {
            self.add_items(line, ind_ref_line, prev.item_on_second, nb)?;
        }

        // SortRefToEqui: the first of the places of an element is one that no connection precedes.
        for places in self.link_ref_equi.values_mut() {
            if places.len() > 1 {
                if let Some(i) = places.iter().position(|p| !self.connexion_map.contains_key(p)) {
                    places.rotate_left(i);
                }
            }
        }
        Ok(())
    }

    /// DoubleLine: an open line is followed by itself backwards, without the re-entrant corners, and its connections
    /// move to the side they leave from.
    fn double_line(
        &self,
        line: &mut Vec<Geometry>,
        connexions: &mut Vec<ConnexionId>,
        father: Option<ConnexionId>,
        pool: &mut [Connexion],
    ) -> Result<()> {
        let side_ref = self.direction;
        let nb_items = line.len() as i32;
        if !self.is_open_result {
            for i in (2..nb_items).rev() {
                let item = match at(line, i)? {
                    Geometry::Point(p) => Geometry::Point(*p),
                    Geometry::Curve(c) => Geometry::Curve(Arc::new(c.reversed())),
                };
                line.push(item);
            }
        }

        // A connection on the other side starts from the backward half.
        let mut after = connexions.len();
        let nb_connexions = after;
        let mut i = 1;
        while i <= after {
            occt_parallel::tick();
            let id = connexions[i - 1];
            let ind = pool[id].item_on_first;
            let mut moved = false;
            if at(line, ind)?.is_point() {
                if ind != nb_items && ind != 1 {
                    let (pro_vec, _) = cross_prod(at(line, ind - 1)?, at(line, ind + 1)?)?;
                    if pro_vec * side_ref > 0. {
                        pool[id].item_on_first = 2 * nb_items - ind;
                        moved = true;
                    }
                }
            } else if side(&pool[id], line)? != side_ref {
                let curve = at(line, ind)?.trimmed()?;
                pool[id].item_on_first = 2 * nb_items - ind;
                pool[id].parameter_on_first = curve.reversed_parameter(pool[id].parameter_on_first);
                moved = true;
            }
            if moved {
                move_behind(connexions, i, after);
                after -= 1;
            } else {
                i += 1;
            }
        }

        // The connection that arrives.
        if let Some(f) = father {
            let cc = pool[f].reversed();
            let ind = cc.item_on_first;
            if at(line, ind)?.is_point() {
                if ind != nb_items && ind != 1 {
                    let (pro_vec, _) = cross_prod(at(line, ind - 1)?, at(line, ind + 1)?)?;
                    if pro_vec * side_ref > 0. {
                        pool[f].item_on_second = 2 * nb_items - ind;
                    }
                }
            } else if side(&cc, line)? != side_ref {
                let curve = at(line, ind)?.trimmed()?;
                pool[f].item_on_second = 2 * nb_items - ind;
                pool[f].parameter_on_second = curve.reversed_parameter(pool[f].parameter_on_second);
            }
        }

        // The re-entrant corners go. `corres` tells where each item went, 0 where it is gone.
        let mut ind_line = 1;
        let mut corres: Vec<i32> = Vec::with_capacity(line.len());
        while ind_line != line.len() as i32 {
            occt_parallel::tick();
            corres.push(ind_line);
            let i_corres = corres.len() as i32;
            if at(line, ind_line)?.is_point()
                && i_corres != 1
                && i_corres != nb_items
                && !self.is_sharp_corner(at(line, ind_line - 1)?, at(line, ind_line + 1)?, side_ref)?
            {
                line.remove(ind_line as usize - 1);
                ind_line -= 1;
                corres[i_corres as usize - 1] = 0;
            }
            ind_line += 1;
        }
        corres.push(ind_line);

        if !self.is_open_result {
            for i in 1..2 * nb_items - 2 {
                if *at(&corres, i)? == 0 {
                    *at_mut(&mut corres, i)? = *at(&corres, 2 * nb_items - i)?;
                }
            }
            for &id in &connexions[..nb_connexions] {
                pool[id].item_on_first = *at(&corres, pool[id].item_on_first)?;
            }
            if let Some(f) = father {
                pool[f].item_on_second = *at(&corres, pool[f].item_on_second)?;
            }
        }
        Ok(())
    }

    /// InsertCorner: a point at each salient corner of a closed line.
    fn insert_corner(&self, line: &mut Vec<Geometry>) -> Result<()> {
        let mut i = 1;
        while i <= line.len() as i32 {
            occt_parallel::tick();
            let next = if i == line.len() as i32 { 1 } else { i + 1 };
            if self.is_sharp_corner(at(line, i)?, at(line, next)?, self.direction)? {
                let p = at(line, next)?.trimmed()?.start_point()?;
                line.insert(i as usize, Geometry::Point(p));
                i += 1;
            }
            i += 1;
        }
        Ok(())
    }

    pub fn number_of_items(&self) -> i32 {
        self.geom_elements.len() as i32
    }
    /// LineLength(IndexLine)
    pub fn line_length(&self, i: i32) -> Result<i32> {
        at(&self.lines_length, i).copied()
    }
    /// Value(Index)
    pub fn value(&self, index: i32) -> Result<&Geometry> {
        at(&self.geom_elements, index)
    }
    /// RefToEqui: where the elements of a line stand in the ring.
    pub fn ref_to_equi(&self, ind_line: i32, ind_curve: i32) -> Result<&[i32]> {
        self.link_ref_equi
            .get(&(ind_line, ind_curve))
            .map(Vec::as_slice)
            .ok_or(Error::NoSuchObject("MAT2d_Circuit::RefToEqui"))
    }
    /// Connexion(Index); None where ConnexionOn is false.
    pub fn connexion(&self, i: i32) -> Option<&Connexion> {
        self.connexion_map.get(&i)
    }

    /// PassByLast: the piece between two connections runs over the end of the line.
    fn pass_by_last(&self, c1: &Connexion, c2: &Connexion) -> bool {
        if c2.first_line != c1.second_line {
            return false;
        }
        if c2.item_on_first < c1.item_on_second {
            return true;
        }
        if c2.item_on_first == c1.item_on_second {
            if c1.first_line == c2.second_line {
                return true;
            }
            if c2.parameter_on_first == c1.parameter_on_second {
                let vect1 = Vec2d::from_points(&c1.point_on_second, &c1.point_on_first);
                let vect2 = Vec2d::from_points(&c2.point_on_first, &c2.point_on_second);
                return vect1.crossed(&vect2) * self.direction > 0.;
            }
            return c2.parameter_on_first < c1.parameter_on_second;
        }
        false
    }

    /// UpDateLink: the items of a line from `first` to `last` stand in the ring from `i_first` on.
    fn update_link(&mut self, i_first: i32, line: i32, first: i32, last: i32) {
        for i in first..=last {
            self.link_ref_equi.entry((line, i)).or_default().push(i_first + i - first);
        }
    }
}

/// InitOpen: points at the ends of an open line and at its corners.
fn init_open(line: &mut Vec<Geometry>) -> Result<()> {
    const EMPTY: Error = Error::NoSuchObject("MAT2d_Circuit: a line without curves");
    let start = line.first().ok_or(EMPTY)?.trimmed()?.start_point()?;
    line.insert(0, Geometry::Point(start));
    let end = line.last().ok_or(EMPTY)?.trimmed()?.end_point()?;
    line.push(Geometry::Point(end));
    let mut i = 2;
    while i <= line.len() as i32 - 2 {
        occt_parallel::tick();
        let (cross, dot) = cross_prod(at(line, i)?, at(line, i + 1)?)?;
        if cross.abs() > 1.0e-8 || dot < 0. {
            let p = at(line, i)?.trimmed()?.end_point()?;
            line.insert(i as usize, Geometry::Point(p));
            i += 1;
        }
        i += 1;
    }
    Ok(())
}
