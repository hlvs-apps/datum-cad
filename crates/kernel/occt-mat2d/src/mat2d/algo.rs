// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! MAT2d_Mat2d: the tree of bisectors. It grows from the contour inwards: bisectors of neighbouring elements are cut
//! with each other, an element whose two bisectors meet leaves the contour, and its neighbours get a new bisector. A
//! new bisector that cuts older ones takes those back.

use std::collections::BTreeMap;

use occt_gp::precision;

use super::Tool2d;
use crate::bisector::Rules;
use crate::mat::{BisectorId, EdgeId, Pool, TList};
use crate::{Error, Result};

const INF: f64 = precision::infinite();
const NO_BISECTOR: Error = Error::NoSuchObject("MAT_Edge: no bisector");
const NO_EDGE: Error = Error::NoSuchObject("MAT_Bisector: no edge");

/// Edges that leave the contour and come back in an endless exchange: from the time on that the contour has the same
/// edges so often, no bisector is taken back. OCCT gives up as soon as the number of edges is that of ten rounds before,
/// which happens in gears where nothing repeats itself.
const MAX_TIMES: i32 = 3;

/// A bisector to take back, down to which of its descendants, and on which side (1 the first, 2 the last ones).
#[derive(Clone, Copy, Debug)]
struct Removal {
    one: BisectorId,
    two: BisectorId,
    side: i32,
}

/// MAT2d_Mat2d
#[derive(Clone, Debug)]
pub struct Mat2d {
    pub pool: Pool,
    is_open_result: bool,
    number_of_bisectors: i32,
    edge_list: TList<EdgeId>,
    bisector_map: Vec<BisectorId>,
    to_remove: Vec<Removal>,
    roots: TList<BisectorId>,
    semi_infinite: bool,
    is_done: bool,
}

/// How a bisector ends: `a` 1 where the crossing with its first side counts, `b` where the one with its second does.
#[derive(Clone, Copy)]
struct Ends {
    a: i32,
    b: i32,
}

impl Mat2d {
    /// CreateMat, or CreateMatOpen for an open result: there the first and the last element are ends, not neighbours.
    pub fn new(tool: &mut Tool2d, is_open_result: bool) -> Result<Mat2d> {
        let mut m = Mat2d {
            pool: Pool::default(),
            is_open_result,
            number_of_bisectors: 0,
            edge_list: TList::new(),
            bisector_map: Vec::new(),
            to_remove: Vec::new(),
            roots: TList::new(),
            semi_infinite: false,
            is_done: true,
        };
        m.create(tool)?;
        Ok(m)
    }

    /// The roots of the trees.
    pub fn roots(&mut self) -> (&mut Pool, &mut TList<BisectorId>) {
        (&mut self.pool, &mut self.roots)
    }
    pub fn number_of_bisectors(&self) -> i32 {
        self.number_of_bisectors
    }
    pub fn semi_infinite(&self) -> bool {
        self.semi_infinite
    }
    pub fn is_done(&self) -> bool {
        self.is_done
    }

    fn first_bis(&self, e: EdgeId) -> Result<BisectorId> {
        self.pool[e].first_bisector.ok_or(NO_BISECTOR)
    }
    fn second_bis(&self, e: EdgeId) -> Result<BisectorId> {
        self.pool[e].second_bisector.ok_or(NO_BISECTOR)
    }

    /// The cursor goes to the first element that can leave the contour.
    fn first_edge(&mut self) {
        self.edge_list.first();
        if self.is_open_result {
            self.edge_list.next();
        }
    }
    /// The number of elements that can leave the contour.
    fn inner_edges(&self) -> i32 {
        if self.is_open_result {
            self.edge_list.number() - 2
        } else {
            self.edge_list.number()
        }
    }

    fn new_bisector(&mut self) -> BisectorId {
        let b = self.pool.new_bisector();
        self.pool[b].index_number = self.bisector_map.len() as i32;
        self.bisector_map.push(b);
        b
    }

    /// The bisectors between neighbours on the contour.
    fn init_bisectors(&mut self, tool: &mut Tool2d) -> Result<()> {
        let nb = self.edge_list.number() - if self.is_open_result { 1 } else { 0 };
        self.edge_list.first();
        for _ in 0..nb {
            let e = self.edge_list.current()?;
            let b = self.new_bisector();
            let v = tool.tangent_before(self.pool[e].edge_number, self.is_open_result)?;
            self.pool[b].first_edge = Some(e);
            self.pool[b].first_vector = v;
            self.edge_list.next();
            let e = self.edge_list.current()?;
            let number = self.pool[e].edge_number;
            let (p, dist) = tool.first_point(number)?;
            let v = tool.tangent_after(number, self.is_open_result)?;
            let bis = &mut self.pool[b];
            bis.second_edge = Some(e);
            bis.issue_point = p;
            bis.dist_issue_point = dist;
            bis.second_vector = v;
        }

        // Each edge gets its two bisectors; the ends of an open contour have one twice.
        let nb_bis = self.bisector_map.len();
        if nb_bis == 0 {
            return Err(Error::NoSuchObject("MAT2d_Mat2d: no bisector"));
        }
        self.edge_list.first();
        for i in 0..self.edge_list.number() as usize {
            let (first, second) = if self.is_open_result {
                (i.saturating_sub(1).min(nb_bis - 1), i.min(nb_bis - 1))
            } else {
                ((i + nb_bis - 1) % nb_bis, i)
            };
            let e = self.edge_list.current()?;
            self.pool[e].first_bisector = Some(self.bisector_map[first]);
            self.pool[e].second_bisector = Some(self.bisector_map[second]);
            self.edge_list.next();
        }
        Ok(())
    }

    fn create(&mut self, tool: &mut Tool2d) -> Result<()> {
        let mut interrupt = false;
        let mut give_up_removal = false;
        // Bisectors that do not meet leave the point of the edge before.
        let mut point = 0;
        // How often the contour has had the same edges, and the number of its edges in each round.
        let mut rings: BTreeMap<Vec<i32>, i32> = BTreeMap::new();
        let mut numbers = Vec::new();
        // To see a contour that loses one edge at a time and gets it back for ever.
        let mut nb_of_narea1 = 0;
        let mut pref_narea = 0;
        const NB_MAX_NAREA1: i32 = 10;
        let mut nb_elts = [0, 0];
        let mut count_elts = [0, 0];
        let mut is_break = false;

        let nb_edges = tool.number_of_items();
        for i in 1..=nb_edges {
            let e = self.pool.new_edge(i);
            self.edge_list.back_add(e);
        }
        self.edge_list.loop_()?;
        self.init_bisectors(tool)?;

        let mut begin_bisector = 0;
        let nb_max_ite = nb_edges as i64 * nb_edges as i64;
        let mut nb_ite = 0;
        while self.edge_list.number() > 1 {
            occt_parallel::tick();
            // Step 2.1: the geometry of the new bisectors.
            let nb_bis = self.bisector_map.len() - begin_bisector;
            for i in begin_bisector..self.bisector_map.len() {
                tool.create_bisector(&mut self.pool, self.bisector_map[i])?;
                self.number_of_bisectors += 1;
            }

            if !self.is_open_result {
                if nb_bis == 1 {
                    if pref_narea == 1 {
                        nb_of_narea1 += 1;
                        let b = &self.pool[self.bisector_map[begin_bisector]];
                        for (k, e) in [b.first_edge, b.second_edge].into_iter().enumerate() {
                            let number = self.pool[e.ok_or(NO_EDGE)?].edge_number;
                            if nb_elts[k] == number {
                                count_elts[k] += 1;
                            } else {
                                count_elts[k] = 0;
                                nb_elts[k] = number;
                            }
                        }
                        if nb_of_narea1 >= NB_MAX_NAREA1 && count_elts.iter().any(|&c| c >= NB_MAX_NAREA1) {
                            is_break = true;
                        }
                    } else {
                        nb_of_narea1 = 0;
                        count_elts = [0, 0];
                    }
                }
                pref_narea = nb_bis;
            }
            if self.edge_list.number() < 3 {
                break;
            }

            // Steps 2.2 to 2.4: cut neighbouring bisectors; take back the older ones that a new one cuts.
            loop {
                occt_parallel::tick();
                self.to_remove.clear();
                let repeats = match tool.rules() {
                    Rules::Repaired => {
                        let times = rings.entry(self.ring()?).or_insert(0);
                        *times += 1;
                        *times == MAX_TIMES
                    }
                    Rules::Occt => {
                        numbers.push(self.edge_list.number());
                        numbers.len().checked_sub(11).is_some_and(|i| numbers.get(i) == numbers.last())
                    }
                };
                give_up_removal = give_up_removal || repeats;

                self.first_edge();
                for _ in 0..self.inner_edges() {
                    let edge = self.edge_list.current()?;
                    if self.pool[edge].distance == -1. {
                        let (first, second) = (self.first_bis(edge)?, self.second_bis(edge)?);
                        let distance = tool.intersect_bisector(&mut self.pool, first, second, &mut point)?;
                        self.pool[edge].distance = distance;
                        self.pool[edge].intersection_point = point;
                        let begin = begin_bisector as i32;
                        let first_is_new = self.pool[first].index_number >= begin;
                        let second_is_new = self.pool[second].index_number >= begin;
                        if distance == INF {
                            if first_is_new || second_is_new {
                                self.intersect(tool, 0, first, second)?;
                            }
                        } else {
                            if first_is_new {
                                self.intersect(tool, 1, first, second)?;
                            }
                            if second_is_new {
                                self.intersect(tool, 2, first, second)?;
                            }
                        }
                    }
                    self.edge_list.next();
                }

                if give_up_removal || self.to_remove.is_empty() {
                    break;
                }
                for removal in std::mem::take(&mut self.to_remove) {
                    self.take_back(tool, &removal)?;
                }
            }

            // Step 2.5: the edges whose two bisectors meet on the inner side leave the contour.
            let areas = self.areas_to_remove(tool)?;
            let (mut areas, compact) = areas;
            // An endless exchange of one edge ends here.
            if areas.len() == 1 && is_break {
                areas.clear();
            }
            // Step 2.6
            if areas.is_empty() {
                interrupt = true;
                break;
            }
            begin_bisector = self.bisector_map.len();
            self.remove_areas(tool, &areas, compact)?;

            if nb_ite > nb_max_ite {
                self.is_done = false;
                break;
            }
            nb_ite += 1;
        }

        // Step 3.
        self.semi_infinite = interrupt;
        if !interrupt && self.edge_list.number() > 1 {
            self.join_last_two(tool)?;
        }
        if self.semi_infinite {
            begin_bisector = self.bisector_map.len();
            self.edge_list.first();
            let nb = self.edge_list.number() - if self.is_open_result { 1 } else { 0 };
            for _ in 0..nb {
                let edge = self.edge_list.current()?;
                let b = self.second_bis(edge)?;
                self.bisector_map.push(b);
                self.edge_list.next();
            }
        }

        // The roots.
        let last = *self.bisector_map.last().ok_or(Error::NoSuchObject("MAT2d_Mat2d: no bisector"))?;
        if self.pool[last].bisector_number == -1 {
            self.roots = std::mem::take(&mut self.pool[last].list);
            self.roots.first();
            let edge = self.pool[self.roots.current()?].first_edge.ok_or(NO_EDGE)?;
            self.pool[edge].distance = self.pool[last].dist_issue_point;
        } else {
            for &b in &self.bisector_map[begin_bisector..] {
                self.roots.back_add(b);
            }
        }
        Ok(())
    }

    /// The numbers of the edges in the contour, from the lowest one on.
    fn ring(&mut self) -> Result<Vec<i32>> {
        self.edge_list.first();
        let mut r = Vec::with_capacity(self.edge_list.number() as usize);
        for _ in 0..self.edge_list.number() {
            r.push(self.pool[self.edge_list.current()?].edge_number);
            self.edge_list.next();
        }
        let start = r.iter().enumerate().min_by_key(|(_, n)| **n).map_or(0, |(i, _)| i);
        r.rotate_left(start);
        Ok(r)
    }

    /// Step 2.4: a bisector and its descendants down to a given one go, and their edges come back into the contour.
    fn take_back(&mut self, tool: &mut Tool2d, removal: &Removal) -> Result<()> {
        let mut to_remove = removal.one;
        loop {
            occt_parallel::tick();
            self.number_of_bisectors -= 1;
            let mut list = self.pool[to_remove].list.clone();
            list.first();
            let mut previous_edge = self.pool[list.first_item()?].first_edge.ok_or(NO_EDGE)?;
            self.edge_list.init(previous_edge)?;
            self.pool[previous_edge].distance = -1.;
            let (f, s) = (self.first_bis(previous_edge)?, self.second_bis(previous_edge)?);
            self.pool[f].second_parameter = INF;
            self.pool[s].first_parameter = INF;

            while list.more() {
                occt_parallel::tick();
                let current = list.current()?;
                let current_edge = self.pool[current].second_edge.ok_or(NO_EDGE)?;
                self.edge_list.link_after(current_edge)?;
                self.edge_list.next();
                self.pool[current_edge].first_bisector = Some(current);
                self.pool[previous_edge].second_bisector = Some(current);
                // The children go on to infinity again.
                self.pool[current].first_parameter = INF;
                self.pool[current].second_parameter = INF;
                tool.trim_bisector(&self.pool, current)?;
                self.pool[current_edge].distance = -1.;
                let (f, s) = (self.first_bis(current_edge)?, self.second_bis(current_edge)?);
                self.pool[f].second_parameter = INF;
                self.pool[s].first_parameter = INF;
                previous_edge = current_edge;
                list.next();
            }
            self.edge_list.unlink()?;

            if self.pool[to_remove].bisector_number == self.pool[removal.two].bisector_number {
                return Ok(());
            }
            to_remove = if removal.side == 1 { list.first_item()? } else { list.last_item()? };
        }
    }

    /// Which of the two crossings of a bisector count.
    fn ends(&self, tool: &Tool2d, b: BisectorId) -> Result<Ends> {
        let bis = &self.pool[b];
        let (p1, p2) = (bis.first_parameter, bis.second_parameter);
        Ok(if p1 == INF && p2 == INF {
            Ends { a: -1, b: -1 }
        } else if p1 == INF {
            Ends { a: -1, b: 1 }
        } else if p2 == INF {
            Ends { a: 1, b: -1 }
        } else if tool.distance(&self.pool, b, p1, p2)? > tool.tolerance_of_confusion() {
            if (p1 - p2) * bis.sense > 0. {
                Ends { a: -1, b: 1 }
            } else {
                Ends { a: 1, b: -1 }
            }
        } else {
            Ends { a: 1, b: 1 }
        })
    }

    /// The runs of edges that leave the contour: the index of the first edge and their number. The second answer is the
    /// size of a run at the end of the list that was joined to the one at its start.
    fn areas_to_remove(&mut self, tool: &Tool2d) -> Result<(Vec<(i32, i32)>, i32)> {
        let mut areas: Vec<(i32, i32)> = Vec::new();
        self.first_edge();
        let mut before = self.ends(tool, self.first_bis(self.edge_list.current()?)?)?;
        for _ in 0..self.inner_edges() {
            let after = self.ends(tool, self.second_bis(self.edge_list.current()?)?)?;
            if before.b > 0 && after.a > 0 {
                let index = self.edge_list.index();
                match areas.last_mut() {
                    Some((first, nb)) if *first + *nb == index => *nb += 1,
                    _ => areas.push((index, 1)),
                }
            }
            before = after;
            self.edge_list.next();
        }
        let mut compact = 0;
        if let [(1, nb), .., last] = &mut areas[..] {
            if last.0 + last.1 - 1 == self.edge_list.number() {
                compact = last.1;
                *nb += last.1;
                areas[0].0 = areas[areas.len() - 1].0;
                areas.pop();
            }
        }
        Ok((areas, compact))
    }

    /// The edges leave the contour, and the edges on both sides of each run get a new bisector.
    fn remove_areas(&mut self, tool: &mut Tool2d, areas: &[(i32, i32)], compact: i32) -> Result<()> {
        let mut shift = 0;
        let all = areas.len() == 1 && areas[0].1 == self.edge_list.number();
        for (i, &(first_area, nb_area)) in areas.iter().enumerate() {
            if i == 1 {
                shift -= compact;
            }
            self.first_edge();
            let mut edge = self.edge_list.brackets(first_area - shift)?;
            let point = self.pool[edge].intersection_point;
            let b = self.first_bis(edge)?;
            self.pool[b].end_point = point;
            self.pool[b].first_parameter = self.pool[b].second_parameter;
            tool.trim_bisector(&self.pool, b)?;

            let new = self.new_bisector();
            let before = self.edge_list.previous_item()?;
            let distance = self.pool[edge].distance;
            let n = &mut self.pool[new];
            n.dist_issue_point = distance;
            n.issue_point = point;
            n.first_edge = Some(before);
            n.list.back_add(b);

            for j in 0..nb_area {
                self.edge_list.unlink()?;
                self.edge_list.next();
                shift += 1;
                let b = self.second_bis(edge)?;
                if !all || j + 1 != nb_area {
                    self.pool[new].list.back_add(b);
                }
                self.pool[b].end_point = self.pool[edge].intersection_point;
                self.pool[b].second_parameter = self.pool[b].first_parameter;
                tool.trim_bisector(&self.pool, b)?;
                edge = self.edge_list.current()?;
            }
            let behind = self.edge_list.current()?;
            let before = self.edge_list.previous_item()?;
            self.pool[new].second_edge = Some(behind);
            self.pool[before].second_bisector = Some(new);
            self.pool[behind].first_bisector = Some(new);

            let (f, l) = (self.pool[new].list.first_item()?, self.pool[new].list.last_item()?);
            self.pool[new].first_vector = tool.tangent(self.pool[f].bisector_number)?;
            self.pool[new].second_vector = tool.tangent(self.pool[l].bisector_number)?;

            self.pool[before].distance = -1.;
            self.pool[behind].distance = -1.;
            let (f, s) = (self.first_bis(before)?, self.second_bis(behind)?);
            self.pool[f].second_parameter = INF;
            self.pool[s].first_parameter = INF;
        }
        Ok(())
    }

    /// Step 3 with two edges left: their two bisectors separate the same elements. Inside a contour they are the same
    /// curve and one of them goes; else both run to infinity.
    fn join_last_two(&mut self, tool: &mut Tool2d) -> Result<()> {
        self.edge_list.first();
        let edge = self.edge_list.current()?;
        let last_index = self.bisector_map.len() as i32 - 1;
        let last = *self.bisector_map.last().ok_or(NO_BISECTOR)?;
        let (first, second) = (self.first_bis(edge)?, self.second_bis(edge)?);
        let (newer, older) =
            if self.pool[first].index_number == last_index { (first, second) } else { (second, first) };
        let issue = self.pool[newer].issue_point;
        if tool.trim_bisector_at(&self.pool, older, issue)? {
            if self.pool[older].end_point == 0 {
                self.pool[older].end_point = issue;
            }
            self.pool[last].list.back_add(older);
            self.number_of_bisectors -= 1;
            self.pool[last].second_edge = Some(edge);
            self.pool[last].bisector_number = -1;
        } else {
            self.semi_infinite = true;
        }
        Ok(())
    }

    /// Intersect: which older bisectors does a new one cut?
    ///
    /// `aside` 0: the first bisector with the leftmost descendants of the second, and the second with the rightmost
    /// descendants of the first. 1: the first with its own outermost descendants. 2: the second with its own.
    fn intersect(&mut self, tool: &mut Tool2d, aside: i32, first: BisectorId, second: BisectorId) -> Result<()> {
        let mut distance = [INF, INF];
        let mut first_to_remove = [first; 2];
        let mut last_to_remove: [Option<BisectorId>; 2] = [None, None];
        for n in 0..2 {
            first_to_remove[n] = match (aside, n) {
                (0, 0) => second,
                (0, _) => first,
                (1, _) => first,
                _ => second,
            };
            let outer = |pool: &Pool, b: BisectorId| {
                if n == 0 {
                    pool[b].list.first_item()
                } else {
                    pool[b].list.last_item()
                }
            };
            let mut last = first_to_remove[n];
            let mut previous = last;
            if aside != 0 {
                if self.pool[previous].list.is_empty() {
                    continue;
                }
                previous = outer(&self.pool, previous)?;
            }
            while !self.pool[previous].list.is_empty() {
                occt_parallel::tick();
                previous = outer(&self.pool, previous)?;
                let mut point = 0;
                let distant;
                if aside == 1 || (aside == 0 && n == 0) {
                    let save = self.pool[previous].first_parameter;
                    distant = tool.intersect_bisector(&mut self.pool, first, previous, &mut point)?;
                    self.pool[previous].first_parameter = save;
                } else {
                    let save = self.pool[previous].second_parameter;
                    distant = tool.intersect_bisector(&mut self.pool, previous, second, &mut point)?;
                    self.pool[previous].second_parameter = save;
                }
                if distant < INF {
                    distance[n] = distant;
                    last_to_remove[n] = Some(last);
                }
                last = previous;
            }
        }
        self.load_bisectors_to_remove(distance, first_to_remove, last_to_remove)
    }

    /// LoadBisectorsToRemove
    fn load_bisectors_to_remove(
        &mut self,
        distance: [f64; 2],
        first: [BisectorId; 2],
        last: [Option<BisectorId>; 2],
    ) -> Result<()> {
        let index = if distance[0] < INF && distance[1] == INF {
            0
        } else if distance[1] < INF && distance[0] == INF {
            1
        } else {
            return Ok(());
        };
        let removal =
            Removal { one: first[index], two: last[index].ok_or(NO_BISECTOR)?, side: index as i32 + 1 };
        let number = |b: BisectorId| self.pool[b].bisector_number;
        match self.to_remove.iter().position(|r| number(r.one) == number(removal.one)) {
            Some(j) => {
                if number(self.to_remove[j].two) >= number(removal.two) {
                    self.to_remove[j] = removal;
                }
            }
            None => self.to_remove.push(removal),
        }
        Ok(())
    }
}
