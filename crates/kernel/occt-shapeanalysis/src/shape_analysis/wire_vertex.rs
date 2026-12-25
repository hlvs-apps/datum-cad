// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeAnalysis_WireVertex: how the edges of a wire meet, vertex by vertex.
//!
//! The states: 0 one vertex, 1 the same place, 2 close, 3 the end of the edge lies on the next one, 4 the start of
//! the next lies on the edge, 5 they cross, -1 apart.

use crate::prelude::*;
use crate::shape_analysis::{ShapeAnalysisCurve, ShapeAnalysisEdge};
use crate::Result;

#[derive(Clone)]
pub struct WireVertex {
    wire: WireData,
    stat: Vec<i32>,
    pos: Vec<XYZ>,
    u_pre: Vec<f64>,
    u_fol: Vec<f64>,
    preci: f64,
    done: bool,
}

impl Default for WireVertex {
    fn default() -> Self {
        WireVertex { wire: WireData::new(), stat: vec![], pos: vec![], u_pre: vec![], u_fol: vec![], preci: CONFUSION, done: false }
    }
}

impl WireVertex {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn load_wire(&mut self, wire: &Wire) {
        self.load(WireData::from_wire(wire, true, true).0);
    }
    pub fn load(&mut self, sbwd: WireData) {
        let n = sbwd.nb_edges() as usize;
        if n == 0 {
            return;
        }
        self.done = false;
        self.wire = sbwd;
        self.stat = vec![0; n];
        self.pos = vec![XYZ::new(0., 0., 0.); n];
        self.u_pre = vec![0.; n];
        self.u_fol = vec![0.; n];
    }
    pub fn set_precision(&mut self, preci: f64) {
        self.preci = preci;
        self.done = false;
    }
    pub fn precision(&self) -> f64 {
        self.preci
    }
    pub fn is_done(&self) -> bool {
        self.done
    }
    pub fn wire_data(&self) -> &WireData {
        &self.wire
    }
    pub fn wire_data_mut(&mut self) -> &mut WireData {
        &mut self.wire
    }
    pub fn nb_edges(&self) -> i32 {
        self.wire.nb_edges()
    }
    pub fn status(&self, num: i32) -> i32 {
        self.stat[num as usize - 1]
    }
    pub fn position(&self, num: i32) -> XYZ {
        self.pos[num as usize - 1]
    }
    pub fn u_previous(&self, num: i32) -> f64 {
        self.u_pre[num as usize - 1]
    }
    pub fn u_following(&self, num: i32) -> f64 {
        self.u_fol[num as usize - 1]
    }
    /// Data: state, position, parameter on the edge before, parameter on the edge after.
    pub fn data(&self, num: i32) -> (i32, XYZ, f64, f64) {
        let i = num as usize - 1;
        (self.stat[i], self.pos[i], self.u_pre[i], self.u_fol[i])
    }
    pub fn set_same_vertex(&mut self, num: i32) {
        self.stat[num as usize - 1] = 0;
    }
    pub fn set_same_coords(&mut self, num: i32) {
        self.stat[num as usize - 1] = 1;
    }
    pub fn set_close(&mut self, num: i32) {
        self.stat[num as usize - 1] = 2;
    }
    pub fn set_end(&mut self, num: i32, pos: XYZ, ufol: f64) {
        let i = num as usize - 1;
        (self.stat[i], self.pos[i], self.u_fol[i]) = (3, pos, ufol);
    }
    /// SetStart: OCCT puts the parameter on the edge before into the place of the one after.
    pub fn set_start(&mut self, num: i32, pos: XYZ, upre: f64) {
        let i = num as usize - 1;
        (self.stat[i], self.pos[i], self.u_fol[i]) = (4, pos, upre);
    }
    pub fn set_inters(&mut self, num: i32, pos: XYZ, upre: f64, ufol: f64) {
        let i = num as usize - 1;
        (self.stat[i], self.pos[i], self.u_pre[i], self.u_fol[i]) = (5, pos, upre, ufol);
    }
    pub fn set_disjoined(&mut self, num: i32) {
        self.stat[num as usize - 1] = -1;
    }

    pub fn analyze(&mut self) -> Result<()> {
        if self.stat.is_empty() {
            return Ok(());
        }
        self.done = true;
        let nb = self.stat.len() as i32;
        let ea = ShapeAnalysisEdge::new();
        let sac = ShapeAnalysisCurve::new();
        for i in 1..=nb {
            let (e1, e2) = (self.wire.edge(i), self.wire.edge(if i == nb { 1 } else { i + 1 }));
            let v1 = ea.last_vertex(&e1);
            let v2 = ea.first_vertex(&e2);
            let (pv1, pv2) = (bt::pnt(&v1), bt::pnt(&v2));
            let (tol1, tol2) = (bt::tolerance_vertex(&v1), bt::tolerance_vertex(&v2));
            let (c1, cf, upre) = ea.curve3d(&e1, true);
            let (c2, ufol, cl) = ea.curve3d(&e2, true);
            let (Some(c1), Some(c2)) = (c1, c2) else { continue };
            let p1 = c1.value(upre)?;
            let p2 = c2.value(ufol)?;
            let d1 = pv1.distance(&p1);
            let d2 = pv2.distance(&p2);
            let dd = pv1.distance(&pv2);
            let mut stat = -1;
            if d1 <= tol1 && d2 <= tol2 && dd <= (tol1 + tol2) {
                stat = 1;
            } else if d1 <= self.preci && d2 <= self.preci && dd <= self.preci {
                stat = 2;
            }
            self.set_disjoined(i);
            if stat > 0 && v1.is_equal(&v2) {
                stat = 0;
            }
            if stat >= 0 {
                self.stat[i as usize - 1] = stat;
                continue;
            }
            let (dj1, pj1, u1) = sac.project_range(&c1, &p2, self.preci, (cf + upre) / 2., upre, true);
            let (dj2, pj2, u2) = sac.project_range(&c2, &p1, self.preci, ufol, (ufol + cl) / 2., true);
            if dj1 <= self.preci {
                self.set_start(i, pj1.xyz(), u1);
            } else if dj2 <= self.preci {
                self.set_end(i, pj2.xyz(), u2);
            }
        }
        Ok(())
    }

    /// NextStatus: the first vertex after `num` in this state, 0 when there is none.
    pub fn next_status(&self, stat: i32, num: i32) -> i32 {
        (num + 1..=self.stat.len() as i32).find(|&i| self.status(i) == stat).unwrap_or(0)
    }

    /// NextCriter: -1 apart, 0 one vertex, 1 something to do, 2 or 3 the same place, 4 a point on the way.
    pub fn next_criter(&self, crit: i32, num: i32) -> i32 {
        let fits = |i: &i32| {
            let stat = self.status(*i);
            (crit == -1 && stat < 0)
                || (crit == 0 && stat == 0)
                || (crit == 1 && stat > 0)
                || (crit == 2 && (0..=2).contains(&stat))
                || (crit == 3 && (stat == 1 || stat == 2))
                || (crit == 4 && stat > 2)
        };
        (num + 1..=self.stat.len() as i32).find(fits).unwrap_or(0)
    }
}
