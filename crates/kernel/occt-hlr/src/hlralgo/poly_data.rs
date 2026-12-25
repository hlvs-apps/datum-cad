// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRAlgo_BiPoint`, `HLRAlgo_PolyData`, `HLRAlgo_PolyShellData`, `HLRAlgo_PolyHidingData`,
//! `HLRAlgo_TriangleData` and `HLRAlgo_PolyMask`: segments, the triangles that hide them, and one hiding the other.

use super::EdgeStatus;
use occt_bnd::BndBox;
use occt_gp::{XY, XYZ};
use std::collections::VecDeque;

/// HLRAlgo_PolyMask: the flags of a triangle. The first six belong to its sides, in order.
pub mod mask {
    /// The side is on the outline.
    pub const OUT_LINE: [i32; 3] = [1, 2, 4];
    /// The side is longer in X than in Y.
    pub const GREATER_ALONG_X: [i32; 3] = [8, 16, 32];
    pub const BACK: i32 = 64;
    pub const SIDE: i32 = 128;
    pub const HIDING: i32 = 256;
    pub const FLAT: i32 = 512;
    pub const ON_OUT_LINE: i32 = 1024;
    pub const OR_BACK: i32 = 2048;
    pub const FR_BACK: i32 = 4096;
}

/// HLRAlgo_PolyAlgo::myTriangle.TolParam
pub const TOL_PARAM: f64 = 0.00000001;

/// HLRAlgo_TriangleData. The nodes are numbered from 1.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TriangleData {
    pub nodes: [i32; 3],
    pub flags: i32,
}

impl TriangleData {
    pub fn is(&self, flag: i32) -> bool {
        self.flags & flag != 0
    }
    pub fn set(&mut self, flag: i32, on: bool) {
        if on {
            self.flags |= flag;
        } else {
            self.flags &= !flag;
        }
    }
}

/// A box in integers, each corner in one number: 11 bits for X, 11 for Y, 10 for Z.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PackedBox {
    pub min: i32,
    pub max: i32,
}

impl PackedBox {
    /// May something in this box hide the segment in that one? Both must meet, and the segment not lie before.
    pub fn meets(&self, segment: &PackedBox) -> bool {
        self.max.wrapping_sub(segment.min) & 0x80100200_u32 as i32 == 0
            && segment.max.wrapping_sub(self.min) & 0x80100000_u32 as i32 == 0
    }
}

/// The two nodes of a face that a segment runs between.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FaceSide {
    /// The number of the face; 0 for none.
    pub face: i32,
    pub p1: i32,
    pub p2: i32,
}

/// HLRAlgo_BiPoint: a segment.
#[derive(Clone, Copy, Debug)]
pub struct BiPoint {
    /// Its ends where they are in space.
    pub pnt: [XYZ; 2],
    /// Its ends as the projector sees them.
    pub pnt_p: [XYZ; 2],
    /// The number of its edge, or of its face when it is an outline inside one.
    pub shape_index: i32,
    pub sides: [FaceSide; 2],
    pub bounds: PackedBox,
    pub flags: i32,
}

impl BiPoint {
    pub const RG1_LINE: i32 = 1;
    pub const RGN_LINE: i32 = 2;
    pub const OUT_LINE: i32 = 4;
    pub const INT_LINE: i32 = 8;
    pub const HIDDEN: i32 = 16;

    pub fn is(&self, flag: i32) -> bool {
        self.flags & flag != 0
    }
    pub fn set(&mut self, flag: i32, on: bool) {
        if on {
            self.flags |= flag;
        } else {
            self.flags &= !flag;
        }
    }
}

/// HLRAlgo_PolyHidingData: a triangle that hides, with its plane.
#[derive(Clone, Copy, Debug)]
pub struct HidingTriangle {
    /// Its place in the triangles of the face, from 0.
    pub index: usize,
    pub bounds: PackedBox,
    pub normal: XYZ,
    pub d: f64,
}

/// HLRAlgo_PolyData: the triangles of a face.
#[derive(Clone, Debug, Default)]
pub struct PolyData {
    /// The number of the face.
    pub index: i32,
    pub bounds: PackedBox,
    pub nodes: Vec<XYZ>,
    pub triangles: Vec<TriangleData>,
    /// Set by HLRAlgo_PolyAlgo::Update.
    pub hiding: Vec<HidingTriangle>,
}

impl PolyData {
    pub fn corners(&self, t: &TriangleData) -> [XYZ; 3] {
        t.nodes.map(|n| self.nodes[n as usize - 1])
    }

    /// UpdateGlobalMinMax(theBox)
    pub fn update_global_min_max(&self, b: &mut BndBox) {
        for t in self.triangles.iter().filter(|t| t.is(mask::HIDING)) {
            for p in self.corners(t) {
                b.update_point(p.x(), p.y(), p.z());
            }
        }
    }

    /// HideByPolyData(thePoints, theTriangle, theIndices, HidingShell, status). `tolerance` is theTriangle.Tolerance.
    pub fn hide(&self, bp: &BiPoint, tolerance: f64, same_shell: bool, status: &mut EdgeStatus) {
        if !self.bounds.meets(&bp.bounds) {
            return;
        }
        let side = if same_shell { bp.sides.iter().find(|s| s.face == self.index) } else { None };
        for h in &self.hiding {
            if !h.bounds.meets(&bp.bounds) {
                continue;
            }
            let t = &self.triangles[h.index];
            if side.is_some_and(|s| connected(s, t)) {
                continue;
            }
            let d1 = h.normal.dot(bp.pnt_p[0]) - h.d;
            let d2 = h.normal.dot(bp.pnt_p[1]) - h.d;
            // Behind the plane, or where the segment goes through it: at a parameter, hidden before it or after it.
            let crossing = if d1 > tolerance {
                if !(d2 < -tolerance) {
                    continue;
                }
                Some((d1 / (d1 - d2), false))
            } else if d1 < -tolerance {
                (d2 > tolerance).then(|| (d1 / (d1 - d2), true))
            } else if d2 < -tolerance {
                None
            } else {
                continue;
            };
            hide_by_one_triangle(bp, &self.corners(t), tolerance, crossing, t.flags, status);
        }
    }
}

/// Is the segment a side of the triangle?
fn connected(s: &FaceSide, t: &TriangleData) -> bool {
    match t.nodes.iter().position(|n| *n == s.p1) {
        Some(i) => s.p2 == t.nodes[(i + 1) % 3] || s.p2 == t.nodes[(i + 2) % 3],
        None => false,
    }
}

/// The part of a segment inside a triangle, side by side.
struct Clip {
    psta: f64,
    pend: f64,
    /// The crossings with the sides: how many less one, their parameters, whether the segment goes in there, and whether
    /// they are at a corner.
    npi: i32,
    p: [f64; 2],
    o: [bool; 2],
    m: [bool; 2],
    rejected: i32,
}

impl Clip {
    /// Drops a crossing at a corner that is there already: true when there is one.
    fn at_a_corner(&mut self, goes_in: bool) -> bool {
        let mut outside = false;
        let mut l = 0;
        while l <= self.npi {
            occt_parallel::tick();
            let k = l as usize;
            if self.m[k] {
                outside = true;
                if self.o[k] != goes_in {
                    if l == 0 && self.npi == 1 {
                        self.p[0] = self.p[1];
                        self.o[0] = self.o[1];
                        self.m[0] = self.m[1];
                    }
                    self.npi -= 1;
                    self.rejected += 1;
                }
            }
            l += 1;
        }
        outside
    }

    /// Cuts the segment by the side from `v` to `w`. False when nothing of it is left.
    fn by_side(&mut self, bp: &BiPoint, v: XY, w: XY, along_x: bool, tolerance: f64) -> bool {
        let ad = w - v;
        let aa = XY::new(-ad.y(), ad.x()) * (1.0 / ad.modulus());
        let a_dot = aa.dot(v);
        let [q1, q2] = bp.pnt_p.map(|p| XY::new(p.x(), p.y()));
        let d1 = aa.dot(q1) - a_dot;
        let d2 = aa.dot(q2) - a_dot;
        let on_side = |x: f64, y: f64| if along_x { (x - v.x()) / ad.x() } else { (y - v.y()) / ad.y() };
        let goes_in;
        if d1 > tolerance {
            if !(d2 < -tolerance) {
                return true;
            }
            goes_in = false;
        } else if d1 < -tolerance {
            if d2 > tolerance {
                goes_in = true;
            } else {
                return false;
            }
        } else if d2 > tolerance {
            return true;
        } else if d2 < -tolerance {
            return false;
        } else {
            // The segment runs along the side: 1 before it, 2 at its start, 3 inside, 4 at its end, 5 behind.
            let place = |pd: f64| {
                if pd < -TOL_PARAM {
                    1
                } else if pd < TOL_PARAM {
                    2
                } else if pd - 1.0 < -TOL_PARAM {
                    3
                } else if pd - 1.0 < TOL_PARAM {
                    4
                } else {
                    5
                }
            };
            let (pd1, pd2) = (on_side(q1.x(), q1.y()), on_side(q2.x(), q2.y()));
            let to_start = || pd1 / (pd1 - pd2);
            let to_end = || (1.0 - pd1) / (pd2 - pd1);
            match (place(pd1), place(pd2)) {
                (1, 1 | 2) | (5, 4 | 5) | (2, 1) | (4, 5) => return false,
                (1, n2) => {
                    self.psta = -pd1 / (pd2 - pd1);
                    if n2 == 5 {
                        self.pend = to_end();
                    }
                }
                (5, n2) => {
                    self.psta = (pd1 - 1.0) / (pd1 - pd2);
                    if n2 == 1 {
                        self.pend = to_start();
                    }
                }
                (3 | 4, 1) => self.pend = to_start(),
                (3 | 2, 5) => self.pend = to_end(),
                _ => {}
            }
            return true;
        }

        let pp = d1.abs() / (d1.abs() + d2.abs());
        let pdp = on_side(q1.x() + (q2.x() - q1.x()) * pp, q1.y() + (q2.y() - q1.y()) * pp);
        let (outside, multiple) = if pdp < -TOL_PARAM {
            (true, false)
        } else if pdp < TOL_PARAM {
            (self.at_a_corner(goes_in), true)
        } else if pdp - 1.0 < -TOL_PARAM {
            (false, false)
        } else if pdp - 1.0 < TOL_PARAM {
            (self.at_a_corner(goes_in), true)
        } else {
            (true, false)
        };
        if outside {
            self.rejected += 1;
        } else {
            self.npi += 1;
            if self.npi < 2 {
                let k = self.npi as usize;
                self.p[k] = pp;
                self.o[k] = goes_in;
                self.m[k] = multiple;
            }
        }
        true
    }
}

/// hideByOneTriangle(thePoints, theTriangle, Crossing, HideBefore, TrFlags, status)
fn hide_by_one_triangle(
    bp: &BiPoint,
    corners: &[XYZ; 3],
    tolerance: f64,
    crossing: Option<(f64, bool)>,
    flags: i32,
    status: &mut EdgeStatus,
) {
    let v = corners.map(|p| XY::new(p.x(), p.y()));
    let mut c = Clip { psta: 0.0, pend: 1.0, npi: -1, p: [0.0; 2], o: [false; 2], m: [false; 2], rejected: 0 };
    for i in 0..3 {
        if !c.by_side(bp, v[i], v[(i + 1) % 3], flags & mask::GREATER_ALONG_X[i] != 0, tolerance) {
            return;
        }
    }
    let (mut psta, mut pend) = (c.psta, c.pend);
    match c.npi {
        -1 if c.rejected >= 2 => return,
        0 if c.o[0] => (psta, pend) = (c.p[0], 1.0),
        0 => (psta, pend) = (0.0, c.p[0]),
        1 if c.p[0] > c.p[1] => (psta, pend) = (c.p[1], c.p[0]),
        1 => (psta, pend) = (c.p[0], c.p[1]),
        _ => {}
    }
    match crossing {
        Some((param, true)) => {
            if param - psta < TOL_PARAM {
                return;
            } else if param < pend {
                pend = param;
            }
        }
        Some((param, false)) => {
            if pend - param < TOL_PARAM {
                return;
            } else if psta < param {
                psta = param;
            }
        }
        None => {}
    }
    let near_zero = |x: f64| if x > 0.0 { x < TOL_PARAM } else { x > -TOL_PARAM };
    if near_zero(psta) && near_zero(pend - 1.0) {
        status.hide_all();
    } else {
        status.hide(psta, TOL_PARAM as f32, pend, TOL_PARAM as f32, false, false);
    }
}

/// HLRAlgo_PolyShellData: the segments and the faces of a shell.
#[derive(Clone, Debug, Default)]
pub struct PolyShellData {
    pub bounds: PackedBox,
    pub faces: Vec<PolyData>,
    pub edges: VecDeque<BiPoint>,
}

impl PolyShellData {
    /// UpdateGlobalMinMax(theBox)
    pub fn update_global_min_max(&self, b: &mut BndBox) {
        for p in self.edges.iter().flat_map(|e| &e.pnt_p) {
            b.update_point(p.x(), p.y(), p.z());
        }
        for f in &self.faces {
            f.update_global_min_max(b);
        }
    }
}
