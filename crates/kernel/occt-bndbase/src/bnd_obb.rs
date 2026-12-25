// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Bnd_OBB (FoundationClasses/TKMath/Bnd/Bnd_OBB.{hxx,cxx}): a box that may be turned, and the DiTO method that lays
//! one round points (http://www.idt.mdh.se/~tla/publ/FastOBBs.pdf).

use crate::bnd_range::BndRange;
use crate::bvh::{BoxSet, BvhBox3, Traverse};
use crate::util::{mn, mx};
use crate::{BndBox, Result};
use occt_bspl::epsilon;
use occt_gp::precision::{confusion, square_confusion, REAL_LAST};
use occt_gp::{Ax3, Dir, Pnt, XYZ};

/// Bnd_OBB
#[derive(Clone, Copy, Debug)]
pub struct BndObb {
    center: XYZ,
    axes: [XYZ; 3],
    half: [f64; 3],
    is_aa_box: bool,
}

const ZERO: XYZ = XYZ { x: 0., y: 0., z: 0. };
const UNIT: [XYZ; 3] = [XYZ { x: 1., y: 0., z: 0. }, XYZ { x: 0., y: 1., z: 0. }, XYZ { x: 0., y: 0., z: 1. }];

impl Default for BndObb {
    fn default() -> Self {
        BndObb { center: ZERO, axes: [ZERO; 3], half: [-1.; 3], is_aa_box: false }
    }
}

impl BndObb {
    /// A void box.
    pub fn new() -> Self {
        Self::default()
    }
    /// Bnd_OBB(Center, XDirection, YDirection, ZDirection, HXSize, HYSize, HZSize)
    pub fn from_axes(center: &Pnt, axes: [&Dir; 3], half: [f64; 3]) -> Self {
        BndObb { center: center.xyz(), axes: axes.map(|d| d.xyz()), half, is_aa_box: false }
    }
    /// Bnd_OBB(Bnd_Box)
    pub fn from_box(b: &BndBox) -> Result<Self> {
        if b.is_void() {
            return Ok(Self::new());
        }
        let (x1, y1, z1, x2, y2, z2) = b.get()?;
        Ok(BndObb {
            center: XYZ::new(0.5 * (x2 + x1), 0.5 * (y2 + y1), 0.5 * (z2 + z1)),
            axes: UNIT,
            half: [0.5 * (x2 - x1), 0.5 * (y2 - y1), 0.5 * (z2 - z1)],
            is_aa_box: true,
        })
    }

    pub fn set_center(&mut self, p: &XYZ) {
        self.center = *p;
    }
    /// SetXComponent, SetYComponent, SetZComponent: `k` = 0, 1, 2.
    pub fn set_component(&mut self, k: usize, direction: &Dir, half_size: f64) {
        self.axes[k] = direction.xyz();
        self.half[k] = half_size;
    }
    pub fn set_aa_box(&mut self, flag: bool) {
        self.is_aa_box = flag;
    }
    pub fn set_void(&mut self) {
        *self = Self::new();
    }

    /// Position()
    pub fn position(&self) -> Result<Ax3> {
        Ok(Ax3::new(Pnt::from_xyz(self.center), Dir::from_xyz(self.axes[2])?, Dir::from_xyz(self.axes[0])?)?)
    }
    pub fn center(&self) -> &XYZ {
        &self.center
    }
    /// XDirection, YDirection, ZDirection
    pub fn directions(&self) -> &[XYZ; 3] {
        &self.axes
    }
    /// XHSize, YHSize, ZHSize
    pub fn half_sizes(&self) -> [f64; 3] {
        self.half
    }
    pub fn is_void(&self) -> bool {
        self.half.iter().any(|h| *h < 0.0)
    }
    pub fn is_aa_box(&self) -> bool {
        self.is_aa_box
    }
    pub fn enlarge(&mut self, gap: f64) {
        self.half.iter_mut().for_each(|h| *h += gap.abs());
    }
    /// GetVertex: none when the box is void.
    pub fn vertices(&self) -> Option<[Pnt; 8]> {
        if self.is_void() {
            return None;
        }
        let side = |k: usize| self.axes[k].multiplied(self.half[k]);
        let (x, y, z) = (side(0), side(1), side(2));
        let at = |k: usize| {
            let step = |p: XYZ, bit: usize, d: XYZ| if k & bit == 0 { p.subtracted(d) } else { p.added(d) };
            Pnt::from_xyz(step(step(step(self.center, 1, x), 2, y), 4, z))
        };
        Some(std::array::from_fn(at))
    }
    pub fn square_extent(&self) -> f64 {
        4.0 * (self.half[0] * self.half[0] + self.half[1] * self.half[1] + self.half[2] * self.half[2])
    }

    fn process_one_point(&mut self, p: &XYZ) {
        *self = BndObb { center: *p, axes: UNIT, half: [0.; 3], is_aa_box: true };
    }

    /// ReBuild(ListOfPoints, ListOfTolerances, IsOptimal). Nothing happens without points.
    pub fn rebuild(&mut self, points: &[Pnt], tolerances: Option<&[f64]>, is_optimal: bool) -> Result<()> {
        match points {
            [] => return Ok(()),
            [p] => {
                self.process_one_point(&p.xyz());
                if let Some(t) = tolerances {
                    self.enlarge(t[0]);
                }
                return Ok(());
            }
            [p1, p2] => {
                let (tol1, tol2) = tolerances.map_or((0., 0.), |t| (t[0], t[1]));
                let dp = p2.xyz().subtracted(p1.xyz());
                let length = dp.modulus();
                self.is_aa_box = false;
                let width = mx(tol1, tol2);
                if length < confusion() {
                    self.process_one_point(&p1.xyz());
                    self.enlarge(width + confusion());
                    return Ok(());
                }
                self.half = [0.5 * (length + tol1 + tol2), width, width];
                let x = dp.divided(length);
                let y = if x.x.abs() > x.y.abs() { XYZ::new(-x.z, 0., x.x) } else { XYZ::new(0., -x.z, x.y) };
                self.axes = [x, y, x.crossed(y).normalized()?];
                self.center = p1.xyz().added(x.multiplied(0.5 * (length - tol1 + tol2)));
                return Ok(());
            }
            _ => {}
        }
        let mut tool = ObbTool::new(points, tolerances, is_optimal);
        tool.process_di_tetrahedron()?;
        *self = tool.build_box()?;
        Ok(())
    }

    /// IsOut(Bnd_OBB): whether one of the 15 axes of the Separating Axis Theorem keeps the boxes apart.
    pub fn is_out(&self, other: &BndObb) -> bool {
        if self.is_void() || other.is_void() {
            return true;
        }
        if self.is_aa_box && other.is_aa_box {
            let far = |a: f64, b: f64, k: usize| (b - a).abs() > other.half[k] + self.half[k];
            return far(self.center.x, other.center.x, 0) || far(self.center.y, other.center.y, 1) || far(self.center.z, other.center.z, 2);
        }
        let d = other.center.subtracted(self.center);
        let reach = |b: &BndObb, axis: XYZ| (0..3).fold(0., |s, k| s + b.half[k] * b.axes[k].dot(axis).abs());
        for i in 0..3 {
            if d.dot(self.axes[i]).abs() > self.half[i] + reach(other, self.axes[i]) {
                return true;
            }
        }
        for i in 0..3 {
            if d.dot(other.axes[i]).abs() > reach(self, other.axes[i]) + other.half[i] {
                return true;
            }
        }
        for a in &self.axes {
            for b in &other.axes {
                let axis = a.crossed(*b);
                let norm = axis.modulus();
                if norm < epsilon(1.0) {
                    continue;
                }
                let axis = axis.divided(norm);
                if d.dot(axis).abs() > reach(self, axis) + reach(other, axis) {
                    return true;
                }
            }
        }
        false
    }

    /// IsOut(gp_Pnt)
    pub fn is_out_pnt(&self, p: &Pnt) -> bool {
        let r = p.xyz().subtracted(self.center);
        (0..3).any(|k| self.axes[k].dot(r).abs() > self.half[k])
    }

    pub fn is_completely_inside(&self, other: &BndObb) -> bool {
        match other.vertices() {
            Some(v) if !self.is_void() => !v.iter().any(|p| self.is_out_pnt(p)),
            _ => false,
        }
    }

    /// Add(gp_Pnt)
    pub fn add_pnt(&mut self, p: &Pnt) -> Result<()> {
        match self.vertices() {
            None => {
                self.process_one_point(&p.xyz());
                Ok(())
            }
            Some(v) => self.rebuild(&[&v[..], &[*p]].concat(), None, false),
        }
    }

    /// Add(Bnd_OBB)
    pub fn add(&mut self, other: &BndObb) -> Result<()> {
        let Some(theirs) = other.vertices() else { return Ok(()) };
        match self.vertices() {
            None => {
                *self = *other;
                Ok(())
            }
            Some(own) => self.rebuild(&[own, theirs].concat(), None, false),
        }
    }
}

// ------------------------------------------------------------------------------------------- OBBTool

const NB_INIT_AXES: usize = 7;
const NB_EXTREMAL: usize = 2 * NB_INIT_AXES;
/// An index that stands for no extremal point.
const NONE: usize = usize::MAX;

/// OBBTool
struct ObbTool<'a> {
    points: &'a [Pnt],
    tolerances: Option<&'a [f64]>,
    /// Points of the ditetrahedron, as indices of `extremal`.
    tri: [usize; 5],
    extremal: [XYZ; NB_EXTREMAL],
    axes: [XYZ; 3],
    /// Half the area of the best box so far.
    quality: f64,
    /// The points in a tree, for the optimal box only: every axis is tried with all of them.
    tree: Option<BoxSet<XYZ>>,
    /// The extent along the lines between two extremal points, once it is known.
    params: Box<[[(f64, f64); NB_EXTREMAL]; NB_EXTREMAL]>,
}

/// Leaves of the tree of points hold up to this many.
const POINTS_IN_LEAF: usize = 30;

impl<'a> ObbTool<'a> {
    fn new(points: &'a [Pnt], tolerances: Option<&'a [f64]>, is_optimal: bool) -> Self {
        let tree = is_optimal.then(|| {
            let mut set = BoxSet::with_leaf_size(points.len(), POINTS_IN_LEAF);
            for (i, p) in points.iter().enumerate() {
                let tol = tolerances.map_or(confusion(), |t| t[i]);
                let c = [p.x(), p.y(), p.z()];
                set.add(p.xyz(), BvhBox3::from_minmax(c.map(|v| v - tol), c.map(|v| v + tol)));
            }
            set.build();
            set
        });
        let mut t = ObbTool {
            points,
            tolerances,
            tri: [NONE; 5],
            extremal: [ZERO; NB_EXTREMAL],
            axes: [ZERO; 3],
            quality: REAL_LAST,
            tree,
            params: Box::new([[(REAL_LAST, -REAL_LAST); NB_EXTREMAL]; NB_EXTREMAL]),
        };
        t.compute_extreme_points();
        t
    }

    /// Project: the extent along an axis, and the points at its ends.
    fn project(&self, axis: &XYZ) -> ((f64, f64), (XYZ, XYZ)) {
        let mut found = Extremes { axis: *axis, min: (REAL_LAST, ZERO), max: (-REAL_LAST, ZERO), points: self.tree.as_ref() };
        match &self.tree {
            Some(tree) => {
                tree.select(&mut found);
            }
            None => self.points.iter().for_each(|p| found.take(&p.xyz())),
        }
        ((found.min.0, found.max.0), (found.min.1, found.max.1))
    }

    /// FindMinMax: with all the points for the optimal box, else with the extremal ones.
    fn find_min_max(&self, axis: &XYZ) -> (f64, f64) {
        if self.tree.is_some() {
            return self.project(axis).0;
        }
        let mut found = Extremes { axis: *axis, min: (REAL_LAST, ZERO), max: (-REAL_LAST, ZERO), points: None };
        self.extremal.iter().for_each(|p| found.take(p));
        (found.min.0, found.max.0)
    }

    /// ComputeParams
    fn params_between(&mut self, i: usize, j: usize) -> Result<(f64, f64)> {
        let (mut min, mut max) = self.params[i][j];
        if min > max {
            (min, max) = self.find_min_max(&self.extremal[i].subtracted(self.extremal[j]).normalized()?);
            self.params[i][j] = (min, max);
            self.params[j][i] = (min, max);
        }
        Ok((min, max))
    }

    /// ComputeExtremePoints
    fn compute_extreme_points(&mut self) {
        #[allow(clippy::excessive_precision)]
        const SQRT_3: f64 = 1.7320508075688772935;
        let diagonal = |y: f64, z: f64| XYZ::new(1., y, z).divided(SQRT_3);
        let axes = [UNIT[0], UNIT[1], UNIT[2], diagonal(1., 1.), diagonal(1., -1.), diagonal(-1., 1.), diagonal(-1., -1.)];
        for (k, axis) in axes.iter().enumerate() {
            (self.extremal[2 * k], self.extremal[2 * k + 1]) = self.project(axis).1;
        }
        if self.tree.is_some() {
            return;
        }
        // The two extremal points of one axis that are the farthest from each other.
        let mut max_sq_dist = -1.0;
        for i in (0..NB_EXTREMAL).step_by(2) {
            let sq_dist = Pnt::from_xyz(self.extremal[i]).square_distance(&Pnt::from_xyz(self.extremal[i + 1]));
            if sq_dist > max_sq_dist {
                max_sq_dist = sq_dist;
                self.tri[0] = i;
                self.tri[1] = i + 1;
            }
        }
        self.fill_to_triangle3();
    }

    /// FillToTriangle3: the third point is the farthest from the line through the first two.
    fn fill_to_triangle3(&mut self) {
        // Without a distance that is a number no pair has been taken.
        let (Some(p0), Some(p1)) = (self.extremal.get(self.tri[0]), self.extremal.get(self.tri[1])) else { return };
        let axis = p1.subtracted(*p0);
        let mut max_sq_dist = -1.0;
        for (i, p) in self.extremal.iter().enumerate() {
            if i == self.tri[0] || i == self.tri[1] {
                continue;
            }
            let dist = axis.cross_square_magnitude(p.subtracted(*p0));
            if dist > max_sq_dist {
                self.tri[2] = i;
                max_sq_dist = dist;
            }
        }
    }

    /// FillToTriangle5: the last two points are the farthest from the plane of the triangle, one on each side.
    fn fill_to_triangle5(&mut self, normal: &XYZ, center: &XYZ) {
        let mut params = [0.0, 0.0];
        let mut ids = [None, None];
        for (i, p) in self.extremal.iter().enumerate() {
            if self.tri[..3].contains(&i) {
                continue;
            }
            let param = normal.dot(p.subtracted(*center));
            if param < params[0] {
                ids[0] = Some(i);
                params[0] = param;
            } else if param > params[1] {
                ids[1] = Some(i);
                params[1] = param;
            }
        }
        if let (Some(i), true) = (ids[0], params[0] < -confusion()) {
            self.tri[3] = i;
        }
        if let (Some(i), true) = (ids[1], params[1] > confusion()) {
            self.tri[4] = i;
        }
    }

    /// ProcessTriangle: the best box with the normal of the triangle and one of its edges for axes.
    fn process_triangle(&mut self, [i1, i2, i3]: [usize; 3], is_built_triangle: bool) -> Result<()> {
        if [i1, i2, i3].iter().any(|i| *i >= NB_EXTREMAL) {
            return Ok(());
        }
        let ends = [(i2, i1), (i3, i2), (i1, i3)];
        let y_axes = ends.map(|(a, b)| self.extremal[a].subtracted(self.extremal[b]));
        let mut z = y_axes[0].crossed(y_axes[1]);
        let sq_mod = z.square_modulus();
        if sq_mod < square_confusion() {
            return Ok(());
        }
        z = z.divided(sq_mod.sqrt());
        let x_axes = y_axes.map(|y| {
            let cross = y.crossed(z);
            let sq_mod = cross.square_modulus();
            (!(sq_mod < square_confusion())).then(|| cross.divided(sq_mod.sqrt()))
        });
        if is_built_triangle {
            let p = self.extremal[i1];
            self.fill_to_triangle5(&z, &p);
        }
        let (z0, z1) = self.find_min_max(&z);
        let mut best = None;
        for k in 0..3 {
            let Some(x) = &x_axes[k] else { continue };
            let (x0, x1) = self.find_min_max(x);
            let (y0, y1) = self.params_between(ends[k].0, ends[k].1)?;
            // ComputeQuality
            let (dx, dy, dz) = (x1 - x0, y1 - y0, z1 - z0);
            let area = dx * dy + dy * dz + dx * dz;
            if area < self.quality {
                self.quality = area;
                best = Some((*x, y_axes[k]));
            }
        }
        if let Some((x, y)) = best {
            self.axes = [x, y.normalized()?, z];
        }
        Ok(())
    }

    /// ProcessDiTetrahedron
    fn process_di_tetrahedron(&mut self) -> Result<()> {
        if self.tree.is_some() {
            for i in 0..NB_EXTREMAL - 2 {
                for j in i + 1..NB_EXTREMAL - 1 {
                    for k in j + 1..NB_EXTREMAL {
                        self.process_triangle([i, j, k], false)?;
                    }
                }
            }
            return Ok(());
        }
        let [a, b, c, ..] = self.tri;
        self.process_triangle([a, b, c], true)?;
        for top in [self.tri[3], self.tri[4]] {
            if top < NB_EXTREMAL {
                self.process_triangle([a, b, top], false)?;
                self.process_triangle([b, c, top], false)?;
                self.process_triangle([a, c, top], false)?;
            }
        }
        Ok(())
    }

    /// BuildBox
    fn build_box(&self) -> Result<BndObb> {
        let is_obb = self.axes[0].square_modulus() * self.axes[1].square_modulus() * self.axes[2].square_modulus() > 1.0e-14;
        let axes = if is_obb {
            [Dir::from_xyz(self.axes[0])?, Dir::from_xyz(self.axes[1])?, Dir::from_xyz(self.axes[2])?]
        } else {
            [Dir::DX, Dir::DY, Dir::DZ]
        };
        let mut ranges = [(0., 0.); 3];
        for (i, p) in self.points.iter().enumerate() {
            for k in 0..3 {
                let d = p.xyz().dot(axes[k].xyz());
                let (lo, hi) = self.tolerances.map_or((d, d), |t| (d - t[i], d + t[i]));
                let r = &mut ranges[k];
                *r = if i == 0 { (lo, hi) } else { (mn(r.0, lo), mx(r.1, hi)) };
            }
        }
        let twice = |k: usize| axes[k].xyz().multiplied(ranges[k].1 + ranges[k].0);
        let center = twice(0).added(twice(1)).added(twice(2)).multiplied(0.5);
        Ok(BndObb {
            center,
            axes: axes.map(|d| d.xyz()),
            half: ranges.map(|r| 0.5 * (r.1 - r.0)),
            is_aa_box: !is_obb,
        })
    }
}

/// OBB_ExtremePointsSelector: the two points with the smallest and the largest parameter on an axis.
struct Extremes<'a> {
    axis: XYZ,
    min: (f64, XYZ),
    max: (f64, XYZ),
    points: Option<&'a BoxSet<XYZ>>,
}

impl Extremes<'_> {
    fn take(&mut self, p: &XYZ) {
        let param = self.axis.dot(*p);
        if param < self.min.0 {
            self.min = (param, *p);
        }
        if param > self.max.0 {
            self.max = (param, *p);
        }
    }
    /// No point has been met yet.
    fn is_empty(&self) -> bool {
        self.min.0 > self.max.0
    }
}

impl Traverse for Extremes<'_> {
    type Metric = BndRange;

    fn look(&mut self, cmin: &[f64; 3], cmax: &[f64; 3]) -> Option<BndRange> {
        if self.is_empty() {
            return Some(BndRange::default());
        }
        let (mut lo, mut hi) = (self.min.0, self.max.0);
        let mut to_reject = true;
        for x in [cmin[0], cmax[0]] {
            for y in [cmin[1], cmax[1]] {
                for z in [cmin[2], cmax[2]] {
                    let param = self.axis.dot(XYZ::new(x, y, z));
                    if param < lo {
                        lo = param;
                        to_reject = false;
                    } else if param > hi {
                        hi = param;
                        to_reject = false;
                    }
                }
            }
        }
        if to_reject {
            return None;
        }
        Some(BndRange::new(lo, hi).unwrap_or_default())
    }

    fn accept(&mut self, index: usize, _: &BndRange) -> bool {
        if let Some(p) = self.points.map(|s| *s.element(index)) {
            self.take(&p);
        }
        true
    }

    fn is_metric_better(&self, left: &BndRange, right: &BndRange) -> bool {
        if self.is_empty() {
            return true;
        }
        let (Some(l), Some(r)) = (left.get_bounds(), right.get_bounds()) else { return true };
        // How far a branch reaches beyond what is known.
        let reach = |(lo, hi): (f64, f64)| {
            let mut ext = 0.0;
            if lo < self.min.0 {
                ext += self.min.0 - lo;
            }
            if hi > self.max.0 {
                ext += hi - self.max.0;
            }
            ext
        };
        reach(l) > reach(r)
    }

    fn reject_metric(&self, metric: &BndRange) -> bool {
        match metric.get_bounds() {
            Some((lo, hi)) if !self.is_empty() => lo > self.min.0 && hi < self.max.0,
            _ => false,
        }
    }
}
