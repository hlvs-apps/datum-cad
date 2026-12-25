// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeAnalysis_FreeBoundsProperties and ShapeAnalysis_FreeBoundData: length, area and notches of free bounds.

use occt_brepadaptor::WireExplorer;
use occt_extrema::geom_api::ProjectPointOnCurve;

use crate::prelude::*;
use crate::shape_analysis::wire::ShapeAnalysisWire;
use crate::shape_analysis::{FreeBounds, ShapeAnalysisEdge};
use crate::Result;

const NB_CONTROL: i32 = 23;

/// ShapeAnalysis_FreeBoundData. A measure of -1 has not been taken.
#[derive(Clone, Debug)]
pub struct FreeBoundData {
    pub bound: Wire,
    pub area: f64,
    pub perimeter: f64,
    pub ratio: f64,
    pub width: f64,
    /// The notches and their widths.
    pub notches: Vec<(Wire, f64)>,
}

impl FreeBoundData {
    pub fn new(bound: Wire) -> Self {
        FreeBoundData { bound, area: -1., perimeter: -1., ratio: -1., width: -1., notches: Vec::new() }
    }
    pub fn add_notch(&mut self, notch: Wire, width: f64) {
        if !self.notches.iter().any(|(n, _)| n.is_same(&notch)) {
            self.notches.push((notch, width));
        }
    }
}

fn contour_properties(wire: &Wire) -> Result<(f64, f64)> {
    let mut nbe = 0;
    let mut length = 0.0;
    let mut area = XYZ::new(0., 0., 0.);
    let mut prev = XYZ::new(0., 0., 0.);
    let mut cont = prev;
    let mut exp = WireExplorer::new(wire)?;
    while exp.more() {
        occt_parallel::tick();
        nbe += 1;
        let (c3d, first, last) = ShapeAnalysisEdge::new().curve3d(exp.current(), true);
        exp.next()?;
        let Some(c3d) = c3d else { continue };
        let mut ibeg = 0;
        if nbe == 1 {
            prev = c3d.value(first)?.xyz();
            cont = prev;
            ibeg = 1;
        }
        for i in ibeg..NB_CONTROL {
            let prm = (f64::from(NB_CONTROL - 1 - i) * first + f64::from(i) * last) / f64::from(NB_CONTROL - 1);
            let curr = c3d.value(prm)?.xyz();
            length += curr.subtracted(prev).modulus();
            area = area.added(curr.crossed(prev));
            prev = curr;
        }
    }
    area = area.added(cont.crossed(prev));
    Ok((area.modulus() / 2., length))
}

/// ShapeAnalysis_FreeBoundsProperties.
#[derive(Clone, Debug, Default)]
pub struct FreeBoundsProperties {
    shape: Shape,
    tolerance: f64,
    split_closed: bool,
    split_open: bool,
    pub closed_free_bounds: Vec<FreeBoundData>,
    pub open_free_bounds: Vec<FreeBoundData>,
}

impl FreeBoundsProperties {
    /// A tolerance of 0 asks for edges that are used once.
    pub fn new(shape: &Shape, tolerance: f64, split_closed: bool, split_open: bool) -> Self {
        FreeBoundsProperties { shape: shape.clone(), tolerance, split_closed, split_open, ..Default::default() }
    }

    pub fn perform(&mut self) -> Result<bool> {
        let mut result = self.dispatch_bounds()?;
        result |= self.check_notches()?;
        result |= self.check_contours()?;
        Ok(result)
    }

    pub fn dispatch_bounds(&mut self) -> Result<bool> {
        if self.shape.is_null() {
            return Ok(false);
        }
        let safb = if self.tolerance > 0. {
            FreeBounds::from_shape_toler(&self.shape, self.tolerance, self.split_closed, self.split_open)?
        } else {
            FreeBounds::from_shape_shared(&self.shape, self.split_closed, self.split_open, false)?
        };
        for w in TIter::of(safb.get_closed_wires()) {
            self.closed_free_bounds.push(FreeBoundData::new(as_w(&w)));
        }
        for w in TIter::of(safb.get_open_wires()) {
            self.open_free_bounds.push(FreeBoundData::new(as_w(&w)));
        }
        Ok(true)
    }

    fn bounds(&mut self) -> impl Iterator<Item = &mut FreeBoundData> {
        self.closed_free_bounds.iter_mut().chain(self.open_free_bounds.iter_mut())
    }

    pub fn check_notches(&mut self) -> Result<bool> {
        let tolerance = self.tolerance;
        for d in self.bounds() {
            let (swd, _) = WireData::from_wire(&d.bound, true, true);
            if swd.nb_edges() > 1 {
                for j in 1..=swd.nb_edges() {
                    if let Some((notch, width)) = check_notch(&d.bound, j, tolerance)? {
                        d.add_notch(notch, width);
                    }
                }
            }
        }
        Ok(true)
    }

    pub fn check_contours(&mut self) -> Result<bool> {
        let mut status = false;
        for d in self.bounds() {
            let (area, length) = contour_properties(&d.bound)?;
            let mut r = 0.;
            let mut aver = 0.;
            if length != 0. {
                let k = area / (length * length);
                if k != 0. {
                    let aux = 1. - 16. * k;
                    if aux >= 0. {
                        r = (1. + aux.sqrt()) / (8. * k);
                        aver = length / (2. * r);
                        r -= 1.;
                    }
                }
            }
            (d.area, d.perimeter, d.ratio, d.width) = (area, length, r, aver);
            status = true;
        }
        Ok(status)
    }
}

/// CheckNotches(wire, num, notch, distMax): edge `num` and the next one that runs back beside it.
pub fn check_notch(wire: &Wire, num: i32, tolerance: f64) -> Result<Option<(Wire, f64)>> {
    let tol = if tolerance < CONFUSION { CONFUSION } else { tolerance };
    let (wdt, _) = WireData::from_wire(wire, true, true);
    let nb = wdt.nb_edges();
    let notch = Builder.make_wire();
    if num <= 0 || num > nb {
        return Ok(None);
    }
    let after = |n: i32| if n < nb { n + 1 } else { 1 };
    let n1 = num;
    let mut n2 = after(n1);
    let e1 = wdt.edge(n1);
    Builder.add(&notch, &e1)?;
    let mut saw = ShapeAnalysisWire::new();
    saw.load(wdt.clone());
    saw.set_precision(tolerance);
    if saw.check_small_edge(n2, tol)? {
        Builder.add(&notch, &wdt.edge(n2))?;
        n2 = after(n2);
    }
    let e2 = wdt.edge(n2);
    Builder.add(&notch, &e2)?;
    let sae = ShapeAnalysisEdge::new();
    let (c1, first1, last1) = sae.curve3d(&e1, true);
    let (c2, first2, last2) = sae.curve3d(&e2, true);
    let (Some(c1), Some(c2)) = (c1, c2) else { return Ok(None) };
    let mut vec1 = c1.d1(last1)?.d1;
    let mut vec2 = c2.d1(first2)?.d1;
    if e1.orientation() == Orientation::Reversed {
        vec1.reverse();
    }
    if e2.orientation() == Orientation::Reversed {
        vec2.reverse();
    }
    let angl = vec1.angle(&vec2)?.abs();
    if angl <= 0.95 * std::f64::consts::PI {
        return Ok(None);
    }
    let mut dist_max = 0.;
    for i in 0..NB_CONTROL {
        let prm = (f64::from(NB_CONTROL - 1 - i) * first1 + f64::from(i) * last1) / f64::from(NB_CONTROL - 1);
        let curr = c1.value(prm)?;
        let (p1, p2) = if first2 < last2 { (first2, last2) } else { (last2, first2) };
        let ppc = ProjectPointOnCurve::with_range(&curr, &c2, p1, p2)?;
        let new_dist = if ppc.nb_points() > 0 { ppc.lower_distance()? } else { 0. };
        if new_dist > dist_max {
            dist_max = new_dist;
        }
    }
    Ok(Some((notch, dist_max)))
}
