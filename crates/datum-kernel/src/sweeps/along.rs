//! Sweeps along a spline that keep the profile upright.

use std::sync::Arc;

use occt_brepbuilder::MakeEdge;
use occt_brepfill::api::MakePipeShell;
use occt_geom::{BSplineCurve, Curve, GeomCurve, HCurve};
use occt_gp::{Pnt, Vec3};
use occt_parallel::work;
use occt_topo::top_exp::{first_vertex, last_vertex};
use occt_topo::{Edge, Shape};

use super::apart::Stretches;
use super::spine::{at, spline_through, PointPath, Profile, Station, UpField, FOLDS};
use super::stretch::{cap, capped, pipe, sewn, walls, wire, Kept, Walls};
use super::TURN;
use crate::error::{fail, Answer};
use crate::primitives::require_no_crossing;

/// Stations of the spine, for each of its spans and in all.
const STATIONS: usize = 32;
pub(super) const LEAST_STATIONS: usize = 512;
const MOST_STATIONS: usize = 1 << 18;
/// Points of the guide, the same way.
const GUIDE_POINTS: usize = 8;
const LEAST_GUIDE_POINTS: usize = 64;
const MOST_GUIDE_POINTS: usize = 1 << 16;
/// A stretch has at most this many spans of the spine. (One wall along a long straight and a narrow bend is
/// 0.01 mm off.)
const SPANS: f64 = 64.0;

/// A spline, and beside it the guide that keeps a section upright: the spline moved a little way upwards.
///
/// The kernel turns each section towards the place where the plane across the spline meets the guide. So the
/// section always stands across the path with its Y upwards, and never twists. (With a fixed upright, or a
/// guide followed by its length, the sections would lean on a ramp.)
pub(super) struct Guided {
    curve: HCurve,
    guide: HCurve,
    knots: Vec<f64>,
}

impl Guided {
    /// `up`: the upward direction at each parameter. `bend`: the largest curvature (1/mm). `closed`: both
    /// are closed curves.
    pub fn new(
        curve: BSplineCurve,
        up: impl Fn(f64) -> Vec3,
        bend: f64,
        closed: bool,
    ) -> Answer<Guided> {
        // Well inside of every bend, where the plane across the spline meets the guide only once.
        let lift = match bend > 0.0 {
            true => (0.05 / bend).clamp(1e-3, 1.0),
            false => 1.0,
        };
        let (from, to) = (curve.first_parameter(), curve.last_parameter());
        let n = (spans(&curve) * GUIDE_POINTS).clamp(LEAST_GUIDE_POINTS, MOST_GUIDE_POINTS);
        let params: Vec<f64> = (0..=n).map(|k| share(from, to, k, n)).collect();
        // The guide of a loop has no point at its end: that is the first one again.
        let points = params[..n + usize::from(!closed)].iter().map(|&u| {
            let s = Station::upright(&curve, u, &up(u))?;
            Ok(s.p.translated(&(Vec3::from_dir(&s.up) * lift)))
        });
        let points = points.collect::<Answer<Vec<Pnt>>>()?;
        let guide = spline_through(&points, &params, closed, None)?;
        Ok(Guided {
            knots: curve.knots().to_vec(),
            curve: Arc::new(Curve::BSpline(curve)),
            guide: Arc::new(Curve::BSpline(guide)),
        })
    }

    /// The kernel's sweep from station `a` to station `b`: of `first` alone, or on to `last`. (Two stretches
    /// that meet at a station have the very same section there.) The guide goes `beyond` both ends, as far as
    /// there is one: far enough for the plane across the spine at the end to meet it, and not so far that the
    /// plane meets another part of it.
    pub fn pipe(
        &self,
        [a, b]: [&Station; 2],
        first: &Profile,
        last: Option<&Profile>,
        beyond: f64,
    ) -> Answer<MakePipeShell> {
        let edge = edge(&self.curve, a.u, b.u)?;
        let mut guide = (a.u - beyond, b.u + beyond);
        if !self.guide.is_periodic() {
            guide.0 = guide.0.max(self.guide.first_parameter());
            guide.1 = guide.1.min(self.guide.last_parameter());
        }
        let guide = wire(&[self::edge(&self.guide, guide.0, guide.1)?])?;
        let first = first.at(a)?;
        let last = last.map(|last| last.at(b)).transpose()?;
        let mut sections = vec![(&first, Some(first_vertex(&edge, true)))];
        sections.extend(
            last.as_ref()
                .map(|last| (last, Some(last_vertex(&edge, true)))),
        );
        // A few segments for each span of the spine, or the walls do not follow it.
        let inside = self.knots.iter().filter(|&&u| u > a.u && u < b.u).count();
        let segments = (4 * (inside + 1)).max(30) as i32;
        let spine = wire(std::slice::from_ref(&edge))?;
        pipe(&spine, Kept::Towards(&guide), &sections, Some(segments))
    }
}

fn edge(curve: &HCurve, from: f64, to: f64) -> Answer<Edge> {
    let made = MakeEdge::curve_params(curve, from, to)?;
    if !made.is_done() {
        fail!("could not build the spine edge ({:?})", made.error());
    }
    Ok(made.edge()?.clone())
}

fn spans(curve: &BSplineCurve) -> usize {
    curve.knots().len() - 1
}

/// `k` parts of `n` of the way from `from` to `to`, and exactly there at the end.
fn share(from: f64, to: f64, k: usize, n: usize) -> f64 {
    match k == n {
        true => to,
        false => from + (to - from) * k as f64 / n as f64,
    }
}

/// The part of `spine` from `from` to `to`, with its parameters. In a loop it may go over the end into the next
/// lap. The curve is the same: only knots are added at both ends.
fn cut_out(spine: &BSplineCurve, from: f64, to: f64) -> Answer<BSplineCurve> {
    let (first, last) = (spine.first_parameter(), spine.last_parameter());
    let closed = spine.is_periodic();
    let length = last - first;
    let slack = 1e-9 * length.max(1.0);
    let ends_well = match closed {
        true => from < last && to - from <= length + slack,
        false => to <= last + slack,
    };
    if !(from.is_finite() && to.is_finite() && to > from && from >= first - slack && ends_well) {
        fail!("the stretch to sweep lies outside the spine");
    }
    let from = from.max(first);
    let to = to.min(if closed { from + length } else { last });
    let mut part = spine.clone();
    part.segment(from, to, occt_gp::precision::p_confusion())?;
    if part.is_periodic() {
        part.set_not_periodic();
    }
    let kept = |a: f64, b: f64| (a - b).abs() <= slack;
    if !kept(part.first_parameter(), from) || !kept(part.last_parameter(), to) {
        fail!("the spine stretch lost its parameters");
    }
    Ok(part)
}

/// The profiles swept along `path` with `up` upwards: one all along, or one at each of its points. `part`: from
/// where to where on the spine, if not all of it.
pub(super) fn swept(
    path: &PointPath,
    up: &UpField,
    profiles: &[Profile],
    part: Option<(f64, f64)>,
) -> Answer<Shape> {
    let n = path.points.len();
    let [profile, others @ ..] = profiles else {
        fail!("a sweep needs a section");
    };
    let varying = !others.is_empty();
    if varying && (profiles.len() != n || n > 256) {
        fail!("a varying sweep needs one section per path point (at most 256)");
    }
    if varying && part.is_some() {
        fail!("a varying sweep cannot be cut to a stretch");
    }
    let mut curve = path.spine()?;
    // The curvature of a loop's spine jumps at its end, and a wall across that place rings. So a stretch that
    // goes over it gets a station there, and is cut.
    let mut jump = None;
    if let Some((from, to)) = part {
        jump = path.closed.then_some(curve.last_parameter());
        curve = cut_out(&curve, from, to)?;
    }
    // A part of a loop is an open sweep.
    let closed = path.closed && part.is_none();
    let (from, to) = (curve.first_parameter(), curve.last_parameter());
    jump = jump.filter(|&u| u > from && u < to);

    let n_stations = (spans(&curve) * STATIONS).clamp(LEAST_STATIONS, MOST_STATIONS);
    let share_of = |u: f64| (n_stations as f64 * (u - from) / (to - from)).round() as usize;
    let jump = jump.map(|u| (u, share_of(u).clamp(1, n_stations - 1)));
    let parameter = |k: usize| match jump {
        Some((u, j)) if k <= j => share(from, u, k, j),
        Some((u, j)) => share(u, to, k - j, n_stations - j),
        None => share(from, to, k, n_stations),
    };
    let station = |u: f64| Station::upright(&curve, u, &up.at(u));
    let stations = (0..=n_stations).map(|k| station(parameter(k)));
    let mut stations = stations.collect::<Answer<Vec<Station>>>()?;
    for s in &stations {
        work::tick();
        if !varying {
            profile.require_no_fold(s)?;
            continue;
        }
        // Both profiles beside the place.
        let next = path
            .params
            .partition_point(|p| *p <= s.u)
            .min(path.params.len() - 1);
        let bend = s.bend();
        let reach = profiles[next - 1].reach_into(bend);
        if reach.max(profiles[next % n].reach_into(bend)) >= FOLDS {
            fail!(
                "the section envelope reaches the bend at {}; insert a smaller section near the bend or \
                 increase the bend radius",
                at(&s.p)
            );
        }
    }

    let cuts = cuts(&stations, curve.knots(), closed, jump.map(|(_, k)| k))?;
    if closed {
        // The last station is the first one, to the last bit.
        let end = stations[n_stations].u;
        stations[n_stations] = Station {
            u: end,
            ..stations[0]
        };
    }
    let bend = stations
        .iter()
        .map(|s| s.bend().modulus())
        .fold(0.0, f64::max);
    let guided = Guided::new(curve.clone(), |u| up.at(u), bend, closed)?;
    let beyond = 4.0 * (to - from) / n_stations as f64;
    let caps = |ends: [(&Profile, &Station); 2]| {
        let ends = ends.iter().filter(|_| !closed);
        ends.map(|(profile, s)| cap(&profile.at(s)?))
            .collect::<Answer<Vec<Shape>>>()
    };

    if varying {
        let seats = path.params.iter().enumerate().map(|(i, &u)| {
            // (The end of a loop is its beginning.)
            let first = station(path.params[i % n])?;
            Ok(Station { u, ..first })
        });
        let seats = seats.collect::<Answer<Vec<Station>>>()?;
        let pipes = seats.windows(2).enumerate().map(|(i, ends)| {
            let last = &profiles[(i + 1) % n];
            guided.pipe([&ends[0], &ends[1]], &profiles[i], Some(last), beyond)
        });
        let mut pipes = pipes.collect::<Answer<Vec<MakePipeShell>>>()?;
        let solid = match pipes.pop() {
            Some(only) if pipes.is_empty() => capped(only)?,
            last => {
                pipes.extend(last);
                let walls: Vec<Walls> = pipes.iter().map(walls).collect();
                let ends = [(&profiles[0], &seats[0]), (&profiles[n - 1], &seats[n - 1])];
                sewn(&walls, &caps(ends)?, false)?
            }
        };
        require_no_crossing(&solid, "the swept solid")?;
        return Ok(solid);
    }

    // The kernel cannot turn the section along many turns at once, nor along a closed spine. So the sweep is
    // made of stretches.
    let whole = [&stations[0], &stations[n_stations]];
    if cuts.len() == 2 {
        return capped(guided.pipe(whole, profile, None, beyond)?);
    }
    let stretches: Vec<&[Station]> = cuts.windows(2).map(|c| &stations[c[0]..=c[1]]).collect();
    let walls = stretches.iter().map(|stretch| {
        let ends = [&stretch[0], &stretch[stretch.len() - 1]];
        Ok(walls(&guided.pipe(ends, profile, Some(profile), beyond)?))
    });
    let walls = walls.collect::<Answer<Vec<Walls>>>()?;
    Stretches {
        stations: stretches,
        turned: None,
        closed,
        reach: profile.reach(),
    }
    .require_apart(|_, ends| capped(guided.pipe(ends, profile, None, beyond)?))?;
    sewn(&walls, &caps(whole.map(|s| (profile, s)))?, false)
}

/// The stations at which a sweep is cut into stretches, the first and the last among them. Each turns by
/// [`TURN`] at most, has [`SPANS`] spans of the spine at most, and has about the same share of both. A loop has
/// four or more. There is a cut at `jump`.
fn cuts(
    stations: &[Station],
    knots: &[f64],
    closed: bool,
    jump: Option<usize>,
) -> Answer<Vec<usize>> {
    let mut inner = knots[1..knots.len() - 1].iter().peekable();
    let mut work = vec![0.0];
    for (k, pair) in stations.windows(2).enumerate() {
        work::tick();
        let mut passed = 0;
        while inner.next_if(|&&knot| knot <= pair[1].u).is_some() {
            work::tick();
            passed += 1;
        }
        let turned = pair[0].d1.angle(&pair[1].d1)?;
        work.push(work[k] + turned / TURN + f64::from(passed) / SPANS);
    }
    let last = stations.len() - 1;
    let n = ((work[last] + 1.0 / SPANS - 1e-9).ceil() as usize).max(if closed { 4 } else { 1 });
    if n > last {
        fail!("the path turns too often for its {last} stations");
    }
    let mut cuts = vec![0];
    for j in 1..n {
        work::tick();
        let share = work[last] * j as f64 / n as f64;
        let k = work.partition_point(|w| *w < share);
        cuts.push(k.max(cuts[j - 1] + 1).min(last - (n - j)));
    }
    cuts.push(last);
    if let Some(jump) = jump {
        if let Err(place) = cuts.binary_search(&jump) {
            cuts.insert(place, jump);
        }
    }
    Ok(cuts)
}
