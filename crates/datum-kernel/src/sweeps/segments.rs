//! Sweeps along lines, arcs and splines in a row.

use std::f64::consts::FRAC_PI_2;

use occt_brepfill::api::MakePipeShell;
use occt_geom::{BSplineCurve, GeomCurve};
use occt_gp::{gp, Ax1, Dir, Pnt, Trsf, Vec3, XYZ};
use occt_parallel::work;
use occt_prim::prism::MakePrism;
use occt_prim::MakeRevol;
use occt_topo::Shape;

use super::along::{Guided, LEAST_STATIONS};
use super::apart::Stretches;
use super::spine::{spline_through, Profile, Station};
use super::stretch::{cap, capped, sewn, walls, Walls};
use super::TURN;
use crate::error::{fail, Answer};
use crate::primitives::valid_positive_solid;

/// The way along a piece of the path.
enum Way {
    Line,
    Arc {
        axis: Ax1,
        angle: f64,
    },
    /// The part of a spline from the parameter `from` on, with Z upwards.
    Spline {
        curve: BSplineCurve,
        guided: Guided,
        from: f64,
    },
}

/// A piece of the path. Its parameter goes from 0 to `length`: along a line and an arc the length, along a
/// spline its own.
struct Piece {
    way: Way,
    length: f64,
    start: Station,
    end: Station,
}

impl Piece {
    /// The station `k` parts of `n` of the way.
    fn station(&self, k: usize, n: usize) -> Answer<Station> {
        if k == 0 {
            return Ok(self.start);
        }
        if k == n {
            return Ok(self.end);
        }
        let u = self.length * k as f64 / n as f64;
        let motion = match &self.way {
            Way::Line => Trsf::translation(&(Vec3::from_dir(&self.start.along) * u)),
            Way::Arc { axis, angle } => Trsf::rotation(axis, angle * u / self.length),
            Way::Spline { curve, from, .. } => {
                let there = Station::upright(curve, from + u, &Vec3::from_dir(&gp::DZ))?;
                return Ok(Station { u, ..there });
            }
        };
        Ok(Station {
            u,
            ..self.start.moved(&motion)
        })
    }

    /// Stations that part the piece so that nothing between two of them turns by more than `turn` (rad).
    fn parts(&self, turn: f64) -> usize {
        let all = match self.way {
            Way::Arc { angle, .. } => angle,
            // It turns one way, by half a turn at most. Of parts with the same length, the one at the narrow
            // end turns nearly twice its share.
            _ => 2.0 * self.start.along.angle(&self.end.along),
        };
        ((all / turn - 1e-9).ceil() as usize).max(1)
    }

    /// The sweep along a part of a spline. None on a line and an arc.
    fn pipe(&self, [a, b]: [&Station; 2], profile: &Profile) -> Answer<Option<MakePipeShell>> {
        let Way::Spline { guided, from, .. } = &self.way else {
            return Ok(None);
        };
        let on_spline = |s: &Station| Station {
            u: s.u + from,
            ..*s
        };
        let beyond = 4.0 * (b.u - a.u) / LEAST_STATIONS as f64;
        let ends = [&on_spline(a), &on_spline(b)];
        Ok(Some(guided.pipe(ends, profile, Some(profile), beyond)?))
    }

    /// `section`, a wire or a face at station `a`, drawn along the line or turned round the arc to `b`.
    fn drawn(&self, section: &Shape, [a, b]: [&Station; 2]) -> Answer<Shape> {
        Ok(match &self.way {
            Way::Arc { axis, angle } => {
                MakeRevol::new(section, axis, angle * (b.u - a.u) / self.length, false)?.shape
            }
            _ => MakePrism::new(section, &Vec3::from_points(&a.p, &b.p), false, true)?.shape,
        })
    }

    fn walls(&self, ends: [&Station; 2], profile: &Profile) -> Answer<Walls> {
        if let Some(pipe) = self.pipe(ends, profile)? {
            return Ok(walls(&pipe));
        }
        Ok(Walls {
            shell: self.drawn(&profile.at(ends[0])?, ends)?,
            error: 0.0,
        })
    }

    /// The solid between two stations.
    fn body(&self, ends: [&Station; 2], profile: &Profile) -> Answer<Shape> {
        if let Some(pipe) = self.pipe(ends, profile)? {
            return capped(pipe);
        }
        valid_positive_solid(self.drawn(&cap(&profile.at(ends[0])?)?, ends)?)
    }
}

/// Reads numbers one after the other.
struct Numbers<'a>(std::slice::Iter<'a, f64>);

impl Numbers<'_> {
    fn one(&mut self) -> Answer<f64> {
        match self.0.next() {
            Some(v) => Ok(*v),
            None => fail!("malformed segment path"),
        }
    }
    fn three(&mut self) -> Answer<XYZ> {
        Ok(XYZ::new(self.one()?, self.one()?, self.one()?))
    }
}

/// The section at a joint: its origin, its X and the tangent.
fn joint(numbers: &mut Numbers) -> Answer<Station> {
    let p = Pnt(numbers.three()?);
    let right = Dir::from_xyz(numbers.three()?)?;
    let along = Dir::from_xyz(numbers.three()?)?;
    Ok(Station {
        u: 0.0,
        p,
        d1: Vec3::from_dir(&along),
        d2: Vec3::default(),
        along,
        up: along.crossed(&right)?,
        right,
    })
}

/// The spline between two joints: how many points it has, where it starts and ends on it, the derivatives at
/// its ends, and for each point the parameter and the place.
fn spline(numbers: &mut Numbers, start: &mut Station, end: &mut Station) -> Answer<(Way, f64)> {
    let count = numbers.one()? as usize;
    let (from, to) = (numbers.one()?, numbers.one()?);
    let ends = [Vec3(numbers.three()?), Vec3(numbers.three()?)];
    let (mut points, mut params) = (Vec::new(), Vec::new());
    for _ in 0..count {
        work::tick();
        params.push(numbers.one()?);
        points.push(Pnt(numbers.three()?));
    }
    let curve = spline_through(&points, &params, false, Some(&ends))?;
    for (joint, u) in [(&mut *start, from), (&mut *end, to)] {
        let here = curve.d2(u)?;
        if here.p.distance(&joint.p) > 1e-7 {
            fail!("a transition's spline misses its joint");
        }
        (joint.d1, joint.d2) = (here.d1, here.d2);
    }
    let bend = start.bend().modulus().max(end.bend().modulus());
    let up = |_| Vec3::from_dir(&gp::DZ);
    let guided = Guided::new(curve.clone(), up, bend, false)?;
    let way = Way::Spline {
        curve,
        guided,
        from,
    };
    Ok((way, to - from))
}

/// The pieces of a path: `joints` has nine numbers for each joint, `kinds` a number for each piece (0 a line, 1
/// an arc, 2 a spline), and `data` what the arcs and splines are made of.
fn pieces(joints: &[f64], kinds: &[usize], data: &[f64]) -> Answer<Vec<Piece>> {
    if kinds.is_empty() || joints.len() != 9 * (kinds.len() + 1) {
        fail!("malformed segment path");
    }
    let mut joints = Numbers(joints.iter());
    let mut data = Numbers(data.iter());
    let mut next = joint(&mut joints)?;
    let mut pieces = Vec::with_capacity(kinds.len());
    for kind in kinds {
        work::tick();
        let mut start = next;
        next = joint(&mut joints)?;
        let mut end = next;
        let (way, length) = match kind {
            0 => (Way::Line, start.p.distance(&end.p)),
            1 => {
                let centre = Pnt(data.three()?);
                let axis = Ax1::new(centre, Dir::from_xyz(data.three()?)?);
                let angle = data.one()?;
                let radius = centre.distance(&start.p);
                for s in [&mut start, &mut end] {
                    s.d2 = Vec3::from_points(&s.p, &centre).divided(radius * radius);
                }
                (Way::Arc { axis, angle }, radius * angle)
            }
            _ => spline(&mut data, &mut start, &mut end)?,
        };
        if length <= 0.0 || !length.is_finite() {
            fail!("a piece of the path has no length");
        }
        end.u = length;
        pieces.push(Piece {
            way,
            length,
            start,
            end,
        });
    }
    Ok(pieces)
}

/// `profile` swept along the pieces ([`pieces`]). A wall along a line is that of a prism, and one round an arc
/// that of a solid of revolution.
pub(super) fn swept(
    profile: &Profile,
    joints: &[f64],
    kinds: &[usize],
    data: &[f64],
) -> Answer<Shape> {
    let pieces = pieces(joints, kinds, data)?;
    let length: f64 = pieces.iter().map(|piece| piece.length).sum();
    let reach = profile.reach();
    let step = (0.25 * reach).max(length / 20000.0);
    let mut owners = Vec::new();
    let mut stretches = Vec::new();
    let mut turned = vec![0.0];
    for piece in &pieces {
        work::tick();
        let parts = piece.parts(TURN);
        let steps = ((piece.length / parts as f64 / step).ceil() as usize).max(4);
        for part in 0..parts {
            work::tick();
            let stations = (part * steps..=(part + 1) * steps)
                .map(|k| piece.station(k, parts * steps))
                .collect::<Answer<Vec<Station>>>()?;
            let turn = stations[0].along.angle(&stations[steps].along);
            turned.push(turned[stretches.len()] + turn);
            stretches.push(stations);
            owners.push(piece);
        }
    }
    // On an arc the bend is the same everywhere, and on a transition it is narrowest at one end.
    for piece in &pieces {
        work::tick();
        profile.require_no_fold(&piece.start)?;
        profile.require_no_fold(&piece.end)?;
    }
    Stretches {
        stations: stretches.iter().map(Vec::as_slice).collect(),
        turned: Some(&turned),
        closed: false,
        reach,
    }
    .require_apart(|i, ends| owners[i].body(ends, profile))?;

    let mut all = Vec::new();
    for piece in &pieces {
        work::tick();
        let parts = match piece.way {
            Way::Arc { .. } => piece.parts(FRAC_PI_2),
            _ => piece.parts(TURN),
        };
        let ends = (0..=parts).map(|k| piece.station(k, parts));
        for ends in ends.collect::<Answer<Vec<Station>>>()?.windows(2) {
            work::tick();
            all.push(piece.walls([&ends[0], &ends[1]], profile)?);
        }
    }
    let (first, last) = (&pieces[0].start, &pieces[pieces.len() - 1].end);
    let caps = [cap(&profile.at(first)?)?, cap(&profile.at(last)?)?];
    sewn(&all, &caps, true)
}
