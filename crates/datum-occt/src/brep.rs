//! The flat record the shim's `describe_brep` writes and `brep_rebuild` reads (layout in
//! `shim.cpp`, "the kernel-neutral B-rep description"), to and from
//! [`datum_core::geom::BrepDesc`]. Decoding checks every count and index; a malformed record
//! is an `Err`, never a panic.

use datum_core::geom::{
    BSplineCurve2, BSplineCurve3, BSplineSurface, BrepCoedge, BrepCurve, BrepCurve2d, BrepDesc,
    BrepEdge, BrepFace, BrepFrame, BrepLoop, BrepPcurve, BrepShell, BrepSolid, BrepSurface,
    BrepVertex,
};

/// The record version both sides write first.
const VERSION: f64 = 1.0;

struct Reader<'a> {
    data: &'a [f64],
    at: usize,
}

impl Reader<'_> {
    fn next(&mut self) -> Result<f64, String> {
        let v = *self
            .data
            .get(self.at)
            .ok_or("the B-rep record ends early")?;
        self.at += 1;
        if v.is_finite() {
            Ok(v)
        } else {
            Err("the B-rep record holds a non-finite number".into())
        }
    }
    /// A count or index below `bound`.
    fn index(&mut self, bound: usize) -> Result<usize, String> {
        let v = self.next()?;
        if v < 0.0 || v.fract() != 0.0 || v >= bound as f64 {
            return Err(format!(
                "the B-rep record holds {v} where an index below {bound} belongs"
            ));
        }
        Ok(v as usize)
    }
    /// A count no larger than the rest of the record could hold.
    fn count(&mut self) -> Result<usize, String> {
        let left = self.data.len() - self.at;
        self.index(left + 1)
    }
    fn flag(&mut self) -> Result<bool, String> {
        Ok(self.next()? != 0.0)
    }
    fn p3(&mut self) -> Result<[f64; 3], String> {
        Ok([self.next()?, self.next()?, self.next()?])
    }
    fn p2(&mut self) -> Result<[f64; 2], String> {
        Ok([self.next()?, self.next()?])
    }
    fn frame(&mut self) -> Result<BrepFrame, String> {
        Ok(BrepFrame {
            origin: self.p3()?,
            x: self.p3()?,
            y: self.p3()?,
            z: self.p3()?,
        })
    }
    fn reals(&mut self, n: usize) -> Result<Vec<f64>, String> {
        (0..n).map(|_| self.next()).collect()
    }
    fn mults(&mut self, n: usize) -> Result<Vec<u32>, String> {
        (0..n)
            .map(|_| self.index(1 << 20).map(|m| m as u32))
            .collect()
    }
}

/// `[degree, periodic, rational, n, k, poles(dim * n), weights, knots, mults]`.
struct Spline<P> {
    degree: u32,
    periodic: bool,
    poles: Vec<P>,
    weights: Option<Vec<f64>>,
    knots: Vec<f64>,
    mults: Vec<u32>,
}

fn spline<P>(
    r: &mut Reader,
    pole: impl Fn(&mut Reader) -> Result<P, String>,
) -> Result<Spline<P>, String> {
    let degree = r.index(64)? as u32;
    let periodic = r.flag()?;
    let rational = r.flag()?;
    let n = r.count()?;
    let k = r.count()?;
    let poles = (0..n).map(|_| pole(r)).collect::<Result<Vec<_>, _>>()?;
    let weights = if rational { Some(r.reals(n)?) } else { None };
    Ok(Spline {
        degree,
        periodic,
        poles,
        weights,
        knots: r.reals(k)?,
        mults: r.mults(k)?,
    })
}

fn curve3(r: &mut Reader) -> Result<Option<BrepCurve>, String> {
    Ok(Some(match r.index(7)? {
        0 => return Ok(None),
        1 => BrepCurve::Line {
            origin: r.p3()?,
            dir: r.p3()?,
        },
        2 => BrepCurve::Circle {
            frame: r.frame()?,
            radius: r.next()?,
        },
        3 => BrepCurve::Ellipse {
            frame: r.frame()?,
            major_radius: r.next()?,
            minor_radius: r.next()?,
        },
        4 => {
            let s = spline(r, |r| r.p3())?;
            BrepCurve::BSpline(BSplineCurve3 {
                degree: s.degree,
                poles: s.poles,
                weights: s.weights,
                knots: s.knots,
                mults: s.mults,
                periodic: s.periodic,
            })
        }
        5 => BrepCurve::Hyperbola {
            frame: r.frame()?,
            major_radius: r.next()?,
            minor_radius: r.next()?,
        },
        _ => BrepCurve::Parabola {
            frame: r.frame()?,
            focal: r.next()?,
        },
    }))
}

fn curve2(r: &mut Reader) -> Result<BrepCurve2d, String> {
    Ok(match r.index(7)? {
        1 => BrepCurve2d::Line {
            origin: r.p2()?,
            dir: r.p2()?,
        },
        2 => BrepCurve2d::Circle {
            center: r.p2()?,
            x: r.p2()?,
            y: r.p2()?,
            radius: r.next()?,
        },
        3 => BrepCurve2d::Ellipse {
            center: r.p2()?,
            x: r.p2()?,
            y: r.p2()?,
            major_radius: r.next()?,
            minor_radius: r.next()?,
        },
        4 => {
            let s = spline(r, |r| r.p2())?;
            BrepCurve2d::BSpline(BSplineCurve2 {
                degree: s.degree,
                poles: s.poles,
                weights: s.weights,
                knots: s.knots,
                mults: s.mults,
                periodic: s.periodic,
            })
        }
        5 => BrepCurve2d::Hyperbola {
            center: r.p2()?,
            x: r.p2()?,
            y: r.p2()?,
            major_radius: r.next()?,
            minor_radius: r.next()?,
        },
        6 => BrepCurve2d::Parabola {
            center: r.p2()?,
            x: r.p2()?,
            y: r.p2()?,
            focal: r.next()?,
        },
        k => return Err(format!("the B-rep record holds pcurve kind {k}")),
    })
}

fn surface(r: &mut Reader) -> Result<BrepSurface, String> {
    Ok(match r.index(7)? {
        1 => BrepSurface::Plane { frame: r.frame()? },
        2 => BrepSurface::Cylinder {
            frame: r.frame()?,
            radius: r.next()?,
        },
        3 => BrepSurface::Cone {
            frame: r.frame()?,
            radius: r.next()?,
            semi_angle: r.next()?,
        },
        4 => BrepSurface::Sphere {
            frame: r.frame()?,
            radius: r.next()?,
        },
        5 => BrepSurface::Torus {
            frame: r.frame()?,
            major_radius: r.next()?,
            minor_radius: r.next()?,
        },
        6 => {
            let u_degree = r.index(64)? as u32;
            let v_degree = r.index(64)? as u32;
            let u_periodic = r.flag()?;
            let v_periodic = r.flag()?;
            let rational = r.flag()?;
            let nu = r.count()?;
            let nv = r.count()?;
            let nuk = r.count()?;
            let nvk = r.count()?;
            let n = nu
                .checked_mul(nv)
                .filter(|&n| n <= r.data.len())
                .ok_or("the B-rep record holds a B-spline surface of impossible size")?;
            let poles = (0..n).map(|_| r.p3()).collect::<Result<Vec<_>, _>>()?;
            let weights = if rational { Some(r.reals(n)?) } else { None };
            let u_knots = r.reals(nuk)?;
            let u_mults = r.mults(nuk)?;
            let v_knots = r.reals(nvk)?;
            let v_mults = r.mults(nvk)?;
            BrepSurface::BSpline(BSplineSurface {
                u_degree,
                v_degree,
                nu,
                nv,
                poles,
                weights,
                u_knots,
                u_mults,
                v_knots,
                v_mults,
                u_periodic,
                v_periodic,
            })
        }
        k => return Err(format!("the B-rep record holds surface kind {k}")),
    })
}

/// Decode the shim's `describe_brep` record (and check the result with
/// [`BrepDesc::validate`]).
pub(crate) fn decode(data: &[f64]) -> Result<BrepDesc, String> {
    let mut r = Reader { data, at: 0 };
    if r.next()? != VERSION {
        return Err("the B-rep record has an unknown version".into());
    }
    let nv = r.count()?;
    let mut d = BrepDesc::default();
    for _ in 0..nv {
        d.vertices.push(BrepVertex {
            point: r.p3()?,
            tolerance: r.next()?,
        });
    }
    let ne = r.count()?;
    for _ in 0..ne {
        let start = r.index(nv)?;
        let end = r.index(nv)?;
        let tolerance = r.next()?;
        let range = [r.next()?, r.next()?];
        d.edges.push(BrepEdge {
            curve: curve3(&mut r)?,
            range,
            start,
            end,
            tolerance,
        });
    }
    let nf = r.count()?;
    for _ in 0..nf {
        let reversed = r.flag()?;
        let tolerance = r.next()?;
        let surface = surface(&mut r)?;
        let nl = r.count()?;
        let mut loops = Vec::with_capacity(nl);
        for _ in 0..nl {
            let nc = r.count()?;
            let mut coedges = Vec::with_capacity(nc);
            for _ in 0..nc {
                let edge = r.index(ne)?;
                let reversed = r.flag()?;
                let pcurve = if r.flag()? {
                    let range = [r.next()?, r.next()?];
                    Some(BrepPcurve {
                        curve: curve2(&mut r)?,
                        range,
                    })
                } else {
                    None
                };
                coedges.push(BrepCoedge {
                    edge,
                    reversed,
                    pcurve,
                });
            }
            loops.push(BrepLoop { coedges });
        }
        d.faces.push(BrepFace {
            surface,
            reversed,
            loops,
            tolerance,
        });
    }
    let nsh = r.count()?;
    for _ in 0..nsh {
        let closed = r.flag()?;
        let n = r.count()?;
        let faces = (0..n).map(|_| r.index(nf)).collect::<Result<Vec<_>, _>>()?;
        d.shells.push(BrepShell { faces, closed });
    }
    let nso = r.count()?;
    for _ in 0..nso {
        let n = r.count()?;
        let shells = (0..n)
            .map(|_| r.index(nsh))
            .collect::<Result<Vec<_>, _>>()?;
        d.solids.push(BrepSolid { shells });
    }
    let nl = r.count()?;
    d.loose_faces = (0..nl)
        .map(|_| r.index(nf))
        .collect::<Result<Vec<_>, _>>()?;
    if r.at != data.len() {
        return Err("the B-rep record has trailing data".into());
    }
    d.validate()?;
    Ok(d)
}

fn put3(out: &mut Vec<f64>, p: &[f64; 3]) {
    out.extend_from_slice(p);
}

fn put_frame(out: &mut Vec<f64>, f: &BrepFrame) {
    put3(out, &f.origin);
    put3(out, &f.x);
    put3(out, &f.y);
    put3(out, &f.z);
}

#[allow(clippy::too_many_arguments)]
fn put_spline<P>(
    out: &mut Vec<f64>,
    degree: u32,
    periodic: bool,
    poles: &[P],
    weights: &Option<Vec<f64>>,
    knots: &[f64],
    mults: &[u32],
    pole: impl Fn(&mut Vec<f64>, &P),
) {
    out.push(degree as f64);
    out.push(f64::from(u8::from(periodic)));
    out.push(f64::from(u8::from(weights.is_some())));
    out.push(poles.len() as f64);
    out.push(knots.len() as f64);
    for p in poles {
        pole(out, p);
    }
    if let Some(w) = weights {
        out.extend_from_slice(w);
    }
    out.extend_from_slice(knots);
    out.extend(mults.iter().map(|&m| m as f64));
}

fn put_curve2(out: &mut Vec<f64>, c: &BrepCurve2d) {
    match c {
        BrepCurve2d::Line { origin, dir } => {
            out.push(1.0);
            out.extend_from_slice(origin);
            out.extend_from_slice(dir);
        }
        BrepCurve2d::Circle {
            center,
            x,
            y,
            radius,
        } => {
            out.push(2.0);
            for p in [center, x, y] {
                out.extend_from_slice(p);
            }
            out.push(*radius);
        }
        BrepCurve2d::Ellipse {
            center,
            x,
            y,
            major_radius,
            minor_radius,
        } => {
            out.push(3.0);
            for p in [center, x, y] {
                out.extend_from_slice(p);
            }
            out.push(*major_radius);
            out.push(*minor_radius);
        }
        BrepCurve2d::Hyperbola {
            center,
            x,
            y,
            major_radius,
            minor_radius,
        } => {
            out.push(5.0);
            for p in [center, x, y] {
                out.extend_from_slice(p);
            }
            out.push(*major_radius);
            out.push(*minor_radius);
        }
        BrepCurve2d::Parabola {
            center,
            x,
            y,
            focal,
        } => {
            out.push(6.0);
            for p in [center, x, y] {
                out.extend_from_slice(p);
            }
            out.push(*focal);
        }
        BrepCurve2d::BSpline(b) => {
            out.push(4.0);
            put_spline(
                out,
                b.degree,
                b.periodic,
                &b.poles,
                &b.weights,
                &b.knots,
                &b.mults,
                |o, p| o.extend_from_slice(p),
            );
        }
    }
}

/// Encode a description as the record the shim's `brep_rebuild` reads.
pub(crate) fn encode(d: &BrepDesc) -> Vec<f64> {
    let mut out = vec![VERSION, d.vertices.len() as f64];
    for v in &d.vertices {
        put3(&mut out, &v.point);
        out.push(v.tolerance);
    }
    out.push(d.edges.len() as f64);
    for e in &d.edges {
        out.extend_from_slice(&[
            e.start as f64,
            e.end as f64,
            e.tolerance,
            e.range[0],
            e.range[1],
        ]);
        match &e.curve {
            None => out.push(0.0),
            Some(BrepCurve::Line { origin, dir }) => {
                out.push(1.0);
                put3(&mut out, origin);
                put3(&mut out, dir);
            }
            Some(BrepCurve::Circle { frame, radius }) => {
                out.push(2.0);
                put_frame(&mut out, frame);
                out.push(*radius);
            }
            Some(BrepCurve::Ellipse {
                frame,
                major_radius,
                minor_radius,
            }) => {
                out.push(3.0);
                put_frame(&mut out, frame);
                out.push(*major_radius);
                out.push(*minor_radius);
            }
            Some(BrepCurve::Hyperbola {
                frame,
                major_radius,
                minor_radius,
            }) => {
                out.push(5.0);
                put_frame(&mut out, frame);
                out.push(*major_radius);
                out.push(*minor_radius);
            }
            Some(BrepCurve::Parabola { frame, focal }) => {
                out.push(6.0);
                put_frame(&mut out, frame);
                out.push(*focal);
            }
            Some(BrepCurve::BSpline(b)) => {
                out.push(4.0);
                put_spline(
                    &mut out, b.degree, b.periodic, &b.poles, &b.weights, &b.knots, &b.mults, put3,
                );
            }
        }
    }
    out.push(d.faces.len() as f64);
    for f in &d.faces {
        out.push(f64::from(u8::from(f.reversed)));
        out.push(f.tolerance);
        match &f.surface {
            BrepSurface::Plane { frame } => {
                out.push(1.0);
                put_frame(&mut out, frame);
            }
            BrepSurface::Cylinder { frame, radius } => {
                out.push(2.0);
                put_frame(&mut out, frame);
                out.push(*radius);
            }
            BrepSurface::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                out.push(3.0);
                put_frame(&mut out, frame);
                out.push(*radius);
                out.push(*semi_angle);
            }
            BrepSurface::Sphere { frame, radius } => {
                out.push(4.0);
                put_frame(&mut out, frame);
                out.push(*radius);
            }
            BrepSurface::Torus {
                frame,
                major_radius,
                minor_radius,
            } => {
                out.push(5.0);
                put_frame(&mut out, frame);
                out.push(*major_radius);
                out.push(*minor_radius);
            }
            BrepSurface::BSpline(b) => {
                out.push(6.0);
                out.extend_from_slice(&[
                    b.u_degree as f64,
                    b.v_degree as f64,
                    f64::from(u8::from(b.u_periodic)),
                    f64::from(u8::from(b.v_periodic)),
                    f64::from(u8::from(b.weights.is_some())),
                    b.nu as f64,
                    b.nv as f64,
                    b.u_knots.len() as f64,
                    b.v_knots.len() as f64,
                ]);
                for p in &b.poles {
                    put3(&mut out, p);
                }
                if let Some(w) = &b.weights {
                    out.extend_from_slice(w);
                }
                out.extend_from_slice(&b.u_knots);
                out.extend(b.u_mults.iter().map(|&m| m as f64));
                out.extend_from_slice(&b.v_knots);
                out.extend(b.v_mults.iter().map(|&m| m as f64));
            }
        }
        out.push(f.loops.len() as f64);
        for l in &f.loops {
            out.push(l.coedges.len() as f64);
            for c in &l.coedges {
                out.push(c.edge as f64);
                out.push(f64::from(u8::from(c.reversed)));
                match &c.pcurve {
                    None => out.push(0.0),
                    Some(p) => {
                        out.extend_from_slice(&[1.0, p.range[0], p.range[1]]);
                        put_curve2(&mut out, &p.curve);
                    }
                }
            }
        }
    }
    out.push(d.shells.len() as f64);
    for s in &d.shells {
        out.push(f64::from(u8::from(s.closed)));
        out.push(s.faces.len() as f64);
        out.extend(s.faces.iter().map(|&f| f as f64));
    }
    out.push(d.solids.len() as f64);
    for s in &d.solids {
        out.push(s.shells.len() as f64);
        out.extend(s.shells.iter().map(|&k| k as f64));
    }
    out.push(d.loose_faces.len() as f64);
    out.extend(d.loose_faces.iter().map(|&f| f as f64));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_truncated_or_padded_record_is_an_error() {
        assert!(decode(&[]).is_err());
        assert!(decode(&[2.0]).is_err());
        let empty = encode(&BrepDesc::default());
        assert_eq!(decode(&empty), Ok(BrepDesc::default()));
        let mut padded = empty.clone();
        padded.push(0.0);
        assert!(decode(&padded).unwrap_err().contains("trailing"));
        let mut huge = vec![VERSION, 1e18];
        huge.extend_from_slice(&empty[2..]);
        assert!(decode(&huge).is_err());
        assert!(decode(&[VERSION, f64::NAN]).is_err());
    }
}
