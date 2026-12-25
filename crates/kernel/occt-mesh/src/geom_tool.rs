// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_GeomTool (ModelingAlgorithms/TKMesh/BRepMesh): crossings of segments, normals, and the size of the cells.

use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::{CurveType, SurfaceType};
use occt_gp::{gp, precision, Dir, Lin, Pnt, Pnt2d, Vec3, XY};
use occt_topo::top_abs::Orientation;

use crate::cslib::normal_d2;
use occt_geom::cslib::{self, DerivativeStatus};
use crate::error::Result;

/// `BRepMesh_GeomTool::IntFlag`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntFlag {
    NoIntersection,
    Cross,
    EndPointTouch,
    PointOnSegment,
    Glued,
    Same,
}

/// `BRepMesh_GeomTool::SquareDeflectionOfSegment`.
#[inline]
pub fn square_deflection_of_segment(first: &Pnt, last: &Pnt, mid: &Pnt) -> f64 {
    if first.square_distance(last) > precision::square_confusion() {
        if let Ok(d) = Dir::from_vec(Vec3::from_points(first, last)) {
            let lin = Lin::from_pnt_dir(*first, d);
            return lin.square_distance(mid);
        }
    }
    first.square_distance(mid)
}

/// `BRepMesh_GeomTool::Normal`.
pub fn normal(surface: &BRepAdaptorSurface, u: f64, v: f64) -> Option<(Pnt, Dir)> {
    let d1 = surface.d1(u, v).ok()?;
    let mut p = d1.p;
    let (status, mut n) = cslib::normal(&d1.d1u, &d1.d1v, precision::angular());
    let mut is_ok = true;
    if status != DerivativeStatus::Done {
        let d2 = surface.d2(u, v).ok()?;
        p = d2.p;
        let (done, _, n2) = normal_d2(&d2.d1u, &d2.d1v, &d2.d2u, &d2.d2v, &d2.d2uv, precision::angular());
        is_ok = done;
        n = n2;
    }
    if !is_ok {
        return None;
    }
    let mut dir = n?;
    if surface.face().orientation() == Orientation::Reversed {
        dir.reverse();
    }
    Some((p, dir))
}

/// `BRepMesh_GeomTool::IntLinLin`.
pub fn int_lin_lin(
    start1: &XY,
    end1: &XY,
    start2: &XY,
    end2: &XY,
) -> (IntFlag, XY, [f64; 2]) {
    let vec1 = end1.subtracted(*start1);
    let vec2 = end2.subtracted(*start2);
    let vec_o1o2 = start2.subtracted(*start1);

    let cross_d1d2 = vec1.crossed(vec2);
    let cross_d1d3 = vec_o1o2.crossed(vec2);

    let prec = gp::resolution();
    if cross_d1d2.abs() < prec {
        if cross_d1d3.abs() < prec {
            return (IntFlag::Same, XY::new(0.0, 0.0), [0.0, 0.0]);
        }
        return (IntFlag::NoIntersection, XY::new(0.0, 0.0), [0.0, 0.0]);
    }

    let p0 = cross_d1d3 / cross_d1d2;
    let int_pnt = start1.added(vec1.multiplied(p0));
    let cross_d2d3 = vec_o1o2.crossed(vec1);
    let p1 = cross_d2d3 / cross_d1d2;

    (IntFlag::Cross, int_pnt, [p0, p1])
}

/// `BRepMesh_GeomTool::classifyPoint`.
fn classify_point(point1: &XY, point2: &XY, check: &XY) -> i32 {
    let p1 = point2.subtracted(*point1);
    let p2 = check.subtracted(*point1);

    let prec = precision::p_confusion();
    let sq_prec = prec * prec;
    let mut dist = p1.crossed(p2).abs();
    if dist > prec {
        dist = (dist * dist) / p1.square_modulus();
        if dist > sq_prec {
            return 0;
        }
    }

    let mult = p1.multiplied_xy(p2);
    if mult.x() < 0.0 || mult.y() < 0.0 {
        return 0;
    }

    if p1.square_modulus() < p2.square_modulus() {
        return 0;
    }

    if check.is_equal(point1, prec) || check.is_equal(point2, prec) {
        return -1;
    }

    1
}

/// `BRepMesh_GeomTool::IntSegSeg`.
pub fn int_seg_seg(
    start1: &XY,
    end1: &XY,
    start2: &XY,
    end2: &XY,
    consider_end_point_touch: bool,
    consider_point_on_segment: bool,
) -> (IntFlag, Pnt2d) {
    let h = [
        classify_point(start1, end1, start2),
        classify_point(start1, end1, end2),
        classify_point(start2, end2, start1),
        classify_point(start2, end2, end1),
    ];
    let pos_hash = h[0] + h[1] + h[2] + h[3];

    if h[0] < 0 || h[1] < 0 {
        if pos_hash == -1 {
            return (IntFlag::Glued, Pnt2d::new(0.0, 0.0));
        }
        if consider_end_point_touch {
            return (IntFlag::EndPointTouch, Pnt2d::new(0.0, 0.0));
        }
        return (IntFlag::NoIntersection, Pnt2d::new(0.0, 0.0));
    }

    if pos_hash == 1 {
        if consider_point_on_segment {
            let p = if h[0] == 1 {
                *start1
            } else if h[1] == 1 {
                *end1
            } else if h[2] == 1 {
                *start2
            } else {
                *end2
            };
            return (IntFlag::PointOnSegment, Pnt2d::from_xy(p));
        }
        return (IntFlag::NoIntersection, Pnt2d::new(0.0, 0.0));
    } else if pos_hash == 2 {
        return (IntFlag::Glued, Pnt2d::new(0.0, 0.0));
    }

    let (int_flag, int_xy, param) = int_lin_lin(start1, end1, start2, end2);
    if int_flag == IntFlag::NoIntersection {
        return (IntFlag::NoIntersection, Pnt2d::from_xy(int_xy));
    }

    if int_flag == IntFlag::Same {
        if pos_hash < -2 {
            return (IntFlag::Same, Pnt2d::from_xy(int_xy));
        } else if pos_hash == -1 {
            return (IntFlag::Glued, Pnt2d::from_xy(int_xy));
        }
        return (IntFlag::NoIntersection, Pnt2d::from_xy(int_xy));
    }

    let prec = precision::p_confusion();
    let end_prec = 1.0 - prec;
    for p in param {
        if p < prec || p > end_prec {
            return (IntFlag::NoIntersection, Pnt2d::from_xy(int_xy));
        }
    }

    (IntFlag::Cross, Pnt2d::from_xy(int_xy))
}

/// ComputeErrFactors
fn compute_err_factors(deflection: f64, face: &BRepAdaptorSurface) -> Result<(f64, f64)> {
    let (mut u, mut v) = (deflection * 10.0, deflection * 10.0);
    let s = face.surface();
    match face.get_type() {
        SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere | SurfaceType::Torus => {}
        SurfaceType::SurfaceOfExtrusion | SurfaceType::SurfaceOfRevolution => {
            let curve = s.basis_curve()?;
            if curve.get_type() == CurveType::BSplineCurve && curve.degree()? > 2 {
                v /= (curve.degree()? * curve.nb_knots()?) as f64;
            }
        }
        SurfaceType::BezierSurface => {
            if s.u_degree()? > 2 {
                u /= s.u_degree()? as f64;
            }
            if s.v_degree()? > 2 {
                v /= s.v_degree()? as f64;
            }
        }
        SurfaceType::BSplineSurface => {
            if s.u_degree()? > 2 {
                u /= (s.u_degree()? * s.nb_u_knots()?) as f64;
            }
            if s.v_degree()? > 2 {
                v /= (s.v_degree()? * s.nb_v_knots()?) as f64;
            }
        }
        _ => (u, v) = (1.0, 1.0),
    }
    Ok((u, v))
}

/// ceil(pow(2, log10(n))) as an int, which is the least one for what an int cannot hold.
fn cells_of(n: f64) -> i32 {
    let v = 2.0_f64.powf(n.log10()).ceil();
    if v < i32::MAX as f64 {
        v as i32
    } else {
        i32::MIN
    }
}

/// AdjustCellsCounts: along a direction in which the surface is straight the cells follow the number of vertices.
fn adjust_cells_counts(face: &BRepAdaptorSurface, nb_vertices: usize, (mut u, mut v): (i32, i32)) -> Result<(i32, i32)> {
    let by_vertices = cells_of(nb_vertices as f64);
    let s = face.surface();
    match face.get_type() {
        SurfaceType::OtherSurface => return Ok((-1, -1)),
        SurfaceType::Plane => (u, v) = (by_vertices, by_vertices),
        SurfaceType::Cylinder | SurfaceType::Cone => v = by_vertices,
        kind @ (SurfaceType::SurfaceOfExtrusion | SurfaceType::SurfaceOfRevolution) => {
            let curve = s.basis_curve()?;
            let is_straight = curve.get_type() == CurveType::Line
                || (curve.get_type() == CurveType::BSplineCurve && curve.degree()? < 2);
            if kind == SurfaceType::SurfaceOfExtrusion {
                if is_straight {
                    u = by_vertices;
                }
                v = by_vertices;
            } else if is_straight {
                v = by_vertices;
            }
        }
        SurfaceType::BezierSurface | SurfaceType::BSplineSurface => {
            if s.u_degree()? < 2 {
                u = by_vertices;
            }
            if s.v_degree()? < 2 {
                v = by_vertices;
            }
        }
        _ => {}
    }
    Ok((u.max(2), v.max(2)))
}

/// `BRepMesh_GeomTool::CellsCount`: into how many cells the circles of the triangles are to be sorted.
pub fn cells_count(
    surface: &BRepAdaptorSurface,
    vertices_nb: usize,
    deflection: f64,
    range_u: (f64, f64),
    range_v: (f64, f64),
    delta: (f64, f64),
) -> Result<(i32, i32)> {
    let (err_u, err_v) = compute_err_factors(deflection, surface)?;
    let (size_u, size_v) = (range_u.1 - range_u.0, range_v.1 - range_v.0);
    let cells = match surface.get_type() {
        SurfaceType::Torus => (cells_of(size_u / delta.0), cells_of(size_v / delta.1)),
        SurfaceType::Cylinder => (cells_of(size_u / delta.0 / size_v), cells_of(size_v / err_v)),
        _ => (cells_of(size_u / delta.0 / err_u), cells_of(size_v / delta.1 / err_v)),
    };
    adjust_cells_counts(surface, vertices_nb, cells)
}
