// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomBndLib surfaces (ModelingData/TKGeomBase/GeomBndLib, OCCT 8.0.2), which BndLib_AddSurface::Add / AddOptimal
//! delegate to: GeomBndLib_Surface's dispatch and the evaluators Plane, Cylinder, Cone, Sphere, Torus, BezierSurface,
//! BSplineSurface, SurfaceOfRevolution, SurfaceOfExtrusion, OffsetSurface and OtherSurface (points on a grid), with
//! GeomBndLib_SamplingHelpers.pxx. BoxOptimal looks for the extreme points (`occt_bndbase::optimal`) where Box is no
//! formula.

use crate::bndlib::{self, open_max, open_min, open_min_max};
use crate::error::{Error, Result};
use crate::geom_bnd_lib::{box_of, circle_arc_box, handle_box as curve_handle_box};
use crate::optimal::{nb_samples, surface_box_optimal as extreme_points, surface_local_extrema, SplineSize, SurfaceSource};
use crate::BndBox;
use occt_brepadaptor::grid_eval::{surface_grid, surface_grid_geom};
use occt_brepadaptor::SurfaceAdaptor;
use occt_geom::{
    BSplineSurface, BezierSurface, Curve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, OffsetSurface, Surface,
    SurfaceOfLinearExtrusion, SurfaceOfRevolution, SurfaceType, ToroidalSurface,
};
use occt_gp::precision::{angular, confusion, is_infinite, is_negative_infinite as neg_inf, is_positive_infinite as pos_inf, p_confusion, REAL_EPSILON};
use occt_gp::{elclib, elslib, precision, Ax2, Circ, Cone, Cylinder, Dir, Pln, Pnt, Sphere, Torus, Vec3, XYZ};
use std::f64::consts::PI;
use std::sync::Arc;

// ------------------------------------------------------------------------------------------- plane

fn plane_bary_center(pl: &Pln, umin: f64, umax: f64, vmin: f64, vmax: f64) -> Pnt {
    let (u1i, u2i, v1i, v2i) = (is_infinite(umin), is_infinite(umax), is_infinite(vmin), is_infinite(vmax));
    let u = if u1i && u2i {
        0.
    } else if u1i {
        umax - 10.
    } else if u2i {
        umin + 10.
    } else {
        (umin + umax) / 2.
    };
    let v = if v1i && v2i {
        0.
    } else if v1i {
        vmax - 10.
    } else if v2i {
        vmin + 10.
    } else {
        (vmin + vmax) / 2.
    };
    elslib::value_pln(u, v, pl)
}

/// GeomBndLib_Plane::Box(U1, U2, V1, V2, Tol).
pub fn plane_box(pl: &Pln, umin: f64, umax: f64, vmin: f64, vmax: f64, tol: f64) -> BndBox {
    let mut b = BndBox::new();
    if is_infinite(vmin) || is_infinite(vmax) || is_infinite(umin) || is_infinite(umax) {
        // TreatInfinitePlane
        let n = pl.axis().direction();
        let loc = plane_bary_center(pl, umin, umax, vmin, vmax);
        if n.is_parallel(&Dir::DX, REAL_EPSILON) {
            b.add_pnt(&loc);
            b.open_y_min();
            b.open_y_max();
            b.open_z_min();
            b.open_z_max();
        } else if n.is_parallel(&Dir::DY, REAL_EPSILON) {
            b.add_pnt(&loc);
            b.open_x_min();
            b.open_x_max();
            b.open_z_min();
            b.open_z_max();
        } else if n.is_parallel(&Dir::DZ, REAL_EPSILON) {
            b.add_pnt(&loc);
            b.open_x_min();
            b.open_x_max();
            b.open_y_min();
            b.open_y_max();
        } else {
            b.set_whole();
            return b;
        }
        b.enlarge(tol);
        return b;
    }
    b.add_pnt(&elslib::value_pln(umin, vmin, pl));
    b.add_pnt(&elslib::value_pln(umin, vmax, pl));
    b.add_pnt(&elslib::value_pln(umax, vmin, pl));
    b.add_pnt(&elslib::value_pln(umax, vmax, pl));
    b.enlarge(tol);
    b
}

// ------------------------------------------------------------------------------------------- cylinder, cone

/// The V-range skeleton shared by GeomBndLib_Cylinder::Box and GeomBndLib_Cone::Box.
fn axial_box(d: &Dir, vmin: f64, vmax: f64, tol: f64, name: &'static str, at0: impl Fn(&mut BndBox), mut comp: impl FnMut(f64, f64, &mut BndBox)) -> Result<BndBox> {
    let mut b = BndBox::new();
    if neg_inf(vmin) {
        if neg_inf(vmax) {
            return Err(Error::Failure(name));
        } else if pos_inf(vmax) {
            at0(&mut b);
            open_min_max(d, &mut b);
        } else {
            comp(0., vmax, &mut b);
            open_min(d, &mut b);
        }
    } else if pos_inf(vmin) {
        if neg_inf(vmax) {
            at0(&mut b);
            open_min_max(d, &mut b);
        } else if pos_inf(vmax) {
            return Err(Error::Failure(name));
        } else {
            comp(0., vmax, &mut b);
            open_max(d, &mut b);
        }
    } else if neg_inf(vmax) {
        comp(vmin, 0., &mut b);
        open_min(d, &mut b);
    } else if pos_inf(vmax) {
        comp(vmin, 0., &mut b);
        open_max(d, &mut b);
    } else {
        comp(vmin, vmax, &mut b);
    }
    b.enlarge(tol);
    Ok(b)
}

/// GeomBndLib_Cylinder::Box(U1, U2, V1, V2, Tol).
pub fn cylinder_box(cyl: &Cylinder, umin: f64, umax: f64, vmin: f64, vmax: f64, tol: f64) -> Result<BndBox> {
    let pos = *cyl.position();
    let r = cyl.radius();
    let d = *cyl.axis().direction();
    axial_box(
        &d,
        vmin,
        vmax,
        tol,
        "GeomBndLib_Cylinder::Box - bad parameter",
        |b| b.add(&circle_arc_box(&elslib::cylinder_v_iso(&pos, r, 0.), umin, umax, 0.)),
        |v1, v2, b| {
            let c = elslib::cylinder_v_iso(&pos, r, v1);
            b.add(&circle_arc_box(&c, umin, umax, 0.));
            let mut t = Vec3::from_dir(&d);
            t.multiply(v2 - v1);
            let c = Circ::new(c.position().translated(&t), c.radius()).expect("a translated circle keeps its radius");
            b.add(&circle_arc_box(&c, umin, umax, 0.));
        },
    )
}

fn cone_iso(b: &mut BndBox, c: &Circ, umin: f64, umax: f64) {
    if c.radius() > confusion() {
        b.add(&circle_arc_box(c, umin, umax, 0.));
    } else {
        b.add_pnt(c.location());
    }
}

/// GeomBndLib_Cone::Box(U1, U2, V1, V2, Tol).
pub fn cone_box(cone: &Cone, umin: f64, umax: f64, vmin: f64, vmax: f64, tol: f64) -> Result<BndBox> {
    let pos = *cone.position();
    let (r, ang) = (cone.ref_radius(), cone.semi_angle());
    let d = *cone.axis().direction();
    axial_box(
        &d,
        vmin,
        vmax,
        tol,
        "GeomBndLib_Cone::Box - bad parameter",
        |b| cone_iso(b, &elslib::cone_v_iso(&pos, r, ang, 0.), umin, umax),
        |v1, v2, b| {
            cone_iso(b, &elslib::cone_v_iso(&pos, r, ang, v1), umin, umax);
            cone_iso(b, &elslib::cone_v_iso(&pos, r, ang, v2), umin, umax);
        },
    )
}

// ------------------------------------------------------------------------------------------- sphere

fn sphere_full(s: &Sphere, tol: f64) -> BndBox {
    let mut b = BndBox::new();
    let p = s.location();
    let r = s.radius();
    b.update(p.x() - r, p.y() - r, p.z() - r, p.x() + r, p.y() + r, p.z() + r);
    b.enlarge(tol);
    b
}

fn compute_sphere(s: &Sphere, umin: f64, umax: f64, vmin: f64, vmax: f64, b: &mut BndBox) {
    let p = *s.location();
    let r = s.radius();
    let (xmin, xmax, ymin, ymax, zmin, zmax) = (p.x() - r, p.x() + r, p.y() - r, p.y() + r, p.z() - r, p.z() + r);
    let uper = 2. * PI - p_confusion();
    let vper = PI - p_confusion();
    if umax - umin >= uper && vmax - vmin >= vper {
        b.update(xmin, ymin, zmin, xmax, ymax, zmax);
        return;
    }
    let u_end = umin + 2. * PI;
    let pos = *s.position();
    let ext = [
        Pnt::new(xmin, p.y(), p.z()),
        Pnt::new(xmax, p.y(), p.z()),
        Pnt::new(p.x(), ymin, p.z()),
        Pnt::new(p.x(), ymax, p.z()),
        Pnt::new(p.x(), p.y(), zmin),
        Pnt::new(p.x(), p.y(), zmax),
    ];
    for pe in &ext {
        let (u, v) = elslib::sphere_parameters(&pos, r, pe);
        let u = elclib::in_period(u, umin, u_end);
        if u >= umin && u <= umax && v >= vmin && v <= vmax {
            b.add_pnt(pe);
        }
    }
    b.add(&circle_arc_box(&elslib::sphere_u_iso(&pos, r, umin), vmin, vmax, 0.));
    b.add(&circle_arc_box(&elslib::sphere_u_iso(&pos, r, umax), vmin, vmax, 0.));
    b.add(&circle_arc_box(&elslib::sphere_v_iso(&pos, r, vmin), umin, umax, 0.));
    b.add(&circle_arc_box(&elslib::sphere_v_iso(&pos, r, vmax), umin, umax, 0.));
}

/// GeomBndLib_Sphere::Box(U1, U2, V1, V2, Tol).
pub fn sphere_box(s: &Sphere, umin: f64, umax: f64, vmin: f64, vmax: f64, tol: f64) -> BndBox {
    if umin.abs() < angular() && (umax - 2. * PI).abs() < angular() && (vmin + PI / 2.).abs() < angular() && (vmax - PI / 2.).abs() < angular() {
        return sphere_full(s, tol);
    }
    let mut b = BndBox::new();
    compute_sphere(s, umin, umax, vmin, vmax, &mut b);
    b.enlarge(tol);
    b
}

// ------------------------------------------------------------------------------------------- bezier surface

/// Exact homogeneous de Casteljau trimming of a 1D Bezier curve `[wx, wy, wz, w]`
/// from `[0, 1]` to `[t1, t2]` (`0 <= t1 <= t2 <= 1`).
fn trim_bezier_1d(pts: &mut [[f64; 4]], t1: f64, t2: f64) {
    let n = pts.len();
    if n <= 1 {
        return;
    }
    if t2 < 1.0 {
        let s = 1.0 - t2;
        let mut left = vec![[0.0; 4]; n];
        left[0] = pts[0];
        for r in 1..n {
            for i in 0..(n - r) {
                for c in 0..4 {
                    pts[i][c] = s * pts[i][c] + t2 * pts[i + 1][c];
                }
            }
            left[r] = pts[0];
        }
        pts.copy_from_slice(&left);
    }
    if t1 > 0.0 && t2 > 0.0 {
        let alpha = (t1 / t2).clamp(0.0, 1.0);
        let s = 1.0 - alpha;
        let mut right = vec![[0.0; 4]; n];
        right[n - 1] = pts[n - 1];
        for r in 1..n {
            for i in 0..(n - r) {
                for c in 0..4 {
                    pts[i][c] = s * pts[i][c] + alpha * pts[i + 1][c];
                }
            }
            right[n - 1 - r] = pts[n - 1 - r];
        }
        pts.copy_from_slice(&right);
    }
}

/// GeomBndLib_BezierSurface::Box(U1, U2, V1, V2, Tol): strictly conservative bounding box computed from the
/// exact control net convex hull of the de Casteljau-trimmed sub-patch on `[umin, umax] x [vmin, vmax]`.
pub fn bezier_surface_box(bz: &BezierSurface, umin: f64, umax: f64, vmin: f64, vmax: f64, tol: f64) -> Result<BndBox> {
    let (u0, u1) = if umin <= umax { (umin, umax) } else { (umax, umin) };
    let (v0, v1) = if vmin <= vmax { (vmin, vmax) } else { (vmax, vmin) };
    let t_u1 = u0.clamp(0.0, 1.0);
    let t_u2 = u1.clamp(0.0, 1.0);
    let t_v1 = v0.clamp(0.0, 1.0);
    let t_v2 = v1.clamp(0.0, 1.0);

    let mut b = BndBox::new();
    let full_u = t_u1 <= p_confusion() && (1.0 - t_u2) <= p_confusion();
    let full_v = t_v1 <= p_confusion() && (1.0 - t_v2) <= p_confusion();
    if full_u && full_v {
        for p in bz.poles() {
            b.add_pnt(p);
        }
        b.enlarge(tol);
        return Ok(b);
    }

    let nb_u = bz.nb_u_poles() as usize;
    let nb_v = bz.nb_v_poles() as usize;
    let rational = bz.is_u_rational() || bz.is_v_rational();
    let poles = bz.poles();
    let weights = bz.weights();
    let mut grid = Vec::with_capacity(nb_u * nb_v);
    for idx in 0..(nb_u * nb_v) {
        let p = poles[idx];
        let w = if rational { weights[idx] } else { 1.0 };
        grid.push([p.x() * w, p.y() * w, p.z() * w, w]);
    }

    if !full_v {
        for i in 0..nb_u {
            let row = &mut grid[i * nb_v..(i + 1) * nb_v];
            trim_bezier_1d(row, t_v1, t_v2);
        }
    }
    if !full_u {
        let mut col = vec![[0.0; 4]; nb_u];
        for j in 0..nb_v {
            for i in 0..nb_u {
                col[i] = grid[i * nb_v + j];
            }
            trim_bezier_1d(&mut col, t_u1, t_u2);
            for i in 0..nb_u {
                grid[i * nb_v + j] = col[i];
            }
        }
    }

    for hp in &grid {
        let w = hp[3];
        if w.abs() <= occt_gp::gp::resolution() {
            return Err(Error::Failure("GeomBndLib_BezierSurface::Box - degenerate rational weight"));
        }
        let inv_w = 1.0 / w;
        b.add_pnt(&Pnt::new(hp[0] * inv_w, hp[1] * inv_w, hp[2] * inv_w));
    }
    b.enlarge(tol);
    Ok(b)
}

// ------------------------------------------------------------------------------------------- the surface behind an adaptor

/// Through trimmed surfaces.
fn through_trims(h: &HSurface) -> &HSurface {
    match &**h {
        Surface::RectangularTrimmed(t) => through_trims(t.basis_surface()),
        _ => h,
    }
}

/// UMin, UMax, VMin, VMax.
pub type Part = [f64; 4];

/// Box, or BoxOptimal, of GeomBndLib_Surface(Handle(Geom_Surface)). A trimmed surface is taken for the one it trims,
/// and a trimmed one of that for one of no known kind.
fn handle_box(h: &HSurface, part: Part, tol: f64, is_optimal: bool) -> Result<BndBox> {
    match &**h {
        Surface::RectangularTrimmed(t) => untrimmed_box(t.basis_surface(), part, tol, is_optimal),
        _ => untrimmed_box(h, part, tol, is_optimal),
    }
}

fn untrimmed_box(h: &HSurface, part: Part, tol: f64, is_optimal: bool) -> Result<BndBox> {
    let [u1, u2, v1, v2] = part;
    match &**h {
        Surface::Plane(p) => Ok(plane_box(&p.pln(), u1, u2, v1, v2, tol)),
        Surface::Cylinder(c) => cylinder_box(&c.cylinder(), u1, u2, v1, v2, tol),
        Surface::Cone(c) => cone_box(&c.cone()?, u1, u2, v1, v2, tol),
        Surface::Sphere(s) => Ok(sphere_box(&s.sphere(), u1, u2, v1, v2, tol)),
        Surface::Revolution(r) => revolution_box(r, h, part, tol, is_optimal),
        Surface::LinearExtrusion(e) => extrusion_box(e, h, part, tol, is_optimal),
        Surface::Offset(o) => offset_box(o, h, part, tol, is_optimal),
        _ if is_optimal => other_box(h, part, tol, true),
        Surface::Torus(t) => torus_box(&t.torus()?, u1, u2, v1, v2, tol),
        Surface::Bezier(b) => bezier_surface_box(b, u1, u2, v1, v2, tol),
        Surface::BSpline(b) => bspline_box(b, h, u1, u2, v1, v2, tol),
        Surface::RectangularTrimmed(_) => other_box(h, part, tol, false),
    }
}

/// GeomBndLib_Torus::Box(U1, U2, V1, V2, Tol).
pub fn torus_box(t: &Torus, u1: f64, u2: f64, v1: f64, v2: f64, tol: f64) -> Result<BndBox> {
    let mut b = BndBox::new();
    bndlib::add_torus_range(t, u1, u2, v1, v2, tol, &mut b)?;
    Ok(b)
}

// ------------------------------------------------------------------------------------------- by points on a grid

/// GeomBndLib_OtherSurface(GeomAdaptor_Surface(h)): Box, or BoxOptimal, which GeomBndLib_BezierSurface and
/// _BSplineSurface write out in the same way.
fn other_box(h: &HSurface, part: Part, tol: f64, is_optimal: bool) -> Result<BndBox> {
    let [u1, u2, v1, v2] = part;
    let (nu, nv) = nb_samples_of_part(h, u1, u2, v1, v2);
    if !is_optimal {
        return sampled_box(h, nu, nv, u1, u2, v1, v2, tol);
    }
    let a = GeomAdaptorSurface::new(h)?;
    let grid = |us: &[f64], vs: &[f64]| Ok(surface_grid_geom(h, us, vs)?.pts.iter().map(coordinates).collect());
    let source = source_of(&a, nu, nv);
    Ok(box_of(extreme_points(&source, grid, part, tol)?))
}

fn source_of(a: &GeomAdaptorSurface, nb_u: i32, nb_v: i32) -> SurfaceSource<impl Fn(f64, f64) -> Result<[f64; 3]> + '_> {
    SurfaceSource {
        value: |u: f64, v: f64| Ok(coordinates(&a.d0(u, v)?)),
        range_u: a.last_u_parameter() - a.first_u_parameter(),
        range_v: a.last_v_parameter() - a.first_v_parameter(),
        nb_u,
        nb_v,
    }
}

/// The places on a part of the surface where a coordinate (0, 1, 2) is greatest, or least, among the points around:
/// parameters and value of each. OCCT has no such function; `occt-brepbnd` needs it for the outlines of faces.
pub fn local_extrema<S: Adaptor3dSurface + ?Sized>(s: &S, part: Part, tol: f64, coordinate: usize, is_min: bool) -> Result<Vec<([f64; 2], f64)>> {
    let h = through_trims(s.geom_surface()?.ok_or(Error::Failure("local_extrema: an adaptor without a surface"))?);
    let [u1, u2, v1, v2] = part;
    let (nu, nv) = nb_samples_of_part(h, u1, u2, v1, v2);
    let a = GeomAdaptorSurface::new(h)?;
    let grid = |us: &[f64], vs: &[f64]| Ok(surface_grid_geom(h, us, vs)?.pts.iter().map(coordinates).collect());
    let source = source_of(&a, nu, nv);
    surface_local_extrema(&source, grid, part, tol, coordinate, is_min)
}

/// GeomBndLib_OtherSurface on a swept adaptor, which holds no Geom surface.
fn swept_adaptor_box(s: &SurfaceAdaptor, part: Part, tol: f64, is_optimal: bool) -> Result<BndBox> {
    const NB: i32 = 33;
    let [u1, u2, v1, v2] = part;
    if !is_optimal {
        return Ok(grid_box(&surface_grid(s, &samples(u1, u2, NB), &samples(v1, v2, NB))?.pts, tol));
    }
    let source = SurfaceSource {
        value: |u: f64, v: f64| Ok(coordinates(&s.value(u, v)?)),
        range_u: s.last_u_parameter() - s.first_u_parameter(),
        range_v: s.last_v_parameter() - s.first_v_parameter(),
        nb_u: NB,
        nb_v: NB,
    };
    let grid = |us: &[f64], vs: &[f64]| Ok(surface_grid(s, us, vs)?.pts.iter().map(coordinates).collect());
    Ok(box_of(extreme_points(&source, grid, part, tol)?))
}

fn coordinates(p: &Pnt) -> [f64; 3] {
    [p.x(), p.y(), p.z()]
}

fn sampled_box(h: &HSurface, nu: i32, nv: i32, u1: f64, u2: f64, v1: f64, v2: f64, tol: f64) -> Result<BndBox> {
    Ok(grid_box(&surface_grid_geom(h, &samples(u1, u2, nu), &samples(v1, v2, nv))?.pts, tol))
}

/// `theMin + ((theMax - theMin) * (i - 1) / (N - 1))`, i = 1..N.
fn samples(a: f64, b: f64, n: i32) -> Vec<f64> {
    (1..=n).map(|i| a + ((b - a) * f64::from(i - 1) / f64::from(n - 1))).collect()
}

fn grid_box(points: &[Pnt], tol: f64) -> BndBox {
    let mut b = BndBox::new();
    for p in points {
        b.add_pnt(p);
    }
    b.enlarge(tol);
    b
}

/// The degrees, knots or poles of a spline surface along U and V.
fn spline_sizes(h: &HSurface) -> [SplineSize; 2] {
    match &**through_trims(h) {
        Surface::Bezier(b) => [SplineSize::Bezier { poles: b.nb_u_poles() }, SplineSize::Bezier { poles: b.nb_v_poles() }],
        Surface::BSpline(b) => {
            let (umin, umax, vmin, vmax) = b.bounds();
            [
                SplineSize::BSpline { degree: b.u_degree(), knots: b.nb_u_knots(), first: umin, last: umax },
                SplineSize::BSpline { degree: b.v_degree(), knots: b.nb_v_knots(), first: vmin, last: vmax },
            ]
        }
        _ => [SplineSize::None; 2],
    }
}

/// ComputeNbUSamples and ComputeNbVSamples of GeomBndLib_SamplingHelpers.pxx for a part of the surface.
fn nb_samples_of_part(h: &HSurface, u1: f64, u2: f64, v1: f64, v2: f64) -> (i32, i32) {
    let [u, v] = spline_sizes(h);
    (nb_samples(u, u1, u2, 33, 50), nb_samples(v, v1, v2, 33, 50))
}

// ------------------------------------------------------------------------------------------- bspline, swept, offset surfaces

/// GeomBndLib_BSplineSurface::Box.
fn bspline_box(g: &BSplineSurface, h: &HSurface, u1: f64, u2: f64, v1: f64, v2: f64, tol: f64) -> Result<BndBox> {
    let ptol = precision::parametric(precision::confusion());
    let (umin_p, umax_p, vmin_p, vmax_p) = g.bounds();
    let out = (u1 - umin_p) < -ptol || (v1 - vmin_p) < -ptol || (u2 - umax_p) > ptol || (v2 - vmax_p) > ptol;
    if out {
        let nu = 2 * (g.u_degree() + 1) * (g.nb_u_knots() - 1);
        let nv = 2 * (g.v_degree() + 1) * (g.nb_v_knots() - 1);
        return sampled_box(h, nu.min(50), nv.min(50), u1, u2, v1, v2, tol);
    }
    let mut b = BndBox::new();
    let nu = g.nb_u_poles();
    let nv = g.nb_v_poles();
    let (mut ui0, mut ui1, mut vi0, mut vi1) = (1, nu, 1, nv);
    let up = g.is_u_periodic();
    let vp = g.is_v_periodic();
    if u1 > umin_p || u2 < umax_p {
        (ui0, ui1) = poles_indexes(g.u_knots(), g.u_multiplicities(), g.u_degree(), u1, u2, nu, up);
    }
    if v1 > vmin_p || v2 < vmax_p {
        (vi0, vi1) = poles_indexes(g.v_knots(), g.v_multiplicities(), g.v_degree(), v1, v2, nv, vp);
    }
    for i in ui0..=ui1 {
        let mut ip = i;
        if up && ip > nu {
            ip -= nu;
        }
        for j in vi0..=vi1 {
            let mut jp = j;
            if vp && jp > nv {
                jp -= nv;
            }
            b.add_pnt(&g.pole(ip, jp)?);
        }
    }
    b.enlarge(tol);
    Ok(b)
}

/// ComputePolesIndexes of GeomBndLib_BSplineSurface.cxx.
fn poles_indexes(knots: &[f64], mults: &[i32], degree: i32, min: f64, max: f64, max_pole: i32, periodic: bool) -> (i32, i32) {
    let n = knots.len() as i32;
    let mut lo = occt_bspl::bsplclib::hunt(knots, min).clamp(1, n);
    let mut hi = occt_bspl::bsplclib::hunt(knots, max) + 1;
    hi = hi.clamp(1, n);
    let mult = mults[hi as usize - 1];
    lo = occt_bspl::bsplclib::pole_index(degree, lo, periodic, mults) + 1;
    lo = lo.max(1);
    hi = occt_bspl::bsplclib::pole_index(degree, hi, periodic, mults) + 1;
    hi += degree - mult;
    if !periodic {
        hi = hi.min(max_pole);
    }
    (lo, hi)
}

/// The clamping of a range to a non-periodic basis curve shared by the swept evaluators.
fn clamp_range(c: &Curve, a: f64, b: f64) -> (f64, f64) {
    let (mut a, mut b) = (a, b);
    if !c.is_periodic() {
        let (f, l) = (c.first_parameter(), c.last_parameter());
        if a < f {
            a = f;
        } else if a > l {
            a = l;
        }
        if b < f {
            b = f;
        } else if b > l {
            b = l;
        }
        if a > b {
            std::mem::swap(&mut a, &mut b);
        }
    }
    (a, b)
}

/// The box of the basis curve, exact in its tolerance. `None` stands for a void one and for the Standard_Failure that
/// send the swept evaluators to GeomBndLib_OtherSurface.
fn basis_box(c: &HCurve, a: f64, b: f64, is_optimal: bool) -> Result<Option<BndBox>> {
    match curve_handle_box(c, a, b, 0., is_optimal) {
        Ok(b) => Ok((!b.is_void()).then_some(b)),
        Err(Error::NotImplemented(m)) => Err(Error::NotImplemented(m)),
        Err(_) => Ok(None),
    }
}

/// GeomBndLib_SurfaceOfRevolution::Box and BoxOptimal.
fn revolution_box(r: &SurfaceOfRevolution, h: &HSurface, part: Part, tol: f64, is_optimal: bool) -> Result<BndBox> {
    let [u1, u2, v1, v2] = part;
    let basis = r.basis_curve();
    let axis = r.axis();
    let (origin, axis_dir) = (*axis.location(), *axis.direction());
    let vf = basis.first_parameter();
    let vl = basis.last_parameter();
    let vmin = if precision::is_negative_infinite(v1) { vf } else { v1 };
    let vmax = if precision::is_positive_infinite(v2) { vl } else { v2 };
    let (vmin, vmax) = clamp_range(basis, vmin, vmax);
    let revolved = match basis_box(basis, vmin, vmax, is_optimal)? {
        Some(cb) => build_revolution_box(&cb, &origin, &axis_dir, u1, u2, tol),
        None => return other_box(h, part, tol, is_optimal),
    };
    revolved.or_else(|_| other_box(h, part, tol, is_optimal))
}

fn add_revolution_circle(origin: &Pnt, axis_dir: &Dir, basis_pt: &Pnt, u1: f64, u2: f64, b: &mut BndBox) -> Result<()> {
    let delta = basis_pt.xyz().subtracted(origin.xyz());
    let hh = delta.dot(axis_dir.xyz());
    let center = origin.xyz().added(axis_dir.xyz().multiplied(hh));
    let radial = basis_pt.xyz().subtracted(center);
    let radius = radial.modulus();
    if radius < precision::confusion() {
        b.add_pnt(basis_pt);
        return Ok(());
    }
    let xdir = Dir::from_xyz(radial)?;
    let ax2 = Ax2::new(Pnt::from_xyz(center), *axis_dir, xdir)?;
    let circ = Circ::new(ax2, radius)?;
    b.add(&circle_arc_box(&circ, u1, u2, 0.));
    Ok(())
}

fn corners8(l: [f64; 6]) -> [Pnt; 8] {
    // aXVals / aYVals / aZVals loops: x outer, then y, then z.
    let xs = [l[0], l[1]];
    let ys = [l[2], l[3]];
    let zs = [l[4], l[5]];
    let mut out = [Pnt::new(0., 0., 0.); 8];
    let mut k = 0;
    for x in xs {
        for y in ys {
            for z in zs {
                out[k] = Pnt::new(x, y, z);
                k += 1;
            }
        }
    }
    out
}

fn copy_open(from: &BndBox, to: &mut BndBox) {
    if from.is_open_x_min() {
        to.open_x_min();
    }
    if from.is_open_x_max() {
        to.open_x_max();
    }
    if from.is_open_y_min() {
        to.open_y_min();
    }
    if from.is_open_y_max() {
        to.open_y_max();
    }
    if from.is_open_z_min() {
        to.open_z_min();
    }
    if from.is_open_z_max() {
        to.open_z_max();
    }
}

fn build_revolution_box(cb: &BndBox, origin: &Pnt, axis_dir: &Dir, u1: f64, u2: f64, tol: f64) -> Result<BndBox> {
    let mut b = BndBox::new();
    if cb.is_void() {
        b.enlarge(tol);
        return Ok(b);
    }
    if cb.is_open() {
        if cb.has_finite_part() {
            let f = cb.finite_part();
            for p in corners8(f.limits()) {
                add_revolution_circle(origin, axis_dir, &p, u1, u2, &mut b)?;
            }
        }
        copy_open(cb, &mut b);
        b.enlarge(tol);
        return Ok(b);
    }
    for p in corners8(cb.limits()) {
        add_revolution_circle(origin, axis_dir, &p, u1, u2, &mut b)?;
    }
    b.enlarge(tol);
    Ok(b)
}

fn add_shifted(b: &mut BndBox, l: [f64; 6], d: &XYZ, v: f64) {
    let sh = d.multiplied(v);
    b.add_pnt(&Pnt::new(l[0] + sh.x(), l[2] + sh.y(), l[4] + sh.z()));
    b.add_pnt(&Pnt::new(l[1] + sh.x(), l[3] + sh.y(), l[5] + sh.z()));
}

fn build_extrusion_box(cb: &BndBox, dir: &Dir, v1: f64, v2: f64, tol: f64) -> BndBox {
    let mut b = BndBox::new();
    if cb.is_void() {
        b.enlarge(tol);
        return b;
    }
    let dxyz = dir.xyz();
    let vmin_inf = precision::is_negative_infinite(v1);
    let vmax_inf = precision::is_positive_infinite(v2);
    if cb.is_open() {
        copy_open(cb, &mut b);
        if vmin_inf && vmax_inf {
            open_min_max(dir, &mut b);
        } else if vmin_inf {
            open_min(dir, &mut b);
        } else if vmax_inf {
            open_max(dir, &mut b);
        }
        if cb.has_finite_part() {
            let l = cb.finite_part().limits();
            if !vmin_inf {
                add_shifted(&mut b, l, &dxyz, v1);
            }
            if !vmax_inf {
                add_shifted(&mut b, l, &dxyz, v2);
            }
        }
        b.enlarge(tol);
        return b;
    }
    if vmin_inf && vmax_inf {
        b.add(cb);
        open_min_max(dir, &mut b);
        b.enlarge(tol);
        return b;
    }
    let l = cb.limits();
    if vmin_inf {
        open_min(dir, &mut b);
        add_shifted(&mut b, l, &dxyz, v2);
    } else if vmax_inf {
        open_max(dir, &mut b);
        add_shifted(&mut b, l, &dxyz, v1);
    } else {
        add_shifted(&mut b, l, &dxyz, v1);
        add_shifted(&mut b, l, &dxyz, v2);
    }
    b.enlarge(tol);
    b
}

/// GeomBndLib_SurfaceOfExtrusion::Box and BoxOptimal.
fn extrusion_box(e: &SurfaceOfLinearExtrusion, h: &HSurface, part: Part, tol: f64, is_optimal: bool) -> Result<BndBox> {
    let [u1, u2, v1, v2] = part;
    let basis = e.basis_curve();
    let dir = *e.direction();
    let (c1, c2) = clamp_range(basis, u1, u2);
    match basis_box(basis, c1, c2, is_optimal)? {
        Some(cb) => Ok(build_extrusion_box(&cb, &dir, v1, v2, tol)),
        None => other_box(h, part, tol, is_optimal),
    }
}

/// GeomBndLib_OffsetSurface::Box: the surface it is equal to, else the box of the basis enlarged by the offset.
/// BoxOptimal looks for the extreme points of the offset surface itself.
fn offset_box(o: &OffsetSurface, h: &HSurface, part: Part, tol: f64, is_optimal: bool) -> Result<BndBox> {
    if let Some(equal) = o.surface()? {
        let trimmed_twice = matches!(&equal, Surface::RectangularTrimmed(t) if matches!(&**t.basis_surface(), Surface::RectangularTrimmed(_)));
        if !trimmed_twice {
            return handle_box(&Arc::new(equal), part, tol, is_optimal);
        }
    }
    if is_optimal {
        return other_box(h, part, tol, true);
    }
    let mut b = handle_box(o.basis_surface(), part, 0., false)?;
    b.enlarge(o.offset().abs());
    b.enlarge(tol);
    Ok(b)
}

// ------------------------------------------------------------------------------------------- dispatch

/// What GeomBndLib_Surface asks of an Adaptor3d_Surface.
pub trait Adaptor3dSurface {
    /// The Geom surface behind the adaptor, moved to where the adaptor has it.
    fn geom_surface(&self) -> Result<Option<&HSurface>>;
    /// The adaptor, where it may have no Geom surface.
    fn swept(&self) -> Option<&SurfaceAdaptor>;
    /// FirstUParameter, LastUParameter, FirstVParameter, LastVParameter
    fn range(&self) -> [f64; 4];
}

impl Adaptor3dSurface for GeomAdaptorSurface {
    fn geom_surface(&self) -> Result<Option<&HSurface>> {
        Ok(self.surface())
    }
    fn swept(&self) -> Option<&SurfaceAdaptor> {
        None
    }
    fn range(&self) -> [f64; 4] {
        [self.first_u_parameter(), self.last_u_parameter(), self.first_v_parameter(), self.last_v_parameter()]
    }
}

impl Adaptor3dSurface for SurfaceAdaptor {
    fn geom_surface(&self) -> Result<Option<&HSurface>> {
        Ok(match self {
            SurfaceAdaptor::Geom(g) => g.surface(),
            SurfaceAdaptor::Transformed(t) => t.geom_surface_transformed()?,
            SurfaceAdaptor::Extrusion(_) | SurfaceAdaptor::Revolution(_) => None,
        })
    }
    fn swept(&self) -> Option<&SurfaceAdaptor> {
        matches!(self, SurfaceAdaptor::Extrusion(_) | SurfaceAdaptor::Revolution(_)).then_some(self)
    }
    fn range(&self) -> [f64; 4] {
        [self.first_u_parameter(), self.last_u_parameter(), self.first_v_parameter(), self.last_v_parameter()]
    }
}

/// GeomBndLib_Surface(const Adaptor3d_Surface&): the Geom surface behind the adaptor decides, through all its trims. A
/// swept adaptor has none and goes by its type.
fn adaptor_box<S: Adaptor3dSurface + ?Sized>(s: &S, part: Part, tol: f64, is_optimal: bool) -> Result<BndBox> {
    if let Some(h) = s.geom_surface()? {
        return untrimmed_box(through_trims(h), part, tol, is_optimal);
    }
    let s = s.swept().ok_or(Error::Failure("GeomBndLib_Surface: an adaptor without a surface"))?;
    let [u1, u2, v1, v2] = part;
    match s.get_type()? {
        SurfaceType::Plane => Ok(plane_box(&s.plane()?, u1, u2, v1, v2, tol)),
        SurfaceType::Cylinder => cylinder_box(&s.cylinder()?, u1, u2, v1, v2, tol),
        SurfaceType::Cone => cone_box(&s.cone()?, u1, u2, v1, v2, tol),
        SurfaceType::Sphere => Ok(sphere_box(&s.sphere()?, u1, u2, v1, v2, tol)),
        SurfaceType::Torus if is_optimal => {
            other_box(&Arc::new(Surface::Torus(ToroidalSurface::from_torus(&s.torus()?))), part, tol, true)
        }
        SurfaceType::Torus => torus_box(&s.torus()?, u1, u2, v1, v2, tol),
        _ => swept_adaptor_box(s, part, tol, is_optimal),
    }
}

/// GeomBndLib_Surface(adaptor).Box(U1, U2, V1, V2, Tol).
pub fn surface_box<S: Adaptor3dSurface + ?Sized>(s: &S, u1: f64, u2: f64, v1: f64, v2: f64, tol: f64) -> Result<BndBox> {
    adaptor_box(s, [u1, u2, v1, v2], tol, false)
}
/// GeomBndLib_Surface(adaptor).BoxOptimal(U1, U2, V1, V2, Tol): for plane, cylinder, cone and sphere it is Box.
pub fn surface_box_optimal<S: Adaptor3dSurface + ?Sized>(s: &S, u1: f64, u2: f64, v1: f64, v2: f64, tol: f64) -> Result<BndBox> {
    adaptor_box(s, [u1, u2, v1, v2], tol, true)
}

/// BndLib_AddSurface::Add(S, UMin, UMax, VMin, VMax, Tol, B).
pub fn add_surface_range<S: Adaptor3dSurface + ?Sized>(s: &S, u1: f64, u2: f64, v1: f64, v2: f64, tol: f64, b: &mut BndBox) -> Result<()> {
    b.add(&surface_box(s, u1, u2, v1, v2, tol)?);
    Ok(())
}
/// BndLib_AddSurface::Add(S, Tol, B).
pub fn add_surface<S: Adaptor3dSurface + ?Sized>(s: &S, tol: f64, b: &mut BndBox) -> Result<()> {
    let [u1, u2, v1, v2] = s.range();
    add_surface_range(s, u1, u2, v1, v2, tol, b)
}
/// BndLib_AddSurface::AddOptimal(S, UMin, UMax, VMin, VMax, Tol, B).
pub fn add_surface_optimal_range<S: Adaptor3dSurface + ?Sized>(s: &S, u1: f64, u2: f64, v1: f64, v2: f64, tol: f64, b: &mut BndBox) -> Result<()> {
    b.add(&surface_box_optimal(s, u1, u2, v1, v2, tol)?);
    Ok(())
}
/// BndLib_AddSurface::AddOptimal(S, Tol, B).
pub fn add_surface_optimal<S: Adaptor3dSurface + ?Sized>(s: &S, tol: f64, b: &mut BndBox) -> Result<()> {
    let [u1, u2, v1, v2] = s.range();
    add_surface_optimal_range(s, u1, u2, v1, v2, tol, b)
}
