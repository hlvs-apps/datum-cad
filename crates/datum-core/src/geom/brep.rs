//! A KERNEL-NEUTRAL boundary representation ([`BrepDesc`]) of a built shape — the exact
//! B-rep a backend built, as plain data, so a target that cannot import a file (Fusion's
//! script engine, see `docs/targets/FUSION.md`) can rebuild the very same solid from it.
//! Produced by [`super::GeometryBackend::describe_brep`].
//!
//! ## Shape of the description
//!
//! ```text
//! BrepDesc
//!   solids[]  -> shells[] (indices; [0] = the outer shell)
//!   shells[]  -> faces[]  (indices)          + loose_faces[] (faces in no shell)
//!   faces[]   -> surface, reversed, loops[]  ([0] = the outer loop)
//!     loops[] -> coedges[] (edge index, reversed, pcurve)
//!   edges[]   -> curve (None = degenerate), range, start / end vertex
//!   vertices[]-> point
//! ```
//!
//! Edges and vertices are SHARED by index, so the topology (which faces meet along which
//! edge) is preserved exactly. Every list is in the kernel's traversal order of the shape
//! (deterministic for a given shape; no hash order). Units are datum's: lengths mm, angles
//! rad; a curve / surface parameter is the KERNEL's parameter, described by the formula on
//! each variant.
//!
//! ## Orientation
//!
//! - An EDGE runs along its curve from `range[0]` (at vertex `start`) to `range[1]` (at
//!   vertex `end`).
//! - A FACE is described as it is USED in its solid: `reversed` is `false` when its outward
//!   normal (pointing out of the material) is the surface's NATURAL normal `∂S/∂u × ∂S/∂v`,
//!   `true` when it is the opposite.
//! - A LOOP runs so that the face lies on its LEFT seen from outside (looking against the
//!   outward normal): the outer loop counter-clockwise, holes clockwise. A coedge is
//!   `reversed` when the loop traverses its edge against the edge's direction. This is
//!   exactly Fusion's `BRepCoEdgeDefinitions.add(edge, isOpposedToEdge)` convention.
//! - A PCURVE is the coedge's curve in the `(u, v)` parameter space of its face's surface,
//!   parametrized like the edge's 3D curve (same parameter, over `range`); it is the one
//!   for this USE (a seam edge, used twice by one face, has one pcurve per side).
//!
//! ## Seams and degenerate edges
//!
//! A kernel that needs a parameter-space boundary on closed surfaces (OpenCascade) keeps a
//! SEAM edge — used twice, once each way, by the same face — on a full cylinder, cone,
//! sphere or torus, and a DEGENERATE edge (no 3D curve: a pole of a sphere, the apex of a
//! cone) where the boundary collapses to a point. Both are part of the description (a
//! kernel like OCCT needs them to rebuild); a target that does not use them (Fusion) drops
//! them and splits the loop where a seam was ([`BrepDesc::is_seam`]).
//!
//! ## Exactness
//!
//! The description is the backend's geometry EXACTLY: an analytic surface stays analytic, a
//! B-spline keeps its poles, weights and knots. A backend converts what it cannot describe
//! with these kinds only where an exact conversion exists (a trimmed surface to its basis,
//! a Bézier to a B-spline, a surface of extrusion / revolution to its exact rational
//! B-spline) and reports any other kind as an error naming it — never an approximation.
//! When such a conversion changes the surface's parametrization, the face's pcurves are
//! `None` (they would be wrong in the new parameters); a rebuilding kernel projects the
//! edges again (Fusion always computes its own).

/// A right- or left-handed frame: `origin` (mm) and three unit axes. `z` is the main axis
/// (a plane's normal, a cylinder's axis); `x` the reference direction the angular
/// parameter starts from; `y` the direction it turns towards. `y` is stored, not implied:
/// a kernel frame may be LEFT-handed (`x × y = −z`), which flips the natural normal of a
/// surface — see [`BrepFrame::right_handed`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BrepFrame {
    /// The frame origin, mm.
    pub origin: [f64; 3],
    /// The reference (x) direction.
    pub x: [f64; 3],
    /// The y direction.
    pub y: [f64; 3],
    /// The main (z) direction.
    pub z: [f64; 3],
}

impl BrepFrame {
    /// Whether `(x × y) · z > 0`. A right-handed cylinder / cone / sphere / torus has its
    /// natural normal pointing AWAY from its axis / centre; a left-handed one towards it. A
    /// plane's natural normal is `x × y` (`z` when right-handed).
    pub fn right_handed(&self) -> bool {
        dot(cross(self.x, self.y), self.z) > 0.0
    }
}

/// A non-uniform rational B-spline curve in 3D (mm) in the kernel's knot form: distinct
/// `knots` with their `mults` (multiplicities); `poles.len() == Σ mults − degree − 1` for a
/// non-periodic curve (OpenCascade's convention), `Σ mults (without the last) ` for a
/// periodic one. `weights` is `None` for a polynomial (non-rational) curve.
#[derive(Clone, Debug, PartialEq)]
pub struct BSplineCurve3 {
    /// The polynomial degree.
    pub degree: u32,
    /// The control points, mm.
    pub poles: Vec<[f64; 3]>,
    /// One weight per pole, or `None` when the curve is polynomial.
    pub weights: Option<Vec<f64>>,
    /// The distinct knot values, increasing.
    pub knots: Vec<f64>,
    /// The multiplicity of each knot.
    pub mults: Vec<u32>,
    /// Whether the curve is periodic (its knot vector wraps).
    pub periodic: bool,
}

/// A B-spline curve in a surface's `(u, v)` parameter plane (a pcurve); fields as
/// [`BSplineCurve3`].
#[derive(Clone, Debug, PartialEq)]
pub struct BSplineCurve2 {
    /// The polynomial degree.
    pub degree: u32,
    /// The control points in `(u, v)`.
    pub poles: Vec<[f64; 2]>,
    /// One weight per pole, or `None` when the curve is polynomial.
    pub weights: Option<Vec<f64>>,
    /// The distinct knot values, increasing.
    pub knots: Vec<f64>,
    /// The multiplicity of each knot.
    pub mults: Vec<u32>,
    /// Whether the curve is periodic.
    pub periodic: bool,
}

/// A tensor-product NURBS surface (mm). `poles` holds `nu × nv` control points U-MAJOR:
/// pole `(i, j)` (`i` along u, `j` along v) is `poles[i * nv + j]`; `weights` likewise (or
/// `None` when polynomial). Knots and multiplicities per direction as in
/// [`BSplineCurve3`].
#[derive(Clone, Debug, PartialEq)]
pub struct BSplineSurface {
    /// The degree in u.
    pub u_degree: u32,
    /// The degree in v.
    pub v_degree: u32,
    /// The number of poles along u.
    pub nu: usize,
    /// The number of poles along v.
    pub nv: usize,
    /// The control points, u-major (`poles[i * nv + j]`), mm.
    pub poles: Vec<[f64; 3]>,
    /// One weight per pole (u-major), or `None` when polynomial.
    pub weights: Option<Vec<f64>>,
    /// The distinct u knots.
    pub u_knots: Vec<f64>,
    /// Their multiplicities.
    pub u_mults: Vec<u32>,
    /// The distinct v knots.
    pub v_knots: Vec<f64>,
    /// Their multiplicities.
    pub v_mults: Vec<u32>,
    /// Whether the surface is periodic in u.
    pub u_periodic: bool,
    /// Whether the surface is periodic in v.
    pub v_periodic: bool,
}

/// The exact surface a face lies on. `e_r(u) = cos u·x + sin u·y`.
#[derive(Clone, Debug, PartialEq)]
pub enum BrepSurface {
    /// `S(u, v) = o + u·x + v·y`.
    Plane {
        /// The plane's frame (`z` its normal).
        frame: BrepFrame,
    },
    /// `S(u, v) = o + r·e_r(u) + v·z`.
    Cylinder {
        /// The axis frame.
        frame: BrepFrame,
        /// The radius, mm.
        radius: f64,
    },
    /// `S(u, v) = o + (r + v·sin a)·e_r(u) + v·cos a·z`, `a` the signed semi-angle
    /// (`0 < |a| < π/2`); `r` is the radius at `v = 0` (in the plane through `o`).
    Cone {
        /// The axis frame.
        frame: BrepFrame,
        /// The radius at the frame origin's plane, mm.
        radius: f64,
        /// The signed semi-angle `a`, rad.
        semi_angle: f64,
    },
    /// `S(u, v) = o + r·cos v·e_r(u) + r·sin v·z`, `v ∈ [−π/2, π/2]`.
    Sphere {
        /// The frame at the centre.
        frame: BrepFrame,
        /// The radius, mm.
        radius: f64,
    },
    /// `S(u, v) = o + (R + r·cos v)·e_r(u) + r·sin v·z`.
    Torus {
        /// The axis frame at the centre.
        frame: BrepFrame,
        /// `R`, the distance from the axis to the tube centre, mm.
        major_radius: f64,
        /// `r`, the tube radius, mm.
        minor_radius: f64,
    },
    /// A NURBS surface.
    BSpline(BSplineSurface),
}

impl BrepSurface {
    /// The kind's name, for messages (`plane`, `cylinder`, … `bspline`).
    pub fn kind(&self) -> &'static str {
        match self {
            BrepSurface::Plane { .. } => "plane",
            BrepSurface::Cylinder { .. } => "cylinder",
            BrepSurface::Cone { .. } => "cone",
            BrepSurface::Sphere { .. } => "sphere",
            BrepSurface::Torus { .. } => "torus",
            BrepSurface::BSpline(_) => "bspline",
        }
    }
}

/// The exact 3D curve of an edge. `e(t) = cos t·x + sin t·y` (`x`, `y` from the frame). The
/// kinds are OpenCascade's exact curve kinds; every one has an exact NURBS form.
#[derive(Clone, Debug, PartialEq)]
pub enum BrepCurve {
    /// `C(t) = origin + t·dir`, `dir` a unit vector (so `t` is arc length, mm).
    Line {
        /// A point on the line, mm.
        origin: [f64; 3],
        /// The unit direction.
        dir: [f64; 3],
    },
    /// `C(t) = o + r·e(t)` — the frame is right-handed, `z` the circle's normal.
    Circle {
        /// The circle's frame (centre at its origin).
        frame: BrepFrame,
        /// The radius, mm.
        radius: f64,
    },
    /// `C(t) = o + a·cos t·x + b·sin t·y` — right-handed frame, `x` the major axis.
    Ellipse {
        /// The ellipse's frame (centre at its origin).
        frame: BrepFrame,
        /// `a`, the major radius, mm.
        major_radius: f64,
        /// `b`, the minor radius, mm.
        minor_radius: f64,
    },
    /// A NURBS curve.
    BSpline(BSplineCurve3),
    /// `C(t) = o + a·cosh t·x + b·sinh t·y` — right-handed frame (a plane cutting a cone
    /// parallel to its axis). A target without hyperbolas takes its exact rational
    /// quadratic B-spline (a different parameter).
    Hyperbola {
        /// The hyperbola's frame (centre at its origin, `x` towards the branch's apex).
        frame: BrepFrame,
        /// `a`, the major radius, mm.
        major_radius: f64,
        /// `b`, the minor radius, mm.
        minor_radius: f64,
    },
    /// `C(t) = o + t²/(4f)·x + t·y` — right-handed frame, `o` the apex, `x` the axis.
    Parabola {
        /// The parabola's frame (apex at its origin).
        frame: BrepFrame,
        /// `f`, the focal length, mm.
        focal: f64,
    },
}

impl BrepCurve {
    /// The kind's name, for messages.
    pub fn kind(&self) -> &'static str {
        match self {
            BrepCurve::Line { .. } => "line",
            BrepCurve::Circle { .. } => "circle",
            BrepCurve::Ellipse { .. } => "ellipse",
            BrepCurve::BSpline(_) => "bspline",
            BrepCurve::Hyperbola { .. } => "hyperbola",
            BrepCurve::Parabola { .. } => "parabola",
        }
    }
}

/// The exact 2D curve of a pcurve in `(u, v)`. `e(t) = cos t·x + sin t·y`.
#[derive(Clone, Debug, PartialEq)]
pub enum BrepCurve2d {
    /// `C(t) = origin + t·dir`, `dir` a unit vector.
    Line {
        /// A point on the line.
        origin: [f64; 2],
        /// The unit direction.
        dir: [f64; 2],
    },
    /// `C(t) = c + r·e(t)` (`y` may be either perpendicular of `x`: a clockwise circle).
    Circle {
        /// The centre.
        center: [f64; 2],
        /// The reference direction.
        x: [f64; 2],
        /// The direction the parameter turns towards.
        y: [f64; 2],
        /// The radius.
        radius: f64,
    },
    /// `C(t) = c + a·cos t·x + b·sin t·y`.
    Ellipse {
        /// The centre.
        center: [f64; 2],
        /// The major direction.
        x: [f64; 2],
        /// The minor direction.
        y: [f64; 2],
        /// `a`.
        major_radius: f64,
        /// `b`.
        minor_radius: f64,
    },
    /// A NURBS curve in `(u, v)`.
    BSpline(BSplineCurve2),
    /// `C(t) = c + a·cosh t·x + b·sinh t·y`.
    Hyperbola {
        /// The centre.
        center: [f64; 2],
        /// The major direction.
        x: [f64; 2],
        /// The minor direction.
        y: [f64; 2],
        /// `a`.
        major_radius: f64,
        /// `b`.
        minor_radius: f64,
    },
    /// `C(t) = c + t²/(4f)·x + t·y`.
    Parabola {
        /// The apex.
        center: [f64; 2],
        /// The axis direction.
        x: [f64; 2],
        /// The direction the parameter runs along at the apex.
        y: [f64; 2],
        /// `f`, the focal length.
        focal: f64,
    },
}

/// One vertex: its point (mm) and the kernel's tolerance radius around it (mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BrepVertex {
    /// The position, mm.
    pub point: [f64; 3],
    /// The tolerance, mm.
    pub tolerance: f64,
}

/// One edge: its exact curve over `range`, from vertex `start` (at `range[0]`) to `end`
/// (at `range[1]`; `start == end` for a closed edge such as a full circle).
#[derive(Clone, Debug, PartialEq)]
pub struct BrepEdge {
    /// The 3D curve; `None` for a DEGENERATE edge (a boundary collapsed to its vertex: a
    /// sphere's pole, a cone's apex), which only has pcurves.
    pub curve: Option<BrepCurve>,
    /// The parameter range `[t0, t1]`, `t0 < t1`.
    pub range: [f64; 2],
    /// The vertex at `range[0]`.
    pub start: usize,
    /// The vertex at `range[1]`.
    pub end: usize,
    /// The kernel's tolerance, mm.
    pub tolerance: f64,
}

/// A coedge's curve in its face's parameter space, over `range` (the same parameter as
/// the edge's 3D curve on a same-parameter edge).
#[derive(Clone, Debug, PartialEq)]
pub struct BrepPcurve {
    /// The 2D curve.
    pub curve: BrepCurve2d,
    /// Its parameter range.
    pub range: [f64; 2],
}

/// One use of an edge by a loop.
#[derive(Clone, Debug, PartialEq)]
pub struct BrepCoedge {
    /// The edge (index into [`BrepDesc::edges`]).
    pub edge: usize,
    /// Whether the loop runs against the edge's direction.
    pub reversed: bool,
    /// The coedge's pcurve on its face, `None` when the face's surface had to be
    /// re-parametrized (module docs, *Exactness*).
    pub pcurve: Option<BrepPcurve>,
}

/// A closed chain of coedges bounding a face (module docs, *Orientation*).
#[derive(Clone, Debug, PartialEq)]
pub struct BrepLoop {
    /// The coedges in traversal order.
    pub coedges: Vec<BrepCoedge>,
}

/// One face, as used in its shell.
#[derive(Clone, Debug, PartialEq)]
pub struct BrepFace {
    /// The exact surface.
    pub surface: BrepSurface,
    /// Whether the outward normal is opposite the surface's natural normal.
    pub reversed: bool,
    /// The bounding loops, the outer one first (none for a closed face like a full
    /// sphere only when the kernel keeps no seam — OpenCascade always does).
    pub loops: Vec<BrepLoop>,
    /// The kernel's tolerance, mm.
    pub tolerance: f64,
}

/// A connected set of faces (indices into [`BrepDesc::faces`]).
#[derive(Clone, Debug, PartialEq)]
pub struct BrepShell {
    /// The faces.
    pub faces: Vec<usize>,
    /// Whether the shell is closed (every edge shared by two of its faces — it bounds a
    /// volume).
    pub closed: bool,
}

/// A solid: its bounding shells, the OUTER shell first, then the voids.
#[derive(Clone, Debug, PartialEq)]
pub struct BrepSolid {
    /// Indices into [`BrepDesc::shells`].
    pub shells: Vec<usize>,
}

/// The kernel-neutral exact B-rep of a shape (module docs).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BrepDesc {
    /// Every vertex.
    pub vertices: Vec<BrepVertex>,
    /// Every edge.
    pub edges: Vec<BrepEdge>,
    /// Every face use.
    pub faces: Vec<BrepFace>,
    /// Every shell — those of the solids and free (open) ones.
    pub shells: Vec<BrepShell>,
    /// The solids.
    pub solids: Vec<BrepSolid>,
    /// Faces that belong to no shell (an imported STL mesh), indices into `faces`.
    pub loose_faces: Vec<usize>,
}

impl BrepDesc {
    /// Whether `edge` is a SEAM of face `face`: the face's loops use it twice (once each
    /// way). A target that needs no seams drops both coedges and splits the loop there.
    pub fn is_seam(&self, face: usize, edge: usize) -> bool {
        self.faces.get(face).is_some_and(|f| {
            f.loops
                .iter()
                .flat_map(|l| l.coedges.iter())
                .filter(|c| c.edge == edge)
                .count()
                >= 2
        })
    }

    /// The shells that belong to no solid (open surface bodies), in order.
    pub fn free_shells(&self) -> Vec<usize> {
        let mut used = vec![false; self.shells.len()];
        for s in &self.solids {
            for &i in &s.shells {
                if let Some(u) = used.get_mut(i) {
                    *u = true;
                }
            }
        }
        (0..self.shells.len()).filter(|&i| !used[i]).collect()
    }

    /// Check the description's internal consistency: every index in range, every number
    /// finite, every range increasing, every B-spline's pole / weight / knot counts
    /// coherent, and every loop a closed chain (each coedge starts where the previous one
    /// ended). `Err` names the first problem found.
    pub fn validate(&self) -> Result<(), String> {
        let finite3 = |p: &[f64; 3]| p.iter().all(|v| v.is_finite());
        for (i, v) in self.vertices.iter().enumerate() {
            if !finite3(&v.point) || !v.tolerance.is_finite() {
                return Err(format!("vertex {i}: a non-finite coordinate"));
            }
        }
        for (i, e) in self.edges.iter().enumerate() {
            if e.start >= self.vertices.len() || e.end >= self.vertices.len() {
                return Err(format!("edge {i}: vertex index out of range"));
            }
            if !(e.range[0].is_finite() && e.range[1].is_finite() && e.range[0] < e.range[1]) {
                return Err(format!("edge {i}: range {:?} is not increasing", e.range));
            }
            if let Some(c) = &e.curve {
                check_curve(c).map_err(|m| format!("edge {i} ({}): {m}", c.kind()))?;
            }
        }
        for (i, f) in self.faces.iter().enumerate() {
            check_surface(&f.surface)
                .map_err(|m| format!("face {i} ({}): {m}", f.surface.kind()))?;
            for (k, l) in f.loops.iter().enumerate() {
                if l.coedges.is_empty() {
                    return Err(format!("face {i} loop {k}: no coedges"));
                }
                let ends = |c: &BrepCoedge| -> Result<(usize, usize), String> {
                    let e = self.edges.get(c.edge).ok_or_else(|| {
                        format!("face {i} loop {k}: edge {} out of range", c.edge)
                    })?;
                    Ok(if c.reversed {
                        (e.end, e.start)
                    } else {
                        (e.start, e.end)
                    })
                };
                for (n, c) in l.coedges.iter().enumerate() {
                    let (_, last) = ends(c)?;
                    let next = &l.coedges[(n + 1) % l.coedges.len()];
                    let (first, _) = ends(next)?;
                    if last != first {
                        return Err(format!(
                            "face {i} loop {k}: coedge {n} (edge {}) ends at vertex {last}, the \
                             next starts at vertex {first}",
                            c.edge
                        ));
                    }
                    if let Some(p) = &c.pcurve {
                        if !(p.range[0].is_finite()
                            && p.range[1].is_finite()
                            && p.range[0] < p.range[1])
                        {
                            return Err(format!("face {i} loop {k} coedge {n}: pcurve range"));
                        }
                    }
                }
            }
        }
        for (i, s) in self.shells.iter().enumerate() {
            if let Some(&f) = s.faces.iter().find(|&&f| f >= self.faces.len()) {
                return Err(format!("shell {i}: face {f} out of range"));
            }
        }
        for (i, s) in self.solids.iter().enumerate() {
            if s.shells.is_empty() {
                return Err(format!("solid {i}: no shells"));
            }
            if let Some(&k) = s.shells.iter().find(|&&k| k >= self.shells.len()) {
                return Err(format!("solid {i}: shell {k} out of range"));
            }
        }
        if let Some(&f) = self.loose_faces.iter().find(|&&f| f >= self.faces.len()) {
            return Err(format!("loose face {f} out of range"));
        }
        Ok(())
    }
}

/// The pole count a knot vector admits: `Σ mults − degree − 1` (non-periodic) or
/// `Σ mults − last mult` (periodic, OpenCascade's convention).
fn pole_count(degree: u32, mults: &[u32], periodic: bool) -> Option<usize> {
    let sum: u64 = mults.iter().map(|&m| m as u64).sum();
    let n = if periodic {
        sum.checked_sub(*mults.last()? as u64)?
    } else {
        sum.checked_sub(degree as u64 + 1)?
    };
    usize::try_from(n).ok()
}

fn check_knots(
    knots: &[f64],
    mults: &[u32],
    degree: u32,
    poles: usize,
    periodic: bool,
) -> Result<(), String> {
    if degree == 0 {
        return Err("degree 0".into());
    }
    if knots.len() < 2 || knots.len() != mults.len() {
        return Err(format!(
            "{} knots for {} multiplicities",
            knots.len(),
            mults.len()
        ));
    }
    if !knots.iter().all(|k| k.is_finite()) || knots.windows(2).any(|w| w[0] >= w[1]) {
        return Err("knots not finite and strictly increasing".into());
    }
    match pole_count(degree, mults, periodic) {
        Some(n) if n == poles => Ok(()),
        n => Err(format!("{poles} poles, the knot vector admits {n:?}")),
    }
}

fn check_curve(c: &BrepCurve) -> Result<(), String> {
    match c {
        BrepCurve::BSpline(b) => {
            if !b.poles.iter().all(|p| p.iter().all(|v| v.is_finite())) {
                return Err("a non-finite pole".into());
            }
            if let Some(w) = &b.weights {
                if w.len() != b.poles.len() || !w.iter().all(|w| w.is_finite() && *w > 0.0) {
                    return Err("weights".into());
                }
            }
            check_knots(&b.knots, &b.mults, b.degree, b.poles.len(), b.periodic)
        }
        _ => Ok(()),
    }
}

fn check_surface(s: &BrepSurface) -> Result<(), String> {
    if let BrepSurface::BSpline(b) = s {
        if b.poles.len() != b.nu * b.nv {
            return Err(format!("{} poles for {} x {}", b.poles.len(), b.nu, b.nv));
        }
        if !b.poles.iter().all(|p| p.iter().all(|v| v.is_finite())) {
            return Err("a non-finite pole".into());
        }
        if let Some(w) = &b.weights {
            if w.len() != b.poles.len() || !w.iter().all(|w| w.is_finite() && *w > 0.0) {
                return Err("weights".into());
            }
        }
        check_knots(&b.u_knots, &b.u_mults, b.u_degree, b.nu, b.u_periodic)
            .map_err(|m| format!("u: {m}"))?;
        check_knots(&b.v_knots, &b.v_mults, b.v_degree, b.nv, b.v_periodic)
            .map_err(|m| format!("v: {m}"))?;
    }
    Ok(())
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> BrepFrame {
        BrepFrame {
            origin: [0.0; 3],
            x: [1.0, 0.0, 0.0],
            y: [0.0, 1.0, 0.0],
            z: [0.0, 0.0, 1.0],
        }
    }

    #[test]
    fn handedness_follows_the_stored_y_axis() {
        let mut f = frame();
        assert!(f.right_handed());
        f.y = [0.0, -1.0, 0.0];
        assert!(!f.right_handed());
    }

    #[test]
    fn validate_catches_an_open_loop_and_bad_knots() {
        let v = |x: f64| BrepVertex {
            point: [x, 0.0, 0.0],
            tolerance: 1e-7,
        };
        let line = |a: usize, b: usize| BrepEdge {
            curve: Some(BrepCurve::Line {
                origin: [0.0; 3],
                dir: [1.0, 0.0, 0.0],
            }),
            range: [0.0, 1.0],
            start: a,
            end: b,
            tolerance: 1e-7,
        };
        let co = |e: usize, r: bool| BrepCoedge {
            edge: e,
            reversed: r,
            pcurve: None,
        };
        let mut d = BrepDesc {
            vertices: vec![v(0.0), v(1.0), v(2.0)],
            edges: vec![line(0, 1), line(1, 2), line(2, 0)],
            faces: vec![BrepFace {
                surface: BrepSurface::Plane { frame: frame() },
                reversed: false,
                loops: vec![BrepLoop {
                    coedges: vec![co(0, false), co(1, false), co(2, false)],
                }],
                tolerance: 1e-7,
            }],
            shells: vec![BrepShell {
                faces: vec![0],
                closed: false,
            }],
            solids: vec![],
            loose_faces: vec![],
        };
        assert_eq!(d.validate(), Ok(()));
        assert_eq!(d.free_shells(), vec![0]);
        d.faces[0].loops[0].coedges[1].reversed = true;
        assert!(d.validate().unwrap_err().contains("ends at vertex"));
        d.faces[0].loops[0].coedges[1].reversed = false;
        d.edges[0].curve = Some(BrepCurve::BSpline(BSplineCurve3 {
            degree: 3,
            poles: vec![[0.0; 3]; 3],
            weights: None,
            knots: vec![0.0, 1.0],
            mults: vec![4, 4],
            periodic: false,
        }));
        assert!(d
            .validate()
            .unwrap_err()
            .contains("3 poles, the knot vector admits Some(4)"));
    }

    #[test]
    fn a_seam_is_an_edge_used_twice_by_one_face() {
        let co = |e: usize, r: bool| BrepCoedge {
            edge: e,
            reversed: r,
            pcurve: None,
        };
        let d = BrepDesc {
            faces: vec![BrepFace {
                surface: BrepSurface::Cylinder {
                    frame: frame(),
                    radius: 1.0,
                },
                reversed: false,
                loops: vec![BrepLoop {
                    coedges: vec![co(0, false), co(1, false), co(2, true), co(1, true)],
                }],
                tolerance: 1e-7,
            }],
            ..BrepDesc::default()
        };
        assert!(d.is_seam(0, 1));
        assert!(!d.is_seam(0, 0));
        assert!(!d.is_seam(1, 1));
    }
}
