// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Congruent bodies, which a file holds once and places several times.
//!
//! Each copy that datum makes has geometry of its own. A body counts as a copy of an earlier one if one rigid transformation,
//! found from three points, takes that onto it everywhere: every vertex, a point of every edge and face, and then, as the
//! proof, the same topology with every curve and surface the same definition. Points alone let two different splines through.

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_geom::{Curve, GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_gp::{Ax1, Ax2, Ax3, Dir, Pnt, Trsf, Vec3};
use occt_topo::brep::tool as brep_tool;
use occt_topo::topods::Iterator as Children;
use occt_topo::{top_exp, Builder, Edge, Face, IndexedMapOfShape, Location, Shape, ShapeEnum, Vertex};

use crate::error::Result;

/// A body, or a face or edge that is alone, with its parts.
pub(super) struct Leaf {
    pub shape: Shape,
    vertices: IndexedMapOfShape,
    edges: IndexedMapOfShape,
    faces: IndexedMapOfShape,
}

impl Leaf {
    pub fn new(shape: Shape) -> Self {
        let parts = |of| {
            let mut map = IndexedMapOfShape::new();
            top_exp::map_shapes(&shape, of, &mut map);
            map
        };
        Self { vertices: parts(ShapeEnum::Vertex), edges: parts(ShapeEnum::Edge), faces: parts(ShapeEnum::Face), shape }
    }

    fn points(&self) -> impl Iterator<Item = Pnt> + '_ {
        self.vertices.iter().filter_map(|v| Vertex::try_from(v.clone()).ok()).map(|v| brep_tool::pnt(&v))
    }

    /// The points from which a transformation is found: the vertices, then the middles of the edges. A cylinder has only two
    /// vertices.
    fn fit_points(&self) -> Result<Vec<Pnt>> {
        let mut points: Vec<Pnt> = self.points().collect();
        for edge in self.edges.iter().filter_map(|e| Edge::try_from(e.clone()).ok()) {
            if !brep_tool::degenerated(&edge) {
                let curve = BRepAdaptorCurve::new(&edge)?;
                points.push(curve.d0(0.5 * (curve.first_parameter() + curve.last_parameter()))?);
            }
        }
        Ok(points)
    }

    /// The parts of a shape one below the other: kind, orientation and number of each. Two are the same if they have the same
    /// parts and share them in the same way. `false`: too deep.
    fn topology(&self, shape: &Shape, out: &mut Vec<i32>, depth: usize) -> bool {
        if depth > 16 {
            return false;
        }
        for part in Children::of(shape) {
            let number = match part.shape_type() {
                ShapeEnum::Face => self.faces.find_index(&part) as i32,
                ShapeEnum::Edge => self.edges.find_index(&part) as i32,
                ShapeEnum::Vertex => self.vertices.find_index(&part) as i32,
                _ => -1,
            };
            if number == 0 {
                return false;
            }
            out.extend([part.shape_type() as i32, part.orientation() as i32, number]);
            if part.shape_type() != ShapeEnum::Vertex {
                out.push(-2);
                if !self.topology(&part, out, depth + 1) {
                    return false;
                }
                out.push(-3);
            }
        }
        true
    }
}

/// Everything in a shape that is no compound.
pub(super) fn collect_leaves(shape: &Shape, out: &mut Vec<Shape>) {
    let mut todo = vec![shape.clone()];
    while let Some(shape) = todo.pop() {
        occt_parallel::tick();
        if shape.is_null() {
            continue;
        }
        if shape.shape_type() == ShapeEnum::Compound {
            let parts: Vec<Shape> = Children::of(&shape).collect();
            todo.extend(parts.into_iter().rev());
        } else {
            out.push(shape);
        }
    }
}

/// The transformation that may take `a` onto `b`. `None`: too few points, or all on a line.
fn fit_rigid(a: &Leaf, b: &Leaf) -> Result<Option<Trsf>> {
    let (from, to) = (a.fit_points()?, b.fit_points()?);
    if from.len() < 3 || from.len() != to.len() {
        return Ok(None);
    }
    let mut far = (0, 0.);
    for (i, p) in from.iter().enumerate().skip(1) {
        let d = from[0].square_distance(p);
        if d > far.1 {
            far = (i, d);
        }
    }
    if far.0 == 0 || far.1 < 1e-8 {
        return Ok(None);
    }
    let along = Vec3::from_points(&from[0], &from[far.0]);
    let mut beside = (0, 0.);
    for (i, p) in from.iter().enumerate().skip(1) {
        let area = along.crossed(&Vec3::from_points(&from[0], p)).square_magnitude();
        if area > beside.1 {
            beside = (i, area);
        }
    }
    if beside.0 == 0 || beside.1 < 1e-12 * along.square_magnitude() * along.square_magnitude() + 1e-16 {
        return Ok(None);
    }
    let frame = |points: &[Pnt]| -> Result<Option<Ax3>> {
        let x = Vec3::from_points(&points[0], &points[far.0]);
        let normal = x.crossed(&Vec3::from_points(&points[0], &points[beside.0]));
        if x.magnitude() < 1e-9 || normal.magnitude() < 1e-12 {
            return Ok(None);
        }
        Ok(Some(Ax3::new(points[0], Dir::from_vec(normal)?, Dir::from_vec(x)?)?))
    };
    let (Some(from), Some(to)) = (frame(&from)?, frame(&to)?) else { return Ok(None) };
    let mut t = Trsf::default();
    t.set_displacement(&from, &to);
    Ok(Some(t))
}

/// Closer than 1e-7 mm, or the same of a metre, far below any tolerance and far above what a transformation rounds.
fn close(p: &Pnt, q: &Pnt) -> bool {
    let scale = 1f64.max(q.x().abs()).max(q.y().abs()).max(q.z().abs());
    p.distance(q) <= 1e-7 * (scale / 1000.).max(1.)
}

fn same_length(a: f64, b: f64) -> bool {
    let scale = 1f64.max(a.abs()).max(b.abs());
    (a - b).abs() <= 1e-7 * (scale / 1000.).max(1.)
}

fn same_number(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9 * 1f64.max(a.abs()).max(b.abs())
}

fn same_direction(a: &Dir, b: &Dir) -> bool {
    a.xyz().is_equal(&b.xyz(), 1e-9)
}

fn same_axis(a: &Ax1, b: &Ax1) -> bool {
    close(&a.location(), &b.location()) && same_direction(&a.direction(), &b.direction())
}

fn same_axes2(a: &Ax2, b: &Ax2) -> bool {
    close(&a.location(), &b.location())
        && same_direction(&a.direction(), &b.direction())
        && same_direction(&a.x_direction(), &b.x_direction())
}

fn same_axes3(a: &Ax3, b: &Ax3) -> bool {
    close(&a.location(), &b.location())
        && same_direction(&a.direction(), &b.direction())
        && same_direction(&a.x_direction(), &b.x_direction())
        && same_direction(&a.y_direction(), &b.y_direction())
}

fn all_same<T>(a: &[T], b: &[T], same: impl Fn(&T, &T) -> bool) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(a, b)| same(a, b))
}

fn same_numbers(a: &[f64], b: &[f64]) -> bool {
    all_same(a, b, |a, b| same_number(*a, *b))
}

fn same_curve(a: &Curve, b: &Curve, depth: usize) -> bool {
    if depth > 8 {
        return false;
    }
    match (a, b) {
        (Curve::Trimmed(a), Curve::Trimmed(b)) => {
            same_number(a.first_parameter(), b.first_parameter())
                && same_number(a.last_parameter(), b.last_parameter())
                && same_curve(a.basis_curve(), b.basis_curve(), depth + 1)
        }
        (Curve::Line(a), Curve::Line(b)) => same_axis(a.position(), b.position()),
        (Curve::Circle(a), Curve::Circle(b)) => {
            same_axes2(a.position(), b.position()) && same_length(a.radius(), b.radius())
        }
        (Curve::Ellipse(a), Curve::Ellipse(b)) => {
            same_axes2(a.position(), b.position())
                && same_length(a.major_radius(), b.major_radius())
                && same_length(a.minor_radius(), b.minor_radius())
        }
        (Curve::Hyperbola(a), Curve::Hyperbola(b)) => {
            same_axes2(a.position(), b.position())
                && same_length(a.major_radius(), b.major_radius())
                && same_length(a.minor_radius(), b.minor_radius())
        }
        (Curve::Parabola(a), Curve::Parabola(b)) => {
            same_axes2(a.position(), b.position()) && same_length(a.focal(), b.focal())
        }
        (Curve::Bezier(a), Curve::Bezier(b)) => {
            a.is_rational() == b.is_rational()
                && all_same(a.poles(), b.poles(), close)
                && same_numbers(&a.weights(), &b.weights())
        }
        (Curve::BSpline(a), Curve::BSpline(b)) => {
            a.degree() == b.degree()
                && a.is_periodic() == b.is_periodic()
                && a.is_rational() == b.is_rational()
                && same_numbers(a.knots(), b.knots())
                && a.multiplicities() == b.multiplicities()
                && all_same(a.poles(), b.poles(), close)
                && same_numbers(&a.weights(), &b.weights())
        }
        (Curve::Offset(a), Curve::Offset(b)) => {
            same_length(a.offset(), b.offset())
                && same_direction(a.direction(), b.direction())
                && same_curve(a.basis_curve(), b.basis_curve(), depth + 1)
        }
        _ => false,
    }
}

fn same_surface(a: &Surface, b: &Surface, depth: usize) -> bool {
    if depth > 8 {
        return false;
    }
    match (a, b) {
        (Surface::RectangularTrimmed(p), Surface::RectangularTrimmed(q)) => {
            let ((u0, u1, v0, v1), (w0, w1, x0, x1)) = (a.bounds(), b.bounds());
            same_numbers(&[u0, u1, v0, v1], &[w0, w1, x0, x1]) && same_surface(p.basis_surface(), q.basis_surface(), depth + 1)
        }
        (Surface::Plane(a), Surface::Plane(b)) => same_axes3(a.position(), b.position()),
        (Surface::Cylinder(a), Surface::Cylinder(b)) => {
            same_axes3(a.position(), b.position()) && same_length(a.radius(), b.radius())
        }
        (Surface::Cone(a), Surface::Cone(b)) => {
            same_axes3(a.position(), b.position())
                && same_length(a.ref_radius(), b.ref_radius())
                && same_number(a.semi_angle(), b.semi_angle())
        }
        (Surface::Sphere(a), Surface::Sphere(b)) => {
            same_axes3(a.position(), b.position()) && same_length(a.radius(), b.radius())
        }
        (Surface::Torus(a), Surface::Torus(b)) => {
            same_axes3(a.position(), b.position())
                && same_length(a.major_radius(), b.major_radius())
                && same_length(a.minor_radius(), b.minor_radius())
        }
        (Surface::Bezier(a), Surface::Bezier(b)) => {
            [a.nb_u_poles(), a.nb_v_poles()] == [b.nb_u_poles(), b.nb_v_poles()]
                && [a.is_u_rational(), a.is_v_rational()] == [b.is_u_rational(), b.is_v_rational()]
                && all_same(a.poles(), b.poles(), close)
                && same_numbers(a.weights(), b.weights())
        }
        (Surface::BSpline(a), Surface::BSpline(b)) => {
            [a.u_degree(), a.v_degree(), a.nb_u_poles()] == [b.u_degree(), b.v_degree(), b.nb_u_poles()]
                && [a.is_u_periodic(), a.is_v_periodic()] == [b.is_u_periodic(), b.is_v_periodic()]
                && [a.is_u_rational(), a.is_v_rational()] == [b.is_u_rational(), b.is_v_rational()]
                && same_numbers(a.u_knots(), b.u_knots())
                && same_numbers(a.v_knots(), b.v_knots())
                && a.u_multiplicities() == b.u_multiplicities()
                && a.v_multiplicities() == b.v_multiplicities()
                && all_same(a.poles(), b.poles(), close)
                && same_numbers(a.weights(), b.weights())
        }
        (Surface::Revolution(a), Surface::Revolution(b)) => {
            same_axis(&a.axis(), &b.axis()) && same_curve(a.basis_curve(), b.basis_curve(), depth + 1)
        }
        (Surface::LinearExtrusion(a), Surface::LinearExtrusion(b)) => {
            same_direction(a.direction(), b.direction()) && same_curve(a.basis_curve(), b.basis_curve(), depth + 1)
        }
        (Surface::Offset(a), Surface::Offset(b)) => {
            same_length(a.offset(), b.offset()) && same_surface(a.basis_surface(), b.basis_surface(), depth + 1)
        }
        _ => false,
    }
}

fn same_face_surface(a: &Face, b: &Face, t: &Trsf) -> Result<bool> {
    let ((Some(s1), l1), (Some(s2), l2)) = (brep_tool::surface(a), brep_tool::surface(b)) else { return Ok(false) };
    let place = |s: HSurface, t: &Trsf| s.transformed(t);
    Ok(same_surface(&place(s1, &(*t * *l1.transformation()))?, &place(s2, l2.transformation())?, 0))
}

fn same_edge_curve(a: &Edge, b: &Edge, t: &Trsf) -> Result<bool> {
    let ((Some(c1), l1, f1, e1), (Some(c2), l2, f2, e2)) = (brep_tool::curve(a), brep_tool::curve(b)) else {
        return Ok(false);
    };
    let place = |c: HCurve, t: &Trsf| c.transformed(t);
    Ok(same_number(f1, f2)
        && same_number(e1, e2)
        && same_curve(&place(c1, &(*t * *l1.transformation()))?, &place(c2, l2.transformation())?, 0))
}

fn is_rigid_copy(a: &Leaf, b: &Leaf, t: &Trsf) -> Result<bool> {
    if !a.points().zip(b.points()).all(|(p, q)| close(&p.transformed(t), &q)) {
        return Ok(false);
    }
    let edges = |l: &Leaf| l.edges.iter().filter_map(|e| Edge::try_from(e.clone()).ok()).collect::<Vec<_>>();
    let faces = |l: &Leaf| l.faces.iter().filter_map(|f| Face::try_from(f.clone()).ok()).collect::<Vec<_>>();
    let (edges, faces) = ((edges(a), edges(b)), (faces(a), faces(b)));
    let apart = |x: f64, y: f64| (x - y).abs() > 1e-9;
    for (e1, e2) in edges.0.iter().zip(&edges.1) {
        let degenerated = brep_tool::degenerated(e1);
        if degenerated != brep_tool::degenerated(e2) {
            return Ok(false);
        }
        if degenerated {
            continue;
        }
        let (c1, c2) = (BRepAdaptorCurve::new(e1)?, BRepAdaptorCurve::new(e2)?);
        if c1.get_type() != c2.get_type()
            || apart(c1.first_parameter(), c2.first_parameter())
            || apart(c1.last_parameter(), c2.last_parameter())
        {
            return Ok(false);
        }
        let middle = 0.5 * (c1.first_parameter() + c1.last_parameter());
        if !close(&c1.d0(middle)?.transformed(t), &c2.d0(middle)?) {
            return Ok(false);
        }
    }
    for (f1, f2) in faces.0.iter().zip(&faces.1) {
        if f1.orientation() != f2.orientation() {
            return Ok(false);
        }
        let (s1, s2) = (BRepAdaptorSurface::new(f1, false)?, BRepAdaptorSurface::new(f2, false)?);
        if s1.get_type() != s2.get_type() {
            return Ok(false);
        }
        let ((u0, u1, v0, v1), (w0, w1, x0, x1)) = (occt_bnd::brep_bnd_lib::uv_bounds(f1)?, occt_bnd::brep_bnd_lib::uv_bounds(f2)?);
        if apart(u0, w0) || apart(u1, w1) || apart(v0, x0) || apart(v1, x1) {
            return Ok(false);
        }
        let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        if !close(&s1.d0(u, v)?.transformed(t), &s2.d0(u, v)?) {
            return Ok(false);
        }
    }
    let (mut parts1, mut parts2) = (Vec::new(), Vec::new());
    if !a.topology(&a.shape, &mut parts1, 0) || !b.topology(&b.shape, &mut parts2, 0) || parts1 != parts2 {
        return Ok(false);
    }
    for (e1, e2) in edges.0.iter().zip(&edges.1) {
        // One without a curve is fixed by its vertex and the surfaces.
        if !brep_tool::degenerated(e1) && !same_edge_curve(e1, e2, t)? {
            return Ok(false);
        }
    }
    for (f1, f2) in faces.0.iter().zip(&faces.1) {
        if !same_face_surface(f1, f2, t)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// For each body the earlier one of which it is a copy, and the transformation that takes that onto it. `None`: it is the
/// first of its kind.
pub(super) fn find_copies(leaves: &[Leaf]) -> Result<Vec<Option<(usize, Trsf)>>> {
    let mut found: Vec<Option<(usize, Trsf)>> = Vec::with_capacity(leaves.len());
    for (i, b) in leaves.iter().enumerate() {
        let mut copy = None;
        for (j, a) in leaves[..i].iter().enumerate().filter(|&(j, _)| found[j].is_none()) {
            let alike = a.shape.shape_type() == b.shape.shape_type()
                && a.shape.orientation() == b.shape.orientation()
                && a.vertices.extent() == b.vertices.extent()
                && a.edges.extent() == b.edges.extent()
                && a.faces.extent() == b.faces.extent();
            if !alike {
                continue;
            }
            if let Some(t) = fit_rigid(a, b)? {
                if is_rigid_copy(a, b, &t)? {
                    copy = Some((j, t));
                    break;
                }
            }
        }
        found.push(copy);
    }
    Ok(found)
}

/// A shape with each copy among its bodies replaced by the first one of its kind at another place, as one compound. The shape
/// itself if there are no copies.
pub fn instance_rigid_copies(shape: &Shape) -> Result<Shape> {
    let mut leaves = Vec::new();
    collect_leaves(shape, &mut leaves);
    if leaves.len() < 2 {
        return Ok(shape.clone());
    }
    let leaves: Vec<Leaf> = leaves.into_iter().map(Leaf::new).collect();
    let copies = find_copies(&leaves)?;
    if copies.iter().all(Option::is_none) {
        return Ok(shape.clone());
    }
    let compound: Shape = Builder.make_compound().into();
    for (leaf, copy) in leaves.iter().zip(&copies) {
        let placed = copy.as_ref().map(|(first, t)| leaves[*first].shape.moved(&Location::new(t)));
        Builder.add(&compound, placed.as_ref().unwrap_or(&leaf.shape))?;
    }
    Ok(compound)
}
