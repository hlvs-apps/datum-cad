// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepGProp_MeshProps and BRepGProp_MeshCinert (ModelingAlgorithms/TKTopAlgo/BRepGProp): the properties of a face from
//! its triangles and of an edge from its polygon. They stand in where a face has no surface and an edge no curve.

use occt_gp::{elslib, gp, Ax3, Dir, Mat, Pnt, Vec3, XYZ};
use occt_topo::poly::Triangulation;
use occt_topo::top_loc::Location;

use crate::gprops::{h_operator, GProps};
use crate::Result;

/// What the pyramids over the triangles of a face, or the triangles themselves, or the parts of a polygon sum up to:
/// the mass, the static moments, and the moments of inertia about `loc` with the mixed ones (xy, xz, yz) last.
#[derive(Default)]
struct Sums {
    mass: f64,
    first: XYZ,
    square: XYZ,
    mixed: [f64; 3],
}

impl Sums {
    /// A place relative to `loc` with its shares: of the mass, of the static moments and of the moments of inertia.
    fn add(&mut self, p: XYZ, mass: f64, first: f64, second: f64) {
        self.mass += mass;
        self.first += p.multiplied(first);
        let (x2, y2, z2) = (p.x * p.x, p.y * p.y, p.z * p.z);
        self.square += XYZ::new(y2 + z2, x2 + z2, x2 + y2).multiplied(second);
        self.mixed[0] += p.x * p.y * second;
        self.mixed[1] += p.x * p.z * second;
        self.mixed[2] += p.y * p.z * second;
    }

    fn inertia(&self) -> Mat {
        let (s, [xy, xz, yz]) = (self.square, self.mixed);
        Mat::from_cols(XYZ::new(s.x, -xy, -xz), XYZ::new(-xy, s.y, -yz), XYZ::new(-xz, -yz, s.z))
    }
}

/// The three points of Gauss in a triangle: two barycentric coordinates and the weight.
const IN_TRIANGLE: [[f64; 3]; 3] =
    [[1. / 6., 1. / 6., 1. / 6.], [2. / 3., 1. / 6., 1. / 6.], [1. / 6., 2. / 3., 1. / 6.]];

/// BRepGProp_MeshProps::CalculateProps
fn add_triangle([p1, p2, p3]: [Pnt; 3], apex: Pnt, is_volume: bool, sums: &mut Sums) -> Result<()> {
    let normal = Vec3::from_points(&p2, &p1).crossed(&Vec3::from_points(&p3, &p2));
    let det = normal.magnitude();
    if det <= gp::resolution() {
        return Ok(());
    }
    let center = (p1.xyz() + p2.xyz() + p3.xyz()).divided(3.);
    let normal = Dir::from_vec(normal).map_err(crate::Error::Gp)?;
    let plane = Ax3::from_pnt_dir(Pnt(center), normal);
    let [(x1, y1), (x2, y2), (x3, y3)] = [p1, p2, p3].map(|p| elslib::plane_parameters(&plane, &p));
    for [l1, l2, weight] in IN_TRIANGLE {
        let w = weight * det;
        let x = l1 * (x1 - x3) + l2 * (x2 - x3) + x3;
        let y = l1 * (y1 - y3) + l2 * (y2 - y3) + y3;
        let p = elslib::plane_value(x, y, &plane).xyz() - apex.xyz();
        if is_volume {
            let dv = p.x * (normal.x() * w) + p.y * (normal.y() * w) + p.z * (normal.z() * w);
            sums.add(p, dv / 3., 0.25 * dv, 0.2 * dv);
        } else {
            sums.add(p, w, w, w);
        }
    }
    Ok(())
}

/// BRepGProp_MeshProps::Perform(Mesh, Ori): about `loc`, both in the coordinates of the mesh.
fn of_nodes(t: &Triangulation, node: impl Fn(usize) -> Pnt, is_reversed: bool, loc: Pnt, is_volume: bool) -> Result<GProps> {
    let mut sums = Sums::default();
    for [n1, mut n2, mut n3] in t.triangles.iter().copied() {
        if is_reversed {
            std::mem::swap(&mut n2, &mut n3);
        }
        add_triangle([n1, n2, n3].map(|n| node(n - 1)), loc, is_volume, &mut sums)?;
    }
    let g = if sums.mass.abs() >= 1e-20 { sums.first.divided(sums.mass) } else { sums.first };
    Ok(GProps::from_parts(Pnt(g), loc, sums.mass, sums.inertia()))
}

/// BRepGProp_MeshProps::Perform(Mesh, Loc, Ori): the volume of the pyramids from `loc` over the triangles, or their area.
pub fn mesh_props(t: &Triangulation, l: &Location, is_reversed: bool, loc: Pnt, is_volume: bool) -> Result<GProps> {
    if l.is_identity() {
        return of_nodes(t, |n| t.nodes[n], is_reversed, loc, is_volume);
    }
    let tr = l.transformation();
    if tr.scale_factor() * tr.h_vectorial_part().determinant() < 0. || (tr.scale_factor().abs() - 1.).abs() > gp::resolution() {
        return of_nodes(t, |n| t.nodes[n].transformed(tr), is_reversed, loc, is_volume);
    }
    let back = tr.inverted().map_err(crate::Error::Gp)?;
    let own_loc = loc.transformed(&back);
    let own = of_nodes(t, |n| t.nodes[n], is_reversed, own_loc, is_volume)?;
    // The inertia about the centre of mass, turned, and then about the place asked for.
    let mut center = Pnt(own.g.xyz() + own_loc.xyz());
    let mut inertia = own.inertia;
    if own.g.xyz().modulus() > gp::resolution() {
        inertia = inertia.subtracted(&h_operator(&center, &own_loc, own.dim));
    }
    let turn = back.h_vectorial_part();
    let inertia = turn.transposed().multiplied(&inertia).multiplied(&turn);
    center.transform(tr);
    let inertia = inertia.added(&h_operator(&center, &loc, own.dim));
    Ok(GProps::from_parts(Pnt(center.xyz() - loc.xyz()), loc, own.dim, inertia))
}

/// BRepGProp_MeshCinert::Perform: the length of a polygon. Two points of Gauss for each part.
pub fn polygon_props(points: &[Pnt], loc: Pnt) -> GProps {
    let mut sums = Sums::default();
    let mut last = Pnt::new(0., 0., 0.);
    for part in points.windows(2) {
        let (p1, p2) = (part[0].xyz(), part[1].xyz());
        let half = 0.5 * (p2 - p1).modulus();
        if 2. * half < gp::resolution() {
            continue;
        }
        for along in [-1. / 3f64.sqrt(), 1. / 3f64.sqrt()] {
            last = Pnt(p1 + (p2 - p1).multiplied(0.5 * (1. + along)));
            sums.add(last.xyz() - loc.xyz(), half, half, half);
        }
    }
    // OCCT keeps the last place it looked at (not relative to `loc`) as the centre of a polygon without length.
    let g = if sums.mass.abs() < gp::resolution() { last } else { Pnt(sums.first.divided(sums.mass)) };
    GProps::from_parts(g, loc, sums.mass, sums.inertia())
}
