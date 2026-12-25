// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepTools::Write(Shape, Stream)`: the `.brep` text format, written byte for byte as OCCT 8.0.2 writes it
//! (format version 3, with triangulations and without their normals; `write_with` chooses).
//!
//! TopTools_ShapeSet::Write, TopTools_LocationSet::Write (WriteTrsf), BRepTools_ShapeSet::WriteGeometry and the Write
//! of the sets of GeomTools (compact form). Numbers are printed like `std::ostream` with precision 17 in the geometry
//! tables and 15 elsewhere (`%.17g` / `%.15g`), so a shape written here and read back by OCCT or by
//! [`super::read`] is the same shape OCCT's own writer would give.

use super::fmt::{g, setw};
use crate::brep::{CurveRepresentation, PointRepresentation};
use crate::shape_set::geom_write::{write_curve, write_curve2d, write_surface, Sink};
use crate::poly::{HTriangulation, Polygon3D, PolygonOnTriangulation};
use crate::shape_set::{LocationSet, ShapeSet};
use crate::{Location, Orientation, Shape, ShapeEnum};
use occt_gp::Trsf;
use std::fmt::Write as _;
use std::sync::Arc;

/// The text of the geometry tables (OCCT's ostream with precision 17).
struct Table<'a>(&'a mut String);

impl Sink for Table<'_> {
    fn kind(&mut self, k: u8) {
        self.int(k.into());
    }
    fn degree(&mut self, d: i32) {
        self.int(d);
    }
    fn int(&mut self, i: i32) {
        let _ = write!(self.0, "{i}");
    }
    fn boolean(&mut self, b: bool) {
        self.int(b.into());
    }
    fn real(&mut self, x: f64) {
        self.0.push_str(&g(x, 17));
    }
    fn gap(&mut self, s: &str) {
        self.0.push_str(s);
    }
}

/// `BRepTools::Write(S, stream)` (format version 3): the text OCCT writes for `s`.
pub fn write(s: &Shape) -> String {
    write_with(s, true, false)
}

/// `BRepTools::Write(S, stream, theWithTriangles, theWithNormals, version 3)`
pub fn write_with(s: &Shape, with_triangles: bool, with_normals: bool) -> String {
    let mut set = ShapeSet::new(with_triangles, with_normals);
    set.add(s);
    let mut o = String::with_capacity(4096);
    o.push_str("\nCASCADE Topology V3, (c) Open Cascade\n");
    write_locations(&set.locations, &mut o);
    let _ = writeln!(o, "Curve2ds {}", set.curves2d.items.len());
    for c in &set.curves2d.items {
        write_curve2d(c, &mut Table(&mut o));
    }
    let _ = writeln!(o, "Curves {}", set.curves.items.len());
    for c in &set.curves.items {
        write_curve(c, &mut Table(&mut o));
    }
    write_polygons3d(&set.polygons3d.items, &mut o);
    write_polygons_on_triangulation(&set.nodes.items, &mut o);
    let _ = writeln!(o, "Surfaces {}", set.surfaces.items.len());
    for c in &set.surfaces.items {
        write_surface(c, &mut Table(&mut o));
    }
    write_triangulations(&set.triangulations.items, &mut o);
    let n = set.shapes.len();
    let _ = write!(o, "\nTShapes {n}\n");
    for sh in &set.shapes {
        o.push_str(match sh.shape_type() {
            ShapeEnum::Vertex => "Ve",
            ShapeEnum::Edge => "Ed",
            ShapeEnum::Wire => "Wi",
            ShapeEnum::Face => "Fa",
            ShapeEnum::Shell => "Sh",
            ShapeEnum::Solid => "So",
            ShapeEnum::CompSolid => "CS",
            ShapeEnum::Compound => "Co",
            ShapeEnum::Shape => "Sp",
        });
        o.push('\n');
        write_shape_geometry(&set, sh, &mut o);
        o.push('\n');
        for f in [sh.free(), sh.modified(), sh.checked(), sh.orientable(), sh.closed(), sh.infinite(), sh.convex()] {
            o.push(if f { '1' } else { '0' });
        }
        o.push('\n');
        let mut l = 0;
        for c in sh.tshape().expect("a shape of the set").children().iter() {
            write_ref(&set, c, &mut o);
            l += 1;
            if l == 10 {
                o.push('\n');
                l = 0;
            }
        }
        o.push_str("*\n");
    }
    o.push('\n');
    if s.is_null() {
        o.push('*');
    } else {
        write_ref(&set, s, &mut o);
    }
    o
}

/// TopTools_ShapeSet::Write(S, OS)
fn write_ref(set: &ShapeSet, s: &Shape, o: &mut String) {
    o.push(match s.orientation() {
        Orientation::Forward => '+',
        Orientation::Reversed => '-',
        Orientation::Internal => 'i',
        Orientation::External => 'e',
    });
    let _ = write!(o, "{} {} ", set.nb_shapes() - set.index(s) + 1, set.locations.index(s.location()));
}

fn write_locations(locs: &LocationSet, o: &mut String) {
    let _ = writeln!(o, "Locations {}", locs.nb_locations());
    for l in locs.items() {
        let l2 = l.next_location();
        let p = l.first_power();
        if l2.is_identity() && p == 1 {
            o.push_str("1\n");
            write_trsf(l.transformation(), o);
        } else {
            let l1 = Location::from_datum(l.first_datum());
            let _ = write!(o, "2  {} {}", locs.find_index(&l1), p);
            let mut l2 = l2.clone();
            while !l2.is_identity() {
                occt_parallel::tick();
                let l1 = Location::from_datum(l2.first_datum());
                let p = l2.first_power();
                l2 = l2.next_location().clone();
                let _ = write!(o, " {} {}", locs.find_index(&l1), p);
            }
            o.push_str(" 0\n");
        }
    }
}

/// The numbers, each with a space behind it.
fn reals(o: &mut String, x: impl IntoIterator<Item = f64>) {
    for x in x {
        o.push_str(&g(x, 15));
        o.push(' ');
    }
}

/// BRepTools_ShapeSet::WritePolygon3D, compact.
fn write_polygons3d(items: &[Arc<Polygon3D>], o: &mut String) {
    let _ = writeln!(o, "Polygon3D {}", items.len());
    for p in items {
        let _ = writeln!(o, "{} {}\n{}", p.nodes.len(), p.has_parameters() as i32, g(p.deflection, 15));
        reals(o, p.nodes.iter().flat_map(|n| [n.x(), n.y(), n.z()]));
        o.push('\n');
        if p.has_parameters() {
            reals(o, p.parameters.iter().copied());
            o.push('\n');
        }
    }
}

/// BRepTools_ShapeSet::WritePolygonOnTriangulation, compact.
fn write_polygons_on_triangulation(items: &[Arc<PolygonOnTriangulation>], o: &mut String) {
    let _ = writeln!(o, "PolygonOnTriangulations {}", items.len());
    for p in items {
        let _ = write!(o, "{} ", p.nodes.len());
        for n in &p.nodes {
            let _ = write!(o, "{n} ");
        }
        let _ = write!(o, "\np {} {} ", g(p.deflection, 15), p.has_parameters() as i32);
        reals(o, p.parameters.iter().copied());
        o.push('\n');
    }
}

/// BRepTools_ShapeSet::WriteTriangulation, compact, version 3.
fn write_triangulations(items: &[(HTriangulation, bool)], o: &mut String) {
    let _ = writeln!(o, "Triangulations {}", items.len());
    for (t, normals) in items {
        let t = t.read();
        let normals = *normals && t.has_normals();
        let _ = write!(o, "{} {} {} {} ", t.nb_nodes(), t.nb_triangles(), t.has_uv_nodes() as i32, normals as i32);
        let _ = writeln!(o, "{}", g(t.deflection, 15));
        reals(o, t.nodes.iter().flat_map(|n| [n.x(), n.y(), n.z()]));
        reals(o, t.uv_nodes.iter().flat_map(|n| [n.x(), n.y()]));
        for [a, b, c] in &t.triangles {
            let _ = write!(o, "{a} {b} {c} ");
        }
        if normals {
            reals(o, t.normals.iter().flatten().map(|&x| x as f64));
        }
        o.push('\n');
    }
}

/// WriteTrsf, compact.
fn write_trsf(t: &Trsf, o: &mut String) {
    let v = t.translation_part();
    let m = t.vectorial_part();
    let vc = [v.x(), v.y(), v.z()];
    for (r, &vr) in vc.iter().enumerate() {
        for c in 1..=3 {
            o.push_str(&setw(&g(m.value(r as i32 + 1, c).expect("a row and a column of 1 to 3"), 15), 15));
            o.push(' ');
        }
        o.push_str(&setw(&g(vr, 15), 15));
        o.push_str(" \n");
    }
}

fn reg(c: occt_geom::Shape) -> &'static str {
    use occt_geom::Shape as S;
    match c {
        S::C0 => "C0",
        S::G1 => "G1",
        S::C1 => "C1",
        S::G2 => "G2",
        S::C2 => "C2",
        S::C3 => "C3",
        S::CN => "CN",
    }
}

/// BRepTools_ShapeSet::WriteGeometry(S, OS), version 3.
fn write_shape_geometry(set: &ShapeSet, s: &Shape, o: &mut String) {
    let t = s.tshape().expect("a shape of the set");
    let r = |x: f64| g(x, 15);
    match s.shape_type() {
        ShapeEnum::Vertex => {
            let tv = t.vertex_data().expect("a vertex");
            let tol = if tv.tolerance > occt_gp::precision::confusion() { tv.tolerance } else { occt_gp::precision::confusion() };
            let _ = writeln!(o, "{}", r(tol));
            let _ = writeln!(o, "{} {} {}", r(tv.pnt.x()), r(tv.pnt.y()), r(tv.pnt.z()));
            for pr in &tv.points {
                o.push_str(&r(pr.parameter()));
                let loc = match pr {
                    PointRepresentation::OnCurve { curve, location, .. } => {
                        let _ = write!(o, " 1 {}", set.curves.find(curve.as_ref()));
                        location
                    }
                    PointRepresentation::OnCurveOnSurface { pcurve, surface, location, .. } => {
                        let _ = write!(o, " 2 {}", set.curves2d.find(pcurve.as_ref()));
                        let _ = write!(o, " {}", set.surfaces.find(surface.as_ref()));
                        location
                    }
                    PointRepresentation::OnSurface { parameter2, surface, location, .. } => {
                        let _ = write!(o, " 3 {} ", r(*parameter2));
                        let _ = write!(o, "{}", set.surfaces.find(surface.as_ref()));
                        location
                    }
                };
                let _ = writeln!(o, " {}", set.locations.index(loc));
            }
            o.push_str("0 0\n");
        }
        ShapeEnum::Edge => {
            let te = t.edge_data().expect("an edge");
            let e = crate::Edge::from_shape_unchecked(s.clone());
            let b = |x: bool| if x { 1 } else { 0 };
            let _ = writeln!(
                o,
                " {} {} {} {}",
                r(te.tolerance),
                b(crate::brep::tool::same_parameter(&e)),
                b(crate::brep::tool::same_range(&e)),
                b(crate::brep::tool::degenerated(&e))
            );
            for cr in &te.curves {
                match cr {
                    CurveRepresentation::Curve3D { g: gc, curve } => {
                        if let Some(c) = curve {
                            let _ = writeln!(
                                o,
                                "1  {} {} {} {}",
                                set.curves.find(Some(c)),
                                set.locations.index(&gc.location),
                                r(gc.first),
                                r(gc.last)
                            );
                        }
                    }
                    CurveRepresentation::CurveOnSurface { g: gc, pcurve, surface, .. } => {
                        let _ = writeln!(
                            o,
                            "2  {} {} {} {} {}",
                            set.curves2d.find(Some(pcurve)),
                            set.surfaces.find(surface.as_ref()),
                            set.locations.index(&gc.location),
                            r(gc.first),
                            r(gc.last)
                        );
                    }
                    CurveRepresentation::CurveOnClosedSurface { g: gc, pcurve, pcurve2, surface, continuity, .. } => {
                        let _ = writeln!(
                            o,
                            "3  {} {}{} {} {} {} {}",
                            set.curves2d.find(Some(pcurve)),
                            set.curves2d.find(Some(pcurve2)),
                            reg(*continuity),
                            set.surfaces.find(surface.as_ref()),
                            set.locations.index(&gc.location),
                            r(gc.first),
                            r(gc.last)
                        );
                    }
                    CurveRepresentation::CurveOn2Surfaces { location, surface, surface2, location2, continuity } => {
                        let _ = writeln!(
                            o,
                            "4 {} {} {} {} {}",
                            reg(*continuity),
                            set.surfaces.find(surface.as_ref()),
                            set.locations.index(location),
                            set.surfaces.find(surface2.as_ref()),
                            set.locations.index(location2)
                        );
                    }
                    CurveRepresentation::Polygon3D { location, polygon: Some(p) } if set.is_with_triangles() => {
                        let _ = writeln!(o, "5  {} {}", set.polygons3d.find(Some(p)), set.locations.index(location));
                    }
                    CurveRepresentation::PolygonOnTriangulation { location, triangulation, polygon } if set.is_with_triangles() => {
                        let _ = writeln!(
                            o,
                            "6  {} {} {}",
                            set.nodes.find(polygon.as_ref()),
                            set.triangulations.find(triangulation.as_ref()),
                            set.locations.index(location)
                        );
                    }
                    CurveRepresentation::PolygonOnClosedTriangulation { location, triangulation, polygon, polygon2 }
                        if set.is_with_triangles() =>
                    {
                        let _ = writeln!(
                            o,
                            "7  {} {} {} {}",
                            set.nodes.find(polygon.as_ref()),
                            set.nodes.find(polygon2.as_ref()),
                            set.triangulations.find(triangulation.as_ref()),
                            set.locations.index(location)
                        );
                    }
                    // A polygon in the parameters of a surface has no place in the format.
                    _ => {}
                }
            }
            o.push_str("0\n");
        }
        ShapeEnum::Face => {
            let tf = t.face_data().expect("a face");
            if tf.surface.is_some() {
                let _ = writeln!(
                    o,
                    "{}  {} {} {}",
                    if tf.natural_restriction { 1 } else { 0 },
                    r(tf.tolerance),
                    set.surfaces.find(tf.surface.as_ref()),
                    set.locations.index(&tf.location)
                );
            } else {
                let _ = writeln!(o, "0  {} 0 0", r(tf.tolerance));
            }
            if let Some(t) = set.mesh_of(&tf) {
                let _ = write!(o, "2  {}", set.triangulations.find(Some(t)));
            }
        }
        _ => {}
    }
}
