// Written for datum on 2026-12-25, not a port. Distributed with the port, under the same licence: see NOTICE.
//! A shape as bytes and back without loss: what is read is the shape that was written, to the last bit.
//!
//! The formats of OCCT lose something. A location is read as twelve numbers, whose matrix is made orthogonal again, and
//! forgets that it was a translation. Directions are normalised again and frames computed again from two of them, so a
//! zero may come back as -0. A tolerance below the least one is raised, the ends of a pcurve are computed again, and an
//! edge without a curve loses its representation.
//!
//! This format has the tables of [`crate::bin_tools`], in which a shape shares what it shared, with every number as it
//! is. Triangles and polygons are left out, except the triangles of a face without a surface: it has nothing else.
//! Which curve lies below two surfaces or trimmed curves at once is not kept: each has a copy of its own.
//!
//! The same shape gives the same bytes in every run: things are numbered in the order in which they are found.

use crate::bin_tools::{at, continuity, read_geometry, write_geometry, FormatVersion, In, Out};
use crate::brep::{CurveRepresentation, GCurve, PointRepresentation, TEdge, TFace, TVertex};
use crate::error::{Error, Result};
use crate::shape_set::geom_read::Source;
use crate::shape_set::geom_write::Sink;
use crate::shape_set::{Geometry, LocationSet, ShapeSet};
use crate::top_abs::{Orientation, ShapeEnum};
use crate::top_loc::Location;
use crate::topods::{Builder, Shape, TShape};
use occt_geom::geom2d::{Curve2d, HCurve2d};
use occt_gp::{Mat, Pnt2d, Trsf, TrsfForm, XYZ};

/// The triangles of a face without a surface are written with their normals.
const VERSION: FormatVersion = FormatVersion::V4;

/// The bytes of `s`. An error for a null shape, and for one that holds a curve of a kind that has no bytes.
pub fn write(s: &Shape) -> Result<Vec<u8>> {
    if s.is_null() {
        return Err(Error::NullObject("exact::write"));
    }
    let mut set = ShapeSet::new(false, false);
    set.add(s);
    if set.curves2d.items.iter().any(|c| has_no_bytes(c)) {
        return Err(Error::Format("a curve on a surface has no bytes"));
    }
    let mut o = Out(Vec::with_capacity(4096));
    write_locations(&set.locations, &mut o)?;
    write_geometry(&set, VERSION, &mut o);
    o.index(set.nb_shapes());
    for sh in &set.shapes {
        if let Some(t) = sh.tshape() {
            write_shape(&set, t, &mut o)?;
        }
    }
    write_reference(&set, s, &mut o)?;
    Ok(o.0)
}

fn has_no_bytes(c: &Curve2d) -> bool {
    match c {
        Curve2d::Other(_) => true,
        Curve2d::Trimmed(t) => has_no_bytes(t.basis_curve()),
        Curve2d::Offset(x) => has_no_bytes(x.basis_curve()),
        _ => false,
    }
}

/// The number of a location, which is in the set unless it belongs to something that is written nowhere else.
fn write_location(locs: &LocationSet, l: &Location, o: &mut Out) -> Result<()> {
    let n = locs.index(l);
    if n == 0 && !l.is_identity() {
        return Err(Error::Format("the location of an edge without a curve"));
    }
    o.index(n);
    Ok(())
}

/// An elementary location is its transformation, another one the elementary ones it is made of.
fn write_locations(locs: &LocationSet, o: &mut Out) -> Result<()> {
    o.index(locs.nb_locations());
    for l in locs.items() {
        if l.first_power() == 1 && l.next_location().is_identity() {
            o.byte(1);
            write_trsf(l.first_datum().transformation(), o);
            continue;
        }
        o.byte(2);
        o.index(l.len());
        for (datum, power) in l.items() {
            write_location(locs, &Location::from_datum(datum), o)?;
            o.int(power);
        }
    }
    Ok(())
}

fn write_trsf(t: &Trsf, o: &mut Out) {
    o.real(t.scale_factor());
    o.byte(t.form() as u8);
    t.h_vectorial_part().m.iter().flatten().for_each(|x| o.real(*x));
    let v = t.translation_part();
    [v.x(), v.y(), v.z()].into_iter().for_each(|x| o.real(x));
}

fn write_reference(set: &ShapeSet, s: &Shape, o: &mut Out) -> Result<()> {
    o.index(set.index(s));
    o.byte(s.orientation() as u8);
    write_location(&set.locations, s.location(), o)
}

fn write_points(points: &[&Pnt2d], o: &mut Out) {
    points.iter().flat_map(|p| [p.x(), p.y()]).for_each(|x| o.real(x));
}

fn write_shape(set: &ShapeSet, t: &TShape, o: &mut Out) -> Result<()> {
    o.byte(t.shape_type() as u8);
    if let Some(v) = t.vertex_data() {
        write_vertex(set, &v, o)?;
    }
    if let Some(e) = t.edge_data() {
        write_edge(set, &e, o)?;
    }
    if let Some(f) = t.face_data() {
        o.boolean(f.natural_restriction);
        o.real(f.tolerance);
        o.index(set.surfaces.find(f.surface.as_ref()));
        write_location(&set.locations, &f.location, o)?;
        o.index(set.triangulations.find(set.mesh_of(&f)));
    }
    o.0.extend_from_slice(&t.state_bits().to_le_bytes());
    let children = t.children();
    o.index(children.len());
    children.iter().try_for_each(|c| write_reference(set, c, o))
}

fn write_vertex(set: &ShapeSet, v: &TVertex, o: &mut Out) -> Result<()> {
    [v.tolerance, v.pnt.x(), v.pnt.y(), v.pnt.z()].into_iter().for_each(|x| o.real(x));
    o.index(v.points.len());
    for p in &v.points {
        match p {
            PointRepresentation::OnCurve { curve, .. } => {
                o.byte(1);
                o.index(set.curves.find(curve.as_ref()));
            }
            PointRepresentation::OnCurveOnSurface { pcurve, surface, .. } => {
                o.byte(2);
                o.index(set.curves2d.find(pcurve.as_ref()));
                o.index(set.surfaces.find(surface.as_ref()));
            }
            PointRepresentation::OnSurface { parameter2, surface, .. } => {
                o.byte(3);
                o.real(*parameter2);
                o.index(set.surfaces.find(surface.as_ref()));
            }
        }
        o.real(p.parameter());
        write_location(&set.locations, p.location(), o)?;
    }
    Ok(())
}

fn write_edge(set: &ShapeSet, e: &TEdge, o: &mut Out) -> Result<()> {
    o.real(e.tolerance);
    [e.same_parameter(), e.same_range(), e.degenerated()].into_iter().for_each(|f| o.boolean(f));
    for c in &e.curves {
        match c {
            CurveRepresentation::Curve3D { curve, .. } => {
                o.byte(1);
                o.index(set.curves.find(curve.as_ref()));
            }
            CurveRepresentation::CurveOnSurface { pcurve, surface, uv1, uv2, .. } => {
                o.byte(2);
                o.index(set.curves2d.find(Some(pcurve)));
                o.index(set.surfaces.find(surface.as_ref()));
                write_points(&[uv1, uv2], o);
            }
            CurveRepresentation::CurveOnClosedSurface {
                pcurve, pcurve2, surface, continuity, uv1, uv2, uv21, uv22, ..
            } => {
                o.byte(3);
                o.index(set.curves2d.find(Some(pcurve)));
                o.index(set.curves2d.find(Some(pcurve2)));
                o.byte(*continuity as u8);
                o.index(set.surfaces.find(surface.as_ref()));
                write_points(&[uv1, uv2, uv21, uv22], o);
            }
            CurveRepresentation::CurveOn2Surfaces { surface, surface2, location2, continuity, .. } => {
                o.byte(4);
                o.byte(*continuity as u8);
                o.index(set.surfaces.find(surface.as_ref()));
                o.index(set.surfaces.find(surface2.as_ref()));
                write_location(&set.locations, location2, o)?;
            }
            // Polygons are part of a mesh.
            _ => continue,
        }
        write_location(&set.locations, c.location(), o)?;
        if let Some(g) = c.gcurve() {
            o.real(g.first);
            o.real(g.last);
        }
    }
    o.byte(0);
    Ok(())
}

/// The shape that [`write`] gave these bytes for. An error for anything else.
pub fn read(bytes: &[u8]) -> Result<Shape> {
    let mut i = In::new(bytes, true);
    let mut sets = Geometry { locations: read_locations(&mut i)?, ..Default::default() };
    read_geometry(&mut i, VERSION, &mut sets)?;
    let n = i.int();
    let mut read = Read { i, sets, shapes: Vec::new() };
    let mut flags = Vec::new();
    for _ in 0..n {
        let (s, f) = read.shape()?;
        read.shapes.push(s);
        flags.push(f);
    }
    let s = read.reference()?;
    if !read.i.at_end() {
        return Err(Error::Format("bytes after the shape"));
    }
    // Last, because a shape that becomes a part of another one is marked so.
    for (s, f) in read.shapes.iter().zip(flags) {
        if let Some(t) = s.tshape() {
            t.set_flags(f);
        }
    }
    Ok(s)
}

fn read_locations(i: &mut In) -> Result<LocationSet> {
    let mut set = LocationSet::default();
    for _ in 0..i.int() {
        let l = match i.byte() {
            1 => Location::new(&read_trsf(i)?),
            2 => {
                let mut l = Location::default();
                for _ in 0..i.int() {
                    let (one, power) = (set.location(i.int())?, i.int());
                    if one.len() != 1 || one.first_power() != 1 || power == i32::MIN {
                        return Err(Error::Format("a part of a location"));
                    }
                    l = one.powered(i.check(power)?).multiplied(&l);
                }
                l
            }
            _ => return Err(Error::Format("the kind of a location")),
        };
        set.map_add(&i.check(l)?);
    }
    Ok(set)
}

fn read_trsf(i: &mut In) -> Result<Trsf> {
    let scale = i.real();
    let form = TrsfForm::from_i32(i.byte().into()).ok_or(Error::Format("the form of a location"))?;
    let m = std::array::from_fn(|_| std::array::from_fn(|_| i.real()));
    let v = XYZ::new(i.real(), i.real(), i.real());
    i.check(())?;
    if !scale.is_finite() || scale == 0.0 {
        return Err(Error::Format("the scale of a location"));
    }
    Ok(Trsf::from_parts_unchecked(scale, form, Mat { m }, v))
}

struct Read<'a> {
    i: In<'a>,
    sets: Geometry,
    shapes: Vec<Shape>,
}

impl Read<'_> {
    fn location(&mut self) -> Result<Location> {
        let l = self.i.int();
        self.sets.locations.location(l)
    }

    fn pcurve(&mut self) -> Result<HCurve2d> {
        at(&self.sets.curves2d, self.i.int())?.ok_or(Error::Format("a curve on a surface is missing"))
    }

    fn uv(&mut self) -> (Pnt2d, Pnt2d) {
        (self.i.pnt2d(), self.i.pnt2d())
    }

    fn reference(&mut self) -> Result<Shape> {
        let s = usize::try_from(self.i.int()).ok().and_then(|n| self.shapes.get(n.checked_sub(1)?)).cloned();
        let mut s = s.ok_or(Error::Format("the number of a shape"))?;
        s.set_orientation(match self.i.byte() {
            0 => Orientation::Forward,
            1 => Orientation::Reversed,
            2 => Orientation::Internal,
            3 => Orientation::External,
            _ => return Err(Error::Format("an orientation")),
        });
        s.set_location(self.location()?);
        self.i.check(s)
    }

    /// A shape with its parts, and the flags it is to have.
    fn shape(&mut self) -> Result<(Shape, u16)> {
        let kind = ShapeEnum::from_i32(self.i.byte().into());
        let t = match kind.ok_or(Error::Format("the kind of a shape"))? {
            ShapeEnum::Vertex => TShape::new_vertex(self.vertex()?),
            ShapeEnum::Edge => TShape::new_edge(self.edge()?),
            ShapeEnum::Face => TShape::new_face(self.face()?),
            ShapeEnum::Shape => return Err(Error::Format("the kind of a shape")),
            container => TShape::new_container(container),
        };
        let s = Shape::from_tshape(t);
        let flags = u16::from_le_bytes(self.i.take());
        for _ in 0..self.i.int() {
            let part = self.reference()?;
            Builder.add(&s, &part)?;
        }
        self.i.check((s, flags))
    }

    fn vertex(&mut self) -> Result<TVertex> {
        let mut v = TVertex { tolerance: self.i.real(), pnt: self.i.pnt(), points: Vec::new() };
        for _ in 0..self.i.int() {
            let location = Location::default();
            let mut p = match self.i.byte() {
                1 => PointRepresentation::OnCurve { parameter: 0.0, curve: at(&self.sets.curves, self.i.int())?, location },
                2 => PointRepresentation::OnCurveOnSurface {
                    parameter: 0.0,
                    pcurve: at(&self.sets.curves2d, self.i.int())?,
                    surface: at(&self.sets.surfaces, self.i.int())?,
                    location,
                },
                3 => PointRepresentation::OnSurface {
                    parameter: 0.0,
                    parameter2: self.i.real(),
                    surface: at(&self.sets.surfaces, self.i.int())?,
                    location,
                },
                _ => return Err(Error::Format("where a vertex lies")),
            };
            p.set_parameter(self.i.real());
            p.set_location(self.location()?);
            v.points.push(p);
        }
        self.i.check(v)
    }

    fn edge(&mut self) -> Result<TEdge> {
        let mut e = TEdge::default();
        e.tolerance = self.i.real();
        e.set_same_parameter(self.i.boolean());
        e.set_same_range(self.i.boolean());
        e.set_degenerated(self.i.boolean());
        loop {
            occt_parallel::tick();
            let g = GCurve { location: Location::default(), first: 0.0, last: 0.0 };
            let mut c = match self.i.byte() {
                0 => return self.i.check(e),
                1 => CurveRepresentation::Curve3D { g, curve: at(&self.sets.curves, self.i.int())? },
                2 => {
                    let (pcurve, surface) = (self.pcurve()?, at(&self.sets.surfaces, self.i.int())?);
                    let (uv1, uv2) = self.uv();
                    CurveRepresentation::CurveOnSurface { g, pcurve, surface, uv1, uv2 }
                }
                3 => {
                    let (pcurve, pcurve2) = (self.pcurve()?, self.pcurve()?);
                    let continuity = continuity(self.i.byte())?;
                    let surface = at(&self.sets.surfaces, self.i.int())?;
                    let ((uv1, uv2), (uv21, uv22)) = (self.uv(), self.uv());
                    CurveRepresentation::CurveOnClosedSurface {
                        g, pcurve, pcurve2, surface, continuity, uv1, uv2, uv21, uv22,
                    }
                }
                4 => CurveRepresentation::CurveOn2Surfaces {
                    continuity: continuity(self.i.byte())?,
                    surface: at(&self.sets.surfaces, self.i.int())?,
                    surface2: at(&self.sets.surfaces, self.i.int())?,
                    location2: self.location()?,
                    location: Location::default(),
                },
                _ => return Err(Error::Format("the kind of a curve of an edge")),
            };
            c.set_location(self.location()?);
            if let Some(g) = c.gcurve_mut() {
                (g.first, g.last) = (self.i.real(), self.i.real());
            }
            e.curves.push(c);
        }
    }

    fn face(&mut self) -> Result<TFace> {
        let mut f = TFace::default();
        f.natural_restriction = self.i.boolean();
        f.tolerance = self.i.real();
        f.surface = at(&self.sets.surfaces, self.i.int())?;
        f.location = self.location()?;
        if let Some(t) = at(&self.sets.triangulations, self.i.int())? {
            f.set_triangulation(Some(t), true);
        }
        self.i.check(f)
    }
}
