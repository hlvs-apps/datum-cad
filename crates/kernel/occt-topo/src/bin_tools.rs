// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BinTools (TKBRep/BinTools): the binary `.brep` format. BinTools::Write and Read, BinTools_ShapeSet with
//! BinTools_LocationSet, BinTools_CurveSet, BinTools_Curve2dSet and BinTools_SurfaceSet.
//!
//! The bytes are those of a little endian machine. A node number that is outside of its triangulation is an error here,
//! OCCT keeps it.
//!
//! [`Reader`] reads a file in the steps of BinTools_ShapeSet::Read, so that a caller can change the locations before
//! the geometry is read (what a class derived from BinTools_ShapeSet does in ReadGeometry).

use crate::brep::{Continuity, CurveRepresentation, PointRepresentation};
use crate::error::{Error, Result};
use crate::poly::{HTriangulation, Polygon3D, PolygonOnTriangulation, Triangulation};
use crate::shape_set::geom_read::{ax2_of, ax3_of, read_curve, read_curve2d, read_surface, Source};
use crate::shape_set::geom_write::{write_curve, write_curve2d, write_surface, Sink};
use crate::shape_set::{Geometry, LocationSet, ShapeSet};
use crate::top_abs::{Orientation, ShapeEnum};
use crate::top_loc::Location;
use crate::topods::{Builder, Edge, Face, Shape};
use occt_gp::{Ax2, Ax22d, Ax3, Dir, Dir2d, Pnt2d, Trsf, XY, XYZ};
use std::sync::Arc;

/// BinTools_FormatVersion
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum FormatVersion {
    V1 = 1,
    V2,
    V3,
    V4,
}

impl FormatVersion {
    pub const CURRENT: FormatVersion = FormatVersion::V4;
    const ALL: [FormatVersion; 4] = [Self::V1, Self::V2, Self::V3, Self::V4];

    /// THE_ASCII_VERSIONS
    fn title(self) -> &'static str {
        match self {
            Self::V1 => "Open CASCADE Topology V1 (c)",
            Self::V2 => "Open CASCADE Topology V2 (c)",
            Self::V3 => "Open CASCADE Topology V3 (c)",
            Self::V4 => "Open CASCADE Topology V4, (c) Open Cascade",
        }
    }
    /// Whether the ends of a pcurve are in the file.
    fn has_uv_points(self) -> bool {
        matches!(self, Self::V2 | Self::V3)
    }
}

/// The ostream (BinTools_OStream, PutReal, PutInteger, PutBool, PutExtChar).
pub(crate) struct Out(pub Vec<u8>);

impl Out {
    fn text(&mut self, s: &str) {
        self.0.extend_from_slice(s.as_bytes());
    }
    pub fn byte(&mut self, b: u8) {
        self.0.push(b);
    }
    pub fn index(&mut self, i: usize) {
        self.int(i as i32);
    }
}

impl Sink for Out {
    fn kind(&mut self, k: u8) {
        self.byte(k);
    }
    fn degree(&mut self, d: i32) {
        self.0.extend_from_slice(&(d as u16).to_le_bytes());
    }
    fn int(&mut self, i: i32) {
        self.0.extend_from_slice(&i.to_le_bytes());
    }
    fn boolean(&mut self, b: bool) {
        self.byte(b.into());
    }
    fn real(&mut self, x: f64) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn gap(&mut self, _: &str) {}
}

/// BinTools::Write(S, stream, theWithTriangles, theWithNormals, version)
pub fn write(s: &Shape, with_triangles: bool, with_normals: bool, version: FormatVersion) -> Vec<u8> {
    let mut set = ShapeSet::new(with_triangles, with_normals);
    set.add(s);
    write_set(&set, s, version)
}

/// BinTools_ShapeSet::Write(OS), then Write(S, OS) of a shape that was added to the set.
pub fn write_set(set: &ShapeSet, s: &Shape, version: FormatVersion) -> Vec<u8> {
    let mut o = Out(Vec::with_capacity(4096));
    o.text(&format!("\n{}\n", version.title()));
    write_locations(&set.locations, &mut o);
    write_geometry(set, version, &mut o);
    o.text(&format!("\nTShapes {}\n", set.nb_shapes()));
    for sh in &set.shapes {
        o.byte(sh.shape_type() as u8);
        write_shape(set, sh, version, &mut o);
        for f in [sh.free(), sh.modified(), sh.checked(), sh.orientable(), sh.closed(), sh.infinite(), sh.convex()] {
            o.boolean(f);
        }
        if let Some(t) = sh.tshape() {
            for c in t.children().iter() {
                write_reference(set, c, &mut o);
            }
        }
        write_reference(set, &Shape::default(), &mut o);
    }
    write_reference(set, s, &mut o);
    o.0
}

/// BinTools_ShapeSet::WriteGeometry, after the locations
pub(crate) fn write_geometry(set: &ShapeSet, version: FormatVersion, o: &mut Out) {
    o.text(&format!("Curve2ds {}\n", set.curves2d.items.len()));
    for c in &set.curves2d.items {
        write_curve2d(c, o);
    }
    o.text(&format!("Curves {}\n", set.curves.items.len()));
    for c in &set.curves.items {
        write_curve(c, o);
    }
    write_polygons3d(&set.polygons3d.items, o);
    write_polygons_on_triangulation(&set.nodes.items, o);
    o.text(&format!("Surfaces {}\n", set.surfaces.items.len()));
    for c in &set.surfaces.items {
        write_surface(c, o);
    }
    write_triangulations(&set.triangulations.items, version, o);
}

/// BinTools_ShapeSet::WritePolygon3D
fn write_polygons3d(items: &[Arc<Polygon3D>], o: &mut Out) {
    o.text(&format!("Polygon3D {}\n", items.len()));
    for p in items {
        o.index(p.nodes.len());
        o.boolean(p.has_parameters());
        o.real(p.deflection);
        p.nodes.iter().flat_map(|n| [n.x(), n.y(), n.z()]).for_each(|x| o.real(x));
        p.parameters.iter().for_each(|x| o.real(*x));
    }
}

/// BinTools_ShapeSet::WritePolygonOnTriangulation
fn write_polygons_on_triangulation(items: &[Arc<PolygonOnTriangulation>], o: &mut Out) {
    o.text(&format!("PolygonOnTriangulations {}\n", items.len()));
    for p in items {
        o.index(p.nodes.len());
        p.nodes.iter().for_each(|n| o.index(*n));
        o.real(p.deflection);
        o.boolean(p.has_parameters());
        p.parameters.iter().for_each(|x| o.real(*x));
    }
}

/// BinTools_ShapeSet::WriteTriangulation. The normals are only in the fourth version.
fn write_triangulations(items: &[(HTriangulation, bool)], version: FormatVersion, o: &mut Out) {
    o.text(&format!("Triangulations {}\n", items.len()));
    for (t, normals) in items {
        let t = t.read();
        let normals = *normals && t.has_normals();
        o.index(t.nb_nodes());
        o.index(t.nb_triangles());
        o.boolean(t.has_uv_nodes());
        if version >= FormatVersion::V4 {
            o.boolean(normals);
        }
        o.real(t.deflection);
        t.nodes.iter().flat_map(|n| [n.x(), n.y(), n.z()]).for_each(|x| o.real(x));
        t.uv_nodes.iter().flat_map(|n| [n.x(), n.y()]).for_each(|x| o.real(x));
        t.triangles.iter().flatten().for_each(|n| o.index(*n));
        if version >= FormatVersion::V4 && normals {
            t.normals.iter().flatten().for_each(|x| o.0.extend_from_slice(&x.to_le_bytes()));
        }
    }
}

/// BinTools_ShapeSet::Write(S, OS): the number of a shape, counted from the end.
fn write_reference(set: &ShapeSet, s: &Shape, o: &mut Out) {
    if s.is_null() {
        o.byte(b'*');
        return;
    }
    o.byte(s.orientation() as u8);
    o.index(set.nb_shapes() - set.index(s) + 1);
    o.index(set.locations.index(s.location()));
}

/// BinTools_LocationSet::Write
fn write_locations(locs: &LocationSet, o: &mut Out) {
    o.text(&format!("Locations {}\n", locs.nb_locations()));
    for l in locs.items() {
        let mut l2 = l.next_location().clone();
        if l2.is_identity() && l.first_power() == 1 {
            o.byte(1);
            write_trsf(l.transformation(), o);
            continue;
        }
        o.byte(2);
        o.index(locs.find_index(&Location::from_datum(l.first_datum())));
        o.int(l.first_power());
        while !l2.is_identity() {
            occt_parallel::tick();
            o.index(locs.find_index(&Location::from_datum(l2.first_datum())));
            o.int(l2.first_power());
            l2 = l2.next_location().clone();
        }
        o.int(0);
    }
}

/// operator<<(OS, gp_Trsf)
fn write_trsf(t: &Trsf, o: &mut Out) {
    let v = t.translation_part();
    let m = t.vectorial_part();
    for (r, x) in [v.x(), v.y(), v.z()].into_iter().enumerate() {
        for c in 1..=3 {
            o.real(m.value(r as i32 + 1, c).expect("a row and a column of 1 to 3"));
        }
        o.real(x);
    }
}

/// BinTools_ShapeSet::WriteShape
fn write_shape(set: &ShapeSet, s: &Shape, version: FormatVersion, o: &mut Out) {
    let Some(t) = s.tshape() else { return };
    if let Some(tv) = t.vertex_data() {
        // BRep_Tool::Tolerance is never below Precision::Confusion.
        let least = occt_gp::precision::confusion();
        o.real(if tv.tolerance > least { tv.tolerance } else { least });
        for x in [tv.pnt.x(), tv.pnt.y(), tv.pnt.z()] {
            o.real(x);
        }
        for pr in &tv.points {
            match pr {
                PointRepresentation::OnCurve { parameter, curve, .. } => {
                    o.byte(1);
                    o.real(*parameter);
                    o.index(set.curves.find(curve.as_ref()));
                }
                PointRepresentation::OnCurveOnSurface { parameter, pcurve, surface, .. } => {
                    o.byte(2);
                    o.real(*parameter);
                    o.index(set.curves2d.find(pcurve.as_ref()));
                    o.index(set.surfaces.find(surface.as_ref()));
                }
                PointRepresentation::OnSurface { parameter, parameter2, surface, .. } => {
                    // OCCT writes the second parameter first, and reads it as the first.
                    o.byte(3);
                    o.real(*parameter2);
                    o.real(*parameter);
                    o.index(set.surfaces.find(surface.as_ref()));
                }
            }
            o.index(set.locations.index(pr.location()));
        }
        o.byte(0);
    }
    if let Some(te) = t.edge_data() {
        let e = Edge::from_shape_unchecked(s.clone());
        o.real(te.tolerance);
        o.boolean(crate::brep::tool::same_parameter(&e));
        o.boolean(crate::brep::tool::same_range(&e));
        o.boolean(crate::brep::tool::degenerated(&e));
        for cr in &te.curves {
            match cr {
                CurveRepresentation::Curve3D { g, curve } => {
                    if curve.is_some() {
                        o.byte(1);
                        o.index(set.curves.find(curve.as_ref()));
                        o.index(set.locations.index(&g.location));
                        o.real(g.first);
                        o.real(g.last);
                    }
                }
                CurveRepresentation::CurveOnSurface { g, pcurve, surface, uv1, uv2 } => {
                    o.byte(2);
                    o.index(set.curves2d.find(Some(pcurve)));
                    o.index(set.surfaces.find(surface.as_ref()));
                    o.index(set.locations.index(&g.location));
                    o.real(g.first);
                    o.real(g.last);
                    write_uv_points(uv1, uv2, version, o);
                }
                CurveRepresentation::CurveOnClosedSurface {
                    g, pcurve, pcurve2, surface, continuity, uv21, uv22, ..
                } => {
                    o.byte(3);
                    o.index(set.curves2d.find(Some(pcurve)));
                    o.index(set.curves2d.find(Some(pcurve2)));
                    o.byte(*continuity as u8);
                    o.index(set.surfaces.find(surface.as_ref()));
                    o.index(set.locations.index(&g.location));
                    o.real(g.first);
                    o.real(g.last);
                    write_uv_points(uv21, uv22, version, o);
                }
                CurveRepresentation::CurveOn2Surfaces { location, surface, surface2, location2, continuity } => {
                    o.byte(4);
                    o.byte(*continuity as u8);
                    o.index(set.surfaces.find(surface.as_ref()));
                    o.index(set.locations.index(location));
                    o.index(set.surfaces.find(surface2.as_ref()));
                    o.index(set.locations.index(location2));
                }
                _ if !set.is_with_triangles() => {}
                CurveRepresentation::Polygon3D { location, polygon } => {
                    if polygon.is_some() {
                        o.byte(5);
                        o.index(set.polygons3d.find(polygon.as_ref()));
                        o.index(set.locations.index(location));
                    }
                }
                CurveRepresentation::PolygonOnTriangulation { location, triangulation, polygon } => {
                    o.byte(6);
                    o.index(set.nodes.find(polygon.as_ref()));
                    o.index(set.triangulations.find(triangulation.as_ref()));
                    o.index(set.locations.index(location));
                }
                CurveRepresentation::PolygonOnClosedTriangulation { location, triangulation, polygon, polygon2 } => {
                    o.byte(7);
                    o.index(set.nodes.find(polygon.as_ref()));
                    o.index(set.nodes.find(polygon2.as_ref()));
                    o.index(set.triangulations.find(triangulation.as_ref()));
                    o.index(set.locations.index(location));
                }
                // A polygon in the parameters of a surface has no place in the format.
                CurveRepresentation::PolygonOnSurface { .. } | CurveRepresentation::PolygonOnClosedSurface { .. } => {}
            }
        }
        o.byte(0);
    }
    if let Some(tf) = t.face_data() {
        o.boolean(tf.natural_restriction);
        o.real(tf.tolerance);
        o.index(set.surfaces.find(tf.surface.as_ref()));
        o.index(set.locations.index(&tf.location));
        // 0: meshes are not asked for; 1: there is none.
        match set.mesh_of(&tf) {
            Some(t) => {
                o.byte(2);
                o.index(set.triangulations.find(Some(t)));
            }
            None => o.byte((set.is_with_triangles() || tf.surface.is_none()).into()),
        }
    }
}

fn write_uv_points(first: &Pnt2d, last: &Pnt2d, version: FormatVersion, o: &mut Out) {
    if version.has_uv_points() {
        for x in [first.x(), first.y(), last.x(), last.y()] {
            o.real(x);
        }
    }
}

/// The istream (GetReal, GetInteger, GetBool, GetExtChar).
pub(crate) struct In<'a> {
    s: &'a [u8],
    pos: usize,
    failed: bool,
    /// Directions and frames are taken as they are written ([`crate::exact`]). OCCT normalises the directions and
    /// computes a frame again from two of them.
    exact: bool,
}

impl<'a> In<'a> {
    pub fn new(s: &'a [u8], exact: bool) -> In<'a> {
        In { s, pos: 0, failed: false, exact }
    }
    /// Whether every byte was read.
    pub fn at_end(&self) -> bool {
        self.pos == self.s.len()
    }
    pub fn take<const N: usize>(&mut self) -> [u8; N] {
        match self.s.get(self.pos..self.pos + N) {
            Some(b) => {
                self.pos += N;
                b.try_into().expect("N bytes")
            }
            None => {
                self.failed = true;
                [0; N]
            }
        }
    }
    /// IS.get()
    pub fn byte(&mut self) -> u8 {
        self.take::<1>()[0]
    }
    fn skip_blanks(&mut self) {
        while self.s.get(self.pos).is_some_and(|b| b.is_ascii_whitespace()) {
            occt_parallel::tick();
            self.pos += 1;
        }
    }
    /// `IS >> char[]`
    fn word(&mut self) -> &str {
        self.skip_blanks();
        let start = self.pos;
        while self.s.get(self.pos).is_some_and(|b| !b.is_ascii_whitespace()) {
            occt_parallel::tick();
            self.pos += 1;
        }
        std::str::from_utf8(&self.s[start..self.pos]).unwrap_or("")
    }
    /// The head of a table: its title, the number of its entries, a line end.
    fn table(&mut self, title: &'static str) -> Result<i32> {
        if self.word() != title {
            return Err(Error::Format(title));
        }
        let n = self.word().parse().map_err(|_| Error::Format(title))?;
        self.byte();
        self.check(n)
    }
    /// A value, unless the file ended.
    pub fn check<T>(&self, v: T) -> Result<T> {
        if self.failed {
            return Err(Error::Format("Storage_StreamTypeMismatchError"));
        }
        Ok(v)
    }
}

impl Source for In<'_> {
    fn failed(&self) -> bool {
        self.failed
    }
    fn set_failed(&mut self) {
        self.failed = true;
    }
    fn kind(&mut self) -> i32 {
        self.byte().into()
    }
    fn degree(&mut self) -> i32 {
        u16::from_le_bytes(self.take()).into()
    }
    fn int(&mut self) -> i32 {
        i32::from_le_bytes(self.take())
    }
    fn boolean(&mut self) -> bool {
        self.byte() != 0
    }
    fn real(&mut self) -> f64 {
        f64::from_le_bytes(self.take())
    }
    fn dir(&mut self) -> Dir {
        let v = XYZ::new(self.real(), self.real(), self.real());
        if self.exact {
            return Dir::from_xyz_unchecked(v);
        }
        Dir::from_xyz(v).unwrap_or(Dir::DX)
    }
    fn dir2d(&mut self) -> Dir2d {
        let v = XY::new(self.real(), self.real());
        if self.exact {
            return Dir2d::from_xy_unchecked(v);
        }
        Dir2d::new(v.x(), v.y()).unwrap_or_default()
    }
    fn ax2(&mut self) -> Option<Ax2> {
        let (p, n, vx, vy) = (self.pnt(), self.dir(), self.dir(), self.dir());
        if self.exact {
            return Some(Ax2::from_parts_unchecked(p, n, vx, vy));
        }
        ax2_of(p, n, vx)
    }
    fn ax3(&mut self) -> Option<Ax3> {
        let (p, n, vx, vy) = (self.pnt(), self.dir(), self.dir(), self.dir());
        if self.exact {
            return Some(Ax3::from_parts_unchecked(p, n, vx, vy));
        }
        ax3_of(p, n, vx, vy)
    }
    fn ax22d(&mut self) -> Ax22d {
        let (p, vx, vy) = (self.pnt2d(), self.dir2d(), self.dir2d());
        if self.exact {
            return Ax22d::from_parts_unchecked(p, vx, vy);
        }
        Ax22d::new(p, vx, vy)
    }
}

/// BinTools::Read(S, stream)
pub fn read(bytes: &[u8]) -> Result<Shape> {
    Reader::new(bytes)?.finish()
}

/// BinTools_ShapeSet::Read, stopped after the locations.
pub struct Reader<'a> {
    i: In<'a>,
    version: FormatVersion,
    sets: Geometry,
    shapes: Vec<Shape>,
}

impl<'a> Reader<'a> {
    /// The version line and the locations.
    pub fn new(bytes: &'a [u8]) -> Result<Reader<'a>> {
        let mut i = In::new(bytes, false);
        let version = loop {
            occt_parallel::tick();
            let rest = &i.s[i.pos..];
            let Some(end) = rest.iter().position(|b| *b == b'\n') else {
                return Err(Error::Format("File was not written with this version of the topology"));
            };
            let line = std::str::from_utf8(&rest[..end]).unwrap_or("").trim_end_matches('\r');
            i.pos += end + 1;
            if let Some(v) = FormatVersion::ALL.into_iter().find(|v| v.title() == line) {
                break v;
            }
        };
        let locations = read_locations(&mut i)?;
        Ok(Reader { i, version, sets: Geometry { locations, ..Default::default() }, shapes: Vec::new() })
    }

    /// FormatNb
    pub fn version(&self) -> FormatVersion {
        self.version
    }

    /// Locations
    pub fn locations(&self) -> &LocationSet {
        &self.sets.locations
    }

    /// ChangeLocations
    pub fn change_locations(&mut self) -> &mut LocationSet {
        &mut self.sets.locations
    }

    /// The geometry and the shapes; the result is the last shape (ReadSubs).
    pub fn finish(self) -> Result<Shape> {
        self.finish_all().map(|(s, _)| s)
    }

    /// The result and how many bytes the shape takes.
    pub fn finish_all(mut self) -> Result<(Shape, usize)> {
        read_geometry(&mut self.i, self.version, &mut self.sets)?;
        let nb = self.i.table("TShapes")?;
        for _ in 0..nb {
            let t = ShapeEnum::from_i32(self.i.byte().into()).ok_or(Error::Format("Unexpected topology type"))?;
            let s = self.read_shape(t)?;
            self.read_flags_and_subs(&s, t, nb)?;
            self.shapes.push(s);
        }
        let s = self.read_subs(nb)?.unwrap_or_default();
        Ok((s, self.i.pos))
    }

    fn location(&mut self) -> Result<Location> {
        let l = self.i.int();
        self.sets.locations.location(l)
    }

    /// ReadShape
    fn read_shape(&mut self, t: ShapeEnum) -> Result<Shape> {
        let b = Builder;
        Ok(match t {
            ShapeEnum::Vertex => self.read_vertex()?,
            ShapeEnum::Edge => self.read_edge()?,
            ShapeEnum::Wire => b.make_wire().into(),
            ShapeEnum::Face => {
                let f = b.make_face_empty();
                let natural = self.i.boolean();
                let tol = self.i.real();
                let s = self.i.int();
                let s = at(&self.sets.surfaces, s)?;
                let l = self.location()?;
                b.update_face(&f, s, &l, tol)?;
                b.natural_restriction(&f, natural)?;
                if self.i.byte() == 2 {
                    let t = self.i.int();
                    let t = at(&self.sets.triangulations, t)?;
                    b.update_face_triangulation(&f, t, true)?;
                }
                f.into()
            }
            ShapeEnum::Shell => b.make_shell().into(),
            ShapeEnum::Solid => b.make_solid().into(),
            ShapeEnum::CompSolid => b.make_compsolid().into(),
            ShapeEnum::Compound => b.make_compound().into(),
            ShapeEnum::Shape => return Err(Error::Format("Unexpected topology type")),
        })
    }

    fn read_vertex(&mut self) -> Result<Shape> {
        let tol = self.i.real();
        let p = self.i.pnt();
        let v = Builder.make_vertex(&p, tol);
        loop {
            occt_parallel::tick();
            let mut p1 = 0.0;
            let val;
            if self.version == FormatVersion::V3 {
                val = self.i.byte();
                if (1..=3).contains(&val) {
                    p1 = self.i.real();
                }
            } else {
                // Older files have the parameter before the number of the case.
                let pos = self.i.pos;
                let old = (self.i.real(), self.i.byte());
                if !self.i.failed && (1..=3).contains(&old.1) {
                    (p1, val) = old;
                } else {
                    self.i.pos = pos;
                    self.i.failed = false;
                    val = self.i.byte();
                    if (1..=3).contains(&val) {
                        p1 = self.i.real();
                    }
                }
            }
            let mut pr = match val {
                0 => break,
                1 => {
                    let c = self.i.int();
                    at(&self.sets.curves, c)?.map(|c| PointRepresentation::OnCurve {
                        parameter: p1,
                        curve: Some(c),
                        location: Location::default(),
                    })
                }
                2 => {
                    let (pc, s) = (self.i.int(), self.i.int());
                    let (pc, s) = (at(&self.sets.curves2d, pc)?, at(&self.sets.surfaces, s)?);
                    (pc.is_some() && s.is_some()).then_some(PointRepresentation::OnCurveOnSurface {
                        parameter: p1,
                        pcurve: pc,
                        surface: s,
                        location: Location::default(),
                    })
                }
                3 => {
                    let p2 = self.i.real();
                    let s = self.i.int();
                    at(&self.sets.surfaces, s)?.map(|s| PointRepresentation::OnSurface {
                        parameter: p1,
                        parameter2: p2,
                        surface: Some(s),
                        location: Location::default(),
                    })
                }
                _ => return Err(Error::Format("UnExpected BRep_PointRepresentation")),
            };
            let l = self.location()?;
            if let Some(pr) = &mut pr {
                pr.set_location(l);
            }
            self.i.check(())?;
            if let (Some(pr), Some(mut tv)) = (pr, v.tshape().and_then(|t| t.vertex_data_mut())) {
                tv.points.push(pr);
            }
        }
        self.i.check(v.into())
    }

    fn read_edge(&mut self) -> Result<Shape> {
        let b = Builder;
        let e: Edge = b.make_edge_empty();
        let tol = self.i.real();
        let flag = self.i.boolean();
        b.same_parameter(&e, flag)?;
        let flag = self.i.boolean();
        b.same_range(&e, flag)?;
        let flag = self.i.boolean();
        b.degenerated(&e, flag)?;
        loop {
            occt_parallel::tick();
            let val = self.i.byte();
            self.i.check(())?;
            match val {
                0 => break,
                1 => {
                    let c = self.i.int();
                    let c = at(&self.sets.curves, c)?;
                    let l = self.location()?;
                    let (first, last) = (self.i.real(), self.i.real());
                    if c.is_some() {
                        b.update_edge_curve(&e, c, &l, tol)?;
                        b.range(&e, first, last, true)?;
                    }
                }
                2 | 3 => {
                    let closed = val == 3;
                    let pc = self.i.int();
                    let c1 = at(&self.sets.curves2d, pc)?;
                    let (mut c2, mut reg) = (None, Continuity::C0);
                    if closed {
                        let pc2 = self.i.int();
                        c2 = at(&self.sets.curves2d, pc2)?;
                        reg = continuity(self.i.byte())?;
                    }
                    let s = self.i.int();
                    let s = at(&self.sets.surfaces, s)?;
                    let l = self.location()?;
                    let (first, last) = (self.i.real(), self.i.real());
                    let uv = self.version.has_uv_points().then(|| (self.i.pnt2d(), self.i.pnt2d()));
                    if c1.is_none() || (closed && c2.is_none()) || s.is_none() {
                        continue;
                    }
                    let s = s.as_ref();
                    match (closed, uv) {
                        (true, Some((pf, pl))) => b.update_edge_pcurves_uv(&e, c1, c2, s, &l, tol, pf, pl)?,
                        (true, None) => b.update_edge_pcurves(&e, c1, c2, s, &l, tol)?,
                        (false, Some((pf, pl))) => b.update_edge_pcurve_uv(&e, c1, s, &l, tol, pf, pl)?,
                        (false, None) => b.update_edge_pcurve(&e, c1, s, &l, tol)?,
                    }
                    if closed {
                        b.continuity(&e, s, s, &l, &l, reg)?;
                    }
                    b.range_on_surface(&e, s, &l, first, last)?;
                }
                4 => {
                    let reg = continuity(self.i.byte())?;
                    let s = self.i.int();
                    let s = at(&self.sets.surfaces, s)?;
                    let l = self.location()?;
                    let s2 = self.i.int();
                    let s2 = at(&self.sets.surfaces, s2)?;
                    let l2 = self.location()?;
                    if s.is_some() && s2.is_some() {
                        b.continuity(&e, s.as_ref(), s2.as_ref(), &l, &l2, reg)?;
                    }
                }
                5 => {
                    let c = self.i.int();
                    let l = self.location()?;
                    self.sets.add_polygon3d(&e, c, &l)?;
                }
                6 | 7 => {
                    let pt = self.i.int();
                    let pt2 = (val == 7).then(|| self.i.int());
                    let t = self.i.int();
                    let l = self.location()?;
                    self.sets.add_polygons_on_triangulation(&e, pt, pt2, t, &l)?;
                }
                _ => return Err(Error::Format("Unexpected Curve Representation")),
            }
        }
        self.i.check(e.into())
    }

    /// ReadFlagsAndSubs
    fn read_flags_and_subs(&mut self, s: &Shape, t: ShapeEnum, nb: i32) -> Result<()> {
        let mut flags = [false; 7];
        for f in &mut flags {
            *f = self.i.boolean();
        }
        while let Some(sub) = self.read_subs(nb)? {
            occt_parallel::tick();
            Builder.add(s, &sub)?;
        }
        let [free, modified, checked, orientable, closed, infinite, convex] = flags;
        s.set_free(free);
        s.set_modified(modified);
        // The first format leaves the check to the reader.
        s.set_checked(checked && self.version != FormatVersion::V1);
        s.set_orientable(orientable);
        s.set_closed(closed);
        s.set_infinite(infinite);
        s.set_convex(convex);
        if self.version == FormatVersion::V1 && t == ShapeEnum::Face {
            crate::brep::tool::update_face(&Face::from_shape_unchecked(s.clone()));
        }
        Ok(())
    }

    /// ReadSubs: a shape of the table, or none for `*`.
    fn read_subs(&mut self, nb: i32) -> Result<Option<Shape>> {
        self.i.skip_blanks();
        let c = self.i.byte();
        self.i.check(())?;
        if c == b'*' {
            return Ok(None);
        }
        let orientation = match c {
            0 => Orientation::Forward,
            1 => Orientation::Reversed,
            2 => Orientation::Internal,
            3 => Orientation::External,
            _ => return Err(Error::Format("orientation")),
        };
        let k = self.i.int();
        let mut s = usize::try_from(i64::from(nb) - i64::from(k))
            .ok()
            .and_then(|i| self.shapes.get(i))
            .cloned()
            .ok_or(Error::Format("Standard_OutOfRange: shape index"))?;
        s.set_orientation(orientation);
        s.set_location(self.location()?);
        self.i.check(Some(s))
    }
}

/// BinTools_ShapeSet::ReadGeometry
pub(crate) fn read_geometry(i: &mut In, version: FormatVersion, sets: &mut Geometry) -> Result<()> {
    sets.curves2d = read_table(i, "Curve2ds", read_curve2d)?;
    sets.curves = read_table(i, "Curves", read_curve)?;
    sets.polygons3d = read_table(i, "Polygon3D", read_polygon3d)?;
    sets.nodes = read_table(i, "PolygonOnTriangulations", read_polygon_on_triangulation)?;
    sets.surfaces = read_table(i, "Surfaces", read_surface)?;
    sets.triangulations = read_table(i, "Triangulations", |i| read_triangulation(i, version))?;
    Ok(())
}

/// Curve(I), Curve2d(I), Surface(I): 0 is a null handle, a number past the end is an error.
pub(crate) fn at<T: Clone>(v: &[Option<T>], i: i32) -> Result<Option<T>> {
    if i == 0 {
        return Ok(None);
    }
    usize::try_from(i.wrapping_sub(1)).ok().and_then(|i| v.get(i)).cloned().ok_or(Error::Format("Standard_OutOfRange: geometry index"))
}

/// BinTools_*Set::Read. OCCT stops at an entry it cannot build.
fn read_table<'a, T>(
    i: &mut In<'a>,
    title: &'static str,
    mut f: impl FnMut(&mut In<'a>) -> Option<T>,
) -> Result<Vec<Option<T>>> {
    let n = i.table(title)?;
    (0..n)
        .map(|_| {
            let x = f(i);
            i.check(())?;
            x.map(Some).ok_or(Error::Format(title))
        })
        .collect()
}

/// `n` things of `f`, none when the file ends too early.
fn read_n<'a, T>(i: &mut In<'a>, n: i32, mut f: impl FnMut(&mut In<'a>) -> T) -> Option<Vec<T>> {
    let mut v = Vec::new();
    for _ in 0..n {
        v.push(f(i));
        if i.failed {
            return None;
        }
    }
    Some(v)
}

/// The number of a node.
fn read_node(i: &mut In) -> usize {
    let n = i.int();
    i.failed |= n < 1;
    n.max(0) as usize
}

/// BinTools_ShapeSet::ReadPolygon3D
fn read_polygon3d(i: &mut In) -> Option<Arc<Polygon3D>> {
    let (nb, has_parameters, deflection) = (i.int(), i.boolean(), i.real());
    let nodes = read_n(i, nb, |i| i.pnt())?;
    let parameters = if has_parameters { read_n(i, nb, |i| i.real())? } else { Vec::new() };
    Some(Arc::new(Polygon3D { nodes, parameters, deflection }))
}

/// BinTools_ShapeSet::ReadPolygonOnTriangulation
fn read_polygon_on_triangulation(i: &mut In) -> Option<Arc<PolygonOnTriangulation>> {
    let nb = i.int();
    let nodes = read_n(i, nb, read_node)?;
    let deflection = i.real();
    let parameters = if i.boolean() { read_n(i, nb, |i| i.real())? } else { Vec::new() };
    Some(Arc::new(PolygonOnTriangulation { nodes, parameters, deflection }))
}

/// BinTools_ShapeSet::ReadTriangulation
fn read_triangulation(i: &mut In, version: FormatVersion) -> Option<HTriangulation> {
    let (nb_nodes, nb_triangles, has_uv) = (i.int(), i.int(), i.boolean());
    let has_normals = version >= FormatVersion::V4 && i.boolean();
    let mut t = Triangulation { deflection: i.real(), ..Default::default() };
    t.nodes = read_n(i, nb_nodes, |i| i.pnt())?;
    if has_uv {
        t.uv_nodes = read_n(i, nb_nodes, |i| i.pnt2d())?;
    }
    t.triangles = read_n(i, nb_triangles, |i| [read_node(i), read_node(i), read_node(i)])?;
    if t.triangles.iter().flatten().any(|&n| n > t.nodes.len()) {
        return None;
    }
    if has_normals {
        t.normals = read_n(i, nb_nodes, |i| std::array::from_fn(|_| f32::from_le_bytes(i.take())))?;
    }
    Some(HTriangulation::new(t))
}

/// BinTools_LocationSet::Read
fn read_locations(i: &mut In) -> Result<LocationSet> {
    let n = i.table("Locations")?;
    let mut map = LocationSet::default();
    for _ in 0..n {
        let l = match i.byte() {
            1 => {
                let v: [f64; 12] = std::array::from_fn(|_| i.real());
                i.check(())?;
                let mut t = Trsf::new();
                t.set_values(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11])
                    .map_err(|_| Error::Format("gp_Trsf::SetValues, null determinant"))?;
                Location::new(&t)
            }
            2 => {
                let mut l = Location::default();
                loop {
                    occt_parallel::tick();
                    let l1 = i.int();
                    if l1 == 0 || i.failed {
                        break;
                    }
                    l = map.location(l1)?.powered(i.int()).multiplied(&l);
                }
                l
            }
            _ => return Err(Error::Format("Unexpected location's type")),
        };
        i.check(())?;
        if !l.is_identity() {
            map.map_add(&l);
        }
    }
    Ok(map)
}

pub(crate) fn continuity(c: u8) -> Result<Continuity> {
    use Continuity as C;
    [C::C0, C::G1, C::C1, C::G2, C::C2, C::C3, C::CN].get(usize::from(c)).copied().ok_or(Error::Format("GeomAbs_Shape"))
}
