//! The geometry-defining NUMBERS of the IR, each named by a [`Slot`] — the ONE source
//! of truth for which IR numbers a parametric record binds ([`ir_numbers`]).
//!
//! ## What is a slot
//!
//! Every number the IR stores that defines geometry or places it:
//!
//! - **shapes** ([`crate::ir::ShapeKind`]): every `Quantity` of every kind, in the
//!   field order [`ShapeField`] documents per kind — primitives, `bore_hole`, fillets
//!   and chamfers, `move` / `rotate` / `mirror`, `extrude` / `loft` heights, `shell`,
//!   gears, pattern counts + spacing / radius, the insertion features' clearances,
//!   lead-ins and depths;
//! - **profiles** ([`crate::ir::Profile`]): every dimension, every polygon point
//!   (`x` then `y`), the offset distance, every fillet radius, every outline vertex and
//!   arc-through point;
//! - **paths** ([`crate::ir::Path`]): arc / helix dimensions, every spine point
//!   (`x`, `y`, `z`) and every `up` direction, a segment path's start, heading and segments;
//! - **interfaces** ([`crate::ir::Interface`]): the signature numbers (a `Bore` /
//!   `Shaft` diameter, a `GearMesh`'s module / pressure angle / teeth, a user struct's
//!   numeric fields) and a LOCATED interface's mate frame (origin, then the rotation
//!   row by row);
//! - **connectors** ([`crate::ir::Connector`]): a bayonet's lock angle, a gear mesh's
//!   explicit center distance, a panel mount's panel thickness;
//! - **standard parts** ([`crate::ir::StandardPart`]): every tabulated dimension.
//!
//! ## Not bound
//!
//! Obligations, `require` / `ensure` records, materials and process settings
//! (`Design::manufacturing`), FEM load cases, rides, mechanism joints (`pivot` /
//! `slide` / `rail` / `rest` ranges and fits), retained-joint specs
//! (`Design::joints`), printed-thread and screw records (`Design::threads` /
//! `Design::screws` — the thread GEOMETRY is ordinary shapes and is bound), a standard
//! part's envelope and mounting interfaces (derived from its dimensions), process
//! targets and imported assets.

use std::fmt;

use crate::ir::{
    ChannelClearance, ConnectorKind, Design, FilletRadii, Interface, Path, PathId, PointPathUp,
    Profile, ProfileId, SegmentShape, Shape, ShapeId, ShapeKind, Signature, StandardPart,
};
use crate::units::{Dimension, Quantity};

/// A coordinate of a point or direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Coord {
    X,
    Y,
    Z,
}

impl Coord {
    const XYZ: [Coord; 3] = [Coord::X, Coord::Y, Coord::Z];

    fn name(self) -> &'static str {
        match self {
            Coord::X => "x",
            Coord::Y => "y",
            Coord::Z => "z",
        }
    }
}

/// A number of a shape kind. The fields each kind yields, in order:
///
/// | kind | fields |
/// |---|---|
/// | `Cylinder` | `Diameter`, `Height` |
/// | `Cone` | `BaseDiameter`, `TopDiameter`, `Height` |
/// | `Box`, `Translate` | `Dx`, `Dy`, `Dz` |
/// | `Revolve` | `Width`, `Height`, `Angle` |
/// | `Sphere` | `Diameter` |
/// | `RevolveProfile` | `Angle`, `AxisOffset` |
/// | `BoreHole` | `Bore` |
/// | `Fillet`, `FilletIn`, `FilletEdges` | `Radius` |
/// | `Chamfer`, `ChamferIn`, `ChamferEdges` | `Distance` |
/// | `Rotate` | `Ax`, `Ay`, `Az`, `Angle` |
/// | `Mirror` | `Nx`, `Ny`, `Nz` |
/// | `Extrude`, `Loft` | `Height` |
/// | `Shell` | `Thickness` |
/// | `Gear` | `Module`, `Teeth`, `PressureAngle`, `Width`, `HelixAngle` |
/// | `LinearPattern` | `Count`, `Spacing` |
/// | `CircularPattern` | `Count`, `Radius` |
/// | `InsertionBevel` | `Clearance`, `LeadIn` |
/// | `InsertionChannel` | `Depth`, then `Clearance` for a length clearance |
/// | `SweptVolume` | `Travel`, then `Clearance` where one is given |
///
/// Every other kind (`Axis`, the booleans, `Sweep`, `PocketToFit`, imports, …) has none.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ShapeField {
    Diameter,
    BaseDiameter,
    TopDiameter,
    Height,
    Dx,
    Dy,
    Dz,
    Width,
    Angle,
    AxisOffset,
    TrimBound(usize),
    PatchPole {
        row: usize,
        col: usize,
        coord: Coord,
    },
    SectionOrigin {
        index: usize,
        coord: Coord,
    },
    SectionRotation {
        index: usize,
        coord: Coord,
    },
    Bore,
    Radius,
    Distance,
    Ax,
    Ay,
    Az,
    Nx,
    Ny,
    Nz,
    Thickness,
    Module,
    Teeth,
    PressureAngle,
    HelixAngle,
    Count,
    Spacing,
    Clearance,
    LeadIn,
    Depth,
    /// The way a `swept_volume` moves its solid.
    Travel,
}

/// A number of a profile, in the order each variant yields them: `Rect` `W`, `H`;
/// `Circle` `D`; `Regular` `N`, `AcrossFlats`; `RoundedRect` `W`, `H`, `R`; `Polygon`
/// every `Point` (`x`, `y`); `Offset` `Distance`; `Fillet` its `Radius` (`corner: None`
/// for one radius, `Some(i)` per corner); `Outline` per vertex its `Vertex` (`x`, `y`)
/// then its `ArcThrough` point when the edge is an arc.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ProfileField {
    W,
    H,
    D,
    N,
    AcrossFlats,
    R,
    Point { index: usize, coord: Coord },
    Distance,
    Radius { corner: Option<usize> },
    Vertex { index: usize, coord: Coord },
    ArcThrough { index: usize, coord: Coord },
}

/// A number of a path, in the order each variant yields them: `Arc` `Radius`, `Angle`;
/// `Helix` `Radius`, `Pitch`, `Turns`; `Points` every `Point` (`x`, `y`, `z`), then the
/// `up` direction(s) (`index: None` for one fixed direction); `Segments` its `Start` (`x`,
/// `y`, `z`), `Heading`, then per segment its `SegmentSize` and, for a curve, its
/// `SegmentAngle` and `SegmentTransition`; `Sub` `From`, `To`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum PathField {
    Radius,
    Angle,
    Pitch,
    Turns,
    Point {
        index: usize,
        coord: Coord,
    },
    Up {
        index: Option<usize>,
        coord: Coord,
    },
    /// A `sub_path`'s start / end arc length.
    From,
    To,
    /// A `segment_path`'s start point and heading.
    Start(Coord),
    Heading,
    /// Its segment `index`: a line's length or a curve's radius, a curve's signed angle and
    /// the length of its transitions.
    SegmentSize {
        index: usize,
    },
    SegmentAngle {
        index: usize,
    },
    SegmentTransition {
        index: usize,
    },
}

/// A number of an interface: its signature's (`Bore` / `Shaft` `Diameter`; `GearMesh`
/// `Module`, `PressureAngle`, `Teeth`; a user struct's numeric `Field`s by name), then a
/// located interface's mate frame — `FrameOrigin` `x y z`, then `FrameRotation` row by
/// row.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum InterfaceField {
    Diameter,
    Module,
    PressureAngle,
    Teeth,
    Field(String),
    FrameOrigin(Coord),
    FrameRotation { row: u8, col: u8 },
}

/// A number of a connector: a bayonet's `LockAngle`, a gear mesh's explicit
/// `CenterDistance`, a panel mount's `PanelThickness`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ConnectorField {
    LockAngle,
    CenterDistance,
    PanelThickness,
}

/// One geometry-defining number of the IR (see the module docs).
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Slot {
    Shape {
        shape: ShapeId,
        field: ShapeField,
    },
    Profile {
        profile: ProfileId,
        field: ProfileField,
    },
    Path {
        path: PathId,
        field: PathField,
    },
    Interface {
        interface: usize,
        field: InterfaceField,
    },
    Connector {
        connector: usize,
        field: ConnectorField,
    },
    /// A tabulated dimension of `Design::standard_parts[part]`, by its table key.
    StandardPart {
        part: usize,
        dimension: String,
    },
}

/// One IR object that holds slots.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum IrObject {
    Shape(ShapeId),
    Profile(ProfileId),
    Path(PathId),
    Interface(usize),
    Connector(usize),
    StandardPart(usize),
}

impl Slot {
    /// The object holding this number.
    pub fn object(&self) -> IrObject {
        match self {
            Slot::Shape { shape, .. } => IrObject::Shape(*shape),
            Slot::Profile { profile, .. } => IrObject::Profile(*profile),
            Slot::Path { path, .. } => IrObject::Path(*path),
            Slot::Interface { interface, .. } => IrObject::Interface(*interface),
            Slot::Connector { connector, .. } => IrObject::Connector(*connector),
            Slot::StandardPart { part, .. } => IrObject::StandardPart(*part),
        }
    }

    /// Whether this number is a COUNT (a pattern's copies, a gear's or a gear mesh's
    /// teeth, a regular polygon's sides): a parametric integer, not a structure.
    pub fn is_count(&self) -> bool {
        matches!(
            self,
            Slot::Shape {
                field: ShapeField::Count | ShapeField::Teeth,
                ..
            } | Slot::Profile {
                field: ProfileField::N,
                ..
            } | Slot::Interface {
                field: InterfaceField::Teeth,
                ..
            }
        )
    }

    /// The slot with the KIND of its object named (`box #3 dx`), for diagnostics.
    pub fn describe(&self, design: &Design) -> String {
        format!("{} {self}", self.object().kind_name(design))
    }

    /// The field within its object (`dx`, `frame origin x`, `point 2 y`), for diagnostics.
    pub fn field_label(&self) -> String {
        let s = self.to_string();
        match s.split_once(' ') {
            Some((_, field)) => field.to_string(),
            None => s,
        }
    }
}

impl IrObject {
    /// The object with its KIND named (`box #3`, `interface #2`, `glue connector #0`), for
    /// diagnostics.
    pub fn describe(&self, design: &Design) -> String {
        let id = match *self {
            IrObject::Shape(id) => id.0,
            IrObject::Profile(id) => id.0,
            IrObject::Path(id) => id.0,
            IrObject::Interface(i) | IrObject::Connector(i) | IrObject::StandardPart(i) => i,
        };
        format!("{} #{id}", self.kind_name(design))
    }

    /// The object's kind (`box`, `polygon profile`, `interface`, …).
    fn kind_name(&self, design: &Design) -> String {
        let kind = |s: String| s.split([' ', '{', '(']).next().unwrap_or("").to_lowercase();
        let what = match *self {
            IrObject::Shape(id) => design
                .shapes
                .get(id.0)
                .map(|s| kind(format!("{:?}", s.kind))),
            IrObject::Profile(id) => design
                .profiles
                .get(id.0)
                .map(|p| format!("{} profile", kind(format!("{p:?}")))),
            IrObject::Path(id) => design
                .paths
                .get(id.0)
                .map(|p| format!("{} path", kind(format!("{p:?}")))),
            IrObject::Interface(_) => Some("interface".to_string()),
            IrObject::Connector(i) => design
                .connectors
                .get(i)
                .map(|c| format!("{} connector", c.kind.name())),
            IrObject::StandardPart(i) => design
                .standard_parts
                .get(i)
                .map(|p| format!("standard part `{}`", p.designation)),
        };
        what.unwrap_or_else(|| "missing object".to_string())
    }
}

impl fmt::Display for Slot {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let snake = |s: String| {
            let mut out = String::new();
            for (i, c) in s.chars().enumerate() {
                if c.is_uppercase() {
                    if i > 0 {
                        out.push('_');
                    }
                    out.extend(c.to_lowercase());
                } else {
                    out.push(c);
                }
            }
            out
        };
        match self {
            Slot::Shape { shape, field } => {
                write!(f, "#{} {}", shape.0, snake(format!("{field:?}")))
            }
            Slot::Profile { profile, field } => {
                write!(f, "#{} ", profile.0)?;
                match field {
                    ProfileField::Point { index, coord } => {
                        write!(f, "point {index} {}", coord.name())
                    }
                    ProfileField::Vertex { index, coord } => {
                        write!(f, "vertex {index} {}", coord.name())
                    }
                    ProfileField::ArcThrough { index, coord } => {
                        write!(f, "arc {index} through {}", coord.name())
                    }
                    ProfileField::Radius { corner: None } => f.write_str("radius"),
                    ProfileField::Radius { corner: Some(c) } => write!(f, "radius of corner {c}"),
                    other => f.write_str(&snake(format!("{other:?}"))),
                }
            }
            Slot::Path { path, field } => {
                write!(f, "#{} ", path.0)?;
                match field {
                    PathField::Point { index, coord } => {
                        write!(f, "point {index} {}", coord.name())
                    }
                    PathField::Up { index: None, coord } => write!(f, "up {}", coord.name()),
                    PathField::Up {
                        index: Some(i),
                        coord,
                    } => write!(f, "up {i} {}", coord.name()),
                    PathField::Start(coord) => write!(f, "start {}", coord.name()),
                    PathField::SegmentSize { index } => write!(f, "segment {index} size"),
                    PathField::SegmentAngle { index } => write!(f, "segment {index} angle"),
                    PathField::SegmentTransition { index } => {
                        write!(f, "segment {index} transition")
                    }
                    other => f.write_str(&snake(format!("{other:?}"))),
                }
            }
            Slot::Interface { interface, field } => {
                write!(f, "#{interface} ")?;
                match field {
                    InterfaceField::Field(n) => write!(f, "field `{n}`"),
                    InterfaceField::FrameOrigin(c) => write!(f, "frame origin {}", c.name()),
                    InterfaceField::FrameRotation { row, col } => {
                        write!(f, "frame rotation [{row}][{col}]")
                    }
                    other => f.write_str(&snake(format!("{other:?}"))),
                }
            }
            Slot::Connector { connector, field } => {
                write!(f, "#{connector} {}", snake(format!("{field:?}")))
            }
            Slot::StandardPart { part, dimension } => write!(f, "#{part} `{dimension}`"),
        }
    }
}

// ---------------------------------------------------------------------------
// The visitor (the one source of truth)
// ---------------------------------------------------------------------------

/// Visit `v` as a number of dimension `dim` (an `f64` the IR stores bare).
fn shim(v: &mut f64, dim: Dimension, f: impl FnOnce(&mut Quantity)) {
    let mut q = Quantity::new(*v, dim);
    f(&mut q);
    *v = q.value;
}

/// Every number of a shape kind, in [`ShapeField`]'s order.
fn visit_shape(kind: &mut ShapeKind, f: &mut dyn FnMut(ShapeField, &mut Quantity)) {
    use ShapeField as F;
    match kind {
        ShapeKind::Cylinder { diameter, height } => {
            f(F::Diameter, diameter);
            f(F::Height, height);
        }
        ShapeKind::Cone {
            base_diameter,
            top_diameter,
            height,
        } => {
            f(F::BaseDiameter, base_diameter);
            f(F::TopDiameter, top_diameter);
            f(F::Height, height);
        }
        ShapeKind::Box { dx, dy, dz } | ShapeKind::Translate { dx, dy, dz } => {
            f(F::Dx, dx);
            f(F::Dy, dy);
            f(F::Dz, dz);
        }
        ShapeKind::Revolve {
            width,
            height,
            angle,
        } => {
            f(F::Width, width);
            f(F::Height, height);
            f(F::Angle, angle);
        }
        ShapeKind::Sphere { diameter } => f(F::Diameter, diameter),
        ShapeKind::RevolveProfile {
            angle, axis_offset, ..
        } => {
            f(F::Angle, angle);
            f(F::AxisOffset, axis_offset);
        }
        ShapeKind::BoreHole { bore } => f(F::Bore, bore),
        ShapeKind::Fillet { radius }
        | ShapeKind::FilletIn { radius }
        | ShapeKind::FilletEdges { radius, .. } => f(F::Radius, radius),
        ShapeKind::Chamfer { distance }
        | ShapeKind::ChamferIn { distance }
        | ShapeKind::ChamferEdges { distance, .. } => f(F::Distance, distance),
        ShapeKind::Rotate { ax, ay, az, angle } => {
            f(F::Ax, ax);
            f(F::Ay, ay);
            f(F::Az, az);
            f(F::Angle, angle);
        }
        ShapeKind::Mirror { nx, ny, nz } => {
            f(F::Nx, nx);
            f(F::Ny, ny);
            f(F::Nz, nz);
        }
        ShapeKind::Extrude { height, .. } | ShapeKind::Loft { height, .. } => f(F::Height, height),
        ShapeKind::Stitch => {}
        ShapeKind::Thicken { distance } => f(F::Distance, distance),
        ShapeKind::TrimSurface { bounds } => {
            for (i, q) in bounds.iter_mut().enumerate() {
                f(F::TrimBound(i), q);
            }
        }
        ShapeKind::SurfacePatch { net } => {
            for (row, points) in net.iter_mut().enumerate() {
                for (col, point) in points.iter_mut().enumerate() {
                    for (coord, q) in Coord::XYZ.into_iter().zip(point) {
                        f(F::PatchPole { row, col, coord }, q);
                    }
                }
            }
        }
        ShapeKind::PlacedLoft { sections } => {
            for (index, section) in sections.iter_mut().enumerate() {
                for (coord, q) in Coord::XYZ.into_iter().zip(&mut section.origin) {
                    f(F::SectionOrigin { index, coord }, q);
                }
                for (coord, q) in Coord::XYZ.into_iter().zip(&mut section.rotation) {
                    f(F::SectionRotation { index, coord }, q);
                }
            }
        }
        ShapeKind::Shell { thickness, .. } => f(F::Thickness, thickness),
        ShapeKind::Gear {
            module,
            teeth,
            pressure_angle,
            width,
            helix_angle,
        } => {
            f(F::Module, module);
            f(F::Teeth, teeth);
            f(F::PressureAngle, pressure_angle);
            f(F::Width, width);
            f(F::HelixAngle, helix_angle);
        }
        ShapeKind::LinearPattern { count, spacing } => {
            f(F::Count, count);
            f(F::Spacing, spacing);
        }
        ShapeKind::CircularPattern { count, radius } => {
            f(F::Count, count);
            f(F::Radius, radius);
        }
        ShapeKind::InsertionBevel {
            clearance, lead_in, ..
        } => {
            f(F::Clearance, clearance);
            f(F::LeadIn, lead_in);
        }
        ShapeKind::SweptVolume {
            travel, clearance, ..
        } => {
            f(F::Travel, travel);
            if let Some(clearance) = clearance {
                f(F::Clearance, clearance);
            }
        }
        ShapeKind::InsertionChannel {
            depth, clearance, ..
        } => {
            f(F::Depth, depth);
            if let ChannelClearance::Length(c) = clearance {
                f(F::Clearance, c);
            }
        }
        ShapeKind::Axis
        | ShapeKind::Sweep { .. }
        | ShapeKind::SweepSections { .. }
        | ShapeKind::Union
        | ShapeKind::Cut
        | ShapeKind::CutOpt
        | ShapeKind::Intersect
        | ShapeKind::Fuse
        | ShapeKind::ImportedSolid { .. }
        | ShapeKind::ImportedAssembly { .. }
        | ShapeKind::PocketToFit { .. }
        | ShapeKind::Opaque => {}
    }
}

/// Every number of a profile, in [`ProfileField`]'s order.
fn visit_profile(p: &mut Profile, f: &mut dyn FnMut(ProfileField, &mut Quantity)) {
    use ProfileField as F;
    match p {
        Profile::Rect { w, h } | Profile::Ellipse { w, h } => {
            f(F::W, w);
            f(F::H, h);
        }
        Profile::Circle { d } => f(F::D, d),
        Profile::Regular { n, across_flats } => {
            f(F::N, n);
            f(F::AcrossFlats, across_flats);
        }
        Profile::RoundedRect { w, h, r } => {
            f(F::W, w);
            f(F::H, h);
            f(F::R, r);
        }
        Profile::Polygon { points } | Profile::Spline { points } => {
            for (index, (x, y)) in points.iter_mut().enumerate() {
                f(
                    F::Point {
                        index,
                        coord: Coord::X,
                    },
                    x,
                );
                f(
                    F::Point {
                        index,
                        coord: Coord::Y,
                    },
                    y,
                );
            }
        }
        Profile::Offset { distance, .. } => f(F::Distance, distance),
        Profile::Fillet { radii, .. } => match radii {
            FilletRadii::Uniform(r) => f(F::Radius { corner: None }, r),
            FilletRadii::PerCorner(rs) => {
                for (i, r) in rs.iter_mut().enumerate() {
                    f(F::Radius { corner: Some(i) }, r);
                }
            }
        },
        // A letter's points are plain numbers: no parameter moves them on their own.
        Profile::Text(_) => {}
        Profile::Outline { vertices } => {
            for (index, v) in vertices.iter_mut().enumerate() {
                let (x, y) = &mut v.at;
                f(
                    F::Vertex {
                        index,
                        coord: Coord::X,
                    },
                    x,
                );
                f(
                    F::Vertex {
                        index,
                        coord: Coord::Y,
                    },
                    y,
                );
                if let Some((x, y)) = &mut v.arc_through {
                    f(
                        F::ArcThrough {
                            index,
                            coord: Coord::X,
                        },
                        x,
                    );
                    f(
                        F::ArcThrough {
                            index,
                            coord: Coord::Y,
                        },
                        y,
                    );
                }
            }
        }
    }
}

/// Every number of a path, in [`PathField`]'s order.
fn visit_path(p: &mut Path, f: &mut dyn FnMut(PathField, &mut Quantity)) {
    use PathField as F;
    fn xyz(
        t: &mut (Quantity, Quantity, Quantity),
        f: &mut dyn FnMut(PathField, &mut Quantity),
        make: impl Fn(Coord) -> PathField,
    ) {
        let (x, y, z) = t;
        f(make(Coord::X), x);
        f(make(Coord::Y), y);
        f(make(Coord::Z), z);
    }
    match p {
        Path::Arc { radius, angle } => {
            f(F::Radius, radius);
            f(F::Angle, angle);
        }
        Path::Helix {
            radius,
            pitch,
            turns,
        } => {
            f(F::Radius, radius);
            f(F::Pitch, pitch);
            f(F::Turns, turns);
        }
        Path::Points { points, up, .. } => {
            for (index, pt) in points.iter_mut().enumerate() {
                xyz(pt, f, |coord| F::Point { index, coord });
            }
            match up {
                PointPathUp::Fixed(d) => xyz(d, f, |coord| F::Up { index: None, coord }),
                PointPathUp::PerPoint(ds) => {
                    for (i, d) in ds.iter_mut().enumerate() {
                        xyz(d, f, |coord| F::Up {
                            index: Some(i),
                            coord,
                        });
                    }
                }
            }
        }
        Path::Sub { from, to, .. } => {
            f(F::From, from);
            f(F::To, to);
        }
        Path::Segments {
            start,
            heading,
            segments,
        } => {
            xyz(start, f, F::Start);
            f(F::Heading, heading);
            for (index, segment) in segments.iter_mut().enumerate() {
                f(F::SegmentSize { index }, &mut segment.size);
                match &mut segment.shape {
                    SegmentShape::Line => {}
                    SegmentShape::Turn { angle, transition }
                    | SegmentShape::Bend { angle, transition } => {
                        f(F::SegmentAngle { index }, angle);
                        f(F::SegmentTransition { index }, transition);
                    }
                }
            }
        }
    }
}

/// Every number of an interface, in [`InterfaceField`]'s order.
fn visit_interface(i: &mut Interface, f: &mut dyn FnMut(InterfaceField, &mut Quantity)) {
    use InterfaceField as F;
    match &mut i.signature {
        Signature::Bore { d, .. } | Signature::Shaft { d, .. } => f(F::Diameter, d),
        Signature::GearMesh { module, pa, teeth } => {
            f(F::Module, module);
            f(F::PressureAngle, pa);
            f(F::Teeth, teeth);
        }
        Signature::Generic { fields, .. } => {
            for (name, q) in fields.iter_mut() {
                f(F::Field(name.clone()), q);
            }
        }
    }
    if let Some(frame) = &mut i.frame {
        for (c, v) in Coord::XYZ.into_iter().zip(frame.origin.iter_mut()) {
            shim(v, Dimension::Length, |q| f(F::FrameOrigin(c), q));
        }
        for (row, r) in frame.rot.iter_mut().enumerate() {
            for (col, v) in r.iter_mut().enumerate() {
                shim(v, Dimension::Dimensionless, |q| {
                    f(
                        F::FrameRotation {
                            row: row as u8,
                            col: col as u8,
                        },
                        q,
                    )
                });
            }
        }
    }
}

/// Every number of a connector, in [`ConnectorField`]'s order.
fn visit_connector(c: &mut crate::ir::Connector, f: &mut dyn FnMut(ConnectorField, &mut Quantity)) {
    if let ConnectorKind::Bayonet { lock_angle } = &mut c.kind {
        shim(lock_angle, Dimension::Angle, |q| {
            f(ConnectorField::LockAngle, q)
        });
    }
    if let Some(cd) = &mut c.cd_override {
        shim(cd, Dimension::Length, |q| {
            f(ConnectorField::CenterDistance, q)
        });
    }
    if let Some(nut) = &mut c.panel_nut {
        shim(&mut nut.panel_t, Dimension::Length, |q| {
            f(ConnectorField::PanelThickness, q)
        });
    }
}

/// Every tabulated dimension of a standard part, by key.
fn visit_standard(p: &mut StandardPart, f: &mut dyn FnMut(&str, &mut Quantity)) {
    for (k, q) in p.dimensions.iter_mut() {
        f(k, q);
    }
}

/// The IR arenas' lengths: everything at or after a mark is "new since" it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IrMark {
    pub shapes: usize,
    pub profiles: usize,
    pub paths: usize,
    pub interfaces: usize,
    pub connectors: usize,
    pub standard_parts: usize,
}

impl IrMark {
    /// The current end of every arena.
    pub fn of(design: &Design) -> Self {
        IrMark {
            shapes: design.shapes.len(),
            profiles: design.profiles.len(),
            paths: design.paths.len(),
            interfaces: design.interfaces.len(),
            connectors: design.connectors.len(),
            standard_parts: design.standard_parts.len(),
        }
    }
}

/// Every number of one object, with its slot, in visit order (empty for an absent
/// object).
pub fn object_numbers(design: &Design, obj: IrObject) -> Vec<(Slot, Quantity)> {
    let mut out = Vec::new();
    match obj {
        IrObject::Shape(id) => {
            if let Some(s) = design.shapes.get(id.0) {
                let mut k = s.kind.clone();
                visit_shape(&mut k, &mut |field, q| {
                    out.push((Slot::Shape { shape: id, field }, *q))
                });
            }
        }
        IrObject::Profile(id) => {
            if let Some(p) = design.profiles.get(id.0) {
                let mut p = p.clone();
                visit_profile(&mut p, &mut |field, q| {
                    out.push((Slot::Profile { profile: id, field }, *q))
                });
            }
        }
        IrObject::Path(id) => {
            if let Some(p) = design.paths.get(id.0) {
                let mut p = p.clone();
                visit_path(&mut p, &mut |field, q| {
                    out.push((Slot::Path { path: id, field }, *q))
                });
            }
        }
        IrObject::Interface(i) => {
            if let Some(iface) = design.interfaces.get(i) {
                let mut iface = iface.clone();
                visit_interface(&mut iface, &mut |field, q| {
                    out.push((
                        Slot::Interface {
                            interface: i,
                            field,
                        },
                        *q,
                    ))
                });
            }
        }
        IrObject::Connector(i) => {
            if let Some(c) = design.connectors.get(i) {
                let mut c = c.clone();
                visit_connector(&mut c, &mut |field, q| {
                    out.push((
                        Slot::Connector {
                            connector: i,
                            field,
                        },
                        *q,
                    ))
                });
            }
        }
        IrObject::StandardPart(i) => {
            if let Some(p) = design.standard_parts.get(i) {
                let mut p = p.clone();
                visit_standard(&mut p, &mut |k, q| {
                    out.push((
                        Slot::StandardPart {
                            part: i,
                            dimension: k.to_string(),
                        },
                        *q,
                    ))
                });
            }
        }
    }
    out
}

/// Every object created at or after `mark`, in arena order (shapes, profiles, paths,
/// interfaces, connectors, standard parts).
pub fn objects_since(design: &Design, mark: &IrMark) -> Vec<IrObject> {
    let end = IrMark::of(design);
    let mut out = Vec::new();
    out.extend((mark.shapes..end.shapes).map(|i| IrObject::Shape(ShapeId(i))));
    out.extend((mark.profiles..end.profiles).map(|i| IrObject::Profile(ProfileId(i))));
    out.extend((mark.paths..end.paths).map(|i| IrObject::Path(PathId(i))));
    out.extend((mark.interfaces..end.interfaces).map(IrObject::Interface));
    out.extend((mark.connectors..end.connectors).map(IrObject::Connector));
    out.extend((mark.standard_parts..end.standard_parts).map(IrObject::StandardPart));
    out
}

/// EVERY geometry-defining number of `design` with its slot — the one source of truth
/// for the slot set (shapes, profiles, paths, interfaces, connectors, standard parts,
/// each in arena order and its documented field order).
pub fn ir_numbers(design: &Design) -> Vec<(Slot, Quantity)> {
    objects_since(design, &IrMark::default())
        .into_iter()
        .flat_map(|o| object_numbers(design, o))
        .collect()
}

/// The number a slot names, if the design has it.
pub fn slot_value(design: &Design, slot: &Slot) -> Option<Quantity> {
    object_numbers(design, slot.object())
        .into_iter()
        .find(|(s, _)| s == slot)
        .map(|(_, q)| q)
}

/// The IR with every slot's number zeroed: two designs with equal skeletons have the
/// SAME structure (the same objects, kinds, inputs, references, counts of points) and
/// differ at most in their bound numbers.
#[derive(Clone, Debug, PartialEq)]
pub struct Skeleton {
    pub shapes: Vec<Shape>,
    pub profiles: Vec<Profile>,
    pub paths: Vec<Path>,
    pub interfaces: Vec<Interface>,
    pub connectors: Vec<crate::ir::Connector>,
    pub standard_parts: Vec<StandardPart>,
    pub parts: Vec<crate::ir::Part>,
}

impl Skeleton {
    /// The same with every text emptied. No slot names a number of a letter, so one that moved
    /// would read as another structure: what a text was made from is recorded apart
    /// ([`super::ParamRecord::texts`]).
    pub fn without_letters(mut self) -> Skeleton {
        for p in &mut self.profiles {
            if let Profile::Text(text) = p {
                text.content.clear();
                text.shapes.clear();
                text.letters.clear();
            }
        }
        self
    }
}

/// The [`Skeleton`] of `design`.
pub fn skeleton(design: &Design) -> Skeleton {
    let zero = |q: &mut Quantity| *q = Quantity::new(0.0, q.dim);
    let mut s = Skeleton {
        shapes: design.shapes.to_vec(),
        profiles: design.profiles.clone(),
        paths: design.paths.clone(),
        interfaces: design.interfaces.clone(),
        connectors: design.connectors.clone(),
        standard_parts: design.standard_parts.clone(),
        parts: design.parts.clone(),
    };
    for sh in &mut s.shapes {
        visit_shape(&mut sh.kind, &mut |_, q| zero(q));
    }
    for p in &mut s.profiles {
        visit_profile(p, &mut |_, q| zero(q));
    }
    for p in &mut s.paths {
        visit_path(p, &mut |_, q| zero(q));
    }
    for i in &mut s.interfaces {
        visit_interface(i, &mut |_, q| zero(q));
    }
    for c in &mut s.connectors {
        visit_connector(c, &mut |_, q| zero(q));
    }
    for p in &mut s.standard_parts {
        visit_standard(p, &mut |_, q| zero(q));
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::span::Span;

    #[test]
    fn the_visitor_names_every_number_in_its_documented_order() {
        let mut d = Design::default();
        let axis = d.add_shape(ShapeKind::Axis, Span::new(0, 0), Vec::new());
        let b = d.add_shape(
            ShapeKind::Box {
                dx: Quantity::mm(1.0),
                dy: Quantity::mm(2.0),
                dz: Quantity::mm(3.0),
            },
            Span::new(0, 0),
            Vec::new(),
        );
        let p = d.add_profile(Profile::Polygon {
            points: vec![
                (Quantity::mm(0.0), Quantity::mm(0.0)),
                (Quantity::mm(4.0), Quantity::mm(0.0)),
                (Quantity::mm(0.0), Quantity::mm(5.0)),
            ],
        });
        let nums = ir_numbers(&d);
        let names: Vec<String> = nums.iter().map(|(s, _)| s.to_string()).collect();
        assert_eq!(
            names,
            [
                "#1 dx",
                "#1 dy",
                "#1 dz",
                "#0 point 0 x",
                "#0 point 0 y",
                "#0 point 1 x",
                "#0 point 1 y",
                "#0 point 2 x",
                "#0 point 2 y",
            ]
        );
        let slot = Slot::Profile {
            profile: p,
            field: ProfileField::Point {
                index: 2,
                coord: Coord::Y,
            },
        };
        assert_eq!(slot_value(&d, &slot), Some(Quantity::mm(5.0)));
        assert_eq!(slot.describe(&d), "polygon profile #0 point 2 y");
        assert!(object_numbers(&d, IrObject::Shape(axis)).is_empty());
        // The skeleton forgets the numbers only.
        let mut e = d.clone();
        if let ShapeKind::Box { dx, .. } = &mut e.shapes[b.0].kind {
            *dx = Quantity::mm(9.0);
        }
        assert_eq!(skeleton(&d), skeleton(&e));
        e.add_shape(ShapeKind::Union, Span::new(0, 0), vec![b]);
        assert_ne!(skeleton(&d), skeleton(&e));
    }
}
