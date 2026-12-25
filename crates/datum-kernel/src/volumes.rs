//! Volumes, areas and centres of mass, and what else is measured of one body.

use std::pin::Pin;

use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::SurfaceType;
use occt_gp::{Ax1, XYZ};
use occt_math::{Jacobi, Matrix};
use occt_topo::brep::tool::{degenerated, tolerance_edge, tolerance_vertex};
use occt_topo::top_exp::map_shapes;
use occt_topo::{Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Vertex};

use crate::booleans::compound_of;
use crate::bounds::tight_box;
use crate::context::OcctCtx;
use crate::error::{called, fail, Answer, Result};
use crate::integral::{
    area_integral, area_properties, volume_integral, volume_properties, Integral,
};
use crate::skins::runs_through_itself;
use crate::types::{CentroidResult, MateResult};

/// The volume (mm³) that the faces of `s` bound, negative where they face inwards.
pub(crate) fn signed_volume(s: &Shape) -> Answer<f64> {
    Ok(volume_integral(s)?.value)
}

/// The volume (mm³) as datum counts it, never below 0, and how far it may be off.
pub(crate) fn measured_volume_of(s: &Shape) -> Answer<Integral> {
    counted(volume_integral(s)?)
}

/// The volume (mm³) of the tubes and balls around the edges and corners of `s` in which its faces need not meet.
pub(crate) fn in_tolerances(s: &Shape) -> Answer<f64> {
    use std::f64::consts::PI;
    let (mut edges, mut corners) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    map_shapes(s, ShapeEnum::Edge, &mut edges);
    map_shapes(s, ShapeEnum::Vertex, &mut corners);
    let mut hidden = 0.0;
    for k in 1..=edges.extent() {
        let edge = Edge::from_shape_unchecked(edges.find_key(k).clone());
        if !degenerated(&edge) {
            let length = occt_gprop::linear_properties(&edge, false)?.mass();
            hidden += PI * tolerance_edge(&edge).powi(2) * length;
        }
    }
    for k in 1..=corners.extent() {
        let corner = Vertex::from_shape_unchecked(corners.find_key(k).clone());
        hidden += 4.0 / 3.0 * PI * tolerance_vertex(&corner).powi(3);
    }
    Ok(hidden)
}

pub(crate) fn volume_of(s: &Shape) -> Answer<f64> {
    Ok(measured_volume_of(s)?.value)
}

/// The centre of the volume that the faces of `s` bound.
pub(crate) fn centre_of(s: &Shape) -> Answer<XYZ> {
    Ok(volume_properties(s)?.centre)
}

/// The area (mm²) of the faces of `s`, negative for a face whose wires run the wrong way round.
pub(crate) fn signed_area(s: &Shape) -> Answer<f64> {
    Ok(area_integral(s)?.value)
}

/// The area (mm²) as datum counts it, never below 0, and how far it may be off.
fn measured_area_of(s: &Shape) -> Answer<Integral> {
    counted(area_integral(s)?)
}

pub(crate) fn area_of(s: &Shape) -> Answer<f64> {
    Ok(measured_area_of(s)?.value)
}

fn counted(measured: Integral) -> Answer<Integral> {
    if !measured.value.is_finite() {
        fail!("measured a non-finite value");
    }
    Ok(Integral {
        value: measured.value.max(0.0),
        ..measured
    })
}

/// How the boundaries of some faces meet on their edges.
#[derive(Default)]
struct EdgeBalance {
    /// Whether there is an edge at all.
    any: bool,
    /// Edges that one face has alone, and those of several that do not cancel out.
    free: usize,
    unbalanced: usize,
}

impl EdgeBalance {
    /// Of `faces`, each as it is oriented. Edges without length, and those inside or outside of a face,
    /// are no boundary.
    fn of(faces: impl Iterator<Item = Shape>) -> EdgeBalance {
        let mut edges = IndexedMapOfShape::new();
        // By edge: how often it runs forward more than backward, and how many faces use it.
        let mut uses: Vec<(i32, u32)> = Vec::new();
        for edge in faces.flat_map(|face| Explorer::find(&face, ShapeEnum::Edge)) {
            let way = match edge.orientation() {
                Orientation::Forward => 1,
                Orientation::Reversed => -1,
                _ => continue,
            };
            if degenerated(&Edge::from_shape_unchecked(edge.clone())) {
                continue;
            }
            let at = edges.add(&edge) - 1;
            uses.resize(uses.len().max(at + 1), (0, 0));
            uses[at].0 += way;
            uses[at].1 += 1;
        }
        let mut balance = EdgeBalance {
            any: !uses.is_empty(),
            ..EdgeBalance::default()
        };
        for &(_, faces) in uses.iter().filter(|(sum, _)| *sum != 0) {
            match faces {
                1 => balance.free += 1,
                _ => balance.unbalanced += 1,
            }
        }
        balance
    }

    /// Whether the faces are a closed surface that faces one way. Only then their volume does not depend on
    /// the point it is taken about. (The mark `Closed` of a shell does not tell: a mesh never has it.)
    fn bounds_volume(&self) -> bool {
        self.any && self.free == 0 && self.unbalanced == 0
    }
}

/// Whether the faces of `s` outside its solids leave a surface open: a sheet of an imported file, or what
/// a cut leaves of a mesh. The surface of a mesh itself is closed.
pub(crate) fn has_open_surface(s: &Shape) -> bool {
    let mut loose = Explorer::new(s, ShapeEnum::Face, ShapeEnum::Solid).peekable();
    loose.peek().is_some() && !EdgeBalance::of(loose).bounds_volume()
}

impl OcctCtx {
    /// The volume (mm³) of `h`: that of its solids, and what its other faces bound.
    pub fn volume(&self, h: usize) -> Result<f64> {
        called("volume", || Ok(self.measured_volume(h)?.value))
    }

    /// The same with its error, measured once for each shape of the arena.
    pub(crate) fn measured_volume(&self, h: usize) -> Answer<Integral> {
        let known = self.volume_of_slot(h)?;
        if let Some(volume) = known.get() {
            return Ok(*volume);
        }
        let volume = measured_volume_of(self.at(h)?)?;
        // (Another thread may have been first, with the same number.)
        Ok(*known.get_or_init(|| volume))
    }

    /// `[low, high]` of the volume when that is known without measuring it; else nothing.
    pub fn volume_bounds(&self, h: usize) -> Result<Vec<f64>> {
        called("volume_bounds", || {
            let known = self.volume_of_slot(h)?.get();
            Ok(known.map_or(Vec::new(), |volume| vec![volume.value; 2]))
        })
    }

    /// The area (mm²) of all faces of `h`.
    pub fn surface_area(&mut self, h: usize) -> Result<f64> {
        called("surface_area", || area_of(self.at(h)?))
    }

    /// Whether `h` has a surface outside its solids that is open, and so bounds no volume.
    pub fn open_surface(&self, h: usize) -> Result<bool> {
        called("open_surface", || Ok(has_open_surface(self.at(h)?)))
    }

    /// How far (mm³) `volume` of `h` may be off; infinite when nobody knows.
    pub fn volume_error(&self, h: usize) -> Result<f64> {
        called("volume", || Ok(self.measured_volume(h)?.error))
    }

    /// An error when the volume of `h` is no sum over its bodies: a mesh whose bodies run through
    /// each other.
    pub fn volume_adds_up(&self, h: usize) -> Result<()> {
        called("volume", || {
            let whole = self.at(h)?;
            if Explorer::new(whole, ShapeEnum::Face, ShapeEnum::Solid).more() {
                self.operands.bodies_that_add_up(whole)?;
            }
            Ok(())
        })
    }

    /// What `datum inspect` tells of `h`. (`lib.rs`, `survey` reads the numbers.) `[volume, area, centre(3),
    /// moments(3) ascending, their axes(3 x 3), box min(3), box max(3), solids, shells, faces, edges, faces of each
    /// SurfaceType(11), open shells, open loose faces, free edges, other unbalanced edges, whether the loose faces run
    /// through themselves, errors of volume, area, centre and inertia]`, at unit density.
    ///
    /// A shape without volume (an open shell, a flat body) takes its centre and its inertia from its area. The five
    /// before the errors say what was left out of the volume because it bounds none. The errors are infinite where
    /// nobody knows.
    pub fn survey(&mut self, h: usize) -> Result<Vec<f64>> {
        called("survey", || survey_of(self.shape(h)?))
    }
}

/// What of a shape bounds no volume.
#[derive(Default)]
struct LeftOut {
    shells: usize,
    /// The faces outside of any shell, where together they bound none.
    loose: usize,
    free_edges: usize,
    unbalanced_edges: usize,
    through_itself: bool,
}

impl LeftOut {
    fn add(&mut self, edges: &EdgeBalance) {
        self.free_edges += edges.free;
        self.unbalanced_edges += edges.unbalanced;
    }
}

/// The parts of `s` that are closed: its shells, and its faces outside of any shell when they bound a volume together, as
/// those of a mesh do. An open surface adds nothing: the integral over it depends on where the shape stands.
fn closed_parts(s: &Shape) -> Answer<(Shape, LeftOut)> {
    let (mut closed, mut out) = (Vec::new(), LeftOut::default());
    for shell in Explorer::find(s, ShapeEnum::Shell) {
        let edges = EdgeBalance::of(Explorer::find(&shell, ShapeEnum::Face));
        if edges.bounds_volume() {
            closed.push(shell);
        } else {
            out.shells += 1;
            out.add(&edges);
        }
    }
    let loose: Vec<Shape> = Explorer::new(s, ShapeEnum::Face, ShapeEnum::Shell).collect();
    if !loose.is_empty() {
        let edges = EdgeBalance::of(loose.iter().cloned());
        let count = loose.len();
        let loose = compound_of(loose)?;
        out.through_itself = edges.bounds_volume() && runs_through_itself(&loose)?;
        if edges.bounds_volume() && !out.through_itself {
            closed.push(loose);
        } else {
            out.loose = count;
            out.add(&edges);
        }
    }
    Ok((compound_of(closed)?, out))
}

fn survey_of(s: &Shape) -> Answer<Vec<f64>> {
    let (closed, left_out) = closed_parts(s)?;
    let area = measured_area_of(s)?;
    let mut body = volume_properties(&closed)?;
    let mut volume = body.mass;
    // A volume that may as well be 0 is none: that of a flat body is the rounding of its place. One whose error nobody
    // knows may be anything, and is still the best there is.
    let size = volume.value.abs();
    if size <= 1e-12 || (volume.error.is_finite() && size <= volume.error) {
        volume = Integral {
            value: 0.0,
            error: volume.error + size,
        };
        body = area_properties(s)?;
    }
    // The principal moments and axes; those of an inside-out body are of the body, like its volume.
    let side = if body.mass.value < 0.0 { -1.0 } else { 1.0 };
    let mut inertia = Matrix::new(1, 3, 1, 3);
    for (i, row) in (1..).zip(&body.inertia) {
        for (j, entry) in (1..).zip(row) {
            inertia[(i, j)] = side * entry;
        }
    }
    let principal = Jacobi::new(&inertia)?;
    if !principal.is_done() {
        fail!("the principal axes of inertia were not found");
    }
    let moments = principal.values()?;
    let mut order = [1, 2, 3];
    order.sort_by(|a, b| moments[*a].total_cmp(&moments[*b]));

    let mut out = vec![volume.value.abs(), area.value];
    out.extend(body.centre.to_array());
    out.extend(order.map(|k| moments[k]));
    for k in order {
        let axis = principal.vector(k)?;
        let axis = XYZ::new(axis[1], axis[2], axis[3]).normalized()?;
        out.extend(axis.to_array());
    }
    let (x0, y0, z0, x1, y1, z1) = tight_box(s)?.get()?;
    out.extend([x0, y0, z0, x1, y1, z1]);
    let all = |kind| {
        let mut all = IndexedMapOfShape::new();
        map_shapes(s, kind, &mut all);
        all
    };
    let faces = all(ShapeEnum::Face);
    for count in [
        all(ShapeEnum::Solid).extent(),
        all(ShapeEnum::Shell).extent(),
        faces.extent(),
        all(ShapeEnum::Edge).extent(),
    ] {
        out.push(count as f64);
    }
    let mut kinds = [0.0; 11];
    for face in faces.iter() {
        let face = Face::from_shape_unchecked(face.clone());
        kinds[BRepAdaptorSurface::new(&face, false)?.get_type() as usize] += 1.0;
    }
    out.extend(kinds);
    let LeftOut {
        shells,
        loose,
        free_edges,
        unbalanced_edges,
        through_itself,
    } = left_out;
    out.extend([shells, loose, free_edges, unbalanced_edges].map(|n| n as f64));
    out.push(f64::from(u8::from(through_itself)));
    out.extend([
        volume.error,
        area.error,
        body.centre_error,
        body.inertia_error,
    ]);
    Ok(out)
}

/// A centre that may be off by more than this (mm) is none.
const CENTRE_ERROR: f64 = 1e-4;

/// The centre of mass of shape `h`. An error where it is not known to [`CENTRE_ERROR`], or `h` bounds no volume.
pub fn centroid(ctx: Pin<&mut OcctCtx>, h: usize) -> Result<CentroidResult> {
    called("centroid", || {
        let s = ctx.shape(h)?;
        let measured = volume_properties(s)?;
        if measured.mass.value <= 0.0 {
            fail!("the shape has no measurable volume");
        }
        if has_open_surface(s) {
            fail!("an open surface encloses nothing that has a middle");
        }
        // (So that an error that is no number is one too.)
        let close = measured.centre_error <= CENTRE_ERROR;
        if !close {
            fail!("it could not be measured closely enough");
        }
        let (x, y, z) = measured.centre.coord();
        Ok(CentroidResult { x, y, z })
    })
}

/// A face that a part can be mated by.
struct Mate {
    diameter: f64,
    depth: f64,
    area: f64,
    centre: [f64; 3],
    axis: Ax1,
}

/// Faces whose areas differ by less than this part of the largest are equally large.
const MATE_AREA: f64 = 1e-3;
/// Two centres no further apart than this along an axis (mm) stand level on it: a measured one is off by its last
/// digits, and an imported one by what the file was rounded to.
const MATE_LEVEL: f64 = 1e-4;

/// The feature of shape `h` that it is mated by: the largest outer cylinder (`mate_code` 0), the
/// largest bore (1) or the largest flat face (2). `E0450` when there is none, `E0451` when two are
/// equal, `E0448` when `h` has neither cylinder nor plane.
///
/// Of equally large ones it is the lowest, then the one with the least y, then the least x. The order of the faces never
/// decides.
pub fn measure_mate(ctx: Pin<&mut OcctCtx>, h: usize, mate_code: u8) -> Result<MateResult> {
    called("measure_mate", || {
        let kind = match mate_code {
            2 => SurfaceType::Plane,
            _ => SurfaceType::Cylinder,
        };
        let mut found: Vec<Mate> = Vec::new();
        let (mut planes, mut cylinders) = (0, 0);
        for face in Explorer::find(ctx.shape(h)?, ShapeEnum::Face) {
            let outer = face.orientation() == Orientation::Forward;
            let surface = BRepAdaptorSurface::new(&Face::from_shape_unchecked(face.clone()), true)?;
            planes += usize::from(surface.get_type() == SurfaceType::Plane);
            cylinders += usize::from(surface.get_type() == SurfaceType::Cylinder);
            // The normal of a cylinder points away from its axis: out of the material where the face is not reversed.
            if surface.get_type() != kind || (mate_code == 0 && !outer) || (mate_code == 1 && outer)
            {
                continue;
            }
            let along_u = (surface.last_u_parameter() - surface.first_u_parameter()).abs();
            let along_v = (surface.last_v_parameter() - surface.first_v_parameter()).abs();
            let (diameter, depth, axis) = match kind {
                SurfaceType::Plane => (along_u.min(along_v), 0.0, *surface.plane()?.axis()),
                _ => {
                    let cylinder = surface.cylinder()?;
                    (2.0 * cylinder.radius(), along_v, *cylinder.axis())
                }
            };
            let measured = area_properties(&face)?;
            found.push(Mate {
                diameter,
                depth,
                area: measured.mass.value,
                centre: measured.centre.to_array(),
                axis,
            });
        }
        if found.is_empty() && mate_code != 2 && cylinders == 0 && planes > 12 {
            fail!(whole "E0448: the imported solid has no analytic cylindrical mate feature (a facet \
                         mesh / STL has no clean cylindrical face to name)");
        }
        let largest = found.iter().map(|m| m.area).fold(0.0, f64::max);
        found.retain(|m| largest - m.area <= MATE_AREA * largest);
        for axis in [2, 1, 0] {
            let least = found.iter().map(|m| m.centre[axis]);
            let least = least.fold(f64::INFINITY, f64::min);
            found.retain(|m| m.centre[axis] <= least + MATE_LEVEL);
        }
        let best = match found.as_slice() {
            [best] => best,
            [] => fail!(whole "E0450: no mate feature of the requested kind on the imported solid"),
            _ => {
                fail!(whole "E0451: the mate feature is ambiguous — two equally-dominant features at the \
                              same location (the part has no single distinguishable mating envelope)")
            }
        };
        if !(best.diameter.is_finite() && best.diameter > 0.0) {
            fail!(whole "E0450: the resolved mate feature has no positive measurable diameter");
        }
        let (direction, location) = (best.axis.direction(), best.axis.location());
        Ok(MateResult {
            diameter: best.diameter,
            depth: best.depth,
            axis_dir_x: direction.x(),
            axis_dir_y: direction.y(),
            axis_dir_z: direction.z(),
            axis_loc_x: location.x(),
            axis_loc_y: location.y(),
            axis_loc_z: location.z(),
        })
    })
}
