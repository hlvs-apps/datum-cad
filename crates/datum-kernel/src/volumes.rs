//! Volumes, areas and centres of mass, and what else is measured of one body.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use std::pin::Pin;

use occt_gprop::{surface_properties_eps, volume_properties_eps};
use occt_topo::brep::tool::degenerated;
use occt_topo::{Edge, Explorer, IndexedMapOfShape, Orientation, Shape, ShapeEnum};

use crate::context::OcctCtx;
use crate::error::{called, fail, not_yet, Answer, Result};
use crate::types::{CentroidResult, MateResult};

/// How far the kernel's integrals of one face may be off, as a part of that face's share. (With a rule
/// of fixed points it is off by per cents where a surface has many spans.)
const EXACT: f64 = 1e-9;

/// The volume (mm³) that the faces of `s` bound, negative where they face inwards.
pub(crate) fn signed_volume(s: &Shape) -> Answer<f64> {
    Ok(volume_properties_eps(s, EXACT, false, false)?.0.mass())
}

/// The centre of the volume that the faces of `s` bound. (What datum tells of a part is `centroid`, with a bound of its
/// error.)
pub(crate) fn centre_of(s: &Shape) -> Answer<occt_gp::Pnt> {
    Ok(volume_properties_eps(s, EXACT, false, false)?
        .0
        .centre_of_mass())
}

/// The volume (mm³) as datum counts it: never below 0.
pub(crate) fn volume_of(s: &Shape) -> Answer<f64> {
    let volume = signed_volume(s)?;
    if !volume.is_finite() {
        fail!("measured a non-finite value");
    }
    Ok(volume.max(0.0))
}

/// The area (mm²) of the faces of `s`, negative for a face whose wires run the wrong way round.
pub(crate) fn signed_area(s: &Shape) -> Answer<f64> {
    Ok(surface_properties_eps(s, EXACT, false)?.0.mass())
}

/// The area (mm²) as datum counts it: never below 0.
pub(crate) fn area_of(s: &Shape) -> Answer<f64> {
    let area = signed_area(s)?;
    if !area.is_finite() {
        fail!("measured a non-finite value");
    }
    Ok(area.max(0.0))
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
        called("volume", || self.measured_volume(h))
    }

    /// The same, measured once for each shape of the arena.
    pub(crate) fn measured_volume(&self, h: usize) -> Answer<f64> {
        let known = self.volume_of_slot(h)?;
        if let Some(volume) = known.get() {
            return Ok(*volume);
        }
        let volume = volume_of(self.at(h)?)?;
        // (Another thread may have been first, with the same number.)
        Ok(*known.get_or_init(|| volume))
    }

    /// `[low, high]` of the volume when that is known without measuring it; else nothing.
    pub fn volume_bounds(&self, h: usize) -> Result<Vec<f64>> {
        called("volume_bounds", || {
            let known = self.volume_of_slot(h)?.get();
            Ok(known.map_or(Vec::new(), |volume| vec![*volume; 2]))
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
        not_yet("volume_error")
    }

    /// An error when the volume of `h` is no sum over its bodies: a mesh whose bodies run through
    /// each other.
    pub fn volume_adds_up(&self, h: usize) -> Result<()> {
        called("volume_adds_up", || {
            if Explorer::new(self.at(h)?, ShapeEnum::Face, ShapeEnum::Solid).more() {
                fail!("not yet written for the Rust kernel, for a shape with faces outside its solids");
            }
            Ok(())
        })
    }

    /// What `datum inspect` tells of `h`: volume, area, centre, inertia, box, counts and kinds of
    /// faces. (`lib.rs`, `survey` reads the numbers.)
    pub fn survey(&mut self, h: usize) -> Result<Vec<f64>> {
        not_yet("survey")
    }
}

/// The centre of mass of shape `h`. An error where it is not known to 1e-4 mm, or `h` bounds no
/// volume.
pub fn centroid(ctx: Pin<&mut OcctCtx>, h: usize) -> Result<CentroidResult> {
    not_yet("centroid")
}

/// The feature of shape `h` that it is mated by: the largest outer cylinder (`mate_code` 0), the
/// largest bore (1) or the largest flat face (2). `E0450` when there is none, `E0451` when two are
/// equal, `E0448` when `h` has neither cylinder nor plane.
pub fn measure_mate(ctx: Pin<&mut OcctCtx>, h: usize, mate_code: u8) -> Result<MateResult> {
    not_yet("measure_mate")
}
