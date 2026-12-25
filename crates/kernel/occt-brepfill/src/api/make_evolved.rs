// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MakeEvolved`.

use occt_gp::{precision, Ax3, Dir, Pnt};
use occt_mat2d::JoinType;
use occt_topo::topods::{self, Shape, Wire};
use occt_topo::ShapeEnum;

use crate::advanced_evolved::AdvancedEvolved;
use crate::brep_fill;
use crate::evolved::Evolved;
use crate::helpers::{children, not_null};
use crate::{Error, Result};

/// What BRepOffsetAPI_MakeEvolved takes beside the spine and the profile; the default values are OCCT's.
#[derive(Clone, Copy, Debug)]
pub struct EvolvedOptions {
    pub join: JoinType,
    /// The profile lies in the plane YOZ and the spine starts at the origin, along X. Else the place of the profile
    /// at the spine is looked for.
    pub axe_prof: bool,
    pub solid: bool,
    /// Without `axe_prof`: nothing is made when the profile does not touch the spine.
    pub prof_on_spine: bool,
    pub tol: f64,
    /// The profile is swept with BRepFill_AdvancedEvolved: it lies where it is swept from, and `join`, `axe_prof` and
    /// `prof_on_spine` say nothing.
    pub volume: bool,
    pub run_parallel: bool,
}

impl Default for EvolvedOptions {
    fn default() -> Self {
        EvolvedOptions { join: JoinType::Arc, axe_prof: true, solid: false, prof_on_spine: false, tol: 1.0e-7, volume: false, run_parallel: false }
    }
}

/// `BRepOffsetAPI_MakeEvolved`.
pub struct MakeEvolved {
    evolved: Evolved,
    volume: Option<AdvancedEvolved>,
}

impl MakeEvolved {
    pub fn new(spine: &Shape, profile: &Wire, options: &EvolvedOptions) -> Result<Self> {
        not_null(profile)?;
        let is_wire = not_null(spine)?.shape_type() == ShapeEnum::Wire;
        if !is_wire && spine.shape_type() != ShapeEnum::Face {
            return Err(Error::Construction("BRepOffsetAPI_MakeEvolved: face or wire is expected as a spine"));
        }
        let mut evolved = Evolved::new();
        if options.volume {
            let mut volume = AdvancedEvolved::new();
            volume.set_parallel_mode(options.run_parallel);
            let of_face = children(spine);
            let w = if is_wire { spine } else { of_face.first().ok_or(Error::NoSuchObject("TopoDS_Iterator::Value"))? };
            volume.perform(&topods::wire(w)?, profile, options.tol, options.solid)?;
            return Ok(Self { evolved, volume: Some(volume) });
        }
        let mut axis = Ax3::new(Pnt::new(0., 0., 0.), Dir::DZ, Dir::DX)?;
        if !options.axe_prof {
            let on_spine;
            (axis, on_spine) = brep_fill::axe(spine, profile, options.tol.max(precision::confusion()))?;
            if options.prof_on_spine && !on_spine {
                return Ok(Self { evolved, volume: None });
            }
        }
        if is_wire {
            evolved.perform_wire(&topods::wire(spine)?, profile, &axis, options.join, options.solid)?;
        } else {
            evolved.perform(&topods::face(spine)?, profile, &axis, options.join, options.solid)?;
        }
        Ok(Self { evolved, volume: None })
    }

    pub fn evolved(&self) -> &Evolved {
        &self.evolved
    }

    pub fn is_done(&self) -> bool {
        self.volume.as_ref().map_or(self.evolved.is_done(), AdvancedEvolved::is_done)
    }

    /// A null shape when the volume is not done.
    pub fn shape(&self) -> &Shape {
        self.volume.as_ref().map_or(self.evolved.shape(), |v| if v.is_done() { v.shape() } else { self.evolved.shape() })
    }

    pub fn top(&self) -> &Shape {
        self.evolved.top()
    }

    pub fn bottom(&self) -> &Shape {
        self.evolved.bottom()
    }

    pub fn generated_shapes(&self, spine: &Shape, profile: &Shape) -> &[Shape] {
        self.evolved.generated_shapes(spine, profile)
    }
}
