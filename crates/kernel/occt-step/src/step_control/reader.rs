// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPControl_Reader` with `XSControl_Reader`: reads a file and translates its roots into shapes.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{ActorRead, WorkSession};
use crate::api_header_section::make_header;
use crate::destep::Parameters;
use crate::entities::step_repr::RepresentationContext;
use crate::entities::{Any, Handle, Ref};
use crate::error::{Result, StepError};
use crate::step_data::StepModel;
use crate::step_file::step_file_read;
use occt_topo::{Builder, Shape};

#[derive(Default)]
pub struct Reader {
    pub ws: WorkSession,
    pub actor: ActorRead,
    /// `theroots`, once they were looked for.
    roots: Option<Vec<Ref<Any>>>,
    shapes: Vec<Shape>,
}

/// The names and factors of the units of length, plane angle and solid angle.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Units {
    pub names: [String; 3],
    pub factors: [f64; 3],
}

impl Reader {
    /// `ReadFile`.
    pub fn read_file(&mut self, path: &str, parameters: Parameters) -> Result<()> {
        let text = std::fs::read(path).map_err(|e| StepError::File(format!("{path}: {e}")))?;
        self.read(path, text, parameters)
    }

    /// `ReadStream`: `name` stands for the path.
    pub fn read(&mut self, name: &str, text: Vec<u8>, parameters: Parameters) -> Result<()> {
        let mut model = StepModel::new(parameters);
        make_header(&mut model, "");
        step_file_read(text, &mut model)?;
        self.ws = WorkSession::of_model(model);
        name.clone_into(&mut self.ws.loaded_file);
        self.roots = None;
        self.shapes.clear();
        Ok(())
    }

    /// `NbRootsForTransfer` with `RootForTransfer`: the products that belong to no other one, and what else is to be read.
    /// `STEPControl_Reader::NbRootsForTransfer`.
    pub fn roots_for_transfer(&mut self) -> Result<&[Ref<Any>]> {
        Err(StepError::NotImplemented("STEPControl_Reader::NbRootsForTransfer"))
    }

    /// `TransferOneRoot`, `TransferRoot`: `num` from 1 on. `false`: there is no such root, or it gave no shape.
    /// `XSControl_Reader::TransferOneRoot`.
    pub fn transfer_one_root(&mut self, num: usize) -> Result<bool> {
        Err(StepError::NotImplemented("XSControl_Reader::TransferOneRoot"))
    }

    /// Translates any entity and adds its shape.
    /// `XSControl_Reader::TransferEntity`.
    pub fn transfer_entity(&mut self, start: Handle<Any>) -> Result<bool> {
        Err(StepError::NotImplemented("XSControl_Reader::TransferEntity"))
    }

    /// Translates all roots; what was read before is forgotten. The number of those with a result.
    /// `XSControl_Reader::TransferRoots`.
    pub fn transfer_roots(&mut self) -> Result<usize> {
        Err(StepError::NotImplemented("XSControl_Reader::TransferRoots"))
    }

    /// `Shape(1)` to `Shape(NbShapes())`.
    pub fn shapes(&self) -> &[Shape] {
        &self.shapes
    }

    /// `ClearShapes`.
    pub fn clear_shapes(&mut self) {
        self.shapes.clear();
    }

    /// `OneShape`: the shape, or a compound of all.
    pub fn one_shape(&self) -> Result<Shape> {
        if let [one] = &self.shapes[..] {
            return Ok(one.clone());
        }
        let all = Builder.make_compound();
        let mut some = false;
        for shape in self.shapes.iter().filter(|s| !s.is_null()) {
            Builder.add(&all, shape)?;
            some = true;
        }
        Ok(if some { all.into() } else { Shape::default() })
    }

    /// The names of the units in the file: of lengths, plane angles and solid angles.
    /// `STEPControl_Reader::FileUnits`.
    pub fn file_units(&self) -> Result<[Vec<String>; 3]> {
        Err(StepError::NotImplemented("STEPControl_Reader::FileUnits"))
    }

    /// `SetSystemLengthUnit`: in millimetres; to be set between reading and translating.
    pub fn set_system_length_unit(&mut self, unit: f64) {
        self.ws.model.set_local_length_unit(unit);
    }

    /// `SystemLengthUnit`.
    pub fn system_length_unit(&self) -> f64 {
        self.ws.model.local_length_unit()
    }

    /// `None`: not all three units are there.
    /// `STEPControl_Reader::findUnits`.
    fn find_units(&self, context: Handle<RepresentationContext>) -> Result<Option<Units>> {
        Err(StepError::NotImplemented("STEPControl_Reader::findUnits"))
    }
}
