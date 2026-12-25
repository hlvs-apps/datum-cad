// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_Context, IMeshTools_MeshBuilder, BRepMesh_IncrementalMesh (ModelingAlgorithms/TKMesh): all steps of meshing
//! a shape.
//!
//! Left out: BRepMesh_DiscretFactory and BRepMesh_DiscretAlgoFactory, which look for other meshers in libraries, the
//! environment variable CSF_MeshAlgo, and the progress indicator.

use crate::crossings::uncross_faces;
use crate::data::{MeshResult, ModelData, Parameters, STATUS_FAILURE, STATUS_NO_ERROR};
use crate::edge_discret::discretize_edges;
use crate::error::{Error, Result};
use crate::face_discret::discretize_faces;
use crate::model_builder::build_model;
use crate::model_healer::heal_model;
use crate::model_post_processor::{collect_result, post_process_model};
use crate::model_pre_processor::pre_process_model;
use occt_gp::precision;
use occt_topo::topods::Shape;
use std::sync::OnceLock;

/// BRepMesh_Context: a shape, its model, and the steps.
pub struct MeshContext {
    pub shape: Shape,
    pub parameters: Parameters,
    pub model: Option<ModelData>,
}

impl MeshContext {
    pub fn new(shape: Shape, parameters: Parameters) -> Self {
        MeshContext { shape, parameters, model: None }
    }
    /// BuildModel: false for a shape that is nowhere.
    pub fn build_model(&mut self) -> Result<bool> {
        self.model = build_model(&self.shape, &self.parameters)?;
        Ok(self.model.is_some())
    }
    pub fn discretize_edges(&mut self) -> bool {
        self.model.as_mut().is_some_and(|m| discretize_edges(m, &self.parameters))
    }
    pub fn heal_model(&mut self) -> bool {
        self.model.as_mut().is_some_and(|m| heal_model(m, &self.parameters))
    }
    pub fn pre_process_model(&mut self) -> Result<bool> {
        self.model.as_mut().map_or(Ok(false), |m| pre_process_model(m, &self.parameters))
    }
    pub fn discretize_faces(&mut self) -> bool {
        self.model.as_mut().is_some_and(|m| discretize_faces(m, &self.parameters))
    }
    /// Other than in OCCT (DEPARTURES.md) the faces of a body do not cross in the mesh.
    fn uncross_faces(&mut self) -> Result<bool> {
        if let (Some(model), false) = (&mut self.model, crate::as_occt()) {
            uncross_faces(model, &self.parameters)?;
        }
        Ok(true)
    }
    pub fn post_process_model(&mut self) -> Result<bool> {
        self.model.as_mut().map_or(Ok(false), |m| post_process_model(m, &self.parameters))
    }
    /// IMeshTools_MeshBuilder::Perform: false where a step has nothing to go on with.
    pub fn perform(&mut self) -> Result<bool> {
        Ok(self.build_model()?
            && self.discretize_edges()
            && self.heal_model()
            && self.pre_process_model()?
            && self.discretize_faces()
            && self.uncross_faces()?
            && self.post_process_model()?)
    }
}

/// BRepMesh_IncrementalMesh: puts meshes on the faces and edges of a shape. What is there already and does for the given
/// deflection stays.
pub struct IncrementalMesh {
    parameters: Parameters,
    model: Option<ModelData>,
    status: i32,
    is_done: bool,
    result: OnceLock<MeshResult>,
}

impl IncrementalMesh {
    /// BRepMesh_IncrementalMesh(Shape, LinDeflection, IsRelative, AngDeflection)
    pub fn new(shape: &Shape, lin_deflection: f64, is_relative: bool, ang_deflection: f64) -> Self {
        let parameters = Parameters {
            deflection: lin_deflection,
            angle: ang_deflection,
            relative: is_relative,
            ..Parameters::default()
        };
        Self::with_parameters(shape, parameters)
    }
    /// BRepMesh_IncrementalMesh(Shape, Parameters). Where OCCT raises, the mesher is not done and its status is a failure;
    /// `perform` tells why.
    pub fn with_parameters(shape: &Shape, parameters: Parameters) -> Self {
        Self::perform(shape, parameters.clone()).unwrap_or_else(|_| IncrementalMesh {
            parameters,
            model: None,
            status: STATUS_FAILURE,
            is_done: false,
            result: OnceLock::new(),
        })
    }
    /// The same, Err where OCCT raises.
    pub fn perform(shape: &Shape, mut parameters: Parameters) -> Result<Self> {
        if parameters.deflection < precision::confusion() || parameters.angle < precision::angular() {
            return Err(Error::Failure("BRepMesh_IncrementalMesh::initParameters : invalid parameter value"));
        }
        parameters.init();
        parameters.clean_model = false;
        let mut context = MeshContext::new(shape.clone(), parameters.clone());
        context.perform()?;
        let faces = context.model.iter().flat_map(|m| &m.faces);
        let mut status =
            faces.fold(STATUS_NO_ERROR, |s, f| f.wires.iter().fold(s | f.status, |s, w| s | w.status));
        // Other than OCCT (DEPARTURES.md), whose status is that of the faces and their wires only.
        let mut free_edges = context.model.iter().flat_map(|m| &m.edges).filter(|e| e.pcurves.is_empty());
        if free_edges.any(|e| e.is_set(STATUS_FAILURE)) && !crate::as_occt() {
            status |= STATUS_FAILURE;
        }
        Ok(IncrementalMesh { parameters, model: context.model, status, is_done: true, result: OnceLock::new() })
    }
    pub fn is_done(&self) -> bool {
        self.is_done
    }
    /// GetStatusFlags
    pub fn status_flags(&self) -> i32 {
        self.status
    }
    pub fn parameters(&self) -> &Parameters {
        &self.parameters
    }
    /// The meshes beside the shape: a copy of what is on it, made when it is first asked for.
    pub fn result(&self) -> &MeshResult {
        self.result.get_or_init(|| self.collect())
    }
    pub fn into_result(mut self) -> MeshResult {
        self.result.take().unwrap_or_else(|| self.collect())
    }
    fn collect(&self) -> MeshResult {
        match &self.model {
            Some(m) => collect_result(m, self.status),
            None => MeshResult { status: self.status, ..MeshResult::default() },
        }
    }
}
