// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_ContextTool`: what all products of a file have in common.

use super::{Assembly, Part};
use crate::destep::StepSchema;
use crate::entities::step_basic::{ApplicationContext, ApplicationProtocolDefinition};
use crate::entities::step_geom::Axis2Placement3d;
use crate::entities::{text, Any, Handle, Ref, ToAny};
use crate::error::{Result, StepError};
use crate::geom_to_step::make_axis2_placement3d::make_axis2_placement3d_at_origin;
use crate::step_data::{StepFactors, StepModel};

#[derive(Clone, Debug, Default)]
pub struct ContextTool {
    level: Vec<i32>,
    /// `GetAPD`.
    pub apd: Handle<ApplicationProtocolDefinition>,
    axis: Handle<Axis2Placement3d>,
    /// `SetGlobalFactor`.
    pub global_factor: StepFactors,
    schema: StepSchema,
    product_name: String,
    links: i32,
}

impl ContextTool {
    pub fn new(model: &StepModel) -> Self {
        let mut tool = Self::default();
        tool.set_model(model);
        tool
    }

    /// `SetModel`: takes the protocol of the model, if it has one.
    pub fn set_model(&mut self, model: &StepModel) {
        self.schema = model.parameters.write_schema;
        self.product_name.clone_from(&model.parameters.write_product_name);
        self.apd = model.entities_of::<ApplicationProtocolDefinition>().next();
    }

    /// `AddAPD`: says which protocol the file follows. `enforce`: in a new entity, even if there is one.
    pub fn add_apd(&mut self, model: &mut StepModel, enforce: bool) {
        let apd = match self.apd {
            Some(apd) if !enforce => apd,
            _ => model.make(ApplicationProtocolDefinition::default()),
        };
        self.apd = Some(apd);
        let (year, status, name) = match self.schema {
            StepSchema::Ap214Cd => (1997, "committee draft", "automotive_design"),
            StepSchema::Ap214Dis => (1998, "draft international standard", "automotive_design"),
            StepSchema::Ap203 => (1994, "international standard", "config_control_design"),
            StepSchema::Ap214Is => (2000, "international standard", "automotive_design"),
            StepSchema::Ap242Dis => (2013, "international standard", "ap242_managed_model_based_3d_engineering"),
        };
        let a = &mut model[apd];
        a.application_protocol_year = year;
        a.status = text(status);
        a.application_interpreted_model_schema_name = text(name);
        let application = match self.schema {
            StepSchema::Ap214Cd | StepSchema::Ap214Dis | StepSchema::Ap214Is => {
                "core data for automotive mechanical design processes"
            }
            StepSchema::Ap203 => "configuration controlled 3D designs of mechanical parts and assemblies",
            StepSchema::Ap242Dis => "Managed model based 3d engineering",
        };
        let context = match a.application {
            Some(c) => c,
            None => model.make(ApplicationContext::default()),
        };
        model[apd].application = Some(context);
        model[context].application = text(application);
    }

    fn is_schema(&self, model: &StepModel, name: &str) -> bool {
        let schema = self.apd.and_then(|a| model[a].application_interpreted_model_schema_name.as_deref());
        schema.is_some_and(|s| s.eq_ignore_ascii_case(name))
    }

    pub fn is_ap203(&self, model: &StepModel) -> bool {
        self.is_schema(model, "config_control_design")
    }

    pub fn is_ap214(&self, model: &StepModel) -> bool {
        self.is_schema(model, "automotive_design")
    }

    pub fn is_ap242(&self, model: &StepModel) -> bool {
        self.is_schema(model, "ap242_managed_model_based_3d_engineering")
    }

    /// `GetDefaultAxis`: the placement at the origin that all links share.
    pub fn default_axis(&mut self, model: &mut StepModel) -> Result<Ref<Axis2Placement3d>> {
        if let Some(axis) = self.axis {
            return Ok(axis);
        }
        let axis = make_axis2_placement3d_at_origin(model, &self.global_factor)?;
        self.axis = Some(axis);
        Ok(axis)
    }

    /// The id of the next link between a component and an assembly, from 1 on.
    pub fn next_link(&mut self) -> i32 {
        self.links += 1;
        self.links
    }

    // ---- the number of a product in the tree: 1.2.1 ----

    pub fn level(&self) -> usize {
        self.level.len()
    }

    pub fn next_level(&mut self) {
        self.level.push(1);
    }

    pub fn prev_level(&mut self) {
        self.level.pop();
    }

    pub fn set_level(&mut self, level: usize) {
        self.level.resize(level, 1);
    }

    pub fn index(&self) -> i32 {
        self.level.last().copied().unwrap_or(0)
    }

    pub fn next_index(&mut self) {
        self.set_index(self.index() + 1);
    }

    pub fn prev_index(&mut self) {
        self.set_index(self.index() - 1);
    }

    pub fn set_index(&mut self, index: i32) {
        if let Some(last) = self.level.last_mut() {
            *last = index;
        }
    }

    /// `GetProductName`: the name of a product that has none: `Product 1.2`.
    pub fn product_name(&self) -> String {
        let mut name = if self.product_name.is_empty() { "Product".to_string() } else { self.product_name.clone() };
        for (i, n) in self.level.iter().enumerate() {
            name.push(if i > 0 { '.' } else { ' ' });
            name.push_str(&n.to_string());
        }
        name
    }

    /// `GetRootsForPart`: what has to be put into the model for a product.
    pub fn roots_for_part(&self, part: &Part) -> Result<Vec<Ref<Any>>> {
        self.no_ap203()?;
        Ok(part.sdr.to_any().into_iter().chain(part.prpc.to_any()).collect())
    }

    /// `GetRootsForAssemblyLink`: what has to be put into the model for a link.
    pub fn roots_for_assembly_link(&self, assembly: &Assembly) -> Result<Vec<Ref<Any>>> {
        self.no_ap203()?;
        Ok(assembly.link().to_any().into_iter().collect())
    }

    fn no_ap203(&self) -> Result<()> {
        match self.schema {
            StepSchema::Ap203 => Err(StepError::NotImplemented("STEPConstruct_AP203Context")),
            _ => Ok(()),
        }
    }
}
