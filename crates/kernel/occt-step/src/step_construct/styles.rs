// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_Styles`: which shape has which colour, in the entities of a file.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use std::collections::{BTreeMap, BTreeSet};

use super::RenderingProperties;
use crate::entities::step_repr::{ProductDefinitionShape, Representation, RepresentationContext, RepresentationItem};
use crate::entities::step_shape::{ContextDependentShapeRepresentation, ShapeRepresentation};
use crate::entities::step_visual::*;
use crate::entities::{text, EntityClass, Handle, Ref};
use crate::error::{OrNull, Result, StepError};
use crate::step_caf_control::Color;
use crate::step_control::WorkSession;
use crate::step_data::StepModel;
use occt_topo::Shape;

/// The entities of colours that were written already: `DPDCs` and `ColRGBs`.
#[derive(Clone, Debug, Default)]
pub struct ColorMap {
    named: BTreeMap<&'static str, Ref<Colour>>,
    others: BTreeMap<[u64; 3], Ref<Colour>>,
}

/// What `GetColors` finds. In C++ these are out parameters.
#[derive(Clone, Copy, Debug, Default)]
pub struct StyleColours {
    pub surface: Handle<Colour>,
    pub boundary: Handle<Colour>,
    pub curve: Handle<Colour>,
    pub rendering: RenderingProperties,
    /// The style is for a component of an assembly, not for a shape.
    pub is_component: bool,
}

/// Styles in the order in which they came in, each once.
#[derive(Clone, Debug, Default)]
struct StyleSet {
    list: Vec<Ref<StyledItem>>,
    there: BTreeSet<Ref<StyledItem>>,
}

impl StyleSet {
    fn add(&mut self, style: Ref<StyledItem>) {
        if self.there.insert(style) {
            self.list.push(style);
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Styles {
    styles: StyleSet,
    root_styles: StyleSet,
    /// `myMapOfStyles`.
    of_color: BTreeMap<Ref<Colour>, Ref<PresentationStyleAssignment>>,
}

/// The colours with a name of their own in a file.
const NAMED: [(&str, Color); 8] = [
    ("green", Color::GREEN),
    ("red", Color::RED),
    ("blue", Color::BLUE),
    ("yellow", Color::YELLOW),
    ("magenta", Color::MAGENTA),
    ("cyan", Color::CYAN),
    ("black", Color::BLACK),
    ("white", Color::WHITE),
];

impl Styles {
    /// `Style(1)` to `Style(NbStyles())`.
    pub fn styles(&self) -> &[Ref<StyledItem>] {
        &self.styles.list
    }

    /// `RootStyle`: the styles of whole representations.
    pub fn root_styles(&self) -> &[Ref<StyledItem>] {
        &self.root_styles.list
    }

    /// `ClearStyles`.
    pub fn clear(&mut self) {
        self.styles = StyleSet::default();
        self.root_styles = StyleSet::default();
    }

    /// `AddStyle(style)`.
    pub fn add(&mut self, style: Ref<StyledItem>) {
        self.styles.add(style);
    }

    /// Makes a style for an item. `over`: the style that it overrides.
    /// `STEPConstruct_Styles::AddStyle(StepRepr_RepresentationItem)`.
    pub fn add_for_item(
        &mut self,
        model: &mut StepModel,
        item: Ref<RepresentationItem>,
        psa: Ref<PresentationStyleAssignment>,
        over: Handle<StyledItem>,
    ) -> Result<Ref<StyledItem>> {
        Err(StepError::NotImplemented("STEPConstruct_Styles::AddStyle(StepRepr_RepresentationItem)"))
    }

    /// The same for the item that was written for a shape. `None`: there is none.
    /// `STEPConstruct_Styles::AddStyle(TopoDS_Shape)`.
    pub fn add_for_shape(
        &mut self,
        ws: &mut WorkSession,
        shape: &Shape,
        psa: Ref<PresentationStyleAssignment>,
        over: Handle<StyledItem>,
    ) -> Result<Handle<StyledItem>> {
        Err(StepError::NotImplemented("STEPConstruct_Styles::AddStyle(TopoDS_Shape)"))
    }

    /// Puts all styles into one representation and that into the model. `None`: there are no styles.
    /// `STEPConstruct_Styles::CreateMDGPR`.
    pub fn create_mdgpr(
        &mut self,
        model: &mut StepModel,
        context: Handle<RepresentationContext>,
    ) -> Result<Handle<MechanicalDesignGeometricPresentationRepresentation>> {
        Err(StepError::NotImplemented("STEPConstruct_Styles::CreateMDGPR"))
    }

    /// The representation for the styles of a component of an assembly.
    /// `STEPConstruct_Styles::CreateNAUOSRD`.
    pub fn create_nauo_srd(
        &mut self,
        model: &mut StepModel,
        context: Handle<RepresentationContext>,
        cdsr: Ref<ContextDependentShapeRepresentation>,
        init_pds: Handle<ProductDefinitionShape>,
    ) -> Result<bool> {
        Err(StepError::NotImplemented("STEPConstruct_Styles::CreateNAUOSRD"))
    }

    /// The context of the representation in which a shape was written.
    /// `STEPConstruct_Styles::FindContext`.
    pub fn find_context(&self, ws: &WorkSession, shape: &Shape) -> Result<Handle<RepresentationContext>> {
        Err(StepError::NotImplemented("STEPConstruct_Styles::FindContext"))
    }

    /// `LoadStyles`: finds all styles of a file. `false`: there are none, or only some of whole representations.
    pub fn load_styles(&mut self, model: &StepModel) -> bool {
        self.clear();
        let is_root = |style: Ref<StyledItem>| model.is_kind(model[style].item_ap242, ShapeRepresentation::CLASS);
        for r in model.entities() {
            let class = model.class_of(r);
            if class == MechanicalDesignGeometricPresentationRepresentation::CLASS || class == DraughtingModel::CLASS {
                let Some(container) = model.get::<Representation>(r) else { continue };
                for style in container.items.iter().filter_map(|&i| model.cast::<StyledItem>(i)) {
                    if is_root(style) {
                        self.root_styles.add(style);
                    } else {
                        self.styles.add(style);
                    }
                }
            } else if let Some(style) = model.cast::<StyledItem>(r) {
                // A root style that is there already becomes one of the others, too, as in the C++.
                if is_root(style) && !self.root_styles.there.contains(&style) {
                    self.root_styles.add(style);
                } else {
                    self.styles.add(style);
                }
            }
        }
        !self.styles.list.is_empty()
    }

    /// `LoadInvisStyles`: the styles of what is not to be seen.
    pub fn load_invis_styles(model: &StepModel) -> Vec<Ref<StyledItem>> {
        model
            .entities_of::<Invisibility>()
            .filter(|&r| model.class_of(r) == Invisibility::CLASS)
            .flat_map(|r| model[r].invisible_items.iter().filter_map(|&item| model.cast::<StyledItem>(item)))
            .collect()
    }

    /// `STEPConstruct_Styles::MakeColorPSA`.
    pub fn make_color_psa(
        &self,
        model: &mut StepModel,
        item: Handle<RepresentationItem>,
        surface: Handle<Colour>,
        curve: Handle<Colour>,
        rendering: &RenderingProperties,
        is_for_nauo: bool,
    ) -> Result<Ref<PresentationStyleAssignment>> {
        Err(StepError::NotImplemented("STEPConstruct_Styles::MakeColorPSA"))
    }

    /// `GetColorPSA`: the style that was made for this colour before, or a new one.
    pub fn color_psa(
        &mut self,
        model: &mut StepModel,
        item: Handle<RepresentationItem>,
        color: Ref<Colour>,
    ) -> Result<Ref<PresentationStyleAssignment>> {
        if let Some(&psa) = self.of_color.get(&color) {
            return Ok(psa);
        }
        let psa = self.make_color_psa(model, item, Some(color), Some(color), &RenderingProperties::default(), false)?;
        self.of_color.insert(color, psa);
        Ok(psa)
    }

    /// The colours of a style. `None`: it has none.
    /// `STEPConstruct_Styles::GetColors`.
    pub fn colors(&self, model: &StepModel, style: Ref<StyledItem>) -> Result<Option<StyleColours>> {
        Err(StepError::NotImplemented("STEPConstruct_Styles::GetColors"))
    }

    /// `EncodeColor`: always a new entity.
    pub fn encode_color(model: &mut StepModel, color: Color) -> Ref<Colour> {
        match NAMED.iter().find(|n| n.1 == color) {
            Some((name, _)) => predefined(model, name),
            None => rgb(model, color.to_srgb()),
        }
    }

    /// `EncodeColor` with the entities that are there already.
    pub fn encode_color_once(model: &mut StepModel, color: Color, there: &mut ColorMap) -> Ref<Colour> {
        match NAMED.iter().find(|n| n.1 == color) {
            Some((name, _)) => *there.named.entry(name).or_insert_with(|| predefined(model, name)),
            None => {
                let c = color.to_srgb();
                *there.others.entry(c.map(f64::to_bits)).or_insert_with(|| rgb(model, c))
            }
        }
    }

    /// `DecodeColor`. `None`: a colour of another kind, or a name that is not known.
    pub fn decode_color(model: &StepModel, color: Handle<Colour>) -> Result<Option<Color>> {
        let color = color.or_null("a colour")?;
        if let Some(c) = model.get::<ColourRgb>(color) {
            // Some files count up to 255.
            let largest = c.red.max(c.green).max(c.blue);
            let scale = if largest > 1. { largest } else { 1. };
            return Color::from_srgb([c.red / scale, c.green / scale, c.blue / scale]).map(Some);
        }
        let Some(c) = model.get::<PreDefinedColour>(color) else { return Ok(None) };
        let name = c.name.as_deref().or_null("the name of a colour")?;
        Ok(NAMED.iter().find(|n| n.0 == name).map(|n| n.1))
    }
}

fn predefined(model: &mut StepModel, name: &str) -> Ref<Colour> {
    let base = PreDefinedColour { name: text(name), ..Default::default() };
    model.make(DraughtingPreDefinedColour { base }).into()
}

fn rgb(model: &mut StepModel, [red, green, blue]: [f64; 3]) -> Ref<Colour> {
    let base = ColourSpecification { name: text(""), ..Default::default() };
    model.make(ColourRgb { base, red, green, blue }).into()
}

/// `false`: the style is of another kind.
/// `STEPConstruct_Styles.cxx ProcessAsSurfaceStyleRendering`.
fn process_as_surface_style_rendering(
    model: &StepModel,
    style: SurfaceStyleElementSelect,
    rendering: &mut RenderingProperties,
) -> Result<bool> {
    Err(StepError::NotImplemented("STEPConstruct_Styles.cxx ProcessAsSurfaceStyleRendering"))
}

/// `STEPConstruct_Styles.cxx ProcessAsSurfaceStyleBoundary`.
fn process_as_surface_style_boundary(
    model: &StepModel,
    style: SurfaceStyleElementSelect,
    boundary: &mut Handle<Colour>,
) -> Result<bool> {
    Err(StepError::NotImplemented("STEPConstruct_Styles.cxx ProcessAsSurfaceStyleBoundary"))
}

/// `STEPConstruct_Styles.cxx ProcessAsSurfaceStyleFillArea`.
fn process_as_surface_style_fill_area(
    model: &StepModel,
    style: SurfaceStyleElementSelect,
    side: SurfaceSide,
    surface: &mut Handle<Colour>,
) -> Result<bool> {
    Err(StepError::NotImplemented("STEPConstruct_Styles.cxx ProcessAsSurfaceStyleFillArea"))
}

/// `STEPConstruct_Styles.cxx ProcessAsSurfaceStyleUsage`.
fn process_as_surface_style_usage(
    model: &StepModel,
    style: PresentationStyleSelect,
    surface: &mut Handle<Colour>,
    boundary: &mut Handle<Colour>,
    rendering: &mut RenderingProperties,
) -> Result<bool> {
    Err(StepError::NotImplemented("STEPConstruct_Styles.cxx ProcessAsSurfaceStyleUsage"))
}

/// `STEPConstruct_Styles.cxx ProcessAsCurveStyle`.
fn process_as_curve_style(model: &StepModel, style: PresentationStyleSelect, curve: &mut Handle<Colour>) -> Result<bool> {
    Err(StepError::NotImplemented("STEPConstruct_Styles.cxx ProcessAsCurveStyle"))
}
