// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_Styles`: which shape has which colour, in the entities of a file.

use std::collections::{BTreeMap, BTreeSet};

use super::RenderingProperties;
use crate::api_header_section::add_schema_identifier;
use crate::destep::StepSchema;
use crate::entities::step_basic::SizeSelect;
use crate::entities::step_geom::GeometricRepresentationItem;
use crate::entities::step_repr::{
    ItemDefinedTransformation, ProductDefinitionShape, PropertyDefinitionRepresentation, Representation, RepresentationContext,
    RepresentationItem, RepresentationRelationshipWithTransformation, RepresentedDefinition,
};
use crate::entities::step_shape::{ContextDependentShapeRepresentation, ShapeDefinitionRepresentation, ShapeRepresentation};
use crate::entities::step_visual::*;
use crate::entities::{text, EntityClass, Handle, Ref, ToAny};
use crate::error::{OrNull, Result};
use crate::step_caf_control::Color;
use crate::step_control::WorkSession;
use crate::step_data::{MemberClass, SelectMember, StepModel};
use occt_topo::Shape;

/// The entities of colours that were written already: `DPDCs` and `ColRGBs`.
#[derive(Clone, Debug, Default)]
pub struct ColorMap {
    named: BTreeMap<&'static str, Ref<Colour>>,
    others: BTreeMap<[u64; 3], Ref<Colour>>,
}

/// What `GetColors` finds. In C++ these are out parameters, and [`StyleColours::is_any`] is what it gives back.
#[derive(Clone, Copy, Debug, Default)]
pub struct StyleColours {
    pub surface: Handle<Colour>,
    pub boundary: Handle<Colour>,
    pub curve: Handle<Colour>,
    pub rendering: RenderingProperties,
    /// The style is for a component of an assembly, not for a shape.
    pub is_component: bool,
}

impl StyleColours {
    pub fn is_any(&self) -> bool {
        self.surface.is_some() || self.boundary.is_some() || self.curve.is_some() || self.rendering.is_defined
    }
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
    /// `myPSA`: what [`Styles::add_for_item`] got.
    assignments: Vec<Ref<PresentationStyleAssignment>>,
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
        self.assignments.clear();
    }

    /// `AddStyle(style)`.
    pub fn add(&mut self, style: Ref<StyledItem>) {
        self.styles.add(style);
    }

    /// `AddStyle` for an item. `over`: the style that it overrides.
    pub fn add_for_item(
        &mut self,
        model: &mut StepModel,
        item: Ref<RepresentationItem>,
        psa: Ref<PresentationStyleAssignment>,
        over: Handle<StyledItem>,
    ) -> Ref<StyledItem> {
        let base = |name| StyledItem {
            base: RepresentationItem { name: text(name) },
            styles: vec![Some(psa)],
            item: Some(item),
            item_ap242: item.to_any(),
        };
        let style = match over {
            None => model.make(base("color")),
            Some(_) => model.make(OverRidingStyledItem { base: base("overriding color"), over_ridden_style: over }).into(),
        };
        self.styles.add(style);
        self.assignments.push(psa);
        style
    }

    /// `AddStyle` for the item that was written for a shape. `None`: there is none.
    pub fn add_for_shape(
        &mut self,
        ws: &mut WorkSession,
        shape: &Shape,
        psa: Ref<PresentationStyleAssignment>,
        over: Handle<StyledItem>,
    ) -> Handle<StyledItem> {
        let item = super::find_entity(&ws.model, &ws.fp, shape)?;
        Some(self.add_for_item(&mut ws.model, item, psa, over))
    }

    /// `CreateMDGPR`: puts all styles into one representation, which the caller puts into the model. `None`: there are no
    /// styles.
    pub fn create_mdgpr(
        &mut self,
        model: &mut StepModel,
        context: Handle<RepresentationContext>,
    ) -> Handle<MechanicalDesignGeometricPresentationRepresentation> {
        if self.styles.list.is_empty() {
            return None;
        }
        let items = self.styles.list.iter().map(|&s| Some(s.into())).collect();
        let base = Representation { name: text(""), items, context_of_items: context };
        let representation = MechanicalDesignGeometricPresentationRepresentation { base: PresentationRepresentation { base } };
        let made = model.make(representation);
        if model.parameters.write_schema == StepSchema::Ap203 {
            add_schema_identifier(model, "SHAPE_APPEARANCE_LAYER_MIM");
        }
        Some(made)
    }

    /// `CreateNAUOSRD`: the representation for the styles of a component of an assembly, put into the model. `init_pds`: for
    /// another place in the tree than that of the component. `false`: the component has no transformation.
    pub fn create_nauo_srd(
        &mut self,
        model: &mut StepModel,
        context: Handle<RepresentationContext>,
        cdsr: Ref<ContextDependentShapeRepresentation>,
        init_pds: Handle<ProductDefinitionShape>,
    ) -> bool {
        let pds = init_pds.or(model[cdsr].represented_product_relation);
        let relation = model.get::<RepresentationRelationshipWithTransformation>(model[cdsr].representation_relation);
        let Some(operator) = relation.map(|r| r.transformation_operator) else { return false };
        // OCCT takes it for granted that this is no operator, which there is for a scaled or mirrored component.
        let item = match model.get::<ItemDefinedTransformation>(operator) {
            Some(t) => t.transform_item2,
            None => model.cast(operator),
        };
        let base = Representation { name: text(""), items: vec![item], context_of_items: context };
        let sr = model.make(ShapeRepresentation { base });
        for &psa in &self.assignments {
            if let Some(by_context) = model.cast::<PresentationStyleByContext>(psa) {
                model[by_context].style_context = StyleContextSelect(sr.to_any());
            }
        }
        let sdr = model.make(ShapeDefinitionRepresentation {
            base: PropertyDefinitionRepresentation {
                definition: RepresentedDefinition(pds.to_any()),
                used_representation: Some(sr.into()),
            },
        });
        model.add_with_refs(sdr);
        true
    }

    /// `FindContext`: the context of the representation in which a shape was written.
    pub fn find_context(ws: &WorkSession, shape: &Shape) -> Handle<RepresentationContext> {
        let model = &ws.model;
        if let Some(sr) = ws.fp.find_typed::<ShapeRepresentation>(model, shape) {
            return model[sr].context_of_items;
        }
        let item = ws.fp.find_typed::<GeometricRepresentationItem>(model, shape)?;
        ws.tp.graph.sharings_of::<ShapeRepresentation>(model, item).find_map(|sr| model[sr].context_of_items)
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

    /// `MakeColorPSA`. `None`: there is no colour.
    pub fn make_color_psa(
        model: &mut StepModel,
        surface: Handle<Colour>,
        curve: Handle<Colour>,
        rendering: &RenderingProperties,
        is_for_nauo: bool,
    ) -> Handle<PresentationStyleAssignment> {
        let mut styles = Vec::new();
        if surface.is_some() {
            let colour = model.make(FillAreaStyleColour { name: text(""), fill_colour: surface });
            let fill_styles = vec![FillStyleSelect(colour.to_any())];
            let fill_area = model.make(FillAreaStyle { name: text(""), fill_styles });
            let area = model.make(SurfaceStyleFillArea { fill_area: Some(fill_area) });
            let mut elements = vec![SurfaceStyleElementSelect(area.to_any())];
            if let Some(rendering) = rendering.create(model, surface) {
                elements.push(SurfaceStyleElementSelect(rendering.to_any()));
            }
            let style = model.make(SurfaceSideStyle { name: text(""), styles: elements });
            let usage = model.make(SurfaceStyleUsage { side: SurfaceSide::Both, style: Some(style) });
            styles.push(PresentationStyleSelect(usage.to_any()));
        }
        if curve.is_some() {
            let base = PreDefinedCurveFont { base: PreDefinedItem { name: text("continuous") } };
            let font = model.make(DraughtingPreDefinedCurveFont { base });
            let width = model.make(SelectMember::named_real(MemberClass::Measure, "POSITIVE_LENGTH_MEASURE", 0.1));
            let style = model.make(CurveStyle {
                name: text(""),
                curve_font: CurveStyleFontSelect(font.to_any()),
                curve_width: SizeSelect(width.to_any()),
                curve_colour: curve,
            });
            styles.push(PresentationStyleSelect(style.to_any()));
        }
        if styles.is_empty() {
            return None;
        }
        let base = PresentationStyleAssignment { styles };
        Some(if is_for_nauo {
            model.make(PresentationStyleByContext { base, ..Default::default() }).into()
        } else {
            model.make(base)
        })
    }

    /// `GetColorPSA`: the style that was made for this colour before, or a new one.
    pub fn color_psa(&mut self, model: &mut StepModel, color: Ref<Colour>) -> Handle<PresentationStyleAssignment> {
        if let Some(&psa) = self.of_color.get(&color) {
            return Some(psa);
        }
        let psa = Self::make_color_psa(model, Some(color), Some(color), &RenderingProperties::default(), false)?;
        self.of_color.insert(color, psa);
        Some(psa)
    }

    /// `GetColors`: the colours of a style.
    pub fn colors(model: &StepModel, style: Ref<StyledItem>) -> Result<StyleColours> {
        let mut found = StyleColours::default();
        for &psa in model[style].styles.iter().flatten() {
            found.is_component = true;
            for &select in &model[psa].styles {
                if !process_as_surface_style_usage(model, select, &mut found)? {
                    process_as_curve_style(model, select, &mut found.curve);
                }
            }
        }
        Ok(found)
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

/// `ProcessAsSurfaceStyleRendering`. `false`: the element is of another kind, as in the functions below.
fn process_as_surface_style_rendering(
    model: &StepModel,
    element: SurfaceStyleElementSelect,
    rendering: &mut RenderingProperties,
) -> Result<bool> {
    if !model.is_kind(element, SurfaceStyleRendering::CLASS) {
        return Ok(false);
    }
    let Some(style) = model.cast::<SurfaceStyleRenderingWithProperties>(element) else { return Ok(true) };
    *rendering = RenderingProperties::from_step(model, style)?;
    Ok(rendering.is_defined)
}

/// `ProcessAsSurfaceStyleBoundary`.
fn process_as_surface_style_boundary(
    model: &StepModel,
    element: SurfaceStyleElementSelect,
    boundary: &mut Handle<Colour>,
) -> bool {
    let Some(style) = model.get::<SurfaceStyleBoundary>(element) else { return false };
    if let Some(curve) = style.style_of_boundary {
        *boundary = model[curve].curve_colour;
    }
    true
}

/// `ProcessAsSurfaceStyleFillArea`. The colour of the back is only taken if there is no other one.
fn process_as_surface_style_fill_area(
    model: &StepModel,
    element: SurfaceStyleElementSelect,
    side: SurfaceSide,
    surface: &mut Handle<Colour>,
) -> bool {
    let Some(style) = model.get::<SurfaceStyleFillArea>(element) else { return false };
    let Some(area) = style.fill_area else { return true };
    for &fill in &model[area].fill_styles {
        if let Some(colour) = model.get::<FillAreaStyleColour>(fill) {
            if surface.is_none() || side != SurfaceSide::Negative {
                *surface = colour.fill_colour;
            }
        }
    }
    true
}

/// `ProcessAsSurfaceStyleUsage`.
fn process_as_surface_style_usage(model: &StepModel, select: PresentationStyleSelect, found: &mut StyleColours) -> Result<bool> {
    let Some(usage) = model.get::<SurfaceStyleUsage>(select) else { return Ok(false) };
    let Some(style) = usage.style else { return Ok(true) };
    for &element in &model[style].styles {
        if !process_as_surface_style_fill_area(model, element, usage.side, &mut found.surface)
            && !process_as_surface_style_boundary(model, element, &mut found.boundary)
        {
            process_as_surface_style_rendering(model, element, &mut found.rendering)?;
        }
    }
    Ok(true)
}

/// `ProcessAsCurveStyle`.
fn process_as_curve_style(model: &StepModel, select: PresentationStyleSelect, curve: &mut Handle<Colour>) -> bool {
    let Some(style) = model.get::<CurveStyle>(select) else { return false };
    *curve = style.curve_colour;
    true
}
