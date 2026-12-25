// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the table of the entities cannot say: the `RWStep*` functions, or single parameters of them, that are like no other.

use super::step_basic::{ProductDefinitionOrReference, UncertaintyMeasureWithUnit};
use super::step_geom::{CartesianPoint, Direction, PcurveOrSurface};
use super::step_repr::{CharacterizedDefinition, DescriptiveRepresentationItem, ProductDefinitionShape, RepresentationItem};
use super::step_shape::{ShapeDimensionRepresentation, ToleranceValue};
use super::step_visual::{CoordinatesList, NullStyle, PresentationStyleSelect, ShadingSurfaceMethod, StyledItem};
use super::{Any, BoxCharacteristic, Coords, DirectionCount, EnumText, Handle, Ref, SelectType, Shared, Text, ToAny};
use crate::error::Result;
use crate::step_data::{MemberClass, ParamType, ReadCx, SelectMember, StepWriter};

/// Up to three numbers. More of them give `warning`.
fn read_coords(cx: &mut ReadCx, sub: i32, name: &str, warning: &str) -> Coords {
    let nb = cx.data.nb_params(sub);
    if nb > 3 {
        cx.check.add_warning(warning);
    }
    let mut xyz = [0.; 3];
    for (i, x) in (1..=nb.min(3)).zip(&mut xyz) {
        *x = cx.read_real(sub, i, name);
    }
    if nb >= 3 {
        Coords::new3d(xyz[0], xyz[1], xyz[2])
    } else {
        Coords::new2d(xyz[0], xyz[1])
    }
}

pub(super) fn read_cartesian_point(e: &mut CartesianPoint, cx: &mut ReadCx, num: i32) {
    if !cx.check_nb_params(num, 2, "cartesian_point") {
        return;
    }
    e.name = cx.read_string(num, 1, "name");
    if e.name.is_none() {
        cx.check.mend("Set to empty string");
        e.name = Some("".into());
    }
    let sub = cx.read_sub_list(num, 2, "coordinates");
    e.coordinates = sub.map_or(Coords::new2d(0., 0.), |sub| read_coords(cx, sub, "coordinates", "More than 3 coordinates, ignored"));
}

pub(super) fn read_direction(e: &mut Direction, cx: &mut ReadCx, num: i32) {
    if !cx.check_nb_params(num, 2, "direction") {
        return;
    }
    e.name = cx.read_string(num, 1, "name");
    let sub = cx.read_sub_list(num, 2, "direction_ratios");
    let more = "More than 3 direction ratios, ignored";
    e.direction_ratios = sub.map_or(Coords::new2d(0., 0.), |sub| read_coords(cx, sub, "direction_ratios", more));
}

pub(super) fn read_coordinates_list(e: &mut CoordinatesList, cx: &mut ReadCx, num: i32) {
    if !cx.check_nb_params(num, 3, "coordinate list") {
        return;
    }
    e.name = cx.read_string(num, 1, "name");
    cx.read_integer(num, 2, "number_points");
    e.points = cx.read_list(num, 3, "items", |cx, num, i| {
        let sub = cx.read_sub_list(num, i, "coordinates");
        sub.map_or([0.; 3], |sub| read_coords(cx, sub, "coordinates", "More than 3 coordinates, ignored").xyz)
    });
}

pub(super) fn write_coordinates_list(e: &CoordinatesList, w: &mut StepWriter) -> Result<()> {
    w.send_text(&e.name);
    w.send_integer(e.points.len() as i32);
    w.open_sub();
    for p in &e.points {
        w.open_sub();
        p.iter().for_each(|&x| w.send_real(x));
        w.close_sub();
    }
    w.close_sub();
    Ok(())
}

/// Takes a record of several types, too, if they are in order: the measure and its unit, then the name.
pub(super) fn read_uncertainty_measure_with_unit(e: &mut UncertaintyMeasureWithUnit, cx: &mut ReadCx, num: i32) {
    if cx.data.is_complex(num) {
        cx.check.add_warning("Complex Type not allowed, only suitable values are read");
        let num = cx.data.next_for_complex(num);
        if !cx.check_nb_params(num, 2, "measure_with_unit") {
            return;
        }
        e.value_component = cx.read_measure(num, 1, "value_component");
        e.unit_component = cx.read_select(num, 2, "unit_component");
        let num = cx.data.next_for_complex(num);
        if !cx.check_nb_params(num, 2, "uncertainty_measure_with_unit") {
            return;
        }
        e.name = cx.read_string(num, 1, "name");
        if cx.data.is_param_defined(num, 2) {
            e.description = cx.read_string(num, 2, "description");
        }
        return;
    }
    if !cx.check_nb_params(num, 4, "uncertainty_measure_with_unit") {
        return;
    }
    e.value_component = cx.read_measure(num, 1, "value_component");
    e.unit_component = cx.read_select(num, 2, "unit_component");
    e.name = cx.read_string(num, 3, "name");
    e.description = cx.read_string(num, 4, "description");
}

/// Some files leave the description out.
pub(super) fn read_descriptive_representation_item(e: &mut DescriptiveRepresentationItem, cx: &mut ReadCx, num: i32) {
    if !(1..=2).contains(&cx.data.nb_params(num)) {
        cx.check.add_fail("Count of Parameters is not 1 or 2 for descriptive_representation_item");
        return;
    }
    e.name = cx.read_string(num, 1, "name");
    e.description = cx.read_string(num, 2, "description");
}

/// Its items are either all representation items or all of what AP242 takes; the first one decides.
pub(super) fn read_shape_dimension_representation(e: &mut ShapeDimensionRepresentation, cx: &mut ReadCx, num: i32) {
    if !cx.check_nb_params(num, 3, "shape_dimension_representation") {
        return;
    }
    e.name = cx.read_string(num, 1, "representation.name");
    let items = "representation.items";
    if let Some(sub) = cx.read_sub_list(num, 2, items) {
        let all = 1..=cx.data.nb_params(sub);
        if cx.read_entity::<RepresentationItem>(sub, 1, items).is_some() {
            e.items = all.map(|i| cx.read_entity(sub, i, items)).collect();
        } else {
            e.items_ap242 = all.map(|i| cx.read_select(sub, i, items)).collect();
        }
    }
    e.context_of_items = cx.read_entity(num, 3, "representation.context_of_items");
}

pub(super) fn write_shape_dimension_representation(e: &ShapeDimensionRepresentation, w: &mut StepWriter) -> Result<()> {
    w.send_text(&e.name);
    w.open_sub();
    if e.items_ap242.is_empty() {
        e.items.iter().for_each(|x| w.send_handle(x.to_any()));
    } else {
        e.items_ap242.iter().for_each(|x| w.send_handle(x.to_any()));
    }
    w.close_sub();
    w.send_handle(e.context_of_items.to_any());
    Ok(())
}

pub(super) fn share_shape_dimension_representation(e: &ShapeDimensionRepresentation, list: &mut Vec<Ref<Any>>) {
    if e.items_ap242.is_empty() {
        e.items.share(list);
    } else {
        e.items_ap242.share(list);
    }
    e.context_of_items.share(list);
}

/// Its bounds may be of classes that are not known here, which is no fail.
pub(super) fn read_tolerance_value(e: &mut ToleranceValue, cx: &mut ReadCx, num: i32) {
    if !cx.check_nb_params(num, 2, "tolerance_value") {
        return;
    }
    e.lower_bound = cx.read_any_entity(num, 1, "lower_bound");
    e.upper_bound = cx.read_any_entity(num, 2, "upper_bound");
    if e.lower_bound.is_some() && e.upper_bound.is_some() {
        cx.check.clear_fails();
    }
}

// ---- single parameters ----

/// `StepVisual_StyledItem::Init`. `Item()` only gives back representation items, so nothing else is written; everything a
/// style may be put on is in `item_ap242`.
pub(super) fn fill_styled_item(e: &mut StyledItem, cx: &mut ReadCx, num: i32, nump: i32, name: &str) {
    e.item_ap242 = cx.read_any_entity(num, nump, name);
    e.item = cx.model.cast(e.item_ap242);
}

/// The curves of a seam: not twice the same.
pub(super) fn read_seam_geometry(cx: &mut ReadCx, num: i32, nump: i32, name: &str) -> Vec<PcurveOrSurface> {
    let mut first = None;
    // An item that cannot be read leaves the one before it in its place where the two are compared.
    let mut last = PcurveOrSurface::default();
    let Some(sub) = cx.read_sub_list(num, nump, name) else { return Vec::new() };
    let mut out = Vec::new();
    for i in 1..=cx.data.nb_params(sub) {
        let item: PcurveOrSurface = cx.read_select(sub, i, name);
        if !item.is_null() {
            last = item;
        }
        out.push(item);
        if i == 1 {
            first = last.value();
        } else if first == last.value() {
            cx.check.add_fail("Seam Curve with twice the same geom");
        }
    }
    out
}

/// A product definition, or the shape of one, which some systems write there.
pub(super) fn read_relating_product_definition(cx: &mut ReadCx, num: i32, nump: i32, name: &str) -> ProductDefinitionOrReference {
    let mut found: ProductDefinitionOrReference = cx.read_select(num, nump, name);
    if found.is_null() {
        let shape: Handle<ProductDefinitionShape> = cx.read_entity(num, nump, &format!("{name}_shape"));
        if let Some(shape) = shape {
            // Read already only if it stands before this one in the file, as in OCCT.
            let CharacterizedDefinition(definition) = cx.model[shape].definition;
            found = cx.model.cast::<super::step_basic::ProductDefinition>(definition).into();
        }
    }
    found
}

/// OCCT compares the wrong way round here: all but `.CONSTANT_SHADING.` becomes constant shading, and that colour shading.
pub(super) fn read_shading_method(cx: &mut ReadCx, num: i32, nump: i32, name: &str) -> ShadingSurfaceMethod {
    if cx.data.param_type(num, nump) != ParamType::Enum {
        cx.check.add_fail(format!("Parameter #{nump} ({name}) is not enumeration"));
        return ShadingSurfaceMethod::NormalShading;
    }
    if cx.data.param_value(num, nump) == ShadingSurfaceMethod::ConstantShading.text().as_bytes() {
        ShadingSurfaceMethod::ColourShading
    } else {
        ShadingSurfaceMethod::ConstantShading
    }
}

/// Styles, or `NULL_STYLE(.NULL.)`.
pub(super) fn read_presentation_styles(cx: &mut ReadCx, num: i32, nump: i32, name: &str) -> Vec<PresentationStyleSelect> {
    let Some(sub) = cx.read_sub_list(num, nump, name) else { return Vec::new() };
    let mut last = PresentationStyleSelect::default();
    let mut out = Vec::new();
    for i in 1..=cx.data.nb_params(sub) {
        if cx.data.param_type(sub, i) == ParamType::Ident {
            let style: PresentationStyleSelect = cx.read_select(sub, i, name);
            if !style.is_null() {
                last = style;
            }
        } else {
            let mut null = SelectMember::new(MemberClass::NullStyle);
            if let Some(m) = cx.read_member(sub, i).filter(ReadCx::has_value) {
                null.set_enum_text(m.enum_text());
            }
            last = cx.model.make(null).into();
        }
        out.push(last);
    }
    out
}

pub(super) fn write_presentation_styles(styles: &[PresentationStyleSelect], w: &mut StepWriter) {
    w.open_sub();
    for s in styles {
        if w.model().member(*s).is_some_and(|m| m.member_class() == MemberClass::NullStyle) {
            w.open_typed_sub("NULL_STYLE");
            w.send_enum(NullStyle::Null.text());
            w.close_sub();
        } else {
            w.send_handle(s.value());
        }
    }
    w.close_sub();
}

pub(super) fn read_direction_counts(cx: &mut ReadCx, num: i32, nump: i32, name: &str) -> Vec<DirectionCount> {
    let Some(sub) = cx.read_sub_list(num, nump, name) else { return Vec::new() };
    let mut out = Vec::new();
    for i in 1..=cx.data.nb_params(sub) {
        let Some((record, kind)) = cx.read_typed_param(sub, i, "direction_count") else {
            cx.check.add_fail(format!("Parameter #{nump} ({name}) item is not TYPED"));
            continue;
        };
        let fails = cx.check.nb_fails();
        let count = cx.read_integer(record, 1, name);
        if cx.check.nb_fails() > fails {
            cx.check.add_fail(format!("Parameter #{nump} ({name}) item is not an INTEGER"));
            continue;
        }
        match kind.as_str() {
            "U_DIRECTION_COUNT" => out.push(DirectionCount::U(count)),
            "V_DIRECTION_COUNT" => out.push(DirectionCount::V(count)),
            _ => cx.check.add_fail(format!("Parameter #{nump} ({name}) item has illegal TYPE")),
        }
    }
    out
}

pub(super) fn read_box_characteristics(cx: &mut ReadCx, num: i32, nump: i32, name: &str) -> Vec<BoxCharacteristic> {
    let sub = cx.data.sub_list_number(num, nump);
    if sub == 0 {
        cx.check.add_fail(format!("Parameter #{nump} ({name}) is not a LIST"));
    }
    let mut out = Vec::new();
    for i in 1..=cx.data.nb_params(sub) {
        let Some((record, kind)) = cx.read_typed_param(sub, i, name) else {
            cx.check.add_fail(format!("Parameter #{nump} ({name}) item is not TYPED"));
            continue;
        };
        let fails = cx.check.nb_fails();
        let value = cx.read_real(record, 1, name);
        if cx.check.nb_fails() > fails {
            cx.check.add_fail(format!("Parameter #{nump} ({name}) item is not a REAL"));
            continue;
        }
        match kind.as_str() {
            "BOX_HEIGHT" => out.push(BoxCharacteristic::Height(value)),
            "BOX_WIDTH" => out.push(BoxCharacteristic::Width(value)),
            "BOX_SLANT_ANGLE" => out.push(BoxCharacteristic::SlantAngle(value)),
            "BOX_ROTATE_ANGLE" => out.push(BoxCharacteristic::RotateAngle(value)),
            _ => cx.check.add_fail(format!("Parameter #{nump} ({name}) item has illegal TYPE")),
        }
    }
    out
}

/// OCCT sends the array itself where it should send what is in it, and finds no entity of that name.
pub(super) fn write_unknown_reference<T>(_: &[T], w: &mut StepWriter) {
    w.unknown_reference();
}

/// The curves of a tessellated curve set, by the numbers of their points. One that is no list is left out.
pub(super) fn read_curves(cx: &mut ReadCx, num: i32, nump: i32, name: &str) -> Vec<Vec<i32>> {
    let Some(sub) = cx.read_sub_list(num, nump, name) else { return Vec::new() };
    let mut out = Vec::new();
    for i in 1..=cx.data.nb_params(sub) {
        if let Some(curve) = cx.read_sub_list(sub, i, "number_coordinates") {
            out.push((1..=cx.data.nb_params(curve)).map(|j| cx.read_integer(curve, j, "coordinates")).collect());
        }
    }
    out
}

/// A name that is there, for the messages of those who look for one.
pub fn text_or_empty(text: &Text) -> &str {
    text.as_deref().unwrap_or("")
}

/// The dimensions of a unit of the SI: `StepBasic_SiUnit::Dimensions()` gives back a null handle, whatever was set.
pub(super) fn write_null_reference<T>(_: &T, w: &mut StepWriter) {
    w.send_handle(None);
}

/// A handle that is `*` in the file, and stays null.
pub(super) fn read_derived<T>(cx: &mut ReadCx, num: i32, nump: i32, name: &str) -> Handle<T> {
    cx.check_derived(num, nump, name);
    None
}
