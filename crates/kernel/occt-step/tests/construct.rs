// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What `step_construct` makes of a product, a link in an assembly, units, colours and the header: the same text as from
//! OCCT (`oracle/step_construct.cpp`).

use occt_step::api_header_section::make_header;
use occt_step::destep::{LengthUnit, Parameters, StepSchema};
use occt_step::entities::step_repr::Representation;
use occt_step::entities::step_shape::ShapeRepresentation;
use occt_step::entities::text;
use occt_step::step_caf_control::Color;
use occt_step::step_construct::{Assembly, ContextTool, Part, Placing, RenderingProperties, UnitContext};
use occt_step::step_data::{StepFactors, StepModel, StepWriter};
use occt_step::{OrNull, Result};
use occt_testkit::golden;

fn file(schema: i64, unit: i64) -> Result<String> {
    let write_schema = match schema {
        1 => StepSchema::Ap214Cd,
        2 => StepSchema::Ap214Dis,
        4 => StepSchema::Ap214Is,
        _ => StepSchema::Ap242Dis,
    };
    let write_unit = match unit {
        1 => LengthUnit::Inch,
        2 => LengthUnit::Millimeter,
        4 => LengthUnit::Foot,
        5 => LengthUnit::Mile,
        6 => LengthUnit::Meter,
        7 => LengthUnit::Kilometer,
        8 => LengthUnit::Mil,
        9 => LengthUnit::Micron,
        10 => LengthUnit::Centimeter,
        _ => LengthUnit::Microinch,
    };
    let mut model = StepModel::new(Parameters { write_schema, write_unit, ..Parameters::default() });
    let model = &mut model;
    make_header(model, "2026-12-25T12:00:00");

    let mut context = ContextTool::new(model);
    context.add_apd(model, false);
    model.add_with_refs(context.apd);
    let application = model[context.apd.or_null("the protocol")?].application;
    let mut factors = StepFactors::default();
    factors.initialize(if unit == 2 { 1. } else { 25.4 }, 1., 1.);
    let units = UnitContext::make(model, 1e-7 * unit as f64, &factors);

    context.set_level(2);
    context.next_index();
    let mut parts = [Part::default(); 2];
    for (part, name) in parts.iter_mut().zip([context.product_name(), "other".to_string()]) {
        let base = Representation { name: text("rep"), items: Vec::new(), context_of_items: Some(units.into()) };
        let sr = model.make(ShapeRepresentation { base });
        *part = Part::make_sdr(model, sr, text(name), application);
        context.roots_for_part(part)?.into_iter().for_each(|r| model.add_with_refs(r));
    }
    let sdr = |p: &Part| p.sdr.or_null("the representation");
    let mut link = Assembly::new(sdr(&parts[0])?, sdr(&parts[1])?, Placing::Axes(None, None));
    link.make_relationship(model, context.next_link())?;
    assert!(link.nauo(model).is_some());
    context.roots_for_assembly_link(&link)?.into_iter().for_each(|r| model.add_with_refs(r));

    for k in 0..=8_i64 {
        let near = unit as f64 * 1e-5;
        let bit = |b: i64| if k & b != 0 { 1. } else { 0. };
        let r = if k & 1 != 0 { 1. - near } else { near };
        let b = if k == 8 { 0.1 * schema as f64 } else { bit(4) };
        let color = Color::rgb(r as f32, bit(2) as f32, b as f32);
        let mut p = RenderingProperties::from_color(color, 0.125 * k as f64);
        p.ambient_reflectance = (k % 4 > 0).then_some(0.25);
        p.diffuse_reflectance = (k % 4 > 1).then_some(0.5);
        if k % 4 == 3 {
            p.specular_reflectance = Some(0.75);
            p.specular_exponent = Some(32.);
            p.specular_colour = Some(Color::from_srgb([0.5, 0.25, 0.1])?);
        }
        let made = p.create(model, None);
        model.add_with_refs(made);
        let again = RenderingProperties::from_step(model, made.or_null("the style")?)?.create(model, None);
        model.add_with_refs(again);
    }
    let mut writer = StepWriter::new(model);
    writer.send_model()?;
    Ok(String::from_utf8_lossy(&writer.finish().0).into_owned())
}

#[test]
fn same_text_as_occt() {
    for case in golden("step_construct") {
        let (schema, unit) = (case["schema"].as_i64().unwrap(), case["unit"].as_i64().unwrap());
        let rust = file(schema, unit).unwrap();
        let occt = case["output"].as_str().unwrap();
        let line = rust.lines().zip(occt.lines()).find(|(a, b)| a != b);
        assert!(rust == occt, "schema {schema}, unit {unit}: {line:?}");
    }
}
