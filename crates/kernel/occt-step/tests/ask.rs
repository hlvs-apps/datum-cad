// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What `step_construct` finds in files, odd ones too, and what a reference to other files adds to them: the same as OCCT
//! (`oracle/step_ask.cpp`).

use occt_step::destep::Parameters;
use occt_step::entities::step_basic::ProductDefinition;
use occt_step::entities::step_repr::RepresentationContext;
use occt_step::entities::step_shape::ShapeDefinitionRepresentation;
use occt_step::entities::step_visual::Colour;
use occt_step::entities::ToAny;
use occt_step::step_construct::{ExternRefs, Styles, UnitContext, ValidationProps};
use occt_step::step_control::WorkSession;
use occt_step::step_data::{StepFactors, StepModel, StepWriter};
use occt_step::step_file::step_file_read;
use occt_step::{Result, StepError};
use occt_testkit::golden;
use serde_json::{json, Map, Value};

fn session(input: &str) -> Result<WorkSession> {
    let mut model = StepModel::new(Parameters::from_static());
    step_file_read(input.chars().map(|c| c as u8).collect(), &mut model)?;
    let mut ws = WorkSession::of_model(model);
    ws.loaded_file = "main.stp".into();
    Ok(ws)
}

/// A string as the characters of its bytes.
fn bytes(text: &str) -> Value {
    text.bytes().map(char::from).collect::<String>().into()
}

fn number(x: f64) -> Value {
    if x.is_infinite() {
        return if x > 0. { "inf" } else { "-inf" }.into();
    }
    json!(x)
}

fn found(ws: &mut WorkSession) -> Map<String, Value> {
    let factors = StepFactors { cascade_unit: 1., ..StepFactors::default() };
    let mut out = Map::new();
    let model = &ws.model;
    let nb = |r: &dyn Fn() -> Option<occt_step::entities::Ref>| json!(model.number(r()));

    let mut units = Vec::new();
    for context in model.entities_of::<RepresentationContext>() {
        let Some(of) = UnitContext::units(model, Some(context)) else { continue };
        let mut u = UnitContext::default();
        let row = (|| -> Result<Value> {
            let s1 = u.compute_factors(model, Some(of), &factors)?;
            let tolerances = UnitContext::uncertainties(model, Some(context));
            let s2 = tolerances.map_or(0, |t| u.compute_tolerance(model, Some(t)));
            let done = [u.length_done, u.plane_angle_done, u.solid_angle_done, u.area_done, u.volume_done];
            let done: u32 = done.iter().enumerate().map(|(i, &d)| u32::from(d) << i).sum();
            let factors = [u.length_factor, u.plane_angle_factor, u.solid_angle_factor, u.area_factor, u.volume_factor];
            let mut row = vec![json!(model.number(context)), json!(s1), json!(s2)];
            row.extend(factors.map(number));
            row.extend([if u.has_uncertainty { number(u.uncertainty) } else { Value::Null }, json!(done)]);
            Ok(row.into())
        })();
        units.push(row.unwrap_or_else(|e| e.to_string().into()));
    }
    out.insert("units".into(), units.into());

    let colours = model.entities_of::<Colour>().map(|c| {
        let color = match Styles::decode_color(model, Some(c)) {
            Ok(Some(c)) => json!([c.r, c.g, c.b]),
            Ok(None) => Value::Null,
            Err(StepError::Raised(_)) => "raised".into(),
            Err(e) => e.to_string().into(),
        };
        json!([model.number(c), color])
    });
    out.insert("colours".into(), colours.collect());

    let mut styles = Styles::default();
    out.insert("any".into(), styles.load_styles(model).into());
    out.insert("roots".into(), styles.root_styles().iter().map(|&s| json!(model.number(s))).collect());
    let rows = styles.styles().iter().map(|&s| match Styles::colors(model, s) {
        Ok(c) => {
            let color = c.rendering.rgba();
            json!([
                model.number(s),
                c.is_any(),
                c.is_component,
                nb(&|| c.surface.to_any()),
                nb(&|| c.boundary.to_any()),
                nb(&|| c.curve.to_any()),
                c.rendering.is_defined,
                [color.rgb.r, color.rgb.g, color.rgb.b, color.alpha]
            ])
        }
        Err(StepError::Raised(_)) => json!([model.number(s), "raised"]),
        Err(e) => e.to_string().into(),
    });
    out.insert("styles".into(), rows.collect());
    let hidden = Styles::load_invis_styles(model);
    out.insert("hidden".into(), hidden.iter().map(|&s| json!(model.number(s))).collect());

    let props = ValidationProps::load_props(model).into_iter().map(|pdr| {
        let pd = model.cast(model[pdr].definition);
        let of_product = pd.and_then(|p| ValidationProps::prop_pd(ws, p));
        let of_link = pd.and_then(|p| ValidationProps::prop_nauo(ws, p));
        let representation = model[pdr].used_representation.map(|r| &model[r]);
        let items = representation.into_iter().flat_map(|r| r.items.iter().flatten().map(|&i| (i, r.context_of_items)));
        let items = items.map(|(item, context)| -> Result<Value> {
            if let Some((value, is_area)) = ValidationProps::prop_real(model, item, &factors)? {
                return Ok(json!([number(value), is_area]));
            }
            let point = ValidationProps::prop_pnt(model, item, context, &factors)?;
            Ok(point.map_or(Value::Null, |p| json!([p.x(), p.y(), p.z()])))
        });
        let items: Value = items.map(|v| v.unwrap_or_else(|e| e.to_string().into())).collect();
        json!([model.number(pdr), model.number(of_product), model.number(of_link), items])
    });
    out.insert("props".into(), props.collect());

    let users = model.entities_of::<ProductDefinition>().map(|pd| {
        let all = ws.tp.graph.typed_sharings::<ShapeDefinitionRepresentation>(model, pd);
        let all = all.map_or_else(|e| e.to_string().into(), |a| a.iter().map(|&s| json!(model.number(s))).collect::<Value>());
        json!([model.number(pd), all])
    });
    out.insert("users".into(), users.collect());

    let mut refs = ExternRefs::default();
    refs.load(ws);
    let rows: Value = (0..refs.refs.len())
        .map(|i| {
            let name = refs.file_name(ws, i, &mut |_| false);
            let model = &ws.model;
            let format = refs.format(model, i).map_or(Value::Null, bytes);
            json!([bytes(&name), model.number(refs.prod_def(i)), model.number(refs.doc_file(i)), format])
        })
        .collect();
    out.insert("refs".into(), rows);
    out
}

fn written(ws: &mut WorkSession, ap203: bool) -> Result<String> {
    let products: Vec<_> = ws.model.entities_of::<ProductDefinition>().take(3).collect();
    let mut refs = ExternRefs::default();
    for (i, pd) in products.into_iter().enumerate() {
        let format = match (ap203, i) {
            (true, _) => "STEP AP203",
            (false, 1) => "",
            (false, _) => "STEP AP214",
        };
        refs.add(ws, &format!("part {i}.stp"), pd, format);
    }
    refs.write(&mut ws.model, ap203);
    let mut writer = StepWriter::new(&ws.model);
    writer.send_model()?;
    Ok(writer.finish().0.into_iter().map(char::from).collect())
}

fn same(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(a), Value::Number(b)) => a.as_f64() == b.as_f64(),
        (Value::Array(a), Value::Array(b)) => a.len() == b.len() && a.iter().zip(b).all(|(a, b)| same(a, b)),
        _ => a == b,
    }
}

fn compare(name: &str) {
    let mut wrong: Vec<String> = Vec::new();
    let mut nb = 0;
    for (i, case) in golden(name).iter().enumerate() {
        let input = case["input"].as_str().unwrap();
        if let Some(occt) = case["found"].as_object() {
            let rust = found(&mut session(input).unwrap());
            for (what, occt) in occt {
                nb += 1;
                if !same(&rust[what], occt) {
                    let row = match (&rust[what], occt) {
                        (Value::Array(a), Value::Array(b)) => {
                            let first = a.iter().zip(b).find(|(a, b)| !same(a, b));
                            format!("{} and {} rows, {first:?}", a.len(), b.len())
                        }
                        (a, b) => format!("{a} instead of {b}"),
                    };
                    wrong.push(format!("case {i}, {what}: {row}"));
                }
            }
        }
        for (ap203, occt) in [(false, &case["written"][0]), (true, &case["written"][1])] {
            let Some(occt) = occt.as_str() else { continue };
            nb += 1;
            let rust = written(&mut session(input).unwrap(), ap203).unwrap();
            if rust != occt {
                let line = rust.lines().zip(occt.lines()).find(|(a, b)| a != b);
                wrong.push(format!("case {i}, written, AP203 {ap203}: {line:?}"));
            }
        }
    }
    assert!(wrong.is_empty(), "{} of {nb} differ: {:#?}", wrong.len(), &wrong[..wrong.len().min(20)]);
}

#[test]
fn same_as_occt() {
    compare("step_ask");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_as_occt_for_many_files() {
    compare("step_ask_all");
}
