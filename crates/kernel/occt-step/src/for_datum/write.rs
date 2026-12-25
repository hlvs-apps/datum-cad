// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Writing: a shape, a shape with its tree of names, an assembly of parts. The same input gives the same bytes.

use occt_topo::topods::Iterator as Children;
use occt_topo::{Explorer, Location, Shape, ShapeEnum};

use super::copies::{collect_leaves, find_copies, Leaf};
use super::{instance_rigid_copies, StepShapes};
use crate::api_header_section::make_header;
use crate::destep::{Parameters, StepModelType};
use crate::entities::header_section::FileName;
use crate::entities::step_basic::Product;
use crate::entities::step_repr::NextAssemblyUsageOccurrence;
use crate::entities::text;
use crate::error::{Result, StepError};
use crate::step_caf_control::{Color, ColorRgba, ColorType, Document, Label, Writer};
use crate::step_construct::{find_entity_at, RenderingProperties, Styles};
use crate::step_control::{self, ReturnStatus, WorkSession};
use crate::step_data::{StepModel, StepWriter};

/// The time in every header: the bytes depend only on the model.
const TIME: &str = "1970-01-01T00:00:00";

/// `pin_step_header`: who wrote the file and when, always the same.
pub fn pin_step_header(model: &mut StepModel, name: &str) {
    make_header(model, TIME);
    if let Some(header) = model.header_entity::<FileName>() {
        let header = &mut model[header];
        header.name = text(name);
        header.time_stamp = text(TIME);
        for first in [&mut header.author, &mut header.organization] {
            if let Some(first) = first.first_mut() {
                *first = text("datum");
            }
        }
        header.originating_system = text("datum cad");
        header.authorisation = text("");
    }
}

/// The text of a model. Entities that are not as they should be are an error that names some of them.
fn text_of(model: &StepModel, failed: &str) -> Result<Vec<u8>> {
    let mut writer = StepWriter::new(model);
    writer.send_model()?;
    let (text, checks) = writer.finish();
    let mut seen: Vec<String> = Vec::new();
    for check in checks.values() {
        let entity = check.entity.map_or("?", |e| model.class_of(e).name());
        for fail in &check.fails {
            let what = format!("{entity}: {fail}");
            if seen.len() < 3 && !seen.contains(&what) {
                seen.push(what);
            }
        }
    }
    if !seen.is_empty() {
        return Err(StepError::raised(format!("{failed} ({})", seen.join("; "))));
    }
    Ok(text)
}

/// `write_step`: a shape as the text of a file. `file_name`: without its folder. The product is named after it.
pub fn write_step(shape: &Shape, file_name: &str) -> Result<Vec<u8>> {
    let shape = StepShapes::default().writable(&instance_rigid_copies(shape)?)?;
    let mut writer = step_control::Writer::default();
    if writer.transfer(&shape, StepModelType::AsIs, &Parameters::from_static())? != ReturnStatus::Done {
        return Err(StepError::raised("STEP transfer failed"));
    }
    let model = &mut writer.ws.model;
    pin_step_header(model, file_name);
    let stem = file_name.rsplit_once('.').map_or(file_name, |s| s.0);
    let products: Vec<_> = model.entities_of::<Product>().collect();
    for product in products {
        model[product].id = text(stem);
        model[product].name = text(stem);
    }
    let links: Vec<_> = model.entities_of::<NextAssemblyUsageOccurrence>().collect();
    for (i, link) in (1..).zip(links) {
        model[link].id = text(format!("{i}"));
    }
    text_of(model, "STEP write failed")
}

/// One part of an assembly, where it lies in it.
#[derive(Clone)]
pub struct AssemblyItem {
    pub shape: Shape,
    /// `product<tab>instance`, or one name for both.
    pub name: String,
    /// Linear, from 0 to 1.
    pub rgb: [f64; 3],
}

/// `write_step_assembly`: an assembly with one named and coloured component for each part.
pub fn write_step_assembly(items: &[AssemblyItem], top_name: &str) -> Result<Vec<u8>> {
    if items.is_empty() {
        return Err(StepError::raised("an assembly STEP needs at least one member"));
    }
    let mut shapes = StepShapes::default();
    let mut doc = Document::default();
    let top = doc.new_shape();
    doc.set_name(Label::Product(top), top_name);
    for item in items {
        let (product_name, instance_name) = item.name.split_once('\t').unwrap_or((&item.name, &item.name));
        let shape = shapes.writable(&item.shape)?;
        let nb = doc.products.len();
        let part = doc.add_shape(&shape.located(Location::default())).and_then(|l| doc.product_of(l));
        let part = part.ok_or_else(|| StepError::raised("assembly STEP: a member shape is null"))?;
        let component = doc.add_component(top, part, shape.location().clone());
        let component = component.ok_or_else(|| StepError::raised("assembly STEP: could not add a component"))?;
        doc.set_name(component, instance_name);
        let [r, g, b] = item.rgb.map(|c| c as f32);
        let color = ColorRgba::from(Color::rgb(r, g, b));
        if nb < doc.products.len() {
            doc.set_name(Label::Product(part), product_name);
            doc.set_color(Label::Product(part), color, ColorType::Generic);
        } else if doc.products[part].style.generic != Some(color) {
            // The same body once more, in another colour: that is one of the component.
            doc.set_color(component, color, ColorType::Generic);
        }
    }
    doc.update_assemblies()?;

    let mut writer = Writer::default();
    if !writer.transfer(&doc, &Parameters::from_static(), StepModelType::AsIs, None)? {
        return Err(StepError::raised("STEP assembly transfer failed"));
    }
    let model = &mut writer.writer.ws.model;
    pin_step_header(model, top_name);
    text_of(model, "STEP assembly write failed")
}

/// `product_base_name`: the name of a member without the number behind it, so that the copies of a part share the name of
/// their product.
fn product_base_name(name: &str) -> &str {
    match name.rfind([' ', '_']) {
        Some(at) if at + 1 < name.len() && name[at + 1..].bytes().all(|b| b.is_ascii_digit()) => &name[..at],
        _ => name,
    }
}

/// The compounds of a shape and the names of a tree beside each other.
struct Matching<'a> {
    counts: &'a [u32],
    /// The node above each node.
    parents: Vec<Option<usize>>,
    shapes: Vec<Shape>,
}

impl Matching<'_> {
    /// `false`: the tree is not that of the shape.
    fn walk(&mut self, shape: &Shape, parent: Option<usize>, depth: usize) -> bool {
        let me = self.shapes.len();
        if me >= self.counts.len() || depth > 200 {
            return false;
        }
        self.parents.push(parent);
        self.shapes.push(shape.clone());
        let nb = self.counts[me] as usize;
        if nb == 0 {
            return true;
        }
        if shape.is_null() || shape.shape_type() != ShapeEnum::Compound || shape.nb_children() != nb {
            return false;
        }
        Children::of(shape).all(|part| self.walk(&part, Some(me), depth + 1))
    }
}

/// A sub-assembly, or a body in one.
struct Entry {
    /// The entry of the assembly to which it belongs. `None`: the top.
    parent: Option<usize>,
    name: String,
    /// `None`: a sub-assembly.
    shape: Option<Shape>,
}

/// The sub-assemblies and bodies of a shape, each before what is in it.
fn entries_of(tree: &Matching, names: &[String]) -> Result<Vec<Entry>> {
    let mut entries: Vec<Entry> = Vec::new();
    let mut entry_of: Vec<Option<usize>> = vec![None; names.len()];
    for (i, name) in names.iter().enumerate().skip(1) {
        let parent = tree.parents[i].and_then(|p| entry_of[p]);
        let shape = &tree.shapes[i];
        if tree.counts[i] > 0 {
            entry_of[i] = Some(entries.len());
            entries.push(Entry { parent, name: name.clone(), shape: None });
            continue;
        }
        if shape.is_null() || !Explorer::new(shape, ShapeEnum::Face, ShapeEnum::Shape).more() {
            let name = name.split('\t').next().unwrap_or("");
            return Err(StepError::raised(format!("`{name}`: the shape has no face, so there is nothing to write")));
        }
        let mut bodies = Vec::new();
        collect_leaves(shape, &mut bodies);
        if bodies.len() <= 1 {
            entries.push(Entry { parent, name: name.clone(), shape: Some(shape.clone()) });
            continue;
        }
        // A member that is several bodies is a sub-assembly of these.
        let group = Some(entries.len());
        entries.push(Entry { parent, name: name.clone(), shape: None });
        let base = name.split_once('\t').map_or(&**name, |n| n.1);
        let numbered = (1..).zip(bodies).map(|(k, s)| Entry { parent: group, name: format!("{base} {k}"), shape: Some(s) });
        entries.extend(numbered);
    }
    Ok(entries)
}

const PALETTE: [[f64; 3]; 12] = [
    [76., 114., 176.],
    [221., 132., 82.],
    [85., 168., 104.],
    [196., 78., 82.],
    [129., 114., 179.],
    [147., 120., 96.],
    [218., 139., 195.],
    [140., 140., 140.],
    [204., 185., 116.],
    [100., 181., 205.],
    [60., 60., 60.],
    [230., 200., 150.],
];

/// `write_step_named`: a union with the tree of names it was made from, as an assembly. `counts` and `names` are that tree
/// from the top down, each node before those below it: how many are below it, 0 for a member, and its name, which may be
/// `product<tab>instance`. A tree that is not that of the shape's compounds is left aside, and the shape is written as
/// [`write_step`] does. Copies of a body are one product at several places. Each product has a colour of its own.
pub fn write_step_named(shape: &Shape, counts: &[u32], names: &[String], file_name: &str) -> Result<Vec<u8>> {
    if counts.is_empty() || names.len() != counts.len() {
        return Err(StepError::raised("named STEP: one name per tree node is required"));
    }
    let mut tree = Matching { counts, parents: Vec::new(), shapes: Vec::new() };
    if !tree.walk(shape, None, 0) || tree.shapes.len() != counts.len() {
        return write_step(shape, file_name);
    }
    let entries = entries_of(&tree, names)?;
    let leaves: Vec<Leaf> = entries.iter().filter_map(|e| e.shape.clone()).map(Leaf::new).collect();
    // Copies are found by their exact geometry, so before anything is put on splines.
    let copies = find_copies(&leaves)?;
    let mut step_shapes = StepShapes::default();
    let mut written: Vec<Option<Shape>> = Vec::new();
    for (leaf, copy) in leaves.iter().zip(&copies) {
        written.push(if copy.is_none() { Some(step_shapes.writable(&leaf.shape)?) } else { None });
    }

    let mut doc = Document::default();
    let top = doc.new_shape();
    doc.set_name(Label::Product(top), &*names[0]);
    let mut groups: Vec<usize> = vec![top; entries.len()];
    let mut products: Vec<Option<usize>> = vec![None; leaves.len()];
    let mut nb_leaves = 0;
    let lost = |what: &str| StepError::raised(format!("named STEP: could not add a {what}"));
    for (e, entry) in entries.iter().enumerate() {
        let into = entry.parent.map_or(top, |p| groups[p]);
        let (product_name, instance_name) = match entry.name.split_once('\t') {
            Some(names) => names,
            None if entry.shape.is_none() => (&*entry.name, &*entry.name),
            None => (product_base_name(&entry.name), &*entry.name),
        };
        if entry.shape.is_none() {
            groups[e] = doc.new_shape();
            doc.set_name(Label::Product(groups[e]), product_name);
            let component = doc.add_component(into, groups[e], Location::default());
            doc.set_name(component.ok_or_else(|| lost("sub-assembly"))?, instance_name);
            continue;
        }
        let me = nb_leaves;
        nb_leaves += 1;
        let (first, place) = match &copies[me] {
            Some((first, t)) => (*first, Location::new(t).multiplied(leaves[*first].shape.location())),
            None => (me, leaves[me].shape.location().clone()),
        };
        let product = match (products[first], &written[first]) {
            (Some(there), _) => there,
            (None, Some(shape)) => {
                let label = doc.add_shape(&shape.located(Location::default()));
                let product = label.and_then(|l| doc.product_of(l)).ok_or_else(|| lost("component"))?;
                doc.set_name(Label::Product(product), product_name);
                products[first] = Some(product);
                product
            }
            (None, None) => return Err(lost("component")),
        };
        let component = doc.add_component(into, product, place);
        doc.set_name(component.ok_or_else(|| lost("component"))?, instance_name);
    }
    doc.update_assemblies()?;

    // The colours are written here, product by product in the order of the tree.
    let mut writer = Writer::default();
    writer.color_mode = false;
    if !writer.transfer(&doc, &Parameters::from_static(), StepModelType::AsIs, None)? {
        return Err(StepError::raised("named STEP transfer failed"));
    }
    let ws = &mut writer.writer.ws;
    for (k, shape) in written.iter().flatten().enumerate() {
        write_color(ws, &shape.located(Location::default()), PALETTE[k % PALETTE.len()].map(|c| c / 255.))?;
    }
    pin_step_header(&mut ws.model, file_name);
    text_of(&ws.model, "named STEP write failed")
}

/// The colour of all solids of a product that was written, or of the product itself if it has none.
fn write_color(ws: &mut WorkSession, shape: &Shape, srgb: [f64; 3]) -> Result<()> {
    let colour = Some(Styles::encode_color(&mut ws.model, Color::from_srgb(srgb)?));
    let mut styles = Styles::default();
    let mut items: Vec<Shape> = Explorer::new(shape, ShapeEnum::Solid, ShapeEnum::Shape).collect();
    if items.is_empty() {
        items.push(shape.clone());
    }
    for item in items {
        let Some(item) = find_entity_at(&ws.model, &ws.fp, &item).0 else { continue };
        let rendering = RenderingProperties::default();
        if let Some(psa) = Styles::make_color_psa(&mut ws.model, colour, colour, &rendering, false) {
            styles.add_for_item(&mut ws.model, item, psa, None);
        }
    }
    let context = Styles::find_context(ws, shape);
    if context.is_some() {
        let mdgpr = styles.create_mdgpr(&mut ws.model, context);
        ws.model.add_with_refs(mdgpr);
    }
    Ok(())
}
