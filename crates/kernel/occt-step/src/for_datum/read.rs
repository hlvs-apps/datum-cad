// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Reading: a whole file, one product of it by its name, all its bodies, the members of an assembly.

use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use occt_topo::{Builder, Explorer, IndexedDataMapOfShape, Location, Orientation, Shape, ShapeEnum};

use crate::destep::Parameters;
use crate::entities::step_basic::ProductDefinition;
use crate::entities::step_repr::NextAssemblyUsageOccurrence;
use super::unread::{all_unread, Unread};
use crate::error::{Result, StepError};
use crate::step_caf_control::{Document, Files, Label, Reader};
use crate::step_construct::{names_step, ExternRefs};
use crate::step_control::{self, WorkSession};
use crate::step_data::StepModel;

/// What is made of a shape before anybody gets it. datum gives the bodies that a file holds as triangles only their surfaces
/// here, and says no to a body of which nothing is left. `&mut |shape, _| Ok(shape.clone())` leaves them as they are.
pub type Facets<'a> = dyn FnMut(&Shape, &WorkSession) -> Result<Shape> + 'a;

/// The tree of products is not followed deeper than this.
const MAX_DEPTH: usize = 64;
/// Instances of products that a file may expand to. A product may be there many times, and every time all below it is there
/// again: 30 levels, each with the next one twice, are 2^30 instances.
const INSTANCE_BUDGET: usize = 100_000;

fn too_deep() -> StepError {
    StepError::raised(format!("the STEP product tree is deeper than {MAX_DEPTH} levels; not read"))
}

fn too_large() -> StepError {
    StepError::raised(format!(
        "the STEP product tree expands to more than {INSTANCE_BUDGET} instances (shared products instanced again and again); \
         not read"
    ))
}

fn has(shape: &Shape, of: ShapeEnum) -> bool {
    !shape.is_null() && Explorer::new(shape, of, ShapeEnum::Shape).more()
}

/// The links between the products of a file, by their numbers.
struct Links {
    children: BTreeMap<i32, Vec<i32>>,
    /// The instances under one of a product, itself included, up to just over the budget.
    size: BTreeMap<i32, usize>,
    /// The products on the way down.
    open: BTreeSet<i32>,
}

impl Links {
    fn count(&mut self, product: i32, depth: usize) -> Result<usize> {
        if depth > MAX_DEPTH {
            return Err(too_deep());
        }
        if let Some(&known) = self.size.get(&product) {
            return Ok(known);
        }
        if !self.open.insert(product) {
            return Err(StepError::raised("a product of the STEP file contains itself; not read"));
        }
        let mut total = 1;
        for child in self.children.get(&product).cloned().unwrap_or_default() {
            total += self.count(child, depth + 1)?;
            if total > INSTANCE_BUDGET {
                total = INSTANCE_BUDGET + 1;
                break;
            }
        }
        self.open.remove(&product);
        self.size.insert(product, total);
        Ok(total)
    }
}

/// Bounds a file that is read but not yet translated: counts the instances that the links between its products expand to, each
/// product once however often it is used. An error says that there are too many, that they lie too deep in each other, or that
/// one contains itself.
pub fn check_step_instance_tree(model: &StepModel) -> Result<()> {
    let mut links = Links { children: BTreeMap::new(), size: BTreeMap::new(), open: BTreeSet::new() };
    let mut instanced = BTreeSet::new();
    for link in model.entities_of::<NextAssemblyUsageOccurrence>() {
        let number = |of| model.number(model.cast::<ProductDefinition>(of));
        let parent = number(model[link].relating_product_definition);
        let child = number(model[link].related_product_definition);
        if parent != 0 && child != 0 {
            links.children.entry(parent).or_default().push(child);
            instanced.insert(child);
        }
    }
    let parents: Vec<i32> = links.children.keys().copied().collect();
    let mut total = 0;
    for &root in parents.iter().filter(|p| !instanced.contains(p)) {
        total += links.count(root, 0)?;
        if total > INSTANCE_BUDGET {
            return Err(too_large());
        }
    }
    // What no root leads to lies on a ring, and counting finds that.
    for product in parents {
        links.count(product, 0)?;
    }
    Ok(())
}

/// The error of a file that cannot be read, in the words of datum.
fn read_failed(e: StepError) -> StepError {
    match e {
        StepError::NotImplemented(_) | StepError::Limit(_) => e,
        e => StepError::raised(format!("STEP read failed (file missing or malformed): {e}")),
    }
}

/// An error where the shape of a product is in another file. The reader of a whole file follows no such name, and the product
/// would be missing without a word.
fn require_shapes_here(ws: &mut WorkSession) -> Result<()> {
    let mut refs = ExternRefs::default();
    refs.load(ws);
    for i in 0..refs.refs.len() {
        let Some(says_step) = refs.is_step(&ws.model, i) else { continue };
        let name = refs.file_name(ws, i, &mut |_| false);
        if name.is_empty() || !(says_step || names_step(&name)) {
            continue;
        }
        let Some(pd) = refs.prod_def(i) else { continue };
        if ws.tp.shape_result(pd).is_some_and(|s| !has(s, ShapeEnum::Vertex)) {
            let product = ws.model[pd].formation.and_then(|f| ws.model[f].of_product);
            let product = product.and_then(|p| ws.model[p].name.as_deref()).unwrap_or("");
            return Err(StepError::raised(format!(
                "the shape of the product `{product}` is in another file, `{name}`, which is read only for a product that is \
                 asked for by its name"
            )));
        }
    }
    Ok(())
}

/// An error where something in the file could not be read that belongs to a product that `is_wanted`.
fn require_whole(unread: &[Unread], is_wanted: impl Fn(&String) -> bool) -> Result<()> {
    let Some(first) = unread.iter().find(|u| u.products.is_empty() || u.products.iter().any(&is_wanted)) else {
        return Ok(());
    };
    let of: Vec<String> = first.products.iter().map(|p| format!("`{p}`")).collect();
    let of = if of.is_empty() { String::new() } else { format!(" of {}", of.join(", ")) };
    Err(StepError::raised(format!("STEP read failed: a part{of} cannot be read: {}", first.what)))
}

/// A file with all its shapes as one.
pub struct StepRead {
    pub reader: step_control::Reader,
    /// As it was read.
    pub read: Shape,
    /// What the facets made of it.
    pub shape: Shape,
}

impl StepRead {
    /// `read_step`: everything in a file. Never a shape that is null or half.
    pub fn new(name: &str, bytes: Vec<u8>, facets: &mut Facets) -> Result<Self> {
        let mut reader = step_control::Reader::default();
        reader.read(name, bytes, Parameters::from_static()).map_err(read_failed)?;
        check_step_instance_tree(&reader.ws.model)?;
        if reader.transfer_roots()? < 1 {
            return Err(StepError::raised("STEP transfer produced no solid"));
        }
        let read = reader.one_shape()?;
        if read.is_null() {
            return Err(StepError::raised("STEP read produced a null shape"));
        }
        require_shapes_here(&mut reader.ws)?;
        require_whole(&all_unread(&reader.ws), |_| true)?;
        let shape = facets(&read, &reader.ws)?;
        Ok(Self { reader, read, shape })
    }
}

/// `import_step`: a file as one shape.
pub fn import_step(name: &str, bytes: Vec<u8>, facets: &mut Facets) -> Result<Shape> {
    let file = StepRead::new(name, bytes, facets)?;
    if !has(&file.shape, ShapeEnum::Face) {
        return Err(StepError::raised("the STEP file holds no solid and no face"));
    }
    Ok(file.shape)
}

/// `import_assembly`, `import_members`: the solids of a file one by one, in an order that depends only on where they are: by
/// their centre (z, then y, then x), then by their volume. With them the names of the products that have a surface beside
/// their solids. The errors begin with the code of datum.
pub fn import_assembly(name: &str, bytes: Vec<u8>, facets: &mut Facets) -> Result<(Vec<Shape>, Vec<String>)> {
    let file = StepRead::new(name, bytes, facets)?;
    let left_out = products_with_surfaces(&file.read, &file.reader.ws);
    let mut members: Vec<([f64; 4], Shape)> = Vec::new();
    for solid in Explorer::new(&file.shape, ShapeEnum::Solid, ShapeEnum::Shape) {
        let props = occt_gprop::volume_properties(&solid, false, false)?;
        let c = props.centre_of_mass();
        members.push(([c.z(), c.y(), c.x(), props.mass()], solid));
    }
    if members.is_empty() {
        return Err(StepError::raised(
            "E0448: the imported STEP has no separable solids to explode into distinct assembly members",
        ));
    }
    members.sort_by(|a, b| {
        let first = a.0.iter().zip(&b.0).find(|(a, b)| a != b);
        first.and_then(|(a, b)| a.partial_cmp(b)).unwrap_or(std::cmp::Ordering::Equal)
    });
    // Far above what another writer makes of a number, and far below a real distance.
    let twins = |a: &[f64; 4], b: &[f64; 4]| {
        (0..3).all(|k| (a[k] - b[k]).abs() <= 1e-6) && (a[3] - b[3]).abs() <= 1e-6 * a[3].abs().max(b[3].abs())
    };
    if members.windows(2).any(|w| twins(&w[0].0, &w[1].0)) {
        return Err(StepError::raised(
            "E0466: the imported assembly has two members with an equal canonical key (centroid and volume) — symmetric twins \
             that cannot be deterministically ordered into distinct members",
        ));
    }
    Ok((members.into_iter().map(|m| m.1).collect(), left_out))
}

/// `products_of`: the names, in quotes, of the products to which bodies belong, all of one kind: of those that hold a body
/// the one with the fewest of that kind.
pub fn products_of(bodies: &[Shape], ws: &WorkSession) -> Vec<String> {
    let alone = |s: &Shape| s.located(Location::default()).oriented(Orientation::Forward);
    let Some(kind) = bodies.first().map(Shape::shape_type) else { return Vec::new() };
    let mut found = vec![("a product without a name".to_string(), usize::MAX); bodies.len()];
    let mut place: IndexedDataMapOfShape<usize> = IndexedDataMapOfShape::new();
    for (k, body) in bodies.iter().enumerate() {
        match place.change_seek(&alone(body)) {
            Some(there) => *there = k,
            None => {
                place.add(&alone(body), k);
            }
        }
    }
    let model = &ws.model;
    for pd in model.entities_of::<ProductDefinition>() {
        let Some(product) = model[pd].formation.and_then(|f| model[f].of_product) else { continue };
        let Some(name) = model[product].name.as_deref().filter(|n| !n.is_empty()) else { continue };
        let Some(shape) = ws.tp.shape_result(pd).filter(|s| !s.is_null()) else { continue };
        let parts: Vec<Shape> = Explorer::new(shape, kind, ShapeEnum::Shape).collect();
        for &k in parts.iter().filter_map(|p| place.seek(&alone(p))) {
            if parts.len() < found[k].1 {
                found[k] = (format!("`{name}`"), parts.len());
            }
        }
    }
    let of = |body: &Shape| place.seek(&alone(body)).map_or_else(String::new, |&k| found[k].0.clone());
    bodies.iter().map(of).collect()
}

/// `products_with_surfaces`: the products, each once, that have a surface beside the solids in `read`.
pub fn products_with_surfaces(read: &Shape, ws: &WorkSession) -> Vec<String> {
    let loose: Vec<Shape> = Explorer::new(read, ShapeEnum::Face, ShapeEnum::Solid).collect();
    let mut names = Vec::new();
    for name in products_of(&loose, ws) {
        if !names.contains(&name) {
            names.push(name);
        }
    }
    names
}

/// A walk through the tree counts its steps: products may hold each other through mapped items, too, which the check before
/// does not see.
#[derive(Default)]
struct Bounds {
    steps: usize,
}

impl Bounds {
    fn step(&mut self, depth: usize) -> Result<()> {
        self.steps += 1;
        if depth > MAX_DEPTH {
            Err(too_deep())
        } else if self.steps > INSTANCE_BUDGET {
            Err(too_large())
        } else {
            Ok(())
        }
    }
}

/// Looks for a product by its name.
struct Search<'a> {
    want: &'a str,
    bounds: Bounds,
    /// Assemblies in which it is not: at their next instance only the name of that is compared.
    searched: BTreeSet<usize>,
}

/// A file with its tree of products. One transfer answers any number of questions.
pub struct StepTree {
    pub reader: Reader,
    pub doc: Document,
    /// What could not be read, in this file and in those that it names.
    pub unread: Vec<Unread>,
}

impl StepTree {
    /// `others`: where the files are that this one names for the shapes of its products. `None`: they are not read.
    pub fn new(name: &str, bytes: Vec<u8>, others: Option<Rc<dyn Files>>) -> Result<Self> {
        let mut reader = Reader::default();
        reader.others = others;
        reader.read(name, bytes, Parameters::from_static()).map_err(read_failed)?;
        check_step_instance_tree(&reader.reader.ws.model)?;
        let mut doc = Document::default();
        if !reader.transfer(&mut doc)? {
            return Err(StepError::raised("STEP transfer failed"));
        }
        let mut unread = all_unread(&reader.reader.ws);
        unread.extend(reader.files.values().flat_map(|file| all_unread(&file.ws)));
        Ok(Self { reader, doc, unread })
    }

    /// The shape of a product. An error if it is in another file that was not read.
    fn shape_of(&self, product: usize) -> Result<Shape> {
        let product = &self.doc.products[product];
        match &product.extern_file {
            Some(name) if !has(&product.shape, ShapeEnum::Vertex) => {
                let file = self.reader.files.values().find(|f| f.name == *name);
                if file.is_some_and(|f| f.is_document) {
                    return Ok(product.shape.clone());
                }
                let was_read = file.is_some_and(|f| f.load_status == step_control::ReturnStatus::Done);
                let or = if was_read { "that is the file itself" } else { "it is not read" };
                let why = file.and_then(|f| f.why.as_deref()).unwrap_or(or);
                Err(StepError::raised(format!(
                    "the shape of the product `{}` is in another file, `{name}`: {why}",
                    product.name
                )))
            }
            _ => Ok(product.shape.clone()),
        }
    }

    /// The first product or sub-assembly with this name, that of the instance or of the product, in the order of the tree. It
    /// lies where it lies in the file. `None`: there is none.
    pub fn find(&self, want: &str) -> Result<Option<Shape>> {
        let mut search = Search { want, bounds: Bounds::default(), searched: BTreeSet::new() };
        for root in self.doc.free_shapes() {
            if let Some(found) = self.find_below(root, &Location::default(), 0, &mut search)? {
                return Ok(Some(found));
            }
        }
        Ok(None)
    }

    fn find_below(&self, label: Label, at: &Location, depth: usize, search: &mut Search) -> Result<Option<Shape>> {
        search.bounds.step(depth)?;
        let Some(product) = self.doc.product_of(label) else { return Ok(None) };
        let here = at.multiplied(&self.doc.location(label));
        if self.doc.name(label) == Some(search.want) || self.doc.products[product].name == search.want {
            let mut below = BTreeSet::new();
            self.require_shapes(product, &mut below)?;
            let names: BTreeSet<&String> = below.iter().map(|&p| &self.doc.products[p].name).collect();
            require_whole(&self.unread, |name| names.contains(name))?;
            return Ok(Some(self.doc.products[product].shape.moved(&here)));
        }
        if self.doc.products[product].is_assembly() && !search.searched.contains(&product) {
            for child in self.doc.components(product) {
                if let Some(found) = self.find_below(child, &here, depth + 1, search)? {
                    return Ok(Some(found));
                }
            }
            search.searched.insert(product);
        }
        Ok(None)
    }

    /// An error if a part of a product is in another file that was not read. `seen` gets all that is below it.
    fn require_shapes(&self, product: usize, seen: &mut BTreeSet<usize>) -> Result<()> {
        if seen.insert(product) {
            self.shape_of(product)?;
            for component in &self.doc.products[product].components {
                self.require_shapes(component.product, seen)?;
            }
        }
        Ok(())
    }

    /// `import_step_product`: the product with this name, which has to hold a solid.
    pub fn product(&self, want: &str, facets: &mut Facets) -> Result<Shape> {
        let found = self.find(want)?;
        let read = found.ok_or_else(|| StepError::raised(format!("no product named `{want}` in the STEP file")))?;
        if !has(&read, ShapeEnum::Solid) {
            return Err(StepError::raised(format!("the product `{want}` holds no solid")));
        }
        facets(&read, &self.reader.reader.ws)
    }

    /// `inspect_step`: every solid at its place, with the names above it: `assembly/part`, and `part #2` for the second solid
    /// of a product. The faces outside of solids are one body.
    pub fn bodies(&self, facets: &mut Facets) -> Result<Vec<(Shape, String)>> {
        require_whole(&self.unread, |_| true)?;
        let mut out = Vec::new();
        let mut bounds = Bounds::default();
        // What is still to be looked at, the next one last.
        let mut todo: Vec<(Label, Location, String, usize)> = Vec::new();
        for root in self.doc.free_shapes() {
            todo.push((root, Location::default(), String::new(), 0));
            while let Some((label, at, above, depth)) = todo.pop() {
                occt_parallel::tick();
                bounds.step(depth)?;
                let Some(product) = self.doc.product_of(label) else { continue };
                let here = at.multiplied(&self.doc.location(label));
                let own = self.doc.name(label).filter(|n| !n.is_empty()).unwrap_or(&self.doc.products[product].name);
                let path = if above.is_empty() { own.to_string() } else { format!("{above}/{own}") };
                if self.doc.products[product].is_assembly() {
                    let first = todo.len();
                    todo.extend(self.doc.components(product).map(|c| (c, here.clone(), path.clone(), depth + 1)));
                    todo[first..].reverse();
                    continue;
                }
                let shape = facets(&self.shape_of(product)?, &self.reader.reader.ws)?;
                if shape.is_null() {
                    continue;
                }
                let bodies = bodies_of(shape.moved(&here))?;
                let several = bodies.len() > 1;
                for (k, body) in (1..).zip(bodies) {
                    bounds.step(depth)?;
                    out.push((body, if several { format!("{path} #{k}") } else { path.clone() }));
                }
            }
        }
        if out.is_empty() {
            return Err(StepError::raised("the STEP file holds no solid and no face"));
        }
        Ok(out)
    }
}

/// The solids of a shape, and the faces outside of them as one more body.
fn bodies_of(shape: Shape) -> Result<Vec<Shape>> {
    let mut bodies: Vec<Shape> = Explorer::new(&shape, ShapeEnum::Solid, ShapeEnum::Shape).collect();
    let loose: Vec<Shape> = Explorer::new(&shape, ShapeEnum::Face, ShapeEnum::Solid).collect();
    if loose.is_empty() {
        return Ok(bodies);
    }
    if bodies.is_empty() {
        return Ok(vec![shape]);
    }
    let faces: Shape = Builder.make_compound().into();
    for face in &loose {
        Builder.add(&faces, face)?;
    }
    bodies.push(faces);
    Ok(bodies)
}

/// `import_step_product`. Who wants more than one product of a file asks a [`StepTree`] (`import_step_product_among`).
pub fn import_step_product(name: &str, bytes: Vec<u8>, product: &str, facets: &mut Facets) -> Result<Shape> {
    StepTree::new(name, bytes, None)?.product(product, facets)
}

/// `import_step_bodies`.
pub fn import_step_bodies(name: &str, bytes: Vec<u8>, facets: &mut Facets) -> Result<Vec<(Shape, String)>> {
    StepTree::new(name, bytes, None)?.bodies(facets)
}
