// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The tree of products that is read from a file or written into one, in place of `TDocStd_Document` with
//! `XCAFDoc_ShapeTool`, `XCAFDoc_ColorTool` and `XCAFDoc_LayerTool`.
//!
//! A product is there once, however often it is used. An assembly has components, each a product and where it lies. The
//! functions that change the tree do what those of the same name do in the C++; where that has a label for everything,
//! here a [`Label`] says the place.

use std::collections::BTreeSet;

use super::Color;
use crate::error::{Result, StepError};
use occt_topo::topods::Iterator as Children;
use occt_topo::{Builder, IndexedDataMapOfShape, Location, MapOfShape, Shape, ShapeEnum};

#[derive(Clone, Default)]
pub struct Document {
    pub products: Vec<Product>,
    /// Products that lie somewhere without an assembly around them.
    pub instances: Vec<Component>,
    /// The unit of all lengths in millimetres (`XCAFDoc_LengthUnit`). `None`: the millimetre.
    pub length_unit: Option<f64>,
    /// Styles of a component for one place in the tree only (`SHUO`).
    pub instance_styles: Vec<InstanceStyle>,
    pub layers: Vec<Layer>,
    /// The colours of the `XCAFDoc_ColorTool`: one that is nearly the same as another one becomes that.
    colors: Vec<ColorRgba>,
    /// How many labels there are at the top: products and instances in the order in which they came in.
    nb_top: u32,
    /// The product whose shape this is.
    products_of_shapes: IndexedDataMapOfShape<usize>,
    /// `myShapeLabels`.
    shape_labels: IndexedDataMapOfShape<Label>,
    /// `mySubShapes`: the last product of which a shape is a part.
    main_shapes: IndexedDataMapOfShape<usize>,
}

#[derive(Clone, Default)]
pub struct Product {
    pub name: String,
    /// The shape without its location. That of an assembly is the compound of its components as it was when
    /// [`Document::update_assemblies`] was called.
    pub shape: Shape,
    pub style: Style,
    /// Not empty: the product is an assembly.
    pub components: Vec<Component>,
    /// Parts of the shape with a name, colour or layer of their own.
    pub sub_shapes: Vec<SubShape>,
    /// The file in which the shape is, if it is not in this one.
    pub extern_file: Option<String>,
    /// The place at the top, from 1 on.
    tag: u32,
    /// The instances and components that stand for it.
    users: Vec<Label>,
    /// `XCAFDoc_ShapeMapTool`: all parts of the shape.
    parts: MapOfShape,
    /// The places in `sub_shapes`.
    sub_shapes_of: IndexedDataMapOfShape<usize>,
}

#[derive(Clone, Default)]
pub struct Component {
    /// The place of the product in [`Document::products`].
    pub product: usize,
    pub location: Location,
    pub name: String,
    pub style: Style,
    tag: u32,
}

#[derive(Clone, Default)]
pub struct SubShape {
    pub shape: Shape,
    pub name: String,
    pub style: Style,
}

/// `Quantity_ColorRGBA`: a colour and its opacity, from 0 to 1.
#[derive(Clone, Copy, Debug)]
pub struct ColorRgba {
    pub rgb: Color,
    pub alpha: f32,
}

impl From<Color> for ColorRgba {
    fn from(rgb: Color) -> Self {
        Self { rgb, alpha: 1. }
    }
}

impl PartialEq for ColorRgba {
    fn eq(&self, other: &Self) -> bool {
        self.rgb == other.rgb && (self.alpha - other.alpha).abs() <= super::color::EPSILON as f32
    }
}

/// `XCAFDoc_ColorType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ColorType {
    Generic,
    Surface,
    Curve,
}

/// The colours of a label. `None`: that of what it belongs to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Style {
    pub generic: Option<ColorRgba>,
    pub surface: Option<ColorRgba>,
    pub curve: Option<ColorRgba>,
    pub visible: bool,
}

impl Default for Style {
    fn default() -> Self {
        Self { generic: None, surface: None, curve: None, visible: true }
    }
}

impl Style {
    /// `XCAFDoc_ColorTool::GetColor`.
    pub fn color(&self, of: ColorType) -> Option<ColorRgba> {
        match of {
            ColorType::Generic => self.generic,
            ColorType::Surface => self.surface,
            ColorType::Curve => self.curve,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct InstanceStyle {
    /// The way down: a component, then one of the product that it stands for, and so on. At least two.
    pub path: Vec<Label>,
    pub style: Style,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Layer {
    pub name: String,
    pub visible: bool,
    pub members: Vec<Label>,
}

/// A place in the tree (`TDF_Label`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Label {
    Product(usize),
    /// A place in [`Document::instances`].
    Instance(usize),
    /// A product and the place in its components.
    Component(usize, usize),
    /// A product and the place in its sub-shapes.
    SubShape(usize, usize),
}

/// What has a style of its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Styled {
    Label(Label),
    /// A place in [`Document::instance_styles`].
    InstanceStyle(usize),
}

impl From<Label> for Styled {
    fn from(label: Label) -> Self {
        Self::Label(label)
    }
}

impl Product {
    pub fn is_assembly(&self) -> bool {
        !self.components.is_empty()
    }
}

/// `TopAbs::Print`: the name of a shape that nobody gave one.
fn name_of_type(of: ShapeEnum) -> &'static str {
    match of {
        ShapeEnum::Compound => "COMPOUND",
        ShapeEnum::CompSolid => "COMPSOLID",
        ShapeEnum::Solid => "SOLID",
        ShapeEnum::Shell => "SHELL",
        ShapeEnum::Face => "FACE",
        ShapeEnum::Wire => "WIRE",
        ShapeEnum::Edge => "EDGE",
        ShapeEnum::Vertex => "VERTEX",
        ShapeEnum::Shape => "SHAPE",
    }
}

/// `NCollection_DataMap::Bind`.
pub(super) fn bind<V>(map: &mut IndexedDataMapOfShape<V>, shape: &Shape, value: V) {
    match map.change_seek(shape) {
        Some(there) => *there = value,
        None => {
            map.add(shape, value);
        }
    }
}

/// Whether two locations are made of the same transformations, not only of the same objects.
fn same_place(a: &Location, b: &Location) -> bool {
    let equal = |a: &occt_gp::Trsf, b: &occt_gp::Trsf| (1..=3).all(|i| (1..=4).all(|j| a.value(i, j) == b.value(i, j)));
    let (mut a, mut b) = (a.items(), b.items());
    loop {
        match (a.next(), b.next()) {
            (None, None) => return true,
            (Some((a, p)), Some((b, q))) if p == q && equal(a.transformation(), b.transformation()) => {}
            _ => return false,
        }
    }
}

/// How many ways through the tree are tried. A small file can hold more of them than there is time for.
const MOST_WAYS: usize = 1_000_000;

impl Document {
    // ---- places ----

    fn component(&self, label: Label) -> Option<&Component> {
        match label {
            Label::Instance(i) => self.instances.get(i),
            Label::Component(p, i) => self.products.get(p)?.components.get(i),
            Label::Product(_) | Label::SubShape(..) => None,
        }
    }

    pub fn name(&self, label: Label) -> Option<&str> {
        Some(match label {
            Label::Product(p) => &self.products.get(p)?.name,
            Label::SubShape(p, i) => &self.products.get(p)?.sub_shapes.get(i)?.name,
            _ => &self.component(label)?.name,
        })
    }

    pub fn set_name(&mut self, label: Label, name: impl Into<String>) {
        let there = match label {
            Label::Product(p) => self.products.get_mut(p).map(|p| &mut p.name),
            Label::Instance(i) => self.instances.get_mut(i).map(|c| &mut c.name),
            Label::Component(p, i) => self.products.get_mut(p).and_then(|p| p.components.get_mut(i)).map(|c| &mut c.name),
            Label::SubShape(p, i) => self.products.get_mut(p).and_then(|p| p.sub_shapes.get_mut(i)).map(|s| &mut s.name),
        };
        if let Some(there) = there {
            *there = name.into();
        }
    }

    pub fn style(&self, of: impl Into<Styled>) -> Option<&Style> {
        Some(match of.into() {
            Styled::InstanceStyle(i) => &self.instance_styles.get(i)?.style,
            Styled::Label(Label::Product(p)) => &self.products.get(p)?.style,
            Styled::Label(Label::SubShape(p, i)) => &self.products.get(p)?.sub_shapes.get(i)?.style,
            Styled::Label(label) => &self.component(label)?.style,
        })
    }

    fn style_mut(&mut self, of: Styled) -> Option<&mut Style> {
        Some(match of {
            Styled::InstanceStyle(i) => &mut self.instance_styles.get_mut(i)?.style,
            Styled::Label(Label::Product(p)) => &mut self.products.get_mut(p)?.style,
            Styled::Label(Label::Instance(i)) => &mut self.instances.get_mut(i)?.style,
            Styled::Label(Label::Component(p, i)) => &mut self.products.get_mut(p)?.components.get_mut(i)?.style,
            Styled::Label(Label::SubShape(p, i)) => &mut self.products.get_mut(p)?.sub_shapes.get_mut(i)?.style,
        })
    }

    /// The product at a place: that of a component is the one it stands for (`GetReferredShape`).
    pub fn product_of(&self, label: Label) -> Option<usize> {
        match label {
            Label::Product(p) | Label::SubShape(p, _) => Some(p),
            _ => Some(self.component(label)?.product),
        }
    }

    /// `IsReference`: an instance or a component.
    pub fn is_reference(label: Label) -> bool {
        matches!(label, Label::Instance(_) | Label::Component(..))
    }

    pub fn is_assembly(&self, label: Label) -> bool {
        matches!(label, Label::Product(p) if self.products.get(p).is_some_and(Product::is_assembly))
    }

    /// `GetLocation`. The shape of a product lies at the origin.
    pub fn location(&self, label: Label) -> Location {
        match label {
            Label::Product(_) => Location::default(),
            Label::SubShape(..) => self.shape_of(label).map(|s| s.location().clone()).unwrap_or_default(),
            _ => self.component(label).map(|c| c.location.clone()).unwrap_or_default(),
        }
    }

    /// `GetShape`. That of a component lies where the component lies in its assembly.
    pub fn shape_of(&self, label: Label) -> Option<Shape> {
        let shape = match label {
            Label::Product(p) => self.products.get(p)?.shape.clone(),
            Label::SubShape(p, i) => self.products.get(p)?.sub_shapes.get(i)?.shape.clone(),
            _ => {
                let component = self.component(label)?;
                self.products.get(component.product)?.shape.moved(&component.location)
            }
        };
        (!shape.is_null()).then_some(shape)
    }

    /// The labels at the top in the order in which they came in (`GetShapes`).
    pub fn top_labels(&self) -> Vec<Label> {
        let products = self.products.iter().enumerate().map(|(i, p)| (p.tag, Label::Product(i)));
        let instances = self.instances.iter().enumerate().map(|(i, c)| (c.tag, Label::Instance(i)));
        let mut all: Vec<_> = products.chain(instances).collect();
        all.sort_by_key(|&(tag, _)| tag);
        all.into_iter().map(|(_, label)| label).collect()
    }

    /// The labels at the top that nothing else stands for (`GetFreeShapes`): where to begin to walk down the tree.
    pub fn free_shapes(&self) -> Vec<Label> {
        let mut all = self.top_labels();
        all.retain(|&l| self.is_free(l));
        all
    }

    pub fn is_free(&self, label: Label) -> bool {
        !matches!(label, Label::Product(p) if self.products.get(p).is_some_and(|p| !p.users.is_empty()))
    }

    /// `GetComponents`.
    pub fn components(&self, product: usize) -> impl Iterator<Item = Label> {
        let nb = self.products.get(product).map_or(0, |p| p.components.len());
        (0..nb).map(move |i| Label::Component(product, i))
    }

    /// `GetComponents` with those of the assemblies in it, which come before the component that stands for them. A product
    /// that is there more than once is looked at the first time only: its components are the same.
    pub fn all_components(&self, product: usize) -> Vec<Label> {
        let mut all = Vec::new();
        let mut seen = BTreeSet::from([product]);
        let mut way = vec![(product, 0)];
        while let Some((p, i)) = way.last_mut() {
            let label = Label::Component(*p, *i);
            let Some(component) = self.component(label) else {
                way.pop();
                all.extend(way.last_mut().map(|(p, i)| {
                    *i += 1;
                    Label::Component(*p, *i - 1)
                }));
                continue;
            };
            let below = component.product;
            if self.is_assembly(Label::Product(below)) && seen.insert(below) {
                way.push((below, 0));
            } else {
                *i += 1;
                all.push(label);
            }
        }
        all
    }

    // ---- shapes ----

    fn next_tag(&mut self) -> u32 {
        self.nb_top += 1;
        self.nb_top
    }

    /// The name that `XCAFDoc_ShapeTool` gives to what stands for a product: the path of its label.
    fn name_of_link(&self, product: usize) -> String {
        format!("=>[0:1:1:{}]", self.products.get(product).map_or(0, |p| p.tag))
    }

    /// `NewShape`: an empty product, for an assembly.
    pub fn new_shape(&mut self) -> usize {
        let shape: Shape = Builder.make_compound().into();
        let place = self.products.len();
        self.products_of_shapes.add(&shape, place);
        let tag = self.next_tag();
        self.products.push(Product { shape, tag, ..Product::default() });
        place
    }

    /// `AddShape` without taking an assembly apart: a product, or an instance of one if the shape has a location. `None`:
    /// the shape is null.
    pub fn add_shape(&mut self, shape: &Shape) -> Option<Label> {
        let label = self.add_shape_only(shape)?;
        self.shape_labels.add(shape, label);
        Some(label)
    }

    fn add_shape_only(&mut self, shape: &Shape) -> Option<Label> {
        if shape.is_null() {
            return None;
        }
        // No product has a shape with a location, so one with a location is always new.
        if let Some(&p) = self.products_of_shapes.seek(shape) {
            return Some(Label::Product(p));
        }
        let tag = self.next_tag();
        if !shape.location().is_identity() {
            let product = self.add_shape_only(&shape.located(Location::default())).and_then(|l| self.product_of(l))?;
            let place = self.instances.len();
            let name = self.name_of_link(product);
            self.instances.push(Component { product, location: shape.location().clone(), name, tag, ..Component::default() });
            self.products[product].users.push(Label::Instance(place));
            return Some(Label::Instance(place));
        }
        let place = self.products.len();
        self.products_of_shapes.add(shape, place);
        let mut parts = MapOfShape::new();
        let mut todo: Vec<Shape> = Children::of(shape).collect();
        while let Some(part) = todo.pop() {
            // What is there already was taken apart already.
            if parts.add(&part) {
                bind(&mut self.main_shapes, &part, place);
                if !part.location().is_identity() {
                    bind(&mut self.main_shapes, &part.located(Location::default()), place);
                }
                todo.extend(Children::of(&part));
            }
        }
        self.products.push(Product {
            name: name_of_type(shape.shape_type()).into(),
            shape: shape.clone(),
            tag,
            parts,
            ..Product::default()
        });
        Some(Label::Product(place))
    }

    /// `AddComponent`: makes the product `assembly` an assembly, if it is none. `None`: there is no such product.
    pub fn add_component(&mut self, assembly: usize, product: usize, location: Location) -> Option<Label> {
        if assembly >= self.products.len() || product >= self.products.len() {
            return None;
        }
        let name = self.name_of_link(product);
        let components = &mut self.products[assembly].components;
        let label = Label::Component(assembly, components.len());
        components.push(Component { product, location, name, ..Component::default() });
        self.products[product].users.push(label);
        if let Some(shape) = self.shape_of(label) {
            self.shape_labels.add(&shape, label);
        }
        Some(label)
    }

    /// `AddSubShape`: the label of a part of a product, a new one if there is none. `None`: it is no part of it, or the
    /// product is an assembly.
    pub fn add_sub_shape(&mut self, product: usize, sub: &Shape) -> Option<Label> {
        let p = self.products.get_mut(product).filter(|p| !p.is_assembly())?;
        if sub.is_null() {
            return None;
        }
        let mut sub = sub.clone();
        if !p.parts.contains(&sub) {
            // A part of a compound that is known without its place in it.
            if !sub.location().is_identity() || p.shape.is_null() {
                return None;
            }
            sub = Children::of(&p.shape).find(|s| s.located(Location::default()).is_same(&sub))?;
        }
        if let Some(&i) = p.sub_shapes_of.seek(&sub) {
            return Some(Label::SubShape(product, i));
        }
        let place = p.sub_shapes.len();
        p.sub_shapes_of.add(&sub, place);
        p.sub_shapes.push(SubShape { shape: sub, ..SubShape::default() });
        Some(Label::SubShape(product, place))
    }

    /// `SetShape` for a part of a product.
    pub(super) fn set_sub_shape(&mut self, label: Label, shape: &Shape) {
        let Label::SubShape(p, i) = label else { return };
        let Some(product) = self.products.get_mut(p) else { return };
        if let Some(there) = product.sub_shapes.get_mut(i) {
            there.shape = shape.clone();
            bind(&mut product.sub_shapes_of, shape, i);
            self.shape_labels.add(shape, label);
        }
    }

    /// `FindShape`: the product with this shape, wherever that lies.
    pub fn find_shape(&self, shape: &Shape) -> Option<usize> {
        if shape.is_null() {
            return None;
        }
        self.products_of_shapes.seek(&shape.located(Location::default())).copied()
    }

    /// The instance or component whose shape this is, of those that stand for `product`.
    fn user_at(&self, product: usize, shape: &Shape) -> Option<Label> {
        let at = |&&u: &&Label| self.component(u).is_some_and(|c| c.location == *shape.location());
        self.products[product].users.iter().find(at).copied()
    }

    /// `SearchUsingMap`. A shape that is a part of a product gets a label there if `find_sub_shape`.
    pub fn search_using_map(&mut self, shape: &Shape, find_without_loc: bool, find_sub_shape: bool) -> Option<Label> {
        if shape.is_null() {
            return None;
        }
        if let Some(&label) = self.shape_labels.seek(shape) {
            return Some(label);
        }
        if let Some(&label) = self.shape_labels.seek(&shape.located(Location::default())) {
            if let Label::Product(p) = label {
                if let Some(user) = self.user_at(p, shape).filter(|_| self.products[p].shape.is_partner(shape)) {
                    return Some(user);
                }
            }
            if find_without_loc {
                return Some(label);
            }
        }
        if !find_sub_shape {
            return None;
        }
        let main = *self.main_shapes.seek(shape)?;
        self.add_sub_shape(main, shape)
    }

    /// `Search`, but for parts of products. `find_component`: also a component of an assembly. (An instance at the top is not
    /// found, as OCCT does not: it looks for a product with that shape and that location.)
    pub fn search(&self, shape: &Shape, find_component: bool) -> Option<Label> {
        let product = self.find_shape(shape)?;
        if find_component && !shape.location().is_identity() {
            let users = self.products[product].users.iter().copied();
            // The first one in the order of the assemblies.
            let is_it = |&u: &Label| self.component(u).is_some_and(|c| c.location == *shape.location());
            let first = users.filter(is_it).filter_map(|u| match u {
                Label::Component(p, i) => Some((self.products[p].tag, i, u)),
                _ => None,
            });
            if let Some((_, _, label)) = first.min() {
                return Some(label);
            }
        }
        Some(Label::Product(product))
    }

    /// `Search`: a shape that is a part of a product gets a label there.
    pub fn search_part(&mut self, shape: &Shape) -> Option<Label> {
        if let Some(label) = self.search(shape, true) {
            return Some(label);
        }
        let main = self.products.iter().position(|p| !p.is_assembly() && p.parts.contains(shape))?;
        self.add_sub_shape(main, shape)
    }

    /// `UpdateAssemblies`: makes the compounds of the assemblies anew where the components have changed.
    pub fn update_assemblies(&mut self) -> Result<()> {
        // Which assemblies were made anew. One that is being looked at counts as not changed: it holds itself.
        let mut updated = vec![None; self.products.len()];
        for label in self.free_shapes() {
            let Some(root) = self.product_of(label).filter(|&p| updated[p].is_none()) else { continue };
            // The components of each assembly are looked at before it.
            let mut way = vec![(root, 0)];
            while let Some((p, i)) = way.last_mut() {
                let p = *p;
                if updated[p].is_none() && *i == 0 {
                    updated[p] = Some(false);
                }
                if let Some(below) = self.products[p].components.get(*i).map(|c| c.product) {
                    *i += 1;
                    if self.products[below].is_assembly() && updated[below].is_none() {
                        way.push((below, 0));
                    }
                    continue;
                }
                way.pop();
                if self.products[p].is_assembly() {
                    updated[p] = Some(self.update_component(p, &updated)?);
                }
            }
        }
        Ok(())
    }

    /// `updateComponent` for one assembly whose components are up to date.
    fn update_component(&mut self, p: usize, updated: &[Option<bool>]) -> Result<bool> {
        let product = &self.products[p];
        let old: Vec<Shape> = Children::of(&product.shape).collect();
        let shapes: Vec<Shape> = self.components(p).filter_map(|c| self.shape_of(c)).collect();
        let is_there = |(i, s): (usize, &Shape)| old.get(i) == Some(s) || old.contains(s);
        let changed = old.len() != product.components.len()
            || product.components.iter().zip(shapes.iter().enumerate()).any(|(c, s)| {
                if self.products[c.product].is_assembly() {
                    updated[c.product] == Some(true)
                } else {
                    !is_there(s)
                }
            });
        if !changed {
            return Ok(false);
        }
        let compound: Shape = Builder.make_compound().into();
        for shape in &shapes {
            Builder.add(&compound, shape)?;
        }
        let old = std::mem::replace(&mut self.products[p].shape, compound);
        let at = self.products_of_shapes.find_index(&old);
        if at > 0 {
            self.products_of_shapes.remove_from_index(at);
        }
        self.products_of_shapes.add(&self.products[p].shape, p);
        Ok(true)
    }

    // ---- colours ----

    /// `XCAFDoc_ColorTool::SetColor`.
    pub fn set_color(&mut self, of: impl Into<Styled>, color: impl Into<ColorRgba>, kind: ColorType) {
        let color = color.into();
        let color = match self.colors.iter().find(|c| **c == color) {
            Some(there) => *there,
            None => {
                self.colors.push(color);
                color
            }
        };
        if let Some(style) = self.style_mut(of.into()) {
            match kind {
                ColorType::Generic => style.generic = Some(color),
                ColorType::Surface => style.surface = Some(color),
                ColorType::Curve => style.curve = Some(color),
            }
        }
    }

    /// `XCAFDoc_ColorTool::SetVisibility`.
    pub fn set_visibility(&mut self, of: impl Into<Styled>, visible: bool) {
        if let Some(style) = self.style_mut(of.into()) {
            style.visible = visible;
        }
    }

    /// `FindComponent`: the way down through the assemblies to a shape that lies where that way leads. Empty: there is none.
    pub fn find_component(&self, shape: &Shape) -> Result<Vec<Label>> {
        let Some(product) = self.find_shape(shape) else { return Ok(Vec::new()) };
        let at_origin = shape.located(Location::default());
        let mut left = MOST_WAYS;
        for &user in &self.products[product].users {
            let mut path = Vec::new();
            if self.check_for_shape(shape, &at_origin, user, &mut path, &mut left)? {
                path.reverse();
                return Ok(path);
            }
        }
        Ok(Vec::new())
    }

    /// `checkForShape`: goes up from `user`. `path` leads from the bottom up.
    fn check_for_shape(
        &self,
        shape: &Shape,
        below: &Shape,
        user: Label,
        path: &mut Vec<Label>,
        left: &mut usize,
    ) -> Result<bool> {
        *left -= 1;
        if *left == 0 || path.len() > 1000 {
            return Err(StepError::Limit("too many ways lead through the assemblies of the file".into()));
        }
        let placed = below.moved(&self.location(user));
        path.push(user);
        if shape.orientation() == placed.orientation() && same_place(shape.location(), placed.location()) {
            return Ok(true);
        }
        if let Label::Component(assembly, _) = user {
            for &above in &self.products[assembly].users {
                if self.check_for_shape(shape, &placed, above, path, left)? {
                    return Ok(true);
                }
            }
        }
        path.pop();
        Ok(false)
    }

    /// `FindSHUO`: the style for this way down.
    pub fn find_shuo(&self, path: &[Label]) -> Option<usize> {
        self.instance_styles.iter().position(|s| s.path == path)
    }

    /// `SetSHUO`: a new style for a way down. `None`: it is too short, or something on it is no component.
    pub fn set_shuo(&mut self, path: Vec<Label>) -> Option<usize> {
        if path.len() < 2 || !path.iter().all(|&l| matches!(l, Label::Component(..)) && self.component(l).is_some()) {
            return None;
        }
        self.instance_styles.push(InstanceStyle { path, style: Style::default() });
        Some(self.instance_styles.len() - 1)
    }

    /// `XCAFDoc_ColorTool::SetInstanceColor`: colours a component where its shape lies in the whole tree. `false`: there is
    /// no component at that place.
    pub fn set_instance_color(&mut self, shape: &Shape, kind: ColorType, color: impl Into<ColorRgba>) -> Result<bool> {
        let path = self.find_component(shape)?;
        let of = match (self.find_shuo(&path), &path[..]) {
            (Some(there), _) => Styled::InstanceStyle(there),
            (None, []) => return Ok(false),
            (None, &[one]) => Styled::Label(one),
            (None, _) => match self.set_shuo(path) {
                Some(new) => Styled::InstanceStyle(new),
                None => return Ok(false),
            },
        };
        self.set_color(of, color, kind);
        Ok(true)
    }

    // ---- layers ----

    /// `XCAFDoc_LayerTool::AddLayer`: the layer of this name that is seen or not, a new one if there is none.
    pub fn add_layer(&mut self, name: &str, visible: bool) -> usize {
        if let Some(there) = self.layers.iter().position(|l| l.name == name && l.visible == visible) {
            return there;
        }
        self.layers.push(Layer { name: name.into(), visible: true, members: Vec::new() });
        self.layers.len() - 1
    }

    /// The layers of a label (`XCAFDoc_LayerTool::GetLayers`).
    pub fn layers_of(&self, label: Label) -> impl Iterator<Item = &Layer> {
        self.layers.iter().filter(move |l| l.members.contains(&label))
    }
}
