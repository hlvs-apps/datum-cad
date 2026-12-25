// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The tree of products that is read from a file or written into one, in place of `TDocStd_Document` with `XCAFDoc_ShapeTool`,
//! `XCAFDoc_ColorTool` and `XCAFDoc_LayerTool`.
//!
//! A product is there once, however often it is used. An assembly has no shape of its own: it has components, each a product
//! and where it lies.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::Color;
use crate::error::{Result, StepError};
use occt_topo::{Location, Shape};

#[derive(Clone, Default)]
pub struct Document {
    pub products: Vec<Product>,
    /// What is not a component of anything (`GetFreeShapes`).
    pub roots: Vec<Component>,
    /// The unit of all lengths in millimetres (`XCAFDoc_LengthUnit`). `None`: the millimetre.
    pub length_unit: Option<f64>,
    /// Styles of a component for one place in the tree only (`SHUO`).
    pub instance_styles: Vec<InstanceStyle>,
}

#[derive(Clone, Default)]
pub struct Product {
    pub name: String,
    /// The shape without its location. Null in an assembly.
    pub shape: Shape,
    pub style: Style,
    pub layers: Vec<String>,
    /// Not empty: the product is an assembly.
    pub components: Vec<Component>,
    /// Parts of the shape with a name, colour or layer of their own.
    pub sub_shapes: Vec<SubShape>,
    /// The file in which the shape is, if it is not in this one.
    pub extern_file: Option<String>,
}

#[derive(Clone, Default)]
pub struct Component {
    /// The place of the product in [`Document::products`].
    pub product: usize,
    pub location: Location,
    pub name: String,
    pub style: Style,
    pub layers: Vec<String>,
}

#[derive(Clone, Default)]
pub struct SubShape {
    pub shape: Shape,
    pub name: String,
    pub style: Style,
    pub layers: Vec<String>,
}

/// Colours (`XCAFDoc_ColorType`, `XCAFPrs_Style`). `None`: that of what it belongs to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Style {
    pub generic: Option<Color>,
    pub surface: Option<Color>,
    /// The opacity of the surface, from 0 to 1.
    pub alpha: f32,
    pub curve: Option<Color>,
    pub visible: bool,
}

impl Default for Style {
    fn default() -> Self {
        Self { generic: None, surface: None, alpha: 1., curve: None, visible: true }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct InstanceStyle {
    /// The way down: a place in [`Document::roots`], then one in the components of each product.
    pub path: Vec<usize>,
    pub style: Style,
}

/// A place in the tree (`TDF_Label`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Label {
    Root(usize),
    Product(usize),
    /// A product and the place in its components.
    Component(usize, usize),
    /// A product and the place in its sub-shapes.
    SubShape(usize, usize),
}

impl Product {
    pub fn is_assembly(&self) -> bool {
        !self.components.is_empty()
    }
}

impl Document {
    /// The colours at a place, `None` if there is no such place.
    pub fn style_mut(&mut self, label: Label) -> Option<&mut Style> {
        Some(match label {
            Label::Root(i) => &mut self.roots.get_mut(i)?.style,
            Label::Product(p) => &mut self.products.get_mut(p)?.style,
            Label::Component(p, i) => &mut self.products.get_mut(p)?.components.get_mut(i)?.style,
            Label::SubShape(p, i) => &mut self.products.get_mut(p)?.sub_shapes.get_mut(i)?.style,
        })
    }

    /// The name at a place.
    pub fn name(&self, label: Label) -> Option<&str> {
        Some(match label {
            Label::Root(i) => &self.roots.get(i)?.name,
            Label::Product(p) => &self.products.get(p)?.name,
            Label::Component(p, i) => &self.products.get(p)?.components.get(i)?.name,
            Label::SubShape(p, i) => &self.products.get(p)?.sub_shapes.get(i)?.name,
        })
    }

    pub fn name_mut(&mut self, label: Label) -> Option<&mut String> {
        Some(match label {
            Label::Root(i) => &mut self.roots.get_mut(i)?.name,
            Label::Product(p) => &mut self.products.get_mut(p)?.name,
            Label::Component(p, i) => &mut self.products.get_mut(p)?.components.get_mut(i)?.name,
            Label::SubShape(p, i) => &mut self.products.get_mut(p)?.sub_shapes.get_mut(i)?.name,
        })
    }

    /// The product at a place: that of a component is the one it stands for (`GetReferredShape`).
    pub fn product_of(&self, label: Label) -> Option<usize> {
        match label {
            Label::Root(i) => Some(self.roots.get(i)?.product),
            Label::Component(p, i) => Some(self.products.get(p)?.components.get(i)?.product),
            Label::Product(p) | Label::SubShape(p, _) => Some(p),
        }
    }

    /// The shape of a product, that of an assembly as a compound of its components (`XCAFDoc_ShapeTool::GetShape`).
    /// `XCAFDoc_ShapeTool::GetShape`.
    pub fn shape_of(&self, label: Label) -> Result<Option<Shape>> {
        Err(StepError::NotImplemented("XCAFDoc_ShapeTool::GetShape"))
    }
}
