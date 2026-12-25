// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_RenderingProperties`: colour, transparency and reflectance of a surface.
//!
//! The functions for `XCAFDoc_VisMaterial` are left out: the document has colours, no materials.

use super::Styles;
use crate::entities::step_visual::*;
use crate::entities::{Handle, Ref, ToAny};
use crate::error::Result;
use crate::step_caf_control::{Color, ColorRgba};
use crate::step_data::StepModel;

/// A reflectance that is `None` is not defined.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RenderingProperties {
    pub surface_color: Color,
    pub transparency: f64,
    pub rendering_method: ShadingSurfaceMethod,
    pub is_defined: bool,
    pub ambient_reflectance: Option<f64>,
    pub diffuse_reflectance: Option<f64>,
    pub specular_reflectance: Option<f64>,
    pub specular_exponent: Option<f64>,
    pub specular_colour: Option<Color>,
}

impl Default for RenderingProperties {
    fn default() -> Self {
        Self {
            surface_color: Color::WHITE,
            transparency: 0.,
            rendering_method: ShadingSurfaceMethod::NormalShading,
            is_defined: false,
            ambient_reflectance: None,
            diffuse_reflectance: None,
            specular_reflectance: None,
            specular_exponent: None,
            specular_colour: None,
        }
    }
}

impl RenderingProperties {
    /// `GetRGBAColor`.
    pub fn rgba(&self) -> ColorRgba {
        ColorRgba { rgb: self.surface_color, alpha: (1. - self.transparency) as f32 }
    }

    /// `Init` for a colour. The opacity of a `Quantity_ColorRGBA` is one minus the transparency.
    pub fn from_color(surface_color: Color, transparency: f64) -> Self {
        Self { surface_color, transparency, is_defined: true, ..Self::default() }
    }

    /// `Init` for a colour of a file.
    pub fn from_step_color(model: &StepModel, color: Handle<Colour>, transparency: f64) -> Result<Self> {
        let decoded = if color.is_some() { Styles::decode_color(model, color)? } else { None };
        Ok(Self {
            surface_color: decoded.unwrap_or(Color::WHITE),
            transparency,
            is_defined: decoded.is_some(),
            ..Self::default()
        })
    }

    /// `Init` for what a file says.
    pub fn from_step(model: &StepModel, style: Ref<SurfaceStyleRenderingWithProperties>) -> Result<Self> {
        let style = &model[style];
        let mut p = Self::from_step_color(model, style.base.surface_colour, 0.)?;
        p.rendering_method = style.base.rendering_method;
        for &property in &style.properties {
            if let Some(t) = model.get::<SurfaceStyleTransparent>(property) {
                p.transparency = t.transparency;
                p.is_defined = true;
            }
            if let Some(a) = model.get::<SurfaceStyleReflectanceAmbient>(property) {
                p.ambient_reflectance = Some(a.ambient_reflectance);
                p.is_defined = true;
            }
            if let Some(d) = model.get::<SurfaceStyleReflectanceAmbientDiffuse>(property) {
                p.diffuse_reflectance = Some(d.diffuse_reflectance);
            }
            if let Some(s) = model.get::<SurfaceStyleReflectanceAmbientDiffuseSpecular>(property) {
                p.specular_reflectance = Some(s.specular_reflectance);
                p.specular_exponent = Some(s.specular_exponent);
                p.specular_colour = Styles::decode_color(model, s.specular_colour)?;
            }
        }
        Ok(p)
    }

    /// `CreateRenderingProperties`. `color`: an entity to take for the colour, instead of a new one.
    pub fn create(&self, model: &mut StepModel, color: Handle<Colour>) -> Handle<SurfaceStyleRenderingWithProperties> {
        if !self.is_defined {
            return None;
        }
        let color = color.unwrap_or_else(|| Styles::encode_color(model, self.surface_color));
        let transparent = model.make(SurfaceStyleTransparent { transparency: self.transparency });
        let mut properties = vec![RenderingPropertiesSelect(transparent.to_any())];

        let ambient = self.ambient_reflectance.map(|a| SurfaceStyleReflectanceAmbient { ambient_reflectance: a });
        let reflectance = match (ambient, self.diffuse_reflectance, self.specular_reflectance) {
            (Some(ambient), None, None) => model.make(ambient).to_any(),
            (Some(base), Some(diffuse_reflectance), None) => {
                model.make(SurfaceStyleReflectanceAmbientDiffuse { base, diffuse_reflectance }).to_any()
            }
            (Some(base), Some(diffuse_reflectance), Some(specular_reflectance)) => {
                match (self.specular_exponent, self.specular_colour) {
                    (Some(specular_exponent), Some(color)) => {
                        let specular_colour = Some(Styles::encode_color(model, color));
                        let base = SurfaceStyleReflectanceAmbientDiffuse { base, diffuse_reflectance };
                        let all = SurfaceStyleReflectanceAmbientDiffuseSpecular {
                            base,
                            specular_reflectance,
                            specular_exponent,
                            specular_colour,
                        };
                        model.make(all).to_any()
                    }
                    _ => None,
                }
            }
            _ => None,
        };
        if reflectance.is_some() {
            properties.push(RenderingPropertiesSelect(reflectance));
        }
        Some(model.make(SurfaceStyleRenderingWithProperties {
            base: SurfaceStyleRendering { rendering_method: self.rendering_method, surface_colour: Some(color) },
            properties,
        }))
    }
}
