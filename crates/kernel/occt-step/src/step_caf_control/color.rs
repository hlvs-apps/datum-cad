// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Quantity_Color`, as far as STEP uses it.

use crate::error::{Result, StepError};

/// A colour as OCCT keeps it: linear red, green and blue from 0 to 1.
#[derive(Clone, Copy, Debug, Default)]
pub struct Color {
    pub r: f32,
    pub g: f32,
    pub b: f32,
}

/// Two colours are the same if they are not further apart than this (`Quantity_Color::Epsilon`).
pub(super) const EPSILON: f64 = 0.0001;

impl PartialEq for Color {
    fn eq(&self, other: &Self) -> bool {
        let d = |a: f32, b: f32| (f64::from(a) - f64::from(b)).powi(2);
        d(self.r, other.r) + d(self.g, other.g) + d(self.b, other.b) <= EPSILON * EPSILON
    }
}

impl Color {
    pub const RED: Self = Self::rgb(1., 0., 0.);
    pub const GREEN: Self = Self::rgb(0., 1., 0.);
    pub const BLUE: Self = Self::rgb(0., 0., 1.);
    pub const YELLOW: Self = Self::rgb(1., 1., 0.);
    pub const MAGENTA: Self = Self::rgb(1., 0., 1.);
    pub const CYAN: Self = Self::rgb(0., 1., 1.);
    pub const BLACK: Self = Self::rgb(0., 0., 0.);
    pub const WHITE: Self = Self::rgb(1., 1., 1.);

    /// Linear values, as `Quantity_TOC_RGB`.
    pub const fn rgb(r: f32, g: f32, b: f32) -> Self {
        Self { r, g, b }
    }

    /// The values as they are in a file and on a screen (`Quantity_TOC_sRGB`). They have to lie between 0 and 1.
    pub fn from_srgb(rgb: [f64; 3]) -> Result<Self> {
        if rgb.iter().any(|c| !(0. ..=1.).contains(c)) {
            return Err(StepError::raised("Color out"));
        }
        let linear = |c: f64| (if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) }) as f32;
        Ok(Self { r: linear(rgb[0]), g: linear(rgb[1]), b: linear(rgb[2]) })
    }

    pub fn to_srgb(self) -> [f64; 3] {
        [self.r, self.g, self.b].map(|c| {
            let c = f64::from(c);
            if c <= 0.0031308 {
                c * 12.92
            } else {
                c.powf(1. / 2.4) * 1.055 - 0.055
            }
        })
    }
}
