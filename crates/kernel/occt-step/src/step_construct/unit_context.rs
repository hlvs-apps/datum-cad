// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_UnitContext`: the units and the precision of a representation.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::destep::LengthUnit;
use crate::entities::step_basic::*;
use crate::entities::step_geom::GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx;
use crate::entities::step_repr::{GlobalUncertaintyAssignedContext, GlobalUnitAssignedContext, RepresentationContext};
use crate::entities::{text, Handle, Ref, ToAny};
use crate::error::{Result, StepError};
use crate::step_data::{MemberClass, SelectMember, StepFactors, StepModel};

/// What was found in a context. A value that is `None` was not there: `LengthDone() == false`, and `LengthFactor()` is 0;
/// `HasUncertainty() == false`, and `Uncertainty()` is the largest number.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct UnitContext {
    pub length_factor: Option<f64>,
    pub plane_angle_factor: Option<f64>,
    pub solid_angle_factor: Option<f64>,
    pub area_factor: Option<f64>,
    pub volume_factor: Option<f64>,
    pub uncertainty: Option<f64>,
}

impl UnitContext {
    /// `Init` and `Value`: the context of what is written, with the unit of the parameters.
    pub fn make(
        model: &mut StepModel,
        tol3d: f64,
        factors: &StepFactors,
    ) -> Ref<GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx> {
        let milli = Some(SiPrefix::Milli);
        // The prefix of the metre, or the name of the unit and what it is in millimetres.
        let (prefix, converted) = match model.parameters.write_unit {
            LengthUnit::Inch => (milli, Some(("INCH", 25.4))),
            LengthUnit::Millimeter => (milli, None),
            LengthUnit::Foot => (milli, Some(("FOOT", 304.8))),
            LengthUnit::Mile => (milli, Some(("MILE", 1609344.))),
            LengthUnit::Meter => (None, None),
            LengthUnit::Kilometer => (Some(SiPrefix::Kilo), None),
            LengthUnit::Mil => (milli, Some(("MIL", 0.0254))),
            LengthUnit::Micron => (Some(SiPrefix::Micro), None),
            LengthUnit::Centimeter => (Some(SiPrefix::Centi), None),
            LengthUnit::Microinch => (milli, Some(("MICROINCH", 0.0000254))),
        };
        let si = |prefix, name| SiUnit { base: NamedUnit::default(), prefix, name };
        let metre = model.make(SiUnitAndLengthUnit { base: si(prefix, SiUnitName::Metre) });
        let length: Ref<NamedUnit> = if let Some((name, scale)) = converted {
            let value = model.make(SelectMember::named_real(MemberClass::Measure, "LENGTH_UNIT", scale));
            let base = MeasureWithUnit { value_component: Some(value), unit_component: Unit(metre.to_any()) };
            let measure = model.make(LengthMeasureWithUnit { base });
            let exponents = model.make(DimensionalExponents { length_exponent: 1., ..Default::default() });
            let base = NamedUnit { dimensions: Some(exponents) };
            let base = ConversionBasedUnit { base, name: text(name), conversion_factor: measure.to_any() };
            model.make(ConversionBasedUnitAndLengthUnit { base }).into()
        } else {
            metre.into()
        };
        let radian = model.make(SiUnitAndPlaneAngleUnit { base: si(None, SiUnitName::Radian) });
        let steradian = model.make(SiUnitAndSolidAngleUnit { base: si(None, SiUnitName::Steradian) });

        let value = SelectMember::named_real(MemberClass::Measure, "LENGTH_MEASURE", tol3d / factors.length_factor);
        let value = model.make(value);
        let tolerance = model.make(UncertaintyMeasureWithUnit {
            base: MeasureWithUnit { value_component: Some(value), unit_component: Unit(length.to_any()) },
            name: text("distance_accuracy_value"),
            description: text("confusion accuracy"),
        });
        model.make(GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx {
            base: RepresentationContext {
                context_identifier: text("Context #1"),
                context_type: text("3D Context with UNIT and UNCERTAINTY"),
            },
            coordinate_space_dimension: 3,
            uncertainty: vec![Some(tolerance)],
            units: vec![Some(length), Some(radian.into()), Some(steradian.into())],
        })
    }

    /// `ComputeFactors`: reads all units of a context. The status says what is wrong, see [`UnitContext::status_message`].
    pub fn compute_factors(
        &mut self,
        model: &StepModel,
        context: Handle<GlobalUnitAssignedContext>,
        factors: &StepFactors,
    ) -> Result<i32> {
        Err(StepError::NotImplemented("STEPConstruct_UnitContext::ComputeFactors(StepRepr_GlobalUnitAssignedContext)"))
    }

    /// `ComputeFactors` for one unit.
    pub fn compute_factors_of_unit(&mut self, model: &StepModel, unit: Handle<NamedUnit>, factors: &StepFactors) -> Result<i32> {
        Err(StepError::NotImplemented("STEPConstruct_UnitContext::ComputeFactors(StepBasic_NamedUnit)"))
    }

    /// `ComputeTolerance`.
    pub fn compute_tolerance(&mut self, model: &StepModel, context: Handle<GlobalUncertaintyAssignedContext>) -> Result<i32> {
        Err(StepError::NotImplemented("STEPConstruct_UnitContext::ComputeTolerance"))
    }

    fn si_unit_name_factor(model: &StepModel, unit: Ref<SiUnit>) -> Result<Option<f64>> {
        Err(StepError::NotImplemented("STEPConstruct_UnitContext::SiUnitNameFactor"))
    }

    pub fn status_message(status: i32) -> &'static str {
        match status {
            0 => "",
            1 => "No GlobalUnitAssignedContext, default taken",
            2 => "No LengthMeasureWithUnit, default taken",
            3 => "No SiUnit for LengthMeasure undefined, default taken",
            4 => "No PlaneAngleMeasureWithUnit, default taken",
            5 => "No SiUnit for PlaneAngleMeasure undefined, default taken",
            6 => "No SolidAngleMeasureWithUnit, default taken",
            7 => "No SiUnit for SolidAngleMeasure undefined, default taken",
            11 => "Length Unit not recognized, default taken",
            12 => "Plane Angle Unit not recognized, default taken",
            13 => "Solid Angle Unit not recognized, default taken",
            14 => "At least one unit is twice defined",
            40 => "Bad GlobalUncertaintyAssignedContext, default unit taken",
            _ => "Badly defined units, default taken",
        }
    }

    pub fn convert_si_prefix(prefix: SiPrefix) -> f64 {
        match prefix {
            SiPrefix::Exa => 1e18,
            SiPrefix::Peta => 1e15,
            SiPrefix::Tera => 1e12,
            SiPrefix::Giga => 1e9,
            SiPrefix::Mega => 1e6,
            SiPrefix::Kilo => 1e3,
            SiPrefix::Hecto => 1e2,
            SiPrefix::Deca => 1e1,
            SiPrefix::Deci => 1e-1,
            SiPrefix::Centi => 1e-2,
            SiPrefix::Milli => 1e-3,
            SiPrefix::Micro => 1e-6,
            SiPrefix::Nano => 1e-9,
            SiPrefix::Pico => 1e-12,
            SiPrefix::Femto => 1e-15,
            SiPrefix::Atto => 1e-18,
        }
    }
}
