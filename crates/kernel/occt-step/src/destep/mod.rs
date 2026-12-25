// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `DESTEP_Parameters`: what can be set about reading and writing, instead of the global `Interface_Static`.

use crate::step_data::CodePage;

/// `ReadMode_SurfaceCurve`: which of the curves of an edge, in space or on its surfaces, is taken.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SurfaceCurveMode {
    #[default]
    Default,
    Prefer2d,
    Force2d,
    Prefer3d,
    Force3d,
}

/// `ReadMode_ProductContext`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ProductContext {
    #[default]
    All,
    Design,
    Analysis,
}

impl ProductContext {
    /// `GetString`.
    pub fn name(self) -> &'static str {
        match self {
            Self::All => "all",
            Self::Design => "design",
            Self::Analysis => "analysis",
        }
    }
}

/// `ReadMode_ShapeRepr`: which representations of a product are read.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ShapeRepr {
    #[default]
    All,
    AdvancedBrep,
    ManifoldSurface,
    GeometricallyBoundedSurface,
    FacetedBrep,
    EdgeBasedWireframe,
    GeometricallyBoundedWireframe,
}

/// `ReadMode_AssemblyLevel`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AssemblyLevel {
    #[default]
    All,
    Assembly,
    Structure,
    Shape,
}

/// `RWMode_Tessellated`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tessellated {
    Off,
    On,
    OnNoBRep,
}

/// `AngleUnitMode`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AngleUnit {
    #[default]
    File,
    Rad,
    Deg,
}

/// `WriteMode_PrecisionMode`: which tolerance of the shape stands in the file.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum WritePrecision {
    Least,
    #[default]
    Average,
    Greatest,
    Session,
}

/// `WriteMode_Assembly`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum WriteAssembly {
    Off,
    On,
    #[default]
    Auto,
}

/// `WriteMode_StepSchema`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StepSchema {
    Ap214Cd,
    Ap214Dis,
    Ap203,
    #[default]
    Ap214Is,
    Ap242Dis,
}

impl StepSchema {
    /// `StepAP214_Protocol::SchemaName`: what stands in `FILE_SCHEMA`.
    pub fn name(self) -> &'static str {
        match self {
            Self::Ap214Cd => "AUTOMOTIVE_DESIGN_CC2 { 1 2 10303 214 -1 1 5 4 }",
            Self::Ap214Dis => "AUTOMOTIVE_DESIGN { 1 2 10303 214 0 1 1 1 }",
            Self::Ap203 => "CONFIG_CONTROL_DESIGN",
            Self::Ap214Is => "AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }",
            Self::Ap242Dis => "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF {1 0 10303 442 1 1 4 }",
        }
    }
}

/// `STEPControl_StepModelType`: as what a shape is written.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StepModelType {
    #[default]
    AsIs,
    ManifoldSolidBrep,
    BrepWithVoids,
    FacetedBrep,
    FacetedBrepAndBrepWithVoids,
    ShellBasedSurfaceModel,
    GeometricCurveSet,
    Hybrid,
}

/// `UnitsMethods_LengthUnit`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LengthUnit {
    Inch,
    #[default]
    Millimeter,
    Foot,
    Mile,
    Meter,
    Kilometer,
    Mil,
    Micron,
    Centimeter,
    Microinch,
}

/// `DESTEP_Parameters`.
#[derive(Clone, Debug, PartialEq)]
pub struct Parameters {
    /// Continuity to which B-spline curves are cut up: 0, 1 or 2.
    pub read_bspline_continuity: u8,
    /// `ReadPrecisionMode`: the tolerance of the file (`false`) or [`Parameters::read_precision_val`].
    pub read_precision_user: bool,
    pub read_precision_val: f64,
    /// `ReadMaxPrecisionMode`: [`Parameters::read_max_precision_val`] is never exceeded.
    pub read_max_precision_forced: bool,
    pub read_max_precision_val: f64,
    pub read_same_param_mode: bool,
    pub read_surface_curve_mode: SurfaceCurveMode,
    /// In degrees.
    pub encode_reg_angle: f64,
    pub angle_unit: AngleUnit,
    pub read_product_mode: bool,
    pub read_product_context: ProductContext,
    pub read_shape_repr: ShapeRepr,
    pub read_tessellated: Tessellated,
    pub read_assembly_level: AssemblyLevel,
    pub read_relationship: bool,
    pub read_shape_aspect: bool,
    pub read_constr_relation: bool,
    pub read_subshape_names: bool,
    pub read_code_page: CodePage,
    pub read_nonmanifold: bool,
    pub read_ideas: bool,
    pub read_all_shapes: bool,
    pub read_root_transformation: bool,
    pub read_color: bool,
    pub read_name: bool,
    pub read_layer: bool,
    pub read_props: bool,
    pub read_metadata: bool,
    pub read_product_metadata: bool,
    pub write_precision_mode: WritePrecision,
    pub write_precision_val: f64,
    pub write_assembly: WriteAssembly,
    pub write_schema: StepSchema,
    pub write_tessellated: Tessellated,
    pub write_product_name: String,
    /// `WriteSurfaceCurMode`: whether curves on surfaces are written.
    pub write_surface_curve_mode: bool,
    pub write_unit: LengthUnit,
    /// `WriteVertexMode`: every free vertex by itself instead of all in one compound.
    pub write_vertex_single: bool,
    pub write_subshape_names: bool,
    pub write_color: bool,
    pub write_nonmanifold: bool,
    pub write_name: bool,
    pub write_layer: bool,
    pub write_props: bool,
    pub write_metadata: bool,
    pub write_material: bool,
    pub write_vis_material: bool,
    pub write_model_type: StepModelType,
    pub clean_duplicates: bool,
    pub write_scaling_trsf: bool,
}

/// What the class holds before anything is set.
impl Default for Parameters {
    fn default() -> Self {
        Self {
            read_bspline_continuity: 1,
            read_precision_user: false,
            read_precision_val: 0.0001,
            read_max_precision_forced: false,
            read_max_precision_val: 1.,
            read_same_param_mode: false,
            read_surface_curve_mode: SurfaceCurveMode::Default,
            encode_reg_angle: 0.57295779513,
            angle_unit: AngleUnit::File,
            read_product_mode: true,
            read_product_context: ProductContext::All,
            read_shape_repr: ShapeRepr::All,
            read_tessellated: Tessellated::On,
            read_assembly_level: AssemblyLevel::All,
            read_relationship: true,
            read_shape_aspect: true,
            read_constr_relation: false,
            read_subshape_names: false,
            read_code_page: CodePage::Utf8,
            read_nonmanifold: false,
            read_ideas: false,
            read_all_shapes: false,
            read_root_transformation: true,
            read_color: true,
            read_name: true,
            read_layer: true,
            read_props: true,
            read_metadata: true,
            read_product_metadata: false,
            write_precision_mode: WritePrecision::Average,
            write_precision_val: 0.0001,
            write_assembly: WriteAssembly::Auto,
            write_schema: StepSchema::Ap214Is,
            write_tessellated: Tessellated::OnNoBRep,
            write_product_name: String::new(),
            write_surface_curve_mode: true,
            write_unit: LengthUnit::Millimeter,
            write_vertex_single: false,
            write_subshape_names: false,
            write_color: true,
            write_nonmanifold: false,
            write_name: true,
            write_layer: true,
            write_props: true,
            write_metadata: true,
            write_material: true,
            write_vis_material: false,
            write_model_type: StepModelType::AsIs,
            clean_duplicates: false,
            write_scaling_trsf: true,
        }
    }
}

impl Parameters {
    /// `InitFromStatic` with the values that `Interface_Static` has when nobody sets any: what `STEPControl_Reader`,
    /// `STEPControl_Writer` and the `STEPCAFControl` classes work with.
    ///
    /// `read.iges.bspline.continuity` only exists once the IGES reader was used, and the four flags `write.color`,
    /// `write.name`, `write.layer` and `write.props` never do: they read as 0. `STEPCAFControl_Writer` does not ask them.
    pub fn from_static() -> Self {
        Self {
            read_bspline_continuity: 0,
            read_precision_val: 1e-3,
            encode_reg_angle: 0.01 * 180.0 / std::f64::consts::PI,
            write_precision_val: 1e-3,
            write_product_name: "Open CASCADE STEP translator 8.0".into(),
            write_color: false,
            write_name: false,
            write_layer: false,
            write_props: false,
            ..Self::default()
        }
    }
}
