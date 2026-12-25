// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepData_SelectMember` and the classes derived from it: a value where a select type also takes entities, like
//! `LENGTH_MEASURE(5.)`.

use std::any::Any as StdAny;

use crate::entities::{step_visual::MarkerType, step_visual::NullStyle, EntityClass, ClassId, Entity, EnumText, Logical};

/// The C++ classes, each with its own rules about names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MemberClass {
    /// `StepData_SelectInt`: a number, a truth value or an enumeration, without a name.
    Int,
    /// `StepData_SelectReal`: a real without a name.
    Real,
    /// `StepData_SelectNamed`: any value with any name.
    Named,
    /// `StepData_SelectArrReal`.
    ArrReal,
    /// `StepBasic_MeasureValueMember`: a real with one of the names of measures.
    Measure,
    /// `StepBasic_SizeMember`.
    Size,
    /// `StepGeom_TrimmingMember`.
    Trimming,
    /// `StepVisual_MarkerMember`.
    Marker,
    /// `StepVisual_NullStyleMember`.
    NullStyle,
}

/// What a value is: `Kind()`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MemberKind {
    #[default]
    None,
    Integer,
    Boolean,
    Logical,
    Enum,
    Real,
    String,
    /// 8 in C++: a list of reals.
    Any,
}

const MEASURES: [&str; 16] = [
    "LENGTH_MEASURE",
    "TIME_MEASURE",
    "PLANE_ANGLE_MEASURE",
    "SOLID_ANGLE_MEASURE",
    "RATIO_MEASURE",
    "PARAMETER_VALUE",
    "CONTEXT_DEPENDANT_MEASURE",
    "POSITIVE_LENGTH_MEASURE",
    "POSITIVE_PLANE_ANGLE_MEASURE",
    "POSITIVE_RATIO_MEASURE",
    "AREA_MEASURE",
    "VOLUME_MEASURE",
    "MASS_MEASURE",
    "THERMODYNAMIC_TEMPERATURE_MEASURE",
    "COUNT_MEASURE",
    "NUMERIC_MEASURE",
];

/// A value with, perhaps, a name. In C++ it is an object like the entities, shared and counted as one of them where a
/// select type holds it; so it lies among them here, too.
#[derive(Clone, Debug, PartialEq)]
pub struct SelectMember {
    class: MemberClass,
    name: Box<str>,
    kind: MemberKind,
    int: i32,
    real: f64,
    text: Box<str>,
    reals: Vec<f64>,
}

impl Default for SelectMember {
    fn default() -> Self {
        Self::new(MemberClass::Named)
    }
}

impl SelectMember {
    pub fn new(class: MemberClass) -> Self {
        Self { class, name: "".into(), kind: MemberKind::None, int: 0, real: 0., text: "".into(), reals: Vec::new() }
    }

    /// A real with a name, as `SetReal(value, name)` of a select type makes it.
    pub fn named_real(class: MemberClass, name: &str, value: f64) -> Self {
        let mut m = Self::new(class);
        m.set_name(name);
        m.set_real(value);
        m
    }

    pub fn member_class(&self) -> MemberClass {
        self.class
    }

    pub fn has_name(&self) -> bool {
        match self.class {
            MemberClass::Int | MemberClass::Real | MemberClass::NullStyle => false,
            MemberClass::Named | MemberClass::ArrReal | MemberClass::Measure => !self.name.is_empty(),
            MemberClass::Size | MemberClass::Trimming | MemberClass::Marker => true,
        }
    }

    pub fn name(&self) -> &str {
        match self.class {
            MemberClass::Int | MemberClass::Real | MemberClass::NullStyle => "",
            MemberClass::Named | MemberClass::ArrReal | MemberClass::Measure => &self.name,
            MemberClass::Size => "POSITIVE_LENGTH_MEASURE",
            MemberClass::Trimming => "PARAMETER_VALUE",
            MemberClass::Marker => "MARKER_TYPE",
        }
    }

    /// Whether it takes the name.
    pub fn set_name(&mut self, name: &str) -> bool {
        match self.class {
            MemberClass::Int | MemberClass::Real | MemberClass::NullStyle => return false,
            MemberClass::Size | MemberClass::Trimming | MemberClass::Marker => {}
            MemberClass::Measure if !name.is_empty() && !MEASURES.contains(&name) => return false,
            _ => self.name = name.into(),
        }
        true
    }

    pub fn kind(&self) -> MemberKind {
        match self.class {
            MemberClass::Real | MemberClass::Measure | MemberClass::Size | MemberClass::Trimming => MemberKind::Real,
            MemberClass::ArrReal => MemberKind::Any,
            _ => self.kind,
        }
    }

    fn set_kind(&mut self, kind: MemberKind) {
        match self.class {
            MemberClass::Int | MemberClass::Marker | MemberClass::NullStyle => self.kind = kind,
            MemberClass::Named | MemberClass::ArrReal => {
                (self.kind, self.int, self.real, self.text) = (kind, 0, 0., "".into());
            }
            _ => {}
        }
    }

    pub fn int(&self) -> i32 {
        self.int
    }

    fn set_int(&mut self, value: i32) {
        match self.class {
            MemberClass::Int | MemberClass::Marker | MemberClass::NullStyle | MemberClass::Named | MemberClass::ArrReal => {
                self.int = value;
            }
            _ => {}
        }
    }

    pub fn set_integer(&mut self, value: i32) {
        self.set_kind(MemberKind::Integer);
        self.set_int(value);
    }

    pub fn boolean(&self) -> bool {
        self.int > 0
    }

    pub fn logical(&self) -> Logical {
        match self.int {
            0 => Logical::False,
            1 => Logical::True,
            _ => Logical::Unknown,
        }
    }

    pub fn set_logical(&mut self, value: Logical) {
        self.set_kind(MemberKind::Logical);
        self.set_int(value as i32);
    }

    pub fn real(&self) -> f64 {
        self.real
    }

    pub fn set_real(&mut self, value: f64) {
        match self.class {
            MemberClass::Int | MemberClass::Marker | MemberClass::NullStyle => {}
            MemberClass::Named | MemberClass::ArrReal => {
                self.set_kind(MemberKind::Real);
                self.real = value;
            }
            _ => self.real = value,
        }
    }

    pub fn string(&self) -> &str {
        &self.text
    }

    pub fn set_string(&mut self, value: &str) {
        if matches!(self.class, MemberClass::Named | MemberClass::ArrReal) {
            if self.kind != MemberKind::Enum {
                self.set_kind(MemberKind::String);
            }
            self.text = value.into();
        }
    }

    pub fn enum_text(&self) -> &str {
        match self.class {
            MemberClass::Marker => MARKERS.get(self.int as usize).map_or("", |m| m.text()),
            MemberClass::NullStyle if self.int == 0 => NullStyle::Null.text(),
            MemberClass::NullStyle => "",
            _ => &self.text,
        }
    }

    pub fn set_enum(&mut self, value: i32, text: &str) {
        self.set_kind(MemberKind::Enum);
        self.set_int(value);
        if !text.is_empty() {
            self.set_enum_text(text);
        }
    }

    pub fn set_enum_text(&mut self, text: &str) {
        match self.class {
            MemberClass::Marker => {
                if let Some(i) = MARKERS.iter().position(|m| m.text() == text) {
                    self.int = i as i32;
                }
            }
            MemberClass::NullStyle => {
                if text == NullStyle::Null.text() {
                    self.int = 0;
                }
            }
            _ => self.set_string(text),
        }
    }

    pub fn reals(&self) -> &[f64] {
        &self.reals
    }

    pub fn set_reals(&mut self, values: Vec<f64>) {
        self.reals = values;
    }

    /// `Matches`: whether this is its name.
    pub fn matches(&self, name: &str) -> bool {
        self.name() == name
    }
}

const MARKERS: [MarkerType; 7] = [
    MarkerType::Dot,
    MarkerType::X,
    MarkerType::Plus,
    MarkerType::Asterisk,
    MarkerType::Ring,
    MarkerType::Square,
    MarkerType::Triangle,
];

impl EntityClass for SelectMember {
    const CLASS: ClassId = ClassId::SELECT_MEMBER;
}

impl Entity for SelectMember {
    fn class(&self) -> ClassId {
        match self.class {
            MemberClass::Int => ClassId::SELECT_INT,
            MemberClass::Real => ClassId::SELECT_REAL,
            MemberClass::Named => ClassId::SELECT_NAMED,
            MemberClass::ArrReal => ClassId::SELECT_ARR_REAL,
            MemberClass::Measure => ClassId::MEASURE_VALUE_MEMBER,
            MemberClass::Size => ClassId::SIZE_MEMBER,
            MemberClass::Trimming => ClassId::TRIMMING_MEMBER,
            MemberClass::Marker => ClassId::MARKER_MEMBER,
            MemberClass::NullStyle => ClassId::NULL_STYLE_MEMBER,
        }
    }
    fn as_any(&self) -> &dyn StdAny {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn StdAny {
        self
    }
}

impl MemberClass {
    /// Whether a select type whose own values are of this class takes `member` (`CaseMem`).
    pub(crate) fn takes(self, member: &SelectMember) -> bool {
        let kind = member.kind();
        match self {
            Self::Trimming => matches!(kind, MemberKind::None | MemberKind::Real) && member.matches("PARAMETER_VALUE"),
            Self::Marker => matches!(kind, MemberKind::None | MemberKind::Enum) && member.matches("MARKER_TYPE"),
            Self::Size => member.matches("POSITIVE_LENGTH_MEASURE"),
            _ => false,
        }
    }
}
