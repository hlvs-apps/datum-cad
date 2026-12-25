// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The entities of a STEP file: the classes of the packages `StepBasic`, `StepGeom`, `StepShape`, `StepRepr`,
//! `StepVisual`, `StepAP214` and `HeaderSection`, with what `RWStep*` does to them.
//!
//! `build.rs` makes all of them from `entities.tbl`. A class holds its base in the field `base` and derefs to it, so that
//! `plane.position` finds the field of `ElementarySurface` as `plane->Position()` does. The C++ reads fields through
//! functions of the same name: `BasisCurve()` is `basis_curve`, `NbItems()` is `items.len()`, `ItemsValue(i)` is
//! `items[i - 1]`, and a pair `HasScale()`, `Scale()` is one field `scale: Option<f64>`.

use std::any::Any as StdAny;
use std::fmt;
use std::hash::{Hash, Hasher};
use std::marker::PhantomData;
use std::num::NonZeroU32;

use crate::error::Result;
use crate::step_data::{ReadCx, StepWriter};

mod extra;
pub(crate) mod special;
mod value;

pub use value::{BoxCharacteristic, Coords, DirectionCount, EnumText, Grid, Logical, Text, text};

/// The classes of one package, made by `build.rs`.
macro_rules! package {
    ($(#[$doc:meta])* $name:ident) => {
        $(#[$doc])*
        #[allow(unused_assignments, unused_variables)]
        pub mod $name {
            #[allow(unused_imports)]
            use super::{
                special, Any, BoxCharacteristic, EntityClass, ClassId, Coords, DirectionCount, Entity, EnumText, Grid, Handle, Logical,
                Ref, SelectType, Shared, Text, ToAny,
            };
            #[allow(unused_imports)]
            use crate::error::Result;
            #[allow(unused_imports)]
            use crate::step_data::{MemberClass, ReadCx, SelectMember, StepWriter};
            include!(concat!(env!("OUT_DIR"), "/", stringify!($name), ".rs"));
        }
    };
}
package!(/// `StepBasic`: units, measures, products, people, dates, documents.
    step_basic);
package!(/// `StepGeom`: points, curves, surfaces.
    step_geom);
package!(/// `StepShape`: topology and the representations of shapes.
    step_shape);
package!(/// `StepRepr`: representations, contexts, assemblies, properties.
    step_repr);
package!(/// `StepVisual`: colours, styles, layers, tessellated geometry.
    step_visual);
package!(/// `StepAP214`: who made what when.
    step_ap214);
package!(/// `HeaderSection`: the header of the file.
    header_section);

/// The number of a class of entities: `Standard_Type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ClassId(pub(crate) u16);

impl ClassId {
    /// `StepData_UndefinedEntity`: what the reader does not know.
    pub const UNDEFINED_ENTITY: Self = Self(u16::MAX);
    /// `StepData_SelectMember` and what is derived from it. They are values, not entities, but lie beside them.
    pub const SELECT_MEMBER: Self = Self(u16::MAX - 1);
    pub const SELECT_INT: Self = Self(u16::MAX - 2);
    pub const SELECT_REAL: Self = Self(u16::MAX - 3);
    pub const SELECT_NAMED: Self = Self(u16::MAX - 4);
    pub const SELECT_ARR_REAL: Self = Self(u16::MAX - 5);
    pub const MEASURE_VALUE_MEMBER: Self = Self(u16::MAX - 6);
    pub const SIZE_MEMBER: Self = Self(u16::MAX - 7);
    pub const TRIMMING_MEMBER: Self = Self(u16::MAX - 8);
    pub const MARKER_MEMBER: Self = Self(u16::MAX - 9);
    pub const NULL_STYLE_MEMBER: Self = Self(u16::MAX - 10);

    pub(crate) fn info(self) -> Option<&'static ClassInfo> {
        CLASSES.get(usize::from(self.0))
    }

    /// The class it is derived from.
    pub fn base(self) -> Option<Self> {
        match self {
            Self::SELECT_INT | Self::SELECT_REAL | Self::SELECT_NAMED => Some(Self::SELECT_MEMBER),
            Self::SELECT_ARR_REAL => Some(Self::SELECT_NAMED),
            Self::MEASURE_VALUE_MEMBER | Self::SIZE_MEMBER | Self::TRIMMING_MEMBER => Some(Self::SELECT_REAL),
            Self::MARKER_MEMBER | Self::NULL_STYLE_MEMBER => Some(Self::SELECT_INT),
            _ => self.info()?.base,
        }
    }

    /// Whether it is `other` or derived from it (`IsKind`).
    pub fn is_kind(self, other: Self) -> bool {
        let mut at = Some(self);
        while let Some(c) = at {
            occt_parallel::tick();
            if c == other {
                return true;
            }
            at = c.base();
        }
        false
    }

    /// The name of the C++ class: `StepGeom_Plane`.
    pub fn name(self) -> &'static str {
        match self {
            Self::UNDEFINED_ENTITY => "StepData_UndefinedEntity",
            Self::SELECT_MEMBER => "StepData_SelectMember",
            Self::SELECT_INT => "StepData_SelectInt",
            Self::SELECT_REAL => "StepData_SelectReal",
            Self::SELECT_NAMED => "StepData_SelectNamed",
            Self::SELECT_ARR_REAL => "StepData_SelectArrReal",
            Self::MEASURE_VALUE_MEMBER => "StepBasic_MeasureValueMember",
            Self::SIZE_MEMBER => "StepBasic_SizeMember",
            Self::TRIMMING_MEMBER => "StepGeom_TrimmingMember",
            Self::MARKER_MEMBER => "StepVisual_MarkerMember",
            Self::NULL_STYLE_MEMBER => "StepVisual_NullStyleMember",
            _ => self.info().map_or("?", |i| i.name),
        }
    }

    /// The name in a file: `PLANE`. `?` for a class that has none of its own.
    pub fn step_type(self) -> &'static str {
        self.info().map_or("?", |i| i.step_type)
    }

    /// The class of the entities whose type in the file is `name`, long or short.
    pub fn of_step_type(name: &str) -> Option<Self> {
        let find = |n: &str| NAMES.binary_search_by_key(&n, |x| x.0).ok().map(|i| NAMES[i].1);
        find(name).or_else(|| find(long_name(name)?))
    }

    /// The class of a record of several types.
    pub fn of_step_types<'a>(names: impl Iterator<Item = &'a str>) -> Option<Self> {
        // No class has more parts than this, and a file may say anything.
        const MOST: usize = 8;
        let mut types: Vec<&str> = Vec::with_capacity(MOST);
        for n in names {
            if types.len() == MOST {
                return None;
            }
            types.push(long_name(n).unwrap_or(n));
        }
        types.sort_unstable();
        COMPLEX.binary_search_by(|x| x.0.cmp(&types[..])).ok().map(|i| COMPLEX[i].1)
    }
}

fn long_name(short: &str) -> Option<&'static str> {
    SHORT_NAMES.binary_search_by_key(&short, |x| x.0).ok().map(|i| SHORT_NAMES[i].1)
}

/// What the modules `RWStepAP214` and `RWHeaderSection` know about a class.
pub(crate) struct ClassInfo {
    pub name: &'static str,
    pub base: Option<ClassId>,
    pub step_type: &'static str,
    /// Written as a record of several types.
    pub complex: bool,
    /// The protocol knows it: it can be written.
    pub written: bool,
    /// An empty one. `None`: only a base for others.
    pub make: Option<fn() -> Box<dyn Entity>>,
}

include!(concat!(env!("OUT_DIR"), "/classes.rs"));

/// Any entity: `Standard_Transient`.
#[derive(Debug)]
pub struct Any;

/// The place of an entity in its [`StepModel`](crate::step_data::StepModel): what a handle that is not null is in C++.
/// `model[r]` is the entity. Two are equal if they are the same entity, not if two entities look alike.
///
/// A handle to a derived class turns into one to a base with `into()`; [`StepModel::cast`](crate::step_data::StepModel::cast)
/// goes the other way.
pub struct Ref<T = Any>(NonZeroU32, PhantomData<fn() -> T>);

/// A handle that may be null.
pub type Handle<T = Any> = Option<Ref<T>>;

impl<T> Ref<T> {
    pub(crate) fn new(index: usize) -> Option<Self> {
        u32::try_from(index + 1).ok().and_then(NonZeroU32::new).map(|n| Self(n, PhantomData))
    }

    pub(crate) fn index(self) -> usize {
        self.0.get() as usize - 1
    }

    pub(crate) fn retype<U>(self) -> Ref<U> {
        Ref(self.0, PhantomData)
    }

    pub fn any(self) -> Ref<Any> {
        self.retype()
    }
}

impl<T> Clone for Ref<T> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<T> Copy for Ref<T> {}
impl<T> PartialEq for Ref<T> {
    fn eq(&self, other: &Self) -> bool {
        self.0 == other.0
    }
}
impl<T> Eq for Ref<T> {}
impl<T> PartialOrd for Ref<T> {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}
impl<T> Ord for Ref<T> {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.cmp(&other.0)
    }
}
impl<T> Hash for Ref<T> {
    fn hash<H: Hasher>(&self, state: &mut H) {
        self.0.hash(state);
    }
}
impl<T> fmt::Debug for Ref<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "@{}", self.0)
    }
}

impl<T: EntityClass> From<Ref<T>> for Ref<Any> {
    fn from(r: Ref<T>) -> Self {
        r.any()
    }
}

/// Whatever leads to an entity: a handle, or a select type that holds one.
pub trait ToAny: Copy {
    fn to_any(self) -> Handle<Any>;
}
impl<T> ToAny for Ref<T> {
    fn to_any(self) -> Handle<Any> {
        Some(self.any())
    }
}
impl<T> ToAny for Handle<T> {
    fn to_any(self) -> Handle<Any> {
        self.map(Ref::any)
    }
}

/// An entity of a class that is only known when the program runs.
pub trait Entity: fmt::Debug + Send + Sync {
    /// Its class (`DynamicType`). On a base, reached through [`Entity::base`], the class of that base.
    fn class(&self) -> ClassId;
    fn as_any(&self) -> &dyn StdAny;
    fn as_any_mut(&mut self) -> &mut dyn StdAny;
    fn base(&self) -> Option<&dyn Entity> {
        None
    }
    fn base_mut(&mut self) -> Option<&mut dyn Entity> {
        None
    }
    /// `RWStep*::ReadStep`: fills it from record `num`.
    fn read_step(&mut self, _cx: &mut ReadCx, _num: i32) {}
    /// `RWStep*::WriteStep`: sends the parameters.
    fn write_step(&self, _w: &mut StepWriter) -> Result<()> {
        Ok(())
    }
    /// `RWStep*::Share`: the entities this one uses.
    fn fill_shared(&self, _list: &mut Vec<Ref<Any>>) {}
}

/// A class of entities that Rust knows by name.
pub trait EntityClass: Entity + StdAny {
    const CLASS: ClassId;
}

/// The part of `entity` that belongs to class `T`: itself, or one of its bases.
pub(crate) fn part_of<T: EntityClass>(entity: &dyn Entity) -> Option<&T> {
    let mut at = entity;
    loop {
        occt_parallel::tick();
        if let Some(t) = at.as_any().downcast_ref() {
            return Some(t);
        }
        at = at.base()?;
    }
}

pub(crate) fn part_of_mut<T: EntityClass>(entity: &mut dyn Entity) -> Option<&mut T> {
    if entity.as_any().is::<T>() {
        return entity.as_any_mut().downcast_mut();
    }
    part_of_mut(entity.base_mut()?)
}

/// What an entity uses, for [`Entity::fill_shared`].
pub trait Shared {
    fn share(&self, list: &mut Vec<Ref<Any>>);
}
impl<T> Shared for Handle<T> {
    fn share(&self, list: &mut Vec<Ref<Any>>) {
        list.extend(self.to_any());
    }
}
impl<T: Shared> Shared for Vec<T> {
    fn share(&self, list: &mut Vec<Ref<Any>>) {
        self.iter().for_each(|x| x.share(list));
    }
}
impl<T: Shared> Shared for Grid<T> {
    fn share(&self, list: &mut Vec<Ref<Any>>) {
        self.iter().for_each(|x| x.share(list));
    }
}

/// `StepData_SelectType`: a handle to one of several classes, or to a value ([`SelectMember`](crate::step_data::SelectMember)).
///
/// In C++ `SetValue` throws if the class does not fit. Here nothing stops `StyledItemTarget(Some(x))`; ask
/// [`StepModel::matches`](crate::step_data::StepModel::matches) where it matters. `select.StepShape_Face()` is `model.cast::<step_shape::Face>(select)`.
pub trait SelectType: Copy + Default + ToAny {
    /// The classes, their case numbers, and whether classes derived from them are left out.
    const CASES: &'static [(ClassId, i32, bool)];
    /// The kind of values it takes beside entities (`NewMember`).
    const MEMBER: Option<crate::step_data::MemberClass> = None;
    fn value(&self) -> Handle<Any>;
    fn from_value(value: Handle<Any>) -> Self;

    fn is_null(&self) -> bool {
        self.value().is_none()
    }

    /// The case number of a class, 0 if it is none of them (`CaseNum`).
    fn case_num(class: ClassId) -> i32 {
        Self::CASES.iter().find(|c| if c.2 { class == c.0 } else { class.is_kind(c.0) }).map_or(0, |c| c.1)
    }
}
