// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepData_StepModel` with `Interface_InterfaceModel` and `Interface_EntityList`.

use std::any::Any as StdAny;
use std::collections::BTreeMap;
use std::ops::{Index, IndexMut};

use super::{SelectMember, UndefinedEntity};
use crate::destep::{LengthUnit, Parameters};
use crate::entities::{part_of, part_of_mut, Any, EntityClass, ClassId, Entity, Handle, Ref, SelectType, ToAny};
use crate::error::{Result, StepError};
use crate::interface::{Check, ReportEntity};

/// All entities of a file or of what is to become one.
///
/// In C++ an entity lives as long as a handle to it does, and the model is a list of handles. Here the model owns the
/// entities: [`StepModel::make`] is `new`, and gives an entity a place. As in C++ it belongs to the file only once
/// [`StepModel::add_entity`] or [`StepModel::add_with_refs`] put it on the list, where it gets its number.
#[derive(Debug, Default)]
pub struct StepModel {
    places: Vec<Box<dyn Entity>>,
    /// The class of each place, known also while an entity is being read.
    classes: Vec<ClassId>,
    /// The number of each place on the list, 0 if it is not there.
    numbers: Vec<u32>,
    list: Vec<Ref<Any>>,
    header: Vec<Ref<Any>>,
    reports: BTreeMap<i32, ReportEntity>,
    idents: Vec<i32>,
    /// Messages about the file as a whole (`GlobalCheck`).
    pub global_check: Check,
    /// `InternalParameters`.
    pub parameters: Parameters,
    local_length_unit: Option<f64>,
    write_length_unit: Option<f64>,
}

/// Stands where an entity is taken out to be read.
#[derive(Debug)]
struct Taken;

impl Entity for Taken {
    fn class(&self) -> ClassId {
        ClassId::UNDEFINED_ENTITY
    }
    fn as_any(&self) -> &dyn StdAny {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn StdAny {
        self
    }
}

impl StepModel {
    pub fn new(parameters: Parameters) -> Self {
        Self { parameters, ..Self::default() }
    }

    /// Gives a new entity a place, but does not put it on the list.
    pub fn make<T: EntityClass>(&mut self, entity: T) -> Ref<T> {
        self.place(Box::new(entity)).retype()
    }

    pub(crate) fn place(&mut self, entity: Box<dyn Entity>) -> Ref<Any> {
        // Four thousand million entities do not fit into the memory of a computer.
        let r = Ref::new(self.places.len()).expect("less than 2^32 entities");
        self.classes.push(entity.class());
        self.numbers.push(0);
        self.places.push(entity);
        r
    }

    /// A new, empty entity of class `class`, or `None` if it is only a base for others (`NewVoid`).
    pub fn make_empty(&mut self, class: ClassId) -> Handle<Any> {
        let make = class.info()?.make?;
        Some(self.place(make()))
    }

    /// Takes an entity out to work on it and on the model at once. It has to be put back.
    pub(crate) fn take(&mut self, r: Ref<Any>) -> Box<dyn Entity> {
        std::mem::replace(&mut self.places[r.index()], Box::new(Taken))
    }

    pub(crate) fn put_back(&mut self, r: Ref<Any>, entity: Box<dyn Entity>) {
        self.places[r.index()] = entity;
    }

    pub(crate) fn nb_places(&self) -> usize {
        self.places.len()
    }

    /// The entity behind a handle to `Standard_Transient`.
    pub fn entity(&self, r: Ref<Any>) -> &dyn Entity {
        &*self.places[r.index()]
    }

    /// `DynamicType`.
    pub fn class_of(&self, r: impl Into<Ref<Any>>) -> ClassId {
        self.classes[r.into().index()]
    }

    /// `IsKind`.
    pub fn is_kind(&self, r: impl ToAny, class: ClassId) -> bool {
        r.to_any().is_some_and(|r| self.classes[r.index()].is_kind(class))
    }

    /// `occ::down_cast`: `None` if the handle is null or the entity is not a `T`.
    pub fn cast<T: EntityClass>(&self, r: impl ToAny) -> Handle<T> {
        r.to_any().filter(|&r| self.is_kind(r, T::CLASS)).map(Ref::retype)
    }

    /// The entity itself, if it is a `T`.
    pub fn get<T: EntityClass>(&self, r: impl ToAny) -> Option<&T> {
        self.cast::<T>(r).map(|r| &self[r])
    }

    // ---- select types ----

    /// `CaseNumber` of a select type.
    pub fn case_number<S: SelectType>(&self, select: S) -> i32 {
        select.value().map_or(0, |r| S::case_num(self.class_of(r)))
    }

    /// `Matches`: whether a select type takes this value.
    pub fn matches<S: SelectType>(&self, value: impl ToAny) -> bool {
        let Some(r) = value.to_any() else { return false };
        S::case_num(self.class_of(r)) > 0 || self.get::<SelectMember>(r).is_some_and(|m| S::MEMBER.is_some_and(|c| c.takes(m)))
    }

    /// `SetValue`: the select type that holds `value`.
    pub fn select<S: SelectType>(&self, value: impl ToAny) -> Result<S> {
        let value = value.to_any();
        if value.is_none() || self.is_kind(value, ClassId::UNDEFINED_ENTITY) || self.matches::<S>(value) {
            return Ok(S::from_value(value));
        }
        Err(StepError::raised("StepData : SelectType, SetValue"))
    }

    /// The value of a select type that holds no entity (`Member`).
    pub fn member<S: SelectType>(&self, select: S) -> Option<&SelectMember> {
        self.get::<SelectMember>(select)
    }

    // ---- the list ----

    pub fn nb_entities(&self) -> i32 {
        self.list.len() as i32
    }

    /// The entities on the list, in order.
    pub fn entities(&self) -> impl DoubleEndedIterator<Item = Ref<Any>> + '_ {
        self.list.iter().copied()
    }

    /// Those of class `T`.
    pub fn entities_of<T: EntityClass>(&self) -> impl Iterator<Item = Ref<T>> + '_ {
        self.entities().filter_map(|r| self.cast::<T>(r))
    }

    /// The entity of a number, from 1 on.
    pub fn value(&self, num: i32) -> Handle<Any> {
        self.list.get(usize::try_from(num).ok()?.checked_sub(1)?).copied()
    }

    /// The number of an entity on the list, 0 if it is null or not there.
    pub fn number(&self, r: impl ToAny) -> i32 {
        r.to_any().map_or(0, |r| self.numbers[r.index()] as i32)
    }

    pub fn contains(&self, r: impl ToAny) -> bool {
        self.number(r) != 0
    }

    /// Puts an entity on the list, if it is not there yet.
    pub fn add_entity(&mut self, r: impl Into<Ref<Any>>) {
        let r = r.into();
        if self.numbers[r.index()] == 0 {
            self.list.push(r);
            self.numbers[r.index()] = self.list.len() as u32;
        }
    }

    /// Puts an entity on the list, and then what it uses, what that uses and so on (`AddWithRefs`). What is on the list
    /// already is not looked at again.
    pub fn add_with_refs(&mut self, r: impl ToAny) {
        let mut todo: Vec<Ref<Any>> = r.to_any().into_iter().collect();
        let mut list = Vec::new();
        while let Some(r) = todo.pop() {
            if self.contains(r) {
                continue;
            }
            self.add_entity(r);
            list.clear();
            self.fill_shared(r, &mut list);
            todo.extend(list.iter().rev());
        }
    }

    /// Puts another entity in the place of number `num` (`ReplaceEntity`).
    pub fn replace_entity(&mut self, num: i32, r: impl Into<Ref<Any>>) {
        if let Some(old) = self.value(num) {
            let new = r.into();
            self.numbers[old.index()] = 0;
            self.numbers[new.index()] = num as u32;
            self.list[num as usize - 1] = new;
        }
    }

    /// Takes everything off the list and puts `list` there (`ClearEntities`, then `AddEntity` for each).
    pub fn set_entities(&mut self, list: impl IntoIterator<Item = Ref<Any>>) {
        self.clear_entities();
        for r in list {
            self.add_entity(r);
        }
    }

    pub fn clear_entities(&mut self) {
        for r in self.list.drain(..) {
            self.numbers[r.index()] = 0;
        }
        self.reports.clear();
    }

    /// What an entity uses (`FillShared` of its module). An entity that the protocol does not know uses nothing.
    pub fn fill_shared(&self, r: Ref<Any>, list: &mut Vec<Ref<Any>>) {
        let class = self.class_of(r);
        if class == ClassId::UNDEFINED_ENTITY || class.info().is_some_and(|i| i.written) {
            let before = list.len();
            self.entity(r).fill_shared(list);
            // `RWStepGeom_RWTrimmedCurve` and `RWStepVisual_RWPointStyle` leave out what is no entity.
            let is_value = |r: Ref<Any>| matches!(self.class_of(r), ClassId::TRIMMING_MEMBER | ClassId::MARKER_MEMBER);
            let mut at = 0;
            list.retain(|&r| {
                at += 1;
                at <= before || !is_value(r)
            });
        }
    }

    // ---- what went wrong ----

    pub fn report_entity(&self, num: i32) -> Option<&ReportEntity> {
        self.reports.get(&num)
    }

    /// The numbers of the entities with messages, and the messages.
    pub fn reports(&self) -> impl Iterator<Item = (i32, &ReportEntity)> {
        self.reports.iter().map(|(&n, r)| (n, r))
    }

    /// `SetReportEntity`.
    pub(crate) fn set_report_entity(&mut self, report: ReportEntity) {
        let num = self.number(report.concerned);
        if num > 0 {
            self.reports.insert(num, report);
        }
    }

    /// Whether another content is kept because the entity could not be read (`IsRedefinedContent`).
    pub fn is_redefined_content(&self, num: i32) -> bool {
        self.reports.get(&num).is_some_and(|r| r.content.is_some_and(|c| c != r.concerned))
    }

    /// The entity, or what is kept in its place where it could not be read.
    pub(crate) fn current(&self, r: Ref<Any>) -> Ref<Any> {
        match self.reports.get(&self.number(r)) {
            Some(report) => report.content.unwrap_or(r),
            None => r,
        }
    }

    // ---- the header ----

    pub fn header(&self) -> &[Ref<Any>] {
        &self.header
    }

    /// The entity of class `T` in the header, if there is exactly one.
    pub fn header_entity<T: EntityClass>(&self) -> Handle<T> {
        let mut found = self.header.iter().filter_map(|&r| self.cast::<T>(r));
        let first = found.next();
        first.filter(|_| found.next().is_none())
    }

    pub fn clear_header(&mut self) {
        self.header.clear();
    }

    pub fn add_header_entity(&mut self, r: impl Into<Ref<Any>>) {
        self.header.push(r.into());
    }

    // ---- the numbers in the file ----

    /// Notes under which number an entity stood in the file (`SetIdentLabel`).
    pub fn set_ident_label(&mut self, r: impl ToAny, ident: i32) {
        let num = self.number(r) as usize;
        if num == 0 {
            return;
        }
        if self.idents.len() < self.list.len() {
            self.idents.resize(self.list.len(), 0);
        }
        self.idents[num - 1] = ident;
    }

    /// The number of an entity in the file, 0 if there is none.
    pub fn ident_label(&self, r: impl ToAny) -> i32 {
        let num = self.number(r) as usize;
        num.checked_sub(1).and_then(|i| self.idents.get(i)).copied().unwrap_or(0)
    }

    /// `#12`, or `(#12)` with the number on the list if the file gave none.
    pub fn string_label(&self, r: impl ToAny) -> String {
        match (self.ident_label(r), self.number(r)) {
            (id, _) if id > 0 => format!("#{id}"),
            (_, num) if num > 0 => format!("(#{num})"),
            _ => "(#0..)".into(),
        }
    }

    // ---- units ----

    /// The length unit of the program, in millimetres.
    pub fn local_length_unit(&self) -> f64 {
        self.local_length_unit.unwrap_or(1.)
    }

    pub fn set_local_length_unit(&mut self, unit: f64) {
        self.local_length_unit = Some(unit);
    }

    /// `IsInitializedUnit`.
    pub fn is_initialized_unit(&self) -> bool {
        self.local_length_unit.is_some()
    }

    /// The length unit of the file that is written, in millimetres.
    pub fn write_length_unit(&self) -> f64 {
        self.write_length_unit.unwrap_or(match self.parameters.write_unit {
            LengthUnit::Inch => 25.4,
            LengthUnit::Millimeter => 1.,
            LengthUnit::Foot => 304.8,
            LengthUnit::Mile => 1609344.0,
            LengthUnit::Meter => 1000.0,
            LengthUnit::Kilometer => 1000000.0,
            LengthUnit::Mil => 0.0254,
            LengthUnit::Micron => 0.001,
            LengthUnit::Centimeter => 10.0,
            LengthUnit::Microinch => 0.0000254,
        })
    }

    pub fn set_write_length_unit(&mut self, unit: f64) {
        self.write_length_unit = Some(unit);
    }

    /// Stores what a record says that could not be read, and hands out its place.
    pub(crate) fn place_undefined(&mut self, entity: UndefinedEntity) -> Ref<Any> {
        self.place(Box::new(entity))
    }
}

/// A `Ref<T>` is only made from an entity of class `T` of the same model, so the entity is always there.
impl<T: EntityClass> Index<Ref<T>> for StepModel {
    type Output = T;
    fn index(&self, r: Ref<T>) -> &T {
        part_of(&*self.places[r.index()]).expect("a handle of this model")
    }
}

impl<T: EntityClass> IndexMut<Ref<T>> for StepModel {
    fn index_mut(&mut self, r: Ref<T>) -> &mut T {
        part_of_mut(&mut *self.places[r.index()]).expect("a handle of this model")
    }
}
