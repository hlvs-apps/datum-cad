// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Transfer_ProcessForTransient` with `Transfer_TransientProcess`, `Transfer_ProcessForFinder` with
//! `Transfer_FinderProcess`, and the functions of `TransferBRep` that work on them.

use std::collections::HashMap;
use std::hash::{Hash, Hasher};
use std::sync::Arc;

use super::{Binder, StatusExec};
use crate::entities::{Any, EntityClass, Handle, Ref, ToAny};
use crate::error::{Result, StepError};
use crate::interface::Graph;
use crate::step_data::StepModel;
use occt_geom::HCurve;
use occt_mesh::Triangulation;
use occt_topo::{IndexedDataMapOfShape, Orientation, Shape};

/// What a [`Process`] keeps results of.
pub trait ProcessKey: Clone {
    type Hashed: Eq + Hash;
    fn hashed(&self) -> Self::Hashed;
}

impl ProcessKey for Ref<Any> {
    type Hashed = Self;
    fn hashed(&self) -> Self {
        *self
    }
}

/// `TransferBRep_ShapeMapper`: shapes are the same if they only differ in their orientation.
pub struct SameShape(Shape);

impl PartialEq for SameShape {
    fn eq(&self, other: &Self) -> bool {
        self.0.is_same(&other.0)
    }
}
impl Eq for SameShape {}
impl Hash for SameShape {
    fn hash<H: Hasher>(&self, state: &mut H) {
        self.0.hash_code().hash(state);
    }
}

impl ProcessKey for Shape {
    type Hashed = SameShape;
    fn hashed(&self) -> SameShape {
        SameShape(self.clone())
    }
}

/// How deep transfers may call each other. A file whose products hold themselves would go on for ever.
const DEEPEST: usize = 2000;

/// The results of a transfer in the order in which they came in, by what they were made of. Counted from 1.
pub struct Process<K: ProcessKey> {
    items: Vec<(K, Binder)>,
    index: HashMap<K::Hashed, usize>,
    level: usize,
}

impl<K: ProcessKey> Default for Process<K> {
    fn default() -> Self {
        Self { items: Vec::new(), index: HashMap::new(), level: 0 }
    }
}

impl<K: ProcessKey> Process<K> {
    pub fn nb_mapped(&self) -> usize {
        self.items.len()
    }

    /// The place of a result, 0 if there is none (`MapIndex`).
    pub fn map_index(&self, start: &K) -> usize {
        self.index.get(&start.hashed()).map_or(0, |i| i + 1)
    }

    /// The key and the result at a place (`Mapped`, `MapItem`).
    pub fn map_item(&self, place: usize) -> Option<(&K, &Binder)> {
        self.items.get(place.checked_sub(1)?).map(|(k, b)| (k, b))
    }

    pub fn map_item_mut(&mut self, place: usize) -> Option<&mut Binder> {
        self.items.get_mut(place.checked_sub(1)?).map(|(_, b)| b)
    }

    pub fn find(&self, start: &K) -> Option<&Binder> {
        self.index.get(&start.hashed()).map(|&i| &self.items[i].1)
    }

    /// `IsBound`: whether there is a result, not only messages.
    pub fn is_bound(&self, start: &K) -> bool {
        self.find(start).is_some_and(Binder::has_result)
    }

    /// `FindElseBind`: what is there, or a new binder without a result.
    pub fn find_else_bind(&mut self, start: &K) -> &mut Binder {
        let i = *self.index.entry(start.hashed()).or_insert_with(|| {
            self.items.push((start.clone(), Binder::default()));
            self.items.len() - 1
        });
        &mut self.items[i].1
    }

    /// `Bind` and `Rebind`: the messages that were there stay. A result that was used cannot be replaced.
    pub fn bind(&mut self, start: &K, mut binder: Binder) -> Result<()> {
        let there = self.find_else_bind(start);
        if there.used {
            return Err(StepError::raised("TransferProcess : Bind, already Bound"));
        }
        if there.has_result() {
            binder.check.get_messages(&there.check);
        } else {
            binder.merge(there);
        }
        *there = binder;
        Ok(())
    }

    pub fn add_fail(&mut self, start: &K, text: impl Into<String>) {
        self.find_else_bind(start).add_fail(text);
    }

    pub fn add_warning(&mut self, start: &K, text: impl Into<String>) {
        self.find_else_bind(start).check.add_warning(text);
    }

    /// `BindTransient`.
    pub fn bind_transient(&mut self, start: &K, result: Handle<Any>) -> Result<()> {
        match result {
            Some(r) => self.bind(start, Binder::transient(r)),
            None => Ok(()),
        }
    }

    /// `FindTransient`.
    pub fn find_transient(&self, start: &K) -> Handle<Any> {
        self.find(start)?.transient_result()
    }
}

/// `Transferring` with `TransferProduct`: the result that is there, or the one that `product` makes, which is kept.
/// `product` stands for the actor. `process` leads from what the actor works on to the results.
///
/// The C++ notes an exception of the actor as a fail and goes on. What is not ported and what is too large goes up here.
fn transferring<K: ProcessKey, P>(
    whole: &mut P,
    process: fn(&mut P) -> &mut Process<K>,
    start: &K,
    product: impl FnOnce(&mut P) -> Result<Option<Binder>>,
) -> Result<Option<Binder>> {
    let results = process(whole);
    let was_there = results.index.get(&start.hashed()).copied();
    if let Some(i) = was_there {
        let former = &mut results.items[i].1;
        if former.has_result() {
            former.used = true;
            return Ok(Some(former.clone()));
        }
        match former.exec {
            StatusExec::Initial => former.exec = StatusExec::Run,
            StatusExec::Done => return Ok(Some(former.clone())),
            StatusExec::Run => {
                former.exec = StatusExec::Loop;
                return Ok(Some(former.clone()));
            }
            StatusExec::Error => return Err(StepError::raised("TransferProcess : Transfer in Error Status")),
            StatusExec::Loop => {
                former.add_fail("Transfer: Head of Dead Loop");
                former.add_fail("Transfer in dead Loop");
                return Ok(Some(former.clone()));
            }
        }
    }
    if results.level >= DEEPEST {
        return Err(StepError::Limit(format!("more than {DEEPEST} products or shapes lie in each other")));
    }
    results.level += 1;
    let made = product(whole);
    let results = process(whole);
    results.level -= 1;
    match made {
        Ok(Some(binder)) => {
            results.bind(start, binder)?;
            Ok(results.find(start).cloned())
        }
        Ok(None) => {
            if let Some(i) = was_there {
                results.items[i].1.exec = StatusExec::Done;
            }
            Ok(None)
        }
        Err(e) if e.is_unported() || matches!(e, StepError::Limit(_)) => Err(e),
        Err(e) => {
            results.add_fail(start, "Transfer stopped by exception raising");
            results.add_fail(start, e.to_string());
            Ok(None)
        }
    }
}

/// `Transfer_TransientProcess`: what became of the entities of a file.
#[derive(Default)]
pub struct TransientProcess {
    pub process: Process<Ref<Any>>,
    /// `Graph`. A copy of it can be walked through while results come in.
    pub graph: Arc<Graph>,
    /// `RootsForTransfer`.
    pub roots: Vec<Ref<Any>>,
    /// The triangulation of each face that has one, where OCCT puts it on the face.
    pub meshes: IndexedDataMapOfShape<Triangulation>,
    /// The tolerance of the last representation that was read (`Interface_Static "lastpreci"`).
    pub last_preci: f64,
}

impl TransientProcess {
    pub fn new(model: &StepModel) -> Self {
        Self { graph: Arc::new(Graph::new(model)), ..Self::default() }
    }

    /// `Transferring`: the result that is there for an entity, or the one that `actor` makes.
    pub fn transferring(
        &mut self,
        start: Ref<Any>,
        actor: impl FnOnce(&mut Self) -> Result<Option<Binder>>,
    ) -> Result<Option<Binder>> {
        transferring(self, |tp| &mut tp.process, &start, actor)
    }

    pub fn add_fail<T>(&mut self, start: Ref<T>, text: impl Into<String>) {
        self.process.add_fail(&start.any(), text);
    }

    pub fn add_warning<T>(&mut self, start: Ref<T>, text: impl Into<String>) {
        self.process.add_warning(&start.any(), text);
    }

    pub fn bind<T>(&mut self, start: Ref<T>, binder: Binder) -> Result<()> {
        self.process.bind(&start.any(), binder)
    }

    pub fn find(&self, start: impl ToAny) -> Option<&Binder> {
        self.process.find(&start.to_any()?)
    }

    /// `IsBound`: whether there is a result, not only messages.
    pub fn is_bound(&self, start: impl ToAny) -> bool {
        self.find(start).is_some_and(Binder::has_result)
    }

    /// `BindTransient` with a `Geom_Curve`.
    pub fn bind_curve<T>(&mut self, start: Ref<T>, curve: HCurve) -> Result<()> {
        self.bind(start, Binder::curve(curve))
    }

    /// `FindTransient` as a `Geom_Curve`.
    pub fn find_curve(&self, start: impl ToAny) -> Option<&HCurve> {
        self.find(start)?.curve_result()
    }

    /// `TransferBRep::SetShapeResult`: null shapes are not kept.
    pub fn set_shape_result<T>(&mut self, start: Ref<T>, shape: &Shape) -> Result<()> {
        if shape.is_null() {
            return Ok(());
        }
        self.bind(start, Binder::shape(shape.clone()))
    }

    /// `TransferBRep::ShapeResult`: the shape that an entity became.
    pub fn shape_result(&self, start: impl ToAny) -> Option<&Shape> {
        self.find(start)?.shape_result()
    }
}

/// `Transfer_FinderProcess`: what became of the shapes that are written.
#[derive(Default)]
pub struct FinderProcess {
    pub process: Process<Shape>,
}

impl FinderProcess {
    /// `Transferring`: the result that is there for a shape, or the one that `actor` makes.
    pub fn transferring(
        &mut self,
        start: &Shape,
        actor: impl FnOnce(&mut Self) -> Result<Option<Binder>>,
    ) -> Result<Option<Binder>> {
        transferring(self, |fp| &mut fp.process, start, actor)
    }

    pub fn add_fail(&mut self, shape: &Shape, text: impl Into<String>) {
        self.process.add_fail(shape, text);
    }

    pub fn add_warning(&mut self, shape: &Shape, text: impl Into<String>) {
        self.process.add_warning(shape, text);
    }

    pub fn find(&self, shape: &Shape) -> Option<&Binder> {
        self.process.find(shape)
    }

    /// `TransferBRep::ShapeMapper`: the shape as it was when it came in first, or `shape` itself. The two may be turned
    /// against each other.
    pub fn mapped(&self, shape: &Shape) -> Shape {
        self.process.map_item(self.process.map_index(shape)).map_or(shape, |(s, _)| s).clone()
    }

    /// `FindTypedTransient`: the first entity of class `T` among the results of a shape.
    pub fn find_typed<T: EntityClass>(&self, model: &StepModel, shape: &Shape) -> Handle<T> {
        self.find(shape)?.transients().find_map(|r| model.cast::<T>(r))
    }

    /// `TransferBRep::SetTransientFromShape`.
    pub fn set_transient(&mut self, shape: &Shape, result: Handle<Any>) -> Result<()> {
        if shape.is_null() {
            return Ok(());
        }
        self.process.bind_transient(shape, result)
    }

    /// `TransferBRep::ShapeState`: how a shape is turned against the one that was written. `External`: it was not.
    pub fn shape_state(&self, shape: &Shape) -> Orientation {
        match self.process.map_item(self.process.map_index(shape)) {
            None => Orientation::External,
            Some((mapped, _)) if mapped.orientation() != shape.orientation() => Orientation::Reversed,
            Some(_) => Orientation::Forward,
        }
    }
}
