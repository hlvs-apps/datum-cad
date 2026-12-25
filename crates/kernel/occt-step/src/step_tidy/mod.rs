// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepTidy`: keeps one of several equal points, directions, placements, vectors, lines, planes and circles.

mod reducers;

use std::collections::{HashMap, HashSet};

use crate::entities::step_geom::{Axis2Placement3d, CartesianPoint, Circle, Direction, Line, Plane, Vector};
use crate::entities::{Any, ClassId, EntityClass, Ref};
use crate::interface::{Check, Graph};
use crate::step_data::StepModel;

/// A class whose equal entities are put together: a hasher and a list of replacers in C++.
trait Reducible: EntityClass {
    /// What the hash is made of. Only entities with the same bytes here are compared at all.
    fn key(model: &StepModel, entity: Ref<Self>, key: &mut Vec<u8>)
    where
        Self: Sized;
    fn same(model: &StepModel, a: Ref<Self>, b: Ref<Self>) -> bool
    where
        Self: Sized;
    /// How an entity of a class that may use this one takes another one in its place. `None`: an entity that is used by
    /// such a class stays.
    fn replacer(user: ClassId) -> Option<Replacer<Self>>
    where
        Self: Sized;
}

/// Puts `new` in the place of `old` in a user, and says whether `old` was there.
type Replacer<T> = fn(&mut StepModel, Ref<Any>, Ref<T>, Ref<T>) -> bool;

/// `StepTidy_EntityReducer`: the first of all entities that are equal, and the others.
struct Reducer<T> {
    kinds: Vec<(Ref<T>, Vec<Ref<T>>)>,
    by_key: HashMap<Vec<u8>, Vec<usize>>,
}

impl<T: Reducible> Reducer<T> {
    fn new() -> Self {
        Self { kinds: Vec::new(), by_key: HashMap::new() }
    }

    /// `ProcessEntity`.
    fn process(&mut self, model: &StepModel, graph: &Graph, entity: Ref<Any>) {
        let Some(entity) = model.cast::<T>(entity) else { return };
        if !graph.sharings(entity).iter().all(|&user| T::replacer(model.class_of(user)).is_some()) {
            return;
        }
        let mut key = Vec::new();
        T::key(model, entity, &mut key);
        let same = self.by_key.entry(key).or_default();
        match same.iter().find(|&&i| T::same(model, self.kinds[i].0, entity)) {
            Some(&i) => self.kinds[i].1.push(entity),
            None => {
                same.push(self.kinds.len());
                self.kinds.push((entity, Vec::new()));
            }
        }
    }

    /// `Perform`.
    fn perform(self, model: &mut StepModel, graph: &Graph, replaced: &mut HashSet<Ref<Any>>) {
        for (first, others) in self.kinds {
            for other in others {
                let mut all = true;
                for &user in graph.sharings(other) {
                    let done = T::replacer(model.class_of(user)).is_some_and(|f| f(model, user, other, first));
                    all &= done;
                }
                if all {
                    replaced.insert(other.any());
                }
            }
        }
    }
}

/// `StepTidy_DuplicateCleaner::Perform`. If there were any, the header and the messages
/// about the file are gone afterwards, as in OCCT, where the entities move to a new model.
pub fn clean_duplicates(model: &mut StepModel) {
    let graph = Graph::new(model);
    let mut points = Reducer::<CartesianPoint>::new();
    let mut directions = Reducer::<Direction>::new();
    let mut placements = Reducer::<Axis2Placement3d>::new();
    let mut vectors = Reducer::<Vector>::new();
    let mut lines = Reducer::<Line>::new();
    let mut planes = Reducer::<Plane>::new();
    let mut circles = Reducer::<Circle>::new();
    for r in model.entities() {
        points.process(model, &graph, r);
        directions.process(model, &graph, r);
        placements.process(model, &graph, r);
        vectors.process(model, &graph, r);
        lines.process(model, &graph, r);
        planes.process(model, &graph, r);
        circles.process(model, &graph, r);
    }
    let mut replaced = HashSet::new();
    points.perform(model, &graph, &mut replaced);
    directions.perform(model, &graph, &mut replaced);
    placements.perform(model, &graph, &mut replaced);
    vectors.perform(model, &graph, &mut replaced);
    lines.perform(model, &graph, &mut replaced);
    planes.perform(model, &graph, &mut replaced);
    circles.perform(model, &graph, &mut replaced);
    if !replaced.is_empty() {
        remove_entities(model, &replaced);
    }
}

/// `removeEntities`: puts the list together anew, each entity with what it uses behind it, then once more without those
/// that neither use anything nor are used.
fn remove_entities(model: &mut StepModel, gone: &HashSet<Ref<Any>>) {
    let kept: Vec<Ref<Any>> = model.entities().filter(|r| !gone.contains(r)).collect();
    model.clear_entities();
    model.clear_header();
    model.global_check = Check::default();
    kept.into_iter().for_each(|r| model.add_with_refs(r));
    let graph = Graph::new(model);
    let kept: Vec<Ref<Any>> =
        model.entities().filter(|&r| !graph.sharings(r).is_empty() || graph.is_shared(model, r)).collect();
    model.clear_entities();
    kept.into_iter().for_each(|r| model.add_with_refs(r));
}
