// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Interface_Graph` and `Interface_ShareTool`: which entity uses which.

use crate::entities::{Any, EntityClass, Ref, ToAny};
use crate::step_data::StepModel;

/// Who uses whom in a model, as it was when the graph was made.
///
/// Statuses and flags of the C++ class are left out: only the session of `IFSelect` uses them.
#[derive(Clone, Debug, Default)]
pub struct Graph {
    /// For the entity at place `i` of the model, `users[starts[i]..starts[i + 1]]` use it.
    starts: Vec<u32>,
    users: Vec<Ref<Any>>,
}

impl Graph {
    /// `Evaluate`. An entity that uses another one twice stands twice among its users.
    pub fn new(model: &StepModel) -> Self {
        let nb = model.nb_places();
        let mut pairs: Vec<(u32, Ref<Any>)> = Vec::new();
        let mut starts = vec![0u32; nb + 1];
        let mut list = Vec::new();
        for user in model.entities() {
            list.clear();
            model.fill_shared(model.current(user), &mut list);
            for &used in &list {
                if used != user && model.contains(used) {
                    pairs.push((used.index() as u32, user));
                    starts[used.index() + 1] += 1;
                }
            }
        }
        for i in 0..nb {
            starts[i + 1] += starts[i];
        }
        let mut next = starts.clone();
        let mut users = Vec::new();
        if let Some(&(_, any)) = pairs.first() {
            users = vec![any; pairs.len()];
        }
        for (used, user) in pairs {
            let at = &mut next[used as usize];
            users[*at as usize] = user;
            *at += 1;
        }
        Self { starts, users }
    }

    /// The entities that use `used`, in the order of the model (`Sharings`).
    pub fn sharings(&self, used: impl ToAny) -> &[Ref<Any>] {
        let Some(i) = used.to_any().map(Ref::index) else { return &[] };
        match (self.starts.get(i), self.starts.get(i + 1)) {
            (Some(&a), Some(&b)) => &self.users[a as usize..b as usize],
            _ => &[],
        }
    }

    /// Those of them that are of class `T`.
    pub fn sharings_of<'a, T: EntityClass>(&'a self, model: &'a StepModel, used: impl ToAny) -> impl Iterator<Item = Ref<T>> + 'a {
        self.sharings(used).iter().filter_map(|&r| model.cast::<T>(r))
    }

    /// The entities that `user` uses, in the order in which its class names them (`Shareds`).
    pub fn shareds(&self, model: &StepModel, user: impl ToAny) -> Vec<Ref<Any>> {
        let mut list = Vec::new();
        if let Some(user) = user.to_any().filter(|&r| model.contains(r)) {
            model.fill_shared(model.current(user), &mut list);
        }
        list
    }

    /// `ShareTool::IsShared`. In spite of its name: whether the entity uses others.
    pub fn is_shared(&self, model: &StepModel, entity: impl ToAny) -> bool {
        !self.shareds(model, entity).is_empty()
    }

    /// The entities that no other one uses (`RootEntities`).
    pub fn root_entities(&self, model: &StepModel) -> Vec<Ref<Any>> {
        model.entities().filter(|&r| self.sharings(r).is_empty()).collect()
    }
}
