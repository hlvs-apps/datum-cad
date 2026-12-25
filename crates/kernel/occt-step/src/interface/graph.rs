// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Interface_Graph` and `Interface_ShareTool`: which entity uses which.

use crate::entities::{Any, EntityClass, Ref, ToAny};
use crate::error::{Result, StepError};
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

    /// The entities of class `T` that use `used`, or that use one that uses it and is not of class `T`, and so on
    /// (`TypedSharings`). One that is reached on two ways stands there twice. An entity that uses itself in the end is left
    /// out, which the C++ does not survive.
    pub fn typed_sharings<T: EntityClass>(&self, model: &StepModel, used: impl ToAny) -> Result<Vec<Ref<T>>> {
        // So many ways lead from no entity of a sensible file to those of one class.
        const MOST: usize = 10_000_000;
        let mut found = Vec::new();
        let Some(used) = used.to_any() else { return Ok(found) };
        if let Some(t) = model.cast(used) {
            return Ok(vec![t]);
        }
        // The way down to where the search is: an entity, how many of its users were seen, and the number of finds at which
        // it is given up.
        let mut way = vec![(used, 0, self.starts.len().saturating_sub(1))];
        let mut open = std::collections::BTreeSet::from([used]);
        let mut steps = 0;
        while let Some((at, seen, most)) = way.last_mut() {
            let users = self.sharings(*at);
            let next = users.get(*seen).copied().filter(|_| *seen > 0 || found.len() <= *most);
            let Some(user) = next else {
                open.remove(at);
                way.pop();
                continue;
            };
            *seen += 1;
            steps += 1;
            if steps > MOST {
                return Err(StepError::Limit("too many ways lead from one entity of the file to others".into()));
            }
            if let Some(t) = model.cast(user) {
                found.push(t);
            } else if open.insert(user) {
                way.push((user, 0, users.len()));
            }
        }
        Ok(found)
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
