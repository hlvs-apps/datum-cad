//! `TopOpeBRepDS_Association.{hxx,cxx}`.

use std::collections::HashMap;

use crate::ds::HInterference;

/// Which interferences belong together, for the `GapFiller`.
#[derive(Clone, Debug, Default)]
pub struct Association {
    /// Keyed by the object, which its entry keeps alive.
    map: HashMap<usize, (HInterference, Vec<HInterference>)>,
}

fn contains(li: &[HInterference], i: &HInterference) -> bool {
    li.iter().any(|x| i.get().has_same_geometry(&x.get()))
}

impl Association {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Associate(I, K)`, TopOpeBRepDS_Association.cxx line 45: both ways.
    pub fn associate(&mut self, i: &HInterference, k: &HInterference) {
        for (a, b) in [(i, k), (k, i)] {
            match self.map.get_mut(&a.id()) {
                None => {
                    self.map.insert(a.id(), (a.clone(), vec![b.clone()]));
                }
                Some((_, l)) if !contains(l, b) => l.push(b.clone()),
                Some(_) => {}
            }
        }
    }

    /// `Associate(I, LI)`, TopOpeBRepDS_Association.cxx line 73.
    pub fn associate_list(&mut self, i: &HInterference, li: &[HInterference]) {
        li.iter().for_each(|k| self.associate(i, k));
    }

    pub fn has_association(&self, i: &HInterference) -> bool {
        self.map.contains_key(&i.id())
    }

    /// `Associated(I)`: empty when there are none.
    pub fn associated(&self, i: &HInterference) -> &[HInterference] {
        self.map.get(&i.id()).map_or(&[], |(_, l)| l.as_slice())
    }

    pub fn are_associated(&self, i: &HInterference, k: &HInterference) -> bool {
        contains(self.associated(i), k)
    }
}
