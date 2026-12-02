//! Dropping the environment from a model: [`ParamModel::drop_references`].

use super::{ComponentId, ComponentRole, OccPath, Occurrence, ParamModel};

impl ParamModel {
    /// Remove every REFERENCE occurrence (environment geometry: `reference(…)`, an imported
    /// part — [`ComponentRole::Reference`]) at every level, the reference components no
    /// occurrence uses any more, and the connectors and joints that touch a removed
    /// occurrence (loop joints too). An occurrence whose placing joint was based on a removed one keeps its
    /// solved pose: no joint places it, so a target grounds it at its placement. Every
    /// [`OccPath`] and [`ComponentId`] is renumbered. Returns the removed members' names
    /// (`/`-joined paths), in walk order.
    pub fn drop_references(&mut self) -> Vec<String> {
        let is_ref = |m: &ParamModel, o: &Occurrence| {
            matches!(
                m.components.get(o.component.0).map(|c| &c.role),
                Some(ComponentRole::Reference)
            )
        };
        let removed: Vec<String> = super::walk_occurrences(self, super::MAX_OCCURRENCES)
            .into_iter()
            .filter(|(_, _, o)| is_ref(self, o))
            .map(|(_, n, _)| n)
            .collect();
        if removed.is_empty() {
            return removed;
        }

        // The new path of every old path (`None`: removed, or under a removed occurrence).
        let remap = |m: &ParamModel, p: &OccPath| -> Option<OccPath> {
            let mut list: &[Occurrence] = &m.occurrences;
            let mut out = Vec::with_capacity(p.0.len());
            for &i in &p.0 {
                let occ = list.get(i)?;
                if is_ref(m, occ) {
                    return None;
                }
                out.push(list[..i].iter().filter(|o| !is_ref(m, o)).count());
                list = &m.components.get(occ.component.0)?.occurrences;
            }
            Some(OccPath(out))
        };

        // Connectors: keep those between two kept occurrences, renumbered.
        let mut connector_new: Vec<Option<usize>> = Vec::with_capacity(self.connectors.len());
        let mut connectors = Vec::with_capacity(self.connectors.len());
        for c in &self.connectors {
            match (remap(self, &c.a), remap(self, &c.b)) {
                (Some(a), Some(b)) => {
                    connector_new.push(Some(connectors.len()));
                    let mut c = c.clone();
                    c.a = a;
                    c.b = b;
                    connectors.push(c);
                }
                _ => connector_new.push(None),
            }
        }
        // Joints: keep those between two kept occurrences (the list order — every base
        // before its placed — is kept).
        let keep_joints = |list: &[super::Joint]| {
            let mut out = Vec::with_capacity(list.len());
            for j in list {
                if let (Some(base), Some(placed)) = (remap(self, &j.base), remap(self, &j.placed)) {
                    let mut j = j.clone();
                    j.base = base;
                    j.placed = placed;
                    j.connector = j.connector.and_then(|k| connector_new[k]);
                    out.push(j);
                }
            }
            out
        };
        let joints = keep_joints(&self.joints);
        let motions: Vec<super::MotionCheck> = self
            .motions
            .iter()
            .map(|m| {
                let mut m = m.clone();
                m.poses = m
                    .poses
                    .iter()
                    .filter_map(|(p, t)| remap(self, p).map(|q| (q, *t)))
                    .collect();
                m
            })
            .collect();
        let loop_joints = keep_joints(&self.loop_joints);

        // Occurrences: remove the references at every level.
        let roles: Vec<bool> = self
            .components
            .iter()
            .map(|c| matches!(c.role, ComponentRole::Reference))
            .collect();
        let keep = |o: &Occurrence| !roles[o.component.0];
        self.occurrences.retain(keep);
        for c in &mut self.components {
            c.occurrences.retain(keep);
        }
        self.connectors = connectors;
        self.joints = joints;
        self.loop_joints = loop_joints;
        self.motions = motions;

        // Components: drop the reference components no occurrence uses any more.
        let mut used = vec![false; self.components.len()];
        for o in self
            .occurrences
            .iter()
            .chain(self.components.iter().flat_map(|c| c.occurrences.iter()))
        {
            used[o.component.0] = true;
        }
        let mut component_new: Vec<Option<usize>> = Vec::with_capacity(self.components.len());
        let mut n = 0;
        for (i, c) in self.components.iter().enumerate() {
            if matches!(c.role, ComponentRole::Reference) && !used[i] {
                component_new.push(None);
            } else {
                component_new.push(Some(n));
                n += 1;
            }
        }
        let mut i = 0;
        self.components.retain(|_| {
            i += 1;
            component_new[i - 1].is_some()
        });
        let renumber = |o: &mut Occurrence| {
            // A kept occurrence's component is kept (only unused ones were removed).
            if let Some(k) = component_new[o.component.0] {
                o.component = ComponentId(k);
            }
        };
        self.occurrences.iter_mut().for_each(renumber);
        for c in &mut self.components {
            c.occurrences.iter_mut().for_each(renumber);
        }
        removed
    }
}
