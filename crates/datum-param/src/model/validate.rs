//! [`ParamModel::validate`]: the structural rules every writer may rely on.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use datum_core::param::ExprEval;

use super::loops::check_sketch_areas;
use super::*;

/// One violated rule of the model, at a site (`component/feature.path`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelError {
    pub site: String,
    pub message: String,
}

impl fmt::Display for ModelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.site, self.message)
    }
}

/// The most occurrences a model may hold (all levels together).
pub const MAX_OCCURRENCES: usize = 100_000;

#[derive(Clone, Copy, PartialEq, Eq)]
enum SlotState {
    Empty,
    Defined,
    Consumed,
}

struct Check<'m> {
    model: &'m ParamModel,
    errors: Vec<ModelError>,
}

impl<'m> Check<'m> {
    fn err(&mut self, site: impl Into<String>, message: impl Into<String>) {
        self.errors.push(ModelError {
            site: site.into(),
            message: message.into(),
        });
    }

    fn expr(&mut self, site: &str, id: ExprId, slot: ValueKind) {
        match self.model.arena.get(id) {
            None => self.err(site, format!("no expression node #{}", id.index())),
            Some(n) if !slot.accepts(n.dim) => self.err(
                site,
                format!("must be a {}, is a {}", slot.name(), n.dim.type_name()),
            ),
            Some(_) => {}
        }
    }

    fn params(&mut self) {
        let mut seen = BTreeSet::new();
        let mut free_before: BTreeSet<&str> = BTreeSet::new();
        for p in &self.model.params {
            let site = format!("parameter {}", p.name);
            if !seen.insert(p.name.as_str()) {
                self.err(&site, "declared twice");
            }
            if p.default.dim != p.dim && !(p.dim.is_scalar_like() && p.default.dim.is_scalar_like())
            {
                self.err(&site, "its default has another dimension");
            }
            match p.role {
                ParamRole::Free { leaf } => match self.model.arena.get(leaf) {
                    Some(n) => match &n.node {
                        Node::Param { name, .. } if *name == p.name => {
                            if n.value.value.to_bits() != p.default.value.to_bits() {
                                self.err(&site, "its leaf records another value than its default");
                            }
                        }
                        _ => self.err(&site, "its leaf is not its own parameter node"),
                    },
                    None => self.err(&site, "its leaf names no expression node"),
                },
                ParamRole::Derived { expr } => match self.model.arena.get(expr) {
                    Some(n) => {
                        if n.value.value.to_bits() != p.default.value.to_bits() {
                            self.err(&site, "its expression does not evaluate to its default");
                        }
                        for r in self.model.arena.reads(expr) {
                            if !free_before.contains(r.as_str()) {
                                self.err(
                                    &site,
                                    format!("reads `{r}`, which is not an earlier free parameter"),
                                );
                            }
                        }
                    }
                    None => self.err(&site, "its expression names no node"),
                },
            }
            if matches!(p.role, ParamRole::Free { .. }) {
                free_before.insert(p.name.as_str());
            }
        }
        // Every parameter leaf of the arena is a declared free parameter.
        let free: BTreeSet<&str> = self
            .model
            .params
            .iter()
            .filter(|p| matches!(p.role, ParamRole::Free { .. }))
            .map(|p| p.name.as_str())
            .collect();
        for n in self.model.arena.nodes() {
            if let Node::Param { name, .. } = &n.node {
                if !free.contains(name.as_str()) {
                    self.err(
                        format!("expression leaf {name}"),
                        "names no free parameter of the model",
                    );
                }
            }
        }
        for (i, g) in self.model.guards.iter().enumerate() {
            for id in [g.cond.lhs, g.cond.rhs] {
                if self.model.arena.get(id).is_none() {
                    self.err(format!("guard {i}"), "names no expression node");
                }
            }
        }
    }

    fn sketch_of<'a>(
        &mut self,
        comp: &'a Component,
        at: usize,
        id: FeatureId,
        site: &str,
    ) -> Option<&'a Sketch> {
        if id.0 >= at {
            self.err(
                site,
                format!("references feature #{} — not an earlier one", id.0),
            );
            return None;
        }
        match comp.features.get(id.0).map(|f| &f.kind) {
            Some(FeatureKind::Sketch(s)) => Some(s),
            _ => {
                self.err(site, format!("feature #{} is not a sketch", id.0));
                None
            }
        }
    }

    fn profile(&mut self, comp: &Component, at: usize, id: FeatureId, site: &str) {
        if let Some(s) = self.sketch_of(comp, at, id, site) {
            let open = s.curves.is_empty() || s.curves.iter().any(|c| !c.is_closed());
            if open && s.letters.is_none() {
                self.err(
                    site,
                    format!("sketch #{} is not a profile (closed curves only)", id.0),
                );
            }
        }
    }

    /// A profile of ONE filled area: what every feature but an extrude is made of.
    fn profile_of_one(&mut self, comp: &Component, at: usize, id: FeatureId, site: &str) {
        self.profile(comp, at, id, site);
        if let Some(FeatureKind::Sketch(s)) = comp.features.get(id.0).map(|f| &f.kind) {
            if s.letters.is_some() {
                self.err(
                    site,
                    format!("sketch #{} holds letters: only an extrude takes them", id.0),
                );
            }
            if !s.area_starts.is_empty() {
                self.err(
                    site,
                    format!(
                        "sketch #{} holds {} areas: only an extrude takes several",
                        id.0,
                        s.area_starts.len() + 1
                    ),
                );
            }
        }
    }

    /// A sketch of several areas: each starts at a curve of its own, all curves are closed, and
    /// at the defaults the areas are clear of each other.
    fn areas(&mut self, s: &Sketch, site: &str) {
        let ascending = s.area_starts.windows(2).all(|w| w[0] < w[1]);
        let within = s.area_starts.iter().all(|&k| 0 < k && k < s.curves.len());
        if !ascending || !within {
            self.err(site, "every area needs an outer boundary of its own");
        } else if s.curves.iter().any(|c| !c.is_closed()) {
            self.err(site, "a sketch of several areas holds closed curves only");
        } else {
            self.clear(s, site);
        }
    }

    /// The areas of `s` are clear of each other at the defaults.
    fn clear(&mut self, s: &Sketch, site: &str) {
        let point = self.model.default_point();
        let mut ev = ExprEval::new(&self.model.arena, &point);
        if let Err(e) = check_sketch_areas(&mut ev, s) {
            self.err(site, e);
        }
    }

    fn path(&mut self, comp: &Component, at: usize, id: FeatureId, site: &str) {
        if let Some(s) = self.sketch_of(comp, at, id, site) {
            if s.curves.len() != 1 || s.curves[0].is_closed() {
                self.err(
                    site,
                    format!("sketch #{} is not a path (one open curve)", id.0),
                );
            }
        }
    }

    fn is_zero_const(&self, id: ExprId) -> bool {
        matches!(self.model.arena.get(id).map(|n| &n.node), Some(Node::Const(q)) if q.value == 0.0)
    }

    fn curves(&mut self, comp: &Component, at: usize, s: &Sketch, site: &str) {
        if s.letters.is_some() {
            if !s.curves.is_empty() || matches!(s.plane, SketchPlane::PathStart { .. }) {
                self.err(site, "a sketch of letters holds nothing else");
            }
            self.clear(s, site);
        }
        if !s.area_starts.is_empty() {
            self.areas(s, site);
        }
        if let SketchPlane::PathStart { path } = s.plane {
            self.path(comp, at, path, site);
            let ok = s.curves.len() == 1
                && matches!(&s.curves[0], Curve::Circle { center, .. }
                    if self.is_zero_const(center.u) && self.is_zero_const(center.v));
            if !ok {
                self.err(
                    site,
                    "a path-start plane holds only one circle centred on (0, 0)",
                );
            }
        }
        for (i, c) in s.curves.iter().enumerate() {
            if let Curve::Outline { start, segments } = c {
                let end = match segments.last() {
                    Some(Segment::Line { to }) | Some(Segment::Arc { to, .. }) => Some(*to),
                    None => None,
                };
                let val = |id: ExprId| self.model.arena.value(id).map(|q| q.value);
                let close = |a: Option<f64>, b: Option<f64>| match (a, b) {
                    (Some(a), Some(b)) => (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.0),
                    _ => false,
                };
                if let Some(to) = end {
                    if !(close(val(to.u), val(start.u)) && close(val(to.v), val(start.v))) {
                        self.err(
                            format!("{site}.curves[{i}]"),
                            "an outline's last segment must end at its start",
                        );
                    }
                }
            }
            let short = match c {
                Curve::Polygon { vertices } => vertices.len() < 3,
                Curve::Outline { segments, .. } => segments.len() < 2,
                Curve::Chain { segments, .. } => segments.is_empty(),
                Curve::Spline { points } => points.len() < 2,
                Curve::Helix {
                    radius,
                    pitch,
                    turns,
                } => {
                    if [radius, pitch, turns].iter().any(|id| {
                        self.model
                            .default_value(**id)
                            .is_some_and(|q| q.value <= 0.0)
                    }) {
                        self.err(
                            format!("{site}.curves[{i}]"),
                            "a helix needs a positive radius, pitch and turn count",
                        );
                    }
                    false
                }
                Curve::Ellipse { width, height, .. } => {
                    if [width, height].iter().any(|id| {
                        self.model
                            .default_value(**id)
                            .is_some_and(|q| q.value <= 0.0)
                    }) {
                        self.err(
                            format!("{site}.curves[{i}]"),
                            "an ellipse needs positive diameters",
                        );
                    }
                    false
                }
                Curve::Circle { .. } | Curve::Rect { .. } => false,
            };
            if short {
                self.err(format!("{site}.curves[{i}]"), "too few points / segments");
            }
        }
    }

    fn component(&mut self, comp: &Component) {
        let mut names = BTreeSet::new();
        let mut slots = vec![SlotState::Empty; comp.bodies.len()];
        let mut sheet_slots = BTreeSet::new();
        for (at, f) in comp.features.iter().enumerate() {
            let site = format!("{}/{}", comp.name, f.name);
            if !names.insert(f.name.as_str()) {
                self.err(&site, "feature name used twice");
            }
            for (p, id, slot) in feature_exprs(&f.kind) {
                self.expr(&format!("{site}.{p}"), id, slot);
            }
            let mut uses: Vec<BodyId> = Vec::new();
            let mut defines: Vec<BodyId> = Vec::new();
            let mut consumes: Vec<BodyId> = Vec::new();
            let op = |op: BodyOp, uses: &mut Vec<BodyId>, defines: &mut Vec<BodyId>| match op {
                BodyOp::New(b) => defines.push(b),
                other => uses.push(other.body()),
            };
            match &f.kind {
                FeatureKind::Sketch(s) => self.curves(comp, at, s, &site),
                FeatureKind::Extrude { profile, op: o, .. } => {
                    self.profile(comp, at, *profile, &site);
                    op(*o, &mut uses, &mut defines);
                }
                FeatureKind::Revolve {
                    profile,
                    axis,
                    op: o,
                    ..
                } => {
                    self.profile_of_one(comp, at, *profile, &site);
                    if let Some(FeatureKind::Sketch(s)) =
                        comp.features.get(profile.0).map(|f| &f.kind)
                    {
                        let in_plane = match s.plane {
                            SketchPlane::Base(BasePlane::XY) => *axis != Axis::Z,
                            SketchPlane::Base(BasePlane::XZ) => *axis != Axis::Y,
                            SketchPlane::Base(BasePlane::YZ) => *axis != Axis::X,
                            _ => true,
                        };
                        if !in_plane {
                            self.err(
                                &site,
                                "the revolve axis does not lie in the profile's plane",
                            );
                        }
                    }
                    op(*o, &mut uses, &mut defines);
                }
                FeatureKind::Sweep {
                    profile,
                    path,
                    op: o,
                } => {
                    self.profile_of_one(comp, at, *profile, &site);
                    self.path(comp, at, *path, &site);
                    let helix = matches!(comp.features.get(path.0).map(|f| &f.kind),
                        Some(FeatureKind::Sketch(Sketch { curves, .. })) if matches!(curves.as_slice(), [Curve::Helix { .. }]));
                    let on_xz = matches!(
                        comp.features.get(profile.0).map(|f| &f.kind),
                        Some(FeatureKind::Sketch(Sketch {
                            plane: SketchPlane::Base(BasePlane::XZ),
                            ..
                        }))
                    );
                    if helix && !on_xz {
                        self.err(&site, "a sweep along a helix takes its profile on the XZ plane (the helix's axial section)");
                    }
                    op(*o, &mut uses, &mut defines);
                }
                FeatureKind::Loft { sections, op: o } => {
                    if sections.len() < 2 {
                        self.err(&site, "a loft needs at least two sections");
                    }
                    for s in sections {
                        self.profile_of_one(comp, at, *s, &site);
                    }
                    op(*o, &mut uses, &mut defines);
                }
                FeatureKind::Stitch { sheets, body } => {
                    if !(2..=256).contains(&sheets.len()) {
                        self.err(&site, "stitch needs two through 256 sheets");
                    }
                    if sheets.iter().any(|sheet| !sheet_slots.contains(sheet)) {
                        self.err(&site, "stitch requires surface sheet slots");
                    }
                    uses.extend(sheets.iter().copied());
                    consumes.extend(sheets.iter().copied());
                    defines.push(*body);
                }
                FeatureKind::Thicken {
                    sheet,
                    thickness,
                    body,
                } => {
                    if !sheet_slots.contains(sheet) {
                        self.err(&site, "thicken requires a surface sheet slot");
                    }
                    if self
                        .model
                        .default_value(*thickness)
                        .is_some_and(|q| q.value == 0.0)
                    {
                        self.err(&site, "thicken requires a nonzero thickness");
                    }
                    uses.push(*sheet);
                    consumes.push(*sheet);
                    defines.push(*body);
                }
                FeatureKind::Primitive { body, .. } => defines.push(*body),
                FeatureKind::Fillet { body, .. }
                | FeatureKind::Chamfer { body, .. }
                | FeatureKind::Shell { body, .. }
                | FeatureKind::Mirror { body, .. } => uses.push(*body),
                FeatureKind::Combine {
                    target,
                    tools,
                    keep_tools,
                    ..
                } => {
                    uses.push(*target);
                    uses.extend(tools.iter().copied());
                    if tools.contains(target) {
                        self.err(&site, "a combine's target is also its tool");
                    }
                    if !keep_tools {
                        consumes.extend(tools.iter().copied());
                    }
                }
                FeatureKind::Move { bodies, .. } => {
                    if bodies.is_empty() {
                        self.err(&site, "moves no body");
                    }
                    uses.extend(bodies.iter().copied());
                }
                FeatureKind::Pattern { of, .. } => match of {
                    PatternOf::Bodies(b) => uses.push(*b),
                    PatternOf::Features(fs) => {
                        if fs.is_empty() {
                            self.err(&site, "patterns no feature");
                        }
                        for fid in fs {
                            match comp.features.get(fid.0).map(|f| &f.kind) {
                                _ if fid.0 >= at => self.err(
                                    &site,
                                    format!("feature #{} is not an earlier one", fid.0),
                                ),
                                Some(FeatureKind::Sketch(_)) | None => self
                                    .err(&site, format!("feature #{} cannot be patterned", fid.0)),
                                Some(_) => {}
                            }
                        }
                    }
                },
                FeatureKind::Thread(t) => {
                    let finite = [t.d, t.pitch, t.length, t.radius]
                        .iter()
                        .chain(&t.origin)
                        .chain(&t.axis)
                        .all(|v| v.is_finite());
                    let unit = (t.axis.iter().map(|v| v * v).sum::<f64>() - 1.0).abs() < 1e-9;
                    if !finite || !unit || t.d <= 0.0 || t.pitch <= 0.0 || t.radius <= 0.0 {
                        self.err(
                            &site,
                            "a thread needs finite positive sizes and a unit axis",
                        );
                    }
                    // Its face is on a body built before it: no body feature may follow.
                    if comp.features[at + 1..]
                        .iter()
                        .any(|g| !matches!(g.kind, FeatureKind::Thread(_)))
                    {
                        self.err(
                            &site,
                            "a thread must follow every body feature of its component",
                        );
                    }
                }
                FeatureKind::Hole(h) => {
                    uses.push(h.body);
                    if let SketchPlane::PathStart { .. } = h.plane {
                        self.err(&site, "a hole cannot start on a path-start plane");
                    }
                }
                FeatureKind::SurfacePatch {
                    body,
                    net,
                    default_sheet,
                    ..
                } => {
                    let cols = net.first().map_or(0, Vec::len);
                    if !(2..=64).contains(&cols)
                        || !(2..=64).contains(&net.len())
                        || net.iter().any(|r| r.len() != cols)
                    {
                        self.err(
                            &site,
                            "a surface patch needs a rectangular 2–64 by 2–64 control net",
                        );
                    }
                    if default_sheet.faces.len() != 1 || !default_sheet.solids.is_empty() {
                        self.err(&site, "a surface patch needs a single-face default sheet");
                    }
                    sheet_slots.insert(*body);
                    defines.push(*body);
                }
                FeatureKind::Frozen(fz) => {
                    if fz
                        .geometry
                        .brep
                        .as_ref()
                        .is_some_and(|sheet| sheet.solids.is_empty() && sheet.faces.len() == 1)
                    {
                        sheet_slots.insert(fz.body);
                    }
                    defines.push(fz.body);
                }
            }
            for b in uses {
                match slots.get(b.0) {
                    Some(SlotState::Defined) => {}
                    Some(SlotState::Empty) => self.err(
                        &site,
                        format!("body slot #{} is used before it is made", b.0),
                    ),
                    Some(SlotState::Consumed) => self.err(
                        &site,
                        format!("body slot #{} was consumed by an earlier feature", b.0),
                    ),
                    None => self.err(&site, format!("no body slot #{}", b.0)),
                }
            }
            for b in defines {
                match slots.get_mut(b.0) {
                    Some(s) if *s == SlotState::Empty => *s = SlotState::Defined,
                    Some(_) => self.err(&site, format!("body slot #{} is made twice", b.0)),
                    None => self.err(&site, format!("no body slot #{}", b.0)),
                }
            }
            for b in consumes {
                if let Some(s) = slots.get_mut(b.0) {
                    *s = SlotState::Consumed;
                }
            }
        }
        for (i, o) in comp.occurrences.iter().enumerate() {
            self.occurrence(&format!("{}/occurrence[{i}] {}", comp.name, o.name), o);
        }
    }

    fn occurrence(&mut self, site: &str, o: &Occurrence) {
        if self.model.components.get(o.component.0).is_none() {
            self.err(site, format!("no component #{}", o.component.0));
        }
        for (p, id, slot) in placement_exprs(&o.placement) {
            self.expr(&format!("{site}.{p}"), id, slot);
        }
    }

    /// No component contains itself through its occurrences.
    fn acyclic(&mut self) {
        let n = self.model.components.len();
        // 0 = unvisited, 1 = on the stack, 2 = done. Iterative DFS.
        let mut state = vec![0u8; n];
        for start in 0..n {
            if state[start] != 0 {
                continue;
            }
            let mut stack: Vec<(usize, usize)> = vec![(start, 0)];
            state[start] = 1;
            while let Some(&mut (c, ref mut next)) = stack.last_mut() {
                let children = &self.model.components[c].occurrences;
                if *next < children.len() {
                    let child = children[*next].component.0;
                    *next += 1;
                    match state.get(child) {
                        Some(0) => {
                            state[child] = 1;
                            stack.push((child, 0));
                        }
                        Some(1) => {
                            let name = self.model.components[child].name.clone();
                            self.err(format!("component {name}"), "contains itself");
                            return;
                        }
                        _ => {}
                    }
                } else {
                    state[c] = 2;
                    stack.pop();
                }
            }
        }
    }

    fn connectors(&mut self) {
        for (i, c) in self.model.connectors.iter().enumerate() {
            let site = format!("connector[{i}] {}", c.kind);
            for p in [&c.a, &c.b] {
                if self.model.occurrence(p).is_none() {
                    self.err(&site, format!("no occurrence at {:?}", p.0));
                }
            }
            for (p, id, slot) in connector_exprs(c) {
                self.expr(&format!("{site}.{p}"), id, slot);
            }
        }
    }

    /// The joints: existing, distinct occurrences, each placed by one joint whose base is
    /// placed by an EARLIER joint or by none (the solve order — so no cycle), no occurrence
    /// placed both by a joint and inside one placed by a joint above it, limits only on a
    /// limited kind, every expression of its slot's kind, a known connector, unique names.
    fn joints(&mut self) {
        let mut names = BTreeSet::new();
        let mut placed: BTreeSet<&[usize]> = BTreeSet::new();
        for (i, j) in self.model.joints.iter().enumerate() {
            let site = format!("joint[{i}] {}", j.name);
            if !names.insert(j.name.as_str()) {
                self.err(&site, "name used twice");
            }
            for p in [&j.base, &j.placed] {
                if self.model.occurrence(p).is_none() {
                    self.err(&site, format!("no occurrence at {:?}", p.0));
                }
            }
            if j.base == j.placed {
                self.err(&site, "an occurrence jointed to itself");
            }
            if j.base.0.starts_with(&j.placed.0) {
                self.err(&site, "its base lies inside the occurrence it places");
            }
            let later = self.model.joints[i + 1..]
                .iter()
                .any(|k| k.placed == j.base);
            if later {
                self.err(
                    &site,
                    "its base is placed by a LATER joint (joints follow the solve order)",
                );
            }
            if !placed.insert(j.placed.0.as_slice()) {
                self.err(&site, "its occurrence is placed by another joint too");
            }
            if j.limits.is_some() && j.kind.limited().is_none() {
                self.err(
                    &site,
                    format!("a {} joint has no limited coordinate", j.kind.name()),
                );
            }
            if let Some(c) = j.connector {
                if c >= self.model.connectors.len() {
                    self.err(&site, format!("no connector[{c}]"));
                }
            }
            for (p, id, slot) in joint_exprs(j) {
                self.expr(&format!("{site}.{p}"), id, slot);
            }
        }
        // The loop joints: two existing, distinct occurrences, a known connector, limits only
        // on a limited kind, every expression of its slot's kind.
        for (i, j) in self.model.loop_joints.iter().enumerate() {
            let site = format!("loop_joint[{i}] {}", j.name);
            for p in [&j.base, &j.placed] {
                if self.model.occurrence(p).is_none() {
                    self.err(&site, format!("no occurrence at {:?}", p.0));
                }
            }
            if j.base == j.placed {
                self.err(&site, "an occurrence jointed to itself");
            }
            if j.limits.is_some() && j.kind.limited().is_none() {
                self.err(
                    &site,
                    format!("a {} joint has no limited coordinate", j.kind.name()),
                );
            }
            if let Some(c) = j.connector {
                if c >= self.model.connectors.len() {
                    self.err(&site, format!("no connector[{c}]"));
                }
            }
            for (p, id, slot) in joint_exprs(j) {
                self.expr(&format!("{site}.{p}"), id, slot);
            }
        }
        // A jointed occurrence must not lie inside another jointed one (its pose would be
        // set twice: by its joint and by its parent's).
        for p in &placed {
            if placed.iter().any(|q| q != p && p.starts_with(q)) {
                self.err(
                    format!("joint placing {p:?}"),
                    "the occurrence lies inside another jointed occurrence",
                );
            }
        }
    }
}

impl ParamModel {
    /// Check every rule a writer relies on: parameters (leaves, derived formulas over
    /// EARLIER free parameters, defaults), the dimension of every expression slot, feature
    /// references (an earlier sketch of the right kind), body-slot def-use order, the
    /// occurrence tree (no cycle), the connectors' occurrences and the joints (solve order,
    /// one joint per placed occurrence). All violations, in
    /// model order.
    pub fn validate(&self) -> Result<(), Vec<ModelError>> {
        let mut c = Check {
            model: self,
            errors: Vec::new(),
        };
        c.params();
        let mut names = BTreeSet::new();
        for comp in &self.components {
            if !names.insert(comp.name.as_str()) {
                c.err(format!("component {}", comp.name), "name used twice");
            }
            c.component(comp);
        }
        for (i, o) in self.occurrences.iter().enumerate() {
            c.occurrence(&format!("occurrence[{i}] {}", o.name), o);
        }
        c.acyclic();
        if c.errors.is_empty() {
            if walk_occurrences(self, MAX_OCCURRENCES + 1).len() > MAX_OCCURRENCES {
                c.err("occurrences", format!("more than {MAX_OCCURRENCES}"));
            }
            // Sibling occurrence names are unique (member names identify occurrences).
            let mut by_parent: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
            for (_, name, _) in walk_occurrences(self, MAX_OCCURRENCES) {
                let (parent, leaf) = match name.rsplit_once('/') {
                    Some((p, l)) => (p.to_string(), l.to_string()),
                    None => (String::new(), name.clone()),
                };
                if !by_parent.entry(parent).or_default().insert(leaf) {
                    c.err(format!("occurrence {name}"), "member name used twice");
                }
            }
        }
        c.connectors();
        if c.errors.is_empty() {
            c.joints();
        }
        if c.errors.is_empty() {
            Ok(())
        } else {
            Err(c.errors)
        }
    }
}
