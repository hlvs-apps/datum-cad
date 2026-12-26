// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeProcess_Context and ShapeProcess_ShapeContext: the parameters of the operators, and what becomes of a shape and
//! of its parts. The parameters are those of a Resource_Manager; files are read by the caller, who hands the text over.
//! Messages about shapes are not kept.

use std::collections::BTreeMap;

use occt_brepbuilder2::modifier::Modifier;
use occt_geom::Shape as Continuity;
use occt_shapeanalysis::prelude::*;

use super::Operation;
use crate::{Error, Result};

/// Resource_Manager: names with their values.
#[derive(Clone, Debug, Default)]
pub struct Resources(BTreeMap<String, String>);

impl Resources {
    /// SetResource.
    pub fn set(&mut self, name: &str, value: impl ToString) {
        self.0.insert(name.to_string(), value.to_string());
    }

    pub fn get(&self, name: &str) -> Option<&str> {
        self.0.get(name).map(String::as_str)
    }

    pub fn iter(&self) -> impl Iterator<Item = (&str, &str)> {
        self.0.iter().map(|(k, v)| (k.as_str(), v.as_str()))
    }

    /// Load: lines `name : value`. Those that begin with `!` are comments, and lines without a colon are passed over.
    pub fn parse(&mut self, text: &str) {
        const BLANK: [char; 2] = [' ', '\t'];
        for line in text.lines().filter(|l| !l.starts_with('!')) {
            let Some((name, value)) = line.trim_start_matches(BLANK).split_once(':') else { continue };
            let name = name.trim_end_matches(BLANK);
            if name.is_empty() {
                continue;
            }
            let value = value.trim_start_matches(BLANK);
            // A backslash keeps the blank behind it.
            let kept = value.strip_prefix('\\').filter(|v| v.starts_with(['\\', ' ', '\t']));
            self.set(name, kept.unwrap_or(value));
        }
    }
}

/// The number that a text begins with, and what is behind it (strtod; strtol without a fraction).
fn number(s: &str, whole: bool) -> Option<(&str, &str)> {
    let s = s.trim_start();
    let b = s.as_bytes();
    let digits = |mut i: usize| {
        while b.get(i).is_some_and(u8::is_ascii_digit) {
            occt_parallel::tick();
            i += 1;
        }
        i
    };
    let start = usize::from(matches!(b.first(), Some(b'+' | b'-')));
    let mut end = digits(start);
    let mut nb = end - start;
    if !whole {
        if b.get(end) == Some(&b'.') {
            let after = digits(end + 1);
            nb += after - end - 1;
            if nb > 0 {
                end = after;
            }
        }
        if nb > 0 && matches!(b.get(end), Some(b'e' | b'E')) {
            let sign = end + 1 + usize::from(matches!(b.get(end + 1), Some(b'+' | b'-')));
            let after = digits(sign);
            if after > sign {
                end = after;
            }
        }
    }
    (nb > 0).then(|| s.split_at(end))
}

fn real(s: &str) -> Option<f64> {
    number(s, false)?.0.parse().ok()
}

fn integer(s: &str) -> Option<i32> {
    let (n, rest) = number(s, true)?;
    if rest.contains('.') {
        return None;
    }
    n.parse::<i64>().ok().map(|n| n as i32)
}

/// So many replacements after one another are followed for the messages; OCCT follows them without a limit.
const MAX_STEPS: usize = 1000;

pub struct ShapeContext {
    pub resources: Resources,
    /// Down to which kind of shape the changes are recorded; Shape for all.
    pub until: ShapeEnum,
    pub non_manifold: bool,
    /// The surfaces of the faces that `ShapeFix` puts on the side of a pole on which the sectors of the face there are.
    pub by_sectors: Vec<HSurface>,
    /// The operators that failed, and with what.
    pub failed: Vec<(Operation, Error)>,
    /// Messages: what was done with each part of the shape.
    pub messages: HMessages,
    /// What the tools of the operator that runs now said.
    pub(super) said: HMessages,
    scope: Vec<String>,
    shape: Shape,
    result: Shape,
    map: IndexedDataMapOfShape<Shape>,
}

impl ShapeContext {
    pub fn new(s: &Shape) -> Self {
        ShapeContext {
            resources: Resources::default(),
            until: ShapeEnum::Face,
            non_manifold: false,
            by_sectors: vec![],
            failed: vec![],
            messages: HMessages::new(),
            said: HMessages::new(),
            scope: vec![],
            shape: s.clone(),
            result: s.clone(),
            map: IndexedDataMapOfShape::new(),
        }
    }

    /// Init: another shape, with the same parameters.
    pub fn init(&mut self, s: &Shape) {
        self.map = IndexedDataMapOfShape::new();
        self.failed.clear();
        self.messages = HMessages::new();
        self.shape = s.clone();
        self.result = s.clone();
    }

    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    pub fn result(&self) -> &Shape {
        &self.result
    }

    /// Map: what became of the parts of the shape. A null shape stands for one that was taken out.
    pub fn map(&self) -> &IndexedDataMapOfShape<Shape> {
        &self.map
    }

    /// SetResult.
    pub fn set_result(&mut self, s: &Shape) {
        self.result = s.clone();
        bind(&mut self.map, &self.shape, s.clone());
    }

    /// SetScope: the names of parameters are looked for below this one.
    pub fn set_scope(&mut self, name: &str) {
        let full = self.full_name(name);
        self.scope.push(full);
    }

    pub fn unset_scope(&mut self) {
        self.scope.pop();
    }

    fn full_name(&self, name: &str) -> String {
        self.scope.last().map_or_else(|| name.to_string(), |s| format!("{s}.{name}"))
    }

    pub fn string(&self, name: &str) -> Option<&str> {
        self.resources.get(&self.full_name(name))
    }

    /// A value, or the one of the parameter named behind `&`.
    fn value<T>(&self, name: &str, read: impl Fn(&str) -> Option<T>) -> Option<T> {
        let s = self.string(name)?;
        read(s).or_else(|| read(self.resources.get(s.trim_start().strip_prefix('&')?.trim())?))
    }

    /// GetReal, GetInteger and GetBoolean: None when the parameter is not there or is none.
    pub fn real(&self, name: &str) -> Option<f64> {
        self.value(name, real)
    }

    pub fn integer(&self, name: &str) -> Option<i32> {
        self.value(name, integer)
    }

    pub fn boolean(&self, name: &str) -> Option<bool> {
        integer(self.string(name)?).map(|v| v != 0)
    }

    pub fn continuity(&self, name: &str) -> Option<Continuity> {
        Some(match self.string(name)?.trim().to_ascii_uppercase().as_str() {
            "C0" => Continuity::C0,
            "G1" => Continuity::G1,
            "C1" => Continuity::C1,
            "G2" => Continuity::G2,
            "C2" => Continuity::C2,
            "C3" => Continuity::C3,
            "CN" => Continuity::CN,
            _ => return None,
        })
    }

    /// RecordModification with a map of shapes.
    pub fn record_map(&mut self, replaced: &IndexedDataMapOfShape<Shape>) -> Result<()> {
        if replaced.extent() == 0 {
            return Ok(());
        }
        let shape = self.shape.clone();
        self.record_replaced(&shape, replaced)?;
        if let Some(r) = self.map.seek(&self.shape) {
            self.result = r.clone();
        }
        Ok(())
    }

    fn is_deep_enough(&self, s: &Shape) -> bool {
        self.until == ShapeEnum::Shape || s.shape_type() as i32 >= self.until as i32
    }

    fn record_replaced(&mut self, s: &Shape, replaced: &IndexedDataMapOfShape<Shape>) -> Result<()> {
        let key = s.located(Location::default());
        let now = self.map.seek(&key).unwrap_or(&key).clone();
        if !now.is_null() {
            let mut res = now.clone();
            if let Some(r) = replaced.seek(&now.located(s.location().clone())) {
                res = r.clone();
                if now.orientation() != Orientation::Forward {
                    res.reverse();
                }
            } else if (now.shape_type() as i32) < s.shape_type() as i32 {
                // The part was divided before; one of its pieces may be replaced now.
                let new = now.empty_copied().oriented(Orientation::Forward);
                let mut modified = false;
                for sub in TIter::new(&now, false, true) {
                    match replaced.seek(&sub) {
                        Some(n) => {
                            if !n.is_null() {
                                Builder.add(&new, n)?;
                            }
                            modified = true;
                        }
                        None => Builder.add(&new, &sub)?,
                    }
                }
                if modified {
                    if matches!(new.shape_type(), ShapeEnum::Wire | ShapeEnum::Shell) {
                        new.set_closed(bt::is_closed(&new));
                    }
                    res = new;
                }
            }
            if !res.is_equal(&now) {
                bind(&mut self.map, &key, res);
            }
            if let Some(list) = self.said.of(&now).or_else(|| self.said.of(s)) {
                self.pass_on(s, &list);
            }
        }
        if self.is_deep_enough(s) {
            return Ok(());
        }
        for sub in TIter::of(s) {
            self.record_replaced(&sub, replaced)?;
        }
        Ok(())
    }

    fn pass_on(&self, s: &Shape, list: &[&'static str]) {
        for m in list {
            self.messages.send(s, m);
        }
    }

    /// RecordModification with the context of a tool.
    pub fn record(&mut self, reshape: &HReShape) {
        let shape = self.shape.clone();
        self.record_reshaped(&shape, reshape);
        if let Some(r) = self.map.seek(&self.shape) {
            self.result = r.clone();
            self.result.set_location(self.shape.location().clone());
        }
    }

    fn record_reshaped(&mut self, s: &Shape, reshape: &HReShape) {
        if s.is_null() {
            return;
        }
        let key = s.located(Location::default());
        let now = self.map.seek(&key).unwrap_or(&key).clone();
        if !now.is_null() {
            let (status, res) = reshape.status_shape(&now, true);
            if status != 0 && !res.is_equal(&now) {
                bind(&mut self.map, &key, res);
            } else if (now.shape_type() as i32) < s.shape_type() as i32 {
                let res = reshape.apply_until(&now, below(s.shape_type()));
                if !res.is_equal(&now) {
                    bind(&mut self.map, &key, res);
                }
            }
            if !self.said.is_empty() {
                // Through all steps from the part to what it became.
                let mut cur = if self.said.of(s).is_some() { s.clone() } else { now };
                for _ in 0..MAX_STEPS {
                    if let Some(list) = self.said.of(&cur) {
                        self.pass_on(s, &list);
                    }
                    let next = reshape.value(&cur);
                    if next.is_null() || next.is_equal(&cur) {
                        break;
                    }
                    cur = next;
                }
            }
        }
        if self.is_deep_enough(s) {
            return;
        }
        for sub in TIter::new(s, false, true) {
            self.record_reshaped(&sub, reshape);
        }
    }

    /// RecordModification with what a modifier did to a shape.
    pub fn record_modifier(&mut self, s: &Shape, md: &Modifier) -> Result<()> {
        fn explode(s: &Shape, md: &Modifier, until: ShapeEnum, map: &mut IndexedDataMapOfShape<Shape>) -> Result<()> {
            let res = md.modified_shape(s)?;
            if !res.is_equal(s) {
                bind(map, s, res.clone());
            }
            if until == ShapeEnum::Shape || s.shape_type() as i32 >= until as i32 {
                return Ok(());
            }
            for sub in TIter::of(s) {
                explode(&sub, md, until, map)?;
            }
            Ok(())
        }
        let mut map = IndexedDataMapOfShape::new();
        explode(s, md, self.until, &mut map)?;
        self.record_map(&map)
    }
}

/// The kind of shape that follows in TopAbs_ShapeEnum.
fn below(t: ShapeEnum) -> ShapeEnum {
    match t {
        ShapeEnum::Compound => ShapeEnum::CompSolid,
        ShapeEnum::CompSolid => ShapeEnum::Solid,
        ShapeEnum::Solid => ShapeEnum::Shell,
        ShapeEnum::Shell => ShapeEnum::Face,
        ShapeEnum::Face => ShapeEnum::Wire,
        ShapeEnum::Wire => ShapeEnum::Edge,
        ShapeEnum::Edge => ShapeEnum::Vertex,
        ShapeEnum::Vertex | ShapeEnum::Shape => ShapeEnum::Shape,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_are_read_as_resource_manager_reads_them() {
        let mut c = ShapeContext::new(&Shape::default());
        c.resources.parse("! a comment\n\nseq.exec.op : FixShape,DirectFaces\nseq.FixShape.Tolerance3d: 1.5e-3mm\r\n  seq.FixShape.Mode :  12\nseq.FixShape.Ref : & seq.FixShape.Mode\nseq.FixShape.Cont : c2 \nno colon\n a:\\ b");
        c.set_scope("seq");
        assert_eq!(c.string("exec.op"), Some("FixShape,DirectFaces"));
        c.set_scope("FixShape");
        assert_eq!(c.real("Tolerance3d"), Some(1.5e-3));
        assert_eq!(c.integer("Tolerance3d"), None);
        assert_eq!((c.integer("Mode"), c.integer("Ref"), c.boolean("Mode"), c.boolean("Ref")), (Some(12), Some(12), Some(true), None));
        assert_eq!(c.continuity("Cont"), Some(Continuity::C2));
        assert_eq!(c.real("missing"), None);
        c.unset_scope();
        c.unset_scope();
        assert_eq!(c.string("a"), Some(" b"));
    }
}
