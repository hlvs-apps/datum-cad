//! The cut view: which plane, where, what its number says, and whether it cuts anything.
//!
//! Cut along a face, the number is the depth below that face, and as long as the user has not
//! moved the cut by hand a click on another face takes it there ([`Section::follows`]).

use datum_view_proto::{BBox, Camera, Face, NodeRole, Scene, SectionPlane, Surface};

use super::geo::{across, cross, dot, sub, wide, V};
use super::view::corners;
use crate::viewport::{CutArrow, Pull, PullStep, Reading};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Along {
    X,
    Y,
    Z,
    /// A face the user clicked.
    Face,
    /// Whatever plane the agent set.
    Free,
}

/// Why "Face" waits for a click.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ask {
    /// No face was clicked yet.
    Click,
    /// Nothing flat goes along the one that was.
    Sphere,
    FreeForm,
}

#[derive(Debug)]
pub struct Section {
    pub on: bool,
    pub along: Along,
    /// The plane without the flip, so that flipping leaves the number alone.
    normal: V,
    offset: f64,
    /// The user put it there with the arrow or the slider: a place, but no number anybody gave.
    pub by_hand: bool,
    pub flipped: bool,
    /// How far the visible model reaches along the normal.
    reach: Option<(f64, f64)>,
    face: Option<OnFace>,
    /// "Face" was pressed, and the user has not moved the cut since: a click on a face takes the
    /// cut there.
    pub follows: bool,
    pub ask: Option<Ask>,
    /// Where the arrow goes: the point that was clicked, or the cut surface of this node's part.
    at: Option<V>,
    node: Option<u32>,
    /// Counts the cuts, so the arrow knows when to look for another place.
    cut: u64,
    /// As it was when the user took hold of the arrow.
    before: Option<(f64, bool, bool, Option<Ask>)>,
}

/// The face the cut goes along.
#[derive(Debug)]
struct OnFace {
    face: u32,
    /// The plane's offset at the face itself, or through the axis of a round one.
    zero: f64,
    /// From there to the far side of the face's part.
    deep: f64,
    round: bool,
}

impl Default for Section {
    fn default() -> Self {
        Section {
            on: false,
            along: Along::X,
            normal: [1.0, 0.0, 0.0],
            offset: f64::NAN,
            by_hand: false,
            flipped: false,
            reach: None,
            face: None,
            follows: false,
            ask: None,
            at: None,
            node: None,
            cut: 0,
            before: None,
        }
    }
}

impl Section {
    pub fn plane(&self) -> Option<SectionPlane> {
        (self.on && self.offset.is_finite()).then(|| {
            let s = self.side();
            SectionPlane {
                normal: self.normal.map(|x| s * x + 0.0),
                offset: s * self.offset,
            }
        })
    }

    fn side(&self) -> f64 {
        if self.flipped {
            -1.0
        } else {
            1.0
        }
    }

    /// What the number is called and where it is 0, for the plane as [`Self::plane`] gives it.
    fn reading(&self) -> Reading {
        let (before, after) = match (self.along, &self.face) {
            (Along::X, _) => ("X ", ""),
            (Along::Y, _) => ("Y ", ""),
            (Along::Z, _) => ("Z ", ""),
            (Along::Face, Some(f)) if f.round => ("", " from the axis"),
            (Along::Face, _) => ("", " deep"),
            (Along::Free, _) => ("", ""),
        };
        Reading {
            zero: self.side() * self.face.as_ref().map_or(0.0, |f| f.zero),
            backwards: self.face.is_some() != self.flipped,
            before,
            after,
        }
    }

    /// The number: the coordinate, or how deep below the face the cut is.
    pub fn value(&self) -> f64 {
        self.reading().value(self.side() * self.offset)
    }

    /// The user puts the cut there: `by_hand`, or with a number they typed.
    pub fn move_to(&mut self, value: f64, by_hand: bool) {
        self.by_hand = by_hand;
        self.offset = match &self.face {
            Some(f) => f.zero - value,
            None => value,
        };
        self.moved();
    }

    /// Whoever moves the cut wants to point at things in it, not to have it run away.
    fn moved(&mut self) {
        self.follows = false;
        self.ask = None;
    }

    /// From where to where the slider goes.
    pub fn range(&self) -> (f64, f64) {
        match (&self.face, self.reach) {
            (Some(f), _) if f.deep > 1e-6 => (0.0, f.deep),
            (Some(_), _) | (None, None) => (-1.0, 1.0),
            (None, Some(reach)) => reach,
        }
    }

    pub fn arrow(&self) -> Option<CutArrow> {
        self.plane().map(|_| CutArrow {
            at: self.at,
            node: self.node,
            cut: self.cut,
            reading: self.reading(),
        })
    }

    /// What the user does with the arrow; `None`: nothing, so they do not hold it either.
    pub fn pull(&mut self, pull: Option<Pull>) {
        let Some(pull) = pull else {
            self.before = None;
            return;
        };
        let before = (self.offset, self.by_hand, self.follows, self.ask);
        let before = *self.before.get_or_insert(before);
        let offset = self.side() * pull.offset;
        match pull.step {
            PullStep::Back => (self.offset, self.by_hand, self.follows, self.ask) = before,
            _ if offset != self.offset => {
                self.offset = offset;
                self.by_hand = true;
                self.moved();
            }
            _ => {}
        }
        if pull.step != PullStep::Held {
            self.before = None;
        }
    }

    /// The user has hold of the arrow.
    pub fn held(&self) -> bool {
        self.before.is_some()
    }

    /// Show the cut as it was last.
    pub fn open(&mut self) {
        self.on = true;
        self.cut += 1;
    }

    pub fn close(&mut self) {
        self.on = false;
        self.ask = None;
        self.follows &= self.along == Along::Face;
        self.before = None;
    }

    /// Cut across an axis: through the middle of `about`, which the user selected, or of
    /// everything.
    pub fn across_axis(
        &mut self,
        along: Along,
        about: Option<(u32, &BBox)>,
        scene: &Scene,
        shown: &[bool],
    ) {
        let axis = match along {
            Along::Y => 1,
            Along::Z => 2,
            _ => 0,
        };
        let mut normal = [0.0; 3];
        normal[axis] = 1.0;
        let middle = |b: &BBox| (b.min[axis] + b.max[axis]) / 2.0;
        let at = about.map_or(f64::NAN, |(_, b)| middle(b));
        self.begin(along, normal, at);
        self.node = about.map(|(n, _)| n);
        self.measure(scene, shown);
        // A plane that only touches the outside would look like nothing happened.
        if self.misses() || !self.offset.is_finite() {
            self.offset = self.reach.map_or(0.0, |(a, b)| (a + b) / 2.0);
        }
        if about.is_some() {
            return;
        }
        // Between parts that lie side by side the plane would cut nothing, only make half of
        // them vanish. Then it goes through the part next to it.
        let parts = scene.nodes.iter().zip(shown).filter_map(|(n, shown)| {
            let part = *shown && n.role == NodeRole::Part;
            n.bbox.as_ref().filter(|_| part)
        });
        let cuts = |b: &BBox| b.min[axis] < self.offset && self.offset < b.max[axis];
        if !parts.clone().any(cuts) {
            let away = |x: &f64| (x - self.offset).abs();
            let next = parts.map(middle).min_by(|a, b| away(a).total_cmp(&away(b)));
            self.offset = next.unwrap_or(self.offset);
        }
    }

    /// "Face" was pressed, and this is the face that is selected.
    pub fn choose_face(
        &mut self,
        face: Option<(u32, Option<V>)>,
        camera: Option<&Camera>,
        scene: &Scene,
        shown: &[bool],
    ) {
        self.follows = true;
        self.ask = Some(Ask::Click);
        if let Some((face, point)) = face {
            self.along_face(face, point, camera, scene, shown);
        }
    }

    /// The cut already goes along this face.
    pub fn is_along(&self, face: u32) -> bool {
        self.ask.is_none() && self.face.as_ref().is_some_and(|f| f.face == face)
    }

    /// Cut along a flat face, halfway between it and the far side of its part, or through the
    /// axis of a round one. The half nearer to the user goes away. `false`: no plane fits the
    /// face, and the cut stays where it is.
    pub fn along_face(
        &mut self,
        index: u32,
        point: Option<V>,
        camera: Option<&Camera>,
        scene: &Scene,
        shown: &[bool],
    ) -> bool {
        let Some(face) = scene.faces.get(index as usize) else {
            return false;
        };
        let point = point.unwrap_or(face.centroid);
        let eye = camera.map_or([0.0; 3], |c| towards_eye(c, point));
        let (normal, zero, round) = match plane_of(&face.surface, eye) {
            Ok(plane) => plane,
            Err(why) => {
                self.ask = Some(why);
                return false;
            }
        };
        let deep = depth(scene, face, normal, zero);
        let at = if round { zero } else { zero - 0.5 * deep };
        self.begin(Along::Face, normal, at);
        self.follows = true;
        self.face = Some(OnFace {
            face: index,
            zero,
            deep,
            round,
        });
        self.at = Some(point);
        self.open_towards(eye);
        self.measure(scene, shown);
        true
    }

    /// Take away the half that is nearer to the user, who would otherwise look at an outside
    /// that merely got smaller and not see the cut. `back` points from the model to the eye.
    pub fn open_towards(&mut self, back: V) {
        self.flipped = dot(self.normal, back) < -1e-6 * dot(back, back).sqrt();
    }

    /// The agent's plane, as it is.
    pub fn set(&mut self, plane: Option<SectionPlane>, scene: &Scene, shown: &[bool]) {
        let Some(p) = plane else {
            self.close();
            return;
        };
        let along = [Along::X, Along::Y, Along::Z]
            .into_iter()
            .zip(p.normal)
            .find(|(_, n)| *n > 1.0 - 1e-9)
            .map_or(Along::Free, |(a, _)| a);
        self.begin(along, p.normal, p.offset);
        self.measure(scene, shown);
    }

    /// Another design. The count goes on, or the arrow would stand where it stood in the last one.
    pub fn forget(&mut self) {
        *self = Section {
            cut: self.cut,
            ..Section::default()
        };
    }

    /// Another cut than before.
    fn begin(&mut self, along: Along, normal: V, offset: f64) {
        *self = Section {
            on: true,
            along,
            normal,
            offset,
            cut: self.cut + 1,
            ..Section::default()
        };
    }

    /// Another build of the design. The plane stays; its face is looked up in there, so that the
    /// depth is still that below the face.
    pub fn rebuilt(&mut self, old: &Scene, new: &Scene) {
        self.node = None;
        let Some(was) = self.face.take() else {
            return;
        };
        match find_again(old, new, was.face, self.normal) {
            Some((index, zero)) => {
                let face = &new.faces[index as usize];
                self.face = Some(OnFace {
                    face: index,
                    zero,
                    deep: depth(new, face, self.normal, zero),
                    round: was.round,
                });
            }
            // The face is gone, and with it what the depth was measured from.
            None => {
                self.along = Along::Free;
                self.follows = false;
            }
        }
    }

    /// The visible model changed.
    pub fn measure(&mut self, scene: &Scene, shown: &[bool]) {
        if self.on {
            self.reach = reach(scene, |n| shown.get(n as usize) == Some(&true), self.normal);
        }
    }

    /// The plane cuts nothing that is visible.
    pub fn misses(&self) -> bool {
        self.on
            && self.reach.is_none_or(|(a, b)| {
                let hair = 1e-6 * (b - a).max(1.0);
                self.offset <= a + hair || self.offset >= b - hair
            })
    }
}

/// The face of the next build that one of the last has become, and the offset of the plane with
/// this normal along it: made by the same step, of the same kind, and of several the one that moved
/// least.
pub fn find_again(old: &Scene, new: &Scene, face: u32, normal: V) -> Option<(u32, f64)> {
    let face = old.faces.get(face as usize)?;
    let before = offset_along(&face.surface, normal)?;
    let key = old.keys().into_iter().nth(face.node as usize)?;
    let node = new.keys().iter().position(|k| *k == key)? as u32;
    let kind = std::mem::discriminant(&face.surface);
    let same = new.faces.iter().zip(0u32..).filter_map(|(f, i)| {
        let like = f.node == node && std::mem::discriminant(&f.surface) == kind;
        Some((i, offset_along(&f.surface, normal).filter(|_| like)?))
    });
    let away = |zero: f64| (zero - before).abs();
    same.min_by(|a, b| away(a.1).total_cmp(&away(b.1)))
}

/// From `point` to the eye; in a parallel view towards the user.
fn towards_eye(c: &Camera, point: V) -> V {
    sub(c.eye, if c.perspective { point } else { c.target })
}

/// The plane that goes along a face: its normal, its offset there, and whether it goes through
/// an axis. A plane through an axis that would be seen nearly edge on gives way to the one
/// across it, or the user would not see into the cut; `eye` points to them.
fn plane_of(s: &Surface, eye: V) -> Result<(V, f64, bool), Ask> {
    match s {
        Surface::Plane { origin, normal } => Ok((*normal, dot(*origin, *normal), false)),
        Surface::Cylinder { origin, axis, .. }
        | Surface::Cone { origin, axis, .. }
        | Surface::Torus {
            center: origin,
            axis,
            ..
        } => {
            let one = across(*axis);
            let other = cross(*axis, one);
            let towards = |n: V| dot(n, eye).abs();
            let n = if towards(other) > 2.0 * towards(one) {
                other
            } else {
                one
            };
            // The depth grows away from the user.
            let n = if dot(n, eye) < 0.0 {
                n.map(|x| 0.0 - x)
            } else {
                n
            };
            Ok((n, dot(*origin, n), true))
        }
        Surface::Sphere { .. } => Err(Ask::Sphere),
        Surface::Other { .. } => Err(Ask::FreeForm),
    }
}

/// The offset of a plane with this normal along a face, if it can go along it.
pub fn offset_along(s: &Surface, n: V) -> Option<f64> {
    match s {
        Surface::Plane { origin, normal } => {
            (dot(*normal, n) > 1.0 - 1e-9).then(|| dot(*origin, n))
        }
        Surface::Cylinder { origin, axis, .. }
        | Surface::Cone { origin, axis, .. }
        | Surface::Torus {
            center: origin,
            axis,
            ..
        } => (dot(*axis, n).abs() < 1e-6).then(|| dot(*origin, n)),
        Surface::Sphere { .. } | Surface::Other { .. } => None,
    }
}

/// How far below the plane `normal . p = zero` the part of `face` reaches.
fn depth(scene: &Scene, face: &Face, normal: V, zero: f64) -> f64 {
    let top = || scene.path(face.node).first().copied();
    let part = scene.part_of(face.node).or_else(top);
    let of_it = |n: u32| part.is_some_and(|p| scene.is_below(n, p));
    reach(scene, of_it, normal).map_or(0.0, |(low, _)| (zero - low).max(0.0))
}

/// From where to where the faces reach along `normal` whose node `counts`.
fn reach(scene: &Scene, counts: impl Fn(u32) -> bool, normal: V) -> Option<(f64, f64)> {
    let counted: Vec<bool> = (0..scene.nodes.len() as u32).map(counts).collect();
    let counts = |f: u32| {
        let face = scene.faces.get(f as usize);
        face.is_some_and(|f| counted.get(f.node as usize) == Some(&true))
    };
    let mut out: Option<(f64, f64)> = None;
    let mut take = |p: V| {
        let d = dot(p, normal);
        out = Some(out.map_or((d, d), |(a, b)| (a.min(d), b.max(d))));
    };
    let m = &scene.mesh;
    // The boxes are exact, the corners of the mesh are not: the middle of a round part came out
    // at 0.01 mm. Along a slanted direction a box reaches too far, so there it is the mesh.
    let along_axis = normal.iter().any(|n| n.abs() > 1.0 - 1e-9);
    if along_axis || m.triangles.is_empty() {
        for (i, f) in scene.faces.iter().enumerate() {
            if counts(i as u32) {
                corners(&f.bbox).into_iter().for_each(&mut take);
            }
        }
    } else {
        for (t, f) in m.triangles.iter().zip(&m.triangle_face) {
            if counts(*f) {
                t.iter().for_each(|v| take(wide(m.positions[*v as usize])));
            }
        }
    }
    out
}
