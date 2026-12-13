//! The cut view: which plane, where, and whether it cuts anything.

use datum_view_proto::{BBox, Face, NodeRole, Scene, SectionPlane, Surface};

use super::geo::{across, dot, wide, V};
use super::view::corners;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Along {
    X,
    Y,
    Z,
    /// A picked face, or whatever plane the agent set.
    Free,
}

#[derive(Debug)]
pub struct Section {
    pub on: bool,
    pub along: Along,
    /// The plane without the flip, so that flipping leaves the slider alone.
    normal: V,
    pub offset: f64,
    pub flipped: bool,
    /// How far the visible model reaches along the normal.
    pub reach: Option<(f64, f64)>,
}

impl Default for Section {
    fn default() -> Self {
        Section {
            on: false,
            along: Along::X,
            normal: [1.0, 0.0, 0.0],
            offset: f64::NAN,
            flipped: false,
            reach: None,
        }
    }
}

impl Section {
    pub fn plane(&self) -> Option<SectionPlane> {
        (self.on && self.offset.is_finite()).then(|| {
            let s = if self.flipped { -1.0 } else { 1.0 };
            SectionPlane {
                normal: self.normal.map(|x| s * x + 0.0),
                offset: s * self.offset,
            }
        })
    }

    /// Cut across an axis: through the middle of `about`, which the user selected, or of
    /// everything.
    pub fn across_axis(
        &mut self,
        along: Along,
        about: Option<&BBox>,
        scene: &Scene,
        shown: &[bool],
    ) {
        self.along = along;
        let axis = match along {
            Along::X | Along::Free => 0,
            Along::Y => 1,
            Along::Z => 2,
        };
        let mut normal = [0.0; 3];
        normal[axis] = 1.0;
        let middle = |b: &BBox| (b.min[axis] + b.max[axis]) / 2.0;
        self.turn(normal, about.map_or(f64::NAN, middle), scene, shown);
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

    /// Cut along a flat face, or through the axis of a round one.
    pub fn along_face(&mut self, face: &Face, scene: &Scene, shown: &[bool]) {
        if let Some((normal, at)) = cut_for(&face.surface) {
            self.along = Along::Free;
            self.turn(normal, at, scene, shown);
        }
    }

    /// Take away the half that is nearer to the user, who would otherwise look at an outside
    /// that merely got smaller and not see the cut. `back` points from the model to the eye.
    pub fn open_towards(&mut self, back: V) {
        self.flipped = dot(self.normal, back) < -1e-6 * dot(back, back).sqrt();
    }

    /// The agent's plane, as it is.
    pub fn set(&mut self, plane: Option<SectionPlane>, scene: &Scene, shown: &[bool]) {
        self.on = plane.is_some();
        if let Some(p) = plane {
            self.flipped = false;
            self.normal = p.normal;
            self.offset = p.offset;
            self.along = [Along::X, Along::Y, Along::Z]
                .into_iter()
                .zip(p.normal)
                .find(|(_, n)| *n > 1.0 - 1e-9)
                .map_or(Along::Free, |(a, _)| a);
            self.measure(scene, shown);
        }
    }

    fn turn(&mut self, normal: V, at: f64, scene: &Scene, shown: &[bool]) {
        self.on = true;
        self.flipped = false;
        self.normal = normal;
        self.offset = at;
        self.measure(scene, shown);
        // A plane that only touches the outside would look like nothing happened.
        if self.misses() || !self.offset.is_finite() {
            self.offset = self.reach.map_or(0.0, |(a, b)| (a + b) / 2.0);
        }
    }

    /// The visible model changed.
    pub fn measure(&mut self, scene: &Scene, shown: &[bool]) {
        if self.on {
            self.reach = reach(scene, shown, self.normal);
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

/// The plane a face suggests.
pub fn cut_for(s: &Surface) -> Option<(V, f64)> {
    match s {
        Surface::Plane { origin, normal } => Some((*normal, dot(*origin, *normal))),
        Surface::Cylinder { origin, axis, .. }
        | Surface::Cone { origin, axis, .. }
        | Surface::Torus {
            center: origin,
            axis,
            ..
        } => {
            let n = across(*axis);
            Some((n, dot(*origin, n)))
        }
        Surface::Sphere { .. } | Surface::Other { .. } => None,
    }
}

/// From where to where the visible faces reach along `normal`. `shown` is per node.
fn reach(scene: &Scene, shown: &[bool], normal: V) -> Option<(f64, f64)> {
    let visible = |f: u32| {
        scene
            .faces
            .get(f as usize)
            .and_then(|f| shown.get(f.node as usize))
            .is_some_and(|s| *s)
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
            if visible(i as u32) {
                corners(&f.bbox).into_iter().for_each(&mut take);
            }
        }
    } else {
        for (t, f) in m.triangles.iter().zip(&m.triangle_face) {
            if visible(*f) {
                t.iter().for_each(|v| take(wide(m.positions[*v as usize])));
            }
        }
    }
    out
}
