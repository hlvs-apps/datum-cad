//! [`ParamModel::evaluate`]: every number of the model at one parameter point.

use std::collections::BTreeMap;

use datum_core::assembly::Transform;
use datum_core::param::ExprEval;

use super::loops::area_issues;
use super::*;

/// The numbers of one feature (or occurrence / connector) at the evaluated point.
#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedFeature {
    /// `component/feature`, `occurrence <member name>` or `connector[i] <kind>`.
    pub site: String,
    pub construct: Construct,
    /// `(path, value)` per expression slot, in the model's walk order
    /// (`curves[0].corner.u`, `distance`, …).
    pub numbers: Vec<(String, Quantity)>,
}

/// Whether a guard holds at the evaluated point.
#[derive(Clone, Debug, PartialEq)]
pub enum GuardStatus {
    Holds,
    /// The point is outside the region the model describes (datum would decide
    /// differently there — re-export).
    Violated,
    /// The guard could not be evaluated there.
    Error(String),
}

/// A number that could not be evaluated, or a point entry that names no free parameter.
#[derive(Clone, Debug, PartialEq)]
pub struct EvalIssue {
    pub site: String,
    pub error: String,
}

/// Every number of the model at one parameter point.
#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedModel {
    /// Every parameter's value (free: given or default; derived: computed).
    pub params: BTreeMap<String, Quantity>,
    /// Per [`ParamModel::guards`] entry, index-aligned.
    pub guards: Vec<GuardStatus>,
    /// Every component's features (components in order, features in order), then every
    /// occurrence (depth-first), every connector and every joint.
    pub features: Vec<EvaluatedFeature>,
    /// Every occurrence's POSE in the root's frame (depth-first, [`walk_occurrences`]
    /// order): placed by its joint (`docs/targets/JOINTS.md`), else by its placement in its
    /// parent's pose. Empty when a number it needs failed (an issue says which).
    pub poses: Vec<EvaluatedPose>,
    /// What could not be evaluated.
    pub issues: Vec<EvalIssue>,
}

impl EvaluatedModel {
    /// The value at `site` / `path`, if evaluated.
    pub fn number(&self, site: &str, path: &str) -> Option<Quantity> {
        self.features
            .iter()
            .find(|f| f.site == site)?
            .numbers
            .iter()
            .find(|(p, _)| p == path)
            .map(|(_, q)| *q)
    }

    /// Every number as `(site:path, value)`, in order.
    pub fn numbers(&self) -> impl Iterator<Item = (String, Quantity)> + '_ {
        self.features.iter().flat_map(|f| {
            f.numbers
                .iter()
                .map(move |(p, q)| (format!("{}:{p}", f.site), *q))
        })
    }

    /// The pose of the occurrence at `path`, if evaluated.
    pub fn pose(&self, path: &OccPath) -> Option<&EvaluatedPose> {
        self.poses.iter().find(|p| p.path == *path)
    }

    /// Whether every guard holds and nothing failed to evaluate.
    pub fn is_valid(&self) -> bool {
        self.issues.is_empty() && self.guards.iter().all(|g| *g == GuardStatus::Holds)
    }
}

impl ParamModel {
    /// Every number of every feature, occurrence and connector with the FREE parameters
    /// bound to `point` (a missing one takes its default). An entry of `point` that names
    /// no free parameter — an unknown or a DERIVED one — is an issue (a derived
    /// parameter is computed, never set), and so are areas of one sketch that touch or overlap
    /// there. Never panics: what fails is an issue.
    pub fn evaluate(&self, point: &BTreeMap<String, Quantity>) -> EvaluatedModel {
        let mut issues = Vec::new();
        let mut bound: BTreeMap<String, Quantity> = BTreeMap::new();
        for p in &self.params {
            if let ParamRole::Free { .. } = p.role {
                bound.insert(
                    p.name.clone(),
                    point.get(&p.name).copied().unwrap_or(p.default),
                );
            }
        }
        for name in point.keys() {
            if !bound.contains_key(name) {
                issues.push(EvalIssue {
                    site: format!("point {name}"),
                    error: match self.param(name) {
                        Some(_) => "a derived parameter is computed, not set".to_string(),
                        None => "names no parameter".to_string(),
                    },
                });
            }
        }
        let mut ev = ExprEval::new(&self.arena, &bound);
        let mut params = BTreeMap::new();
        for p in &self.params {
            let id = match p.role {
                ParamRole::Free { leaf } => leaf,
                ParamRole::Derived { expr } => expr,
            };
            match ev.value(id) {
                Ok(q) => {
                    params.insert(p.name.clone(), q);
                }
                Err(e) => issues.push(EvalIssue {
                    site: format!("parameter {}", p.name),
                    error: e.to_string(),
                }),
            }
        }
        let guards = self
            .guards
            .iter()
            .map(|g| match g.cond.evaluate(&mut ev) {
                Ok(b) if b == g.outcome => GuardStatus::Holds,
                Ok(_) => GuardStatus::Violated,
                Err(e) => GuardStatus::Error(e.to_string()),
            })
            .collect();
        let mut features = Vec::new();
        let mut record = |site: String,
                          construct: Construct,
                          exprs: Vec<(String, ExprId, ValueKind)>,
                          ev: &mut ExprEval<'_>,
                          issues: &mut Vec<EvalIssue>| {
            let mut numbers = Vec::with_capacity(exprs.len());
            for (path, id, _) in exprs {
                match ev.value(id) {
                    Ok(q) => numbers.push((path, q)),
                    Err(e) => issues.push(EvalIssue {
                        site: format!("{site}:{path}"),
                        error: e.to_string(),
                    }),
                }
            }
            features.push(EvaluatedFeature {
                site,
                construct,
                numbers,
            });
        };
        for c in &self.components {
            for f in &c.features {
                record(
                    format!("{}/{}", c.name, f.name),
                    f.kind.construct(),
                    feature_exprs(&f.kind),
                    &mut ev,
                    &mut issues,
                );
            }
        }
        for (_, name, occ) in walk_occurrences(self, MAX_OCCURRENCES) {
            record(
                format!("occurrence {name}"),
                Construct::Occurrence,
                placement_exprs(&occ.placement),
                &mut ev,
                &mut issues,
            );
        }
        for (i, c) in self.connectors.iter().enumerate() {
            record(
                format!("connector[{i}] {}", c.kind),
                Construct::Connector,
                connector_exprs(c),
                &mut ev,
                &mut issues,
            );
        }
        for (i, j) in self.joints.iter().enumerate() {
            record(
                format!("joint[{i}] {}", j.name),
                Construct::Joint,
                joint_exprs(j),
                &mut ev,
                &mut issues,
            );
        }
        // Of numbers that evaluate: what does not is reported above.
        if issues.is_empty() {
            issues = area_issues(self, &mut ev);
        }
        let poses = if issues.is_empty() {
            match self.poses_with(&mut ev) {
                Ok(p) => p,
                Err(e) => {
                    issues.push(e);
                    Vec::new()
                }
            }
        } else {
            Vec::new()
        };
        EvaluatedModel {
            params,
            guards,
            features,
            poses,
            issues,
        }
    }

    /// Every occurrence's pose with the numbers of `ev` (see [`EvaluatedModel::poses`]).
    fn poses_with(&self, ev: &mut ExprEval<'_>) -> Result<Vec<EvaluatedPose>, EvalIssue> {
        let fail = |site: String, error: String| EvalIssue { site, error };
        let occs = walk_occurrences(self, MAX_OCCURRENCES);
        let mut placed_by: BTreeMap<&[usize], usize> = BTreeMap::new();
        for (k, j) in self.joints.iter().enumerate() {
            placed_by.entry(j.placed.0.as_slice()).or_insert(k);
        }
        let mut local: Vec<Transform> = Vec::with_capacity(occs.len());
        for (_, name, occ) in &occs {
            local.push(
                placement_transform(ev, &occ.placement)
                    .map_err(|e| fail(format!("occurrence {name}"), e))?,
            );
        }
        let mut motion: Vec<Transform> = Vec::with_capacity(self.joints.len());
        for (k, j) in self.joints.iter().enumerate() {
            motion.push(
                joint_transform(ev, j).map_err(|e| fail(format!("joint[{k}] {}", j.name), e))?,
            );
        }
        // Resolve in passes: an occurrence needs its parent's (or its joint base's) pose
        // first. Bounded by the occurrence count (a cycle leaves some unresolved).
        let mut world: BTreeMap<&[usize], Transform> = BTreeMap::new();
        for _ in 0..=occs.len() {
            let mut progress = false;
            for (i, (path, _, _)) in occs.iter().enumerate() {
                let key = path.0.as_slice();
                if world.contains_key(key) {
                    continue;
                }
                let pose = match placed_by.get(key) {
                    Some(&k) => match world.get(self.joints[k].base.0.as_slice()) {
                        Some(b) => b.compose(&motion[k]),
                        None => continue,
                    },
                    None => match key.split_last() {
                        Some((_, up)) if !up.is_empty() => match world.get(up) {
                            Some(p) => p.compose(&local[i]),
                            None => continue,
                        },
                        _ => local[i],
                    },
                };
                world.insert(key, pose);
                progress = true;
            }
            if !progress {
                break;
            }
        }
        let mut out = Vec::with_capacity(occs.len());
        for (path, name, _) in &occs {
            let Some(pose) = world.get(path.0.as_slice()) else {
                return Err(fail(
                    format!("occurrence {name}"),
                    "its joint chain does not reach a placed occurrence".to_string(),
                ));
            };
            out.push(EvaluatedPose {
                path: path.clone(),
                name: name.clone(),
                pose: *pose,
                jointed: placed_by.contains_key(path.0.as_slice()),
            });
        }
        Ok(out)
    }
}

/// A value of `ev` as an `f64` (an error message when it fails or is not finite).
pub(super) fn num(ev: &mut ExprEval<'_>, id: ExprId) -> Result<f64, String> {
    let q = ev
        .value(id)
        .map_err(|e| format!("expression #{}: {e}", id.index()))?;
    if q.value.is_finite() {
        Ok(q.value)
    } else {
        Err(format!("expression #{} is not finite", id.index()))
    }
}

fn v3(ev: &mut ExprEval<'_>, v: V3) -> Result<[f64; 3], String> {
    Ok([num(ev, v[0])?, num(ev, v[1])?, num(ev, v[2])?])
}

/// A placement as a rigid transform.
fn placement_transform(ev: &mut ExprEval<'_>, p: &Placement) -> Result<Transform, String> {
    let rot = match p.rotation {
        Rotation::Identity => Transform::IDENTITY.rot,
        Rotation::AxisAngle { axis, angle } => {
            let a = v3(ev, axis)?;
            Transform::rotation(a[0], a[1], a[2], num(ev, angle)?)
                .ok_or("a zero rotation axis")?
                .rot
        }
        Rotation::Basis { x, y, z } => {
            let (x, y, z) = (v3(ev, x)?, v3(ev, y)?, v3(ev, z)?);
            [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
        }
    };
    Ok(Transform {
        rot,
        trans: v3(ev, p.translation)?,
    })
}

/// A mate frame as the transform from its coordinates to its component's: the columns `x`,
/// `y = z × x`, `z` (both axes normalized), translated to `origin`.
pub fn frame_transform(origin: [f64; 3], z: [f64; 3], x: [f64; 3]) -> Result<Transform, String> {
    let unit = |v: [f64; 3]| {
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        (n.is_finite() && n > 1e-12).then(|| [v[0] / n, v[1] / n, v[2] / n])
    };
    let z = unit(z).ok_or("a mate frame's z axis is zero")?;
    let x = unit(x).ok_or("a mate frame's x axis is zero")?;
    let y = [
        z[1] * x[2] - z[2] * x[1],
        z[2] * x[0] - z[0] * x[2],
        z[0] * x[1] - z[1] * x[0],
    ];
    Ok(Transform {
        rot: [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]],
        trans: origin,
    })
}

fn mate(ev: &mut ExprEval<'_>, m: &MateFrame) -> Result<Transform, String> {
    frame_transform(v3(ev, m.origin)?, v3(ev, m.z)?, v3(ev, m.x)?)
}

/// The unit vector of a coordinate axis.
pub fn axis_unit(a: Axis) -> [f64; 3] {
    match a {
        Axis::X => [1.0, 0.0, 0.0],
        Axis::Y => [0.0, 1.0, 0.0],
        Axis::Z => [0.0, 0.0, 1.0],
    }
}

/// The turn `at` (rad) moved by whole turns into the range `lo ..= hi` (a turn read off a
/// pose is the principal `atan2` angle, a range need not contain it: a pivot at 270° with
/// limits 250° … 290° reads −90°). A turn already inside (float noise at an end included)
/// is returned UNCHANGED — in a range wider than a turn, 400° in 0° … 720° stays 400°, and
/// a full-turn pivot's 360° in 0° … 360° stays at its upper stop. Else the lowest shift
/// inside; when none lands inside (a range shorter than a turn the pose is outside of), the
/// shift nearest the range. A non-finite input is returned as is.
pub fn turn_within(at: f64, lo: f64, hi: f64) -> f64 {
    use std::f64::consts::TAU;
    if !(at.is_finite() && lo.is_finite() && hi.is_finite()) {
        return at;
    }
    // Float noise at an end must not push the turn a whole turn away.
    let eps = 1e-9 * lo.abs().max(hi.abs()).max(1.0);
    if lo - eps <= at && at <= hi + eps {
        return at;
    }
    let up = at + ((lo - eps - at) / TAU).ceil() * TAU;
    if up <= hi + eps {
        return up;
    }
    let down = up - TAU;
    if up - hi <= lo - down {
        up
    } else {
        down
    }
}

/// A joint's motion `K = T(offset · a) · R(a, angle)` (`a` the kind's axis).
pub fn joint_motion(kind: JointKind, angle: f64, offset: f64) -> Transform {
    let a = axis_unit(kind.axis());
    let mut k = Transform::rotation(a[0], a[1], a[2], angle).unwrap_or(Transform::IDENTITY);
    k.trans = [a[0] * offset, a[1] * offset, a[2] * offset];
    k
}

/// `F_base ∘ K ∘ F_placed⁻¹`: the placed occurrence's pose in the base's frame.
fn joint_transform(ev: &mut ExprEval<'_>, j: &Joint) -> Result<Transform, String> {
    let fb = mate(ev, &j.frame_base)?;
    let fp = mate(ev, &j.frame_placed)?;
    let k = joint_motion(j.kind, num(ev, j.angle)?, num(ev, j.offset)?);
    Ok(fb.compose(&k).compose(&fp.inverse()))
}
