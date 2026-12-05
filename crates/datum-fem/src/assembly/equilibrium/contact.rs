//! Small-sliding face contact. Integrate the normal penalty and Coulomb return map
//! over each quadratic secondary face, projecting each quadrature point onto the
//! opposing face. Each force has its virtual-work-consistent opposite on the master.
use super::*;
use std::sync::Arc;

pub(super) struct Map {
    pub nodes: Arc<[usize]>,
    columns: Arc<[usize]>,
    weights: Vec<f64>,
}

impl Map {
    fn new(terms: impl IntoIterator<Item = (u32, f64)>) -> Self {
        let mut weights = BTreeMap::new();
        for (n, w) in terms {
            *weights.entry(n as usize).or_insert(0.0) += w;
        }
        let (nodes, weights): (Vec<_>, Vec<_>) =
            weights.into_iter().filter(|(_, w)| w.abs() > 1e-14).unzip();
        Self {
            nodes: nodes.into(),
            weights,
            columns: Arc::default(),
        }
    }

    /// Reuse a face pair's CSR offsets at every quadrature point and Newton iteration.
    pub fn prepare(
        &mut self,
        k: &Csr,
        cache: &mut BTreeMap<Arc<[usize]>, Arc<[usize]>>,
    ) -> Result<(), FemError> {
        if let Some(cols) = cache.get(&self.nodes) {
            self.columns = cols.clone();
            return Ok(());
        }
        let mut offsets = Vec::with_capacity(self.nodes.len().pow(2));
        for &n in self.nodes.iter() {
            let row = k.row(3 * n).0;
            for &m in self.nodes.iter() {
                offsets.push(
                    row.binary_search(&(3 * m))
                        .map_err(|_| solver_error("missing contact node in sparse stiffness"))?,
                );
            }
        }
        self.columns = offsets.into();
        cache.insert(self.nodes.clone(), self.columns.clone());
        Ok(())
    }

    pub fn displacement(&self, u: &[f64]) -> Vec3 {
        let mut v = [0.; 3];
        for (&n, &w) in self.nodes.iter().zip(&self.weights) {
            for d in 0..3 {
                v[d] += w * u[3 * n + d];
            }
        }
        v
    }

    pub fn scatter(&self, law: &Interaction, residual: &mut [f64], tangent: Option<&mut Csr>) {
        for (&n, &a) in self.nodes.iter().zip(&self.weights) {
            for i in 0..3 {
                residual[3 * n + i] += a * law.internal[i];
            }
        }
        let Some(k) = tangent else {
            return;
        };
        if law.tangent.iter().flatten().all(|v| *v == 0.) {
            return;
        }
        for ((&n, &a), columns) in self
            .nodes
            .iter()
            .zip(&self.weights)
            .zip(self.columns.chunks_exact(self.nodes.len()))
        {
            let r = 3 * n;
            for (&at, &b) in columns.iter().zip(&self.weights) {
                for i in 0..3 {
                    let ix = k.ptr[r + i] + at;
                    for j in 0..3 {
                        k.val[ix + j] += a * b * law.tangent[i][j];
                    }
                }
            }
        }
    }
}

pub(super) struct Interaction {
    internal: Vec3,
    tangent: [[f64; 3]; 3],
}

impl Interaction {
    pub fn axial(axis: Vec3, force: f64, kn: f64, kt: f64) -> Self {
        Self {
            internal: scale(axis, force),
            tangent: std::array::from_fn(|i| {
                std::array::from_fn(|j| {
                    (kn - kt) * axis[i] * axis[j] + if i == j { kt } else { 0.0 }
                })
            }),
        }
    }
}

pub(super) struct ContactPoint {
    pub map: Map,
    normal: Vec3,
    initial_gap: f64,
    penalty: f64,
    area: f64,
    friction: f64,
    pub face: (u32, u8),
}

impl ContactPoint {
    pub fn pressure(&self, v: Vec3) -> f64 {
        (-self.penalty * (self.initial_gap + dot(v, self.normal))).max(0.0)
    }

    pub fn response(&self, v: Vec3, history: Vec3) -> (Interaction, Vec3) {
        let dn = dot(v, self.normal);
        let tang = sub(v, scale(self.normal, dn));
        let p = self.pressure(v);
        if self.initial_gap + dn > 1e-12 {
            return (Interaction::axial(self.normal, 0., 0., 0.), tang);
        }
        let kt = self.penalty * STICK_SLOPE_FRACTION;
        let elastic = sub(tang, history);
        let slip = norm(elastic);
        let limit = self.friction * p;
        let sliding = kt * slip > limit && slip > 0.;
        let secant = if sliding {
            limit / slip
        } else if self.friction > 0.0 {
            kt
        } else {
            0.0
        };
        let shear = scale(elastic, secant);
        let mut law = Interaction::axial(
            self.normal,
            -p * self.area,
            self.area * self.penalty,
            self.area * secant,
        );
        law.internal = add(law.internal, scale(shear, self.area));
        // A sliding traction turns perpendicular to the slip direction, and has
        // fixed magnitude at fixed pressure. Lag its pressure dependence in the
        // tangent; the residual always uses the current Coulomb limit.
        if sliding {
            let dir = scale(elastic, 1.0 / slip);
            for i in 0..3 {
                for j in 0..3 {
                    law.tangent[i][j] -= self.area * secant * dir[i] * dir[j];
                }
            }
        }
        (law, sub(tang, scale(shear, 1.0 / kt)))
    }
}

/// Integrate over the intersection of each facing pair. Both face interpolants are
/// smooth inside each resulting polygon; a fixed rule on the slave alone can miss
/// the edge of a partial overlap and can miss the largest pressure on a fine master.
pub(super) fn points(
    model: &Model,
    problem: &AssemblyProblem<'_>,
    h: f64,
) -> Result<Vec<ContactPoint>, FemError> {
    use fieldcraft_fem::{
        contact::{bounds, Grid},
        mortar,
    };
    let mut points = Vec::new();
    let InterfaceModel::Contact { friction } = problem.interface else {
        return Ok(points);
    };
    let d = problem.contact_distance;
    let coords = &model.mesh.nodes;
    for interface in model.interfaces.iter().filter(|i| !i.tied) {
        let masters: Vec<_> = interface
            .master
            .iter()
            .map(|&k| {
                let f = &model.facets[k];
                let xyz = f.nodes.map(|n| coords[n as usize]);
                (f, xyz, bounds(&xyz, 0.0))
            })
            .collect();
        let grid = Grid::new(
            &masters.iter().map(|m| m.2).collect::<Vec<_>>(),
            masters.len().saturating_mul(8).max(1),
        );
        let e = problem.bodies[interface.a]
            .material
            .youngs_modulus
            .min(problem.bodies[interface.b].material.youngs_modulus);
        let penalty = PENALTY_FACTOR * e / h;
        let mut candidates = Vec::new();
        for (index, &s) in interface.slave.iter().enumerate() {
            if index % 64 == 0 {
                fieldcraft_model::progress::check().map_err(solver_error)?;
            }
            let sf = &model.facets[s];
            let side = model
                .mesh
                .facet_face_number(sf)
                .ok_or_else(|| solver_error("unknown tet face in contact"))?;
            let sx = sf.nodes.map(|n| coords[n as usize]);
            let box_s = bounds(&sx, 2. * d);
            grid.candidates_in(&box_s, &mut candidates);
            for &candidate in &candidates {
                let (mf, mx, box_m) = &masters[candidate as usize];
                if dot(mf.normal, sf.normal) > -OPPOSED_COS
                    || (0..3).any(|k| box_s[0][k] > box_m[1][k] || box_m[0][k] > box_s[1][k])
                {
                    continue;
                }
                let nodes: Arc<[usize]> = sf
                    .nodes
                    .into_iter()
                    .chain(mf.nodes)
                    .map(|n| n as usize)
                    .collect();
                let mut sample = |sw: [f64; 6], mw: [f64; 6], normal: Vec3, gap: f64, area: f64| {
                    if gap.abs() > 2. * d || area <= 1e-14 * sf.area {
                        return;
                    }
                    points.push(ContactPoint {
                        map: Map {
                            nodes: nodes.clone(),
                            weights: sw.into_iter().chain(mw.map(|w| -w)).collect(),
                            columns: Arc::default(),
                        },
                        normal,
                        initial_gap: gap,
                        penalty,
                        friction,
                        area,
                        face: (sf.element + 1, side),
                    });
                };
                if straight(&sx) && straight(mx) {
                    // For affine triangles the corner overlap is exact and there is no
                    // need to subdivide into the four patches of a curved Tri6.
                    mortar::integrate(&sx[..3], &mx[..3], |p| {
                        let sw = tri6_weights([p.secondary[0], p.secondary[1], p.secondary[2]]);
                        let mw = tri6_weights([p.main[0], p.main[1], p.main[2]]);
                        sample(sw, mw, scale(p.normal, -1.), p.gap(), p.weight);
                    })
                    .ok_or_else(|| solver_error("degenerate triangle in contact integration"))?;
                } else {
                    mortar::integrate_faces(&sx, mx, |p| {
                        let sw = std::array::from_fn(|i| p.secondary[i]);
                        let mw = std::array::from_fn(|i| p.main[i]);
                        sample(sw, mw, scale(p.normal, -1.), p.gap(), p.weight);
                    })
                    .ok_or_else(|| solver_error("degenerate curved face in contact integration"))?;
                }
            }
        }
    }
    Ok(points)
}

fn straight(x: &[Vec3; 6]) -> bool {
    (0..3).all(|i| norm(sub(x[i + 3], scale(add(x[i], x[(i + 1) % 3]), 0.5))) <= 1e-10)
}

pub(super) struct Bolt {
    pub map: Map,
    pub axis_vector: Vec3,
    pub preload: f64,
    pub stiffness: f64,
    pub fastener: usize,
    pub linear: bool,
}

impl Bolt {
    pub fn rest_after_tightening(&self, u: &[f64], rest: f64) -> f64 {
        if self.preload > 0.0 {
            norm(add(self.axis_vector, self.map.displacement(u))) - self.preload / self.stiffness
        } else {
            rest
        }
    }

    pub fn force(&self, u: &[f64], preloading: bool, fraction: f64, rest: f64) -> (f64, Vec3, f64) {
        if self.linear {
            let len = norm(self.axis_vector);
            let axis = scale(self.axis_vector, 1.0 / len);
            let extension = dot(axis, self.map.displacement(u));
            return (self.stiffness * extension, axis, len);
        }
        let delta = add(self.axis_vector, self.map.displacement(u));
        let l = norm(delta);
        let f = if preloading && self.preload > 0. {
            fraction * self.preload
        } else {
            self.stiffness * (l - rest)
        };
        (f, scale(delta, 1. / l), l)
    }
}

fn bearing(model: &Model, facets: &[usize], sign: f64) -> Vec<(u32, f64)> {
    let area: f64 = facets.iter().map(|&k| model.facets[k].area).sum();
    facets
        .iter()
        .flat_map(|&k| {
            let f = &model.facets[k];
            let w = sign * f.area / (3.0 * area);
            f.nodes[3..].iter().map(move |&n| (n, w))
        })
        .collect()
}

pub(super) fn bolts(model: &Model, problem: &AssemblyProblem<'_>) -> Result<Vec<Bolt>, FemError> {
    let mut bolts = Vec::new();
    for (j, (f, p)) in problem.fasteners.iter().zip(&model.fasteners).enumerate() {
        let FastenerKind::Bolt { stiffness, .. } = f.kind else {
            continue;
        };
        let (a, b) = bolt_points(f).ok_or_else(|| solver_error("bolt endpoints missing"))?;
        let map = Map::new(
            bearing(model, &p.zone_a, -1.)
                .into_iter()
                .chain(bearing(model, &p.zone_b, 1.)),
        );
        bolts.push(Bolt {
            map,
            axis_vector: sub(b, a),
            preload: bolt_preload(problem, f),
            stiffness,
            fastener: j,
            linear: matches!(problem.interface, InterfaceModel::Tied),
        });
    }
    Ok(bolts)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tied_bolt_transverse_motion_does_not_report_axial_force() {
        let model = Model {
            bodies: vec![],
            mesh: TetMesh {
                nodes: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
                elements: vec![],
            },
            facets: vec![],
            facet_body: vec![],
            interfaces: vec![],
            fasteners: vec![],
        };
        let problem = AssemblyProblem {
            bodies: vec![],
            case: &crate::case::LoadCase::new("transverse"),
            interface: InterfaceModel::Tied,
            bonded: vec![],
            fasteners: vec![],
            contact_distance: 0.3,
        };
        let resolved = ResolvedCase {
            fixed: vec![true, false],
            fixture_facets: vec![],
            nodal_forces: vec![],
            fixtures: vec![],
            forces: vec![],
            selections: vec![],
        };
        let mut system = System::new(&model, &problem, &resolved, 1.0).unwrap();
        system.bolts.push(Bolt {
            map: Map::new([(0, -1.0), (1, 1.0)]),
            axis_vector: [10.0, 0.0, 0.0],
            preload: 0.0,
            stiffness: 100.0,
            fastener: 0,
            linear: true,
        });
        let state = State {
            q: system.reduce.restrict(&[0.0, 0.0, 0.0, 0.0, 1.0, 0.0]),
            slip: vec![],
        };
        let stage = StageLoad {
            thermal: 1.0,
            external: 1.0,
            preloading: false,
        };
        let result = system.result(&state, stage, &[10.0], 1).unwrap();
        assert_eq!(result.bolt_force, [Some(0.0)]);
    }

    #[test]
    fn tightening_only_changes_the_rest_length_of_preloaded_bolts() {
        let passive = Bolt {
            map: Map::new([(0, -1.0), (1, 1.0)]),
            axis_vector: [10.0, 0.0, 0.0],
            preload: 0.0,
            stiffness: 100.0,
            fastener: 0,
            linear: false,
        };
        let active = Bolt {
            preload: 30.0,
            fastener: 1,
            map: Map::new([(0, -1.0), (1, 1.0)]),
            ..passive
        };
        let u = [0.0, 0.0, 0.0, 0.125, 0.0, 0.0];
        let rest = norm(passive.axis_vector);
        for (bolt, expected_force) in [(&passive, 12.5), (&active, 30.0)] {
            let tightening_force = bolt.force(&u, true, 1.0, rest).0;
            let rest_after_tightening = bolt.rest_after_tightening(&u, rest);
            let service_force = bolt.force(&u, false, 1.0, rest_after_tightening).0;
            assert_eq!(tightening_force, expected_force);
            assert!(
                (service_force - expected_force).abs() < 1e-10,
                "{service_force} != {expected_force}"
            );
        }
    }

    #[test]
    fn opening_releases_sliding_and_closing_restarts_stick() {
        let p = ContactPoint {
            map: Map::new([(0, 1.0), (1, -1.0)]),
            normal: [0., 0., 1.],
            initial_gap: 0.,
            penalty: 1000.,
            area: 2.,
            friction: 0.3,
            face: (1, 1),
        };
        let (stick, history) = p.response([0.01, 0., -0.01], [0.; 3]);
        assert_eq!(stick.internal, [2., 0., -20.]);
        assert_eq!(history, [0.; 3]);
        let (slid, history) = p.response([0.05, 0., -0.01], history);
        assert_eq!(slid.internal, [6., 0., -20.]);
        assert!((history[0] - 0.02).abs() < 1e-12);
        let (open, history) = p.response([0.08, 0., 0.01], history);
        assert_eq!(open.internal, [0.; 3]);
        let (closed, _) = p.response([0.08, 0., -0.01], history);
        assert_eq!(closed.internal, [0., 0., -20.]);
    }

    #[test]
    fn virtual_work_matches_the_nodal_forces_on_both_faces() {
        let map = Map::new([(1, 0.3), (2, 0.7), (3, -1.0)]);
        let law = Interaction::axial([0., 0., 1.], 7.0, 12.0, 0.0);
        let u = [0., 0., 0., 0., 0., 5., 0., 0., 2., 0., 0., -1.];
        let mut f = [0.; 12];
        map.scatter(&law, &mut f, None);
        let work: f64 = f.iter().zip(u).map(|(f, u)| f * u).sum();
        assert!((work - dot(law.internal, map.displacement(&u))).abs() < 1e-12);
        assert!(f.iter().sum::<f64>().abs() < 1e-12);
    }
}
