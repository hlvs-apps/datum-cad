// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! math_PSO (particle swarm optimisation), math_PSOParticlesPool and math_BullardGenerator (TKMath/math).

use crate::{MultipleVarFunction, Vector};

const BORDER_DIVISOR: f64 = 1.0e+4;

/// math_BullardGenerator: 32-bit unsigned state, wrapping as in C++.
pub struct BullardGenerator {
    hi: u32,
    lo: u32,
}

impl BullardGenerator {
    pub fn new(seed: u32) -> Self {
        BullardGenerator { hi: seed, lo: seed ^ 0x4961_6E42 }
    }
    pub fn next_int(&mut self) -> u32 {
        self.hi = (self.hi >> 2).wrapping_add(self.hi << 2);
        self.hi = self.hi.wrapping_add(self.lo);
        self.lo = self.lo.wrapping_add(self.hi);
        self.hi
    }
    pub fn next_real(&mut self) -> f64 {
        self.next_int() as f64 / (0xFFFF_FFFFu32 as f64)
    }
}

/// PSO_Particle
#[derive(Clone)]
pub struct Particle {
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
    pub best_position: Vec<f64>,
    pub distance: f64,
    pub best_distance: f64,
}

/// math_PSOParticlesPool(NbParticles, Dim): every coordinate 0, every distance RealLast.
pub struct Pool {
    pub p: Vec<Particle>,
}

impl Pool {
    pub fn new(nb: usize, dim: usize) -> Pool {
        Pool {
            p: vec![
                Particle {
                    position: vec![0.0; dim],
                    velocity: vec![0.0; dim],
                    best_position: vec![0.0; dim],
                    distance: f64::MAX,
                    best_distance: f64::MAX,
                };
                nb
            ],
        }
    }
    /// GetBestParticle (std::min_element: the first of the smallest distances).
    pub fn best(&self) -> usize {
        let mut b = 0;
        for i in 1..self.p.len() {
            if self.p[i].distance < self.p[b].distance {
                b = i;
            }
        }
        b
    }
    /// GetWorstParticle (std::max_element: the first of the largest distances).
    pub fn worst(&self) -> usize {
        let mut w = 0;
        for i in 1..self.p.len() {
            if self.p[w].distance < self.p[i].distance {
                w = i;
            }
        }
        w
    }
    /// Puts a sample in the place of the worst particle `w` if it is better, and finds the next worst one, as
    /// the samplers of math_PSO, Extrema_GenExtCS and Extrema_GenExtSS do.
    pub fn offer(&mut self, w: &mut usize, x: &[f64], d: f64) {
        if d < self.p[*w].distance {
            let q = &mut self.p[*w];
            q.position.copy_from_slice(x);
            q.best_position.copy_from_slice(x);
            q.distance = d;
            q.best_distance = d;
            *w = self.worst();
        }
    }
}

/// The two borders drawn in by a 1/10000 of the range. (math_Vector / x is a product with 1. / x.)
fn borders(low: &[f64], upp: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let inv = 1.0 / BORDER_DIVISOR;
    low.iter().zip(upp).map(|(l, u)| (l + (u - l) * inv, u - (u - l) * inv)).unzip()
}

/// math_PSO(theFunc, Low, Upp, Steps, NbParticles).Perform(Steps, Value, OutPnt, NbIter): starts from the best
/// points of a regular grid. Returns (value, point).
pub fn pso_grid<F: MultipleVarFunction + ?Sized>(
    func: &mut F,
    low: &[f64],
    upp: &[f64],
    steps: &[f64],
    nb_particles: usize,
    nb_iter: i32,
) -> (f64, Vec<f64>) {
    let n = low.len();
    let (min_uv, max_uv) = borders(low, upp);
    let mut pool = Pool::new(nb_particles, n);
    // OCCT never leaves the grid when a border is not finite or a step of a later variable is none.
    let ends = min_uv.iter().chain(&max_uv).all(|x| x.is_finite()) && steps.iter().skip(1).all(|s| *s > 0.0);
    let mut cur = Vector::new(1, n as i32);
    let mut at = min_uv.clone();
    let mut value = 0.0;
    let mut w = pool.worst();
    loop {
        if !ends {
            break;
        }
        for d in 0..n {
            cur[d as i32 + 1] = at[d];
        }
        func.value(&cur, &mut value);
        pool.offer(&mut w, &at, value);
        at[0] += max_std(steps[0], 1.0e-15);
        for d in 1..n {
            if at[d - 1] > max_uv[d - 1] {
                at[d - 1] = min_uv[d - 1];
                at[d] += steps[d];
            } else {
                break;
            }
        }
        if at[n - 1] > max_uv[n - 1] {
            break;
        }
    }
    pso_given(func, low, upp, steps, &mut pool, nb_particles, nb_iter)
}

/// math_PSO(theFunc, Low, Upp, Steps).Perform(Particles, NbParticles, Value, OutPnt, NbIter)
/// (performPSOWithGivenParticles): starts from the particles given. Returns (value, point).
pub fn pso_given<F: MultipleVarFunction + ?Sized>(
    func: &mut F,
    low: &[f64],
    upp: &[f64],
    steps: &[f64],
    pool: &mut Pool,
    nb_particles: usize,
    nb_iter: i32,
) -> (f64, Vec<f64>) {
    let n = low.len();
    let (min_uv, max_uv) = borders(low, upp);
    let mut cur = Vector::new(1, n as i32);
    let mut rnd = BullardGenerator::new(1);
    for p in &mut pool.p[..nb_particles] {
        for d in 0..n {
            let ksi = rnd.next_real();
            p.velocity[d] = steps[d] * (ksi - 0.5) * 2.0;
        }
    }
    let bi = pool.best();
    let mut best_pos: Vec<f64> = pool.p[bi].position.clone();
    let mut best_dist = pool.p[bi].distance;
    let term_vel: Vec<f64> = steps.iter().map(|s| s * (1.0 / 2048.0)).collect();
    let mut min_vel = vec![0.0; n];
    let pool = &mut pool.p[..nb_particles];
    for step in 1..nb_iter {
        min_vel.iter_mut().for_each(|v| *v = f64::MAX);
        for p in pool.iter_mut() {
            let ksi1 = rnd.next_real();
            let ksi2 = rnd.next_real();
            const RETENT: f64 = 0.72900;
            const PERSON: f64 = 1.49445;
            const SOCIAL: f64 = 1.49445;
            for d in 0..n {
                p.velocity[d] = p.velocity[d] * RETENT
                    + (p.best_position[d] - p.position[d]) * (PERSON * ksi1)
                    + (best_pos[d] - p.position[d]) * (SOCIAL * ksi2);
                p.position[d] += p.velocity[d];
                p.position[d] = min_std(max_std(p.position[d], min_uv[d]), max_uv[d]);
                cur[d as i32 + 1] = p.position[d];
                min_vel[d] = min_std(p.velocity[d].abs(), min_vel[d]);
            }
            func.value(&cur, &mut p.distance);
            if p.distance < p.best_distance {
                p.best_distance = p.distance;
                p.best_position.copy_from_slice(&p.position);
                if p.distance < best_dist {
                    best_dist = p.distance;
                    best_pos.copy_from_slice(&p.position);
                }
            }
        }
        let terminal = (0..n).all(|d| !(min_vel[d] > term_vel[d]));
        if terminal {
            if step > 16 {
                break;
            }
            for p in pool.iter_mut() {
                let ksi = rnd.next_real();
                for d in 0..n {
                    if p.position[d] == min_uv[d] || p.position[d] == max_uv[d] {
                        p.velocity[d] = if p.position[d] == min_uv[d] { steps[d] * ksi } else { -steps[d] * ksi };
                    } else {
                        p.velocity[d] = steps[d] * (ksi - 0.5) * 2.0;
                    }
                }
            }
        }
    }
    (best_dist, best_pos)
}

/// std::max(a, b) / std::min(a, b) (NaN behaviour of C++).
#[inline]
fn max_std(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}
#[inline]
fn min_std(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
