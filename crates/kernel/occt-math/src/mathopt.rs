// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! MathOpt (FoundationClasses/TKMath/MathOpt) with what it takes from MathUtils: minima of functions without
//! derivatives. [`brent`] on a line, [`pso`] with a swarm of particles inside bounds, [`powell_with_directions`] from
//! a starting point. MathUtils_LineSearch.hxx writes Brent's loop three times; here it is `brent_loop`.
//!
//! [`pso`] has what `PSOConfig` sets on its own: every particle placed at random, clamped at the bounds, the same
//! inertia throughout, no restarts. The other settings (seeds, reflection, wrapping, decay, restarts) have no caller.
//!
//! A function gives `Ok(None)` where OCCT's `Value` returns false, and `Err` where it throws.

/// MathUtils::Status, the values these methods give.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Ok,
    MaxIterations,
    NumericalError,
    InvalidInput,
}

impl Status {
    /// Whether the result holds a minimum.
    pub fn has_result(self) -> bool {
        matches!(self, Status::Ok | Status::MaxIterations)
    }
}

const ZERO_TOL: f64 = 1.0e-15;
const GOLDEN_SECTION: f64 = 0.381966011250105;

/// MathUtils::SignTransfer
fn sign_transfer(a: f64, b: f64) -> f64 {
    if b >= 0.0 {
        a.abs()
    } else {
        -a.abs()
    }
}

/// MathUtils::Clamp
fn clamp(v: f64, lower: f64, upper: f64) -> f64 {
    if v < lower {
        lower
    } else if v > upper {
        upper
    } else {
        v
    }
}

/// std::max
fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// Where Brent's method came to an end.
enum End {
    Converged,
    MaxIterations,
    /// The function has no value there.
    Failed,
}

/// Brent's method on `[a, b]` from the point `x` with the value `fx`: the best point, its value and the end.
fn brent_loop<E>(
    mut f: impl FnMut(f64) -> Result<Option<f64>, E>,
    (mut a, mut b): (f64, f64),
    (mut x, mut fx): (f64, f64),
    tolerance: f64,
    max_iterations: i32,
) -> Result<(f64, f64, End), E> {
    let (mut w, mut v) = (x, x);
    let (mut fw, mut fv) = (fx, fx);
    let (mut d, mut e) = (0.0f64, 0.0f64);
    for _ in 0..max_iterations {
        let xm = 0.5 * (a + b);
        let tol1 = tolerance * x.abs() + ZERO_TOL / 10.0;
        let tol2 = 2.0 * tol1;
        if (x - xm).abs() <= (tol2 - 0.5 * (b - a)) {
            return Ok((x, fx, End::Converged));
        }
        let mut parabolic = false;
        if e.abs() > tol1 {
            let r = (x - w) * (fx - fv);
            let mut q = (x - v) * (fx - fw);
            let mut p = (x - v) * q - (x - w) * r;
            q = 2.0 * (q - r);
            if q > 0.0 {
                p = -p;
            } else {
                q = -q;
            }
            let before = e;
            e = d;
            if p.abs() < (0.5 * q * before).abs() && p > q * (a - x) && p < q * (b - x) {
                d = p / q;
                let u = x + d;
                if (u - a) < tol2 || (b - u) < tol2 {
                    d = sign_transfer(tol1, xm - x);
                }
                parabolic = true;
            }
        }
        if !parabolic {
            e = if x < xm { b - x } else { a - x };
            d = GOLDEN_SECTION * e;
        }
        let u = if d.abs() >= tol1 { x + d } else { x + sign_transfer(tol1, d) };
        let Some(fu) = f(u)? else { return Ok((x, fx, End::Failed)) };
        if fu <= fx {
            if u < x {
                b = x;
            } else {
                a = x;
            }
            (v, w, x) = (w, x, u);
            (fv, fw, fx) = (fw, fx, fu);
        } else {
            if u < x {
                a = u;
            } else {
                b = u;
            }
            if fu <= fw || w == x {
                (v, w) = (w, u);
                (fv, fw) = (fw, fu);
            } else if fu <= fv || v == x || v == w {
                v = u;
                fv = fu;
            }
        }
    }
    Ok((x, fx, End::MaxIterations))
}

/// MathOpt::Brent(Func, Lower, Upper, Config): the smallest value and where it is. There is none when the first
/// point has no value.
pub fn brent<E>(
    mut f: impl FnMut(f64) -> Result<Option<f64>, E>,
    lower: f64,
    upper: f64,
    x_tolerance: f64,
    max_iterations: i32,
) -> Result<(Status, Option<(f64, f64)>), E> {
    let x = lower + GOLDEN_SECTION * (upper - lower);
    let Some(fx) = f(x)? else { return Ok((Status::NumericalError, None)) };
    let (x, fx, end) = brent_loop(f, (lower, upper), (x, fx), x_tolerance, max_iterations)?;
    let status = match end {
        End::Converged => Status::Ok,
        End::MaxIterations => Status::MaxIterations,
        End::Failed => Status::NumericalError,
    };
    Ok((status, Some((x, fx))))
}

/// MathUtils::ExactLineSearch: how far to go from `x` along `dir`, within `alpha_max` both ways, and the value there.
fn exact_line_search<const N: usize, E>(
    f: &mut impl FnMut(&[f64; N]) -> Result<Option<f64>, E>,
    x: &[f64; N],
    dir: &[f64; N],
    alpha_max: f64,
    tolerance: f64,
) -> Result<Option<(f64, f64)>, E> {
    let mut phi = |alpha: f64| f(&std::array::from_fn(|i| x[i] + alpha * dir[i]));
    let Some(f0) = phi(0.0)? else { return Ok(None) };
    let (alpha, value, end) = brent_loop(phi, (-alpha_max, alpha_max), (0.0, f0), tolerance, 100)?;
    Ok(if matches!(end, End::Failed) { None } else { Some((alpha, value)) })
}

/// MathUtils::RandomGenerator: xoshiro256**, seeded with SplitMix64.
struct RandomGenerator {
    state: [u64; 4],
}

impl RandomGenerator {
    fn new(seed: u64) -> Self {
        let mut s = seed;
        let mut split_mix = || {
            s = s.wrapping_add(0x9e37_79b9_7f4a_7c15);
            let mut z = s;
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            z ^ (z >> 31)
        };
        RandomGenerator { state: std::array::from_fn(|_| split_mix()) }
    }
    fn next_int(&mut self) -> u64 {
        let s = &mut self.state;
        let result = s[1].wrapping_mul(5).rotate_left(7).wrapping_mul(9);
        let t = s[1] << 17;
        s[2] ^= s[0];
        s[3] ^= s[1];
        s[1] ^= s[2];
        s[0] ^= s[3];
        s[2] ^= t;
        s[3] = s[3].rotate_left(45);
        result
    }
    fn next_real(&mut self) -> f64 {
        (self.next_int() >> 11) as f64 * (1.0 / 9007199254740992.0)
    }
}

const PSO_TOLERANCE: f64 = 1.0e-8;
const PSO_MAX_ITERATIONS: i32 = 100;
const PSO_OMEGA: f64 = 0.7;
const PSO_PHI_PERSONAL: f64 = 1.5;
const PSO_PHI_GLOBAL: f64 = 1.5;
const PSO_VELOCITY_CLAMP: f64 = 0.5;
const PSO_SEED: u64 = 6;
const PSO_NO_IMPROVE_ITERATIONS: i32 = 10;
const PSO_POLISH_PER_DIMENSION: i32 = 50;

/// Particle of MathOpt::PSO
struct Particle<const N: usize> {
    position: [f64; N],
    velocity: [f64; N],
    best_position: [f64; N],
    best_value: f64,
}

/// MathOpt::PSO(Func, LowerBounds, UpperBounds, PSOConfig(NbParticles)): the smallest value and where it is.
pub fn pso<const N: usize, E>(
    mut f: impl FnMut(&[f64; N]) -> Result<Option<f64>, E>,
    lower: &[f64; N],
    upper: &[f64; N],
    nb_particles: i32,
) -> Result<(Status, Option<([f64; N], f64)>), E> {
    if (0..N).any(|i| lower[i] >= upper[i]) || nb_particles <= 0 {
        return Ok((Status::InvalidInput, None));
    }
    let mut rng = RandomGenerator::new(PSO_SEED);
    let range: [f64; N] = std::array::from_fn(|i| upper[i] - lower[i]);
    let velocity_max: [f64; N] = std::array::from_fn(|i| PSO_VELOCITY_CLAMP * range[i]);
    let (mut global_best, mut global_value) = ([0.0; N], f64::MAX);

    let mut swarm: Vec<Particle<N>> = Vec::with_capacity(nb_particles as usize);
    for _ in 0..nb_particles {
        let (mut position, mut velocity) = ([0.0; N], [0.0; N]);
        for i in 0..N {
            position[i] = lower[i] + rng.next_real() * range[i];
            velocity[i] = (2.0 * rng.next_real() - 1.0) * velocity_max[i];
        }
        let value = f(&position)?.unwrap_or(f64::MAX);
        if value < global_value {
            (global_best, global_value) = (position, value);
        }
        swarm.push(Particle { position, velocity, best_position: position, best_value: value });
    }

    let mut previous = global_value;
    let mut stagnation = 0;
    for _ in 0..PSO_MAX_ITERATIONS {
        for p in &mut swarm {
            for i in 0..N {
                let (r1, r2) = (rng.next_real(), rng.next_real());
                let v = PSO_OMEGA * p.velocity[i]
                    + PSO_PHI_PERSONAL * r1 * (p.best_position[i] - p.position[i])
                    + PSO_PHI_GLOBAL * r2 * (global_best[i] - p.position[i]);
                p.velocity[i] = clamp(v, -velocity_max[i], velocity_max[i]);
            }
            for i in 0..N {
                let mut x = p.position[i] + p.velocity[i];
                if x < lower[i] || x > upper[i] {
                    x = clamp(x, lower[i], upper[i]);
                    p.velocity[i] *= -0.5;
                }
                p.position[i] = x;
            }
            let value = f(&p.position)?.unwrap_or(f64::MAX);
            if value < p.best_value {
                p.best_value = value;
                p.best_position = p.position;
            }
            if p.best_value < global_value {
                global_value = p.best_value;
                global_best = p.best_position;
            }
        }
        if (global_value - previous).abs() < PSO_TOLERANCE * (1.0 + global_value.abs()) {
            stagnation += 1;
            if stagnation >= PSO_NO_IMPROVE_ITERATIONS {
                break;
            }
        } else {
            stagnation = 0;
        }
        previous = global_value;
    }
    polish(&mut f, &mut global_best, &mut global_value, lower, upper)?;
    Ok((Status::Ok, Some((global_best, global_value))))
}

/// MathOpt::PolishCoordinateWise with MathUtils::BrentAlongCoordinate: Brent's method along each coordinate in turn,
/// twice where there are several.
fn polish<const N: usize, E>(
    f: &mut impl FnMut(&[f64; N]) -> Result<Option<f64>, E>,
    x: &mut [f64; N],
    value: &mut f64,
    lower: &[f64; N],
    upper: &[f64; N],
) -> Result<(), E> {
    let passes = if N > 1 { 2 } else { 1 };
    let budget = PSO_POLISH_PER_DIMENSION * N as i32;
    let per_coordinate = 1.max(budget / (N as i32 * passes));
    let mut evaluations = 0;
    for _ in 0..passes {
        for i in 0..N {
            if evaluations >= budget {
                return Ok(());
            }
            let mut at = *x;
            let limit = per_coordinate.min(budget - evaluations);
            let along = |u: f64| {
                at[i] = u;
                let v = f(&at)?;
                evaluations += i32::from(v.is_some());
                Ok(v)
            };
            let (u, fu, end) = brent_loop(along, (lower[i], upper[i]), (x[i], *value), PSO_TOLERANCE, limit)?;
            if !matches!(end, End::Failed) && fu < *value {
                x[i] = u;
                *value = fu;
            }
        }
    }
    Ok(())
}

/// MathOpt::PowellWithDirections: the smallest value from `start` along directions that become conjugate.
pub fn powell_with_directions<const N: usize, E>(
    mut f: impl FnMut(&[f64; N]) -> Result<Option<f64>, E>,
    start: &[f64; N],
    directions: &[[f64; N]; N],
    x_tolerance: f64,
    f_tolerance: f64,
    max_iterations: i32,
) -> Result<(Status, Option<([f64; N], f64)>), E> {
    const ALPHA_MAX: f64 = 10.0;
    let sqr = |v: f64| v * v;
    let mut x = *start;
    let Some(mut fx) = f(&x)? else { return Ok((Status::NumericalError, None)) };
    let mut directions = *directions;
    for _ in 0..max_iterations {
        let fp = fx;
        let old = x;
        // The largest gain along one direction, and which one.
        let (mut del, mut big) = (0.0, None);
        for (i, dir) in directions.iter().enumerate() {
            let before = fx;
            if let Some((alpha, value)) = exact_line_search(&mut f, &x, dir, ALPHA_MAX, x_tolerance)? {
                (0..N).for_each(|j| x[j] += alpha * dir[j]);
                fx = value;
                let gain = before - fx;
                if gain > del {
                    del = gain;
                    big = Some(i);
                }
            }
        }
        if 2.0 * (fp - fx).abs() <= f_tolerance * (fp.abs() + fx.abs() + ZERO_TOL) {
            return Ok((Status::Ok, Some((x, fx))));
        }
        let beyond: [f64; N] = std::array::from_fn(|j| 2.0 * x[j] - old[j]);
        let along: [f64; N] = std::array::from_fn(|j| x[j] - old[j]);
        let Some(fptt) = f(&beyond)? else { continue };
        if fptt < fp {
            let t = 2.0 * (fp - 2.0 * fx + fptt) * sqr(fp - fx - del) - del * sqr(fp - fptt);
            if t < 0.0 {
                if let Some((alpha, value)) = exact_line_search(&mut f, &x, &along, ALPHA_MAX, x_tolerance)? {
                    (0..N).for_each(|j| x[j] += alpha * along[j]);
                    fx = value;
                    if let Some(big) = big {
                        directions[big] = directions[N - 1];
                        directions[N - 1] = along;
                    }
                }
            }
        }
        let moved = (0..N).fold(0.0, |m, j| max(m, (x[j] - old[j]).abs()));
        if moved < x_tolerance {
            return Ok((Status::Ok, Some((x, fx))));
        }
    }
    Ok((Status::MaxIterations, Some((x, fx))))
}
