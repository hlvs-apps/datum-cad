//! Whether a sweep runs into itself, away from its bends.

use std::collections::BTreeMap;

use occt_bndbase::BndBox;
use occt_brepextrema::nearest::{within, Body};
use occt_gp::{Pnt, Trsf};
use occt_parallel::work;
use occt_topo::Shape;

use super::spine::{at, Station};
use super::TURN;
use crate::bounds::wide_box;
use crate::error::{fail, Answer};

/// Stretches that are not neighbours and come this close (mm) meet.
const TOUCH: f64 = 1e-6;

/// Where the surfaces of `a` and `b` touch or cross, if they do. (None is all inside the other: the same profile
/// drew both, and where a path ends inside of a stretch, the stretch before goes through its walls.)
fn meeting(a: &Shape, b: &Shape) -> Answer<Option<Pnt>> {
    let mut near = wide_box(a)?;
    near.enlarge(TOUCH);
    if near.is_out(&wide_box(b)?) {
        return Ok(None);
    }
    let place = within(&Body::new(a)?, &Body::new(b)?, &Trsf::default(), TOUCH)?;
    Ok(place.map(|place| place.points[0]))
}

/// The stretches of a sweep.
pub(super) struct Stretches<'a> {
    /// The stations of each stretch, both its ends among them.
    pub stations: Vec<&'a [Station]>,
    /// How far (rad) the path has turned up to the start of each stretch and at its end, every bend added up.
    /// Without it only neighbours are known to turn little enough together.
    pub turned: Option<&'a [f64]>,
    /// Whether the last stretch ends where the first one begins.
    pub closed: bool,
    /// How far (mm) the profile reaches from the spine.
    pub reach: f64,
}

impl Stretches<'_> {
    /// An error when two stretches meet that must not.
    ///
    /// Two neighbours turn less than half a turn together, as no stretch turns more than [`TURN`]. So they
    /// share only the section between them, as long as neither folds. The same holds for a longer run of
    /// stretches that turns no more than two may. All others have to be apart.
    ///
    /// Material lies within `reach` of a place of the spine, and that within one step of a station. So only
    /// what is near two stations closer than twice the reach and both steps can touch. Such stations are found
    /// on a grid, and the bodies between them are measured: `body(i, [a, b])` is that of stretch i from
    /// station a to station b.
    pub fn require_apart(
        &self,
        body: impl Fn(usize, [&Station; 2]) -> Answer<Shape>,
    ) -> Answer<()> {
        let n = self.stations.len();
        let step = |stretch: &&[Station]| {
            let steps = stretch.windows(2).map(|w| w[0].p.distance(&w[1].p));
            steps.fold(0.0, f64::max)
        };
        let steps: Vec<f64> = self.stations.iter().map(step).collect();
        let room = |(stretch, step): (&&[Station], &f64)| {
            let mut b = BndBox::default();
            stretch.iter().for_each(|s| b.add_pnt(&s.p));
            b.enlarge(self.reach + step + TOUCH);
            b
        };
        let boxes: Vec<BndBox> = self.stations.iter().zip(&steps).map(room).collect();
        for i in 0..n {
            work::tick();
            for j in i + 2..n {
                work::tick();
                let turned = self.turned.map(|turned| turned[j + 1] - turned[i]);
                let one_run = turned.is_some_and(|turned| turned <= 2.0 * TURN);
                let round_the_end = self.closed && i == 0 && j == n - 1;
                if one_run || round_the_end || boxes[i].is_out(&boxes[j]) {
                    continue;
                }
                let near = 2.0 * self.reach + steps[i] + steps[j] + TOUCH;
                let Some([a, b]) = close_stations([self.stations[i], self.stations[j]], near)
                else {
                    continue;
                };
                // One station more at both ends, within the stretch.
                let part = |i: usize, [from, to]: [usize; 2]| {
                    let stations = self.stations[i];
                    let to = (to + 1).min(stations.len() - 1);
                    body(i, [&stations[from.saturating_sub(1)], &stations[to]])
                };
                if let Some(place) = meeting(&part(i, a)?, &part(j, b)?)? {
                    fail!(
                        "the swept solid intersects itself near {}: the path passes through its own profile there",
                        at(&place)
                    );
                }
            }
        }
        Ok(())
    }
}

/// The first and the last station of `a` that is within `near` of one of `b`, and the same of `b`.
fn close_stations([a, b]: [&[Station]; 2], near: f64) -> Option<[[usize; 2]; 2]> {
    let cell = |p: &Pnt| [p.x(), p.y(), p.z()].map(|v| (v / near).floor() as i64);
    let mut grid: BTreeMap<[i64; 3], Vec<usize>> = BTreeMap::new();
    for (k, s) in b.iter().enumerate() {
        work::tick();
        grid.entry(cell(&s.p)).or_default().push(k);
    }
    let mut found: Option<[[usize; 2]; 2]> = None;
    let wider = |[low, high]: [usize; 2], k: usize| [low.min(k), high.max(k)];
    for (k, s) in a.iter().enumerate() {
        work::tick();
        let [x, y, z] = cell(&s.p);
        for at in 0..27 {
            let next = [x + at / 9 - 1, y + at / 3 % 3 - 1, z + at % 3 - 1];
            for &m in grid.get(&next).into_iter().flatten() {
                work::tick();
                if s.p.distance(&b[m].p) <= near {
                    let [of_a, of_b] = found.unwrap_or([[k, k], [m, m]]);
                    found = Some([wider(of_a, k), wider(of_b, m)]);
                }
            }
        }
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;
    use occt_gp::{gp, Vec3};

    /// Stations at these points; the rest of them is not looked at.
    fn stations(points: impl Iterator<Item = [f64; 3]>) -> Vec<Station> {
        let at = |[x, y, z]: [f64; 3]| Station {
            u: 0.0,
            p: Pnt::new(x, y, z),
            d1: Vec3::default(),
            d2: Vec3::default(),
            along: gp::DX,
            up: gp::DZ,
            right: gp::DY,
        };
        points.map(at).collect()
    }

    #[test]
    fn the_grid_finds_the_same_stations_as_a_look_at_all_pairs() {
        let a = stations((0..200).map(|k| {
            let u = f64::from(k) * 0.05;
            [3.0 * u, 4.0 * (1.3 * u).sin(), u]
        }));
        let b = stations((0..150).map(|k| {
            let u = f64::from(k) * 0.07;
            [30.0 - 3.0 * u, 4.0 * (1.1 * u).cos() - 1.0, 9.0 - u]
        }));
        for near in [0.1, 0.5, 1.0, 2.5, 7.0, 50.0] {
            let mut close = Vec::new();
            for (k, s) in a.iter().enumerate() {
                work::tick();
                close.extend(
                    (0..b.len())
                        .filter(|&m| s.p.distance(&b[m].p) <= near)
                        .map(|m| (k, m)),
                );
            }
            let span = |of: fn(&(usize, usize)) -> usize| {
                Some([close.iter().map(of).min()?, close.iter().map(of).max()?])
            };
            let all = span(|p| p.0).zip(span(|p| p.1)).map(|(a, b)| [a, b]);
            assert_eq!(close_stations([&a, &b], near), all, "within {near}");
        }
    }
}
