//! Where parts bear on each other and guide each other, and what rays hit.

use std::f64::consts::PI;
use std::ops::Range;

use occt_bnd::brep_bnd_lib::{add_uv_bounds_edge, uv_bounds};
use occt_bndbase::BndBox2d;
use occt_bop::Operation;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_brepbuilder::make_face::MakeFace;
use occt_geom::{CylindricalSurface, HSurface, Surface, SurfaceType};
use occt_gp::{precision, Ax3, Dir, Lin, Pnt, Vec3, XYZ};
use occt_parallel::work;
use occt_topo::{Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum};

use crate::booleans::{boolean, compound_of};
use crate::bounds::wide_box;
use crate::context::OcctCtx;
use crate::error::{called, fail, Answer, Result};
use crate::history::FaceHist;
use crate::primitives::{finite, positive};
use crate::profiles::drawn;
use crate::transforms::{placed, placement};
use crate::volumes::{area_of, signed_area};

/// How far (mm) a face may be off a plane, a wall off its radius, an axis off another.
const NEAR: f64 = 1e-7;

/// The same for the ends of a coil, which are ground to the plane they stand on.
const GROUND: f64 = 1e-6;

/// A guide leans no more than a tenth of a degree against the Z axis.
const UPRIGHT: f64 = PI / 1800.0;

/// And its axis passes no farther (mm) from the origin than this.
const OFF_AXIS: f64 = 0.025;

/// More pieces of a wall than these are not looked at.
const MOST_TRIMS: usize = 256;

/// The faces of the solids of `s`, each once. `why`: what says that there are none.
fn faces_of_solids(s: &Shape, why: &str) -> Answer<Vec<Face>> {
    let mut faces = IndexedMapOfShape::new();
    for solid in Explorer::find(s, ShapeEnum::Solid) {
        work::tick();
        occt_topo::top_exp::map_shapes(&solid, ShapeEnum::Face, &mut faces);
    }
    if faces.extent() == 0 {
        fail!("{why} needs a solid with oriented faces");
    }
    let faces = (1..=faces.extent()).map(|k| faces.find_key(k).clone());
    Ok(faces.map(Face::from_shape_unchecked).collect())
}

fn reversed(face: &Face) -> bool {
    face.orientation() == Orientation::Reversed
}

/// A plane face with its place: a point of it, and the direction out of the solid.
struct Flat {
    face: Shape,
    at: Pnt,
    outward: Dir,
}

/// The plane faces of `s` whose outward direction is within `angle` (rad) of `way`.
fn flats_towards(s: &Shape, way: &Dir, angle: f64) -> Answer<Vec<Flat>> {
    let mut found = Vec::new();
    for face in faces_of_solids(s, "a spring bearing")? {
        work::tick();
        let surface = BRepAdaptorSurface::new(&face, true)?;
        if surface.get_type() != SurfaceType::Plane {
            continue;
        }
        let plane = surface.plane()?;
        let frame = plane.position();
        let mut outward = frame.x_direction().crossed(frame.y_direction())?;
        if reversed(&face) {
            outward.reverse();
        }
        if outward.dot(way) >= angle.cos() {
            found.push(Flat {
                face: face.into_shape(),
                at: *plane.location(),
                outward,
            });
        }
    }
    Ok(found)
}

/// How far (mm) `to` lies from `from` along `way`.
fn ahead(from: &Pnt, to: &Pnt, way: &Dir) -> f64 {
    Vec3::from_points(from, to).dot(&Vec3::from_dir(way))
}

fn moved_along(s: &Shape, way: &Dir, by: f64) -> Answer<Shape> {
    let by = [way.x() * by, way.y() * by, way.z() * by];
    Ok(placed(s, &placement([0.0; 3], 0.0, by)?))
}

/// The plate of thickness 2 `half` around `face`. It is made of a copy: other shapes, on other threads
/// too, share the face.
fn plate(face: &Shape, way: &Dir, half: f64) -> Answer<Shape> {
    let thick = [
        way.x() * 2.0 * half,
        way.y() * 2.0 * half,
        way.z() * 2.0 * half,
    ];
    drawn(&moved_along(face, way, -half)?, thick)
}

/// Where the flat ends of a coil lie on its seat.
struct Bearing {
    /// One plate for each patch.
    plates: Vec<Shape>,
    area: f64,
    /// How far the seat is from the plane, along the direction out of the coil.
    offset: f64,
}

/// `plane`: a point, the direction out of the coil, and that into the seat.
fn bearing(coil: &Shape, seat: &Shape, plane: &[f64], tolerance: f64) -> Answer<Bearing> {
    let &[x, y, z, ox, oy, oz, ix, iy, iz] = plane else {
        fail!("invalid spring bearing plane");
    };
    if !positive(&[tolerance]) {
        fail!("invalid spring bearing plane");
    }
    let origin = Pnt::new(x, y, z);
    let (out, inward) = (Dir::new(ox, oy, oz)?, Dir::new(ix, iy, iz)?);
    // (The cosine of the first angle is 1 - 1e-10.)
    let ends = flats_towards(coil, &out, 2e-10f64.sqrt())?;
    let seats = flats_towards(seat, &inward.reversed(), UPRIGHT)?;
    let mut found = Bearing {
        plates: Vec::new(),
        area: 0.0,
        offset: 0.0,
    };
    for end in &ends {
        work::tick();
        let off = ahead(&end.at, &origin, &out);
        if off.abs() > GROUND {
            continue;
        }
        let probe = plate(&moved_along(&end.face, &out, off)?, &out, tolerance)?;
        let around = wide_box(&probe)?;
        for seat in &seats {
            work::tick();
            if around.is_out(&wide_box(&seat.face)?) {
                continue;
            }
            let offset = ahead(&origin, &seat.at, &seat.outward) / seat.outward.dot(&out);
            let tilt = Vec3::from_dir(&seat.outward).crossed(&Vec3::from_dir(&out));
            let level = tilt.magnitude() <= 1e-10;
            if level && offset.abs() > tolerance {
                continue;
            }
            let shared = boolean(Operation::Common, &[seat.face.clone(), probe.clone()])?;
            for patch in Explorer::find(shared.shape(), ShapeEnum::Face) {
                work::tick();
                let area = signed_area(&patch)?;
                if !area.is_finite() {
                    fail!("the spring bearing area could not be measured closely");
                }
                if area <= GROUND * GROUND {
                    continue;
                }
                if !level || !offset.is_finite() {
                    fail!("finished spring bearing is tilted relative to the coil plane");
                }
                if found.area > 0.0 && (offset - found.offset).abs() > GROUND {
                    fail!("finished spring bearing has more than one height");
                }
                found.offset = offset;
                found.plates.push(plate(&patch, &out, tolerance)?);
                found.area += area;
            }
        }
    }
    Ok(found)
}

/// A turned wall about an axis near Z.
struct Wall {
    face: Face,
    surface: BRepAdaptorSurface,
    /// Where its surface starts, and the direction of its axis.
    start: Pnt,
    way: Dir,
    /// The axis upwards, and where it crosses z = 0.
    axis: Dir,
    origin: Pnt,
    /// The part of the surface that the face lies in.
    round: Range<f64>,
    along: Range<f64>,
}

impl Wall {
    fn is_whole_turn(&self) -> bool {
        (self.round.end - self.round.start - 2.0 * PI).abs() <= NEAR
    }

    /// Whether its area is `area`, that of a wall without a cut in it.
    fn covers(&self, area: f64) -> Answer<bool> {
        let own = signed_area(self.face.as_shape())?;
        Ok(area > 0.0 && (own - area).abs() <= NEAR * area.max(1.0))
    }
}

/// The walls of `s` of this kind, inner ones when `bore`, that stand upright on the axis.
fn walls(s: &Shape, kind: SurfaceType, bore: bool) -> Answer<Vec<Wall>> {
    let mut found = Vec::new();
    for face in faces_of_solids(s, "a spring guide")? {
        work::tick();
        let surface = BRepAdaptorSurface::new(&face, true)?;
        if surface.get_type() != kind {
            continue;
        }
        let (direct, start, way) = match kind {
            SurfaceType::Cylinder => {
                let c = surface.cylinder()?;
                (c.direct(), *c.location(), *c.axis().direction())
            }
            _ => {
                let c = surface.cone()?;
                (c.direct(), *c.location(), *c.axis().direction())
            }
        };
        if (direct == reversed(&face)) != bore || way.z().abs() < UPRIGHT.cos() {
            continue;
        }
        let down = -start.z() / way.z();
        let origin = Pnt::new(
            start.x() + down * way.x(),
            start.y() + down * way.y(),
            start.z() + down * way.z(),
        );
        if origin.x().hypot(origin.y()) > OFF_AXIS + NEAR {
            continue;
        }
        let (u0, u1, v0, v1) = uv_bounds(&face)?;
        found.push(Wall {
            axis: if way.z() > 0.0 { way } else { way.reversed() },
            face,
            surface,
            start,
            way,
            origin,
            round: u0..u1,
            along: v0..v1,
        });
    }
    Ok(found)
}

/// Two numbers in order.
fn sorted(a: f64, b: f64) -> (f64, f64) {
    (a.min(b), a.max(b))
}

/// The walls of one cylinder.
struct Cylinder {
    radius: f64,
    origin: Pnt,
    axis: Dir,
    /// From where to where along Z it goes all round.
    covered: Vec<(f64, f64)>,
    /// Where along Z something else begins, if a wall of it does not go all round everywhere.
    trims: Vec<f64>,
    walls: Vec<Wall>,
}

impl Cylinder {
    fn new(radius: f64, wall: &Wall) -> Cylinder {
        Cylinder {
            radius,
            origin: wall.origin,
            axis: wall.axis,
            covered: Vec::new(),
            trims: Vec::new(),
            walls: Vec::new(),
        }
    }

    fn is_that_of(&self, radius: f64, wall: &Wall) -> bool {
        (radius - self.radius).abs() < NEAR
            && wall.origin.distance(&self.origin) < NEAR
            && wall.axis.angle(&self.axis) < NEAR
    }

    fn add(&mut self, wall: Wall) -> Answer<()> {
        let z = |v: f64| wall.start.z() + wall.way.z() * v;
        let ends = [z(wall.along.start), z(wall.along.end)];
        let whole = 2.0 * PI * self.radius * (wall.along.end - wall.along.start);
        if wall.is_whole_turn() && wall.covers(whole)? {
            self.covered.push(sorted(ends[0], ends[1]));
        } else {
            // A wall with cuts may still go all round away from them.
            self.trims.extend(ends);
            for edge in Explorer::find(wall.face.as_shape(), ShapeEnum::Edge) {
                work::tick();
                let (low, high) = reach_along(&Edge::from_shape_unchecked(edge), &wall.face)?;
                self.trims.extend([z(low), z(high)]);
            }
        }
        self.walls.push(wall);
        Ok(())
    }

    /// Looks for whole turns between the trims.
    fn cover_between_trims(&mut self) -> Answer<()> {
        if self.trims.is_empty() {
            return Ok(());
        }
        let walls = compound_of(self.walls.iter().map(|w| w.face.as_shape().clone()))?;
        let known = self.covered.iter().flat_map(|&(low, high)| [low, high]);
        self.trims.extend(known.collect::<Vec<_>>());
        self.trims.sort_by(f64::total_cmp);
        self.trims.dedup();
        if self.trims.len() > MOST_TRIMS || self.walls.len() > MOST_TRIMS {
            fail!("trimmed spring guide exceeds the measurement budget");
        }
        let surface: HSurface = Surface::Cylinder(CylindricalSurface::new(
            Ax3::from_pnt_dir(self.origin, self.axis),
            self.radius,
        )?)
        .into();
        for k in 1..self.trims.len() {
            work::tick();
            let (low, high) = (self.trims[k - 1], self.trims[k]);
            let within = |&(from, to): &(f64, f64)| low >= from && high <= to;
            if high - low <= NEAR || self.covered.iter().any(within) {
                continue;
            }
            let up = self.axis.z();
            let band = MakeFace::surface_bounds(
                &surface,
                0.0,
                2.0 * PI,
                low / up,
                high / up,
                precision::confusion(),
            )?;
            let band = band.face_result()?.as_shape().clone();
            let shared = boolean(Operation::Common, &[band, walls.clone()])?;
            let area = area_of(shared.shape())?;
            let whole = 2.0 * PI * self.radius * (high - low) / up;
            let off = NEAR * whole.max(1.0);
            if area > whole + off {
                fail!("ambiguous surface coverage on the spring guide");
            }
            if area >= whole - off {
                self.covered.push((low, high));
            }
        }
        Ok(())
    }

    /// Where it goes all round, joined where one span ends as the next one begins.
    fn spans(&mut self) -> Vec<(f64, f64)> {
        self.covered
            .sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        let mut joined: Vec<(f64, f64)> = Vec::new();
        for &(low, high) in &self.covered {
            work::tick();
            match joined.last_mut() {
                Some(last) if low <= last.1 + NEAR => last.1 = last.1.max(high),
                _ => joined.push((low, high)),
            }
        }
        joined
    }
}

/// From where to where `edge` goes in the second parameter of `face`.
fn reach_along(edge: &Edge, face: &Face) -> Answer<(f64, f64)> {
    let mut around = BndBox2d::default();
    add_uv_bounds_edge(face, edge, &mut around)?;
    let (_, low, _, high) = around.get()?;
    Ok((low, high))
}

/// Compares by these numbers, the first ones first.
fn by_numbers(a: &[f64], b: &[f64]) -> std::cmp::Ordering {
    let differ = a.iter().zip(b).map(|(a, b)| a.total_cmp(b));
    differ.fold(std::cmp::Ordering::Equal, |so_far, next| so_far.then(next))
}

fn cylinders(member: &Shape, nominal: f64, bore: bool) -> Answer<Vec<f64>> {
    let mut found: Vec<Cylinder> = Vec::new();
    for wall in walls(member, SurfaceType::Cylinder, bore)? {
        work::tick();
        let radius = wall.surface.cylinder()?.radius();
        let known = found.iter().position(|c| c.is_that_of(radius, &wall));
        let at = known.unwrap_or_else(|| {
            found.push(Cylinder::new(radius, &wall));
            found.len() - 1
        });
        found[at].add(wall)?;
    }
    let key = |c: &Cylinder| {
        let off = (c.radius - nominal).abs();
        [
            off,
            c.radius,
            c.origin.x(),
            c.origin.y(),
            c.axis.x(),
            c.axis.y(),
        ]
    };
    found.sort_by(|a, b| by_numbers(&key(a), &key(b)));
    let mut told = Vec::new();
    for c in &mut found {
        work::tick();
        c.cover_between_trims()?;
        for (low, high) in c.spans() {
            work::tick();
            told.extend([c.radius, c.origin.x(), c.origin.y()]);
            told.extend([c.axis.x(), c.axis.y(), c.axis.z(), low, high]);
        }
    }
    Ok(told)
}

fn cones(member: &Shape, nominal: f64, bore: bool) -> Answer<Vec<f64>> {
    // The radius below and above, the origin, the axis, and where it begins and ends.
    let mut found: Vec<[f64; 9]> = Vec::new();
    for wall in walls(member, SurfaceType::Cone, bore)? {
        work::tick();
        // (One with a cut in it is not told at all, so that nobody counts on it.)
        if !wall.is_whole_turn() {
            continue;
        }
        let cone = wall.surface.cone()?;
        let (sin, cos) = cone.semi_angle().sin_cos();
        let end = |v: f64| {
            let z = wall.start.z() + v * cos * wall.way.z();
            (z, cone.ref_radius() + v * sin)
        };
        let (mut low, mut high) = (end(wall.along.start), end(wall.along.end));
        let numbers = [low.0, low.1, high.0, high.1];
        if !finite(&numbers)
            || low.1.min(high.1) < -NEAR
            || (high.0 - low.0).abs() <= NEAR
            || !wall.covers(PI * (low.1 + high.1) * (wall.along.end - wall.along.start))?
        {
            continue;
        }
        if low.0 > high.0 {
            (low, high) = (high, low);
        }
        let (origin, axis) = (&wall.origin, &wall.axis);
        let place = [origin.x(), origin.y(), axis.x(), axis.y(), axis.z()];
        found.push([
            low.1, high.1, place[0], place[1], place[2], place[3], place[4], low.0, high.0,
        ]);
    }
    let key = |s: &[f64; 9]| {
        let [r0, r1, x, y, _, _, _, z0, z1] = *s;
        let off = [(r0 - nominal).abs(), (r1 - nominal).abs()];
        [off[0], off[1], z0, z1, r0, r1, x, y]
    };
    found.sort_by(|a, b| by_numbers(&key(a), &key(b)));
    Ok(found.concat())
}

impl OcctCtx {
    /// Where the flat ends of `coil` lie on `seat` near a plane (a point, the direction out of the
    /// coil, and that into the seat): `area` (mm²) and `offset` (mm) of its centre from the point.
    /// The handle is the contact as a solid, 0 when there is none.
    pub fn planar_bearing(
        &mut self,
        coil: usize,
        seat: usize,
        plane: &[f64],
        tolerance: f64,
        area: &mut f64,
        offset: &mut f64,
    ) -> Result<usize> {
        called("planar_bearing", || {
            let found = bearing(self.shape(coil)?, self.shape(seat)?, plane, tolerance)?;
            (*area, *offset) = (found.area, found.offset);
            if found.area <= 0.0 {
                return Ok(0);
            }
            self.push(compound_of(found.plates)?, FaceHist::New)
        })
    }

    /// The same without a new shape: whether they touch, the area and the offset.
    pub fn planar_bearing_measure(
        &self,
        coil: usize,
        seat: usize,
        plane: &[f64],
        tolerance: f64,
        area: &mut f64,
        offset: &mut f64,
    ) -> Result<bool> {
        called("planar_bearing", || {
            let found = bearing(self.shape(coil)?, self.shape(seat)?, plane, tolerance)?;
            (*area, *offset) = (found.area, found.offset);
            Ok(found.area > 0.0)
        })
    }

    /// The cylinders of `member` near this radius, inner ones when `bore`: eight numbers each, the
    /// radius, where the axis crosses z = 0, its direction, and both ends along it.
    pub fn cylindrical_spans(
        &self,
        member: usize,
        nominal_radius: f64,
        bore: bool,
    ) -> Result<Vec<f64>> {
        called("cylindrical_spans", || {
            cylinders(self.shape(member)?, nominal_radius, bore)
        })
    }

    /// The whole rings of cones: nine numbers each, the radius at both ends, and then as above.
    pub fn conical_spans(
        &self,
        member: usize,
        nominal_radius: f64,
        bore: bool,
    ) -> Result<Vec<f64>> {
        called("conical_spans", || {
            cones(self.shape(member)?, nominal_radius, bore)
        })
    }

    /// By ray `[origin, direction]`: how many faces of `h` it crosses, and where along it.
    pub fn ray_hits(&mut self, h: usize, rays: &[f64]) -> Result<Vec<f64>> {
        called("ray_hits", || {
            let (rays, []) = rays.as_chunks::<6>() else {
                fail!("six numbers per ray");
            };
            let target = self.operands.of(self.shape(h)?)?;
            let mut told = Vec::new();
            for ray in rays {
                work::tick();
                let &[x, y, z, dx, dy, dz] = ray;
                if !finite(ray) || XYZ::new(dx, dy, dz).modulus() < 1e-12 {
                    fail!("a ray needs a finite origin and direction");
                }
                let line = Lin::from_pnt_dir(Pnt::new(x, y, z), Dir::new(dx, dy, dz)?);
                let hits = target.crossings(&line)?;
                told.push(hits.len() as f64);
                told.extend(hits);
            }
            Ok(told)
        })
    }
}
