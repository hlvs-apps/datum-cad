// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Bodies whose faces touch themselves or each other in a point: OCCT reads one with a wrong volume, the other inside out.

use crate::{read_step, write_step};
use occt_bop::Fuse;
use occt_gp::{Ax1, Dir, Pnt, Trsf, Vec3};
use occt_gprop::volume_properties;
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_topo::{Location, Shape};

fn moved(s: Shape, x: f64, y: f64, z: f64) -> Shape {
    s.moved(&Location::new(&Trsf::translation(&Vec3::new(x, y, z))))
}

fn turned(s: Shape, axis: [f64; 3], degrees: f64) -> Shape {
    let axis = Ax1::new(Pnt::new(0., 0., 0.), Dir::new(axis[0], axis[1], axis[2]).unwrap());
    s.moved(&Location::new(&Trsf::rotation(&axis, degrees.to_radians())))
}

fn volume(s: &Shape) -> f64 {
    volume_properties(s, false, false).unwrap().mass()
}

fn assert_same_volume(body: &Shape) {
    let again = read_step(write_step(body, "touching").unwrap().as_bytes()).unwrap();
    assert_eq!(again.solids.len(), 1);
    let (before, after) = (volume(body), volume(&again.shape));
    assert!((after / before - 1.).abs() < 1e-6, "{after} for {before}");
}

/// Where the cylinder comes out of the ball, its border touches the seam. The healing cuts all edges there, those of the
/// cylinder, too, which it has already looked at.
#[test]
fn a_border_that_touches_the_seam() {
    let ball = MakeOneAxis::sphere(5.).solid().unwrap().into_shape();
    let block = moved(MakeBox::new(4.94, 10.05, 9.11).solid().unwrap().into_shape(), -4.05, -10.05, -7.5);
    let bar = moved(MakeOneAxis::cylinder(2.31, 9.08).solid().unwrap().into_shape(), 2.31, 2.31, 0.);
    let both = Fuse::new(ball, turned(block, [0., 0., 1.], 69.2));
    assert_same_volume(Fuse::new(both.shape().clone(), bar).shape());
}

/// A ring without a hole on the corner of a box: the middle of the ring is a point of the edge of the box.
#[test]
fn a_ring_that_touches_itself_is_not_turned_inside_out() {
    let ring = MakeOneAxis::torus(3.75, 3.75).solid().unwrap().into_shape();
    let block = moved(MakeBox::new(21.38, 19.68, 21.45).solid().unwrap().into_shape(), 0., 0., -4.6);
    let body = Fuse::new(ring, turned(block, [0., 0., 1.], 45.));
    assert_same_volume(&turned(body.shape().clone(), [1., 0., 0.], 37.));
}
