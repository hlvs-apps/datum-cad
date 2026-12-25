// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRAlgo_PolyAlgo`: the segments of shells and which parts of them the triangles hide.

use super::poly_data::{mask, BiPoint, HidingTriangle, PackedBox, PolyShellData, TOL_PARAM};
use super::EdgeStatus;
use crate::Result;
use occt_bnd::BndBox;
use occt_gp::{precision, XYZ};

/// HLRAlgo_PolyAlgo. InitHide, MoreHide and NextHide are the loop over `shells` and the `edges` of each.
#[derive(Clone, Debug, Default)]
pub struct PolyAlgo {
    pub shells: Vec<PolyShellData>,
    /// myTriangle.Tolerance
    tolerance: f64,
}

/// Turns coordinates into the integers of a PackedBox.
struct Grid {
    deca: [f64; 3],
    sur: [f64; 3],
}

impl Grid {
    fn pack(&self, p: &[f64; 3], dz: i32) -> i32 {
        let n = |i: usize| ((self.deca[i] + p[i]) * self.sur[i]) as i32;
        n(0).wrapping_shl(11).wrapping_add(n(1)).wrapping_shl(10).wrapping_add(n(2).wrapping_add(dz))
    }
    /// The box of a segment reaches further at its far end, that of a triangle at its near one.
    fn segment(&self, b: &Extent) -> PackedBox {
        PackedBox { min: self.pack(&b.min, 0), max: self.pack(&b.max, 0x200) }
    }
    fn triangles(&self, b: &Extent) -> PackedBox {
        PackedBox { min: self.pack(&b.min, -0x200), max: self.pack(&b.max, 0) }
    }
}

struct Extent {
    min: [f64; 3],
    max: [f64; 3],
}

impl Extent {
    fn new() -> Self {
        Extent { min: [precision::infinite(); 3], max: [-precision::infinite(); 3] }
    }
    fn of(points: &[XYZ]) -> Self {
        let mut b = Self::new();
        points.iter().map(|p| [p.x(), p.y(), p.z()]).for_each(|p| b.reach(&p, &p));
        b
    }
    fn reach(&mut self, min: &[f64; 3], max: &[f64; 3]) {
        for i in 0..3 {
            if self.min[i] > min[i] {
                self.min[i] = min[i];
            }
            if self.max[i] < max[i] {
                self.max[i] = max[i];
            }
        }
    }
    fn add(&mut self, b: &Extent) {
        self.reach(&b.min, &b.max);
    }
}

impl PolyAlgo {
    /// Update(): the boxes of everything and the planes of the triangles that hide.
    pub fn update(&mut self) -> Result<()> {
        let mut all = BndBox::new();
        self.shells.iter().for_each(|s| s.update_global_min_max(&mut all));
        // Without a segment and without a triangle that hides there is nothing to do.
        let Ok((x_min, y_min, z_min, x_max, y_max, z_max)) = all.get() else { return Ok(()) };
        let d = [x_max - x_min, y_max - y_min, z_max - z_min];
        let mut precad = d[0];
        for x in d {
            if precad < x {
                precad = x;
            }
        }
        self.tolerance = precad * TOL_PARAM;
        precad *= 0.01;
        let sur = [1020.0 / (d[0] + precad), 1020.0 / (d[1] + precad), 508.0 / (d[2] + precad)];
        precad *= 0.5;
        let grid = Grid { deca: [-x_min + precad, -y_min + precad, -z_min + precad], sur };

        for shell in &mut self.shells {
            let mut shell_box = Extent::new();
            for bp in &mut shell.edges {
                let b = Extent::of(&bp.pnt_p);
                bp.bounds = grid.segment(&b);
                shell_box.add(&b);
            }
            for face in &mut shell.faces {
                face.hiding.clear();
                let mut face_box = Extent::new();
                // A triangle without an area takes the plane of the one before.
                let mut normal = XYZ::new(0.0, 0.0, 0.0);
                for index in 0..face.triangles.len() {
                    if !face.triangles[index].is(mask::HIDING) {
                        continue;
                    }
                    let [p1, p2, p3] = face.corners(&face.triangles[index]);
                    let b = Extent::of(&[p1, p2, p3]);
                    let (d1, d2, d3) = (p2 - p1, p3 - p2, p1 - p3);
                    let dn = XYZ::new(
                        d1.y() * d2.z() - d2.y() * d1.z(),
                        d1.z() * d2.x() - d2.z() * d1.x(),
                        d1.x() * d2.y() - d2.x() * d1.y(),
                    );
                    let len = (dn.x() * dn.x() + dn.y() * dn.y() + dn.z() * dn.z()).sqrt();
                    if len > 0.0 {
                        normal = XYZ::new(dn.x() / len, dn.y() / len, dn.z() / len);
                    }
                    let d = normal.x() * p1.x() + normal.y() * p1.y() + normal.z() * p1.z();
                    face.hiding.push(HidingTriangle { index, bounds: grid.triangles(&b), normal, d });
                    for (flag, d) in mask::GREATER_ALONG_X.into_iter().zip([d1, d2, d3]) {
                        face.triangles[index].set(flag, d.x().abs() > d.y().abs());
                    }
                    face_box.add(&b);
                }
                if !face.hiding.is_empty() {
                    face.bounds = grid.triangles(&face_box);
                    shell_box.add(&face_box);
                }
            }
            let hides = shell.faces.iter().any(|f| !f.hiding.is_empty());
            shell.bounds = if hides { grid.triangles(&shell_box) } else { PackedBox::default() };
        }
        Ok(())
    }

    /// Hide(theStatus, ...): the parts of a segment of shell number `shell`, from 0, that are hidden.
    pub fn hide(&self, shell: usize, bp: &BiPoint) -> EdgeStatus {
        let mut status = EdgeStatus::new(0.0, TOL_PARAM as f32, 1.0, TOL_PARAM as f32);
        if bp.is(BiPoint::HIDDEN) {
            status.hide_all();
            return status;
        }
        for (s, sh) in self.shells.iter().enumerate().filter(|(_, sh)| sh.bounds.meets(&bp.bounds)) {
            for face in sh.faces.iter().filter(|f| !f.hiding.is_empty()) {
                face.hide(bp, self.tolerance, s == shell, &mut status);
            }
        }
        status
    }
}
