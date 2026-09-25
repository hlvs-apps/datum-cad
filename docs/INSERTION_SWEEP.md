# Tight insertion volumes

Use `swept_volume` to make a cavity that follows the insert at its seat and clears
its entire straight withdrawal path. This is different from `insertion_bevel`,
which chamfers a pocket mouth, and `insertion_channel`, which extrudes a constant
silhouette. For example, a mushroom's stem stays narrow below its wide cap.

```datum
fn main() {
    process fdm;
    let insert = move(box(10mm, 12mm, 15mm), 5mm, 5mm, 4mm);
    let tool = swept_volume(insert, 0, 0, 1, 40mm, 0.3mm, 0.1mm);
    emit cut(box(20mm, 22mm, 18mm), tool);
}
```

The arguments are `(solid, dx, dy, dz, travel, clearance, tolerance)`:

- `dx, dy, dz` are dimensionless components of the **withdrawal** direction in
  the solid's current frame. They need not be normalized. Insert in the reverse
  direction. Negative and oblique directions work without rotating the insert.
- `travel` is the finite travel distance in mm. Make it long enough to leave the
  receiving body completely. The source solid is already at its final seat.
- `clearance` is the intentional **spherical**, not axis-aligned, running gap.
  It can be zero. Choose printing allowance separately from geometric error.
- `tolerance` is the maximum outward approximation budget in mm, separate from
  clearance; minimum `0.00001mm`. A failed certificate is an error, not permission
  to enlarge the budget. For the camera scan, use `0.1mm`.

`datum check` checks types. `datum build ... -o cavity.step` (or `.stl`)
builds the surface certificate and swept solid. The result is an ordinary `Solid`:
STEP export, native CAD operations, measurements, drawings, and compounds use the
existing OCCT pipeline. Internally, the sweep uses a triangle boundary representation,
not voxels. A shared-edge B-rep is materialized and cached when a native operation
needs it; sub-resolution edges are collapsed only after checking every vertex displacement
against `min(0.0000001mm, tolerance/1024)`, within the reserved numerical budget.
The result must retain its boundary shells and pass native solid validation.
Coplanar faces are merged. STEP preserves
these bounded planar faces rather than fitting new curved surfaces.

Repeated sweeps are supported. Each call's tolerance bounds that operation relative
to its input; it does not reset accumulated approximation from earlier operations.
Downstream CAD operations use their usual kernel semantics and geometric requirements.
STL export retains the sweep's precision budget through native operations and
compounds, including checks on coordinate rounding and serialized topology.

## Error budget and construction

OCCT proposes a tessellation; its deflection setting alone is **not** accepted as
an error bound. Planes and elementary curved surfaces have analytic interpolation
bounds. Non-rational, non-periodic B-splines (degree at most six per parameter)
are split into Bezier patches. Restricting their control nets to UV triangles
bounds the full surface, not just sampled points. A proof-only UV reparameterization
handles uneven scan parameter spacing without moving exported mesh vertices.
Trimming curves and the largest face/edge/vertex topology tolerance also contribute to the bound. Unsupported
surfaces or a failed certificate stop the build.

A convex polyhedral capsule contains the travel segment plus a ball whose radius
is `clearance + surface_error + numerical_guard`. Its inner radius is checked from
face planes; its outer radius is checked from vertices. The solid's Minkowski sum
with that capsule covers continuous travel, including intermediate positions.
The approximation budget accounts for twice the surface error, the capsule's
excess radius, and reserved numerical/export precision. The implementation uses
f64 mesh Booleans, without tolerance inflation or global mesh simplification. STL's f32
coordinate conversion is checked against the reserved export budget. Geometry is
rounded before removing collapsed edges and zero-area faces, so serialization
does not silently turn a closed f64 mesh into a non-manifold STL.

These are geometric checks of the supplied CAD model. A scan's accuracy relative
to the physical camera, printer shrinkage, and surface roughness are separate;
the final physical insertion test remains necessary.

## Running safely on a large scan

Keep the whole process tree under a hard memory limit:

```sh
scripts/with-memory-limit.sh cargo test --workspace
scripts/with-memory-limit.sh cargo clippy --all-targets -- -D warnings
scripts/with-memory-limit.sh cargo run -p datum-occt --example camera_sweep -- \
    CAMERA.step artifacts/camera-insertion 0 0 1 0.3 0.1
```

The Linux wrapper uses a systemd user scope with **20,000,000,000 bytes maximum
RAM, zero swap, and a CPU-time budget equivalent to four cores**. It verifies the effective cgroup memory and swap limits before running the command,
and fails if they cannot be enforced.
It does not alter host-wide limits. In Docker use
`--memory=20000000000 --memory-swap=20000000000 --cpus=4`; limiting the Docker client
alone does not limit the container. OCCT 7.9+ and the usual Rust/C++ build tools are
required. On headless Linux, put `xvfb-run -a` before `cargo test` for the existing
offscreen-render tests. The pinned `manifold-csg` dependency also builds its native Manifold
kernel with CMake and Git; its initial build downloads the pinned upstream source.

The opt-in camera example:

1. Imports the STEP and rotates the chosen withdrawal direction onto print-frame
   +Z without scaling the model.
2. Builds a receiving block with 4 mm side margins and a floor, enclosing the
   lower 60% of the camera's height in that frame.
3. Cuts the bounded swept envelope from the block.
4. Runs 17 sampled pose regression checks in addition to the continuous sweep
   construction. These samples are not presented as a continuous-motion proof.
5. Saves `design.datum` and a local STEP copy for normal `datum check`/`build` use.
   Writes `camera_fixture.step`, `camera_fixture.stl`, `camera_envelope.stl`, `camera_seated.stl`, and
   `report.txt`. The three meshes share one coordinate frame. Print the fixture
   with its flat bottom down; lower the camera from above in the displayed pose.

Use `DATUM_SWEEP_TRACE=1` for certification progress. Work limits stop refinement
after six meshing passes, reject meshes/results above two million triangles,
cap convex-hull point work at 250 million, and bound per-face proof refinement.
Convex batches use at most four workers with a fixed reduction order; primitive
IDs are assigned serially to keep the result deterministic. They supplement the process memory limit;
they do not replace it. There is no fallback to a convex hull, voxel grid, a
constant silhouette, or a looser tolerance.

Check the written STL, including its actual f32 topology, with:

```sh
scripts/with-memory-limit.sh python3 scripts/check-stl.py artifacts/camera-insertion/camera_fixture.stl
```

This independent check requires no Python packages. It checks finite coordinates,
triangle count, degenerate faces, two oppositely oriented incident faces per edge,
one connected vertex fan at each vertex, and positive signed volume.

Compounds retain separate bodies. Guarded STL export rejects coincident boundary
vertices that would produce non-manifold topology in the combined STL triangle
soup; fuse touching bodies for a printable single solid, or export them separately.
STEP retains the ordinary compound structure.
