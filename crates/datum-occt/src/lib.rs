//! OpenCascade (OCCT) geometry backend for datum cad.
//!
//! [`OcctBackend`] implements [`datum_core::geom::GeometryBackend`] by delegating
//! to a thin, exception-safe C++ shim (see `src/shim.{h,cpp}`) over the cxx FFI.
//! It builds a real b-rep and exports valid STL / STEP.
//!
//! `datum-core` itself has NO dependency on OCCT; only this crate (pulled in by
//! the CLI behind the optional `occt` feature) links the kernel. The shim owns an
//! arena of shapes and only ever hands Rust a `usize` index, so no kernel pointer
//! crosses the FFI and OCCT failures arrive as [`Err`], never as a panic or UB.

use std::path::{Path, PathBuf};

use datum_core::geom::memo::{step_product_digest, GeomDigest};
use datum_core::geom::origin::{FaceHistory, OriginStore, OriginTable};
use datum_core::geom::{
    canonicalize_segments, validate_point_path, validate_revolve_profile, ArenaMark, BBox,
    BodyDrawing, BrepDesc, EdgeKey, EdgeKind, FaceKey, FemCase, FemOutcome, GeomMemo,
    GeometryBackend, GeometryError, GeometryResult, Handle, MateMeasurement, MemoSlot, MemoStats,
    PathSpec, PathSpecKind, PathUp, PointClass, PointPathSpec, ProfileAxis, RegionFace, SectionCut,
    Segment2D, SegmentSweepSpec, SolidOverlap, SpineSample, SweepPiece, TriMesh,
};
use datum_core::text::Edge;
use shared_meshes::MeshOf;

mod brep;
mod display;
mod display_meshes;
mod fem;
mod geom_cache;
mod measure_batch;
mod pair_batch;
pub mod shared_meshes;
mod viewer;
mod written;

pub use display_meshes::DisplayMeshStats;
pub use geom_cache::{geom_source_hash, GeomCacheStats, GEOM_CACHE_ENTRY_DIR};
pub use written::not_written;

/// The XCAF documents open in this process's OCCT application session. Every STEP inspect,
/// `#product` import and named / assembly STEP write opens one and closes it again, also
/// when it fails — the leak check of `tests/xcaf_documents_close.rs`.
#[doc(hidden)]
pub fn xcaf_open_documents() -> usize {
    ffi::xcaf_open_documents()
}

/// TESTS: `true` measures this thread's boundary gaps and distances (`distance`,
/// `separation`, the batch's distance queries answered on this thread) with OCCT's
/// `BRepExtrema_DistShapeShape` itself instead of the shim's gap engine, which computes the
/// same algorithm with each face's UV bounds and classifier built once per query —
/// `tests/gap_engine.rs` compares the two bit for bit. `false` (the default) restores the
/// engine.
#[doc(hidden)]
pub fn measure_gaps_by_reference(on: bool) {
    ffi::set_gap_reference(on);
}

/// TESTS: `true` measures this thread's common volumes (`common_volume`, `interference`, the
/// batch queries answered on this thread) WITHOUT the shim's operand facts: every boolean
/// checks its argument solids for inversion itself and every operand volume is measured anew,
/// where the facts check each solid and measure each operand once per call or batch; and with
/// every pair of faces and edges whose boxes meet, also those proven apart (`near_filler.cpp`).
/// `tests/common_facts.rs` and `tests/near_pairs.rs` compare the two bit for bit. `false` (the
/// default) restores the facts.
#[doc(hidden)]
pub fn measure_commons_by_reference(on: bool) {
    ffi::set_common_reference(on);
}

/// TESTS: `false` runs this thread's booleans WITHOUT the section lines the shim draws into
/// twisted loft walls first (`imprint_crossings`). The kernel then loses those lines as it does
/// on its own, and the check of every boolean against its operands has to report it (`E0417`).
/// `true` (the default) draws them.
#[doc(hidden)]
pub fn imprint_boolean_crossings(on: bool) {
    ffi::set_imprint_crossings(on);
}

/// TESTS: after how many looks this thread's search for the places where two shapes cross gives up (0: as
/// many as ever). What it did not see has to be told in another way then, or be an error.
#[doc(hidden)]
pub fn limit_crossing_looks(most: usize) {
    ffi::set_crossing_looks(most);
}

/// TESTS: the volume check of every boolean (`kind`: 0 cut, 1 fuse, 2 intersect) on numbers: the
/// volume (mm³) of each operand and of the result, each with how far it may be off.
#[doc(hidden)]
pub fn check_boolean_volume(
    kind: u8,
    operands: &[(f64, f64)],
    result: (f64, f64),
) -> GeometryResult<()> {
    let (values, errors): (Vec<f64>, Vec<f64>) = operands.iter().chain([&result]).copied().unzip();
    ffi::check_boolean_volume(kind, &values, &errors).map_err(err)
}

/// TESTS: whether bounds of the volumes (as [`check_boolean_volume`] takes them) are enough to
/// say that the measured volumes would pass it.
#[doc(hidden)]
pub fn boolean_volume_allowed(kind: u8, operands: &[(f64, f64)], result: (f64, f64)) -> bool {
    let (values, errors): (Vec<f64>, Vec<f64>) = operands.iter().chain([&result]).copied().unzip();
    ffi::boolean_volume_allowed(kind, &values, &errors).unwrap_or(false)
}

/// TESTS: how many times a boolean on this thread put its solids together without the kernel's
/// point classifier, from the volumes its shells bound (`src/boolean.cpp`).
#[doc(hidden)]
pub fn outer_shells_known() -> u64 {
    ffi::outer_shells_known()
}

/// TESTS: whether the kernel's libraries take the crossings of two cones from
/// `src/cone_crossing.cpp`, without the pieces that a boolean never comes back from. (Also true for a
/// kernel of another version, which keeps its own.)
#[doc(hidden)]
pub fn cone_crossings_end() -> bool {
    ffi::cone_crossings_end()
}

/// TESTS: how many times the check of a boolean on this thread had to ask the kernel's point
/// classifier on which side of a solid a face lies.
#[doc(hidden)]
pub fn boolean_witnesses() -> u64 {
    ffi::boolean_witnesses()
}

/// TESTS: how many common booleans on this thread left their inverted-solid check to the
/// operand facts (every argument solid known not to be inverted).
#[doc(hidden)]
pub fn common_checks_skipped() -> u64 {
    ffi::common_checks_skipped()
}

/// TESTS: how many pairs of faces, edges and corners the common booleans on this thread did not
/// intersect because they are proven apart (`near_filler.cpp`).
#[doc(hidden)]
pub fn common_pairs_left_out() -> u64 {
    ffi::common_pairs_left_out()
}

/// TESTS: how many pairs of faces, edges and corners `separation_exceeds` measured on this thread,
/// without those of a corner and an edge or another corner.
#[doc(hidden)]
pub fn separation_pairs_measured() -> u64 {
    ffi::separation_pairs_measured()
}

/// TESTS: how many looks at pairs of pieces the search for what is apart took on this thread
/// (`LongShapes`).
#[doc(hidden)]
pub fn piece_looks() -> u64 {
    ffi::piece_looks()
}

/// TESTS: a spline over `[0, 1]`, a curve or a surface, for [`spline_outside`].
#[doc(hidden)]
#[derive(Debug)]
pub struct TestSpline {
    /// x, y, z (mm) and weight, row by row (along u).
    pub poles: Vec<[f64; 4]>,
    /// How many poles a row has: 1 for a curve.
    pub columns: usize,
    /// Its single knots between 0 and 1 along u and v. Without any it is a Bézier one.
    pub inner: [Vec<f64>; 2],
    /// The range of u and of v that is cut out of it.
    pub part: [[f64; 2]; 2],
    /// Of a curve: 0 the edge, 1 the face that it makes extruded along Z, 2 turned about Z, by
    /// the v range (1) or the u range (2) of `part`.
    pub form: u8,
}

/// TESTS: how far (mm) samples of `spline` lie outside the boxes that are proven to hold its pieces
/// (`src/bounds.cpp`), up to `most` pieces; infinite where it has none.
#[doc(hidden)]
pub fn spline_outside(spline: &TestSpline, most: i32) -> GeometryResult<f64> {
    let whole = spline.columns > 0 && spline.poles.len().is_multiple_of(spline.columns);
    if !whole || i32::try_from(spline.poles.len()).is_err() {
        return Err(GeometryError::new(
            "the poles of a test spline make no rows",
        ));
    }
    ffi::spline_outside(
        spline.poles.as_flattened(),
        spline.columns,
        &spline.inner[0],
        &spline.inner[1],
        spline.part.as_flattened(),
        spline.form,
        most,
    )
    .map_err(err)
}

/// TESTS: how far (mm) the spline curve over `[0, 1]` with these `poles` (x, y, z and weight) and single
/// knots at `inner`, or its offset by `aside` (mm) about Z, lies beside its chord between two parameters,
/// at most, as the shim tells it (`src/chords.cpp`): the point at some part of the parameter's way from
/// that at the same part of the way along the chord.
#[doc(hidden)]
pub fn beside_chord(
    poles: &[[f64; 4]],
    inner: &[f64],
    [from, to]: [f64; 2],
    aside: f64,
) -> GeometryResult<f64> {
    ffi::beside_chord(poles.as_flattened(), inner, from, to, aside).map_err(err)
}

/// TESTS: how many shapes the operand facts last dropped on this thread held — after a batch
/// of pair queries, the batch's own facts (dropped last, on the calling thread), which hold
/// only the shapes its queries share, never one per query.
#[doc(hidden)]
pub fn last_operand_facts_shapes() -> u64 {
    ffi::last_facts_shapes()
}

/// TESTS: how many boundary gaps and distances the shim's gap engine has measured on this
/// thread (it stays 0 on an OCCT version the engine is not enabled for, where every gap is
/// `BRepExtrema_DistShapeShape`'s).
#[doc(hidden)]
pub fn gap_engine_queries() -> u64 {
    ffi::gap_engine_queries()
}

/// The linked OpenCascade's version (`OCC_VERSION_COMPLETE`, e.g. `7.9.1`) — part of
/// every cache key whose verdicts the kernel computes (the CLI's gate-verdict cache).
pub fn occt_version() -> String {
    ffi::occt_version()
}

pub use fem::{
    auto_mesh_size, FemConfig, AUTO_TETS_PER_CUBIC_SIZE, EMPTY_OVERLAP_AREA, FEM_REGION_TOLERANCE,
    FEM_SOURCE_HASH, REGION_AREA_TOLERANCE, REGION_ELEMENTS_ACROSS,
};

// `project_hlr` / `render_shaded` each take a handle + a view dir + a page-up (8+ args
// once cxx adds the `self` receiver), one over clippy's default — the up vector is the
// M11 view-orientation contract, not an accidental bloat. Allow it on the bridge module.
#[allow(clippy::too_many_arguments)]
#[cxx::bridge(namespace = "datum_occt")]
mod ffi {
    /// The result of importing a foreign B-rep (Pillar 5): the arena handle of the
    /// imported solid plus a deterministic content hash (FNV-1a, 16-char hex) of the
    /// file BYTES, so the same bytes always yield the same geometry. A cxx SHARED
    /// struct so both sides see the same definition.
    struct ImportResult {
        handle: usize,
        hash: String,
    }

    /// The MEASURED characteristic of a foreign part's resolved MATE feature (Pillar 5
    /// Phase 3): the feature's diameter (mm), axial depth (mm), and the resolved mate
    /// AXIS — a unit direction `axis_dir_*` plus a point on the line `axis_loc_*` (mm),
    /// from `gp_Cylinder::Axis()` for a cylindrical mate or the plane normal for a
    /// planar one. The axis feeds assembly-motion inference (M1); it is UNORIENTED as
    /// the kernel returns it (the sign is canonicalized downstream from geometry). Six
    /// scalars rather than two `[f64; 3]`s because cxx shared structs do not carry
    /// fixed-size arrays. A cxx SHARED struct so both sides see the same definition.
    /// Mirrors `datum_core::geom::MateMeasurement`.
    struct MateResult {
        diameter: f64,
        depth: f64,
        axis_dir_x: f64,
        axis_dir_y: f64,
        axis_dir_z: f64,
        axis_loc_x: f64,
        axis_loc_y: f64,
        axis_loc_z: f64,
    }

    /// The MEASURED axis-aligned bounding box of a solid: its `min`/`max` corners (mm)
    /// as six flat `f64`s. A cxx SHARED struct so both sides see the same definition;
    /// the wrapper packs it into `datum_core::geom::BBox`. (Six scalars rather than two
    /// `[f64; 3]`s because cxx shared structs do not carry fixed-size arrays.)
    struct BBoxResult {
        min_x: f64,
        min_y: f64,
        min_z: f64,
        max_x: f64,
        max_y: f64,
        max_z: f64,
    }

    /// The MEASURED volumetric CENTROID (center of mass) of a solid, `(x, y, z)` mm. A cxx
    /// SHARED struct so both sides see the same definition; the wrapper packs it into an
    /// `[f64; 3]`. (Three scalars rather than a `[f64; 3]` because cxx shared structs do not
    /// carry fixed-size arrays.) Measured over the same closed surface as `volume`, so it is
    /// the true centroid, NOT the AABB midpoint.
    struct CentroidResult {
        x: f64,
        y: f64,
        z: f64,
    }

    /// The answer to ONE pair query of a batch (`OcctCtx::pair_query`): the first
    /// measurement (`first` when `first_ok`, else `first_error`) and, for a separation
    /// followed by a common volume, the second (`then_state`: 0 none, 1 `then`, 2
    /// `then_error`). A cxx SHARED struct so both sides see the same definition.
    struct PairAnswerRaw {
        first_ok: bool,
        first: f64,
        first_error: String,
        then_state: u8,
        then: f64,
        then_error: String,
    }

    unsafe extern "C++" {
        include!("src/shim.h");
        include!("src/bounds.h");
        include!("src/boolean.h");
        include!("src/mesh_part.h");
        include!("src/overlap.h");
        include!("src/cone_crossing.h");
        include!("src/meshed.h");
        include!("src/splines.h");

        type OcctCtx;
        /// Shapes moved out of one context's arena, on their way into another's.
        type ShapeBundle;
        /// The operand facts of one batch of pair queries (`pair_batch.rs`; `SolidFacts` in
        /// `shim.h`): internally locked, shared by the batch's threads.
        type SolidFacts;

        fn new_ctx() -> UniquePtr<OcctCtx>;
        fn new_solid_facts() -> UniquePtr<SolidFacts>;

        /// The linked OpenCascade's version (`OCC_VERSION_COMPLETE`, e.g. `7.9.1`).
        fn occt_version() -> String;

        /// TESTS: `true` sends this thread's boundary gaps and distances to OCCT's
        /// `BRepExtrema_DistShapeShape` itself instead of the shim's gap engine.
        fn set_gap_reference(on: bool);

        /// TESTS: how many queries the shim's gap engine has measured on this thread.
        fn gap_engine_queries() -> u64;

        /// TESTS: `true` measures this thread's common volumes without operand facts (every
        /// boolean checks its solids itself, every operand volume is measured anew) and
        /// intersects also the faces and edges that are proven apart.
        fn set_common_reference(on: bool);

        /// TESTS: `false` runs this thread's booleans without the section lines the shim draws
        /// into twisted loft walls before a boolean.
        fn set_imprint_crossings(on: bool);

        /// TESTS: after how many looks this thread's search for crossings gives up (0: as many as ever).
        fn set_crossing_looks(most: usize);
        fn check_boolean_volume(kind: u8, values: &[f64], errors: &[f64]) -> Result<()>;
        fn outer_shells_known() -> u64;
        fn boolean_witnesses() -> u64;
        fn cone_crossings_end() -> bool;
        fn spline_counts(ctx: &OcctCtx, h: usize) -> Result<Vec<usize>>;
        fn missing_without_small_faces(
            ctx: &OcctCtx,
            h: usize,
            deflection: f64,
            area: f64,
        ) -> Result<usize>;
        fn boolean_volume_allowed(kind: u8, values: &[f64], errors: &[f64]) -> Result<bool>;

        /// TESTS: how many booleans on this thread left their inverted-solid check to the
        /// operand facts.
        fn common_checks_skipped() -> u64;

        /// TESTS: how many pairs of sub-shapes the commons on this thread left out as apart.
        fn common_pairs_left_out() -> u64;

        /// TESTS: how many pairs of sub-shapes `separation_exceeds` measured on this thread.
        fn separation_pairs_measured() -> u64;

        /// TESTS: how many looks at pairs of pieces were taken on this thread.
        fn piece_looks() -> u64;

        /// TESTS: how far samples of a spline lie outside the boxes of its pieces.
        fn spline_outside(
            poles: &[f64],
            columns: usize,
            inner_u: &[f64],
            inner_v: &[f64],
            part: &[f64],
            form: u8,
            most: i32,
        ) -> Result<f64>;

        /// TESTS: how far a spline lies beside its chord at most.
        fn beside_chord(
            poles: &[f64],
            inner: &[f64],
            from: f64,
            to: f64,
            aside: f64,
        ) -> Result<f64>;

        /// TESTS: how many shapes the operand facts last dropped on this thread held.
        fn last_facts_shapes() -> u64;

        /// Whether `render_shaded` draws through X11 / GLX and so needs an X display (the
        /// shim's `DATUM_RENDER_XW`: Linux, FreeBSD); false on macOS (Cocoa / CGL).
        fn render_uses_x11() -> bool;

        /// The XCAF documents open in the process-wide OCCT application session.
        fn xcaf_open_documents() -> usize;

        /// The MIT-MAGIC-COOKIE-1 every later X connection of this process presents
        /// (Xlib's `XSetAuthorization`): the cookie of datum's private Xvfb
        /// (`display.rs`). A no-op where the render does not use Xlib.
        fn set_x_authorization(cookie: &[u8]);

        fn cylinder(self: Pin<&mut OcctCtx>, diameter: f64, height: f64) -> Result<usize>;
        fn cone(self: Pin<&mut OcctCtx>, base_r: f64, top_r: f64, height: f64) -> Result<usize>;
        fn box3(self: Pin<&mut OcctCtx>, dx: f64, dy: f64, dz: f64) -> Result<usize>;
        fn revolve(self: Pin<&mut OcctCtx>, width: f64, height: f64, angle: f64) -> Result<usize>;
        fn sphere(self: Pin<&mut OcctCtx>, diameter: f64) -> Result<usize>;
        fn revolve_profile(
            self: Pin<&mut OcctCtx>,
            h: usize,
            ax: f64,
            ay: f64,
            dx: f64,
            dy: f64,
            angle: f64,
        ) -> Result<usize>;
        fn gear_prism(
            self: Pin<&mut OcctCtx>,
            pts: &[f64],
            height: f64,
            twist: f64,
        ) -> Result<usize>;
        fn cut(self: Pin<&mut OcctCtx>, a: usize, b: usize) -> Result<usize>;
        fn fuse(self: Pin<&mut OcctCtx>, a: usize, b: usize) -> Result<usize>;
        fn fuse_many(self: Pin<&mut OcctCtx>, parts: &[usize]) -> Result<usize>;
        fn intersect(self: Pin<&mut OcctCtx>, a: usize, b: usize) -> Result<usize>;
        fn trim_surface(
            self: Pin<&mut OcctCtx>,
            h: usize,
            u0: f64,
            u1: f64,
            v0: f64,
            v1: f64,
        ) -> Result<usize>;
        fn mirror(self: Pin<&mut OcctCtx>, h: usize, nx: f64, ny: f64, nz: f64) -> Result<usize>;
        fn translate(self: Pin<&mut OcctCtx>, h: usize, dx: f64, dy: f64, dz: f64)
            -> Result<usize>;
        fn rotate_z(self: Pin<&mut OcctCtx>, h: usize, angle: f64) -> Result<usize>;
        #[allow(clippy::too_many_arguments)]
        fn locate(
            self: Pin<&mut OcctCtx>,
            h: usize,
            ax: f64,
            ay: f64,
            az: f64,
            angle: f64,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> Result<usize>;
        fn rotate(
            self: Pin<&mut OcctCtx>,
            h: usize,
            ax: f64,
            ay: f64,
            az: f64,
            angle: f64,
        ) -> Result<usize>;
        fn fillet(self: Pin<&mut OcctCtx>, h: usize, radius: f64) -> Result<usize>;
        fn chamfer(self: Pin<&mut OcctCtx>, h: usize, distance: f64) -> Result<usize>;
        fn profile(self: Pin<&mut OcctCtx>, pts: &[f64]) -> Result<usize>;
        fn surface_patch(self: Pin<&mut OcctCtx>, cols: usize, poles: &[f64]) -> Result<usize>;
        fn profile_ellipse(self: Pin<&mut OcctCtx>, rx: f64, ry: f64) -> Result<usize>;
        fn profile_spline(self: Pin<&mut OcctCtx>, pts: &[f64]) -> Result<usize>;
        fn profile_outline(self: Pin<&mut OcctCtx>, pts: &[f64]) -> Result<usize>;
        fn profile_area(self: Pin<&mut OcctCtx>, pts: &[f64], loops: &[usize]) -> Result<usize>;
        fn face_surface_types(self: Pin<&mut OcctCtx>, h: usize, out: &mut Vec<u8>) -> Result<()>;
        fn offset_profile(self: Pin<&mut OcctCtx>, h: usize, distance: f64) -> Result<usize>;
        fn fillet_profile(
            self: Pin<&mut OcctCtx>,
            h: usize,
            radius: f64,
            corners: &[f64],
        ) -> Result<usize>;
        fn extrude(self: Pin<&mut OcctCtx>, h: usize, height: f64) -> Result<usize>;
        fn prism_solid(
            self: Pin<&mut OcctCtx>,
            h: usize,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> Result<usize>;
        fn swept_outline(
            self: Pin<&mut OcctCtx>,
            h: usize,
            dx: f64,
            dy: f64,
            dz: f64,
            length: f64,
            clearance: f64,
        ) -> Result<usize>;
        // HLR-project solid `h` along `(dx,dy,dz)`, oriented so the page-UP is
        // `(ux,uy,uz)` (consistent view orientation — third-angle alignment), and return
        // its visible edges as a flat segment buffer [x1,y1,x2,y2, …]. A bridge MEMBER
        // (Vec<f64> is a cxx built-in, so — unlike ImportResult/MateResult — it needs no
        // free-function workaround). The wrapper canonicalizes the flat buffer into
        // Segment2Ds.
        fn project_hlr(
            self: Pin<&mut OcctCtx>,
            h: usize,
            dx: f64,
            dy: f64,
            dz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
        ) -> Result<Vec<f64>>;
        // The same for several solids that hide each other and lines between them.
        fn project_hlr_bodies(
            self: Pin<&mut OcctCtx>,
            bodies: &[usize],
            lines: &[f64],
            dx: f64,
            dy: f64,
            dz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
        ) -> Result<Vec<f64>>;
        fn offset_shape(self: Pin<&mut OcctCtx>, h: usize, dist: f64) -> Result<usize>;
        // OFFSCREEN SHADED RENDER of solid `h` along `(dx,dy,dz)` with page-up
        // `(ux,uy,uz)` into a `w` x `hgt` RGB raster (`w*hgt*3` bytes, row-major
        // top-down). OCCT's real GL renderer (V3d_View::ToPixMap) — holes / shading /
        // hidden-surface removal all correct in one pass. The shim serializes every
        // render under a process-wide mutex (GL is not thread-safe). `Vec<u8>` is a cxx
        // built-in, so this is a plain bridge MEMBER (no free-function workaround).
        fn render_shaded(
            self: Pin<&mut OcctCtx>,
            h: usize,
            dx: f64,
            dy: f64,
            dz: f64,
            ux: f64,
            uy: f64,
            uz: f64,
            w: usize,
            hgt: usize,
            display: &str,
        ) -> Result<Vec<u8>>;
        fn shell(
            self: Pin<&mut OcctCtx>,
            h: usize,
            open_faces: &[f64],
            thickness: f64,
        ) -> Result<usize>;
        fn fillet_edges(
            self: Pin<&mut OcctCtx>,
            h: usize,
            edges: &[f64],
            radius: f64,
        ) -> Result<usize>;
        fn chamfer_edges(
            self: Pin<&mut OcctCtx>,
            h: usize,
            edges: &[f64],
            distance: f64,
        ) -> Result<usize>;
        // REGION-SELECTED fillet (`chamfer` false) / chamfer (`chamfer` true): round or
        // bevel the edges of `h` lying entirely inside-or-on `region` at `size`. An empty
        // selection throws "E0483: …" (lifted into the GeometryError code by the wrapper).
        fn round_in(
            self: Pin<&mut OcctCtx>,
            h: usize,
            region: usize,
            size: f64,
            chamfer: bool,
        ) -> Result<usize>;
        // How many edges of `h` the region selection would pick (a measurement).
        fn edges_in_region(self: Pin<&mut OcctCtx>, h: usize, region: usize) -> Result<usize>;
        // SECTION `h` by the plane p[axis] = offset (`datum draw --section`): returns the
        // kept half's handle and fills `out_faces` with the cut faces' oriented boundary
        // segments as flat [face_idx, x1,y1,z1, x2,y2,z2, …]. A plane cutting no material
        // or lying on a face of the part throws "E0484: …".
        fn section(
            self: Pin<&mut OcctCtx>,
            h: usize,
            axis: usize,
            offset: f64,
            keep_above: bool,
            out_faces: &mut Vec<f64>,
        ) -> Result<usize>;
        // True iff the plane p[axis] = offset lies ON a planar face of `h` (the same test
        // `section` refuses with) — the probe `datum draw --section` nudges on.
        fn section_plane_on_face(
            self: Pin<&mut OcctCtx>,
            h: usize,
            axis: usize,
            offset: f64,
        ) -> Result<bool>;
        fn sweep(
            self: Pin<&mut OcctCtx>,
            h: usize,
            kind: usize,
            radius: f64,
            angle: f64,
            pitch: f64,
            turns: f64,
            path_pts: &[f64],
        ) -> Result<usize>;
        fn analytic_sweep_sections(
            self: Pin<&mut OcctCtx>,
            profiles: &[usize],
            radius: f64,
            angle: f64,
            pitch: f64,
        ) -> Result<usize>;
        fn sweep_point_path(
            self: Pin<&mut OcctCtx>,
            profiles: &[usize],
            path_pts: &[f64],
            closed: bool,
            up_dirs: &[f64],
            u_from: f64,
            u_to: f64,
        ) -> Result<usize>;
        fn sweep_segment_path(
            self: Pin<&mut OcctCtx>,
            profile: usize,
            joints: &[f64],
            kinds: &[usize],
            data: &[f64],
        ) -> Result<usize>;
        // The spine sweep_point_path fits (W6 cross-check): [x, y, z, dx, dy, dz] per param.
        fn sample_point_path_spine(
            self: &OcctCtx,
            path_pts: &[f64],
            closed: bool,
            params: &[f64],
        ) -> Result<Vec<f64>>;
        fn stitch(self: Pin<&mut OcctCtx>, faces: &[usize]) -> Result<usize>;
        fn thicken(self: Pin<&mut OcctCtx>, face: usize, distance: f64) -> Result<usize>;
        fn loft(
            self: Pin<&mut OcctCtx>,
            sections: &[usize],
            check_intersections: bool,
        ) -> Result<usize>;
        // FEM region queries: 0 = OUT, 1 = ON, 2 = IN per point; and the faces of `h`
        // inside `region` as flat [index, cx, cy, cz, area, area error] records.
        fn classify_points(
            self: Pin<&mut OcctCtx>,
            region: usize,
            pts: &[f64],
            tol: f64,
        ) -> Result<Vec<u8>>;
        fn faces_in_region(
            self: Pin<&mut OcctCtx>,
            h: usize,
            region: usize,
            out: &mut Vec<f64>,
        ) -> Result<()>;
        fn region_overlap(
            self: Pin<&mut OcctCtx>,
            h: usize,
            region: usize,
            out: &mut Vec<f64>,
        ) -> Result<()>;
        // FEM peak guidance: [smallest curved-face radius (0 = flat), sharp re-entrant edge
        // (0 / 1)] within `reach` of the point.
        fn surface_curvature_near(
            self: Pin<&mut OcctCtx>,
            h: usize,
            x: f64,
            y: f64,
            z: f64,
            reach: f64,
            out: &mut Vec<f64>,
        ) -> Result<()>;
        // Arena mark / truncate (P3): a mark is (arena_len, arena_epoch).
        fn arena_len(self: &OcctCtx) -> usize;
        fn arena_epoch(self: &OcctCtx) -> u64;
        fn arena_truncate(self: Pin<&mut OcctCtx>, len: usize, epoch: u64) -> Result<()>;
        // Whether a mark (len, epoch) still names live shapes (no truncate released any).
        fn arena_mark_live(self: &OcctCtx, len: usize, epoch: u64) -> bool;
        // The number of faces of a shape (its canonical face map's).
        fn face_total(self: &OcctCtx, h: usize) -> Result<usize>;
        // Where the faces of a shape come from (`FaceHist` in shim.h): the kind, the operand
        // handles and (operand, face) per face.
        fn face_history(
            self: &OcctCtx,
            h: usize,
            operands: &mut Vec<usize>,
            faces: &mut Vec<u32>,
        ) -> Result<u8>;
        // Geometry memo (P2): kept shapes live OUTSIDE the truncatable arena.
        fn memo_keep(self: Pin<&mut OcctCtx>, h: usize) -> Result<usize>;
        fn memo_instance(self: Pin<&mut OcctCtx>, slot: usize) -> Result<usize>;
        fn brep_bytes(self: &OcctCtx, h: usize) -> Result<Vec<u8>>;
        fn brep_write(self: &OcctCtx, h: usize) -> Result<Vec<u8>>;
        fn brep_load(self: Pin<&mut OcctCtx>, bytes: &[u8], check: bool) -> Result<usize>;
        // Whether `h` holds triangles or polygons, which `brep_bytes` leaves out.
        fn has_mesh(self: &OcctCtx, h: usize) -> Result<bool>;
        // Parallel lowering: the shapes made since a mark MOVED out into a bundle (their
        // handles written to `handles`; the arena truncated to the mark), and a bundle's
        // shapes pushed into another context's arena (their new handles, in order).
        fn arena_export(
            self: Pin<&mut OcctCtx>,
            len: usize,
            epoch: u64,
            handles: &mut Vec<usize>,
        ) -> Result<UniquePtr<ShapeBundle>>;
        fn arena_import(
            self: Pin<&mut OcctCtx>,
            bundle: UniquePtr<ShapeBundle>,
        ) -> Result<Vec<usize>>;
        fn compound(self: Pin<&mut OcctCtx>, parts: &[usize]) -> Result<usize>;
        fn interference_within(self: Pin<&mut OcctCtx>, h: usize) -> Result<Vec<f64>>;
        fn volume_overlaps(self: &OcctCtx, h: usize, unknown: &mut Vec<String>)
            -> Result<Vec<f64>>;
        fn compound_children(self: Pin<&mut OcctCtx>, h: usize) -> Result<Vec<usize>>;
        fn write_step_named(
            self: Pin<&mut OcctCtx>,
            h: usize,
            counts: &[u32],
            names: &str,
            path: &str,
        ) -> Result<()>;
        fn distance(self: Pin<&mut OcctCtx>, a: usize, b: usize) -> Result<f64>;
        fn separation(self: Pin<&mut OcctCtx>, a: usize, b: usize) -> Result<f64>;
        // `separation(a, b) > eps` (for `eps >= 1e-7`), deciding the boundary gap from the
        // sub-shape pairs whose boxes come within `eps` only.
        fn separation_exceeds(
            self: Pin<&mut OcctCtx>,
            a: usize,
            b: usize,
            eps: f64,
        ) -> Result<bool>;
        /// READS the context only (a measurement batch calls it on several threads at once
        /// while nothing mutates it; see `shim.h` and `measure_batch.rs`).
        fn common_volume(self: &OcctCtx, a: usize, b: usize) -> Result<f64>;
        /// TESTS: what the shim's `Overlap` measures of `a` and `b`.
        fn overlap(self: &OcctCtx, a: usize, b: usize, error: &mut f64) -> Result<f64>;
        /// TESTS: where faces of `a` and `b` cross, as the shim's own search finds them.
        fn face_crossings(self: &OcctCtx, a: usize, b: usize) -> Result<Vec<f64>>;
        /// TESTS: how near `a` and `b` come, as the shim's own search finds it below `gap`.
        fn nearer_than(self: &OcctCtx, a: usize, b: usize, gap: f64) -> Result<f64>;
        /// One independent pair query of a batch, READING the context only (safe to call
        /// on several threads at once while nothing mutates it; see `shim.h`).
        /// `inner_parallel`: whether its distances may also use OCCT's thread pool.
        /// `facts`: the batch's operand facts (one per batch, shared by its queries).
        #[allow(clippy::too_many_arguments)]
        fn pair_query(
            self: &OcctCtx,
            a: usize,
            b: usize,
            place: &[f64],
            measure: u8,
            apart_above: f64,
            inner_parallel: bool,
            facts: &SolidFacts,
        ) -> PairAnswerRaw;
        /// Freeze the operands of a batch before its queries run (see `shim.h`).
        fn freeze_operands(self: Pin<&mut OcctCtx>, handles: &[usize]);
        // `separation_exceeds` (when `apart_first[k] != 0`) then, unless that proved the pair
        // apart, `common_volume` of every pair `(a[k], b[k])`, on up to `threads` threads.
        // Per pair `codes` gets [apart: 0 not asked, 1 no, 2 yes, 3 failed; common: 0 not
        // measured, 1 measured, 3 failed; the volume] and `errors` [apart, common message].
        #[allow(clippy::too_many_arguments)]
        fn exact_pairs(
            self: Pin<&mut OcctCtx>,
            a: &[usize],
            b: &[usize],
            apart_first: &[u8],
            eps: f64,
            threads: usize,
            codes: &mut Vec<f64>,
            errors: &mut Vec<String>,
        ) -> Result<()>;
        // `cut` (op 0) or `intersect` (op 1) of every pair `(a[k], b[k])` on up to `threads`
        // threads, each result pushed into the arena in pair order once all are built. Per
        // pair `ok` gets 1 (its handle next in `handles`) or 0 (its message in `errors`).
        #[allow(clippy::too_many_arguments)]
        // `op` as in `booleans`, the first part against the rest: the volume of the result is
        // bounded where that is enough to check it, not measured (see shim.h).
        fn construct(self: Pin<&mut OcctCtx>, op: u8, parts: &[usize]) -> Result<usize>;
        fn booleans(
            self: Pin<&mut OcctCtx>,
            ops: &[u8],
            a: &[usize],
            b: &[usize],
            threads: usize,
            ok: &mut Vec<u8>,
            handles: &mut Vec<usize>,
            errors: &mut Vec<String>,
        ) -> Result<()>;
        // `cut` of every pair `(a[k], b[k])` and, when it succeeded, `volume` and
        // `surface_area` of the difference (never kept), on up to `threads` threads. Per pair
        // `codes` gets [cut: 1 done, 3 failed; volume: 0 not measured, 1 measured, 3 failed;
        // the volume; area: the same; the area] and `errors` [cut, volume, area message].
        fn cut_measures(
            self: Pin<&mut OcctCtx>,
            a: &[usize],
            b: &[usize],
            threads: usize,
            codes: &mut Vec<f64>,
            errors: &mut Vec<String>,
        ) -> Result<()>;
        // `volume` and `surface_area` of every shape `h[k]`, on up to `threads` threads. Per
        // shape `codes` gets [volume: 0 not measured, 1 measured, 3 failed; the volume; area:
        // the same; the area] and `errors` [volume, area message].
        fn shape_measures(
            self: Pin<&mut OcctCtx>,
            h: &[usize],
            threads: usize,
            codes: &mut Vec<f64>,
            errors: &mut Vec<String>,
        ) -> Result<()>;
        fn valid_single_solid(self: Pin<&mut OcctCtx>, body: usize) -> Result<bool>;
        fn planar_bearing(
            self: Pin<&mut OcctCtx>,
            coil: usize,
            seat: usize,
            plane: &[f64],
            tolerance: f64,
            area: &mut f64,
            offset: &mut f64,
        ) -> Result<usize>;
        /// `planar_bearing`'s area and offset, its mask dropped: pushes nothing and only
        /// reads `seat` (measurement batches; see `shim.h`).
        fn planar_bearing_measure(
            self: &OcctCtx,
            coil: usize,
            seat: usize,
            plane: &[f64],
            tolerance: f64,
            area: &mut f64,
            offset: &mut f64,
        ) -> Result<bool>;
        /// READS the context only (measurement batches).
        fn cylindrical_spans(
            self: &OcctCtx,
            member: usize,
            nominal_radius: f64,
            bore: bool,
        ) -> Result<Vec<f64>>;
        /// READS the context only (measurement batches).
        fn conical_spans(
            self: &OcctCtx,
            member: usize,
            nominal_radius: f64,
            bore: bool,
        ) -> Result<Vec<f64>>;
        /// READS the context only (measurement batches).
        fn volume(self: &OcctCtx, h: usize) -> Result<f64>;
        // [low, high] of what `volume` returns, when known without measuring it; else empty.
        fn volume_bounds(self: &OcctCtx, h: usize) -> Result<Vec<f64>>;
        fn volume_error(self: &OcctCtx, h: usize) -> Result<f64>;
        fn volume_adds_up(self: &OcctCtx, h: usize) -> Result<()>;
        fn open_surface(self: &OcctCtx, h: usize) -> Result<bool>;
        fn surface_area(self: Pin<&mut OcctCtx>, h: usize) -> Result<f64>;
        fn connected_pieces(self: Pin<&mut OcctCtx>, h: usize) -> Result<usize>;
        fn bounding_extent(
            self: Pin<&mut OcctCtx>,
            h: usize,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> Result<f64>;
        // Import readers (Pillar 5). FREE functions (not `OcctCtx` member methods)
        // so their declaration — which uses the shared `ImportResult` struct — is
        // generated by cxx AFTER the struct definition, sidestepping the header
        // include-ordering issue a member method declared in `shim.h` would hit
        // (shim.h is included before the shared struct is defined).
        fn import_step_product(
            ctx: Pin<&mut OcctCtx>,
            path: &str,
            product: &str,
            snapshot: &[u8],
            reusable: &mut bool,
        ) -> Result<ImportResult>;
        // `import_step_product`, also reading each of `others` from the same transfer as
        // exact B-rep bytes (concatenated; `u64::MAX` length = not available).
        fn import_step_product_with(
            ctx: Pin<&mut OcctCtx>,
            path: &str,
            product: &str,
            snapshot: &[u8],
            others: &[String],
            reusable: &mut bool,
            other_bytes: &mut Vec<u8>,
            other_lens: &mut Vec<u64>,
        ) -> Result<ImportResult>;
        fn import_stl(ctx: Pin<&mut OcctCtx>, path: &str) -> Result<ImportResult>;
        fn mesh_triangles(ctx: &OcctCtx, h: usize) -> Result<Vec<f64>>;
        fn all_solid(ctx: &OcctCtx, h: usize) -> Result<bool>;
        fn least_shared(ctx: &OcctCtx, a: usize, b: usize, most: &mut f64) -> Result<f64>;
        // Resolve + measure a mate feature (Pillar 5 Phase 3). A FREE function (like the
        // importers) because it returns the shared `MateResult` struct. `mate_code` is 0
        // = outer cylinder, 1 = bore cylinder, 2 = seating face — matching
        // `datum_core::ir::MateKind::code`. Zero-match -> Err (E0450 upstream); ambiguous
        // -> Err (E0451); no analytic cylinder/face (the STL case) -> Err (E0448).
        fn measure_mate(ctx: Pin<&mut OcctCtx>, h: usize, mate_code: u8) -> Result<MateResult>;
        // Measure a solid's axis-aligned bounding box. A FREE function (like the
        // importers / `measure_mate`) because it returns the shared `BBoxResult` struct.
        // A null / void-box shape -> Err.
        fn measure_bbox(ctx: Pin<&mut OcctCtx>, h: usize) -> Result<BBoxResult>;
        // The TIGHT box (BRepBndLib::AddOptimal, no tolerance inflation) for REPORTED
        // dimensions; `measure_bbox` stays the fast conservative enclosure.
        fn measure_bbox_tight(ctx: Pin<&mut OcctCtx>, h: usize) -> Result<BBoxResult>;
        // Measure a solid's VOLUMETRIC centroid (center of mass). A FREE function (like
        // `measure_bbox`) because it returns the shared `CentroidResult` struct. Feeds the
        // assembly-motion inference mating-axis SIGN. A null / zero-volume shape -> Err.
        fn centroid(ctx: Pin<&mut OcctCtx>, h: usize) -> Result<CentroidResult>;
        // Explode a foreign MULTI-BODY STEP into its N distinct, non-fused solids
        // (assembly-motion inference M0), returning their arena handles in canonical order
        // (centroid, then volume). A member method (returns a `rust::Vec`, not the shared
        // `ImportResult` struct). 0 separable solids -> Err (E0448); symmetric twins that
        // cannot be ordered -> Err (E0466); a malformed read -> Err. `left_out` gets the
        // products with a surface beside the solids.
        fn import_assembly(
            self: Pin<&mut OcctCtx>,
            path: &str,
            bytes: &[u8],
            left_out: &mut Vec<String>,
        ) -> Result<Vec<usize>>;
        // Every shape of a STEP file, read from its bytes (see shim.h).
        fn import_step(self: Pin<&mut OcctCtx>, path: &str, bytes: &[u8]) -> Result<usize>;
        // `datum inspect`: measurements only (see shim.h).
        fn inspect_step(
            self: Pin<&mut OcctCtx>,
            path: &str,
            out_handles: &mut Vec<usize>,
        ) -> Result<Vec<String>>;
        fn solids_of(self: Pin<&mut OcctCtx>, h: usize) -> Result<Vec<usize>>;
        fn survey(self: Pin<&mut OcctCtx>, h: usize) -> Result<Vec<f64>>;
        // The exact B-rep of `h` as the flat record `brep::decode` reads (`E0511: …` for a
        // kind with no exact description), its rebuild (the completeness self-check), and
        // `BRepCheck_Analyzer` validity.
        fn describe_brep(self: Pin<&mut OcctCtx>, h: usize) -> Result<Vec<f64>>;
        fn brep_rebuild(self: Pin<&mut OcctCtx>, data: &[f64]) -> Result<usize>;
        fn brep_check_valid(self: Pin<&mut OcctCtx>, h: usize) -> Result<bool>;
        fn ray_hits(self: Pin<&mut OcctCtx>, h: usize, rays: &[f64]) -> Result<Vec<f64>>;
        fn laser_profile(self: Pin<&mut OcctCtx>, h: usize) -> Result<Vec<f64>>;
        fn section_curves(
            self: Pin<&mut OcctCtx>,
            h: usize,
            axis: u8,
            offset: f64,
        ) -> Result<Vec<f64>>;
        fn write_step(self: Pin<&mut OcctCtx>, h: usize, path: &str) -> Result<()>;
        // How much a STEP file of shape `h` has to hold: solids, shells, faces, outlines.
        fn step_contents(self: &OcctCtx, h: usize) -> Result<Vec<u64>>;
        // One assembled STEP (XCAF): a named, coloured product per handle (names
        // '\n'-joined, 3 RGB doubles per handle) under a `top_name` assembly product;
        // the FILE_NAME header is pinned so the bytes are deterministic.
        fn write_step_assembly(
            self: Pin<&mut OcctCtx>,
            handles: &[usize],
            names: &str,
            rgb: &[f64],
            top_name: &str,
            path: &str,
        ) -> Result<()>;
        fn write_stl(
            self: Pin<&mut OcctCtx>,
            h: usize,
            path: &str,
            deflection: f64,
        ) -> Result<usize>;
        // TRIANGULATE solid `h` into an in-memory triangle mesh:
        // the SAME deflection-based meshing as write_stl, but the triangles come back as
        // DATA in two out-params instead of being written to an STL file. `out_positions`
        // is filled with flat [x,y,z, …] coords (mm), `out_indices` with flat
        // [i,j,k, …] triangle indices into them. A single mesh pass fills both (a
        // struct-with-Vec return would force a copy). `Vec<f64>`/`Vec<u32>` are cxx
        // built-ins, so these are plain bridge MEMBERS (no free-function workaround).
        fn triangulate(
            self: Pin<&mut OcctCtx>,
            h: usize,
            deflection: f64,
            out_positions: &mut Vec<f64>,
            out_indices: &mut Vec<u32>,
        ) -> Result<()>;
        // The COLLISION MESH of shape `h` (datum_core::collide): a copy meshed at
        // `deflection`, the triangles in the shape's own frame, `out_pose` its location
        // (row-major 3x4), each face in `out_faces` ([1 proven / 0 not, normal, inplane, tol]:
        // its `datum_core::collide::FaceBand`) and each triangle's face in `out_tri_faces`;
        // returns the measured deviation (mm).
        // Reads only the arena and the shape (it meshes a private copy): meshes of several
        // handles may be built at once (`OcctBackend::build_collision_meshes`).
        #[allow(clippy::too_many_arguments)]
        fn collision_mesh(
            self: &OcctCtx,
            h: usize,
            deflection: f64,
            out_positions: &mut Vec<f64>,
            out_indices: &mut Vec<u32>,
            out_pose: &mut Vec<f64>,
            out_faces: &mut Vec<f64>,
            out_tri_faces: &mut Vec<u32>,
        ) -> Result<f64>;
        // Per face: 10 values (`OcctBackend::collision_face_bounds`; for the tests of the
        // collision mesh's bounds).
        fn collision_face_bounds(self: &OcctCtx, h: usize, deflection: f64) -> Result<Vec<f64>>;
        // The NON-SOLID geometry of shape `h` (faces outside its solids, edges outside its
        // faces, vertices outside its edges) into `out`: [1 any / 0, 1 every atom of it has a
        // PROVEN box / 0, the union of those boxes, each grown by its tolerance (xmin, ymin,
        // zmin, xmax, ymax, zmax), where the shape is placed]. Reads the shape only.
        fn loose_geometry(self: &OcctCtx, h: usize, out: &mut Vec<f64>) -> Result<()>;
        // `collision_mesh` of the SOLIDS of shape `h` alone (a compound of them at the shape's
        // location: the same frame and outputs); an error for a shape without a solid. Reads
        // only the arena and the shape (the compound is built of a private copy's solids, and
        // meshed as a private copy): built at once with other meshings like `collision_mesh`.
        #[allow(clippy::too_many_arguments)]
        fn solids_collision_mesh(
            self: &OcctCtx,
            h: usize,
            deflection: f64,
            out_positions: &mut Vec<f64>,
            out_indices: &mut Vec<u32>,
            out_pose: &mut Vec<f64>,
            out_faces: &mut Vec<f64>,
            out_tri_faces: &mut Vec<u32>,
        ) -> Result<f64>;
        // The faces of every handle of `hs` (0 for a stale one): the cost a meshing batch
        // starts its dearest work by (an `Err` — out of memory — leaves the input order).
        fn face_counts(self: &OcctCtx, hs: &[usize]) -> Result<Vec<usize>>;
        // The content key of every handle's collision meshes (`shared_meshes`), on up to
        // `threads` threads: per handle 32 bytes of `digests` (the SHA-256 of the exact
        // bytes of the shape at the identity), 12 of `poses` (its location, row-major 3x4,
        // as `collision_mesh` returns it) and one of `ok` (1, or 0 for a handle without a
        // key: its other slots are zeros) — with `checked`, a key only for a shape whose
        // bytes read back exactly. Reads the shapes only.
        fn mesh_keys(
            self: &OcctCtx,
            hs: &[usize],
            checked: bool,
            threads: usize,
            digests: &mut Vec<u8>,
            poses: &mut Vec<f64>,
            ok: &mut Vec<u8>,
        ) -> Result<()>;
        // The exact pairs' memo CONTENT of every shape of `hs`: its exact bytes as placed,
        // none for a shape without a face or with a mesh; with `checked`, only bytes that
        // read back exactly. Concatenated into `bytes` in handle order with each one's length
        // in `lens` (0: none); on up to `threads` threads.
        fn shape_contents(
            self: &OcctCtx,
            hs: &[usize],
            checked: bool,
            threads: usize,
            bytes: &mut Vec<u8>,
            lens: &mut Vec<u64>,
        ) -> Result<()>;
        // Per pair (`a[k]`, `b[k]`): 1 when the two shapes share a TShape (or either cannot be
        // read), 0 when they share nothing; on up to `threads` threads.
        fn pairs_share(
            self: &OcctCtx,
            a: &[usize],
            b: &[usize],
            threads: usize,
            shared: &mut Vec<u8>,
        ) -> Result<()>;
    }

    extern "Rust" {
        // The content digest of a collision mesh's shape bytes into `out` (32 bytes;
        // `shared_meshes::digest_into`); false when `out` is not 32 bytes long. Called by
        // the shim's key batch from its worker threads.
        fn mesh_key_digest(bytes: &[u8], out: &mut [u8]) -> bool;
        // Appends `bytes` to `to`. (`push_back` from C++ crosses the bridge four times a byte.)
        fn append_bytes(to: &mut Vec<u8>, bytes: &[u8]);
    }
}

/// [`ffi::append_bytes`].
fn append_bytes(to: &mut Vec<u8>, bytes: &[u8]) {
    to.extend_from_slice(bytes);
}

/// [`ffi::mesh_key_digest`]: [`shared_meshes::digest_into`].
fn mesh_key_digest(bytes: &[u8], out: &mut [u8]) -> bool {
    shared_meshes::digest_into(bytes, out)
}

/// One shape's collision meshing as the shim returns it (`collision_mesh`): the node
/// positions, the triangles, the shape's location (row-major 3x4), each face's band (four
/// values) and each triangle's face.
struct MeshData<'a> {
    positions: &'a [f64],
    indices: &'a [u32],
    pose: &'a [f64],
    faces: &'a [f64],
    tri_faces: &'a [u32],
}

/// The deflections a part's collision mesh is tried at, in turn: [`MESH_DEFLECTION_MM`], and
/// — when that meshing gives no collision mesh (its measured deviation above
/// [`datum_core::collide::MAX_MESH_DEVIATION_MM`]: a cone or a curved patch the mesher leaves
/// coarser than asked) — a quarter of it, before the part is left to the kernel. Each step is
/// a meshing of its own, with a key of its own (`shared_meshes::mesh_key`).
///
/// [`MESH_DEFLECTION_MM`]: datum_core::collide::MESH_DEFLECTION_MM
const MESH_LADDER: [f64; 2] = [
    datum_core::collide::MESH_DEFLECTION_MM,
    0.25 * datum_core::collide::MESH_DEFLECTION_MM,
];

/// One meshing's outcome ([`OcctBackend::collision_instance`]).
#[derive(Clone)]
enum Meshing {
    /// The collision mesh.
    Mesh(datum_core::collide::MeshInstance),
    /// Measured and refused: the outcome of every shape with this meshing's key.
    Refused(shared_meshes::Refusal),
    /// The kernel failed (an exception: out of memory, say): not the key's outcome — another
    /// build might not meet it.
    Failed,
}

impl Meshing {
    /// The mesh, if any.
    fn mesh(&self) -> Option<datum_core::collide::MeshInstance> {
        match self {
            Meshing::Mesh(m) => Some(m.clone()),
            Meshing::Refused(_) | Meshing::Failed => None,
        }
    }

    /// What the share publishes for it: its key's outcome, or none for a kernel failure (the
    /// claim is released).
    fn outcome(&self) -> Option<shared_meshes::Outcome> {
        match self {
            Meshing::Mesh(m) => Some(shared_meshes::Outcome::Mesh(std::sync::Arc::clone(&m.mesh))),
            Meshing::Refused(_) => Some(shared_meshes::Outcome::Refused),
            Meshing::Failed => None,
        }
    }
}

/// A collision mesh built alone (`OcctBackend::build_collision_mesh`, the tests' reference):
/// the mesh (or none: the part is left to the kernel) and whether that outcome is the
/// shape's — the kernel measured every step, so every build of the same shape gives it
/// (`false`: the kernel failed, an exception another build might not meet).
#[cfg(test)]
type BuiltMesh = (Option<datum_core::collide::MeshInstance>, bool);

/// The stack of a meshing worker ([`OcctBackend::build_collision_meshes`]): the compile
/// thread's, as the kernel batches' workers (virtual memory, committed only as touched).
const MESH_WORKER_STACK_BYTES: usize = 256 * 1024 * 1024;

/// The context, shared READ-ONLY by the workers of one meshing batch.
struct MeshCtx<'a>(&'a ffi::OcctCtx);

// SAFETY: the workers call nothing through it but `collision_mesh` and
// `solids_collision_mesh`, `const` methods that read the arena (`at`) and mesh a PRIVATE copy
// of the shape (`BRepBuilderAPI_Copy` reads the shared TShapes and builds new ones; the
// solids' compound is built of the copy's solids, so `BRep_Builder::Add` freezes only private
// TShapes; `BRepMesh` writes triangulations into the copy only) — the reads the shim's former
// meshing batch made from its own threads. The batch
// borrows the backend for its whole run (it is only reached through `&mut OcctBackend`, by
// way of `obtain_meshes`), so nothing pushes, truncates or meshes on the context meanwhile.
unsafe impl Sync for MeshCtx<'_> {}

impl MeshCtx<'_> {
    /// The context (through a method, so a closure captures the whole `MeshCtx`).
    fn get(&self) -> &ffi::OcctCtx {
        self.0
    }
}

/// A measured refusal to remember (`OcctBackend::record_refusals`): the handle, its shape's
/// content, what of it was meshed, at which deflection, and why.
type RefusedMeshing = (
    Handle,
    shared_meshes::ContentKey,
    MeshOf,
    f64,
    shared_meshes::Refusal,
);

/// A handle's content key ([`shared_meshes::ContentKey`]) and its pose.
#[derive(Clone)]
struct MeshKeyed {
    content: shared_meshes::ContentKey,
    pose: datum_core::assembly::Transform,
}

/// What one [`OcctBackend::obtain_meshes`] call meshes: its handles, what of their shapes,
/// their keys (none without the share and the cache), whether it takes part in the share and
/// reads / records refusals, and its threads.
struct MeshRound<'a> {
    hs: &'a [Handle],
    of: MeshOf,
    keyed: Vec<Option<MeshKeyed>>,
    share: bool,
    remember: bool,
    threads: usize,
}

/// A meshing's `outcome` (from the share, a record or a build) at the pose of the handle `k`
/// describes (counted as a shared mesh when it is one).
fn shared_at(
    outcome: &shared_meshes::Outcome,
    k: &MeshKeyed,
) -> Option<datum_core::collide::MeshInstance> {
    let got = outcome
        .mesh()
        .map(|mesh| datum_core::collide::MeshInstance { mesh, pose: k.pose });
    if got.is_some() {
        datum_core::collide::stats::SHARED.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }
    got
}

/// The transform of a row-major 3x4 matrix (the shim's location layout); identity entries
/// for a short slice (never produced: the shim writes 12).
fn pose_from_rows(m: &[f64]) -> datum_core::assembly::Transform {
    let v = |i: usize| {
        m.get(i)
            .copied()
            .unwrap_or(if i.is_multiple_of(5) { 1.0 } else { 0.0 })
    };
    datum_core::assembly::Transform {
        rot: [[v(0), v(1), v(2)], [v(4), v(5), v(6)], [v(8), v(9), v(10)]],
        trans: [v(3), v(7), v(11)],
    }
}

/// The counters of one of the collision phase's persistent memos: the meshing refusals
/// ([`OcctBackend::mesh_memo_stats`]) or the exact pairs ([`OcctBackend::pair_memo_stats`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CollisionMemoStats {
    /// Work skipped: a meshing refused before, a pair measured before.
    pub remembered: u64,
    /// Outcomes written to the cache.
    pub recorded: u64,
}

/// The payload of an exact-pair entry: this, then the separation's code (0 not asked, 1 not
/// apart, 2 apart), the common volume's (0 not measured, 1 measured) and the volume's `f64`
/// bits (little-endian; 0 when not measured).
const EXACT_PAIR_MAGIC: &[u8] = b"DATUM-EXACT-PAIR 1\n";

/// One pair's key in the exact pairs' memo ([`OcctBackend::exact_pairs_on`]): the entry's key
/// and each shape's handle with its content as placed.
#[derive(Clone, Copy)]
struct PairKey {
    key: [u8; 32],
    a: (Handle, [u8; 32]),
    b: (Handle, [u8; 32]),
}

/// The persistent-cache key of the exact pair of the shapes of contents `a` and `b` (as
/// placed, in that order), measured separation-first or not (`apart_first`) at `eps`. The
/// cache salts every key with the sources that measure (the shim, this bridge, `datum-core`)
/// and the OpenCascade version, so a change to any of them is a miss.
fn exact_pair_key(a: &[u8; 32], b: &[u8; 32], apart_first: bool, eps: f64) -> [u8; 32] {
    use sha2::{Digest, Sha256};
    let mut h = Sha256::new();
    h.update(b"datum:exact-pair:v1\0");
    h.update(a);
    h.update(b);
    h.update([u8::from(apart_first)]);
    h.update(eps.to_bits().to_le_bytes());
    h.finalize().into()
}

/// The entry's payload for the measured `pair`: none when a measurement failed (a failure is
/// measured again on every run, its message never stored) or the volume is one
/// [`parse_exact_pair`] would not accept (not finite, or negative): only what a later run can
/// read is written.
fn exact_pair_payload(pair: &datum_core::geom::ExactPair) -> Option<Vec<u8>> {
    let apart = match pair.apart {
        None => 0u8,
        Some(Ok(false)) => 1,
        Some(Ok(true)) => 2,
        Some(Err(_)) => return None,
    };
    let (common, volume) = match pair.common {
        None => (0u8, 0.0f64),
        Some(Ok(v)) if v.is_finite() && v >= 0.0 => (1, v),
        Some(Ok(_)) | Some(Err(_)) => return None,
    };
    let mut payload = EXACT_PAIR_MAGIC.to_vec();
    payload.extend_from_slice(&[apart, common]);
    payload.extend_from_slice(&volume.to_bits().to_le_bytes());
    Some(payload)
}

/// The pair an entry's payload records for a pair measured separation-first or not
/// (`apart_first`): `None` for anything but a well-formed entry such a pair can have — a
/// separation exactly when asked, a common volume exactly when the pair was not proven apart.
fn parse_exact_pair(payload: &[u8], apart_first: bool) -> Option<datum_core::geom::ExactPair> {
    let rest = payload.strip_prefix(EXACT_PAIR_MAGIC)?;
    let [apart, common, volume @ ..] = rest else {
        return None;
    };
    let bits = u64::from_le_bytes(volume.try_into().ok()?);
    let apart = match (apart_first, *apart) {
        (false, 0) => None,
        (true, 1) => Some(Ok(false)),
        (true, 2) => Some(Ok(true)),
        _ => return None,
    };
    let common = match (&apart, *common) {
        (Some(Ok(true)), 0) if bits == 0 => None,
        (Some(Ok(true)), _) => return None,
        (_, 1) => {
            let v = f64::from_bits(bits);
            Some(Ok((v.is_finite() && v >= 0.0).then_some(v)?))
        }
        _ => return None,
    };
    Some(datum_core::geom::ExactPair { apart, common })
}

/// The CONTENT of a placed shape for the exact pairs' memo: the SHA-256 of a domain tag and
/// its exact binary BRep as placed (`shape_contents`). (A collision mesh's content is its
/// key, [`shared_meshes::ContentKey`].)
fn content_digest(bytes: &[u8]) -> [u8; 32] {
    use sha2::{Digest, Sha256};
    let mut h = Sha256::new();
    h.update(b"datum:exact-pair-content:v1\0");
    h.update(bytes);
    h.finalize().into()
}

/// The bytes of the imported file at `path`.
fn read_import(path: &Path) -> GeometryResult<Vec<u8>> {
    std::fs::read(path)
        .map_err(|e| GeometryError::new(format!("could not open the imported file: {e}")))
}

/// A boolean's number at the bridge (`boolean_kind` in the shim).
fn boolean_code(op: datum_core::geom::BooleanOp) -> u8 {
    use datum_core::geom::BooleanOp;
    match op {
        BooleanOp::Cut => 0,
        BooleanOp::Intersect => 1,
        BooleanOp::Fuse => 2,
    }
}

/// One STEP product transfer at a time in this process, from the cache lookup after a
/// miss to the store (see `import_step_product_among`).
static STEP_PRODUCT_IMPORT: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// A [`ffi::ShapeBundle`] on its way between two backends' arenas
/// ([`GeometryBackend::arena_export`] / [`GeometryBackend::arena_import`]).
struct SendBundle(
    cxx::UniquePtr<ffi::ShapeBundle>,
    datum_core::geom::origin::MovedOrigins,
);

// SAFETY: a bundle owns its shapes exclusively. `arena_export` released them from the
// exporting arena (whose kept memo shapes are deep copies sharing no TShape with them), so
// no other thread holds a reference to any of their B-rep data; OCCT's reference counts
// are atomic, and the bundle is only ever touched by the one thread that holds it.
unsafe impl Send for SendBundle {}

/// A real OpenCascade geometry backend.
pub struct OcctBackend {
    ctx: cxx::UniquePtr<ffi::OcctCtx>,
    /// The meshes `render_ids` drew last.
    picture_meshes: cxx::UniquePtr<viewer::PictureMeshes>,
    /// FEM configuration + the once-per-backend Gmsh lookup (W4b).
    fem: fem::FemState,
    /// The P2 geometry memo (`datum_core::geom::memo`): ON unless `DATUM_GEOM_MEMO=off`
    /// when the backend is created; the kept shapes themselves live in the shim, outside
    /// the truncatable arena.
    memo: GeomMemo,
    /// The P4 persistent geometry cache (`src/geom_cache.rs`): on unless
    /// `DATUM_GEOM_CACHE=off` when the backend is created.
    geom_cache: geom_cache::GeomCache,
    /// The shortest build the geometry cache stores (`GEOM_CACHE_MIN_BUILD` unless a test
    /// lowers it).
    geom_cache_min_build: std::time::Duration,
    /// The collision meshes (`datum_core::collide`) by handle: `None` for a handle that
    /// could not be meshed (not retried). A handle moved from a meshed one shares its mesh.
    meshes: std::collections::BTreeMap<usize, Option<datum_core::collide::MeshInstance>>,
    /// What each moved shape was moved from, and how (`display_meshes`, *The own frame*).
    moves: std::collections::BTreeMap<usize, (Handle, datum_core::assembly::Transform)>,
    /// Whether this backend takes part in the process-wide mesh share (`shared_meshes`,
    /// while `DATUM_SHARED_MESHES` is on): true unless a test isolates it.
    share_meshes: bool,
    /// The remembered refusals' counters on this backend (`shared_meshes`, *Refusals
    /// remembered across runs*).
    mesh_memo_stats: CollisionMemoStats,
    /// The exact pairs' memo's counters on this backend ([`Self::exact_pairs_on`]).
    pair_memo_stats: CollisionMemoStats,
    display_mesh_stats: DisplayMeshStats,
    /// The solids-only collision meshes (`GeometryBackend::solids_collision_mesh`) by handle:
    /// `None` for a handle that has none (not retried).
    solid_meshes: std::collections::BTreeMap<usize, Option<datum_core::collide::SolidsMesh>>,
    /// The meshes of the shapes that have no collision mesh ([`GeometryBackend::coarse_mesh`]), by handle.
    coarse_meshes: std::collections::BTreeMap<usize, Option<datum_core::collide::MeshInstance>>,
    /// The designs lowered on this backend (`datum_core::geom::LoweringMemo`).
    lowering: datum_core::geom::LoweringMemo,
    /// Which construction node each arena shape is the result of (`datum_core::geom::origin`);
    /// the per-operation face history it is read with lives in the shim, beside the shape.
    origins: datum_core::geom::origin::OriginStore,
    /// Whether this backend's lowerings hand independent sub-trees to worker backends
    /// (`datum_core::geom::parallel`; on unless switched off here or by
    /// `DATUM_PARALLEL_LOWERING=off`).
    parallel_lowering: bool,
}

impl OcctBackend {
    /// TESTS: the volume (mm³) that `a` and `b` share as the shim's `Overlap`, which uses no
    /// boolean, measures it from where their crossings are seen best, and how far that may be off
    /// (infinite: it cannot tell).
    #[doc(hidden)]
    pub fn overlap(&self, a: Handle, b: Handle) -> GeometryResult<(f64, f64)> {
        let mut error = 0.0;
        let volume = self.ctx.overlap(a.0, b.0, &mut error).map_err(err)?;
        Ok((volume, error))
    }

    /// TESTS: how near (mm) `a` and `b`, which do not cross, come where that is less than `gap`, as the
    /// shim's own search finds it; else `gap`. `None`: not everything could be looked at.
    #[doc(hidden)]
    pub fn nearer_than(&self, a: Handle, b: Handle, gap: f64) -> GeometryResult<Option<f64>> {
        let near = self.ctx.nearer_than(a.0, b.0, gap).map_err(err)?;
        Ok((near >= 0.0).then_some(near))
    }

    /// TESTS: the places (mm) where faces of `a` and `b` cross, found without the kernel: at least one on
    /// every line in which they do.
    #[doc(hidden)]
    pub fn face_crossings(&self, a: Handle, b: Handle) -> GeometryResult<Vec<[f64; 3]>> {
        let flat = self.ctx.face_crossings(a.0, b.0).map_err(err)?;
        Ok(flat.as_chunks::<3>().0.to_vec())
    }

    /// TESTS: between which volumes (mm³) lies what `a` and `b` share, told by their triangles
    /// alone, as for a pair that no boolean can take.
    #[doc(hidden)]
    pub fn shared_bounds(&self, a: Handle, b: Handle) -> GeometryResult<[f64; 2]> {
        let mut most = 0.0;
        let least = ffi::least_shared(&self.ctx, a.0, b.0, &mut most).map_err(err)?;
        Ok([least, most])
    }

    /// Per face of `h` meshed for collision at `deflection`: `[kind (0 no proven bound, 1
    /// planar, 2 curved), BRepMesh's figure, the own sampled measure (surface against the
    /// triangle's plane), the proven bound (-1: none), the dense-sampled same-parameter
    /// distance, the largest node's distance from the surface, the dense value of the
    /// triangles' interiors only, the surface type (OCCT's `GeomAbs_SurfaceType`), the
    /// sampled real distances surface → the face's triangles and triangles → surface (-1 on a
    /// face of more than 3000 triangles)]` — what the tests of the collision mesh's bounds
    /// check (the real distances never above a face's proven bound).
    pub fn collision_face_bounds(
        &self,
        h: Handle,
        deflection: f64,
    ) -> GeometryResult<Vec<[f64; 10]>> {
        let v = self
            .ctx
            .collision_face_bounds(h.0, deflection)
            .map_err(err)?;
        Ok(v.as_chunks::<10>().0.to_vec())
    }

    /// [`GeometryBackend::exact_pairs`] on up to `threads` threads (the same results on any
    /// number of them).
    ///
    /// While the persistent geometry cache is on, a pair's results are remembered there under
    /// the CONTENTS of its two shapes as placed (the SHA-256 of each one's exact bytes, its
    /// location included: `shape_contents`), the order, `eps` and whether its separation was
    /// asked ([`exact_pair_key`]): a later run answers a pair of the same contents from the
    /// cache — a part against the base plate is ~8 s of boolean on every run. A pair is
    /// remembered only when its measurements succeeded, both shapes carry no mesh (bounding
    /// boxes read a mesh, the bytes hold none), they share no TShape (`pairs_share`: each is
    /// then wholly described by its own bytes) and both read back exactly to their contents
    /// (the geometry cache's trust model: a shape and the shape its bytes read back to measure
    /// the same). The contents are taken before any measurement of the batch; the bytes carry
    /// a shape's flags too, which a measurement may change (a compound it is put into clears
    /// its `Free` flag) but never reads — the batch's results do not depend on which pairs ran
    /// first — so such a change only makes a later key a miss. The results are the
    /// measurements' either way.
    pub fn exact_pairs_on(
        &mut self,
        pairs: &[(Handle, Handle, bool)],
        eps: f64,
        threads: usize,
    ) -> Vec<datum_core::geom::ExactPair> {
        use datum_core::geom::ExactPair;
        if pairs.is_empty() {
            return Vec::new();
        }
        let threads = threads.max(1);
        let keys = self.exact_pair_keys(pairs, eps, threads);
        let remembered: Vec<Option<ExactPair>> = keys
            .iter()
            .zip(pairs)
            .map(|(key, p)| key.and_then(|k| self.exact_pair_remembered(&k.key, p.2)))
            .collect();
        let todo: Vec<usize> = (0..pairs.len())
            .filter(|&k| remembered[k].is_none())
            .collect();
        let sub: Vec<(Handle, Handle, bool)> = todo.iter().map(|&k| pairs[k]).collect();
        let recordable = self.recordable_pairs(&todo, &keys, threads);
        let measured = self.measure_exact_pairs(&sub, eps, threads);
        self.record_exact_pairs(&recordable, &measured);
        let mut measured = measured.into_iter();
        remembered
            .into_iter()
            .map(|r| {
                r.or_else(|| measured.next()).unwrap_or_else(|| ExactPair {
                    apart: None,
                    common: Some(Err(GeometryError::new(
                        "exact_pairs: a pair was left unmeasured",
                    ))),
                })
            })
            .collect()
    }

    /// The exact pairs' memo key of each pair of `pairs` ([`PairKey`]) while the geometry
    /// cache is on: `None` for a pair whose shapes share a TShape (`pairs_share`) or either of
    /// which has no content as placed (a mesh on it, a stale handle).
    fn exact_pair_keys(
        &self,
        pairs: &[(Handle, Handle, bool)],
        eps: f64,
        threads: usize,
    ) -> Vec<Option<PairKey>> {
        if !self.geom_cache.enabled() || pairs.is_empty() {
            return vec![None; pairs.len()];
        }
        let mut hs: Vec<Handle> = pairs.iter().flat_map(|p| [p.0, p.1]).collect();
        hs.sort_unstable();
        hs.dedup();
        let contents = self.content_digests(&hs, false, threads);
        let a: Vec<usize> = pairs.iter().map(|p| p.0 .0).collect();
        let b: Vec<usize> = pairs.iter().map(|p| p.1 .0).collect();
        let mut shared: Vec<u8> = Vec::new();
        if self.ctx.pairs_share(&a, &b, threads, &mut shared).is_err()
            || shared.len() != pairs.len()
        {
            return vec![None; pairs.len()];
        }
        let content = |h: Handle| contents.get(hs.binary_search(&h).ok()?).copied().flatten();
        pairs
            .iter()
            .zip(&shared)
            .map(|(&(x, y, apart_first), &share)| {
                if share != 0 {
                    return None;
                }
                let (cx, cy) = (content(x)?, content(y)?);
                Some(PairKey {
                    key: exact_pair_key(&cx, &cy, apart_first, eps),
                    a: (x, cx),
                    b: (y, cy),
                })
            })
            .collect()
    }

    /// The results the cache holds under `key` for a pair measured separation-first or not
    /// (`apart_first`), when it holds a well-formed entry ([`parse_exact_pair`]).
    fn exact_pair_remembered(
        &mut self,
        key: &[u8; 32],
        apart_first: bool,
    ) -> Option<datum_core::geom::ExactPair> {
        let pair = parse_exact_pair(&self.geom_cache.load_aux(key)?, apart_first)?;
        self.pair_memo_stats.remembered += 1;
        Some(pair)
    }

    /// Of the pairs `todo` about to be measured (their keys in `keys`), the keys the memo may
    /// record them under: both shapes read back exactly to their contents (`shape_contents`,
    /// checked — each shape once, all at once). Checked BEFORE the measurements, against the
    /// contents the keys were made of: a measurement may change a shape's flags, which its
    /// bytes carry (a compound it is put into clears its `Free` flag).
    fn recordable_pairs(
        &self,
        todo: &[usize],
        keys: &[Option<PairKey>],
        threads: usize,
    ) -> Vec<Option<PairKey>> {
        let keys: Vec<Option<PairKey>> = todo
            .iter()
            .map(|&k| keys.get(k).copied().flatten())
            .collect();
        let mut hs: Vec<Handle> = keys.iter().flatten().flat_map(|k| [k.a.0, k.b.0]).collect();
        if hs.is_empty() {
            return keys;
        }
        hs.sort_unstable();
        hs.dedup();
        let exact = self.content_digests(&hs, true, threads);
        let reads_back = |(h, content): (Handle, [u8; 32])| {
            hs.binary_search(&h)
                .is_ok_and(|i| exact.get(i).copied().flatten() == Some(content))
        };
        keys.into_iter()
            .map(|k| k.filter(|k| reads_back(k.a) && reads_back(k.b)))
            .collect()
    }

    /// Remember each measured pair `measured[i]` under its key `keys[i]`
    /// ([`Self::recordable_pairs`]) when all its measurements succeeded
    /// ([`exact_pair_payload`]).
    fn record_exact_pairs(
        &mut self,
        keys: &[Option<PairKey>],
        measured: &[datum_core::geom::ExactPair],
    ) {
        let entries: Vec<([u8; 32], Vec<u8>)> = keys
            .iter()
            .zip(measured)
            .filter_map(|(k, m)| Some((k.as_ref()?.key, exact_pair_payload(m)?)))
            .collect();
        if !entries.is_empty() {
            self.pair_memo_stats.recorded += self.geom_cache.store_aux_many(&entries);
        }
    }

    /// The digests ([`content_digest`]) of the shapes' contents as placed (`shape_contents`:
    /// none without a face or with a mesh; `checked` to read back exactly), each `None` when
    /// it has none — all of them when the call fails.
    fn content_digests(
        &self,
        hs: &[Handle],
        checked: bool,
        threads: usize,
    ) -> Vec<Option<[u8; 32]>> {
        use rayon::prelude::*;
        if hs.is_empty() {
            return Vec::new();
        }
        let idx: Vec<usize> = hs.iter().map(|h| h.0).collect();
        let mut bytes: Vec<u8> = Vec::new();
        let mut lens: Vec<u64> = Vec::new();
        let read = self
            .ctx
            .shape_contents(&idx, checked, threads.max(1), &mut bytes, &mut lens);
        if read.is_err() || lens.len() != hs.len() || lens.iter().sum::<u64>() != bytes.len() as u64
        {
            return vec![None; hs.len()];
        }
        let mut ranges = Vec::with_capacity(hs.len());
        let mut at = 0usize;
        for &n in &lens {
            ranges.push(at..at + n as usize);
            at += n as usize;
        }
        ranges
            .into_par_iter()
            .map(|r| (!r.is_empty()).then(|| content_digest(&bytes[r])))
            .collect()
    }

    /// The measurements of `pairs` themselves (the shim's batch; one by one when the batch
    /// call itself fails).
    fn measure_exact_pairs(
        &mut self,
        pairs: &[(Handle, Handle, bool)],
        eps: f64,
        threads: usize,
    ) -> Vec<datum_core::geom::ExactPair> {
        use datum_core::geom::ExactPair;
        if pairs.is_empty() {
            return Vec::new();
        }
        let a: Vec<usize> = pairs.iter().map(|p| p.0 .0).collect();
        let b: Vec<usize> = pairs.iter().map(|p| p.1 .0).collect();
        let first: Vec<u8> = pairs.iter().map(|p| u8::from(p.2)).collect();
        let mut codes: Vec<f64> = Vec::new();
        let mut errors: Vec<String> = Vec::new();
        let threads = threads.max(1);
        let batch =
            self.ctx
                .pin_mut()
                .exact_pairs(&a, &b, &first, eps, threads, &mut codes, &mut errors);
        if batch.is_err() || codes.len() != 3 * pairs.len() || errors.len() != 2 * pairs.len() {
            // The batch itself failed: the same measurements, one by one.
            return pairs
                .iter()
                .map(|&(a, b, apart_first)| {
                    let apart = apart_first.then(|| self.separation_exceeds(a, b, eps));
                    let common =
                        (!matches!(apart, Some(Ok(true)))).then(|| self.common_volume(a, b));
                    ExactPair { apart, common }
                })
                .collect();
        }
        codes
            .as_chunks::<3>()
            .0
            .iter()
            .zip(errors.as_chunks::<2>().0)
            .map(|(c, e)| {
                let apart = if c[0] == 1.0 {
                    Some(Ok(false))
                } else if c[0] == 2.0 {
                    Some(Ok(true))
                } else if c[0] == 3.0 {
                    Some(Err(message_err(&e[0])))
                } else {
                    None
                };
                let common = if c[1] == 1.0 {
                    Some(Ok(c[2]))
                } else if c[1] == 3.0 {
                    Some(Err(message_err(&e[1])))
                } else {
                    None
                };
                ExactPair { apart, common }
            })
            .collect()
    }

    /// [`GeometryBackend::booleans`] on up to `threads` threads (the same shapes, messages
    /// and arena order on any number of them).
    pub fn booleans_on(
        &mut self,
        jobs: &[(datum_core::geom::BooleanOp, Handle, Handle)],
        threads: usize,
    ) -> Vec<GeometryResult<Handle>> {
        use datum_core::geom::boolean_serial;
        if jobs.len() < 2 || threads < 2 {
            return jobs
                .iter()
                .map(|&(op, a, b)| boolean_serial(self, op, a, b))
                .collect();
        }
        let ops: Vec<u8> = jobs.iter().map(|j| boolean_code(j.0)).collect();
        let a: Vec<usize> = jobs.iter().map(|j| j.1 .0).collect();
        let b: Vec<usize> = jobs.iter().map(|j| j.2 .0).collect();
        let mut ok: Vec<u8> = Vec::new();
        let mut handles: Vec<usize> = Vec::new();
        let mut errors: Vec<String> = Vec::new();
        let batch =
            self.ctx
                .pin_mut()
                .booleans(&ops, &a, &b, threads, &mut ok, &mut handles, &mut errors);
        let consistent = batch.is_ok()
            && ok.len() == jobs.len()
            && errors.len() == jobs.len()
            && ok.iter().filter(|&&k| k == 1).count() == handles.len();
        if !consistent {
            if ok.is_empty() && handles.is_empty() {
                // Refused before it built anything: the calls one by one.
                return jobs
                    .iter()
                    .map(|&(op, a, b)| boolean_serial(self, op, a, b))
                    .collect();
            }
            // Failed while handing its results over (out of memory): no handle of it is used.
            let message = "the boolean batch could not hand over its results";
            return jobs
                .iter()
                .map(|_| Err(GeometryError::new(message)))
                .collect();
        }
        let mut made = handles.into_iter();
        ok.into_iter()
            .zip(errors)
            .map(|(k, e)| match k {
                1 => made
                    .next()
                    .map(Handle)
                    .ok_or_else(|| GeometryError::new("the boolean batch lost a result")),
                _ => Err(message_err(&e)),
            })
            .collect()
    }

    /// [`GeometryBackend::cut_measures`] on up to `threads` threads (the same results on any
    /// number of them).
    pub fn cut_measures_on(
        &mut self,
        pairs: &[(Handle, Handle)],
        threads: usize,
    ) -> Vec<GeometryResult<datum_core::geom::VolumeArea>> {
        use datum_core::geom::cut_measure_serial;
        if pairs.is_empty() {
            return Vec::new();
        }
        let a: Vec<usize> = pairs.iter().map(|p| p.0 .0).collect();
        let b: Vec<usize> = pairs.iter().map(|p| p.1 .0).collect();
        let mut codes: Vec<f64> = Vec::new();
        let mut errors: Vec<String> = Vec::new();
        let batch =
            self.ctx
                .pin_mut()
                .cut_measures(&a, &b, threads.max(1), &mut codes, &mut errors);
        if batch.is_err() || codes.len() != 5 * pairs.len() || errors.len() != 3 * pairs.len() {
            // The batch itself failed: the same measurements, one by one.
            return pairs
                .iter()
                .map(|&(a, b)| cut_measure_serial(self, a, b))
                .collect();
        }
        let mut out = Vec::with_capacity(pairs.len());
        for ((c, e), &(a, b)) in codes
            .as_chunks::<5>()
            .0
            .iter()
            .zip(errors.as_chunks::<3>().0)
            .zip(pairs)
        {
            let rest = (c[0] == 1.0)
                .then(|| batch_volume_area(&c[1..], &e[1..]))
                .flatten();
            out.push(if c[0] == 3.0 {
                Err(message_err(&e[0]))
            } else if let Some(rest) = rest {
                Ok(rest)
            } else {
                // A pair its worker left unmeasured (against the batch's contract): measured
                // here, one call after the other.
                cut_measure_serial(self, a, b)
            });
        }
        out
    }

    /// [`GeometryBackend::shape_measures`] on up to `threads` threads (the same results on
    /// any number of them).
    pub fn shape_measures_on(
        &mut self,
        shapes: &[Handle],
        threads: usize,
    ) -> Vec<datum_core::geom::VolumeArea> {
        use datum_core::geom::VolumeArea;
        if shapes.is_empty() {
            return Vec::new();
        }
        let h: Vec<usize> = shapes.iter().map(|h| h.0).collect();
        let mut codes: Vec<f64> = Vec::new();
        let mut errors: Vec<String> = Vec::new();
        let batch = self
            .ctx
            .pin_mut()
            .shape_measures(&h, threads.max(1), &mut codes, &mut errors);
        let complete =
            batch.is_ok() && codes.len() == 4 * shapes.len() && errors.len() == 2 * shapes.len();
        let mut out = Vec::with_capacity(shapes.len());
        for (k, &shape) in shapes.iter().enumerate() {
            let measured = complete
                .then(|| batch_volume_area(&codes[4 * k..4 * k + 4], &errors[2 * k..2 * k + 2]))
                .flatten();
            // A failed batch, or a shape its worker left unmeasured: measured here, one call
            // after the other.
            out.push(measured.unwrap_or_else(|| VolumeArea {
                volume: self.volume(shape),
                area: self.surface_area(shape),
            }));
        }
        out
    }

    fn point_sweep(&mut self, profiles: &[Handle], path: &PointPathSpec) -> GeometryResult<Handle> {
        self.point_sweep_range(profiles, path, f64::NAN, f64::NAN)
    }

    /// [`Self::point_sweep`] over the spine-parameter stretch `[u_from, u_to]` (NaN, NaN:
    /// the whole path).
    fn point_sweep_range(
        &mut self,
        profiles: &[Handle],
        path: &PointPathSpec,
        u_from: f64,
        u_to: f64,
    ) -> GeometryResult<Handle> {
        validate_point_path(path)
            .map_err(|d| GeometryError::new(format!("sweep_point_path: {d}")))?;
        let mut flat = Vec::with_capacity(path.points.len() * 3);
        for (x, y, z) in &path.points {
            flat.extend_from_slice(&[*x, *y, *z]);
        }
        // One direction (fixed) or one per point — the shim tells them apart by length.
        let ups: Vec<f64> = match &path.up {
            PathUp::Fixed((x, y, z)) => vec![*x, *y, *z],
            PathUp::PerPoint(v) => v.iter().flat_map(|(x, y, z)| [*x, *y, *z]).collect(),
        };
        let ids: Vec<_> = profiles.iter().map(|h| h.0).collect();
        self.ctx
            .pin_mut()
            .sweep_point_path(&ids, &flat, path.closed, &ups, u_from, u_to)
            .map(Handle)
            .map_err(err)
    }

    /// Create a fresh backend with an empty shape arena. The geometry memo is on unless
    /// `DATUM_GEOM_MEMO` is `off` / `0` / `false` / `no` ([`GeomMemo::from_env`]).
    pub fn new() -> Self {
        OcctBackend {
            ctx: ffi::new_ctx(),
            picture_meshes: viewer::new_picture_meshes(),
            fem: fem::FemState::default(),
            memo: GeomMemo::from_env(),
            geom_cache: geom_cache::GeomCache::from_env(&ffi::occt_version()),
            geom_cache_min_build: datum_core::geom::GEOM_CACHE_MIN_BUILD,
            meshes: std::collections::BTreeMap::new(),
            moves: std::collections::BTreeMap::new(),
            share_meshes: true,
            mesh_memo_stats: CollisionMemoStats::default(),
            pair_memo_stats: CollisionMemoStats::default(),
            display_mesh_stats: DisplayMeshStats::default(),
            solid_meshes: std::collections::BTreeMap::new(),
            coarse_meshes: std::collections::BTreeMap::new(),
            lowering: datum_core::geom::LoweringMemo::default(),
            origins: datum_core::geom::origin::OriginStore::default(),
            parallel_lowering: true,
        }
    }

    /// `h` is a copy of a shape whose faces `table` describes. The copy has its source's
    /// sub-shape order, so the ordinals carry over; a table of another length is not this
    /// shape's and is dropped (the faces' origins are then approximate).
    fn give_origins(&mut self, h: Handle, table: std::sync::Arc<OriginTable>) {
        if self.face_count(h).is_ok_and(|n| n == table.len()) {
            self.origins.give(h, table);
        }
    }

    /// Record that handle `to` is handle `from` moved by `t`: a meshed `from` lends `to`
    /// its mesh at the moved pose (no new meshing).
    fn alias_mesh(&mut self, from: Handle, to: Handle, t: Option<datum_core::assembly::Transform>) {
        let Some(t) = t else { return };
        if let Some(Some(inst)) = self.meshes.get(&from.0) {
            let moved = inst.moved(&t);
            self.meshes.insert(to.0, Some(moved));
        }
    }

    /// The SOLIDS-ONLY collision mesh of `h` (see `GeometryBackend::solids_collision_mesh`):
    /// only for a shape WITH non-solid geometry whose every atom has a proven box; its solids
    /// meshed along the same [`MESH_LADDER`] as a shape's own mesh ([`Self::obtain_meshes`]
    /// of [`MeshOf::Solids`]: shared and remembered under keys of their own).
    fn build_solids_collision_mesh(
        &mut self,
        h: Handle,
    ) -> Option<datum_core::collide::SolidsMesh> {
        let mut loose: Vec<f64> = Vec::new();
        self.ctx.loose_geometry(h.0, &mut loose).ok()?;
        // [any, proven, xmin, ymin, zmin, xmax, ymax, zmax]: a shape without non-solid
        // geometry has its own mesh (or none), one without a proven box of it has none here.
        let &[1.0, 1.0, x0, y0, z0, x1, y1, z1] = loose.as_slice() else {
            return None;
        };
        let box_ = datum_core::geom::BBox {
            min: [x0, y0, z0],
            max: [x1, y1, z1],
        };
        if !(0..3).all(|k| {
            box_.min[k].is_finite() && box_.max[k].is_finite() && box_.min[k] <= box_.max[k]
        }) {
            return None;
        }
        let mesh = self
            .obtain_meshes(&[h], MeshOf::Solids, 1)
            .pop()
            .flatten()?;
        Some(datum_core::collide::SolidsMesh { mesh, loose: box_ })
    }

    /// One meshing of handle `h` at `deflection`: of the whole shape (the shim's
    /// `collision_mesh`) or of its solids alone (`solids_collision_mesh`) — `const` methods
    /// meshing a private copy, so several are built at once by
    /// [`Self::build_collision_meshes`].
    fn build_mesh_at(ctx: &ffi::OcctCtx, h: Handle, of: MeshOf, deflection: f64) -> Meshing {
        let most = datum_core::collide::MAX_MESH_DEVIATION_MM;
        Self::build_mesh_within(ctx, h, of, (deflection, most))
    }

    /// [`Self::build_mesh_at`] with `most` as the largest deviation (mm) of a mesh that is not refused.
    fn build_mesh_within(
        ctx: &ffi::OcctCtx,
        h: Handle,
        of: MeshOf,
        (deflection, most): (f64, f64),
    ) -> Meshing {
        let mut positions: Vec<f64> = Vec::new();
        let mut indices: Vec<u32> = Vec::new();
        let mut pose: Vec<f64> = Vec::new();
        let mut faces: Vec<f64> = Vec::new();
        let mut tri_faces: Vec<u32> = Vec::new();
        let t0 = std::time::Instant::now();
        let deviation = match of {
            MeshOf::Shape => ctx.collision_mesh(
                h.0,
                deflection,
                &mut positions,
                &mut indices,
                &mut pose,
                &mut faces,
                &mut tri_faces,
            ),
            MeshOf::Solids => ctx.solids_collision_mesh(
                h.0,
                deflection,
                &mut positions,
                &mut indices,
                &mut pose,
                &mut faces,
                &mut tri_faces,
            ),
        }
        .map_err(|e| e.what().to_string());
        let seconds = t0.elapsed().as_secs_f64();
        Self::collision_instance(
            h,
            (deflection, most),
            deviation,
            MeshData {
                positions: &positions,
                indices: &indices,
                pose: &pose,
                faces: &faces,
                tri_faces: &tri_faces,
            },
            seconds,
        )
    }

    /// The collision mesh of `h` built here alone, the share and the records left aside: the
    /// [`MESH_LADDER`] of its own meshings — the REFERENCE every mesh from the share or a
    /// record must equal (tests), and whether that outcome is the shape's (no step failed in
    /// the kernel).
    #[cfg(test)]
    fn build_collision_mesh(ctx: &ffi::OcctCtx, h: Handle) -> BuiltMesh {
        Self::build_ladder(ctx, h, MeshOf::Shape)
    }

    /// [`Self::build_collision_mesh`] of `of` the shape of `h` (tests).
    #[cfg(test)]
    fn build_ladder(ctx: &ffi::OcctCtx, h: Handle, of: MeshOf) -> BuiltMesh {
        let mut sure = true;
        for &deflection in &MESH_LADDER {
            match Self::build_mesh_at(ctx, h, of, deflection) {
                Meshing::Mesh(m) => return (Some(m), sure),
                Meshing::Refused(_) => {}
                Meshing::Failed => sure = false,
            }
        }
        (None, sure)
    }

    /// The meshings `tasks` (`(handle, what of it, deflection)`; a handle may come twice, at
    /// two deflections), the dearest (most faces of the shape, a finer deflection counting as
    /// that many times more) started first, on up to `threads` threads — each meshing done whole by one
    /// thread, so exactly the meshing done alone. `done(k, meshing)` is called on the building
    /// thread as soon as task `k` is meshed (the share publishes it there, before the rest of
    /// the batch is done). The outcomes in task order.
    fn build_collision_meshes(
        &self,
        tasks: &[(Handle, MeshOf, f64)],
        threads: usize,
        done: &(dyn Fn(usize, &Meshing) + Sync),
    ) -> Vec<Meshing> {
        use std::sync::atomic::{AtomicUsize, Ordering};
        let n = tasks.len();
        let idx: Vec<usize> = tasks.iter().map(|t| t.0 .0).collect();
        // The order only spreads the work: without the counts, the task order.
        let faces = self.ctx.face_counts(&idx).unwrap_or_default();
        let coarsest = tasks.iter().map(|t| t.2).fold(0.0f64, f64::max);
        let cost: Vec<usize> = faces
            .iter()
            .zip(tasks)
            .map(|(&f, t)| {
                let times = if t.2 > 0.0 {
                    (coarsest / t.2).round()
                } else {
                    1.0
                };
                f.saturating_mul(times.clamp(1.0, 64.0) as usize)
            })
            .collect();
        let mut order: Vec<usize> = (0..n).collect();
        if cost.len() == n {
            order.sort_by(|&x, &y| cost[y].cmp(&cost[x]).then(x.cmp(&y)));
        }
        let ctx = MeshCtx(&self.ctx);
        let slots: Vec<std::sync::Mutex<Option<Meshing>>> =
            (0..n).map(|_| std::sync::Mutex::new(None)).collect();
        let next = AtomicUsize::new(0);
        let work = || loop {
            let at = next.fetch_add(1, Ordering::Relaxed);
            let Some(&k) = order.get(at) else { return };
            let (h, of, deflection) = tasks[k];
            // A panic (never expected: the kernel's failures are its messages) leaves the
            // task unmeshed, not shared, and the batch going.
            let built = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                Self::build_mesh_at(ctx.get(), h, of, deflection)
            }))
            .unwrap_or(Meshing::Failed);
            done(k, &built);
            *slots[k].lock().unwrap_or_else(|e| e.into_inner()) = Some(built);
        };
        let helpers = threads.min(n).saturating_sub(1);
        std::thread::scope(|scope| {
            for _ in 0..helpers {
                // A helper that cannot be started leaves its share to the others.
                let _ = std::thread::Builder::new()
                    .name("datum-mesh".into())
                    .stack_size(MESH_WORKER_STACK_BYTES)
                    .spawn_scoped(scope, work);
            }
            work();
        });
        slots
            .into_iter()
            .map(|s| {
                s.into_inner()
                    .unwrap_or_else(|e| e.into_inner())
                    .unwrap_or(Meshing::Failed)
            })
            .collect()
    }

    /// [`Self::build_collision_meshes`], counted in the profile's meshing figures.
    fn counted_meshes(
        &self,
        tasks: &[(Handle, MeshOf, f64)],
        threads: usize,
        done: &(dyn Fn(usize, &Meshing) + Sync),
    ) -> Vec<Meshing> {
        use std::sync::atomic::Ordering;
        if tasks.is_empty() {
            return Vec::new();
        }
        let t0 = std::time::Instant::now();
        let built = self.build_collision_meshes(tasks, threads, done);
        datum_core::collide::stats::MESH_MICROS
            .fetch_add(t0.elapsed().as_micros() as u64, Ordering::Relaxed);
        for b in &built {
            if let Meshing::Mesh(m) = b {
                datum_core::collide::stats::MESHED.fetch_add(1, Ordering::Relaxed);
                datum_core::collide::stats::TRIANGLES
                    .fetch_add(m.mesh.triangle_count() as u64, Ordering::Relaxed);
            }
        }
        built
    }

    /// The content keys of the shapes of `hs` ([`shared_meshes::ContentKey`]): per handle its
    /// key and pose, or `None` (no key: the handle is meshed on its own, nothing remembered).
    /// With `checked`, a key only for a shape whose bytes read back exactly (a refusal is
    /// recorded only under such a key).
    fn mesh_keys(&self, hs: &[Handle], checked: bool, threads: usize) -> Vec<Option<MeshKeyed>> {
        use std::sync::atomic::Ordering;
        if hs.is_empty() {
            return Vec::new();
        }
        let t0 = std::time::Instant::now();
        let idx: Vec<usize> = hs.iter().map(|h| h.0).collect();
        let mut digests: Vec<u8> = Vec::new();
        let mut poses: Vec<f64> = Vec::new();
        let mut ok: Vec<u8> = Vec::new();
        let batch = self.ctx.mesh_keys(
            &idx,
            checked,
            threads.max(1),
            &mut digests,
            &mut poses,
            &mut ok,
        );
        datum_core::collide::stats::KEY_MICROS
            .fetch_add(t0.elapsed().as_micros() as u64, Ordering::Relaxed);
        if batch.is_err()
            || ok.len() != hs.len()
            || digests.len() != 32 * hs.len()
            || poses.len() != 12 * hs.len()
        {
            return vec![None; hs.len()];
        }
        ok.iter()
            .zip(digests.as_chunks::<32>().0)
            .zip(poses.as_chunks::<12>().0)
            .map(|((&ok, digest), pose)| {
                (ok == 1).then(|| MeshKeyed {
                    content: *digest,
                    pose: pose_from_rows(pose),
                })
            })
            .collect()
    }

    /// Whether this backend takes part in the process-wide mesh share.
    fn shares_meshes(&self) -> bool {
        self.share_meshes && shared_meshes::enabled()
    }

    /// The collision meshes of `hs` (distinct handles this backend has not meshed yet; `of`:
    /// of each whole shape, or of its solids alone), each exactly what its own [`MESH_LADDER`]
    /// of meshings makes of it, built at once on up to `threads` threads. Every meshing is
    /// keyed by all its inputs ([`shared_meshes::mesh_key`]: the shape's content, what of it
    /// is meshed, the deflection, the acceptance bound) and settled, step by step, from the first of: the process-wide
    /// [`shared_meshes`] (when this backend takes part: a meshing done — or being done — by
    /// any backend, its mesh at this handle's own pose); a refusal an earlier run recorded
    /// in the persistent geometry cache (when it is on: settled as refused without meshing);
    /// a build here (claimed, and published the moment it is built; a measured refusal is
    /// recorded for later runs). Without the share and the cache, every handle is built
    /// here, step by step.
    fn obtain_meshes(
        &mut self,
        hs: &[Handle],
        of: MeshOf,
        threads: usize,
    ) -> Vec<Option<datum_core::collide::MeshInstance>> {
        let round = MeshRound {
            hs,
            of,
            share: self.shares_meshes(),
            remember: self.geom_cache.enabled(),
            keyed: Vec::new(),
            threads,
        };
        let keyed = if round.share || round.remember {
            self.mesh_keys(hs, false, threads)
        } else {
            vec![None; hs.len()]
        };
        let round = MeshRound { keyed, ..round };
        let mut out: Vec<Option<Option<datum_core::collide::MeshInstance>>> = vec![None; hs.len()];
        let mut todo: Vec<(usize, usize)> = (0..hs.len()).map(|i| (i, 0)).collect();
        let mut memo = CollisionMemoStats::default();
        while !todo.is_empty() {
            todo = self.mesh_round(&round, &todo, &mut out, &mut memo);
        }
        self.mesh_memo_stats.remembered += memo.remembered;
        self.mesh_memo_stats.recorded += memo.recorded;
        out.into_iter().map(Option::flatten).collect()
    }

    /// One round of [`Self::obtain_meshes`]: each `(i, step)` of `todo` (handle `hs[i]` at
    /// [`MESH_LADDER`]`[step]`) followed along its ladder as far as the share and the records
    /// settle it, then built (what this backend claimed, and the handles without a key), then
    /// waited for (what another backend is building; a claim passed to this one is built at
    /// once) — never waiting while holding a claim. Returns the `(i, step)` to settle in the
    /// next round: a handle refused at a step with a next one, and a handle whose key's build
    /// failed in the kernel here (it builds that step itself, as it would have).
    fn mesh_round(
        &self,
        r: &MeshRound<'_>,
        todo: &[(usize, usize)],
        out: &mut [Option<Option<datum_core::collide::MeshInstance>>],
        memo: &mut CollisionMemoStats,
    ) -> Vec<(usize, usize)> {
        use shared_meshes::{Lookup, Outcome};
        use std::sync::Mutex;
        /// A key's state in this round.
        enum Known {
            /// Claimed or awaited here: its outcome comes later in the round.
            InFlight,
            /// Its outcome.
            Settled(Outcome),
            /// Its build here failed in the kernel (the claim released).
            Failed,
        }
        let known_of = |m: &Meshing| m.outcome().map_or(Known::Failed, Known::Settled);
        let mut next: Vec<(usize, usize)> = Vec::new();
        let mut known: std::collections::BTreeMap<shared_meshes::MeshKey, Known> =
            std::collections::BTreeMap::new();
        let claims = Mutex::new(shared_meshes::Claims::default());
        // Built here: the handle, its step and its key (none: no key, nothing remembered).
        let mut build: Vec<(usize, usize, Option<shared_meshes::MeshKey>)> = Vec::new();
        let mut pending: Vec<(usize, usize, shared_meshes::MeshKey)> = Vec::new();
        // A key already in flight here: its first handle stands for these.
        let mut followers: Vec<(usize, usize, shared_meshes::MeshKey)> = Vec::new();
        for &(i, first_step) in todo {
            let mut step = first_step;
            loop {
                let Some(k) = &r.keyed[i] else {
                    build.push((i, step, None));
                    break;
                };
                let deflection = MESH_LADDER[step];
                let key = shared_meshes::mesh_key(&k.content, r.of, deflection);
                let outcome = if !r.share {
                    // On its own: a remembered refusal, or a build here.
                    if r.remember && self.refusal_remembered(r.hs[i], &key, deflection, memo) {
                        Outcome::Refused
                    } else {
                        build.push((i, step, Some(key)));
                        break;
                    }
                } else {
                    match known.get(&key) {
                        Some(Known::Settled(o)) => o.clone(),
                        Some(_) => {
                            followers.push((i, step, key));
                            break;
                        }
                        None => {
                            let mut held = claims.lock().unwrap_or_else(|e| e.into_inner());
                            match shared_meshes::lookup(&key, &mut held) {
                                Lookup::Done(o) => {
                                    known.insert(key, Known::Settled(o.clone()));
                                    o
                                }
                                Lookup::Claimed => {
                                    if r.remember
                                        && self.refusal_remembered(r.hs[i], &key, deflection, memo)
                                    {
                                        held.publish(&key, Some(&Outcome::Refused));
                                        known.insert(key, Known::Settled(Outcome::Refused));
                                        Outcome::Refused
                                    } else {
                                        known.insert(key, Known::InFlight);
                                        build.push((i, step, Some(key)));
                                        break;
                                    }
                                }
                                Lookup::Pending => {
                                    known.insert(key, Known::InFlight);
                                    pending.push((i, step, key));
                                    break;
                                }
                            }
                        }
                    }
                };
                match shared_at(&outcome, k) {
                    Some(m) => {
                        out[i] = Some(Some(m));
                        break;
                    }
                    None if step + 1 < MESH_LADDER.len() => step += 1,
                    None => {
                        out[i] = Some(None);
                        break;
                    }
                }
            }
        }
        // Measured refusals of this round's builds, recorded for later runs.
        let mut refused: Vec<(usize, shared_meshes::MeshKey, f64, shared_meshes::Refusal)> =
            Vec::new();
        // What this backend claimed (and the handles without a key), built and published
        // BEFORE it waits on any other backend's build.
        let tasks: Vec<(Handle, MeshOf, f64)> = build
            .iter()
            .map(|&(i, step, _)| (r.hs[i], r.of, MESH_LADDER[step]))
            .collect();
        let publish = |k: usize, m: &Meshing| {
            if let Some(key) = &build[k].2 {
                // (Without the share nothing is held: a no-op.)
                claims
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .publish(key, m.outcome().as_ref());
            }
        };
        for (&(i, step, key), m) in build
            .iter()
            .zip(self.counted_meshes(&tasks, r.threads, &publish))
        {
            if let Some(key) = key {
                if let Meshing::Refused(why) = m {
                    refused.push((i, key, MESH_LADDER[step], why));
                }
                if r.share {
                    known.insert(key, known_of(&m));
                }
            }
            Self::settle_step(i, step, m.mesh(), out, &mut next);
        }
        // Then each key another backend is building, in turn; a claim that passes to this
        // backend meanwhile is settled at once, before the next wait — a backend never waits
        // holding a claim, so no two backends wait on each other.
        let waits: Vec<(usize, shared_meshes::MeshKey)> = pending
            .iter()
            .enumerate()
            .map(|(p, &(_, _, key))| (p, key))
            .collect();
        shared_meshes::wait_each(&waits, &claims, |p, got| {
            let (i, step, key) = pending[p];
            let deflection = MESH_LADDER[step];
            let mesh = match got {
                Some(o) => {
                    let m = r.keyed[i].as_ref().and_then(|k| shared_at(&o, k));
                    known.insert(key, Known::Settled(o));
                    m
                }
                None if r.remember && self.refusal_remembered(r.hs[i], &key, deflection, memo) => {
                    claims
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .publish(&key, Some(&Outcome::Refused));
                    known.insert(key, Known::Settled(Outcome::Refused));
                    None
                }
                None => {
                    let publish = |_: usize, m: &Meshing| {
                        claims
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .publish(&key, m.outcome().as_ref());
                    };
                    let m = self
                        .counted_meshes(&[(r.hs[i], r.of, deflection)], r.threads, &publish)
                        .pop()
                        .unwrap_or(Meshing::Failed);
                    if let Meshing::Refused(why) = m {
                        refused.push((i, key, deflection, why));
                    }
                    known.insert(key, known_of(&m));
                    m.mesh()
                }
            };
            Self::settle_step(i, step, mesh, out, &mut next);
        });
        // Every other handle of a key in flight: its first handle's outcome at its own pose —
        // unless that build failed in the kernel (then it builds the step itself next round).
        for (i, step, key) in followers {
            match (known.get(&key), &r.keyed[i]) {
                (Some(Known::Settled(o)), Some(k)) => {
                    Self::settle_step(i, step, shared_at(o, k), out, &mut next);
                }
                _ => next.push((i, step)),
            }
        }
        if r.remember && !refused.is_empty() {
            let records: Vec<RefusedMeshing> = refused
                .iter()
                .filter_map(|&(i, _, deflection, why)| {
                    Some((r.hs[i], r.keyed[i].as_ref()?.content, r.of, deflection, why))
                })
                .collect();
            memo.recorded += self.record_refusals(&records, r.threads);
        }
        next
    }

    /// Handle `i` after its ladder's `step` gave `mesh`: a mesh ends its ladder, so does the
    /// last step (unmeshed: the kernel decides its poses); otherwise it goes on at the next
    /// step in the next round.
    fn settle_step(
        i: usize,
        step: usize,
        mesh: Option<datum_core::collide::MeshInstance>,
        out: &mut [Option<Option<datum_core::collide::MeshInstance>>],
        next: &mut Vec<(usize, usize)>,
    ) {
        if mesh.is_some() || step + 1 >= MESH_LADDER.len() {
            out[i] = Some(mesh);
        } else {
            next.push((i, step + 1));
        }
    }

    /// The refusal the persistent geometry cache records for the meshing with key `key`
    /// (`shared_meshes`, *Refusals remembered across runs*), if it holds a well-formed one.
    fn remembered_refusal(&self, key: &shared_meshes::MeshKey) -> Option<shared_meshes::Refusal> {
        if !self.geom_cache.enabled() {
            return None;
        }
        shared_meshes::parse_refusal(&self.geom_cache.load_aux(&shared_meshes::refusal_key(key))?)
    }

    /// Whether the meshing of handle `h` at `deflection` with key `key` was refused by an
    /// earlier run ([`Self::remembered_refusal`]), counted in `memo` and the profile.
    fn refusal_remembered(
        &self,
        h: Handle,
        key: &shared_meshes::MeshKey,
        deflection: f64,
        memo: &mut CollisionMemoStats,
    ) -> bool {
        let Some(why) = self.remembered_refusal(key) else {
            return false;
        };
        memo.remembered += 1;
        datum_core::collide::stats::REMEMBERED.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        if std::env::var("DATUM_MESH_DEBUG").is_ok_and(|v| v == "1") {
            eprintln!(
                "[mesh-debug] handle {} at {deflection} mm: refused before ({why:?})",
                h.0
            );
        }
        true
    }

    /// Record each measured refusal `(handle, content, what of it, deflection, refusal)` of
    /// `refused` in the persistent geometry cache (when it is on) under its meshing's key — only for a
    /// handle whose shape's bytes read back exactly and are that content (`mesh_keys`,
    /// checked: the geometry cache's trust model, so any shape with that content meshes as
    /// this one did), and only for a real refusal ([`shared_meshes::refusal_record`]). How
    /// many were written.
    fn record_refusals(&self, refused: &[RefusedMeshing], threads: usize) -> u64 {
        if !self.geom_cache.enabled() || refused.is_empty() {
            return 0;
        }
        let mut hs: Vec<Handle> = refused.iter().map(|r| r.0).collect();
        hs.sort_unstable();
        hs.dedup();
        let exact = self.mesh_keys(&hs, true, threads);
        let reads_back = |h: Handle, content: &shared_meshes::ContentKey| {
            hs.binary_search(&h).is_ok_and(|at| {
                exact
                    .get(at)
                    .and_then(Option::as_ref)
                    .is_some_and(|k| &k.content == content)
            })
        };
        let entries: Vec<([u8; 32], Vec<u8>)> = refused
            .iter()
            .filter(|(h, content, _, _, _)| reads_back(*h, content))
            .filter_map(|&(_, content, of, deflection, why)| {
                Some((
                    shared_meshes::refusal_key(&shared_meshes::mesh_key(&content, of, deflection)),
                    shared_meshes::refusal_record(why)?,
                ))
            })
            .collect();
        self.geom_cache.store_aux_many(&entries)
    }

    /// The outcome of the kernel's meshing of `h` at `deflection` (its measured `deviation`,
    /// or the failure): [`Meshing::Failed`] when the kernel failed; refused
    /// ([`shared_meshes::Refusal::Deviation`]) when its deviation exceeds `most`; refused as unusable when the triangles
    /// make no collision mesh; else the mesh, the planar faces' proven bands
    /// ([`datum_core::collide::FaceBand`]) with it.
    fn collision_instance(
        h: Handle,
        (deflection, most): (f64, f64),
        deviation: Result<f64, String>,
        data: MeshData<'_>,
        seconds: f64,
    ) -> Meshing {
        let MeshData {
            positions,
            indices,
            pose,
            faces,
            tri_faces,
        } = data;
        let debug = std::env::var("DATUM_MESH_DEBUG").is_ok_and(|v| v == "1");
        let deviation = match deviation {
            Ok(d) => d,
            Err(e) => {
                if debug {
                    eprintln!("[mesh-debug] handle {}: not meshed: {e}", h.0);
                }
                return Meshing::Failed;
            }
        };
        if debug {
            eprintln!(
                "[mesh-debug] handle {} at {deflection} mm: {} triangles, deviation {:.5} mm, {:.3} s",
                h.0,
                indices.len() / 3,
                deviation,
                seconds
            );
        }
        use shared_meshes::Refusal;
        if deviation.is_finite() && deviation > most {
            return Meshing::Refused(Refusal::Deviation(deviation));
        }
        if !(deviation.is_finite() && deviation <= most)
            || !positions.len().is_multiple_of(3)
            || !indices.len().is_multiple_of(3)
            || pose.len() != 12
        {
            return Meshing::Refused(Refusal::Unusable);
        }
        let pts: Vec<[f64; 3]> = positions.as_chunks::<3>().0.to_vec();
        let tris: Vec<[u32; 3]> = indices.as_chunks::<3>().0.to_vec();
        // Each face: [1 proven / 0 not, normal, inplane, tol] (faces that do not come in
        // fours, or a triangle-face list not one per triangle, give every triangle the
        // mesh-wide deviation — `with_bands`).
        let bands: Vec<Option<datum_core::collide::FaceBand>> = if faces.len().is_multiple_of(4) {
            faces
                .as_chunks::<4>()
                .0
                .iter()
                .map(|f| {
                    (f[0] == 1.0).then_some(datum_core::collide::FaceBand {
                        normal: f[1],
                        inplane: f[2],
                        tol: f[3],
                    })
                })
                .collect()
        } else {
            Vec::new()
        };
        match datum_core::collide::CollisionMesh::with_bands(
            &pts, &tris, deviation, &bands, tri_faces,
        ) {
            Some(mesh) => Meshing::Mesh(datum_core::collide::MeshInstance {
                mesh: std::sync::Arc::new(mesh),
                pose: pose_from_rows(pose),
            }),
            None => Meshing::Refused(Refusal::Unusable),
        }
    }

    /// Point the persistent geometry cache at `dir` for later lowerings (`None` switches it
    /// off), overriding `DATUM_GEOM_CACHE`. Results are identical either way; only the
    /// kernel work differs.
    pub fn set_geom_cache_dir(&mut self, dir: Option<std::path::PathBuf>) {
        self.geom_cache.set_dir(dir);
    }

    /// The shortest build the geometry cache stores (default 40 ms). Zero stores every
    /// cacheable shape — how the equivalence tests exercise every read-back path.
    pub fn set_geom_cache_min_build(&mut self, min: std::time::Duration) {
        self.geom_cache_min_build = min;
    }

    /// Whether this backend takes part in the process-wide collision-mesh share
    /// (`shared_meshes`; default on, and only while `DATUM_SHARED_MESHES` is on). Off, it
    /// meshes every handle itself — still reading and recording remembered refusals while
    /// the geometry cache is on — which is how the tests watch one backend's records alone
    /// beside other tests' backends. The meshes are the same either way.
    pub fn set_shared_meshes(&mut self, on: bool) {
        self.share_meshes = on;
    }

    /// The collision meshing's persistent refusal memo on this backend so far: the meshings
    /// it skipped and the refusals it recorded.
    pub fn mesh_memo_stats(&self) -> CollisionMemoStats {
        self.mesh_memo_stats
    }

    /// The exact pairs' persistent memo on this backend so far ([`Self::exact_pairs_on`]):
    /// the pairs it answered and the pairs it recorded.
    pub fn pair_memo_stats(&self) -> CollisionMemoStats {
        self.pair_memo_stats
    }

    /// The counters of the viewer's meshes so far ([`GeometryBackend::display_meshes`]).
    pub fn display_mesh_stats(&self) -> DisplayMeshStats {
        self.display_mesh_stats
    }

    /// The persistent geometry cache's counters so far (hits, misses, stores).
    pub fn geom_cache_stats(&self) -> GeomCacheStats {
        self.geom_cache.stats()
    }

    /// Switch the P2 geometry memo on or off for later lowerings (overrides the
    /// `DATUM_GEOM_MEMO` environment default). Results are identical either way; only
    /// the kernel work differs.
    pub fn set_geom_memo(&mut self, enabled: bool) {
        self.memo.set_enabled(enabled);
    }

    /// The geometry memo's counters so far (hits, kept shapes, fallbacks).
    pub fn geom_memo_stats(&self) -> MemoStats {
        self.memo.stats()
    }

    /// Switch the lowering memo (`datum_core::geom::LoweringMemo`) on or off for later
    /// lowerings, overriding the `DATUM_LOWERING_MEMO` environment default; the designs it
    /// holds are dropped either way. Off, every lowering builds its design again — how the
    /// P2 memo gate (`tests/geom_memo.rs`) makes each re-lowering reach the geometry memo.
    /// Results are identical either way; only the kernel work differs.
    pub fn set_lowering_memo(&mut self, enabled: bool) {
        self.lowering = datum_core::geom::LoweringMemo::new(enabled);
    }

    /// Switch parallel lowering (`datum_core::geom::parallel`) on or off for this backend's
    /// later lowerings; `DATUM_PARALLEL_LOWERING=off` switches it off for every backend.
    /// Results are identical either way; only the threads doing the kernel work differ.
    pub fn set_parallel_lowering(&mut self, enabled: bool) {
        self.parallel_lowering = enabled;
    }

    /// The exact B-rep bytes of `h` (the persistent geometry cache's representation: they
    /// read back to a shape that writes the same bytes), for comparing two shapes bit for
    /// bit. An error for a shape that does not read back exactly.
    pub fn exact_brep_bytes(&mut self, h: Handle) -> GeometryResult<Vec<u8>> {
        self.ctx.brep_bytes(h.0).map_err(err)
    }

    /// TESTS: how many faces the mesh of `h` would miss if the mesher left those smaller than `area`
    /// (mm²) without triangles (`src/meshed.cpp`).
    #[doc(hidden)]
    pub fn missing_without_small_faces(&self, h: Handle, area: f64) -> GeometryResult<usize> {
        ffi::missing_without_small_faces(&self.ctx, h.0, 0.1, area).map_err(err)
    }

    /// TESTS: how many splines shape `h` holds, and how many of them would still write into
    /// themselves when they are first used (`src/splines.cpp`).
    #[doc(hidden)]
    pub fn spline_counts(&self, h: Handle) -> GeometryResult<(usize, usize)> {
        let counts = ffi::spline_counts(&self.ctx, h.0).map_err(err)?;
        Ok((counts[0], counts[1]))
    }
}

impl Default for OcctBackend {
    fn default() -> Self {
        Self::new()
    }
}

/// Map a cxx exception (an OCCT failure surfaced across the FFI) to a datum
/// [`GeometryError`].
/// One shape's `volume` and `surface_area` from a batch's results (the shim's
/// `push_volume_area`: codes [volume code, the volume, area code, the area] — 1 measured, 3
/// failed — and errors [volume, area message]); `None` when either was left unmeasured.
fn batch_volume_area(codes: &[f64], errors: &[String]) -> Option<datum_core::geom::VolumeArea> {
    let one = |code: f64, value: f64, error: &str| {
        if code == 1.0 {
            Some(Ok(value))
        } else if code == 3.0 {
            Some(Err(message_err(error)))
        } else {
            None
        }
    };
    match (codes, errors) {
        ([vc, v, ac, a], [ve, ae]) => Some(datum_core::geom::VolumeArea {
            volume: one(*vc, *v, ve)?,
            area: one(*ac, *a, ae)?,
        }),
        _ => None,
    }
}

/// The segments of a flat [x1,y1,x2,y2,kind, …] buffer (kind 0.0 = Visible, else Hidden), in
/// raw kernel order, as `canonicalize_segments` orders them.
fn drawing_segments(flat: &[f64]) -> GeometryResult<Vec<Segment2D>> {
    let (segments, []) = flat.as_chunks::<5>() else {
        return Err(GeometryError::new("project_hlr: malformed segment buffer"));
    };
    let segments = segments.iter().map(|c| Segment2D {
        a: (c[0], c[1]),
        b: (c[2], c[3]),
        kind: if c[4] == 0.0 {
            EdgeKind::Visible
        } else {
            EdgeKind::Hidden
        },
    });
    Ok(canonicalize_segments(segments.collect()))
}

fn err(e: cxx::Exception) -> GeometryError {
    message_err(e.what())
}

/// A shim message as a [`GeometryError`]. One failure carries its code from wherever a boolean
/// runs, and the operations around it may have put their own name in front: `E0417:`, the
/// kernel returned a solid that contradicts its operands. What follows the tag names the
/// boolean; any other message has no code. `BETWEEN:<low>:<high>:` in front is a volume that lies
/// between the two (`common_volume_of`).
fn message_err(msg: &str) -> GeometryError {
    if let Some((_, rest)) = msg.split_once("BETWEEN:") {
        let mut parts = rest.splitn(3, ':');
        let ends = [parts.next(), parts.next()].map(|x| x.and_then(|x| x.parse::<f64>().ok()));
        if let ([Some(low), Some(high)], Some(message)) = (ends, parts.next()) {
            return GeometryError::new(message).with_between([low, high]);
        }
    }
    match msg.split_once("E0417:") {
        Some((_, rest)) => GeometryError::new(rest.trim()).with_code("E0417"),
        None => GeometryError::new(msg),
    }
}

/// The shim's flat `cylindrical_spans` rows (8 numbers each) as spans.
fn decode_spans(spans: &[f64]) -> GeometryResult<Vec<datum_core::geom::CylindricalSpan>> {
    spans
        .chunks(8)
        .map(|row| match row {
            [r, x, y, nx, ny, nz, lo, hi] => Ok(datum_core::geom::CylindricalSpan {
                radius: *r,
                origin: [*x, *y, 0.0],
                axis: [*nx, *ny, *nz],
                axial: [*lo, *hi],
            }),
            _ => Err(GeometryError::new(
                "could not read cylindrical spring guide",
            )),
        })
        .collect()
}

/// The shim's flat `conical_spans` rows (9 numbers each) as spans.
fn decode_cones(spans: &[f64]) -> GeometryResult<Vec<datum_core::geom::ConicalSpan>> {
    spans
        .chunks(9)
        .map(|row| match row {
            [r_lo, r_hi, x, y, nx, ny, nz, lo, hi] => Ok(datum_core::geom::ConicalSpan {
                axial: [*lo, *hi],
                radius: [*r_lo, *r_hi],
                origin: [*x, *y, 0.0],
                axis: [*nx, *ny, *nz],
            }),
            _ => Err(GeometryError::new("could not read conical spring guide")),
        })
        .collect()
}

/// The shim's flat `interference_within` / `volume_overlaps` list as pairs. `unknown`: per pair
/// why it could not be measured (else empty).
fn decode_overlaps(flat: &[f64], unknown: Vec<String>) -> GeometryResult<Vec<SolidOverlap>> {
    let bad = || GeometryError::new("interference: malformed pair list from the kernel");
    let mut out = Vec::new();
    let mut unknown = unknown.into_iter();
    let mut i = 0;
    let next = |i: &mut usize| -> GeometryResult<f64> {
        let v = *flat.get(*i).ok_or_else(bad)?;
        *i += 1;
        Ok(v)
    };
    while i < flat.len() {
        let volume = next(&mut i)?;
        let error = next(&mut i)?;
        let mut three =
            || -> GeometryResult<[f64; 3]> { Ok([next(&mut i)?, next(&mut i)?, next(&mut i)?]) };
        let (at, within) = (three()?, [three()?, three()?]);
        let of = [next(&mut i)?, next(&mut i)?];
        let mut paths: [Vec<u32>; 2] = [Vec::new(), Vec::new()];
        for p in &mut paths {
            let n = next(&mut i)? as usize;
            for _ in 0..n {
                p.push(next(&mut i)? as u32);
            }
        }
        let [a, b] = paths;
        out.push(SolidOverlap {
            volume,
            error,
            at,
            within,
            of,
            unknown: (unknown.next())
                .filter(|why| !why.is_empty())
                .map(|why| message_err(&why).message),
            a,
            b,
        });
    }
    Ok(out)
}

/// Map a `measure_mate` shim exception to a [`GeometryError`], extracting the E-code the
/// shim encoded as a leading `E0450:` / `E0451:` / `E0448:` tag (zero-match / ambiguous /
/// STL-no-analytic-feature). The lowerer surfaces the carried code as the localized
/// diagnostic; an untagged message defaults to no code (the lowerer falls back to E0450).
fn mate_err(e: cxx::Exception) -> GeometryError {
    let msg = e.what();
    for code in ["E0450", "E0451", "E0448"] {
        if let Some(rest) = msg.strip_prefix(&format!("{code}:")) {
            return GeometryError::new(rest.trim()).with_code(code);
        }
    }
    message_err(msg)
}

/// Map an `import_assembly` shim exception to a [`GeometryError`], extracting the E-code the
/// shim encoded as a leading `E0448:` (no separable solid to explode) / `E0466:` (symmetric
/// twins that cannot be canonically ordered) tag. The lowerer surfaces the carried code as
/// the localized diagnostic; an untagged message (a plain malformed read) defaults to no
/// code (the lowerer falls back to E0446, the read-failure class).
fn assembly_err(e: cxx::Exception) -> GeometryError {
    let msg = e.what();
    for code in ["E0448", "E0466"] {
        if let Some(rest) = msg.strip_prefix(&format!("{code}:")) {
            return GeometryError::new(rest.trim()).with_code(code);
        }
    }
    message_err(msg)
}

/// Map a shim exception to a [`GeometryError`], lifting a leading `<CODE>:` tag (one of
/// `codes`) into the error's `code` — the same convention as [`mate_err`] /
/// [`assembly_err`], for the newer coded shim calls (`round_in`'s `E0483`). An untagged
/// message keeps no code (the lowerer maps it to its default failure code).
fn coded_err(e: cxx::Exception, codes: &[&str]) -> GeometryError {
    let msg = e.what();
    for code in codes {
        if let Some(rest) = msg.strip_prefix(&format!("{code}:")) {
            return GeometryError::new(rest.trim()).with_code(*code);
        }
    }
    message_err(msg)
}

impl OcctBackend {
    /// Build a shape from a B-rep description — the completeness self-check of
    /// [`GeometryBackend::describe_brep`]: a description is complete when the shape rebuilt
    /// from it measures like the one described (`tests/brep_desc.rs`). The topology is
    /// rebuilt as described (shared edges and vertices, seams with both pcurves, the
    /// tolerances); a face whose pcurves were dropped gets them projected again. A
    /// description that fails [`BrepDesc::validate`] is an `Err` before the kernel sees it.
    pub fn brep_rebuild(&mut self, desc: &BrepDesc) -> GeometryResult<Handle> {
        desc.validate()
            .map_err(|m| GeometryError::new(format!("an invalid B-rep description: {m}")))?;
        let flat = brep::encode(desc);
        self.ctx
            .pin_mut()
            .brep_rebuild(&flat)
            .map(Handle)
            .map_err(err)
    }

    /// Whether `h` passes OpenCascade's `BRepCheck_Analyzer` (a measurement).
    pub fn brep_check_valid(&mut self, h: Handle) -> GeometryResult<bool> {
        self.ctx.pin_mut().brep_check_valid(h.0).map_err(err)
    }

    /// How many edges of `h` a `fillet_in`/`chamfer_in` with `region` would select (the
    /// containment rule documented on [`GeometryBackend::fillet_in`]) — a measurement for
    /// tests and diagnostics; it builds nothing. An empty/non-solid region is an `Err`.
    pub fn edges_in_region(&mut self, h: Handle, region: Handle) -> GeometryResult<usize> {
        self.ctx
            .pin_mut()
            .edges_in_region(h.0, region.0)
            .map_err(err)
    }

    /// The surface type of every face of `h`, in its canonical face map order (the
    /// [`datum_core::geom::RegionFace::index`] of [`GeometryBackend::faces_in_region`]) — a
    /// measurement for tests and diagnostics (an EXACT fillet is one toroidal / cylindrical
    /// face, a polygon-approximated one many conical / planar facets).
    pub fn face_surface_types(&mut self, h: Handle) -> GeometryResult<Vec<SurfaceType>> {
        let mut raw = Vec::new();
        self.ctx
            .pin_mut()
            .face_surface_types(h.0, &mut raw)
            .map_err(err)?;
        Ok(raw.into_iter().map(SurfaceType::from_geomabs).collect())
    }
}

/// The kind of a face's underlying surface (OCCT `GeomAbs_SurfaceType`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum SurfaceType {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    Bezier,
    BSpline,
    Revolution,
    Extrusion,
    Offset,
    Other,
}

impl SurfaceType {
    fn from_geomabs(v: u8) -> SurfaceType {
        match v {
            0 => SurfaceType::Plane,
            1 => SurfaceType::Cylinder,
            2 => SurfaceType::Cone,
            3 => SurfaceType::Sphere,
            4 => SurfaceType::Torus,
            5 => SurfaceType::Bezier,
            6 => SurfaceType::BSpline,
            7 => SurfaceType::Revolution,
            8 => SurfaceType::Extrusion,
            9 => SurfaceType::Offset,
            _ => SurfaceType::Other,
        }
    }
}

/// A `Path` must be valid UTF-8 to cross the cxx boundary as `&str`.
fn path_str(path: &Path) -> GeometryResult<&str> {
    path.to_str()
        .ok_or_else(|| GeometryError::new(format!("non-UTF-8 path: {}", path.display())))
}

/// Write the export file `path` through `write` without ever losing, truncating or exposing
/// the file already there. THE REPLACE POLICY of every kernel writer (STEP, named STEP,
/// assembly STEP, STL):
///
/// 1. **Which file.** A symlinked `path` writes the file at the end of its link chain
///    (followed link by link, a relative target against its link's directory, at most 40
///    links); the links stay links. A dangling chain creates the file it ends at — its
///    directory must exist (none is created), as for any new file. The kernel output is
///    named after `path` itself (the STEP header and products): the name the caller asked
///    for, as a direct write names it.
/// 2. **Staged first.** `write` writes a file of that name inside a fresh private directory
///    (`.datum-write-*`, mode 0700) next to the target — or, when no directory can be made
///    there and the target already exists, in the system temp directory. Nothing at the
///    target changes until `write` succeeded; a failed write removes the staging directory
///    with whatever half a file the kernel left in it.
/// 3. **A new file** is renamed into place.
/// 4. **An existing file** must be a regular file this user may write, else the write is
///    refused and it keeps its bytes. It is REPLACED by a rename (atomic) only when the new
///    inode grants exactly the access the old one did: staged next to it, its only link, the
///    same owner and group (set where they differ — if that is not allowed, no rename), the
///    same mode, and exactly its extended attributes — the POSIX ACL
///    (`system.posix_acl_access`), `security.*`, `user.*` — copied, and any the staged file
///    inherited that the target lacks (a directory's default ACL) removed, then read back.
///    The attributes are read through Linux's xattr calls; elsewhere (macOS keeps ACLs
///    outside the listable attributes) an existing file is never renamed over.
/// 5. **Otherwise it is overwritten in place** — the same inode, so its ACL, attributes,
///    owner, mode and other hard links all stay, and a read-only directory needs no file in
///    it. Carefully: its old bytes are read first (a file this user cannot read is refused:
///    it could not be restored), the room for a longer file is reserved before the first
///    byte changes (a full disk fails with the file unchanged), and an overwrite that fails
///    half-way writes the old bytes back.
fn write_atomically<T>(
    path: &Path,
    write: impl FnOnce(&Path) -> GeometryResult<T>,
) -> GeometryResult<T> {
    let fail = |what: &str, e: &dyn std::fmt::Display| {
        GeometryError::new(format!("{what} {}: {e}", path.display()))
    };
    let name = path.file_name().ok_or_else(|| {
        GeometryError::new(format!("output path has no file name: {}", path.display()))
    })?;
    let target =
        replace::output_target(path).map_err(|e| fail("cannot resolve the output path", &e))?;
    let existing = match std::fs::metadata(&target) {
        Ok(m) if !m.is_file() => {
            return Err(GeometryError::new(format!(
                "cannot write {}: it exists and is not a regular file",
                path.display()
            )));
        }
        Ok(m) => {
            // Opening for writing WITHOUT truncation changes nothing; it asks the OS whether
            // this user may write the file at all.
            std::fs::OpenOptions::new()
                .write(true)
                .open(&target)
                .map_err(|e| fail("cannot write", &e))?;
            Some(m)
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => return Err(fail("cannot write", &e)),
    };
    let dir = match target.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    let staging = || {
        let mut b = tempfile::Builder::new();
        b.prefix(".datum-write-");
        b
    };
    let (tmp, beside) = match staging().tempdir_in(dir) {
        Ok(t) => (t, true),
        Err(e) if existing.is_none() => return Err(fail("cannot create", &e)),
        // An existing file in a directory this user cannot write: staged elsewhere, then
        // overwritten in place (rule 5).
        Err(_) => (
            staging()
                .tempdir()
                .map_err(|e| fail("cannot create a temporary directory to write", &e))?,
            false,
        ),
    };
    let staged = tmp.path().join(name);
    let out = write(&staged)?;
    let committed = match &existing {
        None => std::fs::rename(&staged, &target)
            .map_err(|e| fail("cannot move the written file to", &e)),
        Some(meta) => {
            let renamed = beside
                && replace::grant_same_access(&staged, &target, meta).is_ok()
                && std::fs::rename(&staged, &target).is_ok();
            if renamed {
                Ok(())
            } else {
                replace::overwrite_in_place(&staged, &target)
                    .map_err(|e| fail("cannot overwrite", &e))
            }
        }
    };
    // The private directory (empty after a rename) is removed best effort: a failure there
    // does not make the written file wrong.
    let _ = tmp.close();
    committed.map(|()| out)
}

/// The pieces of `write_atomically`'s replace policy.
mod replace {
    use std::fs::{File, Metadata, OpenOptions};
    use std::io::{self, Read, Seek, SeekFrom, Write};
    use std::path::{Path, PathBuf};

    /// The longest symlink chain followed (Linux's own limit).
    const MAX_LINKS: usize = 40;

    /// The file a write to `path` lands on: `path`, or the end of its symlink chain — also
    /// when that end does not exist yet (a dangling link: the write creates it).
    pub(super) fn output_target(path: &Path) -> io::Result<PathBuf> {
        let mut at = path.to_path_buf();
        for _ in 0..MAX_LINKS {
            match std::fs::symlink_metadata(&at) {
                Ok(m) if m.file_type().is_symlink() => {
                    let to = std::fs::read_link(&at)?;
                    at = match at.parent() {
                        Some(dir) if to.is_relative() => dir.join(to),
                        _ => to,
                    };
                }
                Ok(_) => return Ok(at),
                Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(at),
                Err(e) => return Err(e),
            }
        }
        Err(io::Error::other(format!(
            "more than {MAX_LINKS} symbolic links in a chain"
        )))
    }

    /// Give the `staged` file exactly the access the existing `target` (`meta`) grants —
    /// owner, group, mode and every extended attribute (rule 4) — or say why it cannot be
    /// (then the caller overwrites `target` in place instead).
    #[cfg(target_os = "linux")]
    pub(super) fn grant_same_access(
        staged: &Path,
        target: &Path,
        meta: &Metadata,
    ) -> io::Result<()> {
        use std::os::unix::fs::{MetadataExt, PermissionsExt};
        if meta.nlink() != 1 {
            return Err(io::Error::other("it has other hard links"));
        }
        let access = |m: &Metadata| (m.uid(), m.gid(), m.mode() & 0o7777);
        let mine = std::fs::symlink_metadata(staged)?;
        if (mine.uid(), mine.gid()) != (meta.uid(), meta.gid()) {
            std::os::unix::fs::lchown(staged, Some(meta.uid()), Some(meta.gid()))?;
        }
        // After the owner (a chown clears the set-id bits), before the ACL (which sets the
        // group bits to its mask — the target's mode already shows its own).
        std::fs::set_permissions(
            staged,
            std::fs::Permissions::from_mode(meta.mode() & 0o7777),
        )?;
        xattr::mirror(target, staged)?;
        if access(&std::fs::symlink_metadata(staged)?) != access(meta) {
            return Err(io::Error::other("the owner or mode did not carry over"));
        }
        Ok(())
    }

    /// Off Linux an ACL may live outside the listable attributes: never renamed over.
    #[cfg(not(target_os = "linux"))]
    pub(super) fn grant_same_access(_: &Path, _: &Path, _: &Metadata) -> io::Result<()> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "the access of an existing file is carried over only on Linux",
        ))
    }

    /// Overwrite `target`'s own bytes with the `staged` file's (rule 5): the old bytes are
    /// read first, a longer file's room is reserved before the first byte changes, and a
    /// failed overwrite writes the old bytes back. The message says what state the file is
    /// left in.
    pub(super) fn overwrite_in_place(staged: &Path, target: &Path) -> Result<(), String> {
        let mut file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(target)
            .map_err(|e| {
                format!("cannot open it to overwrite it in place ({e}); it is unchanged")
            })?;
        let mut old = Vec::new();
        file.read_to_end(&mut old).map_err(|e| {
            format!(
                "cannot read its current bytes, kept to restore it should the overwrite fail \
                 ({e}); it is unchanged"
            )
        })?;
        let mut new = File::open(staged)
            .map_err(|e| format!("cannot read the written file back ({e}); it is unchanged"))?;
        let new_len = new
            .metadata()
            .map_err(|e| format!("cannot read the written file back ({e}); it is unchanged"))?
            .len();
        let old_len = old.len() as u64;
        if let Err(e) = reserve(&file, old_len, new_len) {
            let _ = file.set_len(old_len);
            return Err(format!(
                "no room for its new {new_len} bytes ({e}); it is unchanged"
            ));
        }
        let copied = (|| -> io::Result<()> {
            file.seek(SeekFrom::Start(0))?;
            let n = io::copy(&mut new, &mut file)?;
            if n != new_len {
                return Err(io::Error::other(format!("copied {n} of {new_len} bytes")));
            }
            file.set_len(new_len)?;
            file.sync_all()
        })();
        let Err(e) = copied else {
            return Ok(());
        };
        let restored = (|| -> io::Result<()> {
            file.seek(SeekFrom::Start(0))?;
            file.write_all(&old)?;
            file.set_len(old_len)?;
            file.sync_all()
        })();
        Err(match restored {
            Ok(()) => format!("the overwrite failed ({e}); its previous bytes were written back"),
            Err(r) => format!(
                "the overwrite failed ({e}) and writing its previous bytes back failed too ({r})"
            ),
        })
    }

    /// Reserve the disk space a file growing from `old_len` to `new_len` bytes needs, before
    /// any of its bytes change (only the new tail is allocated). A filesystem that cannot
    /// reserve ahead is not an error: the copy itself then finds out.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "freebsd"))]
    fn reserve(file: &File, old_len: u64, new_len: u64) -> io::Result<()> {
        use std::os::fd::AsRawFd;
        if new_len <= old_len {
            return Ok(());
        }
        let (Ok(at), Ok(len)) = (
            libc::off_t::try_from(old_len),
            libc::off_t::try_from(new_len - old_len),
        ) else {
            return Err(io::Error::other("the file is too large"));
        };
        // SAFETY: a plain syscall on a descriptor `file` owns for the whole call.
        match unsafe { libc::posix_fallocate(file.as_raw_fd(), at, len) } {
            0 => Ok(()),
            libc::EOPNOTSUPP | libc::EINVAL => Ok(()),
            e => Err(io::Error::from_raw_os_error(e)),
        }
    }

    #[cfg(not(any(target_os = "linux", target_os = "android", target_os = "freebsd")))]
    fn reserve(_: &File, _: u64, _: u64) -> io::Result<()> {
        Ok(())
    }

    /// Linux extended attributes, on paths that are not symlinks (the `l*` calls never
    /// follow one).
    #[cfg(target_os = "linux")]
    mod xattr {
        use std::ffi::{CStr, CString};
        use std::io;
        use std::os::unix::ffi::OsStrExt;
        use std::path::Path;

        fn c_path(p: &Path) -> io::Result<CString> {
            CString::new(p.as_os_str().as_bytes())
                .map_err(|_| io::Error::other("a path with a NUL byte"))
        }

        /// The xattr size protocol: ask for the size, then read into a buffer of it; a value
        /// that grew in between (ERANGE) is asked for again, a few times at most.
        fn read_sized(mut call: impl FnMut(*mut u8, usize) -> isize) -> io::Result<Vec<u8>> {
            for _ in 0..8 {
                let size = call(std::ptr::null_mut(), 0);
                if size < 0 {
                    return Err(io::Error::last_os_error());
                }
                let mut buf = vec![0u8; size as usize];
                if buf.is_empty() {
                    return Ok(buf);
                }
                let got = call(buf.as_mut_ptr(), buf.len());
                if got >= 0 {
                    buf.truncate(got as usize);
                    return Ok(buf);
                }
                let e = io::Error::last_os_error();
                if e.raw_os_error() != Some(libc::ERANGE) {
                    return Err(e);
                }
            }
            Err(io::Error::other("an extended attribute kept changing size"))
        }

        /// The attribute names this user can list on `p`, sorted (none where the filesystem
        /// has no attributes).
        fn names(p: &CStr) -> io::Result<Vec<CString>> {
            // SAFETY: `p` is NUL-terminated; `buf` is null with `len` 0, or `len` writable
            // bytes.
            let raw = match read_sized(|buf, len| unsafe {
                libc::llistxattr(p.as_ptr(), buf.cast(), len)
            }) {
                Ok(raw) => raw,
                Err(e) if e.raw_os_error() == Some(libc::ENOTSUP) => Vec::new(),
                Err(e) => return Err(e),
            };
            let mut out: Vec<CString> = raw
                .split(|b| *b == 0)
                .filter(|n| !n.is_empty())
                .filter_map(|n| CString::new(n).ok())
                .collect();
            out.sort();
            out.dedup();
            Ok(out)
        }

        fn value(p: &CStr, name: &CStr) -> io::Result<Vec<u8>> {
            // SAFETY: as in `names`; `name` is NUL-terminated.
            read_sized(|buf, len| unsafe {
                libc::lgetxattr(p.as_ptr(), name.as_ptr(), buf.cast(), len)
            })
        }

        /// Give `to` exactly `from`'s extended attributes: every one copied, every other one
        /// removed, then read back and compared.
        pub(super) fn mirror(from: &Path, to: &Path) -> io::Result<()> {
            let (from, to) = (c_path(from)?, c_path(to)?);
            let want = names(&from)?;
            for extra in names(&to)? {
                if want.binary_search(&extra).is_err() {
                    // SAFETY: both NUL-terminated.
                    if unsafe { libc::lremovexattr(to.as_ptr(), extra.as_ptr()) } != 0 {
                        return Err(io::Error::last_os_error());
                    }
                }
            }
            for name in &want {
                let v = value(&from, name)?;
                // SAFETY: both NUL-terminated; `v` holds `v.len()` readable bytes.
                if unsafe {
                    libc::lsetxattr(to.as_ptr(), name.as_ptr(), v.as_ptr().cast(), v.len(), 0)
                } != 0
                {
                    return Err(io::Error::last_os_error());
                }
            }
            if names(&to)? != want {
                return Err(io::Error::other(
                    "the extended attributes did not carry over",
                ));
            }
            for name in &want {
                if value(&to, name)? != value(&from, name)? {
                    return Err(io::Error::other("an extended attribute did not carry over"));
                }
            }
            Ok(())
        }
    }
}

/// A vertex of an exact outline and the edge that leaves it, as the shim's `outline_wire` reads it.
fn outline_record(at: (f64, f64), edge: Edge) -> [f64; 7] {
    let (kind, a, b) = match edge {
        Edge::Line => (0.0, (0.0, 0.0), (0.0, 0.0)),
        Edge::Arc { through } => (1.0, through, (0.0, 0.0)),
        Edge::Quad { control } => (2.0, control, (0.0, 0.0)),
        Edge::Cubic { first, second } => (3.0, first, second),
    };
    [at.0, at.1, kind, a.0, a.1, b.0, b.1]
}

impl GeometryBackend for OcctBackend {
    fn cylinder(&mut self, diameter: f64, height: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .cylinder(diameter, height)
            .map(Handle)
            .map_err(err)
    }

    fn cone(
        &mut self,
        base_diameter: f64,
        top_diameter: f64,
        height: f64,
    ) -> GeometryResult<Handle> {
        // The analytic cone is built on +Z then placed, exactly as `cylinder` is:
        // radii are the diameters halved.
        self.ctx
            .pin_mut()
            .cone(base_diameter / 2.0, top_diameter / 2.0, height)
            .map(Handle)
            .map_err(err)
    }

    fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        self.ctx.pin_mut().box3(dx, dy, dz).map(Handle).map_err(err)
    }

    fn revolve(&mut self, width: f64, height: f64, angle: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .revolve(width, height, angle)
            .map(Handle)
            .map_err(err)
    }

    fn sphere(&mut self, diameter: f64) -> GeometryResult<Handle> {
        self.ctx.pin_mut().sphere(diameter).map(Handle).map_err(err)
    }

    fn revolve_profile(
        &mut self,
        profile: Handle,
        axis: ProfileAxis,
        angle: f64,
    ) -> GeometryResult<Handle> {
        // The geometry-free rules first (the same text the stub reports); the shim
        // re-guards them and adds the geometric axis-crossing check.
        validate_revolve_profile(axis, angle)
            .map_err(|d| GeometryError::new(format!("revolve_profile: {d}")))?;
        let (ax, ay) = axis.point;
        let (dx, dy) = axis.dir;
        self.ctx
            .pin_mut()
            .revolve_profile(profile.0, ax, ay, dx, dy, angle)
            .map(Handle)
            .map_err(err)
    }

    fn gear_prism(
        &mut self,
        profile: &[(f64, f64)],
        height: f64,
        twist: f64,
    ) -> GeometryResult<Handle> {
        let mut flat = Vec::with_capacity(profile.len() * 2);
        for (x, y) in profile {
            flat.push(*x);
            flat.push(*y);
        }
        self.ctx
            .pin_mut()
            .gear_prism(&flat, height, twist)
            .map(Handle)
            .map_err(err)
    }

    fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.ctx.pin_mut().cut(a.0, b.0).map(Handle).map_err(err)
    }

    fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.ctx.pin_mut().fuse(a.0, b.0).map(Handle).map_err(err)
    }

    fn fuse_many(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        if parts.len() == 2 {
            return self.fuse(parts[0], parts[1]);
        }
        let idx: Vec<usize> = parts.iter().map(|h| h.0).collect();
        self.ctx.pin_mut().fuse_many(&idx).map(Handle).map_err(err)
    }

    fn intersect(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .intersect(a.0, b.0)
            .map(Handle)
            .map_err(err)
    }

    fn trim_surface(
        &mut self,
        surface: Handle,
        [u0, u1, v0, v1]: [f64; 4],
    ) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .trim_surface(surface.0, u0, u1, v0, v1)
            .map(Handle)
            .map_err(err)
    }

    fn mirror(&mut self, h: Handle, nx: f64, ny: f64, nz: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .mirror(h.0, nx, ny, nz)
            .map(Handle)
            .map_err(err)
    }

    fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        let out = self
            .ctx
            .pin_mut()
            .translate(h.0, dx, dy, dz)
            .map(Handle)
            .map_err(err)?;
        self.note_move(
            h,
            out,
            Some(datum_core::assembly::Transform::translation(dx, dy, dz)),
        );
        Ok(out)
    }

    fn rotate_z(&mut self, h: Handle, angle: f64) -> GeometryResult<Handle> {
        let out = self
            .ctx
            .pin_mut()
            .rotate_z(h.0, angle)
            .map(Handle)
            .map_err(err)?;
        self.note_move(
            h,
            out,
            datum_core::assembly::Transform::rotation(0.0, 0.0, 1.0, angle),
        );
        Ok(out)
    }

    fn locate(
        &mut self,
        h: Handle,
        axis: [f64; 3],
        angle: f64,
        trans: [f64; 3],
    ) -> GeometryResult<Handle> {
        let out = self
            .ctx
            .pin_mut()
            .locate(
                h.0, axis[0], axis[1], axis[2], angle, trans[0], trans[1], trans[2],
            )
            .map(Handle)
            .map_err(err)?;
        let rot = if angle != 0.0 {
            datum_core::assembly::Transform::rotation(axis[0], axis[1], axis[2], angle)
        } else {
            Some(datum_core::assembly::Transform::IDENTITY)
        };
        let t = rot.map(|r| {
            datum_core::assembly::Transform::translation(trans[0], trans[1], trans[2]).compose(&r)
        });
        self.note_move(h, out, t);
        Ok(out)
    }

    fn rotate(
        &mut self,
        h: Handle,
        ax: f64,
        ay: f64,
        az: f64,
        angle: f64,
    ) -> GeometryResult<Handle> {
        let out = self
            .ctx
            .pin_mut()
            .rotate(h.0, ax, ay, az, angle)
            .map(Handle)
            .map_err(err)?;
        self.note_move(
            h,
            out,
            datum_core::assembly::Transform::rotation(ax, ay, az, angle),
        );
        Ok(out)
    }

    fn fillet(&mut self, h: Handle, radius: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .fillet(h.0, radius)
            .map(Handle)
            .map_err(err)
    }

    fn chamfer(&mut self, h: Handle, distance: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .chamfer(h.0, distance)
            .map(Handle)
            .map_err(err)
    }

    fn profile(&mut self, polygon: &[(f64, f64)]) -> GeometryResult<Handle> {
        // Flatten the (x, y) polygon to the interleaved [x0, y0, x1, y1, …] the shim
        // takes (like gear_prism). The polygon is already deterministic (datum-core
        // computed it); the shim only builds the wire/face.
        let mut flat = Vec::with_capacity(polygon.len() * 2);
        for (x, y) in polygon {
            flat.push(*x);
            flat.push(*y);
        }
        self.ctx.pin_mut().profile(&flat).map(Handle).map_err(err)
    }

    fn surface_patch(&mut self, cols: usize, points: &[[f64; 3]]) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .surface_patch(cols, points.as_flattened())
            .map(Handle)
            .map_err(err)
    }

    fn profile_ellipse(&mut self, rx: f64, ry: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .profile_ellipse(rx, ry)
            .map(Handle)
            .map_err(err)
    }

    fn profile_spline(&mut self, points: &[(f64, f64)]) -> GeometryResult<Handle> {
        let flat: Vec<_> = points.iter().flat_map(|&(x, y)| [x, y]).collect();
        self.ctx
            .pin_mut()
            .profile_spline(&flat)
            .map(Handle)
            .map_err(err)
    }

    fn profile_outline(
        &mut self,
        outline: &[datum_core::geom::OutlinePoint],
    ) -> GeometryResult<Handle> {
        let records: Vec<f64> = outline
            .iter()
            .flat_map(|v| {
                let edge = v
                    .arc_through
                    .map_or(Edge::Line, |through| Edge::Arc { through });
                outline_record(v.at, edge)
            })
            .collect();
        self.ctx
            .pin_mut()
            .profile_outline(&records)
            .map(Handle)
            .map_err(err)
    }

    fn profile_area(&mut self, area: &datum_core::text::Area) -> GeometryResult<Handle> {
        let loops: Vec<usize> = area.loops().map(|l| l.vertices.len()).collect();
        let records: Vec<f64> = area
            .loops()
            .flat_map(|l| &l.vertices)
            .flat_map(|v| outline_record(v.at, v.edge))
            .collect();
        self.ctx
            .pin_mut()
            .profile_area(&records, &loops)
            .map(Handle)
            .map_err(err)
    }

    fn offset_profile(&mut self, face: Handle, distance: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .offset_profile(face.0, distance)
            .map(Handle)
            .map_err(err)
    }

    fn fillet_profile(
        &mut self,
        face: Handle,
        radius: f64,
        corners: &[(f64, f64, f64)],
    ) -> GeometryResult<Handle> {
        // Flatten (x, y, r) triples to the interleaved [x0, y0, r0, …] the shim takes.
        let mut flat = Vec::with_capacity(corners.len() * 3);
        for (x, y, r) in corners {
            flat.extend_from_slice(&[*x, *y, *r]);
        }
        self.ctx
            .pin_mut()
            .fillet_profile(face.0, radius, &flat)
            .map(Handle)
            .map_err(err)
    }

    fn extrude(&mut self, h: Handle, height: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .extrude(h.0, height)
            .map(Handle)
            .map_err(err)
    }

    fn prism_solid(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .prism_solid(h.0, dx, dy, dz)
            .map(Handle)
            .map_err(err)
    }

    fn swept_outline(
        &mut self,
        h: Handle,
        dx: f64,
        dy: f64,
        dz: f64,
        length: f64,
        clearance: f64,
    ) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .swept_outline(h.0, dx, dy, dz, length, clearance)
            .map(Handle)
            .map_err(err)
    }

    fn project_hlr(
        &mut self,
        h: Handle,
        dx: f64,
        dy: f64,
        dz: f64,
        ux: f64,
        uy: f64,
        uz: f64,
    ) -> GeometryResult<Vec<Segment2D>> {
        // The shim returns the projected edges as a flat [x1,y1,x2,y2,kind, …] buffer
        // in raw kernel order (kind 0.0 = Visible, else Hidden — the visible/hidden
        // edge sets concatenated). The projector is oriented by the page-UP `(ux,uy,uz)`
        // so views are consistently oriented. Reassemble it into Segment2Ds, then run it
        // through `canonicalize_segments` (quantize + orient a<=b + total-order sort +
        // dedup, visible-wins) — the single ordering authority, so the same solid yields
        // the same Vec (and hence a byte-identical SVG) on a fixed platform.
        let flat = self
            .ctx
            .pin_mut()
            .project_hlr(h.0, dx, dy, dz, ux, uy, uz)
            .map_err(err)?;
        drawing_segments(&flat)
    }

    fn project_hlr_bodies(
        &mut self,
        bodies: &[Handle],
        lines: &[[[f64; 3]; 2]],
        [dx, dy, dz]: [f64; 3],
        [ux, uy, uz]: [f64; 3],
    ) -> GeometryResult<BodyDrawing> {
        let handles: Vec<usize> = bodies.iter().map(|h| h.0).collect();
        let ends: Vec<f64> = lines.iter().flatten().flatten().copied().collect();
        let flat = self
            .ctx
            .pin_mut()
            .project_hlr_bodies(&handles, &ends, dx, dy, dz, ux, uy, uz)
            .map_err(err)?;
        let mut rest = flat.as_slice();
        let mut next = || {
            let (count, tail) = rest.split_first()?;
            let (own, tail) = tail.split_at_checked(*count as usize)?;
            rest = tail;
            Some(own)
        };
        let malformed = || GeometryError::new("project_hlr_bodies: malformed segment buffer");
        let mut out = BodyDrawing::default();
        for _ in bodies {
            let own = next().ok_or_else(malformed)?;
            out.bodies.push(drawing_segments(own)?);
        }
        if !lines.is_empty() {
            out.lines = drawing_segments(next().ok_or_else(malformed)?)?;
        }
        Ok(out)
    }

    /// Offscreen SHADED RENDER of solid `h` along the view direction `(dx, dy, dz)`
    /// with page-up `(ux, uy, uz)`, into a `w` x `hgt` RGB raster — the `--color` path
    /// of `datum draw`. Returns `w * hgt * 3` bytes (row-major, top-down, R,G,B per
    /// pixel) from OCCT's real GL renderer, so holes / shading / hidden-surface removal
    /// are all correct in one pass (replacing the broken painter's-fill `project_faces`).
    ///
    /// Determinism caveat: a GPU render is per-machine reproducible, NOT byte-identical
    /// across drivers/platforms — the SAME category the OCCT measurements already accept
    /// (callers assert structure, never cross-platform bytes).
    // handle + view dir (3) + page-up (3) + raster size (2): the M11 view-orientation
    // contract, not accidental bloat — the same reason the ffi bridge module is allowed.
    #[allow(clippy::too_many_arguments)]
    fn render_shaded(
        &mut self,
        h: Handle,
        dx: f64,
        dy: f64,
        dz: f64,
        ux: f64,
        uy: f64,
        uz: f64,
        w: u32,
        hgt: u32,
    ) -> GeometryResult<Vec<u8>> {
        // Where OCCT's GL driver is GLX: `DISPLAY`, else this process's private Xvfb. Where
        // it is not (macOS), no X server is asked for at all.
        let display = display::for_render().map_err(GeometryError::new)?;
        let rgb = self
            .ctx
            .pin_mut()
            .render_shaded(
                h.0,
                dx,
                dy,
                dz,
                ux,
                uy,
                uz,
                w as usize,
                hgt as usize,
                &display,
            )
            .map_err(err)?;
        // The shim contract is exactly w*hgt*3 RGB bytes; a short/over buffer is a bug,
        // surfaced as a clean Err (never a silently-malformed raster downstream).
        let expected = (w as usize) * (hgt as usize) * 3;
        if rgb.len() != expected {
            return Err(GeometryError::new(format!(
                "render_shaded: expected {expected} RGB bytes for {w}x{hgt}, got {}",
                rgb.len()
            )));
        }
        Ok(rgb)
    }

    fn offset_shape(&mut self, h: Handle, dist: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .offset_shape(h.0, dist)
            .map(Handle)
            .map_err(err)
    }

    fn shell(
        &mut self,
        h: Handle,
        open_faces: &[FaceKey],
        thickness: f64,
    ) -> GeometryResult<Handle> {
        // Flatten each resolved face key to [px, py, pz, nx, ny, nz] — the centroid
        // (the backend matches the kernel face nearest to it) plus the outward normal
        // (a disambiguator). The SELECTION was already done deterministically by the
        // lowerer (datum-core); the shim only locates each key's face and removes it.
        let mut flat = Vec::with_capacity(open_faces.len() * 6);
        for k in open_faces {
            flat.push(k.point.0);
            flat.push(k.point.1);
            flat.push(k.point.2);
            flat.push(k.normal.0);
            flat.push(k.normal.1);
            flat.push(k.normal.2);
        }
        self.ctx
            .pin_mut()
            .shell(h.0, &flat, thickness)
            .map(Handle)
            .map_err(err)
    }

    fn fillet_edges(
        &mut self,
        h: Handle,
        edges: &[EdgeKey],
        radius: f64,
    ) -> GeometryResult<Handle> {
        // Flatten each resolved edge key to [px, py, pz, length] — the midpoint (the
        // backend matches the kernel edge nearest to it) plus the length. The
        // SELECTION was already done deterministically by the lowerer (datum-core);
        // the shim only locates each key's edge and adds it to the fillet.
        let mut flat = Vec::with_capacity(edges.len() * 4);
        for k in edges {
            flat.push(k.point.0);
            flat.push(k.point.1);
            flat.push(k.point.2);
            flat.push(k.length);
        }
        self.ctx
            .pin_mut()
            .fillet_edges(h.0, &flat, radius)
            .map(Handle)
            .map_err(err)
    }

    fn chamfer_edges(
        &mut self,
        h: Handle,
        edges: &[EdgeKey],
        distance: f64,
    ) -> GeometryResult<Handle> {
        let mut flat = Vec::with_capacity(edges.len() * 4);
        for k in edges {
            flat.push(k.point.0);
            flat.push(k.point.1);
            flat.push(k.point.2);
            flat.push(k.length);
        }
        self.ctx
            .pin_mut()
            .chamfer_edges(h.0, &flat, distance)
            .map(Handle)
            .map_err(err)
    }

    fn fillet_in(&mut self, h: Handle, region: Handle, radius: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .round_in(h.0, region.0, radius, false)
            .map(Handle)
            .map_err(|e| coded_err(e, &["E0483"]))
    }

    fn chamfer_in(&mut self, h: Handle, region: Handle, distance: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .round_in(h.0, region.0, distance, true)
            .map(Handle)
            .map_err(|e| coded_err(e, &["E0483"]))
    }

    fn section(
        &mut self,
        h: Handle,
        axis: usize,
        offset: f64,
        keep_above: bool,
    ) -> GeometryResult<SectionCut> {
        let mut flat: Vec<f64> = Vec::new();
        let remainder = self
            .ctx
            .pin_mut()
            .section(h.0, axis, offset, keep_above, &mut flat)
            .map_err(|e| coded_err(e, &["E0484"]))?;
        if !flat.len().is_multiple_of(7) {
            return Err(GeometryError::new("section: malformed cut-face buffer"));
        }
        // Regroup the flat [face_idx, a.xyz, b.xyz] records per face. The shim emits faces
        // in increasing index order, so a face index change starts the next group.
        let mut faces: Vec<Vec<[[f64; 3]; 2]>> = Vec::new();
        let mut current: Option<f64> = None;
        for c in flat.as_chunks::<7>().0 {
            if current != Some(c[0]) {
                faces.push(Vec::new());
                current = Some(c[0]);
            }
            if let Some(face) = faces.last_mut() {
                face.push([[c[1], c[2], c[3]], [c[4], c[5], c[6]]]);
            }
        }
        Ok(SectionCut {
            remainder: Handle(remainder),
            faces,
        })
    }

    fn section_plane_on_face(
        &mut self,
        h: Handle,
        axis: usize,
        offset: f64,
    ) -> GeometryResult<bool> {
        self.ctx
            .pin_mut()
            .section_plane_on_face(h.0, axis, offset)
            .map_err(err)
    }

    fn sweep(&mut self, h: Handle, path: &PathSpec) -> GeometryResult<Handle> {
        // Pass the EXACT spine parameters the lowerer resolved: an arc (kind 0) builds
        // a true circular-arc edge from `radius`/`angle`; a helix (kind 1) builds an
        // exact helix from `radius`/`pitch`/`turns` and sweeps the profile as its axial
        // section. Both are fully determined by datum-core (no kernel-order freedom); the
        // shim only builds the precise curve and runs the kernel sweep.
        let (kind, radius, angle, pitch, turns) = match path.kind {
            PathSpecKind::Arc { radius, angle } => (0usize, radius, angle, 0.0, 0.0),
            PathSpecKind::Helix {
                radius,
                pitch,
                turns,
            } => (1usize, radius, 0.0, pitch, turns),
        };
        let mut flat = Vec::with_capacity(path.points.len() * 3);
        for (x, y, z) in &path.points {
            flat.push(*x);
            flat.push(*y);
            flat.push(*z);
        }
        self.ctx
            .pin_mut()
            .sweep(h.0, kind, radius, angle, pitch, turns, &flat)
            .map(Handle)
            .map_err(err)
    }

    fn sweep_point_path(
        &mut self,
        profile: Handle,
        path: &PointPathSpec,
    ) -> GeometryResult<Handle> {
        self.point_sweep(&[profile], path)
    }

    fn sweep_point_path_range(
        &mut self,
        profile: Handle,
        path: &PointPathSpec,
        u_from: f64,
        u_to: f64,
    ) -> GeometryResult<Handle> {
        if !(u_from.is_finite() && u_to.is_finite() && u_to > u_from) {
            return Err(GeometryError::new(
                "sweep_point_path: the stretch to sweep is empty or not finite",
            ));
        }
        self.point_sweep_range(&[profile], path, u_from, u_to)
    }

    fn sweep_segment_path(
        &mut self,
        profile: Handle,
        path: &SegmentSweepSpec,
    ) -> GeometryResult<Handle> {
        if let Some(why) = path.defect() {
            return Err(GeometryError::new(format!("sweep_segment_path: {why}")));
        }
        let joints: Vec<f64> = path
            .joints
            .iter()
            .flat_map(|f| [f.origin, f.x, f.z])
            .flatten()
            .collect();
        let mut kinds = Vec::with_capacity(path.pieces.len());
        let mut data = Vec::new();
        for piece in &path.pieces {
            match piece {
                SweepPiece::Line => kinds.push(0),
                SweepPiece::Arc {
                    centre,
                    axis,
                    angle,
                } => {
                    kinds.push(1);
                    data.extend(centre.iter().chain(axis).chain([angle]));
                }
                SweepPiece::Spline {
                    points,
                    params,
                    tangents,
                    from,
                    to,
                } => {
                    kinds.push(2);
                    data.extend([points.len() as f64, *from, *to]);
                    data.extend(tangents.iter().flatten());
                    for (u, p) in params.iter().zip(points) {
                        data.push(*u);
                        data.extend(p);
                    }
                }
            }
        }
        self.ctx
            .pin_mut()
            .sweep_segment_path(profile.0, &joints, &kinds, &data)
            .map(Handle)
            .map_err(err)
    }

    fn analytic_sweep_sections(
        &mut self,
        faces: &[Handle],
        path: &PathSpecKind,
    ) -> GeometryResult<Handle> {
        let ids: Vec<_> = faces.iter().map(|h| h.0).collect();
        let (r, angle, pitch) = match *path {
            PathSpecKind::Arc { radius, angle } => (radius, angle, 0.0),
            PathSpecKind::Helix {
                radius,
                pitch,
                turns,
            } => (radius, turns * std::f64::consts::TAU, pitch),
        };
        self.ctx
            .pin_mut()
            .analytic_sweep_sections(&ids, r, angle, pitch)
            .map(Handle)
            .map_err(err)
    }

    fn sweep_sections(
        &mut self,
        profiles: &[Handle],
        path: &PointPathSpec,
    ) -> GeometryResult<Handle> {
        if profiles.len() != path.points.len()
            || profiles.len() > datum_core::geom::MAX_PROFILE_SECTIONS
        {
            return Err(GeometryError::new("one section per point is required"));
        }
        self.point_sweep(profiles, path)
    }

    fn sample_point_path_spine(
        &mut self,
        path: &PointPathSpec,
        params: &[f64],
    ) -> GeometryResult<Vec<SpineSample>> {
        validate_point_path(path)
            .map_err(|d| GeometryError::new(format!("sample_point_path_spine: {d}")))?;
        let flat: Vec<f64> = path
            .points
            .iter()
            .flat_map(|&(x, y, z)| [x, y, z])
            .collect();
        let raw = self
            .ctx
            .sample_point_path_spine(&flat, path.closed, params)
            .map_err(err)?;
        Ok(raw
            .as_chunks::<6>()
            .0
            .iter()
            .map(|c| SpineSample {
                point: [c[0], c[1], c[2]],
                derivative: [c[3], c[4], c[5]],
            })
            .collect())
    }

    fn classify_points(
        &mut self,
        region: Handle,
        points: &[[f64; 3]],
        tolerance: f64,
    ) -> GeometryResult<Vec<PointClass>> {
        let flat: Vec<f64> = points.iter().flatten().copied().collect();
        let codes = self
            .ctx
            .pin_mut()
            .classify_points(region.0, &flat, tolerance)
            .map_err(err)?;
        if codes.len() != points.len() {
            return Err(GeometryError::new(format!(
                "classify_points: {} classifications for {} points",
                codes.len(),
                points.len()
            )));
        }
        codes
            .into_iter()
            .map(|c| match c {
                0 => Ok(PointClass::Outside),
                1 => Ok(PointClass::OnBoundary),
                2 => Ok(PointClass::Inside),
                other => Err(GeometryError::new(format!(
                    "classify_points: unknown classification code {other}"
                ))),
            })
            .collect()
    }

    fn faces_in_region(&mut self, h: Handle, region: Handle) -> GeometryResult<Vec<RegionFace>> {
        let mut flat: Vec<f64> = Vec::new();
        self.ctx
            .pin_mut()
            .faces_in_region(h.0, region.0, &mut flat)
            .map_err(err)?;
        if !flat.len().is_multiple_of(6) {
            return Err(GeometryError::new("faces_in_region: malformed face buffer"));
        }
        flat.as_chunks::<6>()
            .0
            .iter()
            .map(|&[index, x, y, z, area, error]| {
                Ok(RegionFace {
                    index: index as usize,
                    centroid: [x, y, z],
                    area: fem::known_area("faces_in_region", area, error)?,
                })
            })
            .collect()
    }

    fn structural(&mut self, case: &FemCase) -> GeometryResult<FemOutcome> {
        fem::structural(self, case)
    }

    fn structural_leaf(
        &mut self,
        case: &FemCase,
        gauge: datum_core::geom::FemLeafGauge,
    ) -> GeometryResult<datum_core::geom::FemLeafRun> {
        fem::structural_leaf(self, case, gauge)
    }

    fn structural_assembly(
        &mut self,
        case: &datum_core::geom::FemAssemblyCase,
    ) -> GeometryResult<FemOutcome> {
        fem::structural_assembly(self, case)
    }

    fn arena_mark(&self) -> ArenaMark {
        ArenaMark {
            len: self.ctx.arena_len(),
            epoch: self.ctx.arena_epoch(),
        }
    }

    fn arena_truncate(&mut self, mark: ArenaMark) -> GeometryResult<()> {
        self.ctx
            .pin_mut()
            .arena_truncate(mark.len, mark.epoch)
            .map_err(err)?;
        // Released slots: their meshes go too (a reused slot has a new generation, so a
        // stale entry could never be hit — this only frees the memory).
        self.meshes.retain(|&h, _| (h & 0xFFFF_FFFF) < mark.len);
        self.moves.retain(|&h, _| (h & 0xFFFF_FFFF) < mark.len);
        self.solid_meshes
            .retain(|&h, _| (h & 0xFFFF_FFFF) < mark.len);
        self.coarse_meshes
            .retain(|&h, _| (h & 0xFFFF_FFFF) < mark.len);
        self.origins.release(|h| (h.0 & 0xFFFF_FFFF) < mark.len);
        Ok(())
    }

    fn lowering_memo(&mut self) -> Option<&mut datum_core::geom::LoweringMemo> {
        Some(&mut self.lowering)
    }

    fn arena_mark_live(&self, mark: ArenaMark) -> bool {
        self.ctx.arena_mark_live(mark.len, mark.epoch)
    }

    fn lowering_fork(&self) -> Option<datum_core::geom::LoweringFork<Self>> {
        if !self.parallel_lowering {
            return None;
        }
        // A worker is configured like this backend: its geometry memo, its persistent cache
        // (directory, size cap, store threshold). Nothing else carries over.
        let (dir, max_bytes) = self.geom_cache.settings();
        let min_build = self.geom_cache_min_build;
        let memo = self.memo.enabled();
        Some(Box::new(move || {
            let mut worker = OcctBackend::new();
            worker.geom_cache =
                geom_cache::GeomCache::new(dir.clone(), max_bytes, &ffi::occt_version());
            worker.geom_cache_min_build = min_build;
            worker.memo.set_enabled(memo);
            worker
        }))
    }

    fn arena_export(
        &mut self,
        mark: ArenaMark,
    ) -> GeometryResult<(datum_core::geom::ArenaBundle, Vec<Handle>)> {
        let mut handles: Vec<usize> = Vec::new();
        let bundle = self
            .ctx
            .pin_mut()
            .arena_export(mark.len, mark.epoch, &mut handles)
            .map_err(err)?;
        // The released slots' meshes go too, as on `arena_truncate`.
        self.meshes.retain(|&h, _| (h & 0xFFFF_FFFF) < mark.len);
        self.moves.retain(|&h, _| (h & 0xFFFF_FFFF) < mark.len);
        self.solid_meshes
            .retain(|&h, _| (h & 0xFFFF_FFFF) < mark.len);
        self.coarse_meshes
            .retain(|&h, _| (h & 0xFFFF_FFFF) < mark.len);
        let handles: Vec<Handle> = handles.into_iter().map(Handle).collect();
        let origins = self.origins.take(&handles);
        Ok((
            datum_core::geom::ArenaBundle(Box::new(SendBundle(bundle, origins))),
            handles,
        ))
    }

    fn arena_import(
        &mut self,
        bundle: datum_core::geom::ArenaBundle,
    ) -> GeometryResult<Vec<Handle>> {
        let bundle = bundle.0.downcast::<SendBundle>().map_err(|_| {
            GeometryError::new("arena_import: the shapes come from another kind of backend")
        })?;
        let SendBundle(shapes, origins) = *bundle;
        let handles = self.ctx.pin_mut().arena_import(shapes).map_err(err)?;
        let handles: Vec<Handle> = handles.into_iter().map(Handle).collect();
        self.origins.put(origins, &handles);
        Ok(handles)
    }

    fn collision_mesh(&mut self, h: Handle) -> Option<datum_core::collide::MeshInstance> {
        if let Some(e) = self.meshes.get(&h.0) {
            return e.clone();
        }
        let built = self.obtain_meshes(&[h], MeshOf::Shape, 1).pop().flatten();
        self.meshes.insert(h.0, built.clone());
        built
    }

    fn coarse_mesh(&mut self, h: Handle) -> Option<datum_core::collide::MeshInstance> {
        self.collision_mesh(h).or_else(|| {
            let ctx = &self.ctx;
            let known = self.coarse_meshes.entry(h.0).or_insert_with(|| {
                let any = (MESH_LADDER[0], f64::INFINITY);
                Self::build_mesh_within(ctx, h, MeshOf::Shape, any).mesh()
            });
            known.clone()
        })
    }

    fn solids_collision_mesh(&mut self, h: Handle) -> Option<datum_core::collide::SolidsMesh> {
        if let Some(e) = self.solid_meshes.get(&h.0) {
            return e.clone();
        }
        // (Its meshings are counted in the profile as every collision mesh's are.)
        let built = self.build_solids_collision_mesh(h);
        self.solid_meshes.insert(h.0, built.clone());
        built
    }

    fn collision_meshes(
        &mut self,
        hs: &[Handle],
    ) -> Vec<Option<datum_core::collide::MeshInstance>> {
        // The handles not meshed yet, once each: meshed all at once.
        let mut todo: Vec<Handle> = Vec::new();
        let mut seen = std::collections::BTreeSet::new();
        for &h in hs {
            if !self.meshes.contains_key(&h.0) && seen.insert(h.0) {
                todo.push(h);
            }
        }
        if !todo.is_empty() {
            let built = self.obtain_meshes(&todo, MeshOf::Shape, rayon::current_num_threads());
            for (h, b) in todo.iter().zip(built) {
                self.meshes.insert(h.0, b);
            }
        }
        hs.iter()
            .map(|h| self.meshes.get(&h.0).cloned().flatten())
            .collect()
    }

    fn arena_len(&self) -> Option<usize> {
        Some(self.ctx.arena_len())
    }

    fn geom_memo(&mut self) -> Option<&mut GeomMemo> {
        Some(&mut self.memo)
    }

    fn face_history(&mut self, h: Handle) -> FaceHistory {
        let (mut operands, mut faces) = (Vec::new(), Vec::new());
        let Ok(kind) = self.ctx.face_history(h.0, &mut operands, &mut faces) else {
            return FaceHistory::Unknown;
        };
        // `FaceHist::Kind` in shim.h (a `Shared` one is answered as a table).
        match (kind, operands.as_slice()) {
            (1, _) => FaceHistory::New,
            (2, &[of]) => FaceHistory::Same(Handle(of)),
            (4, _) => FaceHistory::From {
                operands: operands.into_iter().map(Handle).collect(),
                faces: faces
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|&[operand, face]| (operand != u32::MAX).then_some((operand, face)))
                    .collect(),
            },
            _ => FaceHistory::Unknown,
        }
    }

    fn face_count(&mut self, h: Handle) -> GeometryResult<usize> {
        self.ctx.face_total(h.0).map_err(err)
    }

    fn origin_store(&mut self) -> Option<&mut OriginStore> {
        Some(&mut self.origins)
    }

    fn memo_keep(&mut self, h: Handle) -> GeometryResult<MemoSlot> {
        let slot = self
            .ctx
            .pin_mut()
            .memo_keep(h.0)
            .map(MemoSlot)
            .map_err(err)?;
        self.origins.keep(slot, h);
        Ok(slot)
    }

    fn geom_cache_enabled(&self) -> bool {
        self.geom_cache.enabled()
    }

    fn geom_cache_min_build(&self) -> std::time::Duration {
        self.geom_cache_min_build
    }

    fn geom_cache_load(&mut self, key: &GeomDigest) -> Option<Handle> {
        let mut entry = self.geom_cache.load_shape(key)?;
        let loaded = geom_cache::unpack_shape(&entry.payload).and_then(|(brep, origins)| {
            // The first time an entry is read, the shape has to write the same bytes again.
            let h = (self.ctx.pin_mut())
                .brep_load(brep, !entry.exact())
                .ok()
                .map(Handle)?;
            if let Some(table) = OriginTable::from_bytes(origins) {
                self.give_origins(h, std::sync::Arc::new(table));
            }
            Some(h)
        });
        match loaded {
            Some(_) => entry.found_exact(),
            None => self.geom_cache.unread(entry.payload.len()),
        }
        loaded
    }

    fn geom_cache_contains(&self, key: &GeomDigest) -> bool {
        self.geom_cache.contains(key)
    }

    fn compound_children(&mut self, h: Handle) -> GeometryResult<Vec<Handle>> {
        let v = self.ctx.pin_mut().compound_children(h.0).map_err(err)?;
        Ok(v.into_iter().map(Handle).collect())
    }

    fn geom_cache_store(&mut self, key: &GeomDigest, h: Handle) {
        // Whether the shape reads back EXACTLY shows when it is read for the first time
        // (`geom_cache_load`): most of what a changed value builds never is. The bytes hold no
        // triangles, so a shape that carries some (a STEP file can bring them) is not stored.
        if self.ctx.has_mesh(h.0).unwrap_or(true) {
            return;
        }
        if let Ok(bytes) = self.ctx.brep_write(h.0) {
            let origins = self.origins.current(h).map(|table| table.to_bytes());
            let entry = geom_cache::pack_shape(&bytes, &origins.unwrap_or_default());
            self.geom_cache.store_unread(key, &entry);
        }
    }

    fn memo_instance(&mut self, slot: MemoSlot) -> GeometryResult<Handle> {
        let h = self
            .ctx
            .pin_mut()
            .memo_instance(slot.0)
            .map(Handle)
            .map_err(err)?;
        if let Some(table) = self.origins.kept(slot) {
            self.give_origins(h, table);
        }
        Ok(h)
    }

    fn loft(&mut self, sections: &[Handle]) -> GeometryResult<Handle> {
        // The sections are already PLACED at their heights by datum-core; the shim
        // only blends them. Pass the section handles through.
        let idx: Vec<usize> = sections.iter().map(|h| h.0).collect();
        self.ctx
            .pin_mut()
            .loft(&idx, false)
            .map(Handle)
            .map_err(err)
    }

    fn stitch(&mut self, faces: &[Handle]) -> GeometryResult<Handle> {
        let ids: Vec<_> = faces.iter().map(|h| h.0).collect();
        self.ctx.pin_mut().stitch(&ids).map(Handle).map_err(err)
    }

    fn thicken(&mut self, face: Handle, distance: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .thicken(face.0, distance)
            .map(Handle)
            .map_err(err)
    }

    fn loft_placed(&mut self, sections: &[Handle]) -> GeometryResult<Handle> {
        let idx: Vec<_> = sections.iter().map(|h| h.0).collect();
        self.ctx.pin_mut().loft(&idx, true).map(Handle).map_err(err)
    }

    fn write_step_named(
        &mut self,
        h: Handle,
        tree: &datum_core::step_names::NamedNode,
        path: &Path,
    ) -> GeometryResult<()> {
        let (names, counts) = tree.preorder();
        // A name never holds a newline (identifiers), but a stray one must not shift
        // the list: it would only mis-name, never mis-place — replace it anyway.
        let names: Vec<String> = names.into_iter().map(|n| n.replace('\n', " ")).collect();
        path.to_str()
            .ok_or_else(|| GeometryError::new("STEP path is not valid UTF-8"))?;
        self.write_whole_step(&[h.0], &[], path, |ctx, staged| {
            ctx.write_step_named(h.0, &counts, &names.join("\n"), path_str(staged)?)
                .map_err(err)
        })
    }

    fn interference_within(&mut self, h: Handle) -> GeometryResult<Vec<SolidOverlap>> {
        let flat = self.ctx.pin_mut().interference_within(h.0).map_err(err)?;
        decode_overlaps(&flat, Vec::new())
    }

    fn volume_overlaps(&mut self, h: Handle) -> GeometryResult<Vec<SolidOverlap>> {
        let mut unknown = Vec::new();
        let flat = self.ctx.volume_overlaps(h.0, &mut unknown).map_err(err)?;
        decode_overlaps(&flat, unknown)
    }

    fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        let idx: Vec<usize> = parts.iter().map(|h| h.0).collect();
        self.ctx.pin_mut().compound(&idx).map(Handle).map_err(err)
    }

    fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.ctx.pin_mut().distance(a.0, b.0).map_err(err)
    }

    fn separation(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.ctx.pin_mut().separation(a.0, b.0).map_err(err)
    }

    fn separation_exceeds(&mut self, a: Handle, b: Handle, eps: f64) -> GeometryResult<bool> {
        self.ctx
            .pin_mut()
            .separation_exceeds(a.0, b.0, eps)
            .map_err(err)
    }

    fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.ctx.common_volume(a.0, b.0).map_err(err)
    }

    fn pair_queries_until(
        &mut self,
        queries: &[datum_core::geom::PairQuery],
        stop: &(dyn Fn(&datum_core::geom::PairAnswer) -> bool + Sync),
    ) -> Vec<Option<datum_core::geom::PairAnswer>> {
        pair_batch::answer_until(&mut self.ctx, queries, stop)
    }

    fn measure_chains(
        &mut self,
        chains: &[Vec<datum_core::geom::MeasureJob>],
        stop: &(dyn Fn(&datum_core::geom::MeasureAnswer) -> bool + Sync),
    ) -> Vec<Vec<datum_core::geom::MeasureAnswer>> {
        measure_batch::answer_chains(&mut self.ctx, chains, stop)
    }

    fn exact_pairs(
        &mut self,
        pairs: &[(Handle, Handle, bool)],
        eps: f64,
    ) -> Vec<datum_core::geom::ExactPair> {
        // As many threads as the process's parallel work uses (`RAYON_NUM_THREADS`): the
        // results do not depend on it.
        self.exact_pairs_on(pairs, eps, rayon::current_num_threads())
    }

    fn booleans(
        &mut self,
        jobs: &[(datum_core::geom::BooleanOp, Handle, Handle)],
    ) -> Vec<GeometryResult<Handle>> {
        // As many threads as the process's parallel work uses (`RAYON_NUM_THREADS`): the
        // results do not depend on it.
        self.booleans_on(jobs, rayon::current_num_threads())
    }

    fn cut_measures(
        &mut self,
        pairs: &[(Handle, Handle)],
    ) -> Vec<GeometryResult<datum_core::geom::VolumeArea>> {
        // As many threads as the process's parallel work uses (`RAYON_NUM_THREADS`): the
        // results do not depend on it.
        self.cut_measures_on(pairs, rayon::current_num_threads())
    }

    fn shape_measures(&mut self, shapes: &[Handle]) -> Vec<datum_core::geom::VolumeArea> {
        self.shape_measures_on(shapes, rayon::current_num_threads())
    }

    fn valid_single_solid(&mut self, body: Handle) -> GeometryResult<bool> {
        self.ctx.pin_mut().valid_single_solid(body.0).map_err(err)
    }

    fn planar_bearing(
        &mut self,
        coil: Handle,
        seat: Handle,
        center: [f64; 3],
        coil_outward: [f64; 3],
        seat_inward: [f64; 3],
        tolerance: f64,
    ) -> GeometryResult<Option<(f64, Handle, f64)>> {
        let [x, y, z] = center;
        let [nx, ny, nz] = coil_outward;
        let [sx, sy, sz] = seat_inward;
        let mut area = 0.0;
        let mut offset = 0.0;
        let h = self
            .ctx
            .pin_mut()
            .planar_bearing(
                coil.0,
                seat.0,
                &[x, y, z, nx, ny, nz, sx, sy, sz],
                tolerance,
                &mut area,
                &mut offset,
            )
            .map_err(err)?;
        Ok((area > 0.0).then_some((area, Handle(h), offset)))
    }

    fn cylindrical_spans(
        &mut self,
        member: Handle,
        nominal_radius: f64,
        bore: bool,
    ) -> GeometryResult<Vec<datum_core::geom::CylindricalSpan>> {
        let spans = self
            .ctx
            .cylindrical_spans(member.0, nominal_radius, bore)
            .map_err(err)?;
        decode_spans(&spans)
    }

    fn conical_spans(
        &mut self,
        member: Handle,
        nominal_radius: f64,
        bore: bool,
    ) -> GeometryResult<Vec<datum_core::geom::ConicalSpan>> {
        let spans = self
            .ctx
            .conical_spans(member.0, nominal_radius, bore)
            .map_err(err)?;
        decode_cones(&spans)
    }

    fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
        self.ctx.volume(h.0).map_err(err)
    }

    fn construct(
        &mut self,
        op: datum_core::geom::BooleanOp,
        parts: &[Handle],
    ) -> GeometryResult<Handle> {
        let parts: Vec<usize> = parts.iter().map(|h| h.0).collect();
        self.ctx
            .pin_mut()
            .construct(boolean_code(op), &parts)
            .map(Handle)
            .map_err(err)
    }

    fn volume_bounds(&mut self, h: Handle) -> Option<(f64, f64)> {
        match self.ctx.volume_bounds(h.0).ok()?.as_slice() {
            &[low, high] => Some((low, high)),
            _ => None,
        }
    }

    fn has_open_surface(&mut self, h: Handle) -> GeometryResult<bool> {
        self.ctx.open_surface(h.0).map_err(err)
    }

    fn volume_error(&mut self, h: Handle) -> GeometryResult<f64> {
        self.ctx.volume_error(h.0).map_err(err)
    }

    fn volume_adds_up(&mut self, h: Handle) -> GeometryResult<()> {
        self.ctx.volume_adds_up(h.0).map_err(err)
    }

    fn surface_area(&mut self, h: Handle) -> GeometryResult<f64> {
        self.ctx.pin_mut().surface_area(h.0).map_err(err)
    }

    fn connected_pieces(&mut self, h: Handle) -> GeometryResult<usize> {
        self.ctx.pin_mut().connected_pieces(h.0).map_err(err)
    }

    fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
        self.ctx
            .pin_mut()
            .bounding_extent(h.0, dx, dy, dz)
            .map_err(err)
    }

    fn import_step(&mut self, path: &Path) -> GeometryResult<(Handle, String)> {
        // The kernel reads these very bytes, so the hash is that of what was built.
        let bytes = read_import(path)?;
        let h = self
            .ctx
            .pin_mut()
            .import_step(path_str(path)?, &bytes)
            .map_err(err)?;
        Ok((Handle(h), datum_core::geom::fnv1a_hex(&bytes)))
    }

    fn import_step_product(
        &mut self,
        path: &Path,
        product: &str,
    ) -> GeometryResult<(Handle, String)> {
        self.import_step_product_among(path, product, &[])
    }

    fn import_step_product_among(
        &mut self,
        path: &Path,
        product: &str,
        others: &[String],
    ) -> GeometryResult<(Handle, String)> {
        let p = path_str(path)?;
        // Cache exact product B-reps from self-contained STEP files. Read one
        // bounded snapshot so the key and OCCT transfer see the same bytes,
        // even if the supplier replaces the file during the export.
        const MAX_SNAPSHOT: u64 = 64 * 1024 * 1024;
        let snapshot = if self.geom_cache_enabled() {
            use std::io::Read;
            std::fs::File::open(path).ok().and_then(|f| {
                if f.metadata().ok()?.len() > MAX_SNAPSHOT {
                    return None;
                }
                let mut bytes = Vec::new();
                f.take(MAX_SNAPSHOT + 1).read_to_end(&mut bytes).ok()?;
                (!bytes.is_empty() && bytes.len() as u64 <= MAX_SNAPSHOT).then_some(bytes)
            })
        } else {
            None
        };
        // The digest the lowering gives this import: it finds the entry stored here without
        // calling this method again.
        let content: Option<[u8; 32]> = snapshot.as_ref().map(|bytes| {
            use sha2::{Digest, Sha256};
            Sha256::digest(bytes).into()
        });
        let key_of = |product: &str| content.map(|c| step_product_digest(product, &c));
        let key = key_of(product);
        if let (Some(key), Some(bytes)) = (&key, &snapshot) {
            if let Some(handle) = self.geom_cache_load(key) {
                return Ok((handle, datum_core::geom::fnv1a_hex(bytes)));
            }
        }
        // A miss transfers the file, one transfer at a time in this process (the kernel's
        // exchange layer runs them one at a time anyway). Another thread — a check lane, a
        // lowering worker — may have been transferring this very file meanwhile and stored
        // the product: then it is read back, exactly as a later run would read it.
        let _one_at_a_time = STEP_PRODUCT_IMPORT
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        if let (Some(key), Some(bytes)) = (&key, &snapshot) {
            if self.geom_cache.contains(key) {
                if let Some(handle) = self.geom_cache_load(key) {
                    return Ok((handle, datum_core::geom::fnv1a_hex(bytes)));
                }
            }
        }
        // The other products are only worth reading when they can be kept, and only those
        // not kept already.
        let others: Vec<String> = others
            .iter()
            .filter(|o| o.as_str() != product)
            .filter(|o| key_of(o).is_some_and(|k| !self.geom_cache.contains(&k)))
            .cloned()
            .collect::<std::collections::BTreeSet<_>>()
            .into_iter()
            .collect();
        let mut reusable = false;
        let mut other_bytes: Vec<u8> = Vec::new();
        let mut other_lens: Vec<u64> = Vec::new();
        let r = if others.is_empty() {
            ffi::import_step_product(
                self.ctx.pin_mut(),
                p,
                product,
                snapshot.as_deref().unwrap_or_default(),
                &mut reusable,
            )
        } else {
            ffi::import_step_product_with(
                self.ctx.pin_mut(),
                p,
                product,
                snapshot.as_deref().unwrap_or_default(),
                &others,
                &mut reusable,
                &mut other_bytes,
                &mut other_lens,
            )
        }
        .map_err(err)?;
        let handle = Handle(r.handle);
        if let Some(key) = key.filter(|_| reusable) {
            self.geom_cache_store(&key, handle);
        }
        // Each other product the transfer read, under the key its own import looks up (the
        // same snapshot bytes): that import reads it back instead of transferring again.
        if other_lens.len() == others.len() {
            let mut at = 0usize;
            for (other, &len) in others.iter().zip(&other_lens) {
                if len == u64::MAX {
                    continue;
                }
                let Some(end) = usize::try_from(len)
                    .ok()
                    .and_then(|n| at.checked_add(n))
                    .filter(|&end| end <= other_bytes.len())
                else {
                    break;
                };
                if let Some(key) = key_of(other) {
                    // (An imported body has no face history: no origins go with it.)
                    self.geom_cache
                        .store(&key, &geom_cache::pack_shape(&other_bytes[at..end], &[]));
                }
                at = end;
            }
        }
        // The path reader hashes the file itself. For a stream transfer the
        // hash always describes the supplied snapshot, including uncached meshes.
        let hash = match snapshot {
            Some(bytes) if r.hash.is_empty() => datum_core::geom::fnv1a_hex(&bytes),
            _ => r.hash,
        };
        Ok((handle, hash))
    }

    fn import_stl(&mut self, path: &Path) -> GeometryResult<(Handle, String)> {
        let p = path_str(path)?;
        let r = ffi::import_stl(self.ctx.pin_mut(), p).map_err(err)?;
        Ok((Handle(r.handle), r.hash))
    }

    fn import_members(
        &mut self,
        path: &Path,
        left_out: &mut Vec<String>,
    ) -> GeometryResult<(Vec<Handle>, String)> {
        let bytes = read_import(path)?;
        // Explode the multi-body STEP into canonically-ordered member handles (E0448 on no
        // separable solid, E0466 on un-orderable symmetric twins — surfaced by
        // `assembly_err`).
        let handles = self
            .ctx
            .pin_mut()
            .import_assembly(path_str(path)?, &bytes, left_out)
            .map_err(assembly_err)?;
        Ok((
            handles.into_iter().map(Handle).collect(),
            datum_core::geom::fnv1a_hex(&bytes),
        ))
    }

    fn import_step_bodies(&mut self, path: &Path) -> GeometryResult<Vec<(Handle, String)>> {
        let p = path_str(path)?;
        let mut handles = Vec::new();
        let names = self
            .ctx
            .pin_mut()
            .inspect_step(p, &mut handles)
            .map_err(err)?;
        Ok(handles
            .into_iter()
            .zip(names)
            .map(|(h, n)| (Handle(h), n))
            .collect())
    }

    fn solids_of(&mut self, h: Handle) -> GeometryResult<Vec<Handle>> {
        let v = self.ctx.pin_mut().solids_of(h.0).map_err(err)?;
        Ok(v.into_iter().map(Handle).collect())
    }

    fn survey(&mut self, h: Handle) -> GeometryResult<datum_core::inspect::Survey> {
        let v = self.ctx.pin_mut().survey(h.0).map_err(err)?;
        if v.len() != 47 {
            return Err(GeometryError::new(
                "survey: the kernel answered a malformed record",
            ));
        }
        let p3 = |i: usize| [v[i], v[i + 1], v[i + 2]];
        let mut face_kinds = [0usize; 11];
        for (k, slot) in face_kinds.iter_mut().enumerate() {
            *slot = v[27 + k] as usize;
        }
        Ok(datum_core::inspect::Survey {
            volume: v[0],
            area: v[1],
            centroid: p3(2),
            moments: p3(5),
            axes: [p3(8), p3(11), p3(14)],
            bbox_min: p3(17),
            bbox_max: p3(20),
            solids: v[23] as usize,
            shells: v[24] as usize,
            faces: v[25] as usize,
            edges: v[26] as usize,
            face_kinds,
            open: datum_core::inspect::OpenParts {
                shells: v[38] as usize,
                loose_faces: v[39] as usize,
                free_edges: v[40] as usize,
                unbalanced_edges: v[41] as usize,
                through_itself: v[42] != 0.0,
            },
            volume_error: v[43],
            area_error: v[44],
            centroid_error: v[45],
            inertia_error: v[46],
        })
    }

    fn describe_brep(&mut self, h: Handle) -> GeometryResult<BrepDesc> {
        let flat = self
            .ctx
            .pin_mut()
            .describe_brep(h.0)
            .map_err(|e| coded_err(e, &["E0511"]))?;
        brep::decode(&flat).map_err(|m| {
            GeometryError::new(format!("the kernel described a malformed B-rep: {m}"))
                .with_code("E0511")
        })
    }

    fn build_brep(&mut self, desc: &BrepDesc) -> GeometryResult<Handle> {
        self.brep_rebuild(desc)
    }

    fn mesh_triangles(&mut self, h: Handle) -> GeometryResult<Vec<[[f64; 3]; 3]>> {
        let flat = ffi::mesh_triangles(&self.ctx, h.0).map_err(err)?;
        let (corners, _) = flat.as_chunks::<3>();
        Ok(corners.as_chunks::<3>().0.to_vec())
    }

    fn all_solid(&mut self, h: Handle) -> bool {
        ffi::all_solid(&self.ctx, h.0).unwrap_or(false)
    }

    fn ray_hits(&mut self, h: Handle, rays: &[[f64; 6]]) -> GeometryResult<Vec<Vec<f64>>> {
        let flat: Vec<f64> = rays.iter().flatten().copied().collect();
        let v = self.ctx.pin_mut().ray_hits(h.0, &flat).map_err(err)?;
        let mut out = Vec::with_capacity(rays.len());
        let mut i = 0;
        while i < v.len() {
            let n = v[i] as usize;
            let hits = v
                .get(i + 1..i + 1 + n)
                .ok_or_else(|| GeometryError::new("ray_hits: a malformed record"))?;
            out.push(hits.to_vec());
            i += 1 + n;
        }
        if out.len() != rays.len() {
            return Err(GeometryError::new("ray_hits: a malformed record"));
        }
        Ok(out)
    }

    fn laser_profile(
        &mut self,
        h: Handle,
        kerf: f64,
    ) -> GeometryResult<datum_core::laser::CutProfile> {
        let data = self.ctx.pin_mut().laser_profile(h.0).map_err(err)?;
        datum_core::laser::CutProfile::from_records(&data, kerf)
    }

    fn section_curves(
        &mut self,
        h: Handle,
        axis: usize,
        offset: f64,
    ) -> GeometryResult<Vec<datum_core::inspect::SectionCurve>> {
        use datum_core::inspect::{CurveKind, SectionCurve};
        let axis = u8::try_from(axis)
            .map_err(|_| GeometryError::new("section_curves: the axis is 0, 1 or 2"))?;
        let v = self
            .ctx
            .pin_mut()
            .section_curves(h.0, axis, offset)
            .map_err(err)?;
        let bad = || GeometryError::new("section_curves: a malformed record");
        let mut out = Vec::new();
        let mut i = 0;
        while i < v.len() {
            let kind = match v[i] as u8 {
                0 => CurveKind::Line,
                1 => CurveKind::Circle,
                _ => CurveKind::Other,
            };
            i += 1;
            let circle = if kind == CurveKind::Circle {
                let c = v.get(i..i + 4).ok_or_else(bad)?;
                i += 4;
                Some(([c[0], c[1], c[2]], c[3]))
            } else {
                None
            };
            let n = *v.get(i).ok_or_else(bad)? as usize;
            i += 1;
            let pts = v.get(i..i + 3 * n).ok_or_else(bad)?;
            i += 3 * n;
            out.push(SectionCurve {
                kind,
                points: pts.chunks(3).map(|c| [c[0], c[1], c[2]]).collect(),
                circle,
            });
        }
        Ok(out)
    }

    fn measure_mate(&mut self, h: Handle, mate_code: u8) -> GeometryResult<MateMeasurement> {
        let r = ffi::measure_mate(self.ctx.pin_mut(), h.0, mate_code).map_err(mate_err)?;
        Ok(MateMeasurement {
            diameter: r.diameter,
            depth: r.depth,
            axis_dir: [r.axis_dir_x, r.axis_dir_y, r.axis_dir_z],
            axis_loc: [r.axis_loc_x, r.axis_loc_y, r.axis_loc_z],
        })
    }

    fn measure_bbox(&mut self, h: Handle) -> GeometryResult<BBox> {
        let r = ffi::measure_bbox(self.ctx.pin_mut(), h.0).map_err(err)?;
        Ok(BBox {
            min: [r.min_x, r.min_y, r.min_z],
            max: [r.max_x, r.max_y, r.max_z],
        })
    }

    fn measure_bbox_tight(&mut self, h: Handle) -> GeometryResult<BBox> {
        let r = ffi::measure_bbox_tight(self.ctx.pin_mut(), h.0).map_err(err)?;
        Ok(BBox {
            min: [r.min_x, r.min_y, r.min_z],
            max: [r.max_x, r.max_y, r.max_z],
        })
    }

    fn centroid(&mut self, h: Handle) -> GeometryResult<[f64; 3]> {
        let r = ffi::centroid(self.ctx.pin_mut(), h.0).map_err(err)?;
        Ok([r.x, r.y, r.z])
    }

    fn write_step(&mut self, h: Handle, path: &Path) -> GeometryResult<()> {
        path_str(path)?;
        self.write_whole_step(&[h.0], &[], path, |ctx, staged| {
            ctx.write_step(h.0, path_str(staged)?).map_err(err)
        })
    }

    fn write_step_assembly(
        &mut self,
        items: &[datum_core::geom::AssemblyStepItem],
        top_name: &str,
        path: &Path,
    ) -> GeometryResult<()> {
        path_str(path)?;
        let handles: Vec<usize> = items.iter().map(|i| i.handle.0).collect();
        // A name never carries a newline (the FFI separator) — flatten defensively.
        let names: Vec<String> = items
            .iter()
            .map(|i| i.name.replace(['\n', '\r'], " "))
            .collect();
        let rgb: Vec<f64> = items.iter().flat_map(|i| i.rgb).collect();
        self.write_whole_step(&handles, &names, path, |ctx, staged| {
            ctx.write_step_assembly(
                &handles,
                &names.join("\n"),
                &rgb,
                top_name,
                path_str(staged)?,
            )
            .map_err(err)?;
            // The XCAF writer lists colour styles in a memory-address order; rewrite that
            // block canonically so the file is byte-deterministic.
            let text = std::fs::read_to_string(staged)
                .map_err(|e| GeometryError::new(format!("could not re-read the STEP: {e}")))?;
            let canonical = datum_core::assembly_export::canonicalize_step_styles(&text);
            if canonical != text {
                std::fs::write(staged, canonical)
                    .map_err(|e| GeometryError::new(format!("could not rewrite the STEP: {e}")))?;
            }
            Ok(())
        })
    }

    fn write_stl(
        &mut self,
        h: Handle,
        path: &Path,
        linear_deflection: f64,
    ) -> GeometryResult<usize> {
        path_str(path)?;
        self.write_whole_stl(path, |ctx, staged| {
            ctx.write_stl(h.0, path_str(staged)?, linear_deflection)
                .map_err(err)
        })
    }

    /// Triangulate solid `h` into a [`TriMesh`]. The shim meshes the shape with the SAME
    /// deflection-based tessellation `write_stl` uses (so it matches the STL) and fills
    /// two flat out-buffers: `positions` interleaved `[x, y, z, …]` (mm) and `indices`
    /// interleaved `[i, j, k, …]` triangle vertex indices. We reassemble them into the
    /// `[f64; 3]` / `[u32; 3]` arrays of a `TriMesh`. The shim already applies each
    /// face's `TopLoc_Location` transform and respects face orientation, and walks faces
    /// / triangulation in kernel index order, so the ordering is deterministic for a
    /// given deflection (no hash map). A malformed buffer (a length not a multiple of 3,
    /// or an out-of-range index) is a clean `Err`, never a panic.
    fn triangulate(&mut self, h: Handle, deflection: f64) -> GeometryResult<TriMesh> {
        let mut positions: Vec<f64> = Vec::new();
        let mut indices: Vec<u32> = Vec::new();
        self.ctx
            .pin_mut()
            .triangulate(h.0, deflection, &mut positions, &mut indices)
            .map_err(err)?;

        // The shim contract is 3 doubles per vertex and 3 indices per triangle; a buffer
        // whose length is not a multiple of 3 is a bug, surfaced as a clean Err (never a
        // silently-truncated mesh downstream).
        if !positions.len().is_multiple_of(3) {
            return Err(GeometryError::new(format!(
                "triangulate: positions buffer length {} is not a multiple of 3",
                positions.len()
            )));
        }
        if !indices.len().is_multiple_of(3) {
            return Err(GeometryError::new(format!(
                "triangulate: indices buffer length {} is not a multiple of 3",
                indices.len()
            )));
        }
        let vertex_count = positions.len() / 3;
        let mesh_positions: Vec<[f64; 3]> = positions.as_chunks::<3>().0.to_vec();
        let mut tris: Vec<[u32; 3]> = Vec::with_capacity(indices.len() / 3);
        for c in indices.as_chunks::<3>().0 {
            // Every index must address a real vertex — an out-of-range index is a bug
            // (a malformed mesh), surfaced as a clean Err rather than an out-of-bounds
            // read in the consumer.
            for &i in c {
                if (i as usize) >= vertex_count {
                    return Err(GeometryError::new(format!(
                        "triangulate: triangle index {i} out of range (only {vertex_count} vertices)"
                    )));
                }
            }
            tris.push(*c);
        }
        Ok(TriMesh {
            positions: mesh_positions,
            tris,
        })
    }

    fn display_meshes_as_made(
        &mut self,
        bodies: &[Handle],
        deflection: &dyn Fn(f64) -> f64,
        made: &(dyn Fn(usize, GeometryResult<datum_core::geom::display::PlacedMesh>) + Sync),
    ) {
        self.make_display_meshes(bodies, deflection, made);
    }

    fn closest_points(
        &mut self,
        a: datum_core::geom::display::SubShape,
        b: datum_core::geom::display::SubShape,
    ) -> GeometryResult<datum_core::geom::display::ClosestPoints> {
        viewer::closest_points(&self.ctx, a, b)
    }

    fn point_on(
        &mut self,
        on: datum_core::geom::display::SubShape,
        rule: datum_core::geom::display::PointRule,
        near: [f64; 3],
    ) -> GeometryResult<[f64; 3]> {
        viewer::point_on(&self.ctx, on, rule, near)
    }

    /// The exact bytes of the geometry cache (they read back to a shape with the same bytes,
    /// or are refused), sealed with a checksum.
    fn save_shape(&mut self, h: Handle, path: &Path) -> GeometryResult<()> {
        viewer::save_shape(&self.ctx, h, path)
    }

    fn save_shapes(&mut self, shapes: &[(Handle, PathBuf)]) -> Vec<GeometryResult<()>> {
        viewer::save_shapes(&self.ctx, shapes)
    }

    fn load_shape(&mut self, path: &Path) -> GeometryResult<Handle> {
        let sealed = std::fs::read(path)
            .map_err(|e| GeometryError::new(format!("read {}: {e}", path.display())))?;
        let bytes = geom_cache::unseal(&sealed).ok_or_else(|| {
            GeometryError::new(format!("{} is not a whole saved shape", path.display()))
        })?;
        self.ctx
            .pin_mut()
            .brep_load(&bytes, false)
            .map(Handle)
            .map_err(err)
    }

    fn render_ids(
        &mut self,
        items: &[datum_core::geom::display::IdColored],
        view: &datum_core::geom::display::RenderView,
        w: u32,
        hgt: u32,
    ) -> GeometryResult<Vec<u8>> {
        viewer::render_ids(&self.ctx, &self.picture_meshes, items, view, w, hgt)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=why two solids of a part could not be measured is told as every other failure of the kernel is; fails_when=the tag that carries the code to this side stays in the text; why_new=a mesh that could not be cut was reported with `E0417:` in the middle of the sentence; seam=decode_overlaps, as no boolean of two solids is known to fail this way; no_claim=which pairs fail.
    #[test]
    fn why_an_overlap_is_unknown_has_no_tag_in_it() {
        let mut flat = vec![0.0; 13];
        flat.extend([1.0, 0.0, 1.0, 1.0]);
        let said = |why: &str| {
            let out = decode_overlaps(&flat, vec![why.to_string()]).expect("a pair");
            out[0].unknown.clone()
        };
        let tagged = "volume: E0417: cut: the geometry kernel returned a wrong solid";
        let clean = "cut: the geometry kernel returned a wrong solid";
        assert_eq!(said(tagged).as_deref(), Some(clean));
        assert_eq!(said("not told").as_deref(), Some("not told"));
        assert_eq!(said(""), None);
    }

    // Value: protects=a shape whose content the cache remembers as refused at both
    // deflections is left to the kernel without being meshed, a refusal is recorded only for a
    // deviation over the limit and under the shape's own content, and an entry counts only when
    // well-formed; fails_when=an in-limit, malformed or foreign payload counts as a refusal, a
    // key ignores the deflection, a refusal is stored under another shape's content, or a part
    // refused at both is meshed again; why_new=the refusal memo is new; seam=OcctBackend::
    // refusal_remembered / record_refusals, shared_meshes::parse_refusal / refusal_record /
    // mesh_key; no_claim=the meshes of the parts the memo does not answer
    // (tests/separation_local.rs).
    #[test]
    fn a_remembered_refusal_skips_the_meshing() {
        use shared_meshes::{mesh_key, parse_refusal, refusal_record, Refusal};
        let max = datum_core::collide::MAX_MESH_DEVIATION_MM;
        let (coarse, fine) = (MESH_LADDER[0], MESH_LADDER[1]);
        let dir = tempfile::tempdir().expect("temp dir");
        // Each backend on its own (outside the share, which other tests' backends feed): what
        // it settles without meshing comes from the records alone.
        let memo = |b: &mut OcctBackend| {
            b.set_geom_cache_dir(Some(dir.path().to_path_buf()));
            b.set_shared_meshes(false);
        };
        let mut b = OcctBackend::new();
        memo(&mut b);
        let cube = b.box3(10.0, 10.0, 10.0).expect("box");
        let other = b.box3(10.0, 10.0, 11.0).expect("box");
        let content = b.mesh_keys(&[cube], false, 1)[0]
            .clone()
            .expect("a key")
            .content;
        // Not for a deviation within the limit, nor under another shape's content.
        assert_eq!(
            b.record_refusals(
                &[
                    (
                        cube,
                        content,
                        MeshOf::Shape,
                        coarse,
                        Refusal::Deviation(0.5 * max)
                    ),
                    (
                        other,
                        content,
                        MeshOf::Shape,
                        coarse,
                        Refusal::Deviation(1.0)
                    ),
                ],
                1
            ),
            0
        );
        assert_eq!(
            b.record_refusals(
                &[
                    (
                        cube,
                        content,
                        MeshOf::Shape,
                        coarse,
                        Refusal::Deviation(1.0)
                    ),
                    (cube, content, MeshOf::Shape, fine, Refusal::Deviation(1.0)),
                ],
                1
            ),
            2
        );
        // A later backend over that cache never meshes the cube, and still meshes another box.
        let mut later = OcctBackend::new();
        memo(&mut later);
        let cube = later.box3(10.0, 10.0, 10.0).expect("box");
        let other = later.box3(10.0, 10.0, 11.0).expect("box");
        assert!(later.collision_mesh(cube).is_none());
        assert!(later.collision_mesh(other).is_some());
        assert_eq!(later.mesh_memo_stats().remembered, 2);
        // Without the cache the cube meshes.
        let mut plain = OcctBackend::new();
        plain.set_geom_cache_dir(None);
        plain.set_shared_meshes(false);
        let cube = plain.box3(10.0, 10.0, 10.0).expect("box");
        assert!(plain.collision_mesh(cube).is_some());
        assert_eq!(plain.mesh_memo_stats(), CollisionMemoStats::default());
        // The records and keys.
        let record = |d: f64| refusal_record(Refusal::Deviation(d));
        assert_eq!(
            parse_refusal(&record(0.02).expect("a refusal")),
            Some(Refusal::Deviation(0.02))
        );
        assert_eq!(
            parse_refusal(&refusal_record(Refusal::Unusable).expect("a refusal")),
            Some(Refusal::Unusable)
        );
        for d in [max, 0.5 * max, f64::NAN, f64::INFINITY] {
            assert!(record(d).is_none(), "{d} is no refusal");
            // Nor a record forged with it.
            let mut forged = record(0.02).expect("a refusal");
            let at = forged.len() - 8;
            forged[at..].copy_from_slice(&d.to_bits().to_le_bytes());
            assert_eq!(parse_refusal(&forged), None, "{d}");
        }
        let good = record(0.02).expect("a refusal");
        assert_eq!(parse_refusal(&good[1..]), None);
        assert_eq!(parse_refusal(&good[..good.len() - 1]), None);
        let mut long = good.clone();
        long.push(0);
        assert_eq!(parse_refusal(&long), None);
        let mut unusable = refusal_record(Refusal::Unusable).expect("a refusal");
        unusable.push(0);
        assert_eq!(parse_refusal(&unusable), None);
        let shape = |d: f64| mesh_key(&content, MeshOf::Shape, d);
        assert_ne!(shape(coarse), shape(fine));
        assert_ne!(shape(coarse), mesh_key(&[0u8; 32], MeshOf::Shape, coarse));
        assert_ne!(shape(coarse), mesh_key(&content, MeshOf::Solids, coarse));
        assert_ne!(shape(fine), mesh_key(&content, MeshOf::Solids, fine));
    }

    // Value: protects=a cached shape whose origin table does not have one entry per face is
    // still served, with approximate origins instead of wrong ones; fails_when=the count is not
    // checked after the read, or the shape is refused with its table; why_new=new entry part;
    // seam=the private store; no_claim=a table of the right length for another shape
    #[test]
    fn an_origin_table_that_does_not_fit_its_shape_is_dropped() {
        use datum_core::geom::{face_origins, lower};
        let src = "fn main() { process fdm; emit bore_hole(cylinder(9mm, 5mm, datum_z()), \
                   3mm, datum_z()); }";
        let design = datum_core::pipeline::compile(src).design.expect("design");
        let root = design.shapes.last().expect("the bored part").id;
        let dir = tempfile::tempdir().expect("tempdir");
        let cached = || {
            let mut b = OcctBackend::new();
            b.set_geom_cache_dir(Some(dir.path().to_path_buf()));
            b.set_geom_cache_min_build(std::time::Duration::ZERO);
            b
        };
        let mut b = cached();
        let h = lower(&design, &mut b).expect("build");
        let built = face_origins(&design, &mut b, root, h).expect("origins");
        assert!(built.iter().all(|o| o.exact));
        let volume = b.volume(h).expect("volume");
        // The same entry with the table of a shape of another face count.
        let key = datum_core::geom::memo::shape_digests(&design)[root.0].expect("a key");
        let payload = b.geom_cache.load(&key).expect("the stored entry");
        let (brep, _) = geom_cache::unpack_shape(&payload).expect("an entry");
        let brep = brep.to_vec();
        let blank = design.shapes[root.0].inputs[0];
        let (other, _) =
            datum_core::geom::lower_shape_to(&design, &mut b, blank).expect("the blank");
        face_origins(&design, &mut b, blank, other).expect("origins");
        let table = b.origins.current(other).expect("a table").to_bytes();
        for origins in [table, b"nonsense".to_vec()] {
            let entry = geom_cache::pack_shape(&brep, &origins);
            b.geom_cache.store(&key, &entry);
            let mut again = cached();
            let h = lower(&design, &mut again).expect("read back");
            assert_eq!(again.geom_cache_stats().hits, 1);
            assert_eq!(again.volume(h).expect("volume"), volume);
            let found = face_origins(&design, &mut again, root, h).expect("origins");
            assert_eq!(found.len(), built.len());
            assert!(found.iter().all(|o| !o.exact && o.node() == Some(root)));
        }
    }

    // Value: protects=a stored shape that does not read back exactly is never served: an entry is written unchecked, and the first reader finds out, once; fails_when=the first read trusts the bytes, or every read checks them again; why_new=the check used to be made before the entry was written; seam=GeomCache::store_unread / ShapeEntry; no_claim=which shapes do not read back
    #[test]
    fn an_entry_is_checked_by_whoever_reads_it_first() {
        use datum_core::geom::lower;
        let src = "fn main() { process fdm; emit cut(box(9mm, 9mm, 9mm), sphere(5mm)); }";
        let design = datum_core::pipeline::compile(src).design.expect("design");
        let root = design.shapes.last().expect("the part").id;
        let key = datum_core::geom::memo::shape_digests(&design)[root.0].expect("a key");
        let dir = tempfile::tempdir().expect("tempdir");
        let mut b = OcctBackend::new();
        b.set_geom_cache_dir(Some(dir.path().to_path_buf()));
        b.set_geom_cache_min_build(std::time::Duration::ZERO);
        lower(&design, &mut b).expect("build");
        let mark = |b: &mut OcctBackend| b.geom_cache.load_shape(&key).expect("stored").exact();
        assert!(!mark(&mut b), "nobody has read it");
        let built = b.geom_cache_load(&key).expect("read back");
        assert!(mark(&mut b), "read and compared");
        let bytes = b.exact_brep_bytes(built).expect("bytes");

        // Bytes the reader takes and does not give back.
        let payload = b.geom_cache.load(&key).expect("stored");
        let (brep, origins) = geom_cache::unpack_shape(&payload).expect("an entry");
        let longer = geom_cache::pack_shape(&[brep, b"?"].concat(), origins);
        b.geom_cache.store_unread(&key, &longer);
        let hits = b.geom_cache_stats().hits;
        for _ in 0..2 {
            assert_eq!(b.geom_cache_load(&key), None);
        }
        assert_eq!(b.geom_cache_stats().hits, hits, "a miss each time");
        let again = lower(&design, &mut b).expect("built again");
        assert_eq!(b.exact_brep_bytes(again).expect("bytes"), bytes);
    }

    fn tmp(name: &str) -> std::path::PathBuf {
        std::env::temp_dir().join(format!("datum_occt_test_{name}"))
    }

    /// The exact BRep bytes of `h` (the geometry cache's entry format: every tolerance,
    /// curve representation and frame).
    fn exact_bytes(b: &mut OcctBackend, h: Handle) -> Vec<u8> {
        b.ctx.pin_mut().brep_bytes(h.0).expect("exact bytes")
    }

    // Value: protects=the geometry cache's trust model (a measured or swept operand reads back exactly as built: common_volume's common, prism_solid's fuses and wall prisms, connected_pieces' fuse never touch their inputs); fails_when=one of them runs destructively (or sweeps the input's own faces) and bumps an operand's tolerances or adds pcurves to its edges in place; why_new=only cut / fuse / fuse_many / intersect were known non-destructive, nothing checked the operands; seam=none; no_claim=region_overlap and section_curves (made non-destructive too, but no operand change was reproduced for them).
    #[test]
    fn measurements_and_sweeps_never_modify_their_operands() {
        let mut b = OcctBackend::new();
        let ball = b.sphere(20.0).expect("sphere");
        let ball = b.translate(ball, 5.0, 0.0, 0.0).expect("move");
        let rod = b.cylinder(10.0, 40.0).expect("cylinder");
        let rod = b.translate(rod, 0.0, 0.0, -20.0).expect("move");
        let tilted = b.cylinder(8.0, 40.0).expect("cylinder");
        let tilted = b.rotate(tilted, 1.0, 0.3, 0.0, 77.0).expect("turn");
        let tilted = b.translate(tilted, 1.1, 2.0, 0.3).expect("move");
        let post = b.cylinder(10.0, 10.0).expect("cylinder");
        let cube = b.box3(10.0, 10.0, 10.0).expect("box");
        let rounded = b.fillet(cube, 2.0).expect("fillet");
        let pair = b.compound(&[ball, rod]).expect("compound");
        let crossed = b.compound(&[rod, tilted]).expect("compound");
        // Adding a shape to a compound clears its TShape's `Free` flag, which the bytes carry;
        // every operand is in a compound before its bytes are taken, so only a real change
        // (a tolerance, a curve representation) can differ.
        for h in [post, rounded, tilted] {
            b.compound(&[h]).expect("compound");
        }
        let all = [ball, rod, tilted, post, rounded, pair, crossed];
        let before: Vec<Vec<u8>> = all.iter().map(|&h| exact_bytes(&mut b, h)).collect();

        b.common_volume(ball, rod)
            .expect("common sphere / cylinder");
        b.common_volume(rod, tilted)
            .expect("common cylinder / cylinder");
        b.prism_solid(post, 0.0, 0.0, 5.0)
            .expect("sweep a cylinder along its axis");
        // The kernel gets these two wrong, and they are refused (tests/boolean_operands.rs). Their
        // unions run all the same, and have to leave the operands alone.
        b.prism_solid(post, 3.0, 2.0, 5.0)
            .expect_err("sweep a cylinder");
        b.prism_solid(rounded, 3.0, 2.0, 5.0)
            .expect_err("sweep a filleted box");
        b.connected_pieces(pair).expect("pieces sphere / cylinder");
        b.connected_pieces(crossed)
            .expect("pieces cylinder / cylinder");

        let names = [
            "ball", "rod", "tilted", "post", "rounded", "pair", "crossed",
        ];
        for ((name, &h), was) in names.iter().zip(&all).zip(&before) {
            assert!(
                exact_bytes(&mut b, h) == *was,
                "operand `{name}` was modified in place"
            );
        }
    }

    // Value: protects=the measurement batch's write rule for SEATS (parallel coils share their seats and are measured concurrently, so a measuring planar bearing may only READ its seat) and the bit-exactness of its area / offset against planar_bearing's; fails_when=planar_bearing_measure extrudes the seat's own patch faces again (the mask prism records curves on the seat's bore edge, written by several workers at once) or the private copies change an area / offset; why_new=a review found the mask prisms writing a seat whose bore runs under the pad; seam=none; no_claim=the coil side (a_measured_bearing_only_reads_its_shared_coil) and the pushing planar_bearing (it still writes the seat, as before).
    #[test]
    fn a_measured_bearing_only_reads_its_shared_seat() {
        use datum_core::geom::{MeasureAnswer, MeasureJob};

        let mut b = OcctBackend::new();
        // Two annular ground ends (r 8.5..11.5) on one lid whose two bores (r 9.5) run under
        // the pads: the common of the lid's top face with a pad keeps the lid's bore edge.
        let mut coils = Vec::new();
        let lid = b.box3(80.0, 40.0, 3.0).expect("lid");
        let mut seat = b.translate(lid, -20.0, -20.0, -3.0).expect("move");
        for x in [0.0, 40.0] {
            let outer = b.cylinder(23.0, 5.0).expect("pad");
            let inner = b.cylinder(17.0, 7.0).expect("hole");
            let inner = b.translate(inner, 0.0, 0.0, -1.0).expect("move");
            let coil = b.cut(outer, inner).expect("ring");
            coils.push(b.translate(coil, x, 0.0, 0.0).expect("move"));
            let bore = b.cylinder(19.0, 5.0).expect("bore");
            let bore = b.translate(bore, x, 0.0, -4.0).expect("move");
            seat = b.cut(seat, bore).expect("drill");
        }
        b.compound(&[seat]).expect("compound");
        let down = [0.0, 0.0, -1.0];
        let job = |coil, x| MeasureJob::PlanarBearing {
            coil,
            seat,
            center: [x, 0.0, 0.0],
            coil_outward: down,
            seat_inward: down,
            tolerance: 0.025,
        };
        let chains = vec![vec![job(coils[0], 0.0)], vec![job(coils[1], 40.0)]];
        let before = exact_bytes(&mut b, seat);

        let measured = b.measure_chains(&chains, &|_| false);
        assert!(
            exact_bytes(&mut b, seat) == before,
            "a measured bearing wrote its seat"
        );

        // The method's own values, bit for bit (it pushes its mask, built on the seat itself).
        let pushed: Vec<_> = [(coils[0], 0.0), (coils[1], 40.0)]
            .into_iter()
            .map(|(coil, x)| {
                b.planar_bearing(coil, seat, [x, 0.0, 0.0], down, down, 0.025)
                    .expect("bearing")
                    .map(|(area, _, offset)| (area.to_bits(), offset.to_bits()))
            })
            .collect();
        let measured: Vec<_> = measured
            .iter()
            .map(|chain| match chain[..] {
                [MeasureAnswer::Bearing(Ok(found))] => {
                    found.map(|(area, offset)| (area.to_bits(), offset.to_bits()))
                }
                ref other => panic!("not one bearing answer: {other:?}"),
            })
            .collect();
        assert_eq!(measured, pushed);
        assert!(measured.iter().all(Option::is_some), "both ends bear");
        // The case is one where the seat WOULD be written: the pushed mask is extruded from
        // the seat's own patches, and its prisms add curves to the bore edges.
        assert!(
            exact_bytes(&mut b, seat) != before,
            "the pushing bearing no longer writes the seat: this test lost its case"
        );
    }

    // Value: protects=the measurement batch's write rule for COILS (two `locate` placements of one coil are two handles over the same edges, so private_coils lets two chains measure them at once: a measuring planar bearing may only READ its coil) and the bit-exactness of its area / offset against planar_bearing's; fails_when=planar_bearing_measure extrudes the coil's own pad faces again (the probe prism records curves on the pad's edges, written by several workers at once) or the private copy changes an area / offset; why_new=a review found the probe prisms writing a coil shared by two placements; seam=none; no_claim=the pushing planar_bearing (it still writes the coil, as before).
    #[test]
    fn a_measured_bearing_only_reads_its_shared_coil() {
        use datum_core::geom::{MeasureAnswer, MeasureJob};

        let mut b = OcctBackend::new();
        // ONE annular ground end (r 8.5..11.5), placed twice by `locate` (shared edges) on
        // one lid.
        let outer = b.cylinder(23.0, 5.0).expect("pad");
        let inner = b.cylinder(17.0, 7.0).expect("hole");
        let inner = b.translate(inner, 0.0, 0.0, -1.0).expect("move");
        let coil = b.cut(outer, inner).expect("ring");
        let placed: Vec<Handle> = [0.0, 40.0]
            .into_iter()
            .map(|x| {
                b.locate(coil, [0.0, 0.0, 1.0], 0.0, [x, 0.0, 0.0])
                    .expect("locate")
            })
            .collect();
        let lid = b.box3(80.0, 40.0, 3.0).expect("lid");
        let seat = b.translate(lid, -20.0, -20.0, -3.0).expect("move");
        let down = [0.0, 0.0, -1.0];
        let job = |coil, x| MeasureJob::PlanarBearing {
            coil,
            seat,
            center: [x, 0.0, 0.0],
            coil_outward: down,
            seat_inward: down,
            tolerance: 0.025,
        };
        let chains = vec![vec![job(placed[0], 0.0)], vec![job(placed[1], 40.0)]];
        let before = exact_bytes(&mut b, coil);

        let measured = b.measure_chains(&chains, &|_| false);
        assert!(
            exact_bytes(&mut b, coil) == before,
            "a measured bearing wrote its coil"
        );

        // The method's own values, bit for bit (its probe prisms extrude the coil's own pads).
        let pushed: Vec<_> = [(placed[0], 0.0), (placed[1], 40.0)]
            .into_iter()
            .map(|(coil, x)| {
                b.planar_bearing(coil, seat, [x, 0.0, 0.0], down, down, 0.025)
                    .expect("bearing")
                    .map(|(area, _, offset)| (area.to_bits(), offset.to_bits()))
            })
            .collect();
        let measured: Vec<_> = measured
            .iter()
            .map(|chain| match chain[..] {
                [MeasureAnswer::Bearing(Ok(found))] => {
                    found.map(|(area, offset)| (area.to_bits(), offset.to_bits()))
                }
                ref other => panic!("not one bearing answer: {other:?}"),
            })
            .collect();
        assert_eq!(measured, pushed);
        assert!(measured.iter().all(Option::is_some), "both ends bear");
        // The case is one where the coil WOULD be written: the pushing bearing's probe prisms
        // extrude the shared pad faces and add curves to their edges.
        assert!(
            exact_bytes(&mut b, coil) != before,
            "the pushing bearing no longer writes the coil: this test lost its case"
        );
    }

    // Value: protects=the geometry cache's trust model for the blends and the shell (fillet, chamfer, fillet_edges, chamfer_edges, fillet_in, chamfer_in, shell are cached without the memo's closed-subtree rule, so a shared input is built without them on a warm run); fails_when=one of them runs on the arena shape itself and the kernel raises a tolerance or adds a pcurve on its input in place, so whatever else uses that input writes other bytes cold than warm; why_new=the operand test above covered only the measurements and the sweeps; seam=none; no_claim=every OCCT blend / offset path (only these inputs: a box, a cylinder, a drilled block).
    #[test]
    fn blends_and_shells_never_modify_their_operands() {
        let mut b = OcctBackend::new();
        let block = b.box3(10.0, 10.0, 10.0).expect("box");
        let rod = b.cylinder(10.0, 20.0).expect("cylinder");
        let blank = b.box3(20.0, 20.0, 10.0).expect("box");
        let drill = b.cylinder(6.0, 12.0).expect("cylinder");
        let drill = b.translate(drill, 10.0, 10.0, -1.0).expect("move");
        let drilled = b.cut(blank, drill).expect("drill");
        let region = b.box3(30.0, 30.0, 4.0).expect("box");
        let region = b.translate(region, -5.0, -5.0, 8.0).expect("move");
        for h in [block, rod, drilled, region] {
            b.compound(&[h]).expect("compound");
        }
        let all = [block, rod, drilled, region];
        let before: Vec<Vec<u8>> = all.iter().map(|&h| exact_bytes(&mut b, h)).collect();

        let bottom_edge = EdgeKey {
            point: (5.0, 0.0, 0.0),
            length: 10.0,
        };
        let top = FaceKey {
            point: (5.0, 5.0, 10.0),
            normal: (0.0, 0.0, 1.0),
        };
        let drilled_top = FaceKey {
            point: (10.0, 10.0, 10.0),
            normal: (0.0, 0.0, 1.0),
        };
        b.fillet(block, 1.0).expect("fillet a box");
        b.fillet(rod, 1.0).expect("fillet a cylinder");
        b.chamfer(block, 1.0).expect("chamfer a box");
        b.chamfer(drilled, 0.5).expect("chamfer a drilled block");
        b.fillet_edges(block, &[bottom_edge], 2.0)
            .expect("fillet one edge");
        b.chamfer_edges(block, &[bottom_edge], 2.0)
            .expect("chamfer one edge");
        b.fillet_in(drilled, region, 0.5)
            .expect("fillet the top edges");
        b.chamfer_in(drilled, region, 0.5)
            .expect("chamfer the top edges");
        b.shell(block, &[top], 1.0).expect("shell a box");
        b.shell(drilled, &[drilled_top], 1.0)
            .expect("shell a drilled block");

        for ((name, &h), was) in ["block", "rod", "drilled", "region"]
            .iter()
            .zip(&all)
            .zip(&before)
        {
            assert!(
                exact_bytes(&mut b, h) == *was,
                "operand `{name}` was modified in place"
            );
        }
    }

    #[test]
    fn cylinder_with_bore_exports_valid_stl_and_step() {
        let mut b = OcctBackend::new();
        let blank = b.cylinder(20.0, 6.0).expect("cylinder");
        let cutter = b.cylinder(8.0, 8.0).expect("cutter");
        let cutter = b.translate(cutter, 0.0, 0.0, -1.0).expect("translate");
        let tube = b.cut(blank, cutter).expect("cut");

        let stl = tmp("bushing.stl");
        let tris = b.write_stl(tube, &stl, 0.1).expect("write stl");
        assert!(tris > 0, "expected triangles, got {tris}");
        let stl_bytes = std::fs::read(&stl).expect("read stl");
        assert!(!stl_bytes.is_empty(), "stl is empty");
        assert!(
            stl_bytes.starts_with(b"solid"),
            "ascii STL should start with `solid`"
        );

        let step = tmp("bushing.step");
        b.write_step(tube, &step).expect("write step");
        let step_text = std::fs::read_to_string(&step).expect("read step");
        assert!(
            step_text.contains("ISO-10303-21"),
            "STEP should contain the ISO-10303-21 header"
        );

        let _ = std::fs::remove_file(&stl);
        let _ = std::fs::remove_file(&step);
    }

    #[test]
    fn gear_prism_extrudes_a_profile_to_a_solid_with_volume() {
        // A straight prism (zero twist) of a real involute gear profile is a solid
        // with positive volume; a helical (twisted) extrude of the same profile is
        // also a valid solid. Determinism caveat: assert structure, never bytes.
        use datum_core::gear::involute_profile;
        let profile = involute_profile(2.0, 12, 20.0_f64.to_radians());

        let mut b = OcctBackend::new();
        let spur = b.gear_prism(&profile, 6.0, 0.0).expect("spur prism");
        let v_spur = b.volume(spur).expect("spur volume");
        assert!(
            v_spur > 0.0,
            "a gear prism has positive volume, got {v_spur}"
        );

        let helical = b
            .gear_prism(&profile, 10.0, 0.3)
            .expect("helical loft (twist 0.3 rad)");
        let v_hel = b.volume(helical).expect("helical volume");
        assert!(
            v_hel > 0.0,
            "a helical gear has positive volume, got {v_hel}"
        );

        // The straight prism exports a valid STL with many triangles (teeth).
        let stl = tmp("gear.stl");
        let tris = b.write_stl(spur, &stl, 0.1).expect("write gear stl");
        assert!(tris > 50, "a toothed gear has many triangles, got {tris}");
        let bytes = std::fs::read(&stl).expect("read stl");
        assert!(bytes.starts_with(b"solid"), "ascii STL starts with `solid`");
        let _ = std::fs::remove_file(&stl);
    }

    #[test]
    fn gear_prism_rejects_a_degenerate_profile_not_crashing() {
        let mut b = OcctBackend::new();
        // Too few points.
        assert!(b.gear_prism(&[(0.0, 0.0), (1.0, 0.0)], 5.0, 0.0).is_err());
        // Non-finite height / twist.
        let sq = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)];
        assert!(b.gear_prism(&sq, f64::INFINITY, 0.0).is_err());
        assert!(b.gear_prism(&sq, 5.0, f64::NAN).is_err());
        assert!(b.gear_prism(&sq, -1.0, 0.0).is_err());
    }

    #[test]
    fn fuse_and_compound_work() {
        let mut b = OcctBackend::new();
        let a = b.cylinder(10.0, 5.0).expect("a");
        let c = b.cylinder(10.0, 5.0).expect("c");
        let c = b.translate(c, 3.0, 0.0, 0.0).expect("translate");
        b.fuse(a, c).expect("fuse");

        let p = b.cylinder(4.0, 4.0).expect("p");
        let q = b.cylinder(4.0, 4.0).expect("q");
        let q = b.translate(q, 20.0, 0.0, 0.0).expect("translate q");
        b.compound(&[p, q]).expect("compound");
    }

    #[test]
    fn separated_cylinders_have_positive_distance_and_zero_common_volume() {
        // Two unit-diameter cylinders, centers 10mm apart on +X. Radius 0.5 each,
        // so the gap between surfaces is 10 - 0.5 - 0.5 = 9.0mm.
        let mut b = OcctBackend::new();
        let a = b.cylinder(1.0, 5.0).expect("a");
        let c = b.cylinder(1.0, 5.0).expect("c");
        let c = b.translate(c, 10.0, 0.0, 0.0).expect("translate");

        let dist = b.distance(a, c).expect("distance");
        // Determinism caveat: assert a tolerance band, never bit-exact equality.
        assert!(
            (dist - 9.0).abs() < 1e-6,
            "expected ~9.0mm clearance, got {dist}"
        );

        let vol = b.common_volume(a, c).expect("common_volume");
        assert!(
            vol < 1e-9,
            "separated solids must have ~zero common volume, got {vol}"
        );
    }

    #[test]
    fn overlapping_cylinders_have_zero_distance_and_positive_common_volume() {
        // Two diameter-10 cylinders, centers 4mm apart on +X: they interpenetrate.
        let mut b = OcctBackend::new();
        let a = b.cylinder(10.0, 5.0).expect("a");
        let c = b.cylinder(10.0, 5.0).expect("c");
        let c = b.translate(c, 4.0, 0.0, 0.0).expect("translate");

        let dist = b.distance(a, c).expect("distance");
        assert!(
            dist < 1e-9,
            "overlapping solids touch, distance must be ~0, got {dist}"
        );

        let vol = b.common_volume(a, c).expect("common_volume");
        assert!(
            vol > 1.0,
            "overlapping solids must have positive common volume, got {vol}"
        );
    }

    #[test]
    fn single_solid_volume_matches_the_analytic_value() {
        // A diameter-10, height-5 cylinder has volume pi*r^2*h = pi*25*5 ~= 392.7.
        // The new `volume` shim measures it (measure.cpp).
        // Determinism caveat: a tolerance band, never bit-exact equality.
        let mut b = OcctBackend::new();
        let c = b.cylinder(10.0, 5.0).expect("cylinder");
        let vol = b.volume(c).expect("volume");
        let expected = std::f64::consts::PI * 25.0 * 5.0;
        assert!(
            (vol - expected).abs() < 1e-3,
            "cylinder volume should be ~{expected}, got {vol}"
        );
        assert!(vol > 0.0, "volume must be positive");
    }

    #[test]
    fn locate_moves_like_rotate_then_translate_without_copying() {
        // `locate` (a location on the shared shape) is the same rigid motion as `rotate`
        // + `translate` (copies): same box, same distance to a third body.
        let mut b = OcctBackend::new();
        let blank = b.box3(10.0, 20.0, 30.0).expect("box");
        let other = b.box3(5.0, 5.0, 5.0).expect("box");
        let other = b.translate(other, 60.0, 0.0, 0.0).expect("translate");
        let (axis, angle, t) = ([0.3, -0.5, 0.8], 0.7, [3.0, -4.0, 5.0]);
        let copied = b
            .rotate(blank, axis[0], axis[1], axis[2], angle)
            .expect("rotate");
        let copied = b.translate(copied, t[0], t[1], t[2]).expect("translate");
        let located = b.locate(blank, axis, angle, t).expect("locate");
        let (bc, bl) = (
            b.measure_bbox(copied).unwrap(),
            b.measure_bbox(located).unwrap(),
        );
        for k in 0..3 {
            assert!((bc.min[k] - bl.min[k]).abs() < 1e-6 && (bc.max[k] - bl.max[k]).abs() < 1e-6);
        }
        let (dc, dl) = (
            b.distance(copied, other).unwrap(),
            b.distance(located, other).unwrap(),
        );
        assert!((dc - dl).abs() < 1e-9, "{dc} vs {dl}");
        assert!((b.volume(located).unwrap() - 6000.0).abs() < 1e-6);
        // A pure translation (angle 0) and bad arguments.
        let shifted = b
            .locate(blank, [0.0; 3], 0.0, [1.0, 2.0, 3.0])
            .expect("translation");
        let bs = b.measure_bbox(shifted).unwrap();
        assert!((bs.min[0] - 1.0).abs() < 1e-6 && (bs.max[2] - 33.0).abs() < 1e-6);
        assert!(b.locate(blank, [0.0; 3], 1.0, [0.0; 3]).is_err());
        assert!(b
            .locate(blank, [1.0, 0.0, 0.0], f64::NAN, [0.0; 3])
            .is_err());
    }

    #[test]
    fn rotate_about_an_arbitrary_axis_preserves_volume_deterministically() {
        // A general rotation is a rigid-body transform: it cannot add or remove
        // material, so the measured volume of the rotated copy must match the
        // original within tolerance. Rotate a box 90 degrees (pi/2) about +X.
        let mut b = OcctBackend::new();
        let blank = b.box3(10.0, 20.0, 30.0).expect("box");
        let v0 = b.volume(blank).expect("orig volume");

        let rotated = b
            .rotate(blank, 1.0, 0.0, 0.0, std::f64::consts::FRAC_PI_2)
            .expect("rotate about +X by 90 deg succeeds");
        let v1 = b.volume(rotated).expect("rotated volume");
        assert!(
            (v1 - v0).abs() < v0 * 1e-6,
            "rotation must preserve volume: orig {v0}, rotated {v1}"
        );

        // DETERMINISM: rotating the same shape again with the same arguments yields
        // the same measured volume (same source ⇒ same result).
        let rotated2 = b
            .rotate(blank, 1.0, 0.0, 0.0, std::f64::consts::FRAC_PI_2)
            .expect("second rotate succeeds");
        let v2 = b.volume(rotated2).expect("second rotated volume");
        assert_eq!(
            v1, v2,
            "the same source and arguments must yield the same measured volume"
        );

        // Guarded failures, never panics: a zero axis has no rotation axis, a
        // non-finite argument is rejected, and an out-of-range handle is an Err.
        assert!(
            b.rotate(blank, 0.0, 0.0, 0.0, 1.0).is_err(),
            "a zero axis direction is a clean Err, not a crash"
        );
        assert!(
            b.rotate(blank, 1.0, 0.0, 0.0, f64::NAN).is_err(),
            "a non-finite angle is a clean Err, not a crash"
        );
        assert!(
            b.rotate(Handle(99), 0.0, 0.0, 1.0, 1.0).is_err(),
            "an out-of-range handle is a clean Err, not a crash"
        );
    }

    #[test]
    fn volume_of_a_tube_is_the_bored_difference() {
        // An outer cylinder (d=20, h=10) with a coaxial d=8 through-bore: the volume
        // is the annulus pi/4 * (20^2 - 8^2) * 10. A real measurement of the boolean
        // result (not a fabricated figure).
        let mut b = OcctBackend::new();
        let blank = b.cylinder(20.0, 10.0).expect("blank");
        let cutter = b.cylinder(8.0, 12.0).expect("cutter");
        let cutter = b.translate(cutter, 0.0, 0.0, -1.0).expect("translate");
        let tube = b.cut(blank, cutter).expect("cut");
        let vol = b.volume(tube).expect("volume");
        let expected = std::f64::consts::PI / 4.0 * (400.0 - 64.0) * 10.0;
        assert!(
            (vol - expected).abs() < 1e-2,
            "tube volume should be ~{expected}, got {vol}"
        );
    }

    #[test]
    fn volume_of_an_out_of_range_handle_is_an_error_not_a_panic() {
        let mut b = OcctBackend::new();
        assert!(b.volume(Handle(99)).is_err());
    }

    #[test]
    fn negative_dimensions_are_rejected_not_crashing() {
        let mut b = OcctBackend::new();
        assert!(b.cylinder(-1.0, 5.0).is_err());
        assert!(b.cylinder(5.0, 0.0).is_err());
        assert!(b.box3(1.0, -2.0, 3.0).is_err());
    }

    #[test]
    fn revolve_builds_a_disc_and_rejects_degenerate_inputs() {
        // A full 2π revolution of a width x height section (inner edge on the axis)
        // is a solid disc of radius `width`, height `height`: volume π·width²·height.
        let mut b = OcctBackend::new();
        let disc = b
            .revolve(20.0, 6.0, std::f64::consts::TAU)
            .expect("full-turn revolve builds a disc");
        let vol = b.volume(disc).expect("OCCT measures the disc volume");
        let expected = std::f64::consts::PI * 20.0 * 20.0 * 6.0;
        assert!(
            (vol - expected).abs() < expected * 1e-3,
            "full-turn revolve volume {vol} should be the analytic disc {expected}"
        );
        // Degenerate section / angle: a clean Err, never a crash. Non-positive
        // width/height, +Infinity (a bare `> 0` would let it through), NaN, a
        // non-positive angle, and an angle beyond a full turn are all rejected.
        assert!(b.revolve(-1.0, 6.0, std::f64::consts::PI).is_err());
        assert!(b.revolve(20.0, 0.0, std::f64::consts::PI).is_err());
        assert!(b.revolve(f64::INFINITY, 6.0, std::f64::consts::PI).is_err());
        assert!(b.revolve(20.0, f64::NAN, std::f64::consts::PI).is_err());
        assert!(b.revolve(20.0, 6.0, 0.0).is_err());
        assert!(b.revolve(20.0, 6.0, -1.0).is_err());
        assert!(b.revolve(20.0, 6.0, 3.0 * std::f64::consts::PI).is_err());
        assert!(b.revolve(20.0, 6.0, f64::INFINITY).is_err());
    }

    #[test]
    fn non_finite_dimensions_are_rejected_not_crashing() {
        // A bare `> 0` guard lets +Infinity through; an infinite diameter would
        // build a radius-Infinity solid that HANGS a later boolean/measurement.
        // NaN was always rejected (NaN > 0 is false); assert both, for cylinder,
        // box, and the STL deflection.
        let mut b = OcctBackend::new();
        assert!(b.cylinder(f64::INFINITY, 5.0).is_err());
        assert!(b.cylinder(5.0, f64::INFINITY).is_err());
        assert!(b.cylinder(f64::NAN, 5.0).is_err());
        assert!(b.box3(f64::INFINITY, 2.0, 3.0).is_err());
        assert!(b.box3(1.0, f64::NAN, 3.0).is_err());
    }

    #[test]
    fn non_finite_translate_offset_is_rejected_not_a_segfault() {
        // A NaN/Infinity translate offset positions a shape at a non-finite
        // coordinate; feeding that into distance()/common_volume() FAULTS (SIGSEGV)
        // deep inside OCCT — an OS signal that bypasses every C++ catch. The shim
        // must reject the offset at the boundary so it surfaces as a clean Err and
        // the process survives. (If this regresses, the test process dies with
        // SIGSEGV rather than failing an assert — which is itself the signal.)
        let mut b = OcctBackend::new();
        let a = b.cylinder(2.0, 2.0).expect("a");
        let c = b.cylinder(2.0, 2.0).expect("c");
        assert!(b.translate(c, f64::NAN, 0.0, 0.0).is_err());
        assert!(b.translate(c, f64::INFINITY, 0.0, 0.0).is_err());
        assert!(b.translate(c, 0.0, f64::NEG_INFINITY, 0.0).is_err());
        // A finite offset still works, and measuring the placed shape is fine.
        let placed = b.translate(c, 10.0, 0.0, 0.0).expect("finite translate");
        assert!(b.distance(a, placed).is_ok());
        assert!(b.common_volume(a, placed).is_ok());
    }

    #[test]
    fn out_of_range_handle_is_an_error() {
        let mut b = OcctBackend::new();
        assert!(b.cut(Handle(99), Handle(100)).is_err());
    }

    // ---- M11: render_shaded — the PROOF that offscreen GL runs under cargo test ----
    //
    // The critical step-1 gate: the OCCT shaded-render op (V3d_View::ToPixMap over an
    // OpenGl_GraphicDriver) must link AND actually run a GL render INSIDE the parallel
    // `cargo test` harness — not just in a standalone binary. Build a box with a
    // through-bore, render it at an iso direction into a 200x150 RGB raster, and assert
    // the render produced real, varied, deterministic content. If offscreen GL could not
    // initialize in the harness this test would Err/panic loudly — exactly the signal
    // the feature design needs before wiring the rest of the pipeline.
    #[test]
    fn render_shaded_runs_a_real_gl_render_under_cargo_test() {
        // A 40x30x10 box with a Ø12 bore cut through it (the hole is the interesting
        // case — a correct render shows it as a real hole, not a painted-over disc).
        let mut b = OcctBackend::new();
        let blank = b.box3(40.0, 30.0, 10.0).expect("box");
        let bore = b.cylinder(12.0, 20.0).expect("bore cutter");
        // Center the bore on the box top and overshoot through it.
        let bore = b.translate(bore, 20.0, 15.0, -5.0).expect("place bore");
        let part = b.cut(blank, bore).expect("cut the bore");

        // Iso direction (+X, -Y, +Z) with page-up +Z — the standard iso the line drawing
        // uses, so the shaded render reads the same way.
        let (w, hgt) = (200u32, 150u32);
        let rgb = b
            .render_shaded(part, 1.0, -1.0, 1.0, 0.0, 0.0, 1.0, w, hgt)
            .expect("render_shaded must run a real GL render under cargo test");

        // (1) Exact RGB length.
        let expected = (w as usize) * (hgt as usize) * 3;
        assert_eq!(
            rgb.len(),
            expected,
            "render_shaded must return exactly w*hgt*3 RGB bytes"
        );

        // (2) NON-BLANK: a real shaded render has variation (shading + edges + the white
        // background), so the bytes are not all one value. An all-identical buffer would
        // mean the GL render produced nothing.
        let min = *rgb.iter().min().expect("non-empty raster");
        let max = *rgb.iter().max().expect("non-empty raster");
        assert!(
            min != max,
            "a real shaded render has pixel variation (min {min} != max {max}); \
             an all-identical buffer means GL rendered nothing"
        );

        // (3) DETERMINISM on THIS machine: a second identical render yields the same
        // bytes (same driver + same scene => same pixels). The determinism caveat is
        // cross-PLATFORM, not same-machine; this asserts the per-machine guarantee.
        let rgb2 = b
            .render_shaded(part, 1.0, -1.0, 1.0, 0.0, 0.0, 1.0, w, hgt)
            .expect("second render_shaded");
        assert_eq!(
            rgb, rgb2,
            "the same scene + view must render bit-identically on this machine"
        );

        // (4) Guarded failures, never panics: a zero direction and a bad handle are clean
        // Errs (the mutex + 3-arm catch keep GL faults out of the process).
        assert!(
            b.render_shaded(part, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, w, hgt)
                .is_err(),
            "a zero view direction is a clean Err, not a crash"
        );
        assert!(
            b.render_shaded(Handle(9999), 1.0, -1.0, 1.0, 0.0, 0.0, 1.0, w, hgt)
                .is_err(),
            "an out-of-range handle is a clean Err, not a crash"
        );
        assert!(
            b.render_shaded(part, 1.0, -1.0, 1.0, 0.0, 0.0, 1.0, 0, hgt)
                .is_err(),
            "a zero-width raster is a clean Err, not a crash"
        );
    }

    // Value: protects=a part whose flat faces are skewed bilinear B-spline patches (a tapered loft's trapezoid sides) keeps its collision mesh, with a deviation still bounded by the measured surface; fails_when=collision_mesh takes BRepMesh's figure for a provably planar face, whose in-plane parametric offset rejects the whole mesh (every sweep of the part then runs the kernel); why_new=the formwork's ruled panels lost their meshes when BRepMesh's figure was added; seam=none; no_claim=does not prove a curved face's figure (kept as before).
    #[test]
    fn a_tapered_loft_keeps_its_collision_mesh() {
        use datum_core::geom::GeometryBackend;
        let mut b = OcctBackend::new();
        // A 40 x 20 rectangle lofted to an offset 10 x 4 one 25 mm up: four flat trapezoid
        // sides, each a bilinear 2 x 2-pole patch with a skewed parametrization.
        let lo = b
            .profile(&[(-20.0, -10.0), (20.0, -10.0), (20.0, 10.0), (-20.0, 10.0)])
            .expect("profile");
        let hi = b
            .profile(&[(-1.0, -2.0), (9.0, -2.0), (9.0, 2.0), (-1.0, 2.0)])
            .expect("profile");
        let hi = b.translate(hi, 0.0, 0.0, 25.0).expect("move");
        let horn = b.loft(&[lo, hi]).expect("loft");
        let inst = b
            .collision_mesh(horn)
            .expect("a planar-sided loft keeps its collision mesh");
        assert!(
            inst.mesh.deviation <= datum_core::collide::MESH_DEFLECTION_MM + 1e-3,
            "its deviation stays at the meshing deflection: {}",
            inst.mesh.deviation
        );
        // A curved body keeps BRepMesh's figure: a sphere's mesh deviates by about the
        // deflection, never 0.
        let ball = b.sphere(10.0).expect("sphere");
        let m = b.collision_mesh(ball).expect("a sphere mesh");
        assert!(
            m.mesh.deviation > 1e-4,
            "a sphere's deviation is real: {}",
            m.mesh.deviation
        );
    }

    // Value: protects=the collision mesh carries each planar face's PROVEN band from the kernel: a big flat face resting flush on another is a contact on the meshes even when a curved face elsewhere gives the mesh a real deviation — a real contact, as the kernel's separation says — while a part with a loose face beside its solid still has no mesh at all (every pose of it the kernel's); fails_when=the shim's face bands are lost or misaligned with the triangles (the flush pose stays undecided), or an open surface is meshed after all (a pose the kernel cannot measure or measures as a collision is passed on the meshes); why_new=the Verschalung's boards resting on its head went to the kernel at every motion sample; seam=collision_mesh_of → collision_instance → CollisionMesh::with_bands; no_claim=does not prove the bands' values (planar_face_bound's).
    #[test]
    fn collision_meshes_carry_face_bands() {
        use datum_core::collide::{judge_overlap, Verdict};
        use datum_core::geom::GeometryBackend;
        let mut b = OcctBackend::new();
        // A 100 x 100 x 10 plate with a ball on a far corner (a curved face: a real
        // deviation), an 80 x 80 board resting flush on it.
        let plate = b.box3(100.0, 100.0, 10.0).expect("box");
        let ball = b.sphere(6.0).expect("sphere");
        let ball = b.translate(ball, 100.0, 100.0, 10.0).expect("move");
        let plate = b.fuse(plate, ball).expect("fuse");
        let board = b.box3(80.0, 80.0, 10.0).expect("box");
        let board = b.translate(board, 10.0, 10.0, 10.0).expect("move");
        let mp = b.collision_mesh(plate).expect("plate mesh");
        let mb = b.collision_mesh(board).expect("board mesh");
        assert!(mp.mesh.deviation > 1e-4, "{}", mp.mesh.deviation);
        // The kernel reads the pose as a contact too.
        let kernel = b.separation(board, plate).expect("separation");
        assert!(kernel <= 1e-6, "{kernel}");
        for (x, y) in [(&mb, &mp), (&mp, &mb)] {
            let (v, bound) = judge_overlap(x, y, 1e-2, 2.0);
            assert_eq!(v, Verdict::Touch);
            assert!(bound <= 1e-2, "{bound}");
        }
        // A 10 mm cube with a loose 2 x 10 face beside it (a compound: the face belongs to no
        // solid), and with an open tray of three faces: no mesh, the kernel's.
        let patch = |b: &mut OcctBackend, p: [[f64; 3]; 4]| b.surface_patch(2, &p).expect("patch");
        let cube = b.box3(10.0, 10.0, 10.0).expect("box");
        let loose = patch(
            &mut b,
            [
                [12.0, 0.0, 5.0],
                [14.0, 0.0, 5.0],
                [12.0, 10.0, 5.0],
                [14.0, 10.0, 5.0],
            ],
        );
        let part = b.compound(&[cube, loose]).expect("compound");
        assert!(b.collision_mesh(part).is_none());
        let cube = b.box3(10.0, 10.0, 10.0).expect("box");
        let floor = patch(
            &mut b,
            [
                [20.0, 0.0, 0.0],
                [30.0, 0.0, 0.0],
                [20.0, 10.0, 0.0],
                [30.0, 10.0, 0.0],
            ],
        );
        let left = patch(
            &mut b,
            [
                [20.0, 0.0, 0.0],
                [20.0, 10.0, 0.0],
                [20.0, 0.0, 10.0],
                [20.0, 10.0, 10.0],
            ],
        );
        let right = patch(
            &mut b,
            [
                [30.0, 0.0, 0.0],
                [30.0, 10.0, 0.0],
                [30.0, 0.0, 10.0],
                [30.0, 10.0, 10.0],
            ],
        );
        let tray = b.compound(&[cube, floor, left, right]).expect("compound");
        assert!(b.collision_mesh(tray).is_none());
    }

    // Value: protects=a part with non-solid geometry beside its solids (a loose face, an open tray, a closed free shell) gets a mesh of its SOLIDS alone together with a PROVEN box enclosing ALL of that geometry — the closed shell and its every face, edge and vertex included — in the frame the part is placed in, the mesh exactly the solid's own (the same triangles, the same deviation), while a part without non-solid geometry gets none (its own mesh is the whole part's); fails_when=a free face, edge or closed shell is missed by the box (the motion check would then let the solids' mesh stand for a clip that holds it: a pose the kernel cannot measure, or measures as a collision with a closed shell, passed on the meshes), the box is taken before the placement, or a solid part gets a solids-only mesh beside its own; why_new=no part had a solids-only mesh before; seam=OcctBackend::solids_collision_mesh → loose_geometry / solids_collision_mesh (shim); no_claim=does not prove sound_atom_box itself (the separation engine's).
    #[test]
    fn a_part_with_loose_geometry_has_a_solids_mesh_and_a_proven_box_of_the_rest() {
        use datum_core::geom::GeometryBackend;
        let mut b = OcctBackend::new();
        let patch = |b: &mut OcctBackend, p: [[f64; 3]; 4]| b.surface_patch(2, &p).expect("patch");
        let inside = |outer: &datum_core::geom::BBox, inner: [[f64; 3]; 2]| {
            (0..3).all(|k| outer.min[k] <= inner[0][k] && inner[1][k] <= outer.max[k])
        };
        // A solid alone: no solids-only mesh (its own mesh is the whole part's).
        let cube = b.box3(10.0, 10.0, 10.0).expect("box");
        let own = b.collision_mesh(cube).expect("a cube's mesh");
        assert!(b.solids_collision_mesh(cube).is_none());
        // A cube with a loose 2 x 10 face beside it: no mesh of its own; the cube's mesh and
        // a box round the face (not reaching the cube).
        let loose = patch(
            &mut b,
            [
                [12.0, 0.0, 5.0],
                [14.0, 0.0, 5.0],
                [12.0, 10.0, 5.0],
                [14.0, 10.0, 5.0],
            ],
        );
        let part = b.compound(&[cube, loose]).expect("compound");
        assert!(b.collision_mesh(part).is_none());
        let s = b.solids_collision_mesh(part).expect("a solids-only mesh");
        assert_eq!(s.mesh.mesh.triangle_count(), own.mesh.triangle_count());
        assert_eq!(s.mesh.mesh.deviation, own.mesh.deviation);
        assert!(
            inside(&s.loose, [[12.0, 0.0, 5.0], [14.0, 10.0, 5.0]]),
            "{:?}",
            s.loose
        );
        assert!(
            s.loose.min[0] > 11.0 && s.loose.max[0] < 15.0,
            "{:?}",
            s.loose
        );
        // Placed elsewhere: the box moves with the part, the mesh is the moved part's.
        let moved = b.translate(part, 100.0, -50.0, 7.0).expect("move");
        let m = b.solids_collision_mesh(moved).expect("a solids-only mesh");
        assert!(
            inside(&m.loose, [[112.0, -50.0, 12.0], [114.0, -40.0, 12.0]]),
            "{:?}",
            m.loose
        );
        assert!(
            m.loose.min[0] > 111.0 && m.loose.max[0] < 115.0,
            "{:?}",
            m.loose
        );
        let wb = m.mesh.world_box();
        assert!(
            (wb.min[0] - 100.0).abs() < 1e-9 && (wb.max[2] - 17.0).abs() < 1e-9,
            "{wb:?}"
        );
        // A closed free shell (a watertight STL: a sewn shell, no solid) far from the cube,
        // and the loose face: the box covers both, the shell's every face.
        let dir = std::env::temp_dir().join(format!("datum_solids_mesh_{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("scratch dir");
        let stl = dir.join("shell.stl");
        let quad = |c: [[f64; 3]; 4], n: [f64; 3]| {
            let mut s = String::new();
            for tri in [[c[0], c[1], c[2]], [c[0], c[2], c[3]]] {
                s.push_str(&format!(
                    "facet normal {} {} {}\n outer loop\n",
                    n[0], n[1], n[2]
                ));
                for v in tri {
                    s.push_str(&format!("  vertex {} {} {}\n", v[0], v[1], v[2]));
                }
                s.push_str(" endloop\nendfacet\n");
            }
            s
        };
        let (x0, y0, z0, x1, y1, z1) = (40.0, 40.0, 40.0, 50.0, 60.0, 70.0);
        let mut text = String::from("solid shell\n");
        for (c, n) in [
            (
                [[x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]],
                [0.0, 0.0, -1.0],
            ),
            (
                [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
                [0.0, 0.0, 1.0],
            ),
            (
                [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]],
                [0.0, -1.0, 0.0],
            ),
            (
                [[x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]],
                [0.0, 1.0, 0.0],
            ),
            (
                [[x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]],
                [-1.0, 0.0, 0.0],
            ),
            (
                [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]],
                [1.0, 0.0, 0.0],
            ),
        ] {
            text.push_str(&quad(c, n));
        }
        text.push_str("endsolid shell\n");
        std::fs::write(&stl, text).expect("write STL");
        let (shell, _) = b.import_stl(&stl).expect("import STL");
        let part = b.compound(&[cube, loose, shell]).expect("compound");
        assert!(b.collision_mesh(part).is_none());
        let s = b.solids_collision_mesh(part).expect("a solids-only mesh");
        assert_eq!(s.mesh.mesh.triangle_count(), own.mesh.triangle_count());
        assert!(
            inside(&s.loose, [[12.0, 0.0, 5.0], [50.0, 60.0, 70.0]]),
            "{:?}",
            s.loose
        );
        // The closed shell alone beside the cube: still non-solid geometry, boxed whole.
        let part = b.compound(&[cube, shell]).expect("compound");
        let s = b.solids_collision_mesh(part).expect("a solids-only mesh");
        assert!(
            inside(&s.loose, [[40.0, 40.0, 40.0], [50.0, 60.0, 70.0]]),
            "{:?}",
            s.loose
        );
        assert!(s.loose.min[0] > 39.0, "{:?}", s.loose);
        let _ = std::fs::remove_dir_all(&dir);
    }

    // ---- triangulate — the in-process triangle-mesh getter ----
    //
    // This is the proof that `triangulate` meshes a real solid through the same
    // deflection-based tessellation `write_stl` uses and returns valid, in-range,
    // correctly-placed triangles.
    #[test]
    fn triangulate_returns_an_in_range_mesh_matching_the_cube_bbox() {
        // A 20 x 30 x 40 mm box: a closed solid with 6 planar faces, so a correct mesh
        // has at least 6 faces x 2 = 12 triangles, and its axis-aligned bounding box is
        // exactly the box's dimensions.
        let (sx, sy, sz) = (20.0_f64, 30.0_f64, 40.0_f64);
        let mut b = OcctBackend::new();
        let cube = b.box3(sx, sy, sz).expect("box");

        let mesh = b.triangulate(cube, 0.1).expect("triangulate the cube");

        // (1) Non-empty: a built solid meshes to real vertices and triangles.
        assert!(!mesh.positions.is_empty(), "the mesh must have vertices");
        assert!(!mesh.tris.is_empty(), "the mesh must have triangles");

        // (2) A closed solid cube has at least 12 triangles (6 faces x 2).
        assert!(
            mesh.tris.len() >= 12,
            "a closed cube meshes to >= 12 triangles, got {}",
            mesh.tris.len()
        );

        // (3) Every triangle index addresses a real vertex (no out-of-range index).
        let n = mesh.positions.len();
        for (t, tri) in mesh.tris.iter().enumerate() {
            for &i in tri {
                assert!(
                    (i as usize) < n,
                    "triangle {t} index {i} is out of range (only {n} vertices)"
                );
            }
        }

        // (4) The mesh axis-aligned bounding box equals the cube's box dimensions (the
        // cube's bbox IS its dimensions). The box is built from the origin, so its bbox
        // spans [0, sx] x [0, sy] x [0, sz]. A meshed planar box is exact at its corners,
        // so a tight tolerance holds.
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for p in &mesh.positions {
            for k in 0..3 {
                min[k] = min[k].min(p[k]);
                max[k] = max[k].max(p[k]);
            }
        }
        let dims = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
        let tol = 1e-6;
        assert!(
            (dims[0] - sx).abs() < tol,
            "mesh bbox X span {} should equal the box dx {sx}",
            dims[0]
        );
        assert!(
            (dims[1] - sy).abs() < tol,
            "mesh bbox Y span {} should equal the box dy {sy}",
            dims[1]
        );
        assert!(
            (dims[2] - sz).abs() < tol,
            "mesh bbox Z span {} should equal the box dz {sz}",
            dims[2]
        );

        // (5) Guarded failures, never panics: a non-finite/non-positive deflection and an
        // out-of-range handle are clean Errs (matching how write_stl gates failures).
        assert!(
            b.triangulate(cube, 0.0).is_err(),
            "a zero deflection is a clean Err, not a crash"
        );
        assert!(
            b.triangulate(cube, f64::INFINITY).is_err(),
            "a non-finite deflection is a clean Err, not a crash"
        );
        assert!(
            b.triangulate(Handle(9999), 0.1).is_err(),
            "an out-of-range handle is a clean Err, not a crash"
        );
    }

    // Value: protects=an exported mesh (STL, 3MF) lies within `--deflection` of the exact
    // surface everywhere, not only along its edges — what a CAD export tolerance promises;
    // fails_when=BRepMesh's sphere grid is taken as it comes (its quad diagonals and centres
    // stray about twice the deflection: 0.021 mm at 0.01) or the refinement is dropped;
    // why_new=the 0.01 mm default exposed it; seam=shim `mesh_for_export`.
    #[test]
    fn an_exported_mesh_stays_within_its_deflection_of_a_sphere() {
        let r = 10.0_f64;
        for deflection in [0.1, 0.01] {
            let mut b = OcctBackend::new();
            let ball = b.sphere(2.0 * r).expect("sphere");
            let mesh = b.triangulate(ball, deflection).expect("triangulate");
            // Dense samples over every triangle, against the exact sphere (centred at the
            // origin): the triangle's farthest point from it.
            let mut worst = 0.0_f64;
            for t in &mesh.tris {
                let [a, bb, c] = t.map(|i| mesh.positions[i as usize]);
                for i in 0..=10 {
                    for j in 0..=(10 - i) {
                        let (u, w) = (f64::from(i) / 10.0, f64::from(j) / 10.0);
                        let p: [f64; 3] =
                            std::array::from_fn(|k| a[k] + u * (bb[k] - a[k]) + w * (c[k] - a[k]));
                        let d = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
                        worst = worst.max((r - d).abs());
                    }
                }
            }
            assert!(
                worst <= deflection,
                "deflection {deflection}: the mesh strays {worst:.5} mm from the sphere"
            );
        }
    }

    // ---- Pillar 5: import_step / import_stl round-trips --------------------

    #[test]
    fn step_export_import_roundtrips_the_box_volume() {
        // Build a 20 x 20 x 20mm box (volume 8000 mm³), export it to STEP, then
        // IMPORT it back through STEPControl_Reader and measure: the re-read solid's
        // volume matches the original within a tolerance. Proves the read path is the
        // inverse of the write path, end-to-end through the real kernel.
        let step = tmp("import_roundtrip_box.step");
        let mut b = OcctBackend::new();
        let cube = b.box3(20.0, 20.0, 20.0).expect("box");
        let v_orig = b.volume(cube).expect("orig volume");
        assert!(
            (v_orig - 8000.0).abs() < 1.0,
            "20mm cube ~ 8000 mm³, got {v_orig}"
        );
        b.write_step(cube, &step).expect("write step");

        // Fresh backend: import into a clean arena (no leftover handles).
        let mut b2 = OcctBackend::new();
        let (imported, hash) = b2.import_step(&step).expect("import step");
        let v_read = b2.volume(imported).expect("read volume");
        assert!(
            (v_read - v_orig).abs() < 1.0,
            "imported volume {v_read} must match the exported box volume {v_orig}"
        );
        assert_eq!(hash.len(), 16, "FNV-1a content hash is 16 hex chars");
        let _ = std::fs::remove_file(&step);
    }

    #[test]
    fn concurrent_first_step_io_does_not_race_occts_global_init() {
        // Regression for the ~3 % parallel-test SIGSEGV: OCCT builds its STEP
        // controller registry lazily (`STEPControl_Controller::Init()`, an unlocked
        // check-then-insert), so the FIRST readers/writers constructed on several
        // threads at once corrupted it. Every backend is created first, then all
        // threads hit STEP write + read at the same instant. Run alone (a fresh
        // process, so this IS the first STEP use) it crashed the old shim most runs.
        const N: usize = 16;
        let barrier = std::sync::Arc::new(std::sync::Barrier::new(N));
        let threads: Vec<_> = (0..N)
            .map(|i| {
                let barrier = barrier.clone();
                std::thread::spawn(move || {
                    let mut b = OcctBackend::new();
                    let cube = b.box3(1.0 + i as f64, 2.0, 3.0).expect("box");
                    let path = tmp(&format!("race_{}_{i}.step", std::process::id()));
                    barrier.wait();
                    b.write_step(cube, &path).expect("write step");
                    let (_h, hash) = b.import_step(&path).expect("read step");
                    assert_eq!(hash.len(), 16);
                    let _ = std::fs::remove_file(&path);
                })
            })
            .collect();
        for t in threads {
            t.join().expect("a STEP thread panicked");
        }
    }

    // ---- kernel signal dispositions: tests that need a FRESH process ------------------
    //
    // What the kernel does to the process's signal handling can only be observed in a
    // process of its own, so each regression below runs an `#[ignore]`d CHILD test in a
    // fresh copy of this binary (`current_exe() --ignored --exact <child>`) and asserts
    // how that child ended.

    /// Run the ignored test `child` alone in a fresh process; return how it ended. A
    /// child still running after two minutes is killed and reported as hung.
    fn run_child_test(child: &str) -> std::process::Output {
        use std::process::{Command, Stdio};
        let exe = std::env::current_exe().expect("the test binary's path");
        let mut proc = Command::new(exe)
            .args([
                "--ignored",
                "--exact",
                child,
                "--test-threads=1",
                "--nocapture",
            ])
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn the child test process");
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(120);
        while proc.try_wait().expect("poll the child").is_none() {
            if std::time::Instant::now() > deadline {
                let _ = proc.kill();
                let out = proc.wait_with_output().expect("reap the killed child");
                panic!(
                    "{child} HUNG (killed after 120 s):\n{}",
                    String::from_utf8_lossy(&out.stderr)
                );
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        proc.wait_with_output().expect("collect the child's output")
    }

    #[test]
    #[ignore = "child process of a_fault_outside_the_kernel_ends_the_process_with_that_signal"]
    fn fault_outside_the_kernel_child() {
        let mut b = OcctBackend::new();
        b.box3(1.0, 2.0, 3.0).expect("box");
        // A real memory fault in code no OCCT handler frame covers (address 0x10 is never
        // mapped).
        let v = unsafe { std::ptr::read_volatile(std::ptr::without_provenance::<u8>(0x10)) };
        println!("unreachable: read {v}");
    }

    #[test]
    fn a_fault_outside_the_kernel_ends_the_process_with_that_signal() {
        // Regression for the SIGSEGV cascade / hung test binary: OCCT's signal handler
        // used to catch EVERY fault and, finding no OCCT handler frame on the faulting
        // thread, print "*** Abort ***" and call exit(1) from inside the handler while
        // other threads were still in the kernel (exit then destroyed the kernel's
        // statics under them). A fault outside OCCT's guarded regions must now end the
        // process at once, with the signal itself.
        use std::os::unix::process::ExitStatusExt;
        let out = run_child_test("tests::fault_outside_the_kernel_child");
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert_eq!(
            out.status.signal(),
            Some(libc::SIGSEGV),
            "the faulting child must die of SIGSEGV, not {:?}:\n{stderr}",
            out.status
        );
        assert!(
            !stderr.contains("*** Abort ***"),
            "OCCT's handler must not turn the fault into exit():\n{stderr}"
        );
    }

    #[test]
    #[ignore = "child process of creating_a_backend_leaves_ctrl_c_working"]
    fn ctrl_c_after_a_backend_child() {
        // Start from an interactive process's SIGINT disposition (the default action) — a
        // test run launched as a background job inherits SIGINT as IGNORED.
        unsafe { libc::signal(libc::SIGINT, libc::SIG_DFL) };
        let mut b = OcctBackend::new();
        b.box3(1.0, 2.0, 3.0).expect("box");
        // Interrupt this process the way Ctrl-C does. Reaching the end means the kernel
        // swallowed it.
        unsafe { libc::raise(libc::SIGINT) };
        std::thread::sleep(std::time::Duration::from_secs(5));
    }

    #[test]
    fn creating_a_backend_leaves_ctrl_c_working() {
        // `OSD::SetSignal` installs a SIGINT handler that only arms a flag, so once the
        // first backend existed, Ctrl-C no longer stopped `datum` (or a test run). The
        // backend must leave SIGINT's disposition alone.
        use std::os::unix::process::ExitStatusExt;
        let out = run_child_test("tests::ctrl_c_after_a_backend_child");
        assert_eq!(
            out.status.signal(),
            Some(libc::SIGINT),
            "SIGINT must still terminate the process, got {:?}",
            out.status
        );
    }

    #[test]
    fn a_part_step_export_is_byte_identical_across_two_writes() {
        // `build -o part.step` must not stamp the wall clock: the FILE_NAME header is
        // pinned (like the assembled export), so two exports of the same shape from two
        // backends, a second apart, are byte-identical.
        let step = tmp("deterministic_part.step");
        let write = || -> Vec<u8> {
            let mut b = OcctBackend::new();
            let cube = b.box3(10.0, 12.0, 14.0).expect("box");
            b.write_step(cube, &step).expect("write step");
            std::fs::read(&step).expect("read back")
        };
        let first = write();
        std::thread::sleep(std::time::Duration::from_millis(1100));
        let second = write();
        let text = String::from_utf8_lossy(&first);
        assert!(
            text.contains("'1970-01-01T00:00:00'"),
            "pinned time stamp:\n{text}"
        );
        assert!(
            text.contains("PRODUCT('datum_occt_test_deterministic_part'"),
            "the product is named after the file, not a per-process counter:\n{text}"
        );
        assert!(
            text.contains("FILE_NAME('datum_occt_test_deterministic_part.step'"),
            "the header names the output file:\n{text}"
        );
        assert!(
            first == second,
            "two exports of the same part must be byte-identical"
        );
        let _ = std::fs::remove_file(&step);
    }

    #[test]
    fn import_content_hash_is_deterministic_across_two_reads() {
        // The content hash of the SAME file bytes is identical across two reads (the
        // determinism / content-addressing rule §4.2 — never a randomly-seeded
        // hasher). Two separate backends read the same exported STEP; same hash.
        let step = tmp("import_hash_box.step");
        let mut b = OcctBackend::new();
        let cube = b.box3(10.0, 12.0, 14.0).expect("box");
        b.write_step(cube, &step).expect("write step");

        let mut b1 = OcctBackend::new();
        let (_h1, hash1) = b1.import_step(&step).expect("import 1");
        let mut b2 = OcctBackend::new();
        let (_h2, hash2) = b2.import_step(&step).expect("import 2");
        assert_eq!(hash1, hash2, "the same bytes must hash to the same value");
        let _ = std::fs::remove_file(&step);
    }

    #[test]
    fn importing_a_missing_step_is_an_error_not_a_crash() {
        // A missing/unreadable file fails cleanly as an Err (mapped to E0445
        // upstream), never a panic or a null shape.
        let missing = tmp("definitely_missing_asset.step");
        let _ = std::fs::remove_file(&missing);
        let mut b = OcctBackend::new();
        assert!(
            b.import_step(&missing).is_err(),
            "a missing STEP asset must be a clean Err"
        );
    }

    #[test]
    fn importing_a_malformed_step_is_an_error_not_a_crash() {
        // A present-but-garbage STEP file is rejected by the reader (the IsDone /
        // TransferRoots gate), surfacing as a clean Err — never a half/null shape.
        let bad = tmp("malformed_asset.step");
        std::fs::write(&bad, b"this is not a valid STEP file at all\n").expect("write garbage");
        let mut b = OcctBackend::new();
        assert!(
            b.import_step(&bad).is_err(),
            "a malformed STEP must be a clean Err, never a panic"
        );
        let _ = std::fs::remove_file(&bad);
    }

    #[test]
    fn stl_export_import_roundtrips_a_solid() {
        // Export a box to STL (a triangle mesh), then import it back via
        // StlAPI_Reader. The re-read mesh is a non-null, measurable solid (a mesh has
        // a positive bbox volume), and the content hash is well-formed.
        let stl = tmp("import_roundtrip_box.stl");
        let mut b = OcctBackend::new();
        let cube = b.box3(15.0, 15.0, 15.0).expect("box");
        let tris = b.write_stl(cube, &stl, 0.1).expect("write stl");
        assert!(tris > 0, "the box meshes to triangles");

        let mut b2 = OcctBackend::new();
        let (imported, hash) = b2.import_stl(&stl).expect("import stl");
        let v_read = b2.volume(imported).expect("read mesh volume");
        assert!(
            v_read > 0.0,
            "the imported mesh has positive volume, got {v_read}"
        );
        assert_eq!(hash.len(), 16, "FNV-1a content hash is 16 hex chars");
        let _ = std::fs::remove_file(&stl);
    }

    // ---- Pillar 5 Phase 3: measure_mate resolves + measures a mate feature -

    #[test]
    fn measure_mate_outer_measures_the_plug_diameter() {
        // A Ø12 x 18mm cylinder exported + re-imported: its dominant OUTER mating
        // envelope (`mate_outer`, code 0) is the Ø12 cylindrical face, MEASURED off the
        // real B-rep (the author never types the foreign size). Determinism caveat: a
        // tolerance band, never bit-exact.
        let step = tmp("measure_mate_plug.step");
        let mut b = OcctBackend::new();
        let plug = b.cylinder(12.0, 18.0).expect("plug");
        b.write_step(plug, &step).expect("write step");

        let mut b2 = OcctBackend::new();
        let (imported, _h) = b2.import_step(&step).expect("import");
        let m = b2.measure_mate(imported, 0).expect("measure mate_outer");
        assert!(
            (m.diameter - 12.0).abs() < 1e-3,
            "mate_outer Ø should measure ~12mm, got {}",
            m.diameter
        );
        assert!(m.depth > 0.0, "a cylindrical mate has a positive depth");
        let _ = std::fs::remove_file(&step);
    }

    #[test]
    fn measure_mate_is_deterministic_across_two_reads() {
        // The SAME part measures the SAME mate Ø across two independent imports (the §3
        // canonical resolution, never TopExp order).
        let step = tmp("measure_mate_det.step");
        let mut b = OcctBackend::new();
        let plug = b.cylinder(9.0, 14.0).expect("plug");
        b.write_step(plug, &step).expect("write step");

        let mut b1 = OcctBackend::new();
        let (i1, _) = b1.import_step(&step).expect("import 1");
        let m1 = b1.measure_mate(i1, 0).expect("measure 1");
        let mut b2 = OcctBackend::new();
        let (i2, _) = b2.import_step(&step).expect("import 2");
        let m2 = b2.measure_mate(i2, 0).expect("measure 2");
        assert!(
            (m1.diameter - m2.diameter).abs() < 1e-9,
            "the same part must measure the same mate Ø: {} vs {}",
            m1.diameter,
            m2.diameter
        );
        let _ = std::fs::remove_file(&step);
    }

    #[test]
    fn measure_mate_face_measures_a_planar_seating_face() {
        // A box has planar faces but no cylinder: `mate_face` (code 2) resolves the
        // largest planar seating face; `mate_outer` (code 0) finds no analytic cylinder
        // and is a clean Err (E0450).
        let step = tmp("measure_mate_box.step");
        let mut b = OcctBackend::new();
        let cube = b.box3(20.0, 20.0, 20.0).expect("box");
        b.write_step(cube, &step).expect("write step");

        let mut b2 = OcctBackend::new();
        let (imported, _) = b2.import_step(&step).expect("import");
        let face = b2
            .measure_mate(imported, 2)
            .expect("box has a planar seating face");
        assert!(
            face.diameter > 0.0,
            "a planar mate has a positive inscribed Ø"
        );
        // A box has no analytic cylinder, so mate_outer is a clean Err, never a guess.
        assert!(
            b2.measure_mate(imported, 0).is_err(),
            "a box has no cylindrical mate_outer feature"
        );
        let _ = std::fs::remove_file(&step);
    }

    // ---- Pillar 5 Phase 2: the imported solid as a boolean operand --------

    #[test]
    fn an_imported_solid_is_a_first_class_boolean_operand() {
        // Phase 2: an imported B-rep is an ordinary `cut`/`fuse` operand at the KERNEL
        // level. Export a 20mm cube, re-import it, then (a) CUT a smaller box out of it
        // — the result has LESS volume than the cube — and (b) FUSE an overlapping box
        // onto it — the result has MORE volume than the cube alone. The foreign handle
        // behaves exactly like a built one; no special-casing.
        let step = tmp("import_boolean_operand.step");
        let mut b = OcctBackend::new();
        let cube = b.box3(20.0, 20.0, 20.0).expect("box");
        b.write_step(cube, &step).expect("write step");

        let mut b2 = OcctBackend::new();
        let (imported, _hash) = b2.import_step(&step).expect("import step");
        let v_imported = b2.volume(imported).expect("imported volume");

        // (a) CUT a 10mm cutter out of the imported solid -> strictly less volume.
        let cutter = b2.box3(10.0, 10.0, 30.0).expect("cutter");
        let bored = b2
            .cut(imported, cutter)
            .expect("cut against an imported solid");
        let v_bored = b2.volume(bored).expect("bored volume");
        assert!(
            v_bored < v_imported,
            "cutting the imported solid must remove material: {v_bored} < {v_imported}"
        );

        // (b) FUSE an overlapping box onto a FRESH import -> strictly more volume.
        let mut b3 = OcctBackend::new();
        let (imported2, _h) = b3.import_step(&step).expect("re-import step");
        let v_imported2 = b3.volume(imported2).expect("imported2 volume");
        let extra = b3.box3(20.0, 20.0, 20.0).expect("extra");
        let shifted = b3.translate(extra, 10.0, 0.0, 0.0).expect("translate");
        let fused = b3
            .fuse(imported2, shifted)
            .expect("fuse with an imported solid");
        let v_fused = b3.volume(fused).expect("fused volume");
        assert!(
            v_fused > v_imported2,
            "fusing onto the imported solid must add material: {v_fused} > {v_imported2}"
        );
        let _ = std::fs::remove_file(&step);
    }

    // ---- Swept-channel cutter: prism_solid / bounding_extent --------------------

    #[test]
    fn prism_solid_sweeps_a_solid_into_a_channel_with_volume() {
        // Sweeping a SOLID along a vector traces out a channel whose volume EXCEEDS
        // the input (the solid plus the prism of its silhouette). Sweep a 10x10x10 box
        // 20mm along +X: the result is a 30x10x10 channel (volume 3000), strictly more
        // than the 1000 input. (We only assert it grew + is a valid measured solid.)
        let mut b = OcctBackend::new();
        let cube = b.box3(10.0, 10.0, 10.0).expect("box");
        let v_in = b.volume(cube).expect("input volume");
        let swept = b.prism_solid(cube, 20.0, 0.0, 0.0).expect("prism_solid +X");
        let v_swept = b.volume(swept).expect("swept volume");
        assert!(
            v_swept > v_in,
            "a swept solid must enclose more than the input: {v_swept} > {v_in}"
        );
        let expected = 30.0 * 10.0 * 10.0;
        assert!(
            (v_swept - expected).abs() < 1e-3,
            "the swept channel volume should be ~{expected}, got {v_swept}"
        );

        // DETERMINISM: the same sweep yields a bit-identical measured volume.
        let swept2 = b
            .prism_solid(cube, 20.0, 0.0, 0.0)
            .expect("second prism_solid");
        let v_swept2 = b.volume(swept2).expect("second swept volume");
        assert_eq!(
            v_swept, v_swept2,
            "the same sweep must yield the same measured volume"
        );

        // Guarded failures, never panics: a zero/non-finite vector, an out-of-range
        // handle.
        assert!(
            b.prism_solid(cube, 0.0, 0.0, 0.0).is_err(),
            "a zero sweep vector is a clean Err, not a crash"
        );
        assert!(
            b.prism_solid(cube, f64::NAN, 0.0, 0.0).is_err(),
            "a non-finite sweep vector is a clean Err, not a crash"
        );
        assert!(
            b.prism_solid(Handle(99), 1.0, 0.0, 0.0).is_err(),
            "an out-of-range handle is a clean Err, not a crash"
        );
    }

    #[test]
    fn bounding_extent_measures_the_span_along_a_direction() {
        // A 10x20x30 box has extents 10/20/30 along X/Y/Z. A diagonal direction
        // projects all 8 corners; the extent is the box diagonal projection. The
        // axis-aligned extents match within OCCT's bounding-box gap (a small fixed
        // enlargement Bnd_Box adds — ~2e-7 here, not slop in our projection).
        let mut b = OcctBackend::new();
        let bx = b.box3(10.0, 20.0, 30.0).expect("box");
        let ex = b.bounding_extent(bx, 1.0, 0.0, 0.0).expect("extent +X");
        let ey = b.bounding_extent(bx, 0.0, 1.0, 0.0).expect("extent +Y");
        let ez = b.bounding_extent(bx, 0.0, 0.0, 1.0).expect("extent +Z");
        assert!((ex - 10.0).abs() < 1e-3, "X extent should be ~10, got {ex}");
        assert!((ey - 20.0).abs() < 1e-3, "Y extent should be ~20, got {ey}");
        assert!((ez - 30.0).abs() < 1e-3, "Z extent should be ~30, got {ez}");

        // A non-unit direction is normalized internally: +X scaled by 5 gives the same
        // extent.
        let ex5 = b.bounding_extent(bx, 5.0, 0.0, 0.0).expect("extent 5*+X");
        assert_eq!(
            ex, ex5,
            "the direction is normalized: same extent for k*dir"
        );

        // Guarded failures, never panics: a zero/non-finite direction, a bad handle.
        assert!(
            b.bounding_extent(bx, 0.0, 0.0, 0.0).is_err(),
            "a zero direction is a clean Err, not a crash"
        );
        assert!(
            b.bounding_extent(bx, f64::INFINITY, 0.0, 0.0).is_err(),
            "a non-finite direction is a clean Err, not a crash"
        );
        assert!(
            b.bounding_extent(Handle(99), 1.0, 0.0, 0.0).is_err(),
            "an out-of-range handle is a clean Err, not a crash"
        );
    }

    #[test]
    fn measure_bbox_returns_the_exact_corners_of_a_known_box() {
        // A 10x20x5 box built at the origin spans [0,0,0]..[10,20,5]; translating it
        // to a known position shifts both corners rigidly. The exact-geometry box is
        // tight within OCCT's tiny fixed Bnd_Box enlargement (~1e-7), well under 1e-6.
        let mut b = OcctBackend::new();
        let bx = b.box3(10.0, 20.0, 5.0).expect("box");
        let moved = b.translate(bx, 3.0, 4.0, 5.0).expect("translate");
        let bb = b.measure_bbox(moved).expect("bbox of a solid");
        let expect_min = [3.0, 4.0, 5.0];
        let expect_max = [13.0, 24.0, 10.0];
        for i in 0..3 {
            assert!(
                (bb.min[i] - expect_min[i]).abs() < 1e-6,
                "min[{i}] should be {}, got {}",
                expect_min[i],
                bb.min[i]
            );
            assert!(
                (bb.max[i] - expect_max[i]).abs() < 1e-6,
                "max[{i}] should be {}, got {}",
                expect_max[i],
                bb.max[i]
            );
        }
        // An out-of-range handle is a clean Err, never a panic.
        assert!(
            b.measure_bbox(Handle(99)).is_err(),
            "an out-of-range handle is a clean Err, not a crash"
        );
    }

    // ---- The EXACTNESS + SPEED SPIKE: swept_outline on the real vendor STEP -------
    // ---- fixtures (the silhouette is EXACT, not a bounding box; and it is fast) ---
    //
    // The headline correctness claim: swept_outline carves the EXACT swept silhouette,
    // so a CYLINDER insert yields a ROUND channel (NOT a 12.6×12.6 square bbox) and a
    // cube yields its exact square. We measure the resulting cutter's cross-section
    // (volume / length) and assert it matches the ROUND area, not the square — proving
    // the HLR projection is exact. We also TIME the call (asserting it is well under 1s)
    // and confirm determinism across two calls.
    #[test]
    fn swept_outline_carves_the_exact_round_silhouette_of_a_cylinder_fast() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/vendor/plug.step"
        );
        let mut b = OcctBackend::new();
        let (h, _hash) = b
            .import_step(std::path::Path::new(path))
            .unwrap_or_else(|e| panic!("import plug.step: {e}"));

        // The plug is a Ø12mm × 18mm cylinder authored along +Z. Sweep along +Z with a
        // 0.3mm clearance and a 30mm length.
        let length = 30.0;
        let clearance = 0.3;
        let t0 = std::time::Instant::now();
        let cutter = b
            .swept_outline(h, 0.0, 0.0, 1.0, length, clearance)
            .unwrap_or_else(|e| panic!("swept_outline(plug.step, +Z) FAILED: {e}"));
        let elapsed = t0.elapsed();
        let vol = b.volume(cutter).expect("cutter volume");

        // Cross-section area = volume / length. A ROUND silhouette grown by clearance is
        // a Ø(12 + 2*0.3) = Ø12.6 circle → π*6.3² ≈ 124.69 mm². A bbox would be a
        // 12.6×12.6 SQUARE → 158.76 mm². Assert it is the ROUND area (within a few %),
        // proving the silhouette is EXACT, not a bounding box.
        let area = vol / length;
        let round_area = std::f64::consts::PI * 6.3 * 6.3; // ≈ 124.69
        let square_area = 12.6 * 12.6; // ≈ 158.76
        eprintln!(
            "SWEPT-OUTLINE SPIKE [plug cylinder]: cross_section={area:.3} mm²  \
             round_target={round_area:.3}  square_bbox={square_area:.3}  \
             runtime={elapsed:?}"
        );
        // The 2D arc-offset of a circle by `clearance` is geometrically the larger
        // circle, so the area lands within ~2% of the round target.
        assert!(
            (area - round_area).abs() / round_area < 0.03,
            "the cylinder's swept silhouette must be ROUND (≈{round_area:.2} mm²), \
             not a square bbox (≈{square_area:.2}); measured {area:.3} mm²"
        );
        assert!(
            area < (round_area + square_area) / 2.0,
            "the cross-section ({area:.3}) must be far below the square bbox \
             ({square_area:.2}) — it is the exact round silhouette"
        );

        // SPEED: ONE projection + ONE prism, well under a second.
        assert!(
            elapsed.as_secs_f64() < 1.0,
            "swept_outline must run well under 1s, took {elapsed:?}"
        );

        // DETERMINISM + VALIDITY: a second identical call measures a bit-identical volume.
        let cutter2 = b
            .swept_outline(h, 0.0, 0.0, 1.0, length, clearance)
            .expect("second swept_outline");
        let vol2 = b.volume(cutter2).expect("second cutter volume");
        assert_eq!(
            vol, vol2,
            "swept_outline must be deterministic: {vol} == {vol2}"
        );
    }

    #[test]
    fn swept_outline_carves_the_exact_square_silhouette_of_a_cube_fast() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/vendor/cube.step"
        );
        let mut b = OcctBackend::new();
        let (h, _hash) = b
            .import_step(std::path::Path::new(path))
            .unwrap_or_else(|e| panic!("import cube.step: {e}"));

        // A 20mm cube swept along +Z with 0.3mm clearance: the silhouette is a 20mm
        // square grown by 0.3mm to a (20 + 2*0.3)=20.6 square (rounded corners from the
        // arc-join offset shave a negligible 4*(r² − πr²/4) ≈ 0.077 mm² off, ~0.02%).
        let length = 25.0;
        let clearance = 0.3;
        let t0 = std::time::Instant::now();
        let cutter = b
            .swept_outline(h, 0.0, 0.0, 1.0, length, clearance)
            .unwrap_or_else(|e| panic!("swept_outline(cube.step, +Z) FAILED: {e}"));
        let elapsed = t0.elapsed();
        let vol = b.volume(cutter).expect("cutter volume");
        let area = vol / length;
        let square_area = 20.6 * 20.6; // ≈ 424.36
        eprintln!(
            "SWEPT-OUTLINE SPIKE [cube]: cross_section={area:.3} mm²  \
             square_target={square_area:.3}  runtime={elapsed:?}"
        );
        assert!(
            (area - square_area).abs() / square_area < 0.01,
            "the cube's swept silhouette must be a ≈{square_area:.2} mm² square, \
             measured {area:.3} mm²"
        );
        assert!(
            elapsed.as_secs_f64() < 1.0,
            "swept_outline must run well under 1s, took {elapsed:?}"
        );

        // Guarded failures: a zero direction, a non-positive length, a bad handle.
        assert!(b.swept_outline(h, 0.0, 0.0, 0.0, 25.0, 0.3).is_err());
        assert!(b.swept_outline(h, 0.0, 0.0, 1.0, 0.0, 0.3).is_err());
        assert!(b
            .swept_outline(Handle(99), 0.0, 0.0, 1.0, 25.0, 0.3)
            .is_err());
    }

    // ---- The EMPIRICAL OFFSET SPIKE on the real vendor STEP fixtures ------------
    //
    // offset_shape(0.15) on the committed plug.step / cube.step: this is the feature's
    // #1 robustness concern. We assert (per fixture) that the outward offset SUCCEEDS,
    // ADDS material (out_vol > in_vol), and is DETERMINISTIC (a second offset measures
    // a bit-identical volume). If offset_shape cannot offset these real solids, this
    // test FAILS loudly — exactly the critical signal the feature design needs.
    #[test]
    fn offset_shape_grows_real_vendor_solids_deterministically() {
        let fixtures = [
            (
                "plug.step",
                concat!(
                    env!("CARGO_MANIFEST_DIR"),
                    "/../../examples/vendor/plug.step"
                ),
            ),
            (
                "cube.step",
                concat!(
                    env!("CARGO_MANIFEST_DIR"),
                    "/../../examples/vendor/cube.step"
                ),
            ),
        ];
        for (name, path) in fixtures {
            let mut b = OcctBackend::new();
            let (h, _hash) = b
                .import_step(std::path::Path::new(path))
                .unwrap_or_else(|e| panic!("import {name} ({path}): {e}"));
            let v_in = b.volume(h).expect("input volume");

            let grown = b
                .offset_shape(h, 0.15)
                .unwrap_or_else(|e| panic!("offset_shape({name}, 0.15) FAILED: {e}"));
            let v_out = b.volume(grown).expect("volume of offset result");
            assert!(
                v_out > v_in,
                "offset_shape({name}) must ADD material: out {v_out} > in {v_in}"
            );

            // DETERMINISM: a second identical offset measures a bit-identical volume.
            let grown2 = b
                .offset_shape(h, 0.15)
                .unwrap_or_else(|e| panic!("second offset_shape({name}) FAILED: {e}"));
            let v_out2 = b.volume(grown2).expect("volume of second offset result");
            assert_eq!(
                v_out, v_out2,
                "offset_shape({name}) must be deterministic: {v_out} == {v_out2}"
            );
            eprintln!(
                "OFFSET SPIKE [{name}]: in_vol={v_in} out_vol={v_out} \
                 added={} run2_out={v_out2} bit_identical={}",
                v_out - v_in,
                v_out == v_out2
            );
        }
    }

    // ---- M1 headline: insertion_channel (swept clearance channel) --------------
    //
    // Build a hand-built IR design — a box base + an imported STEP cube insert + an
    // `insertion_channel` node — and lower it through the REAL OCCT pipeline. The
    // smoke test asserts the channel lowers to a VALID solid whose volume is STRICTLY
    // LESS than the base box (material was carved by the swept-offset cutter), and that
    // the lowering is DETERMINISTIC. A SIDE-face entry (`face_xmax`) exercises the
    // rotate + axis-translate seat path; a `face_top` entry the no-rotation path.

    use datum_core::geom::lower_shape_to;
    use datum_core::geom_stub;
    use datum_core::ir::{
        AssetFormat, ChannelClearance, Design, ImportedAsset, MateKind, ShapeKind, SubShapeKind,
        SubShapeRef,
    };
    use datum_core::span::Span;
    use datum_core::units::Quantity;

    const CUBE_STEP: &str = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/vendor/cube.step"
    );

    /// Build a `box(60, 40, 25)` base + an imported `cube.step` insert + an
    /// `insertion_channel` carved on `entry_tag` (depth 8mm, explicit clearance 0.2mm),
    /// returning the (design, channel ShapeId).
    fn channel_design(entry_tag: &str) -> (Design, datum_core::ir::ShapeId) {
        let sp = Span::new(0, 0);
        let mut design = Design::default();
        let base = geom_stub::box3(
            &mut design,
            Quantity::mm(60.0),
            Quantity::mm(40.0),
            Quantity::mm(25.0),
            sp,
        );
        let asset = design.add_imported_asset(ImportedAsset {
            path: CUBE_STEP.to_string(),
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: sp,
        });
        let insert = design.add_shape(ShapeKind::ImportedSolid { asset }, sp, Vec::new());
        let entry = SubShapeRef {
            shape: base,
            kind: SubShapeKind::Face,
            tag: entry_tag.to_string(),
        };
        let channel = geom_stub::insertion_channel(
            &mut design,
            base,
            insert,
            entry,
            ChannelClearance::Length(Quantity::mm(0.2)),
            MateKind::Outer,
            Quantity::mm(8.0),
            false,
            sp,
        );
        (design, channel)
    }

    /// The base box volume (60*40*25 = 60000 mm³) for the carved-less-than-base assertion.
    const BASE_BOX_VOL: f64 = 60.0 * 40.0 * 25.0;

    #[test]
    fn insertion_channel_top_face_carves_a_channel_deterministically() {
        let (design, channel) = channel_design("top");

        let mut b = OcctBackend::new();
        let (h, _places) = lower_shape_to(&design, &mut b, channel)
            .unwrap_or_else(|e| panic!("insertion_channel(face_top) failed to lower: {e:?}"));
        let carved = b.volume(h).expect("carved volume");

        assert!(
            carved > 0.0,
            "the carved body must be a valid solid, got {carved}"
        );
        assert!(
            carved < BASE_BOX_VOL,
            "insertion_channel must CARVE material: carved {carved} < base {BASE_BOX_VOL}"
        );

        // DETERMINISM: a second independent lowering measures a bit-identical volume.
        let (design2, channel2) = channel_design("top");
        let mut b2 = OcctBackend::new();
        let (h2, _) = lower_shape_to(&design2, &mut b2, channel2)
            .expect("second insertion_channel(face_top) lowering");
        let carved2 = b2.volume(h2).expect("second carved volume");
        assert_eq!(
            carved, carved2,
            "insertion_channel must be deterministic: {carved} == {carved2}"
        );
        eprintln!(
            "CHANNEL SMOKE [face_top]: base_vol={BASE_BOX_VOL} carved_vol={carved} \
             removed={} bit_identical={}",
            BASE_BOX_VOL - carved,
            carved == carved2
        );
    }

    #[test]
    fn insertion_channel_side_face_carves_via_rotate_and_axis_translate() {
        // `face_xmax` (outward normal +X) exercises the +Z→+X rotate + axis-translate
        // seat path, distinct from the no-rotation `face_top` case.
        let (design, channel) = channel_design("xmax");

        let mut b = OcctBackend::new();
        let (h, _places) = lower_shape_to(&design, &mut b, channel)
            .unwrap_or_else(|e| panic!("insertion_channel(face_xmax) failed to lower: {e:?}"));
        let carved = b.volume(h).expect("carved volume");

        assert!(
            carved > 0.0,
            "the carved body must be a valid solid, got {carved}"
        );
        assert!(
            carved < BASE_BOX_VOL,
            "insertion_channel(face_xmax) must CARVE material: carved {carved} < base {BASE_BOX_VOL}"
        );
        eprintln!(
            "CHANNEL SMOKE [face_xmax]: base_vol={BASE_BOX_VOL} carved_vol={carved} \
             removed={}",
            BASE_BOX_VOL - carved
        );
    }

    #[test]
    fn insertion_channel_rejects_an_stl_insert_with_e0463() {
        // An STL insert has no reliable analytic offset/sweep → E0463. We build the
        // design with an STL-format asset descriptor (the path need not resolve: the
        // STL rejection fires from the IR format BEFORE the file is read).
        let sp = Span::new(0, 0);
        let mut design = Design::default();
        let base = geom_stub::box3(
            &mut design,
            Quantity::mm(60.0),
            Quantity::mm(40.0),
            Quantity::mm(25.0),
            sp,
        );
        let asset = design.add_imported_asset(ImportedAsset {
            path: "vendor/mesh_insert.stl".to_string(),
            format: AssetFormat::Stl,
            content_hash: None,
            root: None,
            span: sp,
        });
        let insert = design.add_shape(ShapeKind::ImportedSolid { asset }, sp, Vec::new());
        let entry = SubShapeRef {
            shape: base,
            kind: SubShapeKind::Face,
            tag: "top".to_string(),
        };
        let channel = geom_stub::insertion_channel(
            &mut design,
            base,
            insert,
            entry,
            ChannelClearance::Length(Quantity::mm(0.2)),
            MateKind::Outer,
            Quantity::mm(8.0),
            false,
            sp,
        );

        let mut b = OcctBackend::new();
        let err =
            lower_shape_to(&design, &mut b, channel).expect_err("an STL insert must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0463")),
            "expected E0463 for an STL insert, got {err:?}"
        );
    }

    #[test]
    fn insertion_channel_rejects_a_moved_stl_insert_with_e0463() {
        // Regression for the transform-blind format reader (TODOS P2 #3): a `move`d
        // (or `rotate`d) STL insert is STILL an STL — the on-disk format is invariant
        // under rigid motion. `imported_solid_format` now peels the transform to the
        // leaf, so the E0463 guard fires; it was formerly SILENTLY bypassed (a mesh
        // would be offset/swept, which it must never be).
        let sp = Span::new(0, 0);
        let mut design = Design::default();
        let base = geom_stub::box3(
            &mut design,
            Quantity::mm(60.0),
            Quantity::mm(40.0),
            Quantity::mm(25.0),
            sp,
        );
        let asset = design.add_imported_asset(ImportedAsset {
            path: "vendor/mesh_insert.stl".to_string(),
            format: AssetFormat::Stl,
            content_hash: None,
            root: None,
            span: sp,
        });
        let insert = design.add_shape(ShapeKind::ImportedSolid { asset }, sp, Vec::new());
        // Wrap the STL leaf in a rigid move + rotate: it must still be recognized as STL.
        let rotated = geom_stub::rotate_shape(
            &mut design,
            insert,
            Quantity::ratio(0.0),
            Quantity::ratio(0.0),
            Quantity::ratio(1.0),
            Quantity::rad(std::f64::consts::FRAC_PI_2),
            sp,
        );
        let moved = geom_stub::translate_shape(
            &mut design,
            rotated,
            Quantity::mm(3.0),
            Quantity::mm(0.0),
            Quantity::mm(0.0),
            sp,
        );
        let entry = SubShapeRef {
            shape: base,
            kind: SubShapeKind::Face,
            tag: "top".to_string(),
        };
        let channel = geom_stub::insertion_channel(
            &mut design,
            base,
            moved,
            entry,
            ChannelClearance::Length(Quantity::mm(0.2)),
            MateKind::Outer,
            Quantity::mm(8.0),
            false,
            sp,
        );

        let mut b = OcctBackend::new();
        let err = lower_shape_to(&design, &mut b, channel)
            .expect_err("a moved STL insert must still be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0463")),
            "expected E0463 for a moved/rotated STL insert, got {err:?}"
        );
    }

    // ---- M2: the build-time INSERTION-CHANNEL verification (`crate::channel`) ----
    //
    // The "verified, not hoped" teeth: against the REAL kernel, a well-formed channel's
    // carved body must CLEAR its insert (a straight-line path sweep) with a ~0 seat
    // overlap => the channel check is PASS. A side-face entry exercises the rotate path.
    // A channel pointed at a DIFFERENT, larger insert than the one it carved is forced to
    // FAIL — proving the check is not tautological.

    use datum_core::channel::check_channels;
    use datum_core::discharge::Status;

    #[test]
    fn channel_check_top_face_is_pass_with_a_clean_seat() {
        // A good channel (box base, cube.step insert, face_top, sensible depth/clearance):
        // the carved channel clears the insert and the seat overlap is ~0 => PASS.
        let (design, _channel) = channel_design("top");
        let mut b = OcctBackend::new();
        let report = check_channels(&design, &mut b);
        assert_eq!(report.channels.len(), 1, "one insertion_channel node");
        let c = &report.channels[0];
        assert_eq!(
            c.status,
            Status::Pass,
            "a well-formed channel must VERIFY against the real kernel: {}",
            c.detail
        );
        assert!(
            c.path == Status::Pass,
            "the path sweep must be clear: {}",
            c.detail
        );
        // The seat overlap is measured and ~0 (the carved channel clears the seat).
        let seat = c.seat_overlap.expect("a real-kernel seat measurement");
        assert!(
            seat <= datum_core::assembly_collision::PRESS_FIT_ALLOWANCE,
            "the seat overlap must be ~0 (within the press-fit allowance), got {seat}mm³"
        );
        assert!(!report.has_blocked());
        assert_eq!(report.verified(), 1);
        eprintln!(
            "CHANNEL CHECK [face_top]: PASS, seat_overlap={seat}mm³ — {}",
            c.detail
        );
    }

    #[test]
    fn channel_check_side_face_is_pass() {
        // `face_xmax` (outward normal +X) exercises the rotate + axis seat path; the
        // carved channel still clears the insert => PASS.
        let (design, _channel) = channel_design("xmax");
        let mut b = OcctBackend::new();
        let report = check_channels(&design, &mut b);
        assert_eq!(report.channels.len(), 1);
        let c = &report.channels[0];
        assert_eq!(
            c.status,
            Status::Pass,
            "a side-face channel must verify: {}",
            c.detail
        );
        // The derived insertion direction is the +X entry normal.
        assert_eq!(
            c.axis,
            Some([1.0, 0.0, 0.0]),
            "the insertion axis is the +X entry normal"
        );
        eprintln!("CHANNEL CHECK [face_xmax]: PASS — {}", c.detail);
    }

    #[test]
    fn channel_check_is_deterministic() {
        // Two independent runs produce an identical verdict + reported seat measurement.
        let (d1, _) = channel_design("top");
        let (d2, _) = channel_design("top");
        let mut b1 = OcctBackend::new();
        let mut b2 = OcctBackend::new();
        let r1 = check_channels(&d1, &mut b1);
        let r2 = check_channels(&d2, &mut b2);
        assert_eq!(
            r1, r2,
            "channel verification must be reproducible across runs"
        );
    }

    #[test]
    fn channel_check_fails_when_the_seated_insert_breaches_the_carved_body() {
        // PROVE the check is not tautological: build the channel carved for the cube
        // insert, but then point the SEAT/PATH measurement at a MUCH LARGER insert than
        // the one carved. The carved channel was sized to the cube's clearance envelope,
        // so a far larger seated body fouls the carved walls (a path FAIL) and/or occupies
        // the seat (a seat FAIL) — the check must report FAIL, not a false PASS.
        //
        // We construct this by directly using `geom::build_channel` to get the carved
        // body and axis, then run the path/seat checks against an oversized box at the
        // seat — mirroring what `check_one` does, but with a deliberately wrong (too big)
        // insert, which is the cheap way to force a confident overlap. (The end-to-end
        // `check_channels` cannot be made to fail without authoring a genuinely bad
        // channel; the real undercut showcase in a later slice exercises that path.)
        use datum_core::geom::build_channel;
        use datum_core::insertion::straight_path_is_clear;

        let (design, channel) = channel_design("top");
        let mut b = OcctBackend::new();
        let build =
            build_channel(&design, &mut b, channel).expect("the channel builds against OCCT");

        // An OVERSIZED solid placed at the seat: a box far larger than the carved channel,
        // centred on the base's top entry face (the base is box(60,40,25); the top-face
        // centre is (30, 20, 25), the seat sinks 8mm below to z=17). A 50x50x50 box centred
        // there massively overlaps the carved walls and fills the seat.
        let big = b.box3(50.0, 50.0, 50.0).expect("oversized insert");
        let big = b
            .translate(big, 30.0 - 25.0, 20.0 - 25.0, 17.0 - 25.0)
            .expect("seat the oversized insert");

        // PATH: sweeping the oversized body down the carved channel fouls it.
        let path =
            straight_path_is_clear(&mut b, big, &[build.carved], build.axis, build.retraction);
        // SEAT: the carved body still overlaps the oversized seated body.
        let seat = b.common_volume(build.carved, big).expect("seat overlap");

        assert!(
            path == Status::Fail
                || seat
                    > datum_core::assembly_collision::PRESS_FIT_ALLOWANCE
                        + datum_core::discharge::NEAR_BOUNDARY_EPSILON,
            "an oversized insert must foul the carved channel (path={path:?}, seat={seat}mm³): \
             this proves the channel check is not tautological"
        );
        eprintln!(
            "CHANNEL CHECK [oversized insert]: path={path:?}, seat_overlap={seat}mm³ (forced foul)"
        );
    }

    // ---- THE KILLER TEST: a RE-ENTRANT spool a naive pocket TRAPS but a swept ----
    // ---- channel CLEARS — the whole value proposition, end to end ---------------
    //
    // The `widget.step` fixture is a SPOOL whose square section runs WIDE -> NARROW ->
    // WIDE along +Z (a re-entrant waist). Seated deep into a box's top face:
    //
    //  (a) a NAIVE pocket = cut(base, seated_spool) leaves a NARROW throat in the base
    //      where the spool's waist was. Sliding the spool straight OUT/IN along the
    //      entry normal, its WIDE leading end cannot pass that throat — `straight_path_is_clear`
    //      confidently FAILs. The spool is TRAPPED by a plain difference.
    //  (b) the REAL insertion_channel sweeps the seated spool along the normal, carving a
    //      STRAIGHT TUNNEL at least as wide as the widest section everywhere — so the
    //      spool slides clean. `check_channels` confidently PASSes.
    //
    // (a) Fail and (b) Pass on the SAME spool + base is the demonstration that the
    // channel is doing real work a pocket cannot — and that the check is not tautological.

    const WIDGET_STEP: &str = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/vendor/widget.step"
    );

    /// A `box(60, 40, 40)` base + the imported re-entrant `widget.step` spool insert +
    /// an `insertion_channel` carved on `top` (depth 14mm). The spool spans insert-z
    /// 0..24 (wide leading end at z≈0, ~9mm throat at z≈12, wide tail at z≈24). Seated
    /// 14mm deep into the top face (origin at world z = 40 − 14 = 26): the throat lands
    /// at world z ≈ 38 (just BELOW the entry face), so a naive pocket's narrow throat
    /// genuinely traps the wide leading end, while the wide tail (world z ≈ 46..50) stays
    /// OUTSIDE the box. Returns (design, base, insert, channel) ShapeIds.
    fn widget_channel_design() -> (
        Design,
        datum_core::ir::ShapeId,
        datum_core::ir::ShapeId,
        datum_core::ir::ShapeId,
    ) {
        let sp = Span::new(0, 0);
        let mut design = Design::default();
        let base = geom_stub::box3(
            &mut design,
            Quantity::mm(60.0),
            Quantity::mm(40.0),
            Quantity::mm(40.0),
            sp,
        );
        let asset = design.add_imported_asset(ImportedAsset {
            path: WIDGET_STEP.to_string(),
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: sp,
        });
        let insert = design.add_shape(ShapeKind::ImportedSolid { asset }, sp, Vec::new());
        let entry = SubShapeRef {
            shape: base,
            kind: SubShapeKind::Face,
            tag: "top".to_string(),
        };
        let channel = geom_stub::insertion_channel(
            &mut design,
            base,
            insert,
            entry,
            ChannelClearance::Length(Quantity::mm(0.3)),
            MateKind::Outer,
            Quantity::mm(14.0),
            false,
            sp,
        );
        (design, base, insert, channel)
    }

    #[test]
    fn killer_naive_pocket_traps_the_spool_but_the_channel_clears_it() {
        use datum_core::geom::build_channel;
        use datum_core::insertion::straight_path_is_clear;

        let (design, _base, _insert, channel) = widget_channel_design();
        let mut b = OcctBackend::new();

        // Rebuild the channel (the SAME derivation the lowering uses) to get the SEATED
        // spool, the entry-normal axis, and the retraction — shared by both halves.
        let build =
            build_channel(&design, &mut b, channel).expect("the spool channel builds against OCCT");

        // (a) THE NAIVE POCKET: a plain difference at the seat. Carve the box by the
        // seated spool itself (no sweep) — exactly what a `cut(base, insert)` does.
        let base_box = b.box3(60.0, 40.0, 40.0).expect("base box");
        let naive_pocket = b
            .cut(base_box, build.seated_insert)
            .expect("the naive pocket = cut(base, seated_spool)");

        // The spool slid straight along the entry normal through its OWN naive pocket: the
        // wide leading end fouls the narrow throat left in the base. CONFIDENT FAIL.
        let naive_path = straight_path_is_clear(
            &mut b,
            build.seated_insert,
            &[naive_pocket],
            build.axis,
            build.retraction,
        );
        assert_eq!(
            naive_path,
            Status::Fail,
            "a NAIVE pocket must TRAP the re-entrant spool (the wide leading end cannot pass \
             the narrow throat): expected Fail, got {naive_path:?}"
        );

        // (b) THE REAL CHANNEL: the swept tunnel clears the spool end to end. CONFIDENT PASS.
        let report = check_channels(&design, &mut b);
        assert_eq!(report.channels.len(), 1, "one insertion_channel node");
        let c = &report.channels[0];
        assert_eq!(
            c.status,
            Status::Pass,
            "the SWEPT channel must CLEAR the spool a naive pocket trapped: {}",
            c.detail
        );
        assert_eq!(
            c.path,
            Status::Pass,
            "the channel path sweep must be clear: {}",
            c.detail
        );
        assert!(report.verified() == 1 && !report.has_blocked());

        eprintln!(
            "KILLER TEST: naive pocket path = {naive_path:?} (TRAPPED) ; swept channel = {} \
             (CLEARS) — {}",
            c.status.tag(),
            c.detail
        );
    }

    #[test]
    fn killer_spool_channel_carves_and_is_deterministic() {
        // The spool channel lowers to a real solid (material carved) and is bit-identical
        // across two independent lowerings — the determinism gate for the example fixture.
        let (design, _b, _i, channel) = widget_channel_design();
        let mut b = OcctBackend::new();
        let (h, _places) = lower_shape_to(&design, &mut b, channel)
            .unwrap_or_else(|e| panic!("spool insertion_channel failed to lower: {e:?}"));
        let carved = b.volume(h).expect("carved volume");
        const BASE: f64 = 60.0 * 40.0 * 40.0;
        assert!(
            carved > 0.0 && carved < BASE,
            "the spool channel must carve material: {carved}"
        );

        let (design2, _b2, _i2, channel2) = widget_channel_design();
        let mut b2 = OcctBackend::new();
        let (h2, _) = lower_shape_to(&design2, &mut b2, channel2).expect("second spool lowering");
        let carved2 = b2.volume(h2).expect("second carved volume");
        assert_eq!(
            carved, carved2,
            "the spool channel must be deterministic: {carved} == {carved2}"
        );
        eprintln!(
            "SPOOL CHANNEL: base={BASE} carved={carved} removed={}",
            BASE - carved
        );
    }

    // ---- E-code matrix: each insertion_channel guard fires (and `_through` waives ----
    // ---- the far-wall one) — exercised through the REAL lowering pipeline -----------

    /// A bogus entry tag (`face_bogus`) names no base face → E0460.
    #[test]
    fn e0460_unknown_entry_tag_is_rejected() {
        let (design, channel) = channel_design("bogus");
        let mut b = OcctBackend::new();
        let err = lower_shape_to(&design, &mut b, channel)
            .expect_err("an unknown entry tag must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0460")),
            "expected E0460 for an unknown entry tag, got {err:?}"
        );
    }

    /// A non-box base (a cylinder) has no axis-aligned box entry face → E0461.
    #[test]
    fn e0461_non_box_base_is_rejected() {
        let sp = Span::new(0, 0);
        let mut design = Design::default();
        let axis = geom_stub::datum_z(&mut design, sp);
        let base = geom_stub::cylinder(
            &mut design,
            Quantity::mm(40.0),
            Quantity::mm(25.0),
            axis,
            sp,
        );
        let asset = design.add_imported_asset(ImportedAsset {
            path: CUBE_STEP.to_string(),
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: sp,
        });
        let insert = design.add_shape(ShapeKind::ImportedSolid { asset }, sp, Vec::new());
        let entry = SubShapeRef {
            shape: base,
            kind: SubShapeKind::Face,
            tag: "top".to_string(),
        };
        let channel = geom_stub::insertion_channel(
            &mut design,
            base,
            insert,
            entry,
            ChannelClearance::Length(Quantity::mm(0.2)),
            MateKind::Outer,
            Quantity::mm(8.0),
            false,
            sp,
        );
        let mut b = OcctBackend::new();
        let err =
            lower_shape_to(&design, &mut b, channel).expect_err("a non-box base must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0461")),
            "expected E0461 for a non-box base, got {err:?}"
        );
    }

    /// A seat depth >= the body extent along the entry normal breaches the far wall →
    /// E0462 for `insertion_channel`; but `insertion_channel_through` WAIVES the guard.
    #[test]
    fn e0462_far_wall_breach_is_rejected_unless_through() {
        // base box(60, 40, 25): the +Z extent is 25mm. A 25mm seat depth breaches the far
        // (bottom) wall.
        let depth = Quantity::mm(25.0);

        // (1) plain insertion_channel: the breach is E0462.
        let (design, channel) = {
            let sp = Span::new(0, 0);
            let mut design = Design::default();
            let base = geom_stub::box3(
                &mut design,
                Quantity::mm(60.0),
                Quantity::mm(40.0),
                Quantity::mm(25.0),
                sp,
            );
            let asset = design.add_imported_asset(ImportedAsset {
                path: CUBE_STEP.to_string(),
                format: AssetFormat::Step,
                content_hash: None,
                root: None,
                span: sp,
            });
            let insert = design.add_shape(ShapeKind::ImportedSolid { asset }, sp, Vec::new());
            let entry = SubShapeRef {
                shape: base,
                kind: SubShapeKind::Face,
                tag: "top".to_string(),
            };
            let channel = geom_stub::insertion_channel(
                &mut design,
                base,
                insert,
                entry,
                ChannelClearance::Length(Quantity::mm(0.2)),
                MateKind::Outer,
                depth,
                false, // not through → far-wall breach is E0462
                sp,
            );
            (design, channel)
        };
        let mut b = OcctBackend::new();
        let err = lower_shape_to(&design, &mut b, channel)
            .expect_err("a far-wall breach must be rejected without _through");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0462")),
            "expected E0462 for a far-wall breach, got {err:?}"
        );

        // (2) insertion_channel_through (`through = true`) ALLOWS the same breach: it
        // lowers to a real solid (an intentional open-bottom channel).
        let (design_t, channel_t) = {
            let sp = Span::new(0, 0);
            let mut design = Design::default();
            let base = geom_stub::box3(
                &mut design,
                Quantity::mm(60.0),
                Quantity::mm(40.0),
                Quantity::mm(25.0),
                sp,
            );
            let asset = design.add_imported_asset(ImportedAsset {
                path: CUBE_STEP.to_string(),
                format: AssetFormat::Step,
                content_hash: None,
                root: None,
                span: sp,
            });
            let insert = design.add_shape(ShapeKind::ImportedSolid { asset }, sp, Vec::new());
            let entry = SubShapeRef {
                shape: base,
                kind: SubShapeKind::Face,
                tag: "top".to_string(),
            };
            let channel = geom_stub::insertion_channel(
                &mut design,
                base,
                insert,
                entry,
                ChannelClearance::Length(Quantity::mm(0.2)),
                MateKind::Outer,
                depth,
                true, // through → the far-wall guard is OFF
                sp,
            );
            (design, channel)
        };
        let mut b2 = OcctBackend::new();
        let (h, _) = lower_shape_to(&design_t, &mut b2, channel_t)
            .unwrap_or_else(|e| panic!("insertion_channel_through must allow the breach: {e:?}"));
        let carved = b2.volume(h).expect("through-channel volume");
        assert!(
            carved > 0.0,
            "the through-channel must carve a valid solid, got {carved}"
        );
        eprintln!("E0462: plain breach rejected; _through allowed (carved={carved})");
    }

    /// An interference fit class (`p6`) on `insertion_channel_fit` has no positive
    /// clearance for a channel → E0463 (the same code as an STL insert: "no usable
    /// channel clearance"). A `g6` clearance class on the plug.step cylinder SUCCEEDS.
    #[test]
    fn e0463_interference_fit_rejected_clearance_fit_succeeds() {
        use datum_core::ir::FitSymbol;

        const PLUG_STEP: &str = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/vendor/plug.step"
        );

        // A box base + the imported cylindrical plug + an `insertion_channel_fit` with the
        // given fit class on its Outer mate Ø.
        let build_fit_design = |fit: &str| {
            let sp = Span::new(0, 0);
            let mut design = Design::default();
            let base = geom_stub::box3(
                &mut design,
                Quantity::mm(60.0),
                Quantity::mm(40.0),
                Quantity::mm(25.0),
                sp,
            );
            let asset = design.add_imported_asset(ImportedAsset {
                path: PLUG_STEP.to_string(),
                format: AssetFormat::Step,
                content_hash: None,
                root: None,
                span: sp,
            });
            let insert = design.add_shape(ShapeKind::ImportedSolid { asset }, sp, Vec::new());
            let entry = SubShapeRef {
                shape: base,
                kind: SubShapeKind::Face,
                tag: "top".to_string(),
            };
            let channel = geom_stub::insertion_channel(
                &mut design,
                base,
                insert,
                entry,
                ChannelClearance::Fit(FitSymbol::new(fit)),
                MateKind::Outer,
                Quantity::mm(8.0),
                false,
                sp,
            );
            (design, channel)
        };

        // (a) p6 (interference): no positive radial clearance → E0463.
        let (design_p6, channel_p6) = build_fit_design("p6");
        let mut b = OcctBackend::new();
        let err = lower_shape_to(&design_p6, &mut b, channel_p6)
            .expect_err("an interference fit (p6) must be rejected for a channel");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0463")),
            "expected E0463 for an interference fit, got {err:?}"
        );

        // (b) g6 (running clearance) on the cylindrical plug: a positive clearance band →
        // the channel lowers AND verifies (clears the plug with a clean seat).
        let (design_g6, channel_g6) = build_fit_design("g6");
        let mut b2 = OcctBackend::new();
        let (h, _) = lower_shape_to(&design_g6, &mut b2, channel_g6)
            .unwrap_or_else(|e| panic!("a g6 clearance fit must lower a valid channel: {e:?}"));
        let carved = b2.volume(h).expect("g6 channel volume");
        const BASE: f64 = 60.0 * 40.0 * 25.0;
        assert!(
            carved > 0.0 && carved < BASE,
            "g6 channel must carve material: {carved}"
        );

        let mut b3 = OcctBackend::new();
        let report = check_channels(&design_g6, &mut b3);
        assert_eq!(report.channels.len(), 1);
        assert_eq!(
            report.channels[0].status,
            Status::Pass,
            "a g6-clearance channel on the plug must verify: {}",
            report.channels[0].detail
        );
        eprintln!(
            "E0463: p6 interference rejected; g6 clearance verified (carved={carved}, {})",
            report.channels[0].detail
        );
    }

    // ---- M11 drawings: project_hlr HLR-projects a solid into 2D drawing segments ----
    //
    // HERMETIC: every solid is built directly via the backend (no STEP fixtures), so
    // these run with nothing but the kernel. The Rust wrapper canonicalizes the segment
    // order, so two projections of the same solid are EQUAL (determinism).

    /// The 2D X-extent (max x − min x) of a projected segment list.
    fn x_extent(segs: &[Segment2D]) -> f64 {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for s in segs {
            for x in [s.a.0, s.b.0] {
                lo = lo.min(x);
                hi = hi.max(x);
            }
        }
        hi - lo
    }

    /// The 2D Y-extent (max y − min y) of a projected segment list.
    fn y_extent(segs: &[Segment2D]) -> f64 {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for s in segs {
            for y in [s.a.1, s.b.1] {
                lo = lo.min(y);
                hi = hi.max(y);
            }
        }
        hi - lo
    }

    #[test]
    fn project_hlr_front_view_of_a_cube_has_the_cube_extent() {
        // The FRONT view (look along −Y) of a 20mm cube projects to a 20×20 square
        // outline: non-empty, and the 2D X-extent is ~20mm. (Straight-edge path.) A
        // face-on box occludes nothing, so EVERY projected edge is Visible — no hidden
        // (dashed) edges in this view.
        let mut b = OcctBackend::new();
        let cube = b.box3(20.0, 20.0, 20.0).expect("cube");
        let segs = b
            .project_hlr(cube, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0)
            .expect("front view");
        assert!(!segs.is_empty(), "the cube's front view has visible edges");
        assert!(
            segs.iter().all(|s| s.kind == EdgeKind::Visible),
            "a face-on box has no hidden edges; every front-view segment is Visible"
        );
        // The up-oriented projector (page-up +Z) gives a face-on square: BOTH the X-extent
        // and the Y-extent are ~20mm. (For a symmetric square the orientation rotation is
        // moot; this guards against the up-oriented projector regressing/throwing.)
        let ex = x_extent(&segs);
        let ey = y_extent(&segs);
        assert!(
            (ex - 20.0).abs() < 1e-2,
            "the front view's 2D X-extent should be ~20mm, got {ex}"
        );
        assert!(
            (ey - 20.0).abs() < 1e-2,
            "the front view's 2D Y-extent should be ~20mm, got {ey}"
        );
    }

    #[test]
    fn project_hlr_front_view_orients_x_horizontal_via_up_vector() {
        // A NON-square box proves the page-UP `(0,0,1)` orients the FRONT view (dir
        // `(0,-1,0)`) with world X HORIZONTAL and world Z VERTICAL. box3(30,20,10) is
        // 30 along X, 10 along Z: the front view's 2D X-extent must be ~30 (X horizontal)
        // and its Y-extent ~10 (Z vertical). Without the up vector OCCT's default
        // x-reference would lay X out vertically and this would fail.
        let mut b = OcctBackend::new();
        let bx = b.box3(30.0, 20.0, 10.0).expect("box");
        let segs = b
            .project_hlr(bx, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0)
            .expect("front view");
        assert!(!segs.is_empty(), "the box's front view has visible edges");
        let ex = x_extent(&segs);
        let ey = y_extent(&segs);
        assert!(
            (ex - 30.0).abs() < 1e-2,
            "with up (0,0,1) the FRONT view's X-extent is world X (~30mm horizontal), got {ex}"
        );
        assert!(
            (ey - 10.0).abs() < 1e-2,
            "with up (0,0,1) the FRONT view's Y-extent is world Z (~10mm vertical), got {ey}"
        );
    }

    #[test]
    fn project_hlr_iso_view_of_a_cube_has_visible_and_hidden_edges() {
        // A solid box seen isometrically (look along the (1,1,1) diagonal) always has
        // 3 HIDDEN back edges meeting at the rear corner, occluded behind the near
        // faces. So the projection must carry BOTH at least one Visible edge AND at
        // least one Hidden edge (HCompound / OutLineHCompound now feed the read-back),
        // and the result is deterministic across two calls (canonicalize fixes order).
        let mut b = OcctBackend::new();
        let cube = b.box3(20.0, 20.0, 20.0).expect("cube");
        let segs = b
            .project_hlr(cube, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0)
            .expect("iso view");
        assert!(
            segs.iter().any(|s| s.kind == EdgeKind::Visible),
            "the iso view of a box has visible edges"
        );
        assert!(
            segs.iter().any(|s| s.kind == EdgeKind::Hidden),
            "the iso view of a solid box has hidden back-corner edges (dashed)"
        );
        let segs2 = b
            .project_hlr(cube, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0)
            .expect("iso view 2");
        assert_eq!(
            segs, segs2,
            "the visible+hidden iso projection must be deterministic (canonical order)"
        );
    }

    #[test]
    fn project_hlr_iso_view_of_a_cube_is_deterministic() {
        // The ISO (pictorial) view of a 20mm cube is non-empty, and two calls return
        // the SAME Vec<Segment2D> — canonicalize_segments fixes the order, so the kernel's
        // unstable TopExp order never leaks through.
        let mut b = OcctBackend::new();
        let cube = b.box3(20.0, 20.0, 20.0).expect("cube");
        let a = b
            .project_hlr(cube, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0)
            .expect("iso view 1");
        let c = b
            .project_hlr(cube, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0)
            .expect("iso view 2");
        assert!(!a.is_empty(), "the cube's iso view has visible edges");
        assert_eq!(
            a, c,
            "two projections of the same solid must be byte-identical (canonical order)"
        );
    }

    #[test]
    fn project_hlr_of_a_cylinder_tessellates_its_curved_silhouette() {
        // The FRONT view of a Ø12 × 10mm cylinder (axis +Z) has curved top/bottom rims
        // whose projected silhouette is tessellated by the UniformAbscissa path —
        // exercising the CURVED-edge branch. Non-empty is the assertion (the exact
        // segment count is a tessellation detail).
        let mut b = OcctBackend::new();
        let cyl = b.cylinder(12.0, 10.0).expect("cylinder");
        let segs = b
            .project_hlr(cyl, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0)
            .expect("front view");
        assert!(
            !segs.is_empty(),
            "the cylinder's front view has visible (curved + straight) edges"
        );
        // Determinism holds for the curved path too.
        let segs2 = b
            .project_hlr(cyl, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0)
            .expect("front view 2");
        assert_eq!(segs, segs2, "the cylinder projection must be deterministic");
    }

    #[test]
    fn project_hlr_guards_bad_inputs_with_clean_errors() {
        // A zero/degenerate direction and an out-of-range handle are clean Errs, never
        // a crash (mirrors swept_outline's guard tests).
        let mut b = OcctBackend::new();
        let cube = b.box3(10.0, 10.0, 10.0).expect("cube");
        assert!(
            b.project_hlr(cube, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0).is_err(),
            "a zero view direction is a clean Err, not a crash"
        );
        assert!(
            b.project_hlr(cube, f64::NAN, 0.0, 1.0, 0.0, 0.0, 1.0)
                .is_err(),
            "a non-finite view direction is a clean Err, not a crash"
        );
        assert!(
            b.project_hlr(Handle(99), 0.0, -1.0, 0.0, 0.0, 0.0, 1.0)
                .is_err(),
            "an out-of-range handle is a clean Err, not a crash"
        );
    }

    // ---- the process-wide collision-mesh share (`shared_meshes`) ----

    /// A mesh as text: every vertex, triangle, normal, BVH node, band and the deviation by
    /// their shortest exact digits, and the pose — equal texts are equal meshes, bit for bit.
    fn mesh_text(m: &Option<datum_core::collide::MeshInstance>) -> String {
        format!("{m:?}")
    }

    /// One "view" of parts as a lane lowers it: a cut plate, a ball, a translated copy of it
    /// (new geometry), a located instance of it (the same geometry at a location), a cone.
    /// Odd sizes: no other test meshes these shapes.
    fn share_parts(b: &mut OcctBackend) -> Vec<Handle> {
        use datum_core::geom::GeometryBackend;
        let plate = b.box3(41.25, 29.5, 5.75).expect("box");
        let hole = b.cylinder(6.5, 20.0).expect("cylinder");
        let hole = b.translate(hole, 20.0, 15.0, -5.0).expect("move");
        let plate = b.cut(plate, hole).expect("cut");
        let ball = b.sphere(7.125).expect("sphere");
        let moved = b.translate(ball, 50.0, 0.0, 0.0).expect("move");
        let located = b
            .locate(ball, [0.0, 0.0, 1.0], 0.75, [0.0, 50.0, 3.0])
            .expect("locate");
        let cone = b.cone(5.5, 2.25, 8.5).expect("cone");
        vec![plate, ball, moved, located, cone]
    }

    // Value: protects=a collision mesh taken from the process-wide share (another backend's
    // build, or another handle's with the same content) is bit for bit the mesh this
    // backend's own build of the handle gives — triangles, BVH, bands, deviation and the
    // handle's own pose — so sharing changes no verdict; fails_when=the key misses an input
    // of the mesher (two different shapes share a mesh), a shared mesh is placed at the
    // builder's pose instead of the handle's, the batch and the single path differ, or the
    // share never hits (every lane meshes again); why_new=the share is new; seam=none;
    // no_claim=the trust model itself (`exact_brep_write` describes a shape completely, as
    // the geometry cache already assumes).
    #[test]
    fn shared_meshes_are_exactly_the_meshes_each_backend_builds() {
        use datum_core::geom::GeometryBackend;
        let mut a = OcctBackend::new();
        let mut b = OcctBackend::new();
        let ha = share_parts(&mut a);
        let hb = share_parts(&mut b);
        // The keys: the same content in two backends, one key; a located instance, its
        // shape's key at its own pose; different geometry, a different key.
        let ka = a.mesh_keys(&ha, false, 2);
        let kb = b.mesh_keys(&hb, false, 1);
        let key = |k: &Option<MeshKeyed>| k.as_ref().expect("a key").content;
        for (x, y) in ka.iter().zip(&kb) {
            assert_eq!(key(x), key(y));
        }
        assert_ne!(
            key(&ka[1]),
            key(&ka[2]),
            "a translated copy is new geometry: a key of its own"
        );
        assert_eq!(
            key(&ka[1]),
            key(&ka[3]),
            "a located instance has its shape's key"
        );
        assert_ne!(key(&ka[0]), key(&ka[1]));
        assert_ne!(key(&ka[1]), key(&ka[4]));
        assert_ne!(
            format!("{:?}", ka[1].as_ref().map(|k| k.pose)),
            format!("{:?}", ka[3].as_ref().map(|k| k.pose))
        );
        // Meshed through the share: the batch on `a`, one by one on `b`.
        let from_a = a.collision_meshes(&ha);
        let from_b: Vec<_> = hb.iter().map(|&h| b.collision_mesh(h)).collect();
        for (backend, hs, got) in [(&a, &ha, &from_a), (&b, &hb, &from_b)] {
            for (&h, m) in hs.iter().zip(got) {
                assert!(m.is_some(), "every part meshes");
                let own = OcctBackend::build_collision_mesh(&backend.ctx, h);
                assert!(own.1, "the kernel measured it");
                assert_eq!(mesh_text(m), mesh_text(&own.0), "handle {}", h.0);
            }
        }
        // Really shared: `b` holds `a`'s meshes, the instances one mesh at their own poses
        // (with the share switched off for the process, `DATUM_SHARED_MESHES=off`, every
        // backend builds its own: the equalities above are the whole claim).
        if !shared_meshes::enabled() {
            return;
        }
        let arc = |m: &Option<datum_core::collide::MeshInstance>| {
            std::sync::Arc::clone(&m.as_ref().expect("a mesh").mesh)
        };
        for (x, y) in from_a.iter().zip(&from_b) {
            assert!(std::sync::Arc::ptr_eq(&arc(x), &arc(y)));
        }
        assert!(std::sync::Arc::ptr_eq(&arc(&from_a[1]), &arc(&from_a[3])));
    }

    // Value: protects=a refusal the mesher measured is recorded in the persistent geometry
    // cache, one record per meshing (each deflection of the ladder), and a later run (a fresh
    // share: a new process) settles those meshings as refused without meshing — exactly the
    // outcome its own build gives — while a meshable part, a missing or damaged record and
    // another cache directory are meshed as before; fails_when=a refusal is not recorded or
    // not read back (the costly meshing repeats every run), a kernel failure or a mesh is
    // recorded as a refusal, a damaged record is trusted, or a record reaches a key it was not
    // written for; why_new=refusals are remembered across runs now; seam=the geometry cache's
    // entry format and salt (its own tests); no_claim=that the mesher's measure is the same in
    // another build (the cache's trust model).
    #[test]
    fn refusals_are_remembered_across_runs_through_the_geometry_cache() {
        use datum_core::geom::GeometryBackend;
        use shared_meshes::{mesh_key, MeshKey, Refusal};
        let dir = tempfile::tempdir().expect("a cache directory");
        let other = tempfile::tempdir().expect("another cache directory");
        let backend = |at: &std::path::Path| {
            let mut b = OcctBackend::new();
            b.set_geom_cache_dir(Some(at.to_path_buf()));
            b
        };
        let ladder = |b: &OcctBackend, h: Handle| -> (shared_meshes::ContentKey, Vec<MeshKey>) {
            let content = b.mesh_keys(&[h], false, 1)[0]
                .clone()
                .expect("a key")
                .content;
            (
                content,
                MESH_LADDER
                    .iter()
                    .map(|&d| mesh_key(&content, MeshOf::Shape, d))
                    .collect(),
            )
        };
        let remembered = |b: &OcctBackend, keys: &[MeshKey]| -> Vec<bool> {
            keys.iter()
                .map(|k| b.remembered_refusal(k).is_some())
                .collect()
        };
        // An open surface (one planar face): the mesher refuses it, measured. Odd sizes: no
        // other test meshes these shapes.
        let face = |b: &mut OcctBackend| {
            b.profile(&[(0.0, 0.0), (17.375, 0.0), (17.375, 9.8125), (0.0, 9.8125)])
                .expect("a face")
        };
        let mut a = backend(dir.path());
        let fa = face(&mut a);
        let (_, keys) = ladder(&a, fa);
        assert_eq!(remembered(&a, &keys), [false, false]);
        let own = OcctBackend::build_collision_mesh(&a.ctx, fa);
        assert!(own.0.is_none() && own.1, "a measured refusal");
        assert!(a.collision_mesh(fa).is_none());
        assert_eq!(
            remembered(&a, &keys),
            [true, true],
            "the refusal is recorded at each deflection"
        );
        assert_eq!(remembered(&backend(other.path()), &keys), [false, false]);
        // A new run: settled from the records, the outcome its own build gives.
        keys.iter().for_each(shared_meshes::forget);
        let mut c = backend(dir.path());
        let fc = face(&mut c);
        assert!(c.collision_mesh(fc).is_none());
        assert_eq!(c.mesh_memo_stats().remembered, 2);
        assert_eq!(
            mesh_text(&c.collision_mesh(fc)),
            mesh_text(&OcctBackend::build_collision_mesh(&c.ctx, fc).0)
        );
        // The record decides (it is the mesher's outcome, under the cache's trust model): a
        // record planted for a meshable box settles it as refused; a damaged record is no
        // record, and the box is meshed.
        let boxed = |b: &mut OcctBackend| b.box3(13.0625, 7.4375, 3.1875).expect("a box");
        let mut d = backend(dir.path());
        let bd = boxed(&mut d);
        let (box_content, box_keys) = ladder(&d, bd);
        for k in &box_keys {
            let damaged = b"datum: something else\n".to_vec();
            let record = (shared_meshes::refusal_key(k), damaged);
            assert_eq!(d.geom_cache.store_aux_many(&[record]), 1);
        }
        assert_eq!(
            remembered(&d, &box_keys),
            [false, false],
            "a damaged record is no record"
        );
        let meshed = d.collision_mesh(bd);
        assert!(meshed.is_some());
        assert_eq!(
            mesh_text(&meshed),
            mesh_text(&OcctBackend::build_collision_mesh(&d.ctx, bd).0)
        );
        drop(meshed);
        drop(d);
        box_keys.iter().for_each(shared_meshes::forget);
        let mut e = backend(dir.path());
        let be = boxed(&mut e);
        let planted: Vec<_> = MESH_LADDER
            .iter()
            .map(|&d| (be, box_content, MeshOf::Shape, d, Refusal::Unusable))
            .collect();
        assert_eq!(e.record_refusals(&planted, 1), 2);
        assert!(
            e.collision_mesh(be).is_none(),
            "the planted records are read"
        );
        box_keys.iter().for_each(shared_meshes::forget);
        keys.iter().for_each(shared_meshes::forget);
    }

    // Value: protects=one shape meshed three ways through the process-wide share — its whole
    // shape at the coarse and at the fine deflection, and its solids alone — gives three
    // meshings with three keys and three meshes, each exactly its own build, each shared with
    // other backends under its own key; a refusal remembered for one meshing (one deflection,
    // or the whole shape) is never taken for another (the other deflection, or the solids
    // alone), and a part whose whole shape is refused and remembered still gets its solids'
    // mesh in a later run; fails_when=a meshing's key misses what is meshed or the deflection
    // (the solids-only mesh served for the whole shape's or the other way round, the fine mesh
    // for the coarse one, a record settling a meshing it was not measured for, a part's
    // remembered refusal withholding its solids' mesh); why_new=the solids-only meshes join
    // the share and the records (one keyed mesh path); seam=shared_meshes::mesh_key /
    // OcctBackend::obtain_meshes; no_claim=the shim's compound of the solids itself (the loose
    // geometry test).
    #[test]
    fn one_shape_meshed_three_ways_has_three_keys_and_three_meshes() {
        use datum_core::geom::GeometryBackend;
        use shared_meshes::{mesh_key, MeshKey, Refusal};
        let (coarse, fine) = (MESH_LADDER[0], MESH_LADDER[1]);
        let dir = tempfile::tempdir().expect("a cache directory");
        let backend = |at: Option<&std::path::Path>| {
            let mut b = OcctBackend::new();
            b.set_geom_cache_dir(at.map(std::path::Path::to_path_buf));
            b
        };
        // Every meshing key of a handle's shape: whole at coarse, fine; solids at coarse, fine.
        let keys_of = |b: &OcctBackend, h: Handle| -> (shared_meshes::ContentKey, Vec<MeshKey>) {
            let content = b.mesh_keys(&[h], false, 1)[0]
                .clone()
                .expect("a key")
                .content;
            let keys = [MeshOf::Shape, MeshOf::Solids]
                .iter()
                .flat_map(|&of| MESH_LADDER.iter().map(move |&d| (of, d)))
                .map(|(of, d)| mesh_key(&content, of, d))
                .collect();
            (content, keys)
        };
        let reference = |b: &OcctBackend, h: Handle, of: MeshOf, d: f64| {
            mesh_text(&OcctBackend::build_mesh_at(&b.ctx, h, of, d).mesh())
        };
        let arc = |m: &Option<datum_core::collide::MeshInstance>| {
            std::sync::Arc::clone(&m.as_ref().expect("a mesh").mesh)
        };
        // Odd sizes: no other test meshes these shapes.
        let ball = |b: &mut OcctBackend| b.sphere(5.6875).expect("sphere");
        let mut a = backend(Some(dir.path()));
        let ha = ball(&mut a);
        let (content, keys) = keys_of(&a, ha);
        for (x, kx) in keys.iter().enumerate() {
            for ky in &keys[x + 1..] {
                assert_ne!(kx, ky, "every meshing has a key of its own");
            }
        }
        // The whole shape's COARSE meshing remembered as refused: `a` meshes it at the fine
        // deflection (the record is not taken for that meshing).
        assert_eq!(
            a.record_refusals(
                &[(ha, content, MeshOf::Shape, coarse, Refusal::Unusable)],
                1
            ),
            1
        );
        let full_fine = a.obtain_meshes(&[ha], MeshOf::Shape, 1).pop().flatten();
        assert!(full_fine.is_some(), "the fine meshing is built");
        assert_eq!(
            mesh_text(&full_fine),
            reference(&a, ha, MeshOf::Shape, fine)
        );
        assert_eq!(a.mesh_memo_stats().remembered, 1);
        // The share keeps that refusal for this process; a new process without the record
        // meshes the whole shape at the coarse deflection.
        shared_meshes::forget(&keys[0]);
        let mut c = backend(None);
        let hc = ball(&mut c);
        let full_coarse = c.collision_mesh(hc);
        assert!(full_coarse.is_some());
        assert_eq!(
            mesh_text(&full_coarse),
            reference(&c, hc, MeshOf::Shape, coarse)
        );
        assert_ne!(mesh_text(&full_coarse), mesh_text(&full_fine));
        // Its solids alone: a meshing of its own — neither the whole shape's mesh from the
        // share nor its refusal from the record.
        let mut s = backend(Some(dir.path()));
        let hs = ball(&mut s);
        let solids = s.obtain_meshes(&[hs], MeshOf::Solids, 1).pop().flatten();
        assert!(solids.is_some());
        assert_eq!(
            mesh_text(&solids),
            reference(&s, hs, MeshOf::Solids, coarse)
        );
        assert_eq!(s.mesh_memo_stats().remembered, 0);
        for k in &keys[1..] {
            assert!(
                s.remembered_refusal(k).is_none(),
                "one record, for its meshing only"
            );
        }
        // Three meshes; another backend takes each from the share, under its own key (with
        // the share switched off for the process, `DATUM_SHARED_MESHES=off`, it builds each
        // itself: the same three meshes).
        let (af, ac, asl) = (arc(&full_fine), arc(&full_coarse), arc(&solids));
        assert!(!std::sync::Arc::ptr_eq(&af, &ac));
        assert!(!std::sync::Arc::ptr_eq(&af, &asl));
        assert!(!std::sync::Arc::ptr_eq(&ac, &asl));
        let mut d = backend(None);
        let hd = ball(&mut d);
        let got_coarse = d.collision_mesh(hd);
        assert_eq!(mesh_text(&got_coarse), mesh_text(&full_coarse));
        let got = d.obtain_meshes(&[hd], MeshOf::Solids, 1).pop().flatten();
        assert_eq!(mesh_text(&got), mesh_text(&solids));
        if shared_meshes::enabled() {
            assert!(std::sync::Arc::ptr_eq(&arc(&got_coarse), &ac));
            assert!(std::sync::Arc::ptr_eq(&arc(&got), &asl));
            let mut held = shared_meshes::Claims::default();
            match shared_meshes::lookup(&keys[1], &mut held) {
                shared_meshes::Lookup::Done(o) => {
                    assert!(std::sync::Arc::ptr_eq(&o.mesh().expect("a mesh"), &af));
                }
                _ => panic!("the fine meshing is in the share"),
            }
            drop(held);
        }
        // A part with a loose face beside its solid: its whole shape refused (measured, and
        // recorded at both deflections) and its solids meshed; a later run settles the whole
        // shape from the records and still meshes the solids.
        let part = |b: &mut OcctBackend| {
            let block = b.box3(9.1875, 6.3125, 4.5625).expect("box");
            let face = b
                .surface_patch(
                    2,
                    &[
                        [12.0, 0.0, 2.0],
                        [14.0, 0.0, 2.0],
                        [12.0, 6.0, 2.0],
                        [14.0, 6.0, 2.0],
                    ],
                )
                .expect("patch");
            b.compound(&[block, face]).expect("compound")
        };
        let mut e = backend(Some(dir.path()));
        let pe = part(&mut e);
        let (_, pkeys) = keys_of(&e, pe);
        let own = OcctBackend::build_ladder(&e.ctx, pe, MeshOf::Shape);
        assert!(
            own.0.is_none() && own.1,
            "the whole part is refused, measured"
        );
        assert!(e.collision_mesh(pe).is_none());
        let first = e.solids_collision_mesh(pe).expect("a solids-only mesh");
        let solids_own = OcctBackend::build_ladder(&e.ctx, pe, MeshOf::Solids).0;
        assert_eq!(mesh_text(&Some(first.mesh.clone())), mesh_text(&solids_own));
        let recorded: Vec<bool> = pkeys
            .iter()
            .map(|k| e.remembered_refusal(k).is_some())
            .collect();
        assert_eq!(recorded, [true, true, false, false]);
        drop(first);
        pkeys.iter().for_each(shared_meshes::forget);
        let mut f = backend(Some(dir.path()));
        let pf = part(&mut f);
        assert!(f.collision_mesh(pf).is_none());
        assert_eq!(f.mesh_memo_stats().remembered, 2);
        let again = f.solids_collision_mesh(pf).expect("a solids-only mesh");
        assert_eq!(mesh_text(&Some(again.mesh.clone())), mesh_text(&solids_own));
        assert_eq!(f.mesh_memo_stats().remembered, 2);
        keys.iter().chain(&pkeys).for_each(shared_meshes::forget);
    }

    // Value: protects=backends meshing the same shapes AT THE SAME TIME (the lanes of
    // `datum assembly`) each get exactly their own build's meshes, whoever builds and whoever
    // waits — also for parts whose meshing FAILS in the kernel (claims released, passed to
    // waiters), with batches waiting in opposite orders beside a third batch and a single-path
    // caller; fails_when=a waiter gets a half-built or another key's mesh, a claim is never
    // settled, two backends wait on each other (a hang: the timeout), or the result depends
    // on the threads' timing; why_new=the share's claims and waits are new; seam=none;
    // no_claim=how many builds the share saves.
    #[test]
    fn backends_meshing_at_once_get_their_own_builds_meshes() {
        use datum_core::geom::GeometryBackend;
        use std::sync::mpsc;
        // Parts the kernel cannot mesh (no faces: "the shape produced no triangles"), each
        // with a key of its own.
        fn failing_parts(b: &mut OcctBackend) -> Vec<Handle> {
            let empty = b
                .build_brep(&datum_core::geom::brep::BrepDesc::default())
                .expect("an empty compound");
            let nested = b.compound(&[empty]).expect("a compound of it");
            let twice = b.compound(&[empty, nested]).expect("a compound of both");
            vec![empty, nested, twice]
        }
        // They are keyed (so they go through claims and their release), each its own key.
        let mut b = OcctBackend::new();
        let failing = failing_parts(&mut b);
        let keys: Vec<shared_meshes::ContentKey> = b
            .mesh_keys(&failing, false, 1)
            .into_iter()
            .map(|k| k.expect("a faceless part has a key").content)
            .collect();
        assert!(keys[0] != keys[1] && keys[1] != keys[2] && keys[0] != keys[2]);
        assert!(failing
            .iter()
            .all(|&h| !OcctBackend::build_collision_mesh(&b.ctx, h).1));
        for round in 0..4 {
            let (tx, rx) = mpsc::channel();
            for t in 0..4 {
                let tx = tx.clone();
                std::thread::spawn(move || {
                    let mut b = OcctBackend::new();
                    let mut hs = failing_parts(&mut b);
                    hs.extend(share_parts(&mut b));
                    hs.extend(failing_parts(&mut b));
                    // Opposite orders on two batches; a third batch; a single-path caller.
                    let reversed = (t + round) % 4 == 1;
                    if reversed {
                        hs.reverse();
                    }
                    let got = if t == 2 {
                        hs.iter().map(|&h| b.collision_mesh(h)).collect()
                    } else {
                        b.collision_meshes(&hs)
                    };
                    let mut pairs: Vec<(String, String)> = hs
                        .iter()
                        .zip(&got)
                        .map(|(&h, m)| {
                            let own = OcctBackend::build_collision_mesh(&b.ctx, h).0;
                            (mesh_text(m), mesh_text(&own))
                        })
                        .collect();
                    if reversed {
                        pairs.reverse();
                    }
                    let _ = tx.send(pairs);
                });
            }
            drop(tx);
            let texts: Vec<Vec<(String, String)>> = (0..4)
                .map(|_| {
                    rx.recv_timeout(std::time::Duration::from_secs(300))
                        .expect("every backend ends: none waits on another for ever")
                })
                .collect();
            for run in &texts {
                for (got, own) in run {
                    assert_eq!(got, own);
                }
                assert_eq!(run, &texts[0], "every backend meshes the view alike");
                assert_eq!(
                    run.iter().filter(|(got, _)| got == "None").count(),
                    6,
                    "the faceless parts have no mesh, every other part has one"
                );
            }
        }
    }
}
