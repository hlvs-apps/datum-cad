//! The structs that the bridge gives back.

/// An imported shape: its handle and a hash of the bytes of the file (FNV-1a, 16 hex digits).
#[derive(Clone, Debug)]
pub struct ImportResult {
    pub handle: usize,
    pub hash: String,
}

/// The feature that an imported part is mated by: its size (mm), and its axis as a direction of
/// length 1 and a point (mm). Either sense of the axis may come out.
#[derive(Clone, Copy, Debug)]
pub struct MateResult {
    pub diameter: f64,
    pub depth: f64,
    pub axis_dir_x: f64,
    pub axis_dir_y: f64,
    pub axis_dir_z: f64,
    pub axis_loc_x: f64,
    pub axis_loc_y: f64,
    pub axis_loc_z: f64,
}

/// A box along the axes (mm).
#[derive(Clone, Copy, Debug)]
pub struct BBoxResult {
    pub min_x: f64,
    pub min_y: f64,
    pub min_z: f64,
    pub max_x: f64,
    pub max_y: f64,
    pub max_z: f64,
}

/// A centre of mass (mm).
#[derive(Clone, Copy, Debug)]
pub struct CentroidResult {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// The answer to one pair query: the first measurement, or why it failed, and the second one:
/// `then_state` 0 it was not taken, 1 `then`, 2 `then_error`.
#[derive(Clone, Debug, Default)]
pub struct PairAnswerRaw {
    pub first_ok: bool,
    pub first: f64,
    pub first_error: String,
    pub then_state: u8,
    pub then: f64,
    pub then_error: String,
}
