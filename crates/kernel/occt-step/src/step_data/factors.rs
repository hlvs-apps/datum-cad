// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepData_Factors`.

/// What the lengths and angles of a file are multiplied by.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepFactors {
    pub length_factor: f64,
    pub plane_angle_factor: f64,
    pub solid_angle_factor: f64,
    pub factor_radian_degree: f64,
    pub factor_degree_radian: f64,
    pub cascade_unit: f64,
}

impl Default for StepFactors {
    fn default() -> Self {
        Self {
            length_factor: 1.,
            plane_angle_factor: 1.,
            solid_angle_factor: 1.,
            factor_radian_degree: 1.,
            factor_degree_radian: 1.,
            cascade_unit: 1.,
        }
    }
}

impl StepFactors {
    /// `InitializeFactors`. The unit of the program stays.
    pub fn initialize(&mut self, length: f64, plane_angle: f64, solid_angle: f64) {
        self.length_factor = length;
        self.plane_angle_factor = plane_angle;
        self.solid_angle_factor = solid_angle;
        self.factor_radian_degree = 1. / plane_angle;
        self.factor_degree_radian = plane_angle;
    }
}
