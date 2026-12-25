// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep`: points, curves and surfaces as entities.
//!
//! A class with its constructors, `IsDone` and `Value` is one function for geometry in space and one, with `2d` at its end,
//! for that in the plane. `None` is `IsDone() == false`. The entities are made, but not put on the list of the model; that
//! does whoever uses them, with `add_with_refs`.

pub mod make_axis1_placement;
pub mod make_axis2_placement2d;
pub mod make_axis2_placement3d;
pub mod make_bounded_curve;
pub mod make_bounded_surface;
pub mod make_bspline_curve_with_knots;
pub mod make_bspline_curve_with_knots_and_rational_bspline_curve;
pub mod make_bspline_surface_with_knots;
pub mod make_bspline_surface_with_knots_and_rational_bspline_surface;
pub mod make_cartesian_point;
pub mod make_cartesian_transformation_operator;
pub mod make_circle;
pub mod make_conic;
pub mod make_conical_surface;
pub mod make_curve;
pub mod make_cylindrical_surface;
pub mod make_direction;
pub mod make_elementary_surface;
pub mod make_ellipse;
pub mod make_hyperbola;
pub mod make_line;
pub mod make_parabola;
pub mod make_plane;
pub mod make_polyline;
pub mod make_rectangular_trimmed_surface;
pub mod make_spherical_surface;
pub mod make_surface;
pub mod make_surface_of_linear_extrusion;
pub mod make_surface_of_revolution;
pub mod make_swept_surface;
pub mod make_toroidal_surface;
pub mod make_vector;
