// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Core geometric value types and tolerance helpers: 2D/3D vectors, extents
//! (bounding boxes and intervals), pseudo boxes, transforms and the `SmTol`
//! tolerance policy.
//!
//! Upstream: `source/SMLib/{inc,src}/SmVector2d`, `SmVector3d`, `SmExtent*`,
//! `SmPseudoBox`, `SmTol`, `SmTransform`, `SmMatrix` and related `geom.*` units of
//! the port's unit plan.

#[cfg_attr(target_feature = "sse2", path = "geom/certified.rustc.rs")]
pub mod certified;
pub mod context;
pub mod datum;
/// Planar endpoint incidence through a tolerance grid: cad-geom's, on its plain points.
pub use cad_geom::endpoint_incidence;
pub mod form_fill;
pub mod geom_utility;
pub mod ordered_solve;
pub mod parameter_line;
/// Outward-rounded gap bounds between rational rims: `solidcore-nurbs`, shared with the applications.
pub use solidcore_nurbs::rim_coincidence;
pub mod spline_interpolation;
pub mod spline_space;
pub mod tol;
pub mod vector2d;
pub mod vector3d;
