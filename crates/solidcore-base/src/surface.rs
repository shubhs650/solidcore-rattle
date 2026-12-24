// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Surface geometry: plane, cylinder, cone, sphere, torus, B-spline, extrusion,
//! revolution, offset and blend surfaces, as a concrete `enum` with evaluation,
//! normals, derivatives and closest point.
//!
//! Upstream: `SmSurface` and its subclasses (`SmPlane`, `SmCylinder`, `SmCone`,
//! `SmSphere`, `SmTorus`, `SmBSplineSurface`, `SmSurfOfExtrusion`,
//! `SmSurfOfRevolution`, `SmOffsetSurface`, `SmBlendSurface`, ...) in `source/SMLib`,
//! and `SM_API/SmApiSurfaces`.

pub mod extend;
pub mod procedural_blend;
#[allow(clippy::module_inception)]
pub mod surface;
