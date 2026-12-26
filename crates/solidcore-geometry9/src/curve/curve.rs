// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::curve::curve::*;
pub(crate) use ::solidcore_geometry1::curve::curve::*;
pub(crate) use ::solidcore_geometry2::curve::curve::*;
pub(crate) use ::solidcore_geometry3::curve::curve::*;
pub(crate) use ::solidcore_geometry4::curve::curve::*;
pub(crate) use ::solidcore_geometry5::curve::curve::*;
pub(crate) use ::solidcore_geometry6::curve::curve::*;
pub(crate) use ::solidcore_geometry7::curve::curve::*;
pub(crate) use ::solidcore_geometry8::curve::curve::*;

pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;
pub(crate) mod p7 {
    pub(crate) use ::solidcore_geometry4::curve::curve::p7::*;
    pub(crate) use ::solidcore_geometry8::curve::curve::p7::*;
}
pub mod p8;
pub mod p9;
pub(crate) mod projected_pair {
    pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair::*;
    pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair::*;
    pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair::*;
    pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair::*;
}
pub(crate) mod projected_pair_all {
    pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_all::*;
    pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_all::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_all::*;
    pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_all::*;
    pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair_all::*;
}
pub(crate) mod projected_pair_ellipse {
    pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_ellipse::*;
    pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_ellipse::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_ellipse::*;
    pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_ellipse::*;
    pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair_ellipse::*;
}
pub(crate) mod projected_pair_monotone {
    pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_monotone::*;
    pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_monotone::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_monotone::*;
    pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_monotone::*;
    pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair_monotone::*;
}
pub mod turning;

pub(crate) use p2::{
    knots_ignoring_status, Curve, CurveEvaluate, CurveKind, CurvePropertyType, KnotsWithStatus,
    LineIntersection, OwnerChange, StepOff, TessStepResult,
};

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::ApproximateCurveOptions;
pub use p3::compute_crvs_normal;
pub(crate) use p3::ArcLengthParameter;
