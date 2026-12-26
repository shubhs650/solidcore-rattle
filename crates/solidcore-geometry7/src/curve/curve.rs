// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::curve::curve::*;
pub(crate) use ::solidcore_geometry1::curve::curve::*;
pub(crate) use ::solidcore_geometry2::curve::curve::*;
pub(crate) use ::solidcore_geometry3::curve::curve::*;
pub(crate) use ::solidcore_geometry4::curve::curve::*;
pub(crate) use ::solidcore_geometry5::curve::curve::*;
pub(crate) use ::solidcore_geometry6::curve::curve::*;

pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry4::curve::curve::p1::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::p1::*;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_geometry1::curve::curve::p2::*;
    pub(crate) use ::solidcore_geometry2::curve::curve::p2::*;
    pub(crate) use ::solidcore_geometry3::curve::curve::p2::*;
    pub(crate) use ::solidcore_geometry4::curve::curve::p2::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::p2::*;
}
pub(crate) mod p3 {
    pub(crate) use ::solidcore_geometry4::curve::curve::p3::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::p3::*;
}
pub(crate) mod p4 {
    pub(crate) use ::solidcore_geometry4::curve::curve::p4::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::p4::*;
}
pub(crate) mod p5 {
    pub(crate) use ::solidcore_geom::curve::curve::p5::*;
    pub(crate) use ::solidcore_geometry3::curve::curve::p5::*;
    pub(crate) use ::solidcore_geometry4::curve::curve::p5::*;
    pub(crate) use ::solidcore_geometry5::curve::curve::p5::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::p5::*;
}
pub(crate) mod p6 {
    pub(crate) use ::solidcore_geometry4::curve::curve::p6::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::p6::*;
}
pub(crate) mod p8 {
    pub(crate) use ::solidcore_geometry4::curve::curve::p8::*;
    pub(crate) use ::solidcore_geometry5::curve::curve::p8::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::p8::*;
}
pub(crate) mod p9 {
    pub(crate) use ::solidcore_geometry4::curve::curve::p9::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::p9::*;
}
pub mod projected_pair;
pub mod projected_pair_all;
pub mod projected_pair_ellipse;
pub mod projected_pair_monotone;
pub(crate) mod turning {
    pub(crate) use ::solidcore_geometry4::curve::curve::turning::*;
    pub(crate) use ::solidcore_geometry6::curve::curve::turning::*;
}

pub(crate) use p2::knots_ignoring_status;
pub(crate) use p2::Curve;
pub(crate) use p2::CurveKind;
pub(crate) use p2::CurvePropertyType;
pub(crate) use p2::KnotsWithStatus;
pub(crate) use p2::LineIntersection;
pub(crate) use p2::OwnerChange;
pub(crate) use p2::StepOff;
pub(crate) use p2::TessStepResult;

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::ApproximateCurveOptions;
pub(crate) use p3::ArcLengthParameter;
