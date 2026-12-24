// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve_n_lib` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::interval::Ivl;
use crate::error::nurbs::BSplineFailure;
use crate::error::{nurbs::NurbsFailure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::are_same_to_tol;
use crate::geom::tol::map_to_1d;
use crate::geom::tol::ScaledZero;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{min2, EFF_ZERO};
use crate::nurbs::math::NOW;
use crate::nurbs::math::NOZ;

/// Optional outcome of an actual copy's source-parameter construction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CopySourceOutcome {
    /// No complete unchanged source frame was certified.
    #[default]
    Uncertified,
    /// The actual copied definition retained its source parameter frame.
    Preserved,
}

/// Optional actual retained source domain of a completed physical trim.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum TrimSourceOutcome {
    /// A plan, failure, cleanup or rewrite has no proved source-domain transport.
    #[default]
    Uncertified,
    /// This source interval was retained by the actual unchanged construction.
    Retained(Extent1d),
}
