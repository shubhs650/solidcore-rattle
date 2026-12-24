// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::brep` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::query::brep::*;

pub mod ray;
pub use ray::PreparationRequest;
pub use ray::RayPreparation;

use core::cell::OnceCell;

use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::query::QueryFailure;
use crate::error::{native_failure, EntityRef, Result, SolidError};
use crate::geom::attribute::{Attribute, AttributeValue, Behavior};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::api_intersectors::CURVE_TOLERANCE;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::{Counted, Kernel};
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::knots::Side;
use crate::primitive::api_curves::create_line_segment;
use crate::query::api_queries::surface_closest_point;
use crate::query::edge as qe;
use crate::query::face::{p1 as qf1, p3 as qf3};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1 as bp1;
use crate::topology::brep_cache::arena_identity;
use crate::topology::brep_cache::CacheObject;
use crate::topology::{edge, face, vertex, Brep, BrepEdit, BrepId, FaceId, NamingScheme, RegionId};

pub const OP_TIGHT_BOX: &str = "query::brep::calculate_tight_bounding_box";

/// A B-rep an upstream `const` query may still edit (`PointClassify` attaches missing
/// UV trim curves, and `SetUVTrimCurve` raises the edge tolerances to fit them): the
/// caller's, lent mutably, where the edits persist as upstream; or one the caller holds
/// shared, edited on a private copy made at the first edit, whose edits are lost when
/// the query returns. Built with `From` from `&mut Brep` or `&Brep`.
#[derive(Debug)]
pub enum LazyBrep<'a> {
    /// The caller's B-rep, edited in place.
    Own(&'a mut Brep),
    /// A B-rep the caller holds shared.
    Shared {
        /// The caller's B-rep.
        source: &'a Brep,
        /// Its private copy, made at the first edit.
        copy: Option<Box<Brep>>,
    },
    /// A B-rep read only, with its UV trim curves made: an edit is not made, on it or on
    /// a copy; the query that would make one returns
    /// [`SolidError::PreparationRequired`] instead.
    Prepared(&'a Brep),
}

impl<'a> From<&'a mut Brep> for LazyBrep<'a> {
    fn from(b: &'a mut Brep) -> Self {
        Self::Own(b)
    }
}

impl<'a> From<&'a Brep> for LazyBrep<'a> {
    fn from(source: &'a Brep) -> Self {
        Self::Shared { source, copy: None }
    }
}

impl LazyBrep<'_> {
    /// The B-rep as it stands (the copy once made).
    #[must_use]
    pub fn get(&self) -> &Brep {
        match self {
            Self::Own(b) => b,
            Self::Shared { source, copy } => copy.as_deref().unwrap_or(source),
            Self::Prepared(b) => b,
        }
    }

    /// The B-rep to edit, copying a shared one first: a copy that stands for it
    /// ([`Brep::clone_standing_for_self`]: the same ids, its geometry's owners kept).
    ///
    /// # Errors
    ///
    /// Those of [`Brep::clone_standing_for_self`], at the first edit of a shared B-rep;
    /// [`SolidError::PreparationRequired`] for a [`LazyBrep::Prepared`] one.
    pub fn get_mut(&mut self) -> Result<&mut Brep> {
        match self {
            Self::Own(b) => Ok(b),
            Self::Shared { source, copy } => match copy {
                Some(c) => Ok(c),
                slot @ None => Ok(slot.insert(Box::new(source.clone_standing_for_self()?))),
            },
            Self::Prepared(_) => Err(SolidError::PreparationRequired {
                operation: OP_TIGHT_BOX,
            }),
        }
    }
}
