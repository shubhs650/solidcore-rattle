// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p4::arena_pair` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::boolean::merge::p4::arena_pair::*;

use super::notification_keys::NotificationKeys;
use crate::boolean::topology_intersector::p1 as ti;
use crate::curve::curve::Curve as SmCurve;
use crate::error::boolean::BooleanFailure;
use crate::error::geom::GeomFailure;
use crate::geom::a_object::BREP_TYPE;
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{ObjectRef, ShapeMember};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{update_object_tolerance_within, TopologyToUpdate};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p6::MergeContext;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, MergeOutputs, PointClassType, PointClassification,
};
use crate::intersect::topology_solver::p1::TopologyObjects;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p2::point_classify;
use crate::query::face::p2::PointClassifyOptions;
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p7;
use crate::topology::brep_cache::{arena_identity, BrepCache, CacheObject, CacheSource};
use crate::topology::edge as ed;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3 as fp3;
use crate::topology::face::p3::FaceIntersectCaches;
use crate::topology::face::p3::FaceIntersectOptions;
use crate::topology::loopuse as lu;
use crate::topology::proto_topology::p1::ProtoTopology;
use crate::topology::vertex as vx;
use crate::topology::{
    Brep, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, RegionId, VertexId,
    VertexuseId,
};
use crate::{EntityRef, SolidError};
use std::cell::Cell;
use std::rc::Rc;

/// The identity callbacks of each operand's edits that a [`MergeContext`] borrows for as
/// long as it borrows the pair (`NotificationKeys` builds its identities on the call).
/// A curve identity the caller's keys refuse cannot be returned through the context's
/// infallible callback: the first refusal is kept (with a placeholder identity returned)
/// and [`ArenaPair::take_identity_failure`] reports it, so the merge fails with it.
pub struct Identities<'a> {
    pub objects: [Box<dyn Fn(EntityRef) -> ObjectRef + 'a>; 2],
    pub curves: [Box<dyn Fn(EdgeId, i64) -> ObjectRef + 'a>; 2],
    pub failure: Rc<Cell<Option<SolidError>>>,
}

impl core::fmt::Debug for Identities<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Identities").finish_non_exhaustive()
    }
}

impl<'a> Identities<'a> {
    pub fn new(keys: NotificationKeys<'a>) -> Self {
        let failure: Rc<Cell<Option<SolidError>>> = Rc::new(Cell::new(None));
        let object = move |other: bool| -> Box<dyn Fn(EntityRef) -> ObjectRef + 'a> {
            Box::new(move |e| keys.object(other, e))
        };
        let curve = |other: bool| -> Box<dyn Fn(EdgeId, i64) -> ObjectRef + 'a> {
            let failure = Rc::clone(&failure);
            Box::new(move |e, kind| {
                keys.curve(other, e, kind).unwrap_or_else(|err| {
                    let first = failure.take();
                    failure.set(first.or(Some(err)));
                    ObjectRef {
                        key: ObjectKey(u64::MAX),
                        type_code: kind,
                    }
                })
            })
        };
        Self {
            objects: [object(false), object(true)],
            curves: [curve(false), curve(true)],
            failure,
        }
    }
}
