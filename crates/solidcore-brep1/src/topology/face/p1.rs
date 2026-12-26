// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::face::p1::*;

use core::cmp::Ordering;

use crate::curve::curve::p2::evaluate_geometric;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_ASSERT_FAILURE,
    SM_ERR_NULL_POINTER,
};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::IdentitySlot;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::periodic_extent1d::PeriodicExtent1d;
use crate::geom::tol::are_same_to_tol;
use crate::geom::vector2d::Point2;
use crate::heal::face_props::LoopObject;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::{ClassGeometry, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{OrientType, TrimOptions};
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p2 as brep_p2;
use crate::topology::brep::p3 as brep_p3;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3 as fp3;
use crate::topology::loopuse as lu1;
use crate::topology::loopuse::QueryTopology;
use crate::topology::trimming_tools as tt;
use crate::topology::vertex as vx;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, VertexId, VertexuseId,
};

/// Test-only fault injection for [`complete_imported_face_seams`], compiled out of every
/// other build: the retained-seam attempt is reached only by an import whose seam trim runs
/// a sliver past the cut, which no small body makes, so a test forces the branch decisions
/// and the error the attempt then returns.
#[cfg(feature = "test-support")]
pub mod seam_faults {

    use std::cell::Cell;

    /// What a test forces; the default forces nothing.
    #[derive(Clone, Copy, Default)]
    pub struct SeamFaults {
        /// Mark the face's internal seams for replacement and the face as needing completion.
        pub force_redundant: bool,
        /// The deleting attempt reports that it inserted no seam.
        pub first_inserts_nothing: bool,
        /// The retained-seam attempt fails with a cancellation once it has edited the body.
        pub retained_cancelled: bool,
    }

    thread_local! {
        pub static FAULTS: Cell<SeamFaults> = const {
            Cell::new(SeamFaults {
                force_redundant: false,
                first_inserts_nothing: false,
                retained_cancelled: false,
            })
        };
    }
}
