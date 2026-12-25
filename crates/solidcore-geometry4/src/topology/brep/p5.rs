// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p5` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{MarkLock, ALL_MARKS};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::ZONE_TOL_3D;
use crate::math::{max2, Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::face::p4 as face_p4;
use crate::topology::VertexuseId;
use crate::topology::vertex;
use crate::topology::EdgeId;
use crate::topology::FaceId;
use crate::topology::FaceuseId;
use crate::topology::LoopId;
use crate::topology::RegionId;
use crate::topology::ShellId;
use crate::topology::VertexId;
use std::collections::{BTreeMap, BTreeSet};

/// The existing topology notification environment: real records, attributes,
/// context and entity-to-object mapping, shared with edge editing.
pub use crate::topology::edge::NotifyEnv as EditNotifyEnv;
