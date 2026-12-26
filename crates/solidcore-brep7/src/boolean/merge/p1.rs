// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::boolean::merge::p1::*;
pub(crate) use ::solidcore_brep5::boolean::merge::p1::*;
pub(crate) use ::solidcore_brep6::boolean::merge::p1::*;

use std::collections::{BTreeMap, BTreeSet, HashSet};

use crate::boolean::topology_intersector::p1::Relations;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::a_object::{self, BooleanOperation};
#[cfg(feature = "test-support")]
use crate::geom::attribute::ObjectKey;
use crate::geom::attribute::{ids, AttributeStore};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::Context;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions, BrepQuery};
use crate::topology::brep::p4;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::shell;
use crate::topology::topology::{self as topo};
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, FaceuseId, RegionId, ShellId, VertexId};

/// The merge's own control data, separate from the intersector's implementation.
/// `T` is owned by `boolean.topology_intersector_p1`; no second intersector type
/// or set of operand pointers is introduced here.
#[derive(Debug, Clone)]
pub struct MergeState<T> {
    /// The five Boolean control flags (the inline `Set*` members).
    pub options: MergeOptions,
    /// `m_lTagID`, initially zero.
    pub tag_id: i64,
    /// `m_bManifoldBoolean` (try fixing non-manifold cases): `TRUE` from the B-rep
    /// constructor; `None` from the context-only one, which leaves it uninitialised
    /// (a reader must treat `None` as upstream's indeterminate value).
    pub manifold_boolean: Option<bool>,
    /// `m_bIntersectionLoopClosed` (output status: `FALSE` when the result has an
    /// open intersection loop): as [`MergeState::manifold_boolean`].
    pub intersection_loop_closed: Option<bool>,
    /// `m_vTI`; its construction is the intersector owner's responsibility.
    pub intersector: T,
}

impl<T> MergeState<T> {
    /// Initialise the context-only `SmMerge` constructor's own members.
    /// Upstream constructs the intersector with null operands, `SM_EFF_ZERO_SQ`
    /// distance tolerance and a 30 degree angle tolerance before this step.
    #[must_use]
    pub fn new(intersector: T) -> Self {
        Self {
            options: MergeOptions::default(),
            tag_id: 0,
            // not in the context-only constructor's initialiser list
            manifold_boolean: None,
            intersection_loop_closed: None,
            intersector,
        }
    }

    /// `SetMergeOptions`: a null options pointer leaves all flags unchanged.
    pub fn set_merge_options(&mut self, options: Option<&MergeOptions>) {
        if let Some(options) = options {
            self.options = *options;
        }
    }
}
