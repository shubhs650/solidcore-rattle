// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::poly` has in this crate, besides all that the crates below have under this name.


use crate::error::query::QueryFailure;
use crate::error::{Result, SolidError};
use crate::geom::a_object::{self, AObject, CacheStore};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::Context;
use crate::geom::extent1d::ExtentPointType;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::polygon_area;
use crate::geom::geom_utility::p2::is_point_on_segment;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::point_set::PointSet3d;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol;
use crate::geom::vector2d::Vec2;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, UNDEF_DOUBLE};
use crate::topology::{vertex, Brep, FaceId, VertexId};

// `SM_ERR_INVALID_INPUT`.

macro_rules! poly_id {
    ($(#[$doc:meta])* $name:ident) => {
        $(#[$doc])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(pub u32);

        impl $name {
            /// Builds an id from a raw slot index.
            #[must_use]
            pub const fn from_index(index: u32) -> Self {
                Self(index)
            }

            /// The raw slot index of this id.
            #[must_use]
            pub const fn index(self) -> u32 {
                self.0
            }
        }
    };
}

poly_id!(
    /// Identifies a [`PolyVertex`] of a [`PolyBrep`].
    PolyVertexId
);
poly_id!(
    /// Identifies a [`PolyEdge`] of a [`PolyBrep`].
    PolyEdgeId
);
poly_id!(
    /// Identifies a [`PolyFace`] (plain or composite) of a [`PolyBrep`].
    PolyFaceId
);
