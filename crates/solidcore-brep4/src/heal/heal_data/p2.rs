// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::heal_data::p2` has in this crate, besides all that the crates below have under this name.


use crate::error::heal::HealFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::hash_table::{
    gap_histogram_index, FindPairsOptions, ObjsInVoxels, GAP_HISTOGRAM_BUCKETS,
};
use crate::geom::tol::{
    brep_calc_face_zone_tol_3d, brep_calc_vertex_zone_tol_3d, brep_model_size_estimate,
    brep_size_calc_gap_zone_tol_3d, brep_size_zone_tol_3d, calc_gap_zone_tol,
    context_model_size_estimate, gap_gain, set_brep_model_size_estimate,
    size_estimate_to_zone_tol_3d, zone_tol3d, LARGE_SMALL_SIZE_RATIO, USE_DEFAULT,
};
use crate::heal::face_props::{
    FaceProps, HealerOpType, LoopObject, MixedLinkType, PropStage, Tri, TriedLinkType,
};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{BIG_DOUBLE, EFF_ZERO, UNDEF_DOUBLE};
use crate::topology::brep::validation::{vertex_ball_reaches, GROWTH_PAST_RATIO};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2;
use crate::topology::trimming_tools::edge_uv_extremes;
use crate::topology::{
    edge, loopuse, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, LoopId, RegionId, ShellId,
    VertexId, VertexuseId,
};
use crate::EntityRef;

// ---- property records -----------------------------------------------------------------

/// `SmObjProps`: the base of every props record.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ObjProps {
    /// `m_bBadBackPointer`.
    pub bad_back_pointer: Tri,
}

// ---- arenas ---------------------------------------------------------------------------

macro_rules! props_id {
    ($(#[$m:meta])* $name:ident) => {
        $(#[$m])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(pub usize);

        impl $name {
            /// The allocation index.
            #[must_use]
            pub const fn index(self) -> usize {
                self.0
            }
        }
    };
}

props_id!(
    /// A vertex props record of a [`HealData`] (an `SmVertexProps*`).
    VertexPropsId
);

/// Conversion between an arena id and its allocation index.
pub trait ArenaId: Copy {
    /// The id of allocation `i`.
    fn from_slot(i: usize) -> Self;
    /// The allocation index.
    fn slot(self) -> usize;
}

macro_rules! arena_id {
    ($name:ident) => {
        impl ArenaId for $name {
            fn from_slot(i: usize) -> Self {
                Self(i)
            }
            fn slot(self) -> usize {
                self.0
            }
        }
    };
}
arena_id!(VertexPropsId);

/// Access to the records the elements of a problem array name (what upstream reaches
/// by dereferencing the element pointer).
pub trait PropsStore<I> {
    /// The record type.
    type Props;
    /// The record of `id`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a freed or unknown id (a dangling pointer
    /// upstream).
    fn props(&self, id: I) -> Result<&Self::Props>;
    /// The record of `id`, mutable.
    ///
    /// # Errors
    ///
    /// As [`PropsStore::props`].
    fn props_mut(&mut self, id: I) -> Result<&mut Self::Props>;
}
