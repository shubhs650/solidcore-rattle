// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend` has in this crate, besides all that the crates below have under this name.


use crate::math::det;
use std::cell::Cell;

use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::math::EFF_ZERO_PARAM;
use crate::nurbs::math::gamma;
use crate::nurbs::math::NOW;

/// Why an extension is refused ([`SolidError::ExtendRefused`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExtendRefusal {
    /// A weight of the extension would not be positive within the distance asked; the refusal
    /// names the longest distance whose weights are.
    WeightVanishes,
    /// A sphere's latitude would run past its pole; the refusal names the arc to the pole.
    PastPole,
    /// A cone would run past its apex; the refusal names the slant length to it, less its
    /// rounding.
    PastApex,
    /// A sweep or tube angle, or a Natural continuation on the ellipse of a side's edge row,
    /// would run over a full turn; the refusal names the arc to the full turn (for a row, the
    /// length across the side there; none where the row already makes the turn).
    OverATurn,
    /// The length across the side at the distance could not be measured to the stop (a leaf
    /// too short to cut again before it converged, a rounding part or an extension bound past
    /// `1e-6` of the distance): the refusal names the longest distance found that is, if
    /// any.
    NotExact,
    /// A curve made longer keeping its control polygon's proportions
    /// ([`crate::nurbs::crv_basic::Curve::extend_keeping_proportion`]) whose growth in arc
    /// length is not certified within its tolerance of the length asked: the stretch that
    /// reaches it was not bracketed or not found, or the arc lengths' certified enclosures
    /// were not narrow enough. Names no distance.
    LengthNotMet,
    /// A trimmed edge moved across its surface past its radius of curvature on the surface:
    /// its offset's geodesics cross and the offset folds over itself
    /// ([`crate::topology::brep::trim_extend::curved`]). A shorter distance may not fold.
    /// Names no distance.
    Folds,
    /// A trimmed edge's offset, or a geodesic carrying a neighbour to it, runs out of the
    /// surface's parameter box past a side that is not continued
    /// ([`crate::topology::brep::trim_extend::curved`]). A shorter distance may stay on it.
    /// Names no distance.
    LeavesSurface,
    /// A trimmed face's grown trim runs past the sides its surface was continued across
    /// ([`crate::topology::brep::trim_extend::curved`]). A shorter distance may not. Names no
    /// distance.
    PastContinuation,
    /// A trimmed face's grown trim crosses the face's own outline
    /// ([`crate::topology::brep::trim_extend::curved`]). A shorter distance may not. Names no
    /// distance.
    CrossesOutline,
}
