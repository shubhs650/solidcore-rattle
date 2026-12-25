// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::band_features` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::blend::band_islands::{chord_radius, holds_more, islands_in_band};
use solidcore::query::api_queries::face_get_boundary_loops;
use solidcore::topology::{edge, EdgeId};

use crate::body::Body;
use crate::{Error, Order, PointClass, Result};

/// What a feature inside a round's band is ([`Error::BandFeatureLost`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BandFeatureKind {
    /// A hole or pocket: the void it makes in the part.
    Hole,
    /// A boss or rib: material standing on the face.
    Boss,
}
