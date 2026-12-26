// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `develop` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops1::develop::*;
pub(crate) use ::solidcore_ops2::develop::*;
pub(crate) use ::solidcore_ops3::develop::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::develop::chart::Chart;
use solidcore::develop::face as kf;
use solidcore::develop::flat as kflat;
use solidcore::develop::fold as kfold;
use solidcore::develop::hermite as kh;
use solidcore::develop::rigid::{Rigid2, Uncertainty};
use solidcore::develop::tangent as ktan;
pub(crate) use solidcore::develop::tangent::AxisSide;
pub(crate) use solidcore::develop::DevelopFailure;
use solidcore::eval::form;
use solidcore::math::Vec2;
use solidcore_record::brep::{
    Brep, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace, Region, Shell, Surface,
    Vertex, VERSION,
};
use solidcore_record::{Region2, Seg2};

use crate::label::edge_curve_interval;
use crate::pcurve::{self, EdgeUse};
use crate::session::{run, Answer};
use crate::stitch::Sewn;
use crate::{Body, Error, Result};

/// The pieces, each folded (`fold`), sewn into one sheet at `tolerance`. A piece's refusal names
/// the piece: its [`DevelopRefusal::face`] is the piece's index here.
///
/// # Errors
/// [`Error::Argument`] for no piece; otherwise as [`fold`] for a piece (its index named), and the
/// sewing's refusal ([`crate::stitch::sew`]).
pub fn fold_sew(pieces: &[(Development, Region2)], at: f64, tolerance: f64) -> Result<Sewn> {
    if pieces.is_empty() {
        return Err(Error::Argument);
    }
    let bodies = pieces
        .iter()
        .enumerate()
        .map(|(i, (development, region))| {
            fold(development, region, at, tolerance).map_err(|e| at_face(e, i))
        })
        .collect::<Result<Vec<Body>>>()?;
    let refs: Vec<&Body> = bodies.iter().collect();
    crate::stitch::sew(&refs, tolerance)
}
