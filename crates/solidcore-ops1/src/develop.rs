// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `develop` has in this crate, besides all that the crates below have under this name.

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
use crate::Error;
use crate::Result;

/// Why a development refuses: the kernel's reason, and the record face it read.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DevelopRefusal {
    /// The record face, where a record call read one.
    pub face: Option<usize>,
    /// The kernel's reason.
    pub why: DevelopFailure,
}

impl std::fmt::Display for DevelopRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self.face {
            Some(face) => write!(f, "face {face}: {}", self.why),
            None => write!(f, "{}", self.why),
        }
    }
}
