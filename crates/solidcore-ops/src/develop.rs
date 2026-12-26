// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `develop` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::develop::*;
pub use ::solidcore_ops2::develop::*;
pub use ::solidcore_ops3::develop::*;
pub use ::solidcore_ops4::develop::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::develop::chart::Chart;
use solidcore::develop::face as kf;
use solidcore::develop::flat as kflat;
use solidcore::develop::fold as kfold;
use solidcore::develop::hermite as kh;
use solidcore::develop::rigid::{Rigid2, Uncertainty};
use solidcore::develop::tangent as ktan;
pub use solidcore::develop::tangent::AxisSide;
pub use solidcore::develop::DevelopFailure;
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

#[cfg(test)]
pub mod tests {
    #![allow(clippy::unwrap_used)]

    use super::*;
    use solidcore::eval::{Curve, Surface as KSurface};

    /// A folded face that lists an edge twice is refused, not written with the edge twice.
    #[test]
    fn a_folded_face_listing_an_edge_twice_is_refused() {
        let edge = |a: u32, b: u32| kfold::FoldedEdge {
            curve: Curve::Line {
                start: [0.0, 0.0, 0.0],
                end: [1.0, 0.0, 0.0],
            },
            interval: [0.0, 1.0],
            vertices: [a, b],
            forward: true,
            bound: 0.0,
        };
        let face = |loops: Vec<Vec<u32>>| kfold::FoldedFace {
            surface: KSurface::Plane {
                origin: [0.0, 0.0, 0.0],
                u_axis: [1.0, 0.0, 0.0],
                v_axis: [0.0, 1.0, 0.0],
            },
            domain: [[0.0, 1.0], [0.0, 1.0]],
            vertices: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            edges: vec![edge(0, 1), edge(1, 0)],
            loops,
            forward: true,
        };
        assert_eq!(canonical(face(vec![vec![0, 1]])).unwrap().edges.len(), 2);
        assert_eq!(
            canonical(face(vec![vec![0, 1, 0]])).unwrap_err(),
            Error::Exception
        );
    }
}
