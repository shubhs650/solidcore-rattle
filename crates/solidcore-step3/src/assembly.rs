// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `assembly` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_step1::assembly::*;
pub(crate) use ::solidcore_step2::assembly::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use crate::vec::Vec3Geom as _;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, TAU};

use crate::kernel::{CurveEval, SurfaceEval};
use solidcore_ops::curve_gap::GapFace;
use solidcore_ops::pcurve::{self, EdgeUse, TrimEdge, TrimFace, TrimUse, Trims};
use solidcore_record::Vec3;
use solidcore_record::brep::{
    self, Brep, Curve as BCurve, Curve2, Edge, EdgeUseRef, Face, Frame, Loop, Natural, OrientedEdge, OrientedFace, Region, Shell,
    Surface as BSurface, Vertex,
};

use crate::geom::P3;
use crate::read::R;
use crate::topology::swept::Extent;
use solidcore::math::det;

/// Methods of [`Assembly`] that need more than its own crate has.
pub trait AssemblyInStep3<'t>: Sized {
    fn add_edge_on(&mut self, origin: u64, curve: BCurve, ends: [u32; 2]) -> R<(u32, bool)>;
}

impl<'t> AssemblyInStep3<'t> for Assembly<'t> {
    /// An edge between vertices `ends` on `curve` where the producer gives no interval: the
    /// interval is where the vertices lie on the curve (the whole of a closed curve when both
    /// ends are one vertex or one point), the edge running from `ends[0]` along the curve, as a
    /// STEP edge is read. Then as [`Assembly::add_edge`].
    fn add_edge_on(&mut self, origin: u64, curve: BCurve, ends: [u32; 2]) -> R<(u32, bool)> {
        let (ps, pe) = (self.point(ends[0])?, self.point(ends[1])?);
        let closed = ends[0] == ends[1];
        let full = closed || ps == pe;
        let (curve, interval, with) =
            crate::topology::record_edge(curve, ps, pe, closed, full, self.tol).map_err(|m| format!("edge #{origin}: {m}"))?;
        let (e, along) = self.add_edge(origin, curve, interval, if with { ends } else { [ends[1], ends[0]] })?;
        Ok((e, along == with))
    }
}

/// The exact spline of a hyperbola edge over `interval` in the hyperbola's parameter: about
/// `center`, `axis` its plane's normal, `reference` its major axis (`center + a cosh t x +
/// b sinh t y`). Its ends and knots are at the hyperbola's parameters; between knots its
/// parameter is not the hyperbola's (see `topology::hyperbola_curve`).
pub fn hyperbola_curve(center: P3, axis: P3, reference: P3, radii: [f64; 2], interval: [f64; 2]) -> BCurve {
    crate::topology::hyperbola_curve(&crate::geom::Placement { origin: center, axis, ref_direction: reference }, radii[0], radii[1], interval)
}
