// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::step_edge` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::curve::step_edge::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::kernel::Kernel;
use crate::math::Point3;

pub fn periodic(
    k: &Kernel,
    curve: &Curve,
    vertices: EdgeVertices,
    same_sense: bool,
) -> Result<(f64, f64, bool)> {
    let (ts, d) = match vertices {
        EdgeVertices::Single(v) => (finite(curve.step_inversion(k, v)?)?, PERIOD),
        EdgeVertices::Pair { start, end } => {
            let ts = finite(curve.step_inversion(k, start)?)?;
            let te = finite(curve.step_inversion(k, end)?)?;
            let d = if same_sense {
                turn(ts, te)
            } else {
                turn(te, ts)
            };
            (ts, d)
        }
    };
    let te = if same_sense { ts + d } else { ts - d };
    // the kernel's angular limits, -360 <= min <= max <= 360
    let (lo, hi) = (ts.min(te), ts.max(te));
    let shift = if hi > PERIOD {
        -PERIOD
    } else if lo < -PERIOD {
        PERIOD
    } else {
        0.0
    };
    Ok((ts + shift, te + shift, false))
}
