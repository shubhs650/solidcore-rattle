// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::srf_offset` has in this crate, besides all that the crates below have under this name.


use crate::error::{nurbs::NurbsFailure, Result, SolidError};
use crate::math::det;
use crate::math::{max2, Vec3};
use crate::nurbs::crv_basic::{ConicType, Curve};
use crate::nurbs::crv_fit::p1::interp_knot_vector;
use crate::nurbs::crv_offset::OffsetParam;
use crate::nurbs::geom::{normalize, pt_along_vector, Rectangle, LINE_TOL};
use crate::nurbs::index::{get, set, storage, sx, ux};
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::{float_op_is_bad, CPoint, FloatOp, MODEL_TOL};
use crate::nurbs::srf_basic::{Direction, Surface};
use crate::nurbs::srf_common::{corner_pts, extrude_crv, revolved_srf};
use crate::nurbs::srf_fit::{interp_given_knots, lst_sq_approx, param_values};
use crate::nurbs::srf_nurb::SurfaceKind;
use crate::nurbs::srf_tool::p1::decompose_to_bez;

impl Surface {

    /// The `del >= slm` branch of `N_SrfOffset` on this unit-square Bezier patch:
    /// moves every control point along the unit normal at its uniform parameter.
    pub fn offset_patch_net(&mut self, d: f64, p: usize, q: usize) -> Result<()> {
        let uinc = 1.0 / p as f64;
        let vinc = 1.0 / q as f64;

        let mut nrm = vec![vec![Vec3::new(0.0, 0.0, 0.0); q + 1]; p + 1];
        for (ii, row) in nrm.iter_mut().enumerate() {
            let mut ul = ii as f64 * uinc;
            if ul > 1.0 {
                ul = 1.0;
            }
            for (jj, n) in row.iter_mut().enumerate() {
                let mut vl = jj as f64 * vinc;
                if vl > 1.0 {
                    vl = 1.0;
                }
                *n = match self.eval_pt_deriv_normal_fast(ul, vl, Side::Left, Side::Left) {
                    Ok(e) => e.n,
                    Err(_) => {
                        self.eval_pt_normal_at_pole(ul, vl, Side::Left, Side::Left)?
                            .n
                    }
                };
            }
        }

        for (ii, row) in nrm.iter().enumerate() {
            for (jj, &n) in row.iter().enumerate() {
                let pw = self.cpt_mut(ii, jj)?;
                let (a, h) = pw.to_euclid_and_w();
                let a = pt_along_vector(a, d, n);
                *pw = CPoint::weighted(a, h);
            }
        }
        Ok(())
    }
}
