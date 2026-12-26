// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair::*;
pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair::*;

use super::{Curve, CurveKind};
use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::native_affine::{of_line, LineDefinition};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::math::{NOW, NOZ};

pub struct Query<'a> {
    pub kernel: &'a Kernel,
    pub curves: [&'a Curve; 2],
    pub definitions: [Definition<'a>; 2],
    pub normal: Vec3,
}

impl Query<'_> {

    /// Contract only coordinates whose objective derivative has one sign over
    /// the entire cell. Its maximum is unchanged, including endpoint limits.
    pub fn maximum_cell(&self, mut cell: Cell) -> Result<Cell> {
        let [a, b] = &self.definitions;
        let n = V3::from_vec3(self.normal);
        let (pa, da) = a.jet(cell.a.range, cell.a.knot)?;
        let (pb, db) = b.jet(cell.b.range, cell.b.knot)?;
        let d = project(sub(pa, pb), n);
        let ds = dot(d, project(da, n));
        let reverse_dt = dot(d, project(db, n));
        let dt = Ivl::new(-reverse_dt.hi, -reverse_dt.lo);
        let endpoint = |range: Ivl, derivative: Ivl| {
            if derivative.lo >= 0.0 {
                Ivl::from(range.hi)
            } else if derivative.hi <= 0.0 {
                Ivl::from(range.lo)
            } else {
                range
            }
        };
        cell.a.range = endpoint(cell.a.range, ds);
        cell.b.range = endpoint(cell.b.range, dt);
        Ok(cell)
    }

    /// Intersect direct and centered squared-distance bounds after reducing
    /// coordinates whose derivative signs place the cell maximum on a boundary.
    pub fn bound(&self, cell: Cell) -> Result<Ivl> {
        let cell = self.maximum_cell(cell)?;
        let [a, b] = &self.definitions;
        let n = V3::from_vec3(self.normal);
        let (pa, da) = a.jet(cell.a.range, cell.a.knot)?;
        let (pb, db) = b.jet(cell.b.range, cell.b.knot)?;
        let d = project(sub(pa, pb), n);
        let direct = norm_squared(d);
        let s = cell.a.range.mid();
        let t = cell.b.range.mid();
        let (ca, _) = a.jet(Ivl::from(s), cell.a.knot)?;
        let (cb, _) = b.jet(Ivl::from(t), cell.b.knot)?;
        let centered = norm_squared(project(sub(ca, cb), n))
            + Ivl::from(2.0) * dot(d, project(da, n)) * (cell.a.range - Ivl::from(s))
            - Ivl::from(2.0) * dot(d, project(db, n)) * (cell.b.range - Ivl::from(t));
        Ok(Ivl::new(
            direct.lo.max(centered.lo),
            direct.hi.min(centered.hi),
        ))
    }
}
