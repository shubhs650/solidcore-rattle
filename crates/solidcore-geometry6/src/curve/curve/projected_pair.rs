// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair::*;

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

/// Methods of [`Definition`] that need more than its own crate has.
pub trait DefinitionInGeometry6<'a>: Sized {
    fn of(curve: &'a Curve, domain: Extent1d) -> Result<Self>;
}

impl<'a> DefinitionInGeometry6<'a> for Definition<'a> {
    /// Select an enclosable native curve definition. An ellipse cached form is
    /// accepted only after its analytic-support identity check.
    fn of(curve: &'a Curve, domain: Extent1d) -> Result<Self> {
        match curve.kind() {
            CurveKind::Line(_) => of_line(curve, domain)
                .map(Self::Line)
                .ok_or_else(|| refused("line definition cannot be enclosed")),
            CurveKind::Hermite(h) => Ok(Self::Hermite(h)),
            CurveKind::BSpline(bs) => Self::nurbs(bs),
            CurveKind::Ellipse(e) => {
                // Validate size/degree before the identity checker decomposes the net.
                let definition = Self::nurbs(e.base())?;
                if !crate::curve::from_parameters::ellipse_form_is_exact(e)? {
                    return Err(refused(
                        "ellipse form does not certify its analytic support",
                    ));
                }
                Ok(definition)
            }
            // An analytic/procedural kind's cached form is not an identity proof.
            _ => Err(refused(
                "projected pair maximum needs an exact curve-definition enclosure",
            )),
        }
    }
}

/// Intersect requested and natural intervals, refusing nonfinite requested
/// endpoints or a nonfinite/empty intersection.
pub fn bounded_domain(curve: &Curve, interval: Extent1d) -> Result<Extent1d> {
    let natural = curve.natural_interval();
    let lo = natural.min().max(interval.min());
    let hi = natural.max().min(interval.max());
    if !(lo.is_finite()
        && hi.is_finite()
        && lo <= hi
        && interval.min().is_finite()
        && interval.max().is_finite())
    {
        return Err(refused(
            "projected maximum needs finite overlapping parameter domains",
        ));
    }
    Ok(Extent1d::from_min_max(lo, hi))
}
