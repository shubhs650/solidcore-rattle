// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::draft::definition` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::offset::draft::definition::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{above, distance, unit, unit_error};
use crate::geom::tol::are_same;
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::ControlPointForm;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::nurbs::srf_basic::Surface as Nurb;
use crate::offset::construction::sheets::offset_bound;
use crate::surface::cone::Cone;
use crate::surface::implicit::{lies_on, AnalyticSupport, Implicit};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::{Result, SolidError};

/// The cone `cone` drafted by `draft`, `outward` whether the face's outer faceuse runs with
/// the surface's normal.
pub fn cone_draft(
    cone: &Cone,
    outward: bool,
    draft: &Draft,
) -> Result<std::result::Result<ConeDraft, DraftRefusal>> {
    let (origin, normal, pull, angle) = (
        draft.neutral_origin,
        draft.neutral_normal,
        draft.pull,
        draft.angle,
    );
    let frame = cone.canonical().origin;
    let z = frame.x_axis().cross(frame.y_axis());
    let len = z.length();
    if !(len > 0.0 && len.is_finite()) {
        return Ok(Err(DraftRefusal::AxisNotAlongPull));
    }
    let z = z * (1.0 / len);
    let sense = z.dot(pull);
    if (sense.abs() - 1.0).abs() > AXIS_ALONG_PULL {
        return Ok(Err(DraftRefusal::AxisNotAlongPull));
    }
    let sense = sense.signum();
    let along = z * sense;
    let axis = frame.origin();
    let toward = z.dot(normal);
    if toward.abs() < PULL_ACROSS_PLANE {
        return Ok(Err(DraftRefusal::AxisInNeutralPlane));
    }
    // the hinge circle's centre: the axis on the neutral plane, at the cone's height v0
    let v0 = (origin - axis).dot(normal) / toward;
    let centre = axis + z * v0;
    // the sense: the surface's normal against the direction away from the axis, a sign
    // proved on the net ([`net_sense`]), turned with the outer faceuse
    let Some(s) = net_sense(cone.rev.base(), axis, frame.x_axis(), frame.y_axis())? else {
        return Ok(Err(DraftRefusal::SenseNotProved));
    };
    let s = if outward { s } else { -s };
    // a cylinder (or a cone whose semi-angle is below EFF_ZERO, which the edit treats as
    // one: Cone::lean_cylinder) has its canonical radius everywhere; a cone's slope is its
    // stored semi-angle's tangent, not a difference of radii
    let (r0, slope) = if cone.is_cylinder() {
        (cone.canonical().radius, 0.0)
    } else {
        (cone.radius(v0), cone.tan_semi_angle() * sense)
    };
    if !above(r0, 0.0) {
        return Ok(Err(DraftRefusal::NeutralPlanePastApex));
    }
    let turned = det::tan(det::atan(slope) - s * angle);
    if !turned.is_finite() {
        return Ok(Err(DraftRefusal::ConeCloses));
    }
    Ok(Ok(ConeDraft {
        along,
        centre,
        v0,
        r0,
        slope,
        turned,
        sense,
        lean: s,
    }))
}

/// The bound a drafted extrusion's wall is built and certified to: a tenth of the kernel's
/// zone tolerance, as a blend's spans are (`target = 0.1 * tol`).
pub fn wall_target(k: &Kernel) -> f64 {
    0.1 * k.tolerances.zone_tol_3d
}

/// The certified distance of `net` (the wall's straight direction as v, two columns, on
/// the wall's own v knots) from the drafted surface of `wall`: the ruled surface between the
/// wall's two rows' sections each offset by its distance along the net's normal. That
/// surface is linear across, so the distance is the larger of the two rows', each a row of
/// `net` against its offset section ([`offset_bound`] of the row swept along the wall's
/// straight direction, against the wall's net offset by the row's distance), plus the
/// rounding of continuing the source to the wall. Infinite where a row is not certified. A
/// rational net (the turned offsets of a circle's arc, #28777 review) is linear across where the
/// two points of each of its rows carry one weight, which it must.
///
/// # Errors
///
/// `InvalidInput` for a net not of that shape; those of [`offset_bound`].
pub fn wall_distance(k: &Kernel, wall: &Wall, net: &Nurb) -> Result<f64> {
    let shape = |why| SolidError::invalid_input(OP, why);
    let (pg, qg) = net.degrees();
    let one_weight = |row: &[CPoint]| matches!(row, [a, b] if a.w == b.w);
    if qg != 1 || net.m() != 1 || net.v_knots() != wall.net.v_knots() || !net.rows().all(one_weight)
    {
        return Err(shape("a drafted wall's net is ruled between two rows"));
    }
    let (Some(&a0), Some(&b0)) = (wall.net.row(0)?.first(), wall.net.row(0)?.get(1)) else {
        return Err(shape("a drafted wall's source has no row"));
    };
    let along = euclid(b0) - euclid(a0);
    let mut worst: f64 = 0.0;
    for (column, &d) in wall.d.iter().enumerate() {
        let mut lifted = Vec::new();
        for row in net.rows() {
            let c = *row
                .get(column)
                .ok_or_else(|| shape("a drafted wall's net is ruled between two rows"))?;
            // the row stands at its own end of the wall: swept to the other end
            let w = if c.w == NOW { 1.0 } else { c.w };
            let s = if column == 0 { w } else { -w };
            let other = CPoint {
                x: c.x + s * along.x,
                y: c.y + s * along.y,
                z: c.z + s * along.z,
                w: c.w,
            };
            lifted.push(if column == 0 {
                vec![c, other]
            } else {
                vec![other, c]
            });
        }
        let lifted = Nurb::new(
            lifted,
            pg,
            1,
            net.u_knots().to_vec(),
            wall.net.v_knots().to_vec(),
        )?;
        let bound = offset_bound(k, &wall.net, &lifted, d)?;
        if bound
            .partial_cmp(&worst)
            .is_none_or(std::cmp::Ordering::is_gt)
        {
            worst = bound;
        }
    }
    Ok(worst + wall.rounding)
}

/// A drafted surface's definition: the face's surface before the draft, whether the face's
/// outer faceuse runs with its normal, and the draft. Its net is the drafted plane or cone,
/// which is the definition's surface (bound 0), or for a face swept along the pull the
/// certified ruled wall of [`drafted_extrusion`] (bound [`wall_target`]).
#[derive(Debug, Clone)]
pub struct DraftDefinition {
    /// The face's surface before the draft (a plane, cone or cylinder), without a
    /// definition of its own.
    pub source: Box<Surface>,
    /// Whether the face's outer faceuse runs with the surface's normal.
    pub outward: bool,
    /// The draft.
    pub draft: Draft,
    /// The net's bound from the definition: 0 for a plane or cone, [`wall_target`] for a
    /// face swept along the pull.
    pub bound: f64,
}

impl DraftDefinition {

    /// The face's surface before the draft.
    #[must_use]
    pub fn source(&self) -> &Surface {
        &self.source
    }

    /// Whether the face's outer faceuse runs with the surface's normal.
    #[must_use]
    pub const fn outward(&self) -> bool {
        self.outward
    }

    /// The draft.
    #[must_use]
    pub const fn draft(&self) -> &Draft {
        &self.draft
    }

    /// The net's certified distance from the definition: 0 for a plane or cone, the net is
    /// its surface; for a face swept along the pull, the bound its wall is certified to.
    #[must_use]
    pub const fn bound(&self) -> f64 {
        self.bound
    }
}
