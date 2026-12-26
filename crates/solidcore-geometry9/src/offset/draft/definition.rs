// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::draft::definition` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::offset::draft::definition::*;
pub(crate) use ::solidcore_geometry6::offset::draft::definition::*;
pub(crate) use ::solidcore_geometry8::offset::draft::definition::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::as_b_spline;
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

/// Methods of [`Cone`] that need more than its own crate has.
pub trait ConeInGeometry9: Sized {
    fn drafted_on_source_axis(
        &self,
        k: &Kernel,
        form: BSplineSurface,
        d: ConeDraft,
    ) -> Result<Cone>;
}

impl ConeInGeometry9 for Cone {
    /// A radial edit keeps its source axis. End-circle recognition supplies the
    /// parameter conventions, but its fitted centres must not redefine that axis.
    /// Use the positive neutral circle as origin and certify both the implicit
    /// support and its UV parametrisation on the edited form.
    fn drafted_on_source_axis(
        &self,
        k: &Kernel,
        form: BSplineSurface,
        d: ConeDraft,
    ) -> Result<Cone> {
        let mut placement = self.canonical().origin;
        placement.set_origin(d.centre);
        let support = AnalyticSupport::Cone {
            placement,
            base_radius: d.r0,
            semi_angle_deg: det::atan(d.sense * d.turned).to_degrees(),
        };
        let surface = support.build(k, form)?;
        match surface.kind() {
            SurfaceKind::Cone(cone) => Ok((**cone).clone()),
            _ => Err(SolidError::invalid_input(
                OP,
                "a drafted cone keeps its cone kind",
            )),
        }
    }
}

/// The wall a face on `source` drafted by `draft` stands on, when `source` is swept straight
/// along the pull from a section across it (the side of an extruded outline) and the neutral
/// plane runs across the pull. The section is the net's rows' first points: each row's two
/// points one vector along the pull apart, all to the zone tolerance, every row's first
/// point at one height along the pull. `span`, the wall's `[v_a, v_b]` in the source's straight parameter,
/// is the net's when re-certifying one; `None` builds a new one, past the source's span by
/// [`WALL_MARGIN`] of it at each end, and a further margin at an end whose row would stand
/// on the neutral plane (a row is the section moved by its height, which must not be 0).
///
/// # Errors
///
/// Those of the source's NURB form and of making the net. A source that is not such a
/// sweep, or a neutral plane not across the pull, is an `Ok(Err(refusal))`.
pub fn wall_of(
    k: &Kernel,
    source: &Surface,
    outward: bool,
    draft: &Draft,
    span: Option<[f64; 2]>,
) -> Result<std::result::Result<Wall, DraftRefusal>> {
    let (pull, normal) = (draft.pull, draft.neutral_normal);
    let Some(form) = as_b_spline(k, source)? else {
        return Ok(Err(DraftRefusal::NotPlaneOrCone));
    };
    let Some(nurb) = form.gw_nurb() else {
        return Ok(Err(DraftRefusal::NotPlaneOrCone));
    };
    let mut nurb = nurb.clone();
    let (p, q) = nurb.degrees();
    let swapped = if q == 1 && nurb.m() == 1 {
        false
    } else if p == 1 && nurb.n() == 1 {
        nurb.swap_uv();
        true
    } else {
        return Ok(Err(DraftRefusal::NotPlaneOrCone));
    };
    // the degree across the straight direction
    let p = nurb.degrees().0;
    let (Some(&v0), Some(&v1), 4) = (
        nurb.v_knots().first(),
        nurb.v_knots().last(),
        nurb.v_knots().len(),
    ) else {
        return Ok(Err(DraftRefusal::NotExtrusionAlongPull));
    };
    if v1.partial_cmp(&v0) != Some(std::cmp::Ordering::Greater) {
        return Ok(Err(DraftRefusal::NotExtrusionAlongPull));
    }
    let zone = k.tolerances.zone_tol_3d;
    let mut rows = Vec::new();
    for row in nurb.rows() {
        let (Some(&a), Some(&b)) = (row.first(), row.get(1)) else {
            return Ok(Err(DraftRefusal::NotExtrusionAlongPull));
        };
        if (a.w == NOW) != (b.w == NOW) || (a.w != NOW && !(a.w > 0.0 && a.w == b.w)) {
            return Ok(Err(DraftRefusal::NotExtrusionAlongPull));
        }
        rows.push((a, b));
    }
    let Some(&(a0, b0)) = rows.first() else {
        return Ok(Err(DraftRefusal::NotExtrusionAlongPull));
    };
    let e0 = euclid(b0) - euclid(a0);
    let mut size: f64 = 0.0;
    for &(a, b) in &rows {
        let (pa, pb) = (euclid(a), euclid(b));
        let e = pb - pa;
        let lateral = e - pull * e.dot(pull);
        if !((e - e0).length() <= zone
            && lateral.length() <= zone
            && (pa - euclid(a0)).dot(pull).abs() <= zone)
        {
            return Ok(Err(DraftRefusal::NotExtrusionAlongPull));
        }
        size = size.max(pa.length()).max(pb.length());
    }
    // a swept side, so the refusal of an oblique neutral plane is its own
    let across = pull.dot(normal);
    if across
        .abs()
        .partial_cmp(&(1.0 - AXIS_ALONG_PULL))
        .is_none_or(std::cmp::Ordering::is_lt)
    {
        return Ok(Err(DraftRefusal::NeutralNotAcrossPull));
    }
    let height = |x: Point3| (x - draft.neutral_origin).dot(normal) / across;
    let (h0, h1) = (height(euclid(a0)), height(euclid(b0)));
    if !(h1 - h0).is_finite() || (h1 - h0).abs() <= zone {
        return Ok(Err(DraftRefusal::NotExtrusionAlongPull));
    }
    // the heights of the rows at v, affine in v
    let dv = v1 - v0;
    let at = |v: f64| h0 + (v - v0) / dv * (h1 - h0);
    let [va, vb] = if let Some(s) = span {
        s
    } else {
        let mut va = v0 - WALL_MARGIN * dv;
        let mut vb = v1 + WALL_MARGIN * dv;
        if at(va) == 0.0 {
            va -= WALL_MARGIN * dv;
        }
        if at(vb) == 0.0 {
            vb += WALL_MARGIN * dv;
        }
        [va, vb]
    };
    if !(va < vb && va.is_finite() && vb.is_finite()) {
        return Ok(Err(DraftRefusal::NotExtrusionAlongPull));
    }
    let (ta, tb) = ((va - v0) / dv, (vb - v0) / dv);
    let towards = |c: CPoint, d: CPoint, t: f64| CPoint {
        x: c.x + t * (d.x - c.x),
        y: c.y + t * (d.y - c.y),
        z: c.z + t * (d.z - c.z),
        w: c.w,
    };
    let net: Vec<Vec<CPoint>> = rows
        .iter()
        .map(|&(a, b)| vec![towards(a, b, ta), towards(a, b, tb)])
        .collect();
    let continued = Nurb::new(net, p, 1, nurb.u_knots().to_vec(), vec![va, va, vb, vb])?;
    // the net normal S_u x S_v against the face's outward one, the transpose reversing it
    let sense = if outward == swapped { -1.0 } else { 1.0 };
    let tan = det::tan(draft.angle);
    let d = [-sense * at(va) * tan, -sense * at(vb) * tan];
    if d.iter().any(|x| !(x.abs() > 0.0 && x.is_finite())) {
        return Ok(Err(DraftRefusal::NotExtrusionAlongPull));
    }
    // three roundings a coordinate (a difference, a product, a sum), at the rows' size
    // times the stretch
    let rounding = gamma(4) * 3f64.sqrt() * size * (1.0 + ta.abs() + tb.abs());
    Ok(Ok(Wall {
        net: continued,
        swapped,
        d,
        rounding,
    }))
}

/// Methods of [`DraftDefinition`] that need more than its own crate has.
pub trait DraftDefinitionInGeometry9: Sized {
    fn derived(&self, k: &Kernel) -> Result<Implicit>;
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64>;
    fn recertify_wall(&self, k: &Kernel, net: &Surface) -> Result<f64>;
}

impl DraftDefinitionInGeometry9 for DraftDefinition {
    /// The analytic surface the definition derives, as its implicit equation.
    fn derived(&self, k: &Kernel) -> Result<Implicit> {
        let refuse = |_: DraftRefusal| {
            SolidError::invalid_input(OP_RECERTIFY, "the definition no longer drafts its surface")
        };
        match self.source.kind_with_nurb(k)? {
            SurfaceKind::Plane(plane) => {
                let mut n = plane.position().z_axis();
                if !self.outward {
                    n = -n;
                }
                let d = plane_draft(plane.position().origin(), n, &self.draft).map_err(refuse)?;
                Ok(Implicit::Plane {
                    origin: d.hinge,
                    normal: d.normal,
                })
            }
            SurfaceKind::Cone(c) => {
                let d = cone_draft(c, self.outward, &self.draft)?.map_err(refuse)?;
                Ok(Implicit::Cone {
                    origin: d.centre,
                    axis: d.along,
                    radius: d.r0,
                    tan_angle: d.turned,
                })
            }
            _ => Err(SolidError::invalid_input(
                OP_RECERTIFY,
                "a draft's source is a plane or a cone",
            )),
        }
    }

    /// Re-certifies `net` against this definition: the net's analytic kind is the drafted
    /// one's (a plane for a plane, a cone for a cone or cylinder), and its NURBS form lies on
    /// both its own analytic surface and the one the definition derives ([`lies_on`]).
    /// Returns the distance proved, 0.
    ///
    /// # Errors
    ///
    /// `InvalidInput` naming what fails; those of the derivation and of making the forms.
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64> {
        let refuse = |why| SolidError::invalid_input(OP_RECERTIFY, why);
        if !matches!(
            self.source.kind_with_nurb(k)?,
            SurfaceKind::Plane(_) | SurfaceKind::Cone(_)
        ) {
            return self.recertify_wall(k, net);
        }
        let derived = self.derived(k)?;
        let label = match (AnalyticSupport::of(net), &derived) {
            (Some(a @ AnalyticSupport::Plane { .. }), Implicit::Plane { .. })
            | (Some(a @ AnalyticSupport::Cone { .. }), Implicit::Cone { .. }) => a.implicit(),
            _ => return Err(refuse("a drafted surface keeps its plane or cone kind")),
        };
        let form =
            as_b_spline(k, net)?.ok_or_else(|| refuse("a drafted surface has a NURBS form"))?;
        if !lies_on(&form, &label)? {
            return Err(refuse(
                "a drafted surface's form is off its own analytic surface",
            ));
        }
        if !lies_on(&form, &derived)? {
            return Err(refuse("a drafted surface is not its definition's"));
        }
        Ok(0.0)
    }

    /// [`DraftDefinition::recertify`] of a face swept along the pull: the net is a B-spline
    /// ruled between two rows in the source's parameters, and its certified distance from
    /// the ruled wall the definition derives over the net's own span ([`wall_distance`]) is
    /// within the definition's bound. Returns that distance.
    fn recertify_wall(&self, k: &Kernel, net: &Surface) -> Result<f64> {
        let refuse = |why| SolidError::invalid_input(OP_RECERTIFY, why);
        let SurfaceKind::BSpline(form) = net.kind() else {
            return Err(refuse("a drafted wall is a B-spline surface"));
        };
        let Some(mut nurb) = form.gw_nurb().cloned() else {
            return Err(refuse("a drafted wall has a net"));
        };
        // the wall's straight direction is the source's: v, or u when the source's is
        let swapped = match wall_of(k, &self.source, self.outward, &self.draft, None)? {
            Ok(w) => w.swapped,
            Err(_) => return Err(refuse("the definition no longer drafts its surface")),
        };
        if swapped {
            nurb.swap_uv();
        }
        let (Some(&va), Some(&vb)) = (nurb.v_knots().first(), nurb.v_knots().last()) else {
            return Err(refuse("a drafted wall has knots"));
        };
        let Ok(wall) = wall_of(k, &self.source, self.outward, &self.draft, Some([va, vb]))? else {
            return Err(refuse("the definition no longer drafts its surface"));
        };
        let distance = wall_distance(k, &wall, &nurb)?;
        if distance
            .partial_cmp(&self.bound)
            .is_none_or(std::cmp::Ordering::is_gt)
        {
            return Err(refuse(
                "a drafted wall is not within its bound of its definition",
            ));
        }
        Ok(distance)
    }
}
