// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_exact::class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::blend::fillet_exact::class::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_exact::class::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_exact::class::*;
use crate::methods::*;

use crate::error::blend::BlendFailure;
use crate::error::{Result, SolidError};
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::Side;
use crate::surface::cone::Cone;
use crate::surface::sphere::Sphere;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::torus::Torus;

/// `SM_CAST_PTR(SmBSplineSurface, pSurface)`: the B-spline part of the kinds derived from
/// `SmBSplineSurface`, `None` for the others.
fn bspline_part<'a>(k: &Kernel, surface: &'a Surface) -> Result<Option<&'a BSplineSurface>> {
    Ok(match surface.kind_with_nurb(k)? {
        SurfaceKind::BSpline(b) => Some(b),
        SurfaceKind::Plane(p) => Some(p.base()),
        SurfaceKind::SurfOfRevolution(r) => Some(r.base()),
        SurfaceKind::SurfOfExtrusion(r) => Some(r.base()),
        SurfaceKind::Cone(c) => Some(c.rev().base()),
        SurfaceKind::Sphere(s) => Some(s.base().base()),
        SurfaceKind::Torus(s) => Some(s.base().base()),
        // (the fork's SmProceduralBlend is an SmBSplineSurface: its net)
        SurfaceKind::ProceduralBlend(pb) => Some(pb.net()),
        // (the fork's SmBallPatch is an SmBSplineSurface too: its net)
        SurfaceKind::BallPatch(pb) => Some(pb.net()),
        _ => None,
    })
}

/// `pSurface->EvaluatePoint(crUV)` and `EvaluateNormal(crUV, TRUE, TRUE)`.
pub fn point_and_normal(k: &Kernel, surface: &Surface, uv: Point2) -> Result<(Point3, Vec3)> {
    let p = surface.evaluate_point(k, uv)?;
    let n = surface.evaluate_normal(k, uv, Side::Left, Side::Left)?;
    Ok((p, n))
}

/// `sm_QuadricOfSurface`: the natural quadric of an analytic surface (not an offset
/// surface), oriented by its normal at `uv`, or [`QuadricKind::None`]; a torus as well
/// (solidcore #2403).
fn quadric_of_surface(k: &Kernel, surface: &Surface, uv: Point2, tol: f64) -> Result<BlendQuadric> {
    let mut q = BlendQuadric::default();

    let (p, n) = point_and_normal(k, surface, uv)?;

    let Some(bss) = bspline_part(k, surface)? else {
        return Ok(q);
    };
    // (the recognisers' corner points come from the virtual EvaluatePoint: a procedural
    // blend's definition)
    let this = matches!(surface.kind(), SurfaceKind::ProceduralBlend(_)).then_some(surface);

    // the analytic kinds, or a B-spline that is one (a plane, a cone or cylinder, a sphere)
    let mut cone = match surface.kind() {
        SurfaceKind::Cone(c) => Some(ConeData::of(c)),
        _ => None,
    };
    let mut sphere = match surface.kind() {
        SurfaceKind::Sphere(s) => Some((s.base().position().origin(), s.radius())),
        _ => None,
    };
    // Not in the fork (solidcore #2403): a torus is read too, as the last kind (it has no
    // class of its own; see `QuadricKind::Torus`)
    let mut torus = match surface.kind() {
        SurfaceKind::Torus(t) => Some(TorusData::of(t)),
        _ => None,
    };
    let mut plane = surface.type_code() == PLANE_TYPE;
    if !plane && cone.is_none() && sphere.is_none() && torus.is_none() {
        if surface.is_planar(k, tol)?.is_planar {
            plane = true;
        } else if let Some(c) = Cone::is_nurb_surface_cone_on(k, bss, 1.0, this)? {
            cone = Some(ConeData::of(&c));
        } else {
            match Sphere::is_nurb_surface_sphere_on(k, bss, 1.0, this) {
                Ok(Some(s)) => sphere = Some((s.base().position().origin(), s.radius())),
                Err(e)
                    if matches!(
                        e,
                        SolidError::Unported { .. }
                            | SolidError::Cancelled { .. }
                            | SolidError::OutOfFuel { .. }
                    ) || e.is_not_certified() =>
                {
                    return Err(e)
                }
                // no sphere, or TRUE without a sphere (its SER statuses)
                Ok(None) | Err(_) => {}
            }
            if sphere.is_none() {
                match Torus::is_nurb_surface_torus(k, bss, 1.0) {
                    Ok(Some(t)) => torus = Some(TorusData::of(&t)),
                    Err(e)
                        if matches!(
                            e,
                            SolidError::Unported { .. }
                                | SolidError::Cancelled { .. }
                                | SolidError::OutOfFuel { .. }
                        ) || e.is_not_certified() =>
                    {
                        return Err(e)
                    }
                    // no torus, or TRUE without a torus (its SER statuses)
                    Ok(None) | Err(_) => {}
                }
            }
        }
    }

    if plane {
        q.kind = QuadricKind::Plane;
        q.point = p;
        q.dir = n;
    } else if let Some(c) = cone {
        // Rad(v) = R0 + tan(semi-angle) v about the axis through the origin along z
        let z = c.z.unitize()?;
        let r0 = c.r0;
        let tan_b = c.r1 - r0;
        if c.cylinder {
            q.kind = QuadricKind::Cylinder;
            q.point = c.origin;
            q.dir = z;
            q.radius = r0.abs();
        } else {
            q.kind = QuadricKind::Cone;
            q.point = c.origin + z * (-r0 / tan_b);
            q.dir = if tan_b > 0.0 { z } else { -z };
            q.angle = det::atan(tan_b.abs());
        }
        // the nappe the surface point is on
        if q.kind == QuadricKind::Cone && (p - q.point).dot(q.dir) < 0.0 {
            q.dir = -q.dir;
        }
        let out = q.normal(p);
        q.side = if out.dot(n) >= 0.0 { 1.0 } else { -1.0 };
    } else if let Some((origin, radius)) = sphere {
        q.kind = QuadricKind::Sphere;
        q.point = origin;
        q.radius = radius;
        q.side = if (p - q.point).dot(n) >= 0.0 {
            1.0
        } else {
            -1.0
        };
    } else if let Some(t) = torus {
        q.kind = QuadricKind::Torus;
        q.point = t.origin;
        q.dir = t.axis.unitize()?;
        q.radius = t.major;
        q.tube = t.minor;
        // (solidcore #3650) a station past the face's edge (on the extension a trace makes)
        // is judged at the face's own point nearest it in its domain: a B-spline evaluated
        // past its domain leaves the torus, which holds only the face (its normal there was
        // 73 degrees off the torus's)
        let d = surface.natural_uv_domain_with_nurb(k)?;
        let inside = Point2::new(
            uv.x.max(d.min.x).min(d.max.x),
            uv.y.max(d.min.y).min(d.max.y),
        );
        let (p, n) = if inside == uv {
            (p, n)
        } else {
            point_and_normal(k, surface, inside)?
        };
        q.side = if q.normal(p).dot(n) >= 0.0 { 1.0 } else { -1.0 };
        // a torus read off the surface that is not it is no torus: the torus is read only to
        // tell a round of the ball's radius, never an error of the kinds the fork reads
        if q.distance(p) > tol || q.normal(p).dot(n) < 1.0 - EFF_ZERO_SQRT {
            return Ok(BlendQuadric::default());
        }
        return Ok(q);
    } else {
        return Ok(q);
    }

    // what was read off the surface is the surface
    if q.distance(p) > tol || q.normal(p).dot(n) < 1.0 - EFF_ZERO_SQRT {
        return Err(SolidError::blend(
            OP,
            BlendFailure::QuadricReadbackMismatch {
                distance: q.distance(p),
                tolerance: tol,
                normal_dot: q.normal(p).dot(n),
                minimum_normal_dot: 1.0 - EFF_ZERO_SQRT,
            },
        ));
    }
    Ok(q)
}

/// Methods of [`BlendQuadric`] that need more than its own crate has.
pub trait BlendQuadricInGeometry9: Sized {
    fn from_surface(k: &Kernel, surface: &Surface, uv: Point2, tol: f64) -> Result<Self>;
    fn from_surface_at_depth(
        k: &Kernel,
        surface: &Surface,
        uv: Point2,
        tol: f64,
        depth: usize,
    ) -> Result<Self>;
}

impl BlendQuadricInGeometry9 for BlendQuadric {
    /// `SmBlendQuadric::FromSurface`: the natural quadric `surface` lies on
    /// ([`QuadricKind::None`] if none), oriented by its normal at `uv`; an offset surface is
    /// its base's quadric moved by its offset there.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a surface of a quadric's kind that lies farther than `tol` from the
    /// quadric read off it at `uv`; those of the evaluations and recognisers.
    fn from_surface(k: &Kernel, surface: &Surface, uv: Point2, tol: f64) -> Result<Self> {
        Self::from_surface_at_depth(k, surface, uv, tol, 0)
    }

    fn from_surface_at_depth(
        k: &Kernel,
        surface: &Surface,
        uv: Point2,
        tol: f64,
        depth: usize,
    ) -> Result<Self> {
        let SurfaceKind::OffsetSurface(offset) = surface.kind() else {
            return quadric_of_surface(k, surface, uv, tol);
        };
        // bound (see the header): two levels of offset
        if depth >= 2 {
            return Ok(Self::default());
        }
        let base = offset.base_surface();
        let base_q = Self::from_surface_at_depth(k, base, uv, tol, depth + 1)?;
        if base_q.kind == QuadricKind::None {
            return Ok(Self::default());
        }

        // the offset there, along the base's normal at its foot (SolidCraft #19679: past a
        // periodic seam, `uv` wrapped as the offset wraps it)
        let (_, n) = point_and_normal(k, base, offset.evaluated_uv(k, uv)?)?;
        let dist = offset.signed_offset_along(k, uv, n)?;
        Ok(base_q.offset(dist, tol))
    }
}

/// Not the fork (#2485): the class of a round read again from its two supports alone (the
/// faces [`classify_exact_blend`] read, as the round keeps them) with the numbers it read
/// beside them, `inputs`. On the same supports it is that classification, bit for bit; on
/// supports rebuilt from a record, whose analytic parameters are derived from their NURBS
/// forms to rounding, it is the same class to rounding.
///
/// # Errors
///
/// Those of [`BlendQuadric::from_surface`].
pub fn classify_supports(
    k: &Kernel,
    supports: [&Surface; 2],
    inputs: &ClassInputs,
) -> Result<ExactBlend> {
    let mut faces = [BlendQuadric::default(); 2];
    for ((face, support), uv) in faces.iter_mut().zip(supports).zip(inputs.uv) {
        *face = BlendQuadric::from_surface(k, support, uv, inputs.tol)?;
        // (solidcore #2652) a face of no natural quadric is read on with a constant ball
        if face.kind == QuadricKind::None && !inputs.ball_on_collapsed {
            return Ok(ExactBlend::default());
        }
    }
    Ok(classify_faces(faces, inputs))
}
