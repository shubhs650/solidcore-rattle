// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::from_parameters` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::from_parameters::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::eval::{Frame, Surface as Record};
use crate::geom::axis2_placement::{axes_are_orthonormal, Axis2Placement};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use crate::nurbs::math::gamma;
use crate::nurbs::math::{CPoint, NOW};
use crate::surface::cone::Cone;
use crate::surface::implicit::{lies_on, Implicit};
use crate::surface::plane::Plane;
use crate::surface::sphere::{Sphere, SphereOptions};
use crate::surface::surface::Surface;
use crate::surface::torus::{Torus, TorusOptions};

/// The plane `origin + u du + v dv` over `u x v`: unit axes along `du`, `dv`, unit scales,
/// the box scaled by their lengths ([`axis_scale`]); and its implicit surface.
///
/// The axes must be square to rounding ([`plane_axes_square`]): the kernel's plane cannot
/// hold a skew parametrisation. A `Plane` record a hair off square comes here squared
/// ([`square_record_plane`]).
pub fn plane(
    origin: Point3,
    du: Vec3,
    dv: Vec3,
    u: [f64; 2],
    v: [f64; 2],
) -> Result<(Surface, Implicit, [f64; 2])> {
    let (a, b) = (du.length(), dv.length());
    if !(a.is_finite() && b.is_finite() && a > 0.0 && b > 0.0) {
        return Err(SolidError::invalid_input(OP, "a plane axis has no length"));
    }
    if !plane_axes_square(du, dv) {
        return Err(SolidError::invalid_input(
            OP,
            "the plane's axes are not square: the kernel's plane cannot hold a skew parametrisation",
        ));
    }
    let (a, b) = (axis_scale(du), axis_scale(dv));
    let dom = Extent2d::from_bounds(u[0] * a, v[0] * b, u[1] * a, v[1] * b);
    let p = Plane::new(origin, du, dv, Vec2::new(1.0, 1.0), &dom);
    // the record's own normal, du x dv made unit
    let n = du.cross(dv);
    let normal = n / n.length();
    Ok((Surface::from(p), Implicit::Plane { origin, normal }, [a, b]))
}

/// A spline from its knots and homogeneous rows `(w x, w y, w z, w)` (`w = 1` for a
/// polynomial one), as the kernel's: filled directly when both knot vectors are clamped, else
/// clamped to its domain by the kernel's component constructor.
/// A spline net from its knots and its homogeneous rows `[x, y, z, w]`. A `rational` net keeps its
/// weights; a polynomial one (`rational` false, its rows' `w` 1) is stored without weights, as the
/// record holds it, so its kernel surface is not rational.
pub fn spline(u: &[f64], v: &[f64], rows: &[Vec<[f64; 4]>], rational: bool) -> Result<Surface> {
    let bad = |reason: &'static str| SolidError::invalid_input(OP, reason);
    let (nu, nv) = (rows.len(), rows.first().map_or(0, Vec::len));
    if nu == 0 || nv == 0 || rows.iter().any(|r| r.len() != nv) {
        return Err(bad("the spline's net is empty or ragged"));
    }
    let p = u
        .len()
        .checked_sub(nu + 1)
        .ok_or_else(|| bad("too few u knots"))?;
    let q = v
        .len()
        .checked_sub(nv + 1)
        .ok_or_else(|| bad("too few v knots"))?;
    if rows.iter().flatten().any(|&[x, y, z, w]| {
        !(x.is_finite() && y.is_finite() && z.is_finite() && w.is_finite() && w > 0.0)
    }) {
        return Err(bad("a point is not finite or a weight not positive"));
    }
    let clamped = |k: &[f64], d: usize| {
        let (Some(a), Some(b)) = (k.first(), k.get(d)) else {
            return false;
        };
        let (Some(c), Some(e)) = (k.last(), k.len().checked_sub(d + 1).and_then(|i| k.get(i)))
        else {
            return false;
        };
        a == b && c == e
    };
    if clamped(u, p) && clamped(v, q) {
        let pw: Vec<Vec<CPoint>> = rows
            .iter()
            .map(|r| {
                r.iter()
                    .map(|&[x, y, z, w]| CPoint::new(x, y, z, if rational { w } else { NOW }))
                    .collect()
            })
            .collect();
        let (r, s) = (u.len() - 1, v.len() - 1); // u.len() > nu + 1 > 1: checked above
        return Ok(Surface::from(BSplineSurface::from_data(
            nu - 1, // nu > 0: checked above
            nv - 1, // nv > 0: checked above
            p,
            q,
            r,
            s,
            &pw,
            u,
            v,
        )?));
    }
    let unique = |k: &[f64]| {
        let (mut values, mut mults): (Vec<f64>, Vec<usize>) = (Vec::new(), Vec::new());
        for &x in k {
            match (values.last(), mults.last_mut()) {
                (Some(&last), Some(m)) if last == x => *m += 1,
                _ => {
                    values.push(x);
                    mults.push(1);
                }
            }
        }
        (values, mults)
    };
    let (ku, mu) = unique(u);
    let (kv, mv) = unique(v);
    let pts: Vec<Point3> = rows
        .iter()
        .flatten()
        .map(|&[x, y, z, w]| Point3::new(x / w, y / w, z / w))
        .collect();
    let wts: Vec<f64> = rows.iter().flatten().map(|&[.., w]| w).collect();
    let data = CanonicalSurfaceData {
        u_degree: p,
        v_degree: q,
        control_points: &pts,
        form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &mu,
        v_multiplicities: &mv,
        u_knots: &ku,
        v_knots: &kv,
        knot_type: KnotType::Unspecified,
        weights: rational.then_some(&wts),
        uv_domain: None,
    };
    Ok(Surface::from(BSplineSurface::create_canonical(&data)?))
}
