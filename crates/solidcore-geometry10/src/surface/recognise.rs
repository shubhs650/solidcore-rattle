// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::recognise` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::recognise::*;
pub(crate) use ::solidcore_geometry7::surface::recognise::*;
pub(crate) use ::solidcore_geometry9::surface::recognise::*;
use crate::methods::*;

use crate::error::{Result, SolidError};
use crate::geom::matrix::Matrix;
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::knots::Side;
use crate::surface::implicit::{lies_on, plane_of_net, AnalyticSupport, Implicit, SupportKind};
use crate::surface::surface::Surface;

/// The kind `kind` read off `form`'s structure and proved on it ([`lies_on`]): the support
/// [`AnalyticSupport::derive`] reads (a plane's affine net, a revolution's rational quadratic
/// circles), or for a plane whose net is not its affine parametrisation, the plane of its net
/// ([`plane_of_net`]). `None` where the form has no such structure.
///
/// # Errors
///
/// [`SolidError::Unported`] and cancellation from the derivation; those of [`lies_on`].
fn structural(
    k: &Kernel,
    kind: SupportKind,
    form: &BSplineSurface,
) -> Result<Option<(Implicit, Option<AnalyticSupport>)>> {
    match AnalyticSupport::derive(k, kind, form) {
        Ok(support) => {
            if lies_on(form, &support.implicit())? {
                return Ok(Some((support.implicit(), Some(support))));
            }
        }
        Err(e @ (SolidError::Unported { .. } | SolidError::Cancelled { .. })) => return Err(e),
        Err(_) => {}
    }
    if kind == SupportKind::Plane {
        return Ok(plane_of_net(form)?.map(|a| (a, None)));
    }
    Ok(None)
}

/// The analytic surface `s` is within `tol`: its own kind and numbers when it is a plane,
/// cylinder, cone, sphere or torus, else the one its NURBS form is ([`analytic_of_form`]).
/// `None` for a surface of no such shape, or with no NURBS form.
///
/// # Errors
///
/// Those of making the form and of evaluating it.
pub fn analytic_of(k: &Kernel, s: &Surface, tol: f64) -> Result<Option<Recognised>> {
    if let Some(a) = AnalyticSupport::of(s) {
        return Ok(Some(Recognised {
            implicit: a.implicit(),
            exact: true,
            support: Some(a),
        }));
    }
    match crate::blend::fillet_section::station::as_b_spline(k, s)? {
        Some(form) => analytic_of_form(k, &form, tol),
        None => Ok(None),
    }
}

/// The plane, cylinder, cone, sphere or torus the NURBS `form` is, proved on it: exactly
/// ([`lies_on`]) or with every sample of a dense grid within `tol`. `None` where no candidate
/// fits the samples or none is proved.
///
/// # Errors
///
/// Those of evaluating the form and of [`lies_on`].
pub fn analytic_of_form(k: &Kernel, form: &BSplineSurface, tol: f64) -> Result<Option<Recognised>> {
    let Some(samples) = Samples::of(k, form)? else {
        return Ok(None);
    };
    let screen = tol.max(SCREEN_REL * samples.size);
    let Some(implicit) = samples.fit(screen)? else {
        return Ok(None);
    };
    // the kind's own numbers where the form has its standard structure: read off its control
    // circles, they are exact where a least-squares fit is only close
    if let Some((implicit, support)) = structural(k, kind_of(&implicit), form)? {
        return Ok(Some(Recognised {
            implicit,
            exact: true,
            support,
        }));
    }
    if lies_on(form, &implicit)? {
        return Ok(Some(Recognised {
            implicit,
            exact: true,
            support: None,
        }));
    }
    if tol > 0.0 && within(form, &implicit, tol)? {
        return Ok(Some(Recognised {
            implicit,
            exact: false,
            support: None,
        }));
    }
    Ok(None)
}
