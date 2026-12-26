// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::dome` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::brep::dome::*;
pub(crate) use ::solidcore_brep5::topology::brep::dome::*;
use crate::methods::*;

use crate::curve::curve::p2::evaluate_continuity;
use crate::curve::curve::{Curve, CurveKind};
pub(crate) use crate::error::dome::{DomeRefusal, DomeShape};
use crate::error::EntityRef;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::tol::USE_DEFAULT;
use crate::kernel::Kernel;
use crate::mass::integrator::properties::face_centroid;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::{CPoint, NOW};
use crate::query::api_queries::{edge_curve_copy, face_normal_at_edge};
use crate::surface::surface::Surface;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::brep::p3::new_brep;
use crate::topology::brep::p4::stitch_faces;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::face::p2 as face_p2;
use crate::topology::loopuse;
use crate::topology::{Brep, FaceId};
use crate::{Result, SolidError};

/// The cap of a dome of height `height` on the planar face `f` of `b`. `reverse` is refused
/// (not built yet). `Ok(Err(refusal))` for a face or height the dome cannot take.
///
/// # Errors
///
/// The kernel's errors for a face or curve the kernel cannot read.
pub fn dome_cap(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    height: f64,
    shape: DomeShape,
    reverse: bool,
) -> Result<std::result::Result<DomeCap, DomeRefusal>> {
    if reverse {
        return Ok(Err(DomeRefusal::ReverseNotSupported));
    }
    if height.is_nan() || height.is_infinite() {
        return Ok(Err(DomeRefusal::NonFiniteHeight));
    }
    if height <= 0.0 {
        return Ok(Err(DomeRefusal::NonPositiveHeight));
    }
    let planar = {
        let surface = face_p2::surface(b, f)?
            .ok_or_else(|| SolidError::invalid_input(OP, "a face without its surface"))?;
        surface.is_planar(k, face_p2::tolerance(b, f)?)?.is_planar
    };
    if !planar {
        return Ok(Err(DomeRefusal::NotPlanar));
    }
    if face_p2::loops(b, f, false, None)?.len() != 1 {
        return Ok(Err(DomeRefusal::Holes));
    }
    let (_area, centre) = face_centroid(k, b, f, CENTROID_ACCURACY)?;
    let centre = point_of(centre);
    let normal = outward_normal(k, b, f)?;
    let outline = match outline(k, b, f, centre, normal)? {
        Ok(outline) => outline,
        Err(refusal) => return Ok(Err(refusal)),
    };
    let meridian = match shape {
        DomeShape::Elliptical => elliptical_meridian(height),
        DomeShape::Spherical => match outline.circle_radius {
            Some(radius) => spherical_meridian(radius, height),
            None => return Ok(Err(DomeRefusal::SphericalNeedsCircle)),
        },
    };
    let mut sheet = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    for run in smooth_runs(k, outline.pieces)? {
        let (curve, pieces) = join_pieces(run)?;
        let surface = cap_surface(&curve, centre, normal, &meridian)?;
        let points = curve.control_points()?;
        let (Some(first), Some(last)) = (points.first(), points.last()) else {
            return Err(SolidError::invalid_input(
                OP,
                "an outline run without control points",
            ));
        };
        let down = meridian_curve(first, centre, normal, &meridian)?;
        let up = meridian_curve(last, centre, normal, &meridian)?;
        cap_face(k, &mut sheet, surface, &pieces, &up, &down)?;
    }
    sheet.refresh_cached_topology();
    let tol = sheet.tolerance();
    stitch_faces(k, &mut sheet, tol, None, false)?;
    sheet.refresh_cached_topology();
    let [cx, cy, cz] = centre;
    let [nx, ny, nz] = normal;
    let apex = [cx + height * nx, cy + height * ny, cz + height * nz];
    Ok(Ok(DomeCap { sheet, apex }))
}

/// One face of the cap, made from explicit loop uses: a run's pieces along `v = 0`, the meridian
/// up at the run's end `u = m`, a degenerate pole use with no 3D curve (its neighbours share the
/// apex vertex, as the STEP reader's collapsed side does), and the meridian down at the run's
/// start `u = 0`, `v` from 1 to 0. On an outline without corners the two meridians are the same
/// curve and become one seam edge.
fn cap_face(
    k: &mut Kernel,
    b: &mut Brep,
    surface: BSplineSurface,
    pieces: &[BSplineCurve],
    up: &BSplineCurve,
    down: &BSplineCurve,
) -> Result<()> {
    let surface = Surface::from(surface);
    let bx = surface.natural_uv_domain_with_nurb(k)?;
    let top = pieces.len() as f64;
    let mut curves: Vec<Option<Curve>> = Vec::new();
    let mut uvs: Vec<Curve> = Vec::new();
    let mut orientations = Vec::new();
    for (i, piece) in pieces.iter().enumerate() {
        let (lo, hi) = (i as f64, (i + 1) as f64);
        curves.push(Some(Curve::from(piece.clone())));
        uvs.push(uv_line([lo, 0.0], [hi, 0.0], lo, hi)?);
        orientations.push(OrientType::Same);
    }
    curves.push(Some(Curve::from(up.clone())));
    uvs.push(uv_line([top, 0.0], [top, 1.0], 0.0, 1.0)?);
    orientations.push(OrientType::Same);
    curves.push(None);
    uvs.push(uv_line([top, 1.0], [0.0, 1.0], 0.0, 1.0)?);
    orientations.push(OrientType::Same);
    curves.push(Some(Curve::from(down.clone())));
    uvs.push(uv_line([0.0, 0.0], [0.0, 1.0], 0.0, 1.0)?);
    orientations.push(OrientType::Opposite);
    let input = FaceCurvesInput {
        loops: vec![pieces.len() + 3],
        curves_3d: Some(curves),
        uv_curves: Some(uvs),
        orientations,
        loop_points: Vec::new(),
    };
    let region = b.infinite_region();
    let mut state = ArenaNotifyState::new(b);
    let mut env = state.env(None);
    let key_of = env.key_of;
    let this_face = |f: FaceId| key_of(EntityRef::Face(f));
    make_face_with_curves(
        k,
        b,
        region,
        input,
        surface,
        &bx,
        OrientType::Same,
        None,
        &this_face,
        &mut env,
    )?;
    Ok(())
}
