// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::face::p1::*;
pub(crate) use ::solidcore_brep1::topology::face::p1::*;
use crate::methods::*;

use core::cmp::Ordering;

use crate::curve::curve::p2::evaluate_geometric;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_ASSERT_FAILURE,
    SM_ERR_NULL_POINTER,
};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::IdentitySlot;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::periodic_extent1d::PeriodicExtent1d;
use crate::geom::tol::are_same_to_tol;
use crate::geom::vector2d::Point2;
use crate::heal::face_props::LoopObject;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::{ClassGeometry, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{OrientType, TrimOptions};
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p2::{self as brep_p2, OldSurface};
use crate::topology::brep::p3 as brep_p3;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3 as fp3;
use crate::topology::loopuse as lu1;
use crate::topology::loopuse::QueryTopology;
use crate::topology::trimming_tools as tt;
use crate::topology::vertex as vx;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, VertexId, VertexuseId,
};

pub const OP: &str = "topology::face::p1";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

// ---- unported callees ---------------------------------------------------------------------

/// `Notify(SM_NO_PRE_EDIT / SM_NO_POST_EDIT, this, SM_NO_GET_BREP(this) (0), NULL)`:
/// the face itself is the first argument. Runs [`fp3::notify`] with the empty
/// notification environment the B-rep model allows (as the loop use code does).
pub fn face_notify(b: &mut Brep, f: FaceId, operation: NotifyOperation) -> Result<()> {
    lu1::face_notify_edit(b, f, operation)
}

/// `SmFace::CreateUVTrimCurves(FALSE, NULL, NULL, ..)`.
pub fn create_uv_trim_curves(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<()> {
    // the gap statistics (the NULL out-parameters) are not read
    fp3::create_uv_trim_curves(k, b, f, false, None).map(|_| ())
}

/// `SmFace::GetUpwardLoopuses(rLoopuses)` (default arguments).
pub fn upward_loopuses(b: &Brep, f: FaceId) -> Result<Vec<LoopuseId>> {
    super::p4::upward_loopuses(b, f, false, None)
}

/// The normal bounding box of `curve` over its natural interval
/// (`CalculateBoundingBox(GetNaturalInterval(), &box)`), as a UV extent.
pub fn uv_curve_box(k: &Kernel, curve: &Curve) -> Result<crate::geom::extent3d::Extent3d> {
    let req = BoundingBoxRequest {
        normal: true,
        pseudo: false,
        polar: false,
    };
    curve
        .calculate_bounding_box(k, &curve.natural_interval(), req, true)?
        .normal
        .ok_or_else(|| null("bounding box not computed"))
}

// ---- UV domain from the UV trim curves ----------------------------------------------------

/// The outputs of [`calculate_uv_domain_from_uv_trim_curves`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UvDomainFromTrim {
    /// `rNewFaceDomain`: the union of the UV trim curves' boxes (limited to the
    /// surface's natural domain when asked).
    pub domain: Extent2d,
    /// `*pOptMaxUVLoopGap`: the largest start-point UV loop gap of the loops (`0` when
    /// not asked for).
    pub max_uv_loop_gap: f64,
    /// `*pOpt2ndMaxUVLoopGap`: the largest second-largest gap of a loop (`0` when not
    /// asked for, or when the largest gap was not asked for).
    pub second_max_uv_loop_gap: f64,
}

/// `CalculateUVDomainFromUVTrimCurves`: makes the face's UV trim curves and returns the
/// union of their bounding boxes, intersected with the surface's natural domain when
/// `limit_domain` (the natural domain itself without edge uses). A face without surface
/// keeps its UV domain; one whose UV trim curves cannot be made gets its UV domain
/// intersected with the surface's natural domain (an `Init` extent when they are
/// disjoint). `want_max_gap` /
/// `want_2nd_max_gap` ask for the loop gap outputs (`pOptMaxUVLoopGap`,
/// `pOpt2ndMaxUVLoopGap`).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for an edge
/// use without UV trim curve; those of the bounding boxes, the loop gaps and the domain
/// intersection (`SM_ERR_INVALID_INPUT` for disjoint domains); [`SolidError::Unported`]
/// (`CreateUVTrimCurves`, `GetUpwardLoopuses`).
pub fn calculate_uv_domain_from_uv_trim_curves(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    limit_domain: bool,
    want_max_gap: bool,
    want_2nd_max_gap: bool,
) -> Result<UvDomainFromTrim> {
    let mut out = UvDomainFromTrim {
        domain: Extent2d::new(),
        max_uv_loop_gap: 0.0,
        second_max_uv_loop_gap: 0.0,
    };
    calculate_uv_domain_from_uv_trim_curves_into(
        k,
        b,
        f,
        limit_domain,
        want_max_gap,
        want_2nd_max_gap,
        &mut out,
    )?;
    Ok(out)
}

/// Calculates the trim domain, retaining initialized and partial outputs on error.
///
/// The output follows native assignment order: the face/surface intersection remains
/// available if a later bounding-box, loop-gap, or final domain intersection fails.
/// If the face id is invalid, `out` is unchanged.
///
/// # Errors
///
/// As [`calculate_uv_domain_from_uv_trim_curves`].
pub fn calculate_uv_domain_from_uv_trim_curves_into(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    limit_domain: bool,
    want_max_gap: bool,
    want_2nd_max_gap: bool,
    out: &mut UvDomainFromTrim,
) -> Result<()> {
    // Init output
    *out = UvDomainFromTrim {
        domain: fp2::uv_domain(b, f)?,
        max_uv_loop_gap: 0.0,
        second_max_uv_loop_gap: 0.0,
    };

    // Check State - no Face->Surface
    let Some(surface) = fp2::surface(b, f)? else {
        return Ok(());
    };
    let surf_domain = surface.natural_uv_domain_with_nurb(k)?;

    // limit ThisDomain to XSect(Face->UVDomain, Face->Surface->UVDomain) (a fix for a
    // common problem); its status is ignored: disjoint domains give an Init()-ed extent
    out.domain = out
        .domain
        .intersect(&surf_domain)
        .unwrap_or_else(|_| Extent2d::new());

    // place a UVTrimCurve on each Face->Edgeuse
    match create_uv_trim_curves(k, b, f) {
        Ok(()) => {}
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        // Return the default from above.
        Err(_) => return Ok(()),
    }
    let loopuses = upward_loopuses(b, f)?;

    // Build union of all face->Edgeuse UVBoundingBoxes
    // Save Loop Edgeuse_to_Edgeuse End_to_End gaps
    let mut face_domain = Extent2d::new();
    let mut box_set = false;
    for (ii, &lu) in loopuses.iter().enumerate() {
        let edgeuses = eu1::loopuse_edgeuses(b, lu)?;
        let mut this_max = 0.0;
        let mut this_2nd_max = 0.0;

        for (jj, &eu) in edgeuses.iter().enumerate() {
            let uv_box = {
                let curve = eu1::uv_trim_curve(b, eu)?
                    .0
                    .ok_or_else(|| null("edge use without UV trim curve"))?;
                uv_curve_box(k, curve)?
            };

            // Get Max Edgeuse_to_Edgeuse 2d UVSpace gap
            if want_max_gap {
                let this_gap = eu1::start_point_uv_loop_gap(k, b, eu)?;
                if this_max < this_gap {
                    this_2nd_max = this_max;
                    this_max = this_gap;
                }
            }

            // convert 3d Extent to 2d
            let uv_crv_box = Extent2d::from_extent3d(&uv_box);

            // get union of Edgeuse UVTrimCurve BoundingBoxes
            face_domain = if ii == 0 && jj == 0 {
                uv_crv_box
            } else {
                face_domain.union(&uv_crv_box)
            };
            box_set = true;
        }

        if want_max_gap && out.max_uv_loop_gap < this_max {
            out.max_uv_loop_gap = this_max;
        }
        if want_2nd_max_gap && out.second_max_uv_loop_gap < this_2nd_max {
            out.second_max_uv_loop_gap = this_2nd_max;
        }
    }

    // If we are limiting the size of the return domain,
    if limit_domain {
        face_domain = if box_set {
            face_domain.intersect(&surf_domain)?
        } else {
            surf_domain
        };
    }

    // all done - set output and return
    out.domain = face_domain;
    Ok(())
}

/// Not upstream: [`calculate_uv_domain_from_uv_trim_curves`] read-only and certified: the
/// union of the certified boxes ([`Curve::certified_bounding_box`], each holding its whole
/// curve) of the UV trim curves the face's edge uses already hold ([`eu1::uv_trim_curve`]:
/// an edge use's, else its mate's), so every loop of the face lies in it. `None` when the
/// face has no loop, or an edge use has no UV trim curve (none is made here), or a trim
/// curve has no certified box.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the loop traversal and the boxes.
pub fn certified_uv_trim_domain(k: &Kernel, b: &Brep, f: FaceId) -> Result<Option<Extent2d>> {
    let mut domain: Option<Extent2d> = None;
    for lu in upward_loopuses(b, f)? {
        for eu in eu1::loopuse_edgeuses(b, lu)? {
            // the edge use's trim, or its mate's (the same face's other side)
            let Some(curve) = eu1::uv_trim_curve(b, eu)?.0 else {
                return Ok(None);
            };
            let Some(bx) = curve.certified_bounding_box(k, &curve.natural_interval())? else {
                return Ok(None);
            };
            let bx = Extent2d::from_extent3d(&bx);
            domain = Some(domain.map_or(bx, |d| d.union(&bx)));
        }
    }
    Ok(domain)
}

// ---- orientation, surface and loop edits --------------------------------------------------

/// `FlipFaceOrientation`: makes each loop's other loop use primary and the face's other
/// face use upward (the face becomes invalid if it was valid, and vice versa).
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` without face use, mate, or loop uses (`NER`); those of
/// [`fp2::loops`]; [`SolidError::Unported`] (`SmFace::Notify`).
pub fn flip_face_orientation(b: &mut Brep, f: FaceId) -> Result<()> {
    face_notify(b, f, NotifyOperation::PreEdit)?;
    let top = fp2::upward_faceuse(b, f)?.ok_or_else(|| {
        Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the face has no upward face use; the kernel makes a face \
                    together with its two face uses and never takes one away while \
                    the face lives",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })?;
    let bot = eu1::faceuse_mate(b, top)?.ok_or_else(|| {
        Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the face's upward face use has no mate; the kernel makes a \
                    face's two face uses as a mated pair",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })?;

    // Flip ordering of loopuses within the loops
    for l in fp2::loops(b, f, false, None)? {
        let lu1_ = b.loop_(l)?.loopuse.ok_or_else(|| {
            Failure::new(
                OP,
                TopologyFailure::Defect {
                    why: "a loop of the face names no loop use; the kernel makes a loop \
                        together with its two loop uses",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        let lu2_ = b.loopuse(lu1_)?.mate.ok_or_else(|| {
            Failure::new(
                OP,
                TopologyFailure::Defect {
                    why: "the loop use of a loop of the face has no mate; the kernel \
                        makes a loop's two loop uses as a mated pair",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        b.loop_mut(l)?.loopuse = Some(lu2_);
    }

    // Flip ordering of faceuses within the face and their orientation.
    b.face_mut(f)?.faceuse = Some(bot);
    b.faceuse_mut(top)?.orientation = OrientType::Opposite;
    b.faceuse_mut(bot)?.orientation = OrientType::Same;

    face_notify(b, f, NotifyOperation::PostEdit)?;
    Ok(())
}

/// [`set_surface`] notified through the caller's `env`: `SM_NO_CHANGE_GEOMETRY` carries
/// `surface_refs` (the new and the old surface's identities, `None` for a surface
/// without one) as its first and third data arguments; the second
/// (`SM_NO_GET_BREP(this)`) is null, as upstream's macro.
///
/// # Errors
///
/// As [`set_surface`].
pub fn set_surface_notified(
    k: &Kernel,
    b: &mut Brep,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
    f: FaceId,
    this: ObjectRef,
    surface: Surface,
    delete_current: bool,
    surface_refs: [Option<ObjectRef>; 2],
) -> Result<Option<Surface>> {
    let [new_ref, old_ref] = surface_refs;
    // inform the public
    fp3::notify(
        b,
        f,
        env,
        None,
        NotifyOperation::ChangeGeometry,
        [new_ref, None, old_ref],
    )?;
    store_surface(k, b, f, this, surface, delete_current)
}

/// `SetSurface` after its notification.
pub fn store_surface(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    this: ObjectRef,
    mut surface: Surface,
    delete_current: bool,
) -> Result<Option<Surface>> {
    // (the domain is read first, so that a failing make leaves the face as it was)
    let uv_domain = surface.natural_uv_domain_with_nurb(k)?;

    // when asked - delete current surface
    let face = b.face_mut(f)?;
    let mut old = face.surface.take();
    if delete_current {
        old = None;
    }

    // update the Face domain, change the surface owner, save the surface
    face.uv_domain = uv_domain;
    surface.set_owner(Some(this));
    face.surface = Some(surface);
    b.geometry_owner_keys.insert(EntityRef::Face(f), this);
    // the surface reads the face's tolerance through GetFace()
    b.sync_face_surface_tolerance(f)?;
    Ok(old)
}

/// `RemoveUVTrimCurves`: deletes the UV trim curves of the upward face use's edge uses
/// (which also resets their cached gaps).
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` without face use; those of [`eu1::faceuse_edgeuses`];
/// [`SolidError::Unported`] (`SmFace::Notify`).
pub fn remove_uv_trim_curves(b: &mut Brep, f: FaceId) -> Result<()> {
    remove_uv_trim_curves_notifying(b, f, &mut |b, op| face_notify(b, f, op))
}

pub fn remove_uv_trim_curves_notifying(
    b: &mut Brep,
    f: FaceId,
    notify: &mut impl FnMut(&mut Brep, NotifyOperation) -> Result<()>,
) -> Result<()> {
    notify(b, NotifyOperation::PreEdit)?;
    let fu = fp2::upward_faceuse(b, f)?.ok_or_else(|| {
        Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the face has no upward face use; the kernel makes a face \
                    together with its two face uses and never takes one away while \
                    the face lives",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })?;
    let max_eu_steps = b.edgeuses().len();
    let mut to_clear: Vec<(EdgeuseId, Option<EdgeuseId>)> = Vec::new();
    for &lu in &b.faceuse(fu)?.loopuses {
        let Some(start) = eu1::loopuse_start_edgeuse(b, lu)? else {
            continue;
        };
        let mut cur = Some(start);
        let mut steps = 0usize;
        while let Some(eu) = cur {
            if steps > max_eu_steps {
                return Err(SolidError::invalid_input(
                    "topology::loopuse",
                    "loop use CCW chain does not close",
                ));
            }
            steps += 1;
            let eu_rec = b.edgeuse(eu)?;
            let next = eu_rec.ccw;
            let eu_has_trim = eu_rec.uv_trim_curve.is_some();
            match eu1::mate(b, eu) {
                Ok(mate_eu) => {
                    let mate_has_trim = match mate_eu {
                        Some(m) => b.edgeuse(m)?.uv_trim_curve.is_some(),
                        None => false,
                    };
                    if eu_has_trim || mate_has_trim {
                        to_clear.push((eu, mate_eu));
                    }
                }
                Err(e) => {
                    ignore_status(Err::<(), _>(e))?;
                }
            }
            if next == Some(start) {
                break;
            }
            cur = next;
        }
    }
    for (eu, mate_eu) in to_clear {
        // status ignored upstream
        ignore_status(eu1::set_uv_trim_curve_with_mate(
            b,
            eu,
            mate_eu,
            eu1::UvTrimCurveArg::Null,
            0.0,
            true,
            None,
        ))?;
    }
    Ok(())
}
