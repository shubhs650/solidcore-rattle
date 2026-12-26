// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry6::topology::brep::p3::*;
pub(crate) use ::solidcore_geometry10::topology::brep::p3::*;
pub(crate) use ::solidcore_brep1::topology::brep::p3::*;
pub(crate) use ::solidcore_brep2::topology::brep::p3::*;
pub(crate) use ::solidcore_brep3::topology::brep::p3::*;
pub(crate) use ::solidcore_brep4::topology::brep::p3::*;
pub(crate) use ::solidcore_brep6::topology::brep::p3::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeHandle, ObjectKey};
use crate::geom::context::{
    is_reserved_key, Context, IdentitySlot, MarkLock, MarkType, ALL_MARKS, MAX_BREP_SERIAL,
    TOPOLOGY_KEY_BASE,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p1::OffsetParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1;
use crate::topology::brep::p2::{self, NotifyArg, OldSurface};
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edge::{self, NotifyEnv, SetCurveOptions};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::shell::{self, ShellMembers, ShellType};
use crate::topology::topology as topo;
use crate::topology::topology_traverser::{self as tt, Entity, FaceTraversalMarks, Marks};
use crate::topology::trimming_tools;
use crate::topology::{
    vertex, vertexuse, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopuseId,
    LoopuseStart, Region, RegionId, ShellId, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

// ---- unported callees -----------------------------------------------------------------------

// ---- shells and regions (topology.shell) ----------------------------------------------------

// `SmBoolean` `TRUE`.
use crate::error::SM_TRUE as TRUE;

/// Collapses any two-edge sliver face that fails `SmFace` test 33 ("Face has Coincident
/// Edges") and whose two edges share the same two distinct vertices and are certified
/// coincident within the sum of their tolerances, the bound test 33 judges them by
/// ([`tol::constructed_gap_bound`], [`Curve::proved_together`]). The
/// tighter-tolerance edge is kept so the more accurate boundary curve and its UV trim
/// curves stay undisturbed; the looser edge's face uses move onto it, receive fresh UV
/// trim curves on their surviving face, and let [`update_tolerances_after_boolean`] grow
/// the kept edge's tolerance only if that surviving face requires it, and only for a gap
/// within the sum the pair was proved within. Each collapse runs
/// inside a B-rep snapshot and is kept only if solid closure (`p2::is_manifold_solid`)
/// and full Level-2 validation (`check_brep`, including pointers) do not regress.
///
/// # Errors
///
/// Cancellation or unported dependencies, and those of the initial topology reads.
pub fn collapse_proved_coincident_two_edge_faces(k: &mut Kernel, b: &mut Brep) -> Result<bool> {
    let faces = p1::faces(b, None)?;
    let mut collapsed = false;
    for f in faces {
        k.check_cancelled(OP)?;
        if b.face(f).is_err() {
            continue;
        }
        let loops = face2::loops(b, f, false, None)?;
        let [l] = loops[..] else {
            continue;
        };
        let lu = b.loop_(l)?.loopuse.ok_or_else(|| broken_link(LOOP_NO_LU))?;
        let uses = lu1::edgeuses(b, lu, None, None)?;
        let [use1, use2] = uses[..] else {
            continue;
        };
        let (Some(e1), Some(e2)) = (eu1::edge(b, use1)?, eu1::edge(b, use2)?) else {
            continue;
        };
        if e1 == e2 {
            continue;
        }
        let ends1 = edge::start_end_vertices(b, e1)?;
        let ends2 = edge::start_end_vertices(b, e2)?;
        if ends1.0 == ends1.1 || ends1.0.is_none() || ends1.1.is_none() {
            continue;
        }
        let reversed = if ends1 == ends2 {
            false
        } else if ends1 == (ends2.1, ends2.0) {
            true
        } else {
            continue;
        };
        let (t1, t2) = (b.edge(e1)?.tolerance, b.edge(e2)?.tolerance);
        if !(t1.is_finite() && t2.is_finite()) {
            continue;
        }
        let (keep, gone) = if t1 <= t2 { (e1, e2) } else { (e2, e1) };
        // test 33 calls the pair coincident within the sum of their tolerances, so the
        // proof uses the same bound (validity §8)
        let bound = tol::constructed_gap_bound(k, t1, t2);
        if !(bound.is_finite() && bound > 0.0) {
            continue;
        }
        let (Some(rest_keep), Some(rest_gone)) = (
            other_face_edge_uses(b, keep, f)?,
            other_face_edge_uses(b, gone, f)?,
        ) else {
            continue;
        };
        let (Some(face_keep), Some(face_gone)) =
            (eu1::face(b, rest_keep[0])?, eu1::face(b, rest_gone[0])?)
        else {
            continue;
        };
        if face_keep == face_gone {
            continue;
        }
        // Only act on faces that actually fail SmFace test 33 (coincident edges).
        if crate::topology::face::assert_tests::assert_test_face33(k, b, f)? {
            continue;
        }
        let (Some(c_keep), Some(c_gone)) =
            (b.edge(keep)?.curve.as_ref(), b.edge(gone)?.curve.as_ref())
        else {
            continue;
        };
        let (i_keep, i_gone) = (b.edge(keep)?.interval, b.edge(gone)?.interval);
        let proved = match c_keep.proved_together(k, &i_keep, c_gone, &i_gone, bound, &[]) {
            Ok(v) => v,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => false,
        };
        if !proved {
            continue;
        }
        let was_closed = p2::is_manifold_solid(b)?;
        let before = sliver_check_state(k, b)?;
        let Ok(saved) = b.snapshot() else {
            continue;
        };
        let attempt = (|| -> Result<bool> {
            let edited = edit_brep(k, b, |k, b, scope| {
                if reversed {
                    edge::reverse_orientation(k, b, gone)?;
                }
                let Some(drop_pair) =
                    collapse_two_edge_face_edges(k, b, scope.env, f, keep, gone, false)?
                else {
                    return Ok(false);
                };
                for eu in drop_pair {
                    eu1::delete_uv_trim_curve(b, eu)?;
                }
                for eu in drop_pair {
                    if eu1::uv_trim_curve(b, eu)?.0.is_none() {
                        crate::topology::edgeuse::p3::get_or_create_uv_trim_curve(
                            k, b, eu, false, false, true,
                        )?
                        .status?;
                    }
                }
                Ok(true)
            })?;
            if !edited {
                return Ok(false);
            }
            if was_closed && !p2::is_manifold_solid(b)? {
                return Ok(false);
            }
            crate::topology::brep::validation::update_tolerances_after_boolean(k, b)?;
            // the kept edge stands for both, so the gap the update measured to the faces it
            // took over must lie within the bound proved; the update writes twice that gap
            if tol::gap_past_bound(b.edge(keep)?.tolerance / 2.0, bound) {
                return Ok(false);
            }
            if let Some((before_ptrs, ref before_counts)) = before {
                if let Some((after_ptrs, after_counts)) = sliver_check_state(k, b)? {
                    if (before_ptrs && !after_ptrs)
                        || after_counts
                            .iter()
                            .any(|(key, &n)| n > before_counts.get(key).copied().unwrap_or(0))
                    {
                        return Ok(false);
                    }
                }
            }
            Ok(true)
        })();
        match attempt {
            Ok(true) => collapsed = true,
            Err(e) if e.is_unported_or_cancelled() => {
                b.restore(saved);
                return Err(e);
            }
            Ok(false) | Err(_) => b.restore(saved),
        }
    }
    Ok(collapsed)
}

fn sliver_check_state(k: &mut Kernel, b: &mut Brep) -> Result<Option<(bool, SliverFailureCounts)>> {
    if b.naming() == crate::topology::NamingScheme::Unknown {
        return Ok(None);
    }
    let check = crate::topology::brep::validation::check_brep(
        k,
        b,
        crate::topology::brep::validation::CheckLevel::Level2,
    )?;
    let mut counts = std::collections::BTreeMap::new();
    for r in check.failures() {
        *counts
            .entry((r.reporting_type, r.list_index, r.test_index))
            .or_insert(0) += 1;
    }
    Ok(Some((check.pointers.is_passed(), counts)))
}
