// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p7` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::attribute::ObjectKey;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::zone_tol3d;
use crate::geom::tools::{
    find_coincident_edge, find_first_vertex_within_tol_to_pnt, CoincidentEdgeQuery, VertexMatch,
};
use crate::intersect::curve_class::p1::{CurveClassification, CurveInterval};
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::intersect::curve_class::p6::MergeContext as ClassMergeContext;
use crate::intersect::point_class::{ClassGeometry, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO, EFF_ZERO_DEG, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::InValueType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p2 as qf2;
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::brep::p1;
use crate::topology::brep::p10::{self, MakeTopologyOptions, TopologyEnv};
use crate::topology::brep::p2;
use crate::topology::brep::p4;
use crate::topology::brep::p6;
use crate::topology::brep_data::BrepData;
use crate::topology::database_io::FileType;
use crate::topology::edge as ed;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::topology_traverser::{self as tt, Marks};
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, RegionId, ShellId, VertexId, VertexuseId,
};

pub const OP: &str = "topology::brep::p7";

/// The defect of a transfer read after its surface was installed on a face
/// ([`p6::TRANSFER_INSTALLED`]), with the status `SM_ERR_NULL_POINTER` of the `NER` it
/// replaces.
pub fn transfer_installed() -> SolidError {
    Failure::new(
        OP,
        TopologyFailure::Defect {
            why: p6::TRANSFER_INSTALLED,
        },
    )
    .with_status(SM_ERR_NULL_POINTER)
    .into_error()
}

/// The surface the transfer still holds ([`p6::FaceSurfaceTransfer::owned_surface`]).
pub fn owned_surface(transfer: &p6::FaceSurfaceTransfer) -> Result<&Surface> {
    transfer.owned_surface().ok_or_else(transfer_installed)
}

/// How many zone tolerances a gap between a loop's curves may be for
/// [`make_face_with_curves`] to close it (growing the search to reach the vertex); a wider
/// gap is refused, "loop gap larger than tolerance".
pub const LOOP_GAP_ZONES: f64 = 100.0;

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// `SM_ZONE_TOL_3D / 10.0`: the default point tolerance of the surface degeneracy tests.
pub const DEGENERATE_TOL_3D: f64 = crate::geom::tol::ZONE_TOL_3D / 10.0;

/// `SmBrep::Remove(region)` (the inline `SmOwningTopology::Remove`): takes `region` off
/// the B-rep's region list (`topology.brep_p1`'s [`p1::regions`] order); removing the
/// list head passes the head to the next region, or `NULL` when the list empties.
///
/// # Errors
///
/// `SM_ERR` when `region` is not on the list.
fn brep_remove_region(b: &mut Brep, region: RegionId) -> Result<()> {
    let list = p1::regions(b, None)?;
    if !list.contains(&region) {
        return Err(SolidError::topology(
            OP,
            TopologyFailure::Defect {
                why: "the emptied region of a merged shell is not on the B-rep's region \
                      list, though it is the region the shell was in",
            },
        ));
    }
    let head = list.first().copied();
    let new_head = if head == Some(region) {
        list.get(1).copied()
    } else {
        head
    };
    b.region_mut(region)?.in_brep = false;
    b.set_region_list_head(new_head);
    Ok(())
}

/// The B-rep itself as a notification datum (`this`).
pub fn this_brep(b: &Brep) -> p2::NotifyArg {
    p2::NotifyArg::Object(p2::brep_ref(b))
}

/// `sm_CheckAndFixUVTrimCurves(this)` ([`p2::check_and_fix_uv_trim_curves`]).
pub fn check_and_fix_uv_trim_curves(k: &Kernel, b: &mut Brep) -> Result<()> {
    p2::check_and_fix_uv_trim_curves(k, b)
}

/// `RebuildUVTrimCurves()` ([`p2::rebuild_uv_trim_curves`]).
pub fn rebuild_uv_trim_curves(k: &Kernel, b: &mut Brep) -> Result<()> {
    p2::rebuild_uv_trim_curves(k, b)
}

/// `SmFace::SetTolerance(tol, bUpdateOnlyIfLarger, bCascadeToBndries)` (`SM_USE_OLDTOL`).
pub fn face_set_tolerance(
    b: &mut Brep,
    f: FaceId,
    tol: f64,
    update_only_if_larger: bool,
    cascade_to_boundaries: bool,
) -> Result<()> {
    crate::topology::face::p3::set_tolerance(
        b,
        f,
        tol,
        update_only_if_larger,
        cascade_to_boundaries,
    )
}

/// `pNewFace->CreateUVTrimCurves(bAdjustTolerances, &uvCurves, &orients, ..)`.
pub fn face_create_uv_trim_curves(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    adjust_tolerances: bool,
    uv: Vec<Curve>,
    orients: &[OrientType],
) -> Result<()> {
    let mut curves: Vec<Option<Curve>> = uv.into_iter().map(Some).collect();
    // the gap statistics (the NULL out-parameters) are not read
    crate::topology::face::p3::create_uv_trim_curves(
        k,
        b,
        f,
        adjust_tolerances,
        Some((&mut curves, orients)),
    )
    .map(|_| ())
}

/// `pFace->GetBrep() == this` (unit `topology.face_p4`): a face of this arena whose
/// shell's region is in the B-rep.
pub fn face_in_brep(b: &Brep, f: FaceId) -> Result<bool> {
    Ok(crate::topology::face::p4::brep(b, f)?.is_some())
}

/// `pFace->GetEdges(sEdges)` (unit `topology.face_p4`; default arguments).
pub fn face_edges(b: &Brep, f: FaceId) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, f, None, false, None)
}

// ---- owning-list edits ----------------------------------------------------------------------

/// `SmEdge::Remove(eu)`: unlinks the edge use from the edge.
pub fn edge_remove(b: &mut Brep, e: EdgeId, eu: EdgeuseId) -> Result<()> {
    let list = &mut b.edge_mut(e)?.edgeuses;
    let Some(at) = list.iter().position(|&x| x == eu) else {
        return Err(SolidError::topology(
            OP,
            TopologyFailure::Defect {
                why: "the edge use to unlink is not on its edge's list, though it is read \
                      from that list or from the edge's mated pair",
            },
        ));
    };
    list.remove(at);
    b.edgeuse_mut(eu)?.edge = None;
    Ok(())
}

/// The tail of the shell merge once `reg` lost its last shell: `this->Remove(pReg)`
/// (status ignored), then `m_pInfiniteRegion = m_pList`.
pub fn remove_emptied_region(b: &mut Brep, reg: RegionId) -> Result<()> {
    // Upstream deletes pReg even when Remove fails (unreachable: a merged shell's
    // region is listed); `delete pReg` removes its record.
    ignore_status(brep_remove_region(b, reg))?;
    b.remove_region_record(reg)?;
    // make sure infinite region points where it should: the first region of the list
    // (a stored head of None starts at the first region on the list; it is not an
    // empty list)
    let head = p1::regions(b, None)?.first().copied();
    b.set_infinite_region(head);
    Ok(())
}

// ---- MakeFace -------------------------------------------------------------------------------

/// The optional arguments of [`make_face`] (upstream defaults: no radial sector check, no
/// UV trim curves, none given).
#[derive(Debug, Clone, Copy, Default)]
pub struct MakeFaceOptions<'a> {
    /// `bVerifyRadialSectors`: check the face goes into the right radial sectors
    /// (non-manifold models).
    pub verify_radial_sectors: bool,
    /// `bCalculateTrims`: attach or make a UV trim curve on every edge use.
    pub calculate_trims: bool,
    /// `cpOptUVCurves`: UV trim curves to assign to the new edge uses (`None` entries
    /// are null).
    pub uv_curves: Option<&'a [Option<BSplineCurve>]>,
}

/// The topology [`make_face`] and [`make_face_with_curves`] made.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NewFace {
    /// `rpNewRegion`: the region split off, if the face split one.
    pub region: Option<RegionId>,
    /// `rpNewShell`: the new shell, if any.
    pub shell: Option<ShellId>,
    /// `rpNewFace`: the new face.
    pub face: Option<FaceId>,
}

/// What [`make_face_attempt`] returns.
#[derive(Debug, Clone, PartialEq)]
pub struct MakeFaceAttempt {
    /// The status of the build: `Ok(())` on success, or the upstream failure.
    pub status: Result<()>,
    /// `rpNewRegion`: the region split off, if the face split one.
    pub region: Option<RegionId>,
    /// `rpNewShell`: the new shell, if any.
    pub shell: Option<ShellId>,
    /// `rpNewFace`: the new face.
    pub face: Option<FaceId>,
}

// ---- MakeFaceWithCurves ---------------------------------------------------------------------

/// The curves of [`make_face_with_curves`]: one entry of `loops` per loop (its curve count,
/// outer loop first) over the curves in loop order, each with its orientation; 3D curves
/// (`None` entries are degenerate), UV curves (B-spline kinds), or both.
#[derive(Debug, Clone, Default)]
pub struct FaceCurvesInput {
    /// `crCurveLoops`.
    pub loops: Vec<usize>,
    /// `cpOpt3DCurves`.
    pub curves_3d: Option<Vec<Option<Curve>>>,
    /// `cpOptUVCurves`.
    pub uv_curves: Option<Vec<Curve>>,
    /// `crCurveOrientations`.
    pub orientations: Vec<OrientType>,
    /// `crLoopPoints`: the points of vertex loops.
    pub loop_points: Vec<Point3>,
}

/// The curve of `curves[i]`, which upstream reads unchecked.
pub fn at<T>(v: &[T], i: usize) -> Result<&T> {
    v.get(i)
        .ok_or_else(|| null("loop counts exceed the curves"))
}

/// The start of `c` as oriented by `orient` (`GetEnds`, status ignored: `prev` kept).
pub fn oriented_end(
    k: &Kernel,
    c: &Curve,
    orient: OrientType,
    start: bool,
    prev: Point3,
) -> Result<Point3> {
    Ok(match ignored(c.ends(k))? {
        Some(e) => {
            if (orient == OrientType::Same) == start {
                e.start
            } else {
                e.end
            }
        }
        None => prev,
    })
}

/// (not upstream) whether the loop has another curve with both ends at `v`: an edge of it
/// made already starting and ending at `v`, or a curve still to come in `rest` with both ends
/// within `reach` of it. Two such are a seam's two sides.
pub fn seam_partner_at(
    k: &mut Kernel,
    b: &Brep,
    curves: &[Option<Curve>],
    made: &[EdgeId],
    rest: std::ops::Range<usize>,
    v: VertexId,
    reach: f64,
) -> Result<bool> {
    for &e in made {
        if ed::start_vertex(b, e)? == Some(v) && ed::end_vertex(b, e)? == Some(v) {
            return Ok(true);
        }
    }
    let at = crate::topology::vertex::point(b, v)?;
    for curve in curves.get(rest).unwrap_or_default().iter().flatten() {
        let ivl = curve.natural_interval();
        let start = curve.evaluate_point(k, ivl.min())?;
        let end = curve.evaluate_point(k, ivl.max())?;
        if at.distance(start) < reach && at.distance(end) < reach {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Whether `eu`'s UV trim curve, if it has one, spans `edge`'s interval (a pcurve shares
/// its edge's interval, `docs/validity-and-tolerances.md` §9), compared as
/// [`glue_edges_general_searching`] compares the glued edges' intervals.
pub fn trim_curve_spans(b: &Brep, eu: EdgeuseId, edge: EdgeId) -> Result<bool> {
    let Some(curve) = eu1::uv_trim_curve_pointer(b, eu)? else {
        return Ok(true);
    };
    let trim = curve.natural_interval();
    let edge = ed::interval(b, edge)?;
    Ok(crate::geom::tol::are_same(trim.min(), edge.min())
        && crate::geom::tol::are_same(trim.max(), edge.max()))
}

pub const OP_UNSTITCH: &str = "topology::brep::p7::unstitch";

// One entry for each output, recorded while its source is still known. A skipped
// source has no entry; a split source has multiple entries.
pub type FaceCopies = Vec<(FaceId, FaceId)>;

pub type FaceCopyError = fn(FaceId, SolidError) -> SolidError;

pub struct FaceCopyReport {
    pub pairs: FaceCopies,
    pub on_failure: Option<FaceCopyError>,
}

// Consume each requested identity and each live destination identity once. Besides
// skips and splits, this refuses two sources claiming the same copy or an output
// that a later copy removed from the destination.
pub fn verify_face_copies(
    requested: &[FaceId],
    copies: &[(FaceId, FaceId)],
    dest: &Brep,
) -> Result<()> {
    use std::collections::BTreeSet;

    let mut remaining: BTreeSet<_> = requested.iter().copied().collect();
    if remaining.len() != requested.len() {
        return Err(SolidError::topology(
            OP_UNSTITCH,
            TopologyFailure::FaceListedTwice,
        ));
    }
    let mut live: BTreeSet<_> = p1::faces(dest, None)?.into_iter().collect();
    for &(source, target) in copies {
        if !remaining.remove(&source) || !live.remove(&target) {
            return Err(SolidError::topology(
                OP_UNSTITCH,
                TopologyFailure::FacesNotCopiedOnce,
            ));
        }
    }
    if remaining.is_empty() {
        Ok(())
    } else {
        Err(SolidError::topology(
            OP_UNSTITCH,
            TopologyFailure::FacesNotCopiedOnce,
        ))
    }
}

// ---- MergeSelfIntersectionCurves ------------------------------------------------------------

/// One self-intersection curve of a surface: its 3D curve and its UV curves on the two
/// sheets that meet there.
#[derive(Debug, Clone)]
pub struct SelfIntersectionCurve {
    /// `cr3DCurves[k]`.
    pub curve_3d: Curve,
    /// `crUVCurves1[k]`.
    pub uv_curve_1: Curve,
    /// `crUVCurves2[k]`.
    pub uv_curve_2: Curve,
}
