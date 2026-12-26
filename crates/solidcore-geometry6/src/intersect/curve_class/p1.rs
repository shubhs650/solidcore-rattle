// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p1::*;

use std::borrow::Cow;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::curve::p3::PointSolveOptions;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::labels::CURVE_CLASSIFICATION_TYPE;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{
    ang_tol_rad, eff_zero, eff_zero_param, xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d,
    zone_tol_3d, ScaledZero, SmallTopoType, UNINIT_TOL,
};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec2, Vec3, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::math::gamma;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::surface::Surface;
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled;
use crate::EntityRef;

use crate::error::intersect::IntersectFailure;

// ---- curve interval ---------------------------------------------------------------------

/// The classification of one homogeneous interval of the classification curve
/// (`SmCurveInterval`): its parameter range and the point classifications of its start,
/// interior and end.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveInterval<O> {
    /// `m_vInterval`: the parameter interval (its ends may have been snapped, see the
    /// point classifications' pre-snap parameters).
    pub interval: Extent1d,
    /// `m_vStart`: the classification of the start point.
    pub start: PointClassification<O>,
    /// `m_vMid`: the classification of the interior.
    pub mid: PointClassification<O>,
    /// `m_vEnd`: the classification of the end point.
    pub end: PointClassification<O>,
}

impl<O: ClassObject + 'static> CurveInterval<O> {
    /// An interval with the "inside out" extent whose point classifications take the
    /// owner's source zone tolerance (`SmCurveInterval(cpContext, cpOwner)`;
    /// `SmTol::GetSrcZoneTol3d(cpOwner)`, the system zone tolerance without an owner).
    #[must_use]
    pub fn new(k: &Kernel, owner: Option<&CurveClassification<O>>) -> Self {
        Self::with_interval(k, &Extent1d::new(), owner)
    }

    /// An interval over `interval` (`SmCurveInterval(crInterval, cpContext, cpOwner)`).
    #[must_use]
    pub fn with_interval(
        k: &Kernel,
        interval: &Extent1d,
        owner: Option<&CurveClassification<O>>,
    ) -> Self {
        let tol = src_zone_tol_3d_of(k, owner);
        Self {
            interval: *interval,
            start: PointClassification::new(tol),
            mid: PointClassification::new(tol),
            end: PointClassification::new(tol),
        }
    }

    /// Resets the extent and the three point classifications (`ReSet`).
    pub fn reset(&mut self, k: &Kernel) {
        self.interval.init(); // m_cpContext value left alone by design
        self.start.reset(k, None);
        self.mid.reset(k, None);
        self.end.reset(k, None);
    }

    /// Sets the parameter interval (`SetInterval`).
    pub fn set_interval(&mut self, interval: &Extent1d) {
        self.interval = *interval;
    }

    /// Moves the start of the interval (`SetIntervalMin`, private upstream: use the
    /// classification's `EditIntervalMin`).
    ///
    /// # Errors
    ///
    /// Those of [`Extent1d::set_min_max`] (the interval would become negative); the
    /// interval is then unchanged.
    pub fn set_interval_min(&mut self, new_param: f64) -> Result<()> {
        let max = self.interval.max();
        self.interval.set_min_max(new_param, max)
    }

    /// Moves the end of the interval (`SetIntervalMax`, private upstream).
    ///
    /// # Errors
    ///
    /// As [`CurveInterval::set_interval_min`].
    pub fn set_interval_max(&mut self, new_param: f64) -> Result<()> {
        let min = self.interval.min();
        self.interval.set_min_max(min, new_param)
    }

    /// The parameter interval (`GetInterval`).
    #[must_use]
    pub const fn interval(&self) -> &Extent1d {
        &self.interval
    }

    /// The start parameter (`GetMin`).
    #[must_use]
    pub const fn min(&self) -> f64 {
        self.interval.min()
    }

    /// The end parameter (`GetMax`).
    #[must_use]
    pub const fn max(&self) -> f64 {
        self.interval.max()
    }
}

/// `SmTol::GetScaledZero(const SmCurveInterval&)`: the scaled zero of the interval.
impl<O> ScaledZero for CurveInterval<O> {
    fn scaled_zero(&self) -> f64 {
        self.interval.scaled_zero()
    }
}

// ---- curve classification ---------------------------------------------------------------

/// The classification of a curve against another object (`SmCurveClassification`):
/// the curve split into ascending homogeneous [`CurveInterval`]s spanning its interval.
#[derive(Debug, Clone, PartialEq)]
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean members
pub struct CurveClassification<O> {
    /// `m_bIsCurveOwned`.
    pub is_curve_owned: bool,
    /// `m_cpCurve`: the curve being classified.
    pub curve: Option<O>,
    /// `m_sSrcZoneTol3d`: the zone tolerance of the curve's source.
    pub src_zone_tol_3d: f64,
    /// `m_cpUVCurve1`.
    pub uv_curve1: Option<O>,
    /// `m_bIsCurveCurrent`.
    pub is_curve_current: bool,
    /// `m_cpSurface1`.
    pub surface1: Option<O>,
    /// `m_cpSurface2`.
    pub surface2: Option<O>,
    /// `m_bDoingCrossHatch`.
    pub doing_cross_hatch: bool,
    /// `m_bDoingFillets`.
    pub doing_fillets: bool,
    /// `m_bOKToSetTolerance`.
    pub ok_to_set_tolerance: bool,
    /// `m_bTgtLoopsOnly`.
    pub tgt_loops_only: bool,
    /// `m_sTgtLoops`.
    pub tgt_loops: Vec<O>,
    /// `m_cpOtherClassification`.
    pub other_classification: Option<O>,
    /// `m_cpFace`.
    pub face: Option<O>,
    /// `m_cpUVCurve2`.
    pub uv_curve2: Option<O>,
    /// `m_cpTI`.
    pub ti: Option<O>,
    /// `m_vInterval`: the whole interval classified.
    pub interval: Extent1d,
    /// `m_pData[0 .. m_lSize]`.
    pub data: Vec<CurveInterval<O>>,
    /// `m_pData != NULL`: whether upstream's interval array is allocated.
    pub allocated: bool,
    /// `m_bIgnoreTangency`.
    pub ignore_tangency: bool,
    /// Not upstream: how far across itself the classified curve is known, which decides
    /// where it meets a seam or a pole (docs/booleans.md, "Seams and poles"). `None` until
    /// it is set or first read ([`CurveClassification::source_reach_in`]).
    pub source_reach: Option<SourceReach>,
    /// Not upstream (#13645): the tolerance of the edge the classified curve copies, when
    /// it is one (a coincident face pair's edge copy). A curve meets an edge of the face
    /// within the sum of both edges' tolerances.
    pub source_edge_zone: Option<f64>,
    /// Not upstream: whether the face named here has a seam edge (an edge with the face
    /// on both sides, [`crate::topology::edge::face_on_both_sides`]), as found once by
    /// [`crate::query::face::p2::curve_on_classify_mut_with_seams`] for its run. Read only
    /// while it names the classification's face; `None` makes every vertex and edge
    /// test for itself.
    pub seam_hint: Option<(O, bool)>,
    /// Not upstream (WR-647): the other face of a face/face intersection whose curve is
    /// classified here, as a topology handle. It is set only by
    /// [`crate::topology::face::p3::face_intersect_breps_cached`]. It lets the tangency
    /// witness ([`super::witness`]) make a range of the curve on a boundary edge a
    /// single point, where the two faces' surfaces show the contact is one point.
    pub tangency_partner: Option<O>,
    /// Not upstream: the boundary edge of the classifying face whose own curve is
    /// classified here, as a topology handle. It is set only by
    /// [`crate::query::face::p2::curve_on_classify_mut_with_seams_and_own_edge`] for its
    /// run. It lets a run of the curve along another edge of the face, to the vertex the
    /// two edges share, be the contact they have at that vertex
    /// ([`super::shared_vertex_run`]).
    pub own_edge: Option<O>,
    /// Explicit ordinary face classification policy, retained with that face's result.
    pub native_material_face: Option<O>,
    pub native_foreign_support: Option<NativeForeignSupport<O>>,
}

/// A genuine SSI's opposite defining support, tied to the face classified against.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NativeForeignSupport<O> {
    pub classified_face: O,
    pub support: AnalyticSupport,
    pub zone: f64,
}

impl<O: ClassObject + 'static> CurveClassification<O> {
    /// An empty classification (`SmCurveClassification()`): no curve, no intervals,
    /// interval `[0, 1]`, source zone tolerance `SM_UNINIT_TOL`.
    #[must_use]
    pub fn new(k: &Kernel) -> Self {
        Self {
            is_curve_owned: false,
            curve: None,
            src_zone_tol_3d: zone_tol3d(k, UNINIT_TOL),
            uv_curve1: None,
            is_curve_current: true,
            surface1: None,
            surface2: None,
            doing_cross_hatch: false,
            doing_fillets: false,
            ok_to_set_tolerance: true,
            source_reach: None,
            source_edge_zone: None,
            seam_hint: None,
            tangency_partner: None,
            own_edge: None,
            native_material_face: None,
            native_foreign_support: None,
            tgt_loops_only: false,
            tgt_loops: Vec::new(),
            other_classification: None,
            face: None,
            uv_curve2: None,
            ti: None,
            interval: Extent1d::from_min_max(0.0, 1.0),
            data: Vec::new(),
            allocated: false,
            ignore_tangency: false,
        }
    }

    /// Creates a classification with one unclassified interval for a curve.
    /// This initializes the same interval and source-zone state required by the
    /// boundary intersection APIs without invoking the separately owned `ReSet`.
    #[must_use]
    pub fn with_curve_interval(k: &Kernel, curve: O, interval: Extent1d, source_zone: f64) -> Self {
        let mut result = Self::new(k);
        result.set_curve(Some(curve), false);
        result.set_src_zone_tol_3d(source_zone);
        result.interval = interval;
        result
            .data
            .push(CurveInterval::with_interval(k, &interval, Some(&result)));
        result.allocated = true;
        result
    }

    /// Sets the native cross-hatch tolerance mode (`SetDoingCrossHatch`).
    pub fn set_doing_cross_hatch(&mut self, enabled: bool) {
        self.doing_cross_hatch = enabled;
    }

    // ---- simple data access --------------------------------------------------------

    /// The number of intervals (`GetSize`; the end-point count is one more).
    #[must_use]
    pub fn size(&self) -> usize {
        self.data.len()
    }

    /// The intervals.
    #[must_use]
    pub fn intervals(&self) -> &[CurveInterval<O>] {
        &self.data
    }

    /// Sets the complete classification domain (inline `SetInterval`).
    ///
    /// # Errors
    /// Returns the interval validation error instead of ignoring an invalid domain.
    pub fn set_interval(&mut self, interval: &Extent1d) -> Result<()> {
        self.interval.set_min_max(interval.min(), interval.max())
    }

    /// The face classified against (`GetFace`).
    #[must_use]
    pub const fn face(&self) -> Option<O> {
        self.face
    }

    /// `GetSurface1`.
    #[must_use]
    pub const fn surface1(&self) -> Option<O> {
        self.surface1
    }

    /// `GetSurface2`.
    #[must_use]
    pub const fn surface2(&self) -> Option<O> {
        self.surface2
    }

    /// The curve being classified (`GetCurve`).
    #[must_use]
    pub const fn curve(&self) -> Option<O> {
        self.curve
    }

    /// The whole interval classified (`GetInterval`).
    #[must_use]
    pub const fn interval(&self) -> Extent1d {
        self.interval
    }

    /// The parameter interval of interval `index` (`GetSubInterval`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index >= size()` (upstream reads past the
    /// intervals).
    pub fn sub_interval(&self, index: usize) -> Result<Extent1d> {
        Ok(self.at(index)?.interval)
    }

    /// The surface-1 UV curve while the curve is current (`GetUVCurve1`).
    #[must_use]
    pub const fn uv_curve1(&self) -> Option<O> {
        if self.is_curve_current {
            self.uv_curve1
        } else {
            None
        }
    }

    /// The surface-2 UV curve while the curve is current (`GetUVCurve2`).
    #[must_use]
    pub const fn uv_curve2(&self) -> Option<O> {
        if self.is_curve_current {
            self.uv_curve2
        } else {
            None
        }
    }

    /// `GetAnyUVCurve1`.
    #[must_use]
    pub const fn any_uv_curve1(&self) -> Option<O> {
        self.uv_curve1
    }

    /// `GetAnyUVCurve2`.
    #[must_use]
    pub const fn any_uv_curve2(&self) -> Option<O> {
        self.uv_curve2
    }

    /// `GetTopologyIntersector`.
    #[must_use]
    pub const fn topology_intersector(&self) -> Option<O> {
        self.ti
    }

    /// `GetIsCurveCurrent`.
    #[must_use]
    pub const fn is_curve_current(&self) -> bool {
        self.is_curve_current
    }

    /// `GetIgnoreTangency`.
    #[must_use]
    pub const fn ignore_tangency(&self) -> bool {
        self.ignore_tangency
    }

    /// `GetDoingCrossHatch`.
    #[must_use]
    pub const fn doing_cross_hatch(&self) -> bool {
        self.doing_cross_hatch
    }

    /// `GetDoingFillets`.
    #[must_use]
    pub const fn doing_fillets(&self) -> bool {
        self.doing_fillets
    }

    /// `GetOtherClassification`.
    #[must_use]
    pub const fn other_classification(&self) -> Option<O> {
        self.other_classification
    }

    /// `GetOKToSetTolerance`.
    #[must_use]
    pub const fn ok_to_set_tolerance(&self) -> bool {
        self.ok_to_set_tolerance
    }

    /// `m_bIsCurveOwned` (no upstream getter).
    #[must_use]
    pub const fn is_curve_owned(&self) -> bool {
        self.is_curve_owned
    }

    /// `GetTgtLoopsOnly`.
    #[must_use]
    pub const fn tgt_loops_only(&self) -> bool {
        self.tgt_loops_only
    }

    /// `SetTgtLoopsOnly`.
    pub fn set_tgt_loops_only(&mut self, tgt_loops_only: bool) {
        self.tgt_loops_only = tgt_loops_only;
    }

    /// `GetTgtLoops`.
    #[must_use]
    pub fn tgt_loops(&self) -> &[O] {
        &self.tgt_loops
    }

    /// `AddTgtLoop`.
    pub fn add_tgt_loop(&mut self, tgt_loop: O) {
        self.tgt_loops.push(tgt_loop);
    }

    /// The source zone tolerance (`GetSrcZoneTol3d`; its `SM_ASSERT_TOL` only reports).
    #[must_use]
    pub const fn src_zone_tol_3d(&self) -> f64 {
        self.src_zone_tol_3d
    }

    /// Sets the source zone tolerance (`SetSrcZoneTol3d`, reached through
    /// `SmTol::SetZoneTol3d`).
    pub fn set_src_zone_tol_3d(&mut self, zone_tol_3d: f64) {
        self.src_zone_tol_3d = zone_tol_3d;
    }

    // ---- curve interval access -------------------------------------------------------

    /// Interval `index` (`GetAt`, `operator[]`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index >= size()`.
    pub fn at(&self, index: usize) -> Result<&CurveInterval<O>> {
        self.data.get(index).ok_or_else(bad_index)
    }

    /// Interval `index`, mutable (`GetAt`, `operator[]`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index >= size()`.
    pub fn at_mut(&mut self, index: usize) -> Result<&mut CurveInterval<O>> {
        self.data.get_mut(index).ok_or_else(bad_index)
    }

    // ---- sets ------------------------------------------------------------------------

    /// `SetSurface1`.
    pub fn set_surface1(&mut self, surface1: Option<O>) {
        if self.surface1 != surface1 {
            self.native_foreign_support = None;
        }
        self.surface1 = surface1;
    }

    /// `SetSurface2`.
    pub fn set_surface2(&mut self, surface2: Option<O>) {
        if self.surface2 != surface2 {
            self.native_foreign_support = None;
        }
        self.surface2 = surface2;
    }

    /// `SetFace`.
    pub fn set_face(&mut self, face: Option<O>) {
        if self
            .native_foreign_support
            .is_some_and(|s| face != Some(s.classified_face))
        {
            self.native_foreign_support = None;
        }
        if self.face != face {
            self.native_material_face = None;
        }
        self.face = face;
    }

    /// Marks this face's classification as ordinary, excluding explicit gap repair.
    pub fn set_native_material_contacts(&mut self, ordinary: bool) {
        self.native_material_face = ordinary.then_some(self.face).flatten();
    }

    /// Whether retained face classifications permit native material contact proofs.
    pub fn native_material_contacts(&self) -> bool {
        !self.doing_fillets && self.face.is_some() && self.native_material_face == self.face
    }

    /// Records an opposite native support only for a genuine surface intersection.
    pub fn set_native_foreign_support(
        &mut self,
        face: O,
        support: AnalyticSupport,
        zone: f64,
    ) {
        self.native_foreign_support = Some(NativeForeignSupport {
            classified_face: face,
            support,
            zone,
        });
    }

    /// Independent native support evidence for the current ordinary SSI classification.
    pub fn native_foreign_support(&self) -> Option<(&AnalyticSupport, f64)> {
        self.native_foreign_support
            .as_ref()
            .filter(|s| {
                self.native_material_contacts()
                    && self.face == Some(s.classified_face)
                    && self.is_curve_current
                    && s.zone.is_finite()
                    && s.zone >= 0.0
            })
            .map(|s| (&s.support, s.zone))
    }

    /// `SetIgnoreTangency`.
    pub fn set_ignore_tangency(&mut self, ignore_tangency: bool) {
        self.ignore_tangency = ignore_tangency;
    }

    /// `SetIsCurveOwned`.
    pub fn set_is_curve_owned(&mut self, is_curve_owned: bool) {
        self.is_curve_owned = is_curve_owned;
    }

    /// `SetOKToSetTolerance`.
    pub fn set_ok_to_set_tolerance(&mut self, ok_to_set_tolerance: bool) {
        self.ok_to_set_tolerance = ok_to_set_tolerance;
    }

    /// Not upstream: how far across itself the classified curve is known, once set or
    /// read (see the field).
    #[must_use]
    pub const fn source_reach(&self) -> Option<SourceReach> {
        self.source_reach
    }

    /// Not upstream: the seam hint (see the field).
    #[must_use]
    pub const fn seam_hint(&self) -> Option<(O, bool)> {
        self.seam_hint
    }

    /// Not upstream: sets the seam hint (see the field).
    pub fn set_seam_hint(&mut self, hint: Option<(O, bool)>) {
        self.seam_hint = hint;
    }

    /// Not upstream (WR-647): the other face of the face/face intersection whose curve is
    /// classified here (see the field).
    #[must_use]
    pub const fn tangency_partner(&self) -> Option<O> {
        self.tangency_partner
    }

    /// Not upstream (WR-647): sets the other face of the face/face intersection whose
    /// curve is classified here (see the field).
    pub fn set_tangency_partner(&mut self, partner: Option<O>) {
        self.tangency_partner = partner;
    }

    /// Not upstream: the boundary edge of the classifying face whose own curve is
    /// classified here (see the field).
    #[must_use]
    pub const fn own_edge(&self) -> Option<O> {
        self.own_edge
    }

    /// Not upstream: sets the boundary edge of the classifying face whose own curve is
    /// classified here (see the field).
    pub fn set_own_edge(&mut self, edge: Option<O>) {
        self.own_edge = edge;
    }

    /// Not upstream: whether the classification's face is known to have no seam edge, so
    /// that none of its edges is a seam and none of its vertices a pole (a pole's edges
    /// are all seams of the face).
    #[must_use]
    pub fn face_known_seam_free(&self) -> bool {
        matches!(self.seam_hint, Some((h, false)) if self.face == Some(h))
    }

    /// Not upstream (#13645): sets the tolerance of the edge the classified curve copies.
    pub fn set_source_edge_zone(&mut self, zone: Option<f64>) {
        self.source_edge_zone = zone;
    }

    /// Not upstream: sets how far across itself the classified curve is known.
    pub fn set_source_reach(&mut self, source_reach: SourceReach) {
        self.source_reach = Some(source_reach);
    }

    /// Sets the fillet data (`SetFilletData`; upstream default `bDoingFillets = TRUE`).
    pub fn set_fillet_data(&mut self, other_classification: Option<O>, doing_fillets: bool) {
        self.other_classification = other_classification;
        self.doing_fillets = doing_fillets;
    }

    /// Sets the surface-1 UV curve (`SetUVCurve1`; deleting the old one,
    /// `bDeleteOldUVCurve`, has no counterpart for a handle).
    pub fn set_uv_curve1(&mut self, uv_curve1: Option<O>) {
        self.uv_curve1 = uv_curve1;
    }

    /// Sets the surface-2 UV curve (`SetUVCurve2`).
    pub fn set_uv_curve2(&mut self, uv_curve2: Option<O>) {
        self.uv_curve2 = uv_curve2;
    }

    /// Sets the curve (`SetCurve`; upstream default `bIsCurveOwned = FALSE`); the curve
    /// becomes current.
    pub fn set_curve(&mut self, curve: Option<O>, is_curve_owned: bool) {
        if self.curve != curve {
            self.native_material_face = None;
            self.native_foreign_support = None;
        }
        // when needed - free old curve (nothing to free for a handle)

        // make assignment
        self.curve = curve;
        self.is_curve_owned = is_curve_owned;
        self.is_curve_current = true;
    }

    /// Replaces the curve handle with an identical snapshot copy without invalidating
    /// retained native-material/support metadata (#28719).
    pub fn replace_curve_snapshot(&mut self, curve: O) {
        self.curve = Some(curve);
        self.is_curve_owned = false;
        self.is_curve_current = true;
    }

    /// Sets the surf/surf intersection data (`SetIntersectData`; upstream defaults
    /// `bIsCurveCurrent = TRUE`, `cpTI = NULL`).
    pub fn set_intersect_data(
        &mut self,
        surface1: Option<O>,
        surface2: Option<O>,
        uv_curve2: Option<O>,
        is_curve_current: bool,
        ti: Option<O>,
    ) {
        if self.surface1 != surface1 || self.surface2 != surface2 || !is_curve_current {
            self.native_foreign_support = None;
        }
        self.surface1 = surface1;
        self.surface2 = surface2;
        self.is_curve_current = is_curve_current;
        self.uv_curve2 = uv_curve2;
        self.ti = ti;
    }

    /// Marks the curve current or not (`SetIsCurveCurrent`); a curve that is no longer
    /// current loses its UV curves.
    pub fn set_is_curve_current(&mut self, current: bool) {
        self.is_curve_current = current;
        if !current {
            self.native_foreign_support = None;
            self.uv_curve1 = None;
            self.uv_curve2 = None;
        }
    }

    // ---- type --------------------------------------------------------------------------

    /// `GetType`.
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        CURVE_CLASSIFICATION_TYPE
    }

    /// `IsKindOf`: its own type, then `SmObject`'s.
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        t == CURVE_CLASSIFICATION_TYPE || object::is_kind_of(t)
    }

    // ---- editing -----------------------------------------------------------------------

    /// Removes interval `index` (`RemoveAt`). An index past the end of a non-empty
    /// classification drops the last interval, as upstream.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an empty classification (upstream's size
    /// wraps).
    pub fn remove_at(&mut self, index: usize) -> Result<()> {
        let size = self.data.len();
        if size == 0 {
            return Err(SolidError::invalid_input(
                OP_CC,
                "remove_at on an empty classification",
            ));
        }
        if index < size {
            self.data.remove(index);
        } else {
            // the shift loop does nothing; m_lSize -= 1
            self.data.truncate(size - 1);
        }
        Ok(())
    }

    /// Sets the number of intervals (`SetSize`). New intervals are default-constructed
    /// when no array is allocated yet, else reset; size 0 frees the array.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for more than [`MAX_INTERVALS`] intervals.
    pub fn set_size(&mut self, k: &Kernel, new_size: usize) -> Result<()> {
        if new_size > MAX_INTERVALS {
            return Err(SolidError::invalid_input(OP_CC, "too many intervals"));
        }

        // switch on NewSize
        if new_size == 0 {
            // shrink to nothing
            self.data.clear();
            self.allocated = false;
        } else if !self.allocated {
            // a new array of default-constructed intervals (no owner)
            let fresh = CurveInterval::new(k, None);
            self.data.clear();
            self.data.resize(new_size, fresh);
            self.allocated = true;
        } else if new_size > self.data.len() {
            // init any newly used SmCurveIntervals (within or beyond the allocation)
            let mut reset = CurveInterval::new(k, None);
            reset.reset(k);
            self.data.resize(new_size, reset);
        } else {
            self.data.truncate(new_size);
        }
        // (MIN_ARRAY_SIZE growth only sizes upstream's allocation)
        let _ = MIN_ARRAY_SIZE;
        Ok(())
    }

    /// Whether `object` is the object of any point classification (`IsReferenced`);
    /// false for `None`.
    #[must_use]
    pub fn is_referenced(&self, object: Option<O>) -> bool {
        // return FALSE for NULL objects
        let Some(o) = object else {
            return false;
        };

        // for every interval
        self.data.iter().any(|ivl| {
            ivl.start.object() == Some(o)
                || ivl.mid.object() == Some(o)
                || ivl.end.object() == Some(o)
        })
    }

    /// Every non-null object referenced by any interval start, mid, or end point
    /// classification, collected once so repeated membership queries avoid scanning `data`.
    #[must_use]
    pub fn referenced_objects(&self) -> std::collections::BTreeSet<O>
    where
        O: Ord,
    {
        let mut out = std::collections::BTreeSet::new();
        for ivl in &self.data {
            for obj in [ivl.start.object(), ivl.mid.object(), ivl.end.object()]
                .into_iter()
                .flatten()
            {
                out.insert(obj);
            }
        }
        out
    }

    /// The curve geometry, or an error for no curve.
    pub fn curve_geometry<'g>(
        &self,
        geometry: &'g impl ClassGeometry<O>,
    ) -> Result<&'g Curve> {
        let c = self
            .curve
            .ok_or(SolidError::invalid_input(OP_CC, "no classification curve"))?;
        geometry
            .curve(c)
            .ok_or(SolidError::invalid_input(OP_CC, "unresolved curve handle"))
    }
}

// ---- SmTol overloads ----------------------------------------------------------------------

/// The source zone tolerance of a classification, the system zone tolerance for none
/// (`SmTol::GetSrcZoneTol3d(const SmCurveClassification*)`; also
/// `SmTol::GetSrcZoneTol3d(const SmCurveInterval*)` given the interval's owner).
#[must_use]
pub fn src_zone_tol_3d_of<O: ClassObject + 'static>(
    k: &Kernel,
    classification: Option<&CurveClassification<O>>,
) -> f64 {
    match classification {
        Some(c) => c.src_zone_tol_3d(),
        None => zone_tol_3d(k, SmallTopoType::NormalSize),
    }
}

/// The result of [`get_cci_geometry_in`] (`sm_GetCCIGeometry`), over the geometry the
/// handles resolve to: the classification's
/// surfaces and UV curves through the adapter, the edge's (and its Boolean mate's)
/// faces, edge uses and UV trim curves through [`ClassGeometry::topology_entity`].
/// Surfaces are told apart by identity, as upstream compares `SmSurface*`.
#[derive(Debug, Clone)]
pub struct CciGeometryRefs<'g, O> {
    /// `pEMate`: the edge's Boolean mate.
    pub emate: Option<O>,
    /// `rSurfaces`: curve surfaces, edge surfaces, the common surface again, mate
    /// surfaces.
    pub surfaces: Vec<&'g Surface>,
    /// `rEdgeuses`: the edge use of each surface (`None` for the curve's), in the
    /// B-rep of the edge (or of the mate, for its surfaces).
    pub edgeuses: Vec<Option<crate::topology::EdgeuseId>>,
    /// `rUVCurves`: the UV trim curve of each surface.
    pub uv_curves: Vec<Option<&'g Curve>>,
    /// `lEdgeSurfaceCount`.
    pub edge_surface_count: usize,
}

/// `sm_GetCCIGeometry` with an adapter: the surfaces, edge uses and UV trim curves at a
/// classification-curve / `edge` intersection, in upstream's order (curve surfaces,
/// edge surfaces, the surface the edge shares with the curve once more, the Boolean
/// mate's surfaces).
///
/// # Errors
///
/// [`SolidError::Unported`] when `geometry` cannot resolve the edge (or its mate) to a
/// B-rep, or the classification has a topology intersector whose mate lookup the
/// adapter does not answer ([`ClassGeometry::topology_intersector_mate`]);
/// [`SolidError::InvalidInput`] for a surface or UV curve handle that does not resolve
/// and for a face without a surface (upstream adds the `NULL` surface and dereferences
/// it later).
pub fn get_cci_geometry_in<'g, O: ClassObject + 'static, G: ClassGeometry<O> + 'g>(
    geometry: &'g G,
    classification: &CurveClassification<O>,
    edge: O,
) -> Result<CciGeometryRefs<'g, O>> {
    const OP: &str = "intersect::curve_class::p1::get_cci_geometry_in";
    let mut out = CciGeometryRefs {
        emate: None,
        surfaces: Vec::new(),
        edgeuses: Vec::new(),
        uv_curves: Vec::new(),
        edge_surface_count: 0,
    };

    // locals
    let resolve_surface = |h: Option<O>| -> Result<Option<&'g Surface>> {
        // A closure in a closure has no bound between its lifetimes that a proof could use.
        match h {
            Some(h) => geometry
                .surface(h)
                .ok_or(SolidError::invalid_input(OP, "unresolved surface handle"))
                .map(Some),
            None => Ok(None),
        }
    };
    let resolve_curve = |h: Option<O>| -> Result<Option<&'g Curve>> {
        // A closure in a closure has no bound between its lifetimes that a proof could use.
        match h {
            Some(h) => geometry
                .curve(h)
                .ok_or(SolidError::invalid_input(OP, "unresolved UV curve handle"))
                .map(Some),
            None => Ok(None),
        }
    };
    let surface1 = resolve_surface(classification.surface1())?;
    let surface2 = resolve_surface(classification.surface2())?;
    let mut common_surf: Option<usize> = None;

    // Part 1 - gather Surfaces, edgeuses, and UVTrimCurves connected to intersection Point

    // gather the ClassCurve Surfaces and UVTrimCurves
    if let Some(s) = surface1 {
        out.surfaces.push(s);
        out.edgeuses.push(None);
        out.uv_curves
            .push(resolve_curve(classification.uv_curve1())?);
    }
    if let Some(s) = surface2 {
        out.surfaces.push(s);
        out.edgeuses.push(None);
        out.uv_curves
            .push(resolve_curve(classification.uv_curve2())?);
    }

    // get Faces connected to Edge and Edge->BooleanMate
    let (eb, e) = cci_edge_of(geometry, edge)?;
    let mut faces: Vec<(
        &'g crate::topology::Brep,
        crate::topology::EdgeId,
        crate::topology::FaceId,
    )> = crate::topology::edge::faces(eb, e, None)?
        .into_iter()
        .map(|f| (eb, e, f))
        .collect();
    let edge_face_count = faces.len();

    // When curve classification is being done as part of a boolean operation
    if let Some(ti) = classification.topology_intersector() {
        // look for edge->BooleanMate (GetOtherMate, else GetBrepMate)
        out.emate = geometry
            .topology_intersector_mate(ti, edge)
            .ok_or_else(|| {
                // UNPORTED(boolean.topology_intersector_p1): SmTopologyIntersector::GetOtherMate
                // (an adapter that cannot reach the intersector behind its handle)
                // Proof (unreachable): only if topology_intersector() is Some and the adapter
                // returns no mate; the library ClassGeometry impls resolve it; 0 hits in the
                // green difftest sweep.
                SolidError::unported(
                    "SmTopologyIntersector::GetOtherMate",
                    "boolean.topology_intersector_p1",
                )
            })?;

        // when pEdge has a boolean operation temporary mate
        if let Some(emate) = out.emate {
            // add in Faces and Edgeuses connected to Edge->BooleanMate
            let (mb, me) = cci_edge_of(geometry, emate)?;
            faces.extend(
                crate::topology::edge::faces(mb, me, None)?
                    .into_iter()
                    .map(|f| (mb, me, f)),
            );
        }
    }

    // gather unique surfaces and edgeuses connected to this intersection point
    for (ii, &(fb, fe, f)) in faces.iter().enumerate() {
        let surf = crate::topology::face::p2::surface(fb, f)?
            .ok_or(SolidError::invalid_input(OP, "face without a surface"))?;

        // when pSurf is not in sSurfaces list - add it
        if !out.surfaces.iter().any(|s| core::ptr::eq(core::ptr::from_ref(*s), core::ptr::from_ref(surf))) {
            // (pEdge->GetEdgeuseOfFace for the edge's faces, pEMate's for the mate's)
            let edgeuse = crate::topology::edge::edgeuse_of_face(fb, fe, Some(f))?;
            if let Some(eu) = edgeuse {
                out.surfaces.push(surf);
                out.edgeuses.push(Some(eu));

                // don't use pEMate UVTrimCurves (they have a different parameterization)
                out.uv_curves.push(if ii < edge_face_count {
                    crate::topology::edgeuse::p1::uv_trim_curve(fb, eu)?.0
                } else {
                    None
                });
            }

            if ii < edge_face_count {
                out.edge_surface_count += 1;
            }
        }

        // remember an edge->Surface which is shared with the curve (nonManifold may have 2)
        if surface1.is_some_and(|s| core::ptr::eq(core::ptr::from_ref(s), core::ptr::from_ref(surf)))
            || surface2.is_some_and(|s| core::ptr::eq(core::ptr::from_ref(s), core::ptr::from_ref(surf)))
        {
            common_surf = Some(ii);
        }

        // when we are done with edgeSurfaces
        if edge_face_count.checked_sub(1) == Some(ii) {
            if let Some(common) = common_surf.filter(|&c| c < edge_face_count) {
                // add the commonSurf a 2nd time
                let &(cb, ce, cf) = faces
                    .get(common)
                    .ok_or(SolidError::invalid_input(OP, "common face index"))?;
                let surf = crate::topology::face::p2::surface(cb, cf)?
                    .ok_or(SolidError::invalid_input(OP, "face without a surface"))?;
                if let Some(eu) = crate::topology::edge::edgeuse_of_face(cb, ce, Some(cf))? {
                    out.surfaces.push(surf);
                    out.edgeuses.push(Some(eu));

                    // don't use pEMate UVTrimCurves (they have a different parameterization)
                    out.uv_curves
                        .push(crate::topology::edgeuse::p1::uv_trim_curve(cb, eu)?.0);
                    out.edge_surface_count += 1;
                }
            }
        }
    } // end iter every face attached to this edge

    // all done (upstream only asserts that the edge shares a surface with the curve)
    Ok(out)
}

/// The B-rep edge behind edge handle `edge` ([`ClassGeometry::topology_entity`]); an
/// adapter that cannot resolve it keeps the `SmEdge::GetFaces` deferral.
fn cci_edge_of<O: ClassObject + 'static>(
    geometry: &impl ClassGeometry<O>,
    edge: O,
) -> Result<(&crate::topology::Brep, crate::topology::EdgeId)> {
    match geometry.topology_entity(edge) {
        Some((b, EntityRef::Edge(e))) => Ok((b, e)),
        Some(_) => Err(SolidError::invalid_input(
            "intersect::curve_class::p1::get_cci_geometry_in",
            "handle is not an edge",
        )),
        // UNPORTED(topology.edge): SmEdge::GetFaces (an adapter that cannot resolve the
        // edge handle to its B-rep)
        // Proof (unreachable): the library ClassGeometry impls resolve the edge handle
        // (topology_entity/_mut); 0 hits in the green difftest sweep.
        None => Err(SolidError::unported("SmEdge::GetFaces", "topology.edge")),
    }
}

/// Classifies a 3D point expected on `face` to it (`sm_ComputeFacePointClass`).
///
/// # Errors
///
/// [`SolidError::Unported`]: the face's surface (`SmFace::GetSurface`, unit
/// `topology.face_p2`) comes first.
pub fn compute_face_point_class<O: ClassObject + 'static>(
    point: Point3,
    src_zone_tol_3d: f64,
    face: O,
    point_class: &mut PointClassification<O>,
) -> Result<()> {
    let _ = (point, src_zone_tol_3d, face, point_class);
    // UNPORTED(topology.face_p2): SmFace::GetSurface
    // Proof (unreachable): trait default of FaceQueries::compute_face_point_class; the
    // B-rep-backed impl uses compute_face_point_class_in; 0 hits in the green difftest
    // sweep.
    Err(SolidError::unported(
        "SmFace::GetSurface",
        "topology.face_p2",
    ))
}
