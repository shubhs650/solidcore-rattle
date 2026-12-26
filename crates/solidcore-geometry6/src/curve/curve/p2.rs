// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry2::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry3::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry4::curve::curve::p2::*;
use crate::methods::*;

use crate::curve::composite_curve::CompositeCurve;
use crate::curve::conic::Conic;
use crate::curve::crv_in_volume::CrvInVolume;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p5::CurveMemo;
use crate::curve::ellipse::Ellipse;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::hyperbola::Hyperbola;
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::Line;
use crate::curve::offset_curve::OffsetCurve;
use crate::curve::parabola::Parabola;
use crate::curve::projected_curve::ProjectedCurve;
use crate::curve::tangent_field::TangentFieldCurve;
use crate::error::curve::{BaseCurveMethod, CurveFailure, FastDropBlock};
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object::{self, AObject, CacheStore};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, IdentitySlot};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_line_closest_point, point_project_to_plane, segment_point_angle_deg_to_perp,
};
use crate::geom::geom_utility::p2::{
    evaluate_curve_continuity, frenet_from_derivatives, ContinuityType, CurveEval,
};
use crate::geom::global_solver::resolve_object_zone_tol_3d;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::ObjectZoneTol;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ParameterDomains, Solution, SolutionObject, SolutionType};
use crate::geom::tol::{xsect_tol_3d, zone_tol_3d, SmallTopoType};
use crate::geom::tree::{AuxDataType, NodeData, Tree, TreeNode};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{acos, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{
    AnalyticCurve, BSplineCurve, BSplineCurveForm, CanonicalData, Ends, KnotType, NurbCircleParam,
    ProjectionType,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::gamma;
use crate::surface::surface::p2::Surface;
use crate::topology::database_io::DatabaseReader;

// ---- the curve object ---------------------------------------------------------------

/// The concrete kind of a [`Curve`] (the classes derived from `SmCurve`).
#[derive(Debug, Clone)]
pub enum CurveKind {
    /// `SmBSplineCurve`.
    BSpline(BSplineCurve),
    /// `SmHermiteCurve`.
    Hermite(HermiteCurve),
    /// `SmHyperbola` (an `SmBSplineCurve`).
    Hyperbola(Hyperbola),
    /// `SmProjectedCurve`.
    Projected(ProjectedCurve),
    /// `SmIsoCurve`.
    Iso(IsoCurve),
    /// `SmOffsetCurve`.
    Offset(OffsetCurve),
    /// `SmConic`.
    Conic(Conic),
    /// `SmCrvInVolume`.
    CrvInVolume(Box<CrvInVolume>),
    /// `SmCrvOnSurf`.
    CrvOnSurf(Box<CrvOnSurf>),
    /// `SmTangentField` (an `SmCrvOnSurf`).
    TangentField(Box<TangentFieldCurve>),
    /// `SmLine`.
    Line(Line),
    /// `SmEllipse` and `SmCircle` (an `SmBSplineCurve`).
    Ellipse(Ellipse),
    /// `SmParabola` (an `SmBSplineCurve`).
    Parabola(Parabola),
    /// `SmCompositeCurve`.
    Composite(CompositeCurve),
}

impl CurveKind {
    /// The kind's name, for a cause that names the curve kind a step cannot handle
    /// (`"B-spline"`, `"line"`, `"iso-parametric"`, ...).
    #[must_use]
    pub const fn name(&self) -> &'static str {
        match self {
            Self::BSpline(_) => "B-spline",
            Self::Line(_) => "line",
            Self::Ellipse(_) => "ellipse",
            Self::Parabola(_) => "parabola",
            Self::Hyperbola(_) => "hyperbola",
            Self::Hermite(_) => "Hermite",
            Self::Projected(_) => "projected",
            Self::Iso(_) => "iso-parametric",
            Self::Offset(_) => "offset",
            Self::Conic(_) => "conic",
            Self::CrvInVolume(_) => "curve-in-volume",
            Self::CrvOnSurf(_) => "curve-on-surface",
            Self::TangentField(_) => "tangent-field",
            Self::Composite(_) => "composite",
        }
    }
}

/// A curve value's geometry as [`Curve::geometry_mark`] took it.
#[derive(Debug)]
pub struct GeometryMark(CurveMemo);

/// A curve (`SmCurve`): its concrete kind and the object owning it (`m_pOwner`:
/// an edge, edge use, face or another curve).
#[derive(Debug)]
pub struct Curve {
    pub kind: CurveKind,
    pub owner: Option<ObjectRef>,
    /// The kernel-issued identity this curve object is notified under (upstream passes
    /// the object itself), issued by the context of the first notification that names
    /// it ([`IdentitySlot`]).
    pub notify_identity: IdentitySlot,
    /// Not upstream: the memo of the curve's cache ([`CurveMemo`]), shared by clones
    /// and emptied by every edit of the geometry.
    pub memo: CurveMemo,
    /// Not upstream: the tolerance of the edge whose shape this curve defines, with the
    /// owner it was recorded under ([`Curve::set_owner_zone_tol_3d`]).
    pub owner_zone_tol_3d: Option<(Option<ObjectRef>, f64)>,
}

/// The copy constructor: copies the geometry, resets the owner (and the identity: a
/// copy is another object). The copy shares the curve cache memo (same geometry).
impl Clone for Curve {
    fn clone(&self) -> Self {
        Self {
            kind: self.kind.clone(),
            owner: None,
            notify_identity: IdentitySlot::new(),
            memo: self.memo.share(),
            owner_zone_tol_3d: None,
        }
    }
}

impl Curve {
    /// This curve as a B-rep's [`Snapshot`](crate::topology::Snapshot) keeps it: the exact
    /// copy (its kind, nested definitions, owner and edge tolerance, the memo of its cache shared)
    /// under this object's notification identity.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for geometry nested deeper than `MAX_GEOMETRY_NESTING`.
    pub fn snapshot_copy(&self) -> Result<Self> {
        Surface::check_curve_evaluation_copy_depth(self, 0)?;
        let mut copy = self.clone_exact_bounded();
        copy.notify_identity = self.notify_identity.duplicate_for_snapshot();
        Ok(copy)
    }

    /// Exact recursive copy after the caller validates the complete geometry graph.
    pub fn clone_exact_bounded(&self) -> Self {
        let kind = match &self.kind {
            CurveKind::BSpline(c) => CurveKind::BSpline(c.clone_exact()),
            CurveKind::Hermite(c) => CurveKind::Hermite(*c),
            CurveKind::Hyperbola(c) => CurveKind::Hyperbola(Hyperbola {
                base: c.base.clone_exact(),
                position: c.position,
                anal_domain: c.anal_domain,
                semi_axis: c.semi_axis,
                semi_image_axis: c.semi_image_axis,
            }),
            CurveKind::Projected(c) => CurveKind::Projected(c.clone_exact_bounded()),
            CurveKind::Iso(c) => CurveKind::Iso(c.clone_exact_bounded()),
            CurveKind::Offset(c) => CurveKind::Offset(c.clone_exact_bounded()),
            CurveKind::Conic(c) => CurveKind::Conic(*c),
            CurveKind::CrvInVolume(c) => CurveKind::CrvInVolume(Box::new(c.clone_exact_bounded())),
            CurveKind::CrvOnSurf(c) => CurveKind::CrvOnSurf(Box::new(c.clone_exact_shared())),
            CurveKind::TangentField(c) => {
                CurveKind::TangentField(Box::new(c.clone_exact_bounded()))
            }
            CurveKind::Line(c) => CurveKind::Line(c.clone_exact_bounded()),
            CurveKind::Ellipse(c) => CurveKind::Ellipse(c.clone_exact_bounded()),
            CurveKind::Parabola(c) => CurveKind::Parabola(c.clone_exact_bounded()),
            CurveKind::Composite(c) => CurveKind::Composite(c.clone_exact_bounded()),
        };
        Self {
            kind,
            owner: self.owner,
            // an evaluation snapshot is never notified under the original's identity
            notify_identity: IdentitySlot::new(),
            memo: self.memo.share(),
            owner_zone_tol_3d: self.owner_zone_tol_3d,
        }
    }
}

impl From<BSplineCurve> for Curve {
    fn from(c: BSplineCurve) -> Self {
        Self::new(CurveKind::BSpline(c))
    }
}

impl From<HermiteCurve> for Curve {
    fn from(c: HermiteCurve) -> Self {
        Self::new(CurveKind::Hermite(c))
    }
}

impl From<Ellipse> for Curve {
    fn from(c: Ellipse) -> Self {
        Self::new(CurveKind::Ellipse(c))
    }
}

impl From<Line> for Curve {
    fn from(c: Line) -> Self {
        Self::new(CurveKind::Line(c))
    }
}

impl From<Parabola> for Curve {
    fn from(c: Parabola) -> Self {
        Self::new(CurveKind::Parabola(c))
    }
}

impl From<CompositeCurve> for Curve {
    fn from(c: CompositeCurve) -> Self {
        Self::new(CurveKind::Composite(c))
    }
}

impl From<Conic> for Curve {
    fn from(c: Conic) -> Self {
        Self::new(CurveKind::Conic(c))
    }
}

impl From<IsoCurve> for Curve {
    fn from(c: IsoCurve) -> Self {
        Self::new(CurveKind::Iso(c))
    }
}

impl From<CrvInVolume> for Curve {
    fn from(c: CrvInVolume) -> Self {
        Self::new(CurveKind::CrvInVolume(Box::new(c)))
    }
}

impl From<CrvOnSurf> for Curve {
    fn from(c: CrvOnSurf) -> Self {
        Self::new(CurveKind::CrvOnSurf(Box::new(c)))
    }
}

impl From<TangentFieldCurve> for Curve {
    fn from(c: TangentFieldCurve) -> Self {
        Self::new(CurveKind::TangentField(Box::new(c)))
    }
}

impl From<ProjectedCurve> for Curve {
    fn from(c: ProjectedCurve) -> Self {
        Self::new(CurveKind::Projected(c))
    }
}

impl From<OffsetCurve> for Curve {
    fn from(c: OffsetCurve) -> Self {
        Self::new(CurveKind::Offset(c))
    }
}

impl Curve {
    /// A temporary evaluation copy retaining owners, concrete kinds and exact
    /// NURBS data, without copy-constructor knot fix-up. Notification identity is
    /// not copied: the temporary is not another notification target.
    pub fn clone_for_evaluation(&self) -> Result<Self> {
        self.clone_for_evaluation_depth(0)
    }

    /// Copy every owned geometry branch within Surface's shared `MAX_GEOMETRY_NESTING` (32) bound.
    /// A supported query-owned copy with a fresh memo from its construction.
    /// Actual source Polar lengths are charged before derived Clone runs.
    pub fn clone_for_optional_proof(
        &self,
        work: &crate::geom::context::ProofWork,
    ) -> Result<Option<Self>> {
        let (base, polar) = match &self.kind {
            CurveKind::BSpline(c) => (c, Some(0_u64)),
            CurveKind::Line(c) => (c.base(), Some(0)),
            CurveKind::Ellipse(c) => {
                let source = c.polar_converter();
                let count = u64::try_from(source.natural_knots.len())
                    .ok()
                    .and_then(|n| n.checked_add(u64::try_from(source.angles.len()).ok()?))
                    .and_then(|n| {
                        n.checked_add(u64::try_from(source.exact_conversion.len()).ok()?)
                    });
                (
                    c.base(),
                    count.and_then(|n| n.checked_mul(8)?.checked_add(72)),
                )
            }
            CurveKind::Hyperbola(c) => (c.base(), Some(0)),
            CurveKind::Parabola(c) => (c.base(), Some(0)),
            _ => return Ok(None),
        };
        // Four fixed supported-leaf record envelopes include temporary base,
        // exact replacement, kind construction and the final Curve move. NURB
        // and source Polar payloads are independent, input-sized charges.
        let cost = base
            .proof_evaluation_clone_work()
            .and_then(|n| n.checked_add(polar?))
            .and_then(|n| n.checked_add(4 * 512));
        if !work.charge(cost) {
            return Err(work.stopped("curve::clone_for_optional_proof"));
        }
        self.clone_for_evaluation_depth_observed(0, Some(work))
            .map(Some)
    }

    pub fn clone_for_evaluation_depth(&self, depth: usize) -> Result<Self> {
        self.clone_for_evaluation_depth_observed(depth, None)
    }

    fn clone_for_evaluation_depth_observed(
        &self,
        depth: usize,
        work: Option<&crate::geom::context::ProofWork>,
    ) -> Result<Self> {
        Surface::check_curve_evaluation_copy_depth(self, depth)?;
        let kind = match &self.kind {
            CurveKind::BSpline(c) => CurveKind::BSpline(c.clone_exact()),
            CurveKind::Hermite(c) => CurveKind::Hermite(*c),
            CurveKind::Conic(c) => CurveKind::Conic(*c),
            CurveKind::Line(c) => {
                let mut copy = c.clone();
                *copy.base_mut() = c.base().clone_exact();
                CurveKind::Line(copy)
            }
            CurveKind::Ellipse(c) => {
                let mut copy = c.clone();
                *copy.base_mut() = c.base().clone_exact();
                CurveKind::Ellipse(copy)
            }
            CurveKind::Hyperbola(c) => {
                let mut copy = c.clone();
                *copy.base_mut() = c.base().clone_exact();
                CurveKind::Hyperbola(copy)
            }
            CurveKind::Parabola(c) => {
                let mut copy = c.clone();
                *copy.base_mut() = c.base().clone_exact();
                CurveKind::Parabola(copy)
            }
            CurveKind::Projected(c) => CurveKind::Projected(c.clone_for_evaluation(depth + 1)?),
            CurveKind::Iso(c) => CurveKind::Iso(c.clone_for_evaluation(depth + 1)?),
            CurveKind::Offset(c) => CurveKind::Offset(c.clone_for_evaluation(depth + 1)?),
            CurveKind::CrvInVolume(c) => {
                CurveKind::CrvInVolume(Box::new(c.clone_for_evaluation(depth + 1)?))
            }
            CurveKind::CrvOnSurf(c) => {
                CurveKind::CrvOnSurf(Box::new(c.clone_for_evaluation(depth + 1)?))
            }
            CurveKind::TangentField(c) => {
                CurveKind::TangentField(Box::new(c.clone_for_evaluation(depth + 1)?))
            }
            CurveKind::Composite(c) => CurveKind::Composite(c.clone_for_evaluation(depth + 1)?),
        };
        Ok(Self {
            kind,
            owner: self.owner,
            notify_identity: IdentitySlot::new(),
            memo: if work.is_some() {
                CurveMemo::new()
            } else {
                self.memo.share()
            },
            owner_zone_tol_3d: self.owner_zone_tol_3d,
        })
    }

    /// A curve of `kind` without owner (`SmCurve(ULONG)` plus the derived
    /// constructor).
    #[must_use]
    pub const fn new(kind: CurveKind) -> Self {
        Self {
            kind,
            owner: None,
            notify_identity: IdentitySlot::new(),
            memo: CurveMemo::new(),
            owner_zone_tol_3d: None,
        }
    }

    /// The curve a cache keeps of its own: an exact copy (as
    /// [`Curve::clone_for_evaluation`], without the copy constructor's knot fix-up,
    /// since upstream's `SmCurveCache::m_crCurve` references the curve itself) without
    /// owner and with an empty curve cache memo of its own, so a memo never holds
    /// itself.
    /// # Errors
    /// Those of [`Curve::clone_for_evaluation`] (geometry nested too deeply).
    pub fn clone_detached(&self) -> Result<Self> {
        let copy = self.clone_for_evaluation()?;
        Ok(Self {
            kind: copy.kind,
            owner: None,
            notify_identity: IdentitySlot::new(),
            memo: CurveMemo::new(),
            owner_zone_tol_3d: None,
        })
    }

    /// The curve cache memo (see [`CurveMemo`]).
    pub const fn memo(&self) -> &CurveMemo {
        &self.memo
    }

    /// The key this curve object is notified under, once a context has issued it one
    /// (the kernel issues it; there is no setter).
    #[must_use]
    pub fn notify_key(&self) -> Option<ObjectKey> {
        self.notify_identity.value().map(ObjectKey)
    }

    /// The slot of this curve object's notification identity, for the context that
    /// issues it.
    pub fn notify_identity_slot(&mut self) -> &mut IdentitySlot {
        &mut self.notify_identity
    }

    /// The concrete kind.
    #[must_use]
    pub const fn kind(&self) -> &CurveKind {
        &self.kind
    }

    /// Not upstream: the same curve by definition, exactly: the same kind and equal
    /// defining data (IEEE `==`, so a NaN refuses). Equal definitions give the same
    /// point and derivatives at every parameter, so this is an identity, not a sample.
    /// Only the B-spline kinds whose definition is their own data (B-spline, line,
    /// ellipse and circle, hyperbola, parabola) are compared; every other kind (curves
    /// on or over other geometry, composites, offsets) answers `false`, which callers
    /// treat as "not known to be the same".
    #[must_use]
    pub fn same_definition(&self, other: &Self) -> bool {
        match (&self.kind, &other.kind) {
            (CurveKind::BSpline(a), CurveKind::BSpline(b)) => a.same_definition(b),
            (CurveKind::Line(a), CurveKind::Line(b)) => a.same_definition(b),
            (CurveKind::Ellipse(a), CurveKind::Ellipse(b)) => a.same_definition(b),
            (CurveKind::Hyperbola(a), CurveKind::Hyperbola(b)) => a.same_definition(b),
            (CurveKind::Parabola(a), CurveKind::Parabola(b)) => a.same_definition(b),
            _ => false,
        }
    }

    /// `GetInsideOut` of a curve derived from `SmBSplineCurve`: only lines and conic
    /// circles and ellipses have the bit; every other kind is `false`.
    #[must_use]
    pub fn inside_out_bit(&self) -> bool {
        match &self.kind {
            CurveKind::Line(l) => l.inside_out(),
            CurveKind::Ellipse(e) => e.inside_out(),
            _ => false,
        }
    }

    /// Not upstream: points whose convex hull holds this curve over `interval`, each with
    /// the error bound of its coordinates: a line's two ends
    /// ([`Line::segment_over`](crate::curve::line::Line::segment_over)), a B-spline's
    /// control points of the knot spans that meet `interval`
    /// ([`BSplineCurve::hull_points_over`]). `None` for the other kinds, whose evaluation
    /// is not their control polygon's, and when no hull is certain.
    #[must_use]
    pub fn hull_points_over(&self, interval: &Extent1d) -> Option<Vec<(Point3, f64)>> {
        match &self.kind {
            CurveKind::Line(l) => l.segment_over(interval).map(Vec::from),
            CurveKind::BSpline(b) => b.hull_points_over(interval),
            _ => None,
        }
    }

    /// Not upstream: the points whose convex hull holds this curve over `interval`, whose
    /// first and last are the curve's points at `interval`'s ends, each with the error bound
    /// of its coordinates: a line's two ends, the control points of the piece over
    /// `interval` of a B-spline or of the B-spline an ellipse, hyperbola or parabola
    /// evaluates ([`BSplineCurve::piece_hull_points`]). `None` for the other kinds and when
    /// no such piece is certain.
    #[must_use]
    pub fn piece_hull_points(&self, interval: &Extent1d) -> Option<Vec<(Point3, f64)>> {
        match &self.kind {
            CurveKind::Line(l) => l.segment_over(interval).map(Vec::from),
            CurveKind::BSpline(b) => b.piece_hull_points(interval),
            CurveKind::Ellipse(e) => e.base().piece_hull_points(interval),
            CurveKind::Hyperbola(h) => h.base().piece_hull_points(interval),
            CurveKind::Parabola(p) => p.base().piece_hull_points(interval),
            _ => None,
        }
    }

    /// The B-spline (base) of the kinds derived from `SmBSplineCurve` (`SM_CAST_PTR`):
    /// the B-spline, line, ellipse or circle, hyperbola and parabola; `None` for the
    /// others.
    #[must_use]
    pub const fn b_spline_base(&self) -> Option<&BSplineCurve> {
        match &self.kind {
            CurveKind::BSpline(b) => Some(b),
            CurveKind::Line(l) => Some(l.base()),
            CurveKind::Ellipse(e) => Some(e.base()),
            CurveKind::Hyperbola(h) => Some(h.base()),
            CurveKind::Parabola(p) => Some(p.base()),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::Composite(_) => None,
        }
    }

    /// Writes the geometry of `edited`, a working copy of this curve that was edited,
    /// back into this curve object, as upstream's in-place edit of the object leaves
    /// it: the owner and the notification identity stay this object's (a plain
    /// `*self = edited` makes it another object, without owner when `edited` is a
    /// clone). The memo is the one of the written geometry.
    pub fn assign_edited(&mut self, edited: Self) {
        self.kind = edited.kind;
        self.memo = edited.memo;
    }

    /// Not upstream: the content digest of this curve ([`crate::geom::content`]): equal
    /// for two curves that evaluate alike bit for bit, whichever objects they are; `None`
    /// for a kind that has no digest yet.
    #[must_use]
    pub fn content_id(&self) -> Option<crate::geom::content::ContentId> {
        crate::geom::content::content_id(self)
    }

    /// Not upstream (#28544): a mark of this curve value's geometry. It stays this
    /// curve's ([`Curve::has_geometry_mark`]) until the geometry is edited through
    /// `&mut` (every edit starts a new memo) or the curve is replaced by another; a clone
    /// carries it. The mark holds the curve's memo, so it is never another curve's.
    #[must_use]
    pub fn geometry_mark(&self) -> GeometryMark {
        GeometryMark(self.memo.share())
    }

    /// Whether `mark` is this curve's [`Curve::geometry_mark`]: no edit since it was taken.
    #[must_use]
    pub fn has_geometry_mark(&self, mark: &GeometryMark) -> bool {
        self.memo.is_shared_with(&mark.0)
    }

    /// The concrete kind, mutable.
    pub fn kind_mut(&mut self) -> &mut CurveKind {
        // an edit makes another curve value: start an empty memo
        self.memo = CurveMemo::new();
        &mut self.kind
    }

    /// The concrete kind, consuming the curve.
    #[must_use]
    pub fn into_kind(self) -> CurveKind {
        self.kind
    }

    // ---- type queries ---------------------------------------------------------------

    /// The `SM_TYPE` of the concrete class (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        match &self.kind {
            CurveKind::Composite(_) => COMPOSITE_CURVE_TYPE,
            CurveKind::BSpline(_) => BSplineCurve::TYPE,
            CurveKind::Hermite(_) => HermiteCurve::TYPE,
            CurveKind::Hyperbola(_) => Hyperbola::TYPE,
            CurveKind::Conic(_) => Conic::TYPE,
            CurveKind::Projected(_) => ProjectedCurve::TYPE,
            CurveKind::Iso(_) => IsoCurve::TYPE,
            CurveKind::Offset(_) => OffsetCurve::TYPE,
            CurveKind::CrvInVolume(_) => CrvInVolume::TYPE,
            CurveKind::CrvOnSurf(_) => CrvOnSurf::TYPE,
            CurveKind::TangentField(_) => TangentFieldCurve::TYPE,
            CurveKind::Line(_) => Line::TYPE,
            CurveKind::Ellipse(c) => c.type_code(),
            CurveKind::Parabola(_) => Parabola::TYPE,
        }
    }

    /// `GetTypeString` of the concrete class.
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        match &self.kind {
            CurveKind::Composite(_) => crate::curve::composite_curve::p1::TYPE_STRING,
            CurveKind::BSpline(_) => "SmBSplineCurve_TYPE",
            CurveKind::Hermite(_) => "SmHermiteCurve_TYPE",
            CurveKind::Hyperbola(_) => "SmHyperbola_TYPE",
            CurveKind::Conic(_) => "SmConic_TYPE",
            CurveKind::Projected(_) => "SmProjectedCurve_TYPE",
            CurveKind::Iso(_) => "SmIsoCurve_TYPE",
            CurveKind::Offset(_) => "SmOffsetCurve_TYPE",
            CurveKind::CrvInVolume(_) => "SmCrvInVolume_TYPE",
            CurveKind::CrvOnSurf(_) => "SmCrvOnSurf_TYPE",
            CurveKind::TangentField(_) => crate::curve::tangent_field::TYPE_STRING,
            CurveKind::Line(_) => "SmLine_TYPE",
            CurveKind::Ellipse(c) => c.type_string(),
            CurveKind::Parabola(_) => "SmParabola_TYPE",
        }
    }

    /// `GetClassString` of the concrete class.
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        match &self.kind {
            CurveKind::Composite(_) => crate::curve::composite_curve::p1::CLASS_STRING,
            CurveKind::BSpline(_) => "SmBSplineCurve",
            CurveKind::Hermite(_) => "SmHermiteCurve",
            CurveKind::Hyperbola(_) => "SmHyperbola",
            CurveKind::Conic(_) => "SmConic",
            CurveKind::Projected(_) => "SmProjectedCurve",
            CurveKind::Iso(_) => "SmIsoCurve",
            CurveKind::Offset(_) => "SmOffsetCurve",
            CurveKind::CrvInVolume(_) => "SmCrvInVolume",
            CurveKind::CrvOnSurf(_) => "SmCrvOnSurf",
            CurveKind::TangentField(_) => crate::curve::tangent_field::CLASS_STRING,
            CurveKind::Line(_) => "SmLine",
            CurveKind::Ellipse(c) => c.class_string(),
            CurveKind::Parabola(_) => "SmParabola",
        }
    }

    /// `IsKindOf`: the concrete type or one of its base types.
    #[must_use]
    pub fn is_kind_of(&self, t: i64) -> bool {
        match &self.kind {
            CurveKind::Hyperbola(_) => Hyperbola::is_kind_of(t),
            CurveKind::Line(c) => c.is_kind_of(t),
            CurveKind::Ellipse(c) => c.kind_of(t),
            CurveKind::Parabola(c) => c.is_kind_of(t),
            CurveKind::TangentField(c) => c.is_kind_of(t),
            _ => t == self.type_code() || is_kind_of(t),
        }
    }

    /// `operator==`: same object, or same type and dimension and (per kind) the same
    /// data.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from [`CrvInVolume::approx_eq`] (the volume
    /// comparison).
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }
        match (&self.kind, &other.kind) {
            (CurveKind::BSpline(a), CurveKind::BSpline(b)) => Ok(a.approx_eq(b)),
            (CurveKind::Hermite(a), CurveKind::Hermite(b)) => Ok(a.approx_eq(b)),
            (CurveKind::Hyperbola(a), CurveKind::Hyperbola(b)) => Ok(a.approx_eq(b)),
            (CurveKind::Conic(a), CurveKind::Conic(b)) => Ok(a.approx_eq(b)),
            (CurveKind::Projected(a), CurveKind::Projected(b)) => a.approx_eq(k, b),
            (CurveKind::Iso(a), CurveKind::Iso(b)) => a.approx_eq(k, b),
            (CurveKind::Offset(a), CurveKind::Offset(b)) => a.approx_eq(k, b),
            (CurveKind::CrvInVolume(a), CurveKind::CrvInVolume(b)) => a.approx_eq(k, b),
            (CurveKind::CrvOnSurf(a), CurveKind::CrvOnSurf(b)) => a.approx_eq(k, b),
            (CurveKind::TangentField(a), CurveKind::TangentField(b)) => a.approx_eq(k, b),
            (CurveKind::Line(a), CurveKind::Line(b)) => Ok(a.approx_eq(b)),
            (CurveKind::Ellipse(a), CurveKind::Ellipse(b)) => {
                Ok(a.type_code() == b.type_code() && a.approx_eq(b))
            }
            (CurveKind::Parabola(a), CurveKind::Parabola(b)) => Ok(a.approx_eq(b)),
            (CurveKind::Composite(a), CurveKind::Composite(b)) => a.approx_eq(k, b),
            // GetType() differs
            _ => Ok(false),
        }
    }

    // ---- simple queries -------------------------------------------------------------

    /// Image-space dimension (`GetDim`, `m_lDim`).
    #[must_use]
    pub fn dim(&self) -> u64 {
        match &self.kind {
            CurveKind::Composite(c) => c.dim(),
            CurveKind::BSpline(c) => c.dim(),
            CurveKind::Hermite(c) => c.dim(),
            CurveKind::Hyperbola(c) => c.base().dim(),
            CurveKind::Ellipse(c) => c.base().dim(),
            CurveKind::Conic(c) => c.dim(),
            CurveKind::Projected(c) => c.dim(),
            CurveKind::Iso(c) => c.dim(),
            CurveKind::Offset(c) => c.dim(),
            CurveKind::CrvInVolume(c) => c.dim(),
            CurveKind::CrvOnSurf(c) => c.dim(),
            CurveKind::TangentField(c) => c.base().dim(),
            CurveKind::Line(c) => c.dim(),
            CurveKind::Parabola(c) => c.dim(),
        }
    }

    /// The degree (`GetDegree`; `3` for a Hermite curve, the base default).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a B-spline without NURB.
    pub fn degree(&self) -> Result<usize> {
        match &self.kind {
            CurveKind::BSpline(c) => c.degree(),
            CurveKind::Hyperbola(c) => c.base().degree(),
            CurveKind::Ellipse(c) => Ok(c.degree()),
            CurveKind::Parabola(c) => c.base().degree(),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::Composite(_) => Ok(3),
            CurveKind::Line(c) => Ok(c.degree()),
        }
    }

    /// Control points (`GetNumberControlPoints`; base default `0`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a B-spline without NURB.
    pub fn number_control_points(&self) -> Result<usize> {
        match &self.kind {
            CurveKind::BSpline(c) => c.number_control_points(),
            CurveKind::Hyperbola(c) => c.base().number_control_points(),
            CurveKind::Ellipse(c) => c.base().number_control_points(),
            CurveKind::Parabola(c) => c.base().number_control_points(),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::Composite(_) => Ok(0),
            CurveKind::Line(c) => c.base_with_nurb()?.number_control_points(),
        }
    }

    /// The natural interval (`GetNaturalInterval`).
    #[must_use]
    pub fn natural_interval(&self) -> Extent1d {
        match &self.kind {
            CurveKind::Composite(c) => c.natural_interval(),
            CurveKind::BSpline(c) => c.natural_interval(),
            CurveKind::Hermite(c) => c.natural_interval(),
            CurveKind::Hyperbola(c) => c.base().natural_interval(),
            CurveKind::Ellipse(c) => c.base().natural_interval(),
            CurveKind::Conic(c) => c.natural_interval(),
            CurveKind::Projected(c) => c.natural_interval(),
            CurveKind::Iso(c) => c.natural_interval(),
            CurveKind::Offset(c) => c.natural_interval(),
            CurveKind::CrvInVolume(c) => c.natural_interval(),
            CurveKind::CrvOnSurf(c) => c.natural_interval(),
            CurveKind::TangentField(c) => c.base().natural_interval(),
            CurveKind::Line(c) => c.natural_interval(),
            CurveKind::Parabola(c) => c.base().natural_interval(),
        }
    }

    /// `IsAnalytic` (base default `FALSE`; `TRUE` for a hyperbola, a parabola or a
    /// line).
    #[must_use]
    pub const fn is_analytic(&self) -> bool {
        match &self.kind {
            CurveKind::Hyperbola(c) => c.is_analytic(),
            CurveKind::Ellipse(c) => c.is_analytic(),
            CurveKind::Line(c) => c.is_analytic(),
            CurveKind::Parabola(c) => c.is_analytic(),
            CurveKind::BSpline(_)
            | CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::Composite(_) => false,
        }
    }

    /// `IsBounded` (base default `TRUE`: B-splines and finite analytic curves; a
    /// hyperbola, a parabola or a line asks its analytic domain).
    #[must_use]
    pub fn is_bounded(&self) -> bool {
        match &self.kind {
            CurveKind::Hyperbola(c) => c.is_bounded(),
            CurveKind::Line(c) => c.is_bounded(),
            CurveKind::Parabola(c) => c.is_bounded(),
            CurveKind::BSpline(_)
            | CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::Ellipse(_)
            | CurveKind::Composite(_) => true,
            CurveKind::Projected(c) => c.is_bounded(),
            CurveKind::CrvInVolume(c) => c.is_bounded(),
            CurveKind::CrvOnSurf(c) => c.is_bounded(),
            CurveKind::TangentField(c) => c.base().is_bounded(),
        }
    }

    /// `IsRational` (base: an error message and `FALSE`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a B-spline without NURB.
    pub fn is_rational(&self) -> Result<bool> {
        match &self.kind {
            CurveKind::BSpline(c) => c.is_rational(),
            CurveKind::Hyperbola(c) => c.base().is_rational(),
            CurveKind::Ellipse(c) => c.base().is_rational(),
            CurveKind::Parabola(c) => c.base().is_rational(),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::Composite(_) => Ok(false),
            CurveKind::Line(c) => c.base_with_nurb()?.is_rational(),
        }
    }

    // ---- owner ----------------------------------------------------------------------

    /// The owning object (`GetOwner`, `m_pOwner`).
    #[must_use]
    pub const fn owner(&self) -> Option<ObjectRef> {
        self.owner
    }

    /// The tolerance of the edge whose shape this curve defines
    /// (`SmTol::GetZoneTol3d(const SmObject*)` on a curve: `GetEdge()->GetTolerance()`),
    /// when a caller holding the edge recorded it on this curve value
    /// ([`Curve::set_owner_zone_tol_3d`]) and the owner has not changed since; `None`
    /// otherwise (the curve's caches then use the system tolerance).
    #[must_use]
    pub fn owner_zone_tol_3d(&self) -> Option<f64> {
        match self.owner_zone_tol_3d {
            Some((recorded, tol)) if recorded == self.owner => Some(tol),
            _ => None,
        }
    }

    /// Records the tolerance of the edge whose shape this curve defines (`None` clears
    /// it), for the caches built over this value (`SmCurve::CacheMakeOrValidate` reads
    /// it through the owner, `SmTol::GetApproxTol3d(&m_crCurve)`). Not upstream: the
    /// port's curves cannot reach their edge, so a caller that holds the edge records
    /// its tolerance on its evaluation copy of the edge's curve
    /// (`Curve::clone_for_evaluation` keeps it; a [`Clone`], a new curve without
    /// owner as upstream's copy, does not). A later owner change
    /// ([`Curve::set_owner`]) makes the record unreadable.
    pub fn set_owner_zone_tol_3d(&mut self, tol: Option<f64>) {
        self.owner_zone_tol_3d = tol.map(|t| (self.owner, t));
    }

    /// Sets the owner and returns the previous one (`SetOwner`), plus the
    /// `SM_NO_CHANGE_OWNER` notification to deliver when the new owner is `None`
    /// or an edge, differs from the old one, and the curve is 3D.
    /// `new_owner_brep` is the new owner edge's B-rep (`SM_NO_GET_BREP`).
    pub fn set_owner(
        &mut self,
        new_owner: Option<ObjectRef>,
        new_owner_brep: Option<ObjectRef>,
    ) -> (Option<ObjectRef>, Option<OwnerChange>) {
        // notify when pNewOwner is NULL or an Edge and curve is 3d - do not report UVTrimCurve changes
        let mut change = None;
        if new_owner.is_none_or(|o| o.type_code == EDGE_TYPE)
            && new_owner != self.owner
            && self.dim() == 3
        {
            change = Some(OwnerChange {
                new_owner,
                new_owner_brep: if new_owner.is_some() {
                    new_owner_brep
                } else {
                    None
                },
                old_owner: self.owner,
            });
        }
        let previous = self.owner;
        self.owner = new_owner;
        (previous, change)
    }

    /// The edge whose shape this curve defines, directly or through owning curves
    /// (generated curves) and edge uses (UV trim curves) (`GetEdge`). `owner_of`
    /// returns the owner of such an intermediate object.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an owner chain longer than 64 links (a cycle;
    /// upstream loops forever).
    pub fn edge(
        &self,
        mut owner_of: impl FnMut(ObjectRef) -> Option<ObjectRef>,
    ) -> Result<Option<ObjectRef>> {
        let mut this_owner = self.owner;
        let mut links = 0usize;

        // when the curve has an owner
        while let Some(o) = this_owner {
            // When curve defines a Edge's shape
            if o.type_code == EDGE_TYPE {
                return Ok(Some(o));
            }
            links += 1;
            if links > 64 {
                return Err(SolidError::InvalidInput {
                    operation: OP_EDGE,
                    reason: "cyclic owner chain",
                });
            }
            // set up for next iter: a GenCurve's owner is a curve, a UVTrimCurve's an edgeuse
            this_owner = if is_curve_class(o.type_code) || o.type_code == EDGEUSE_TYPE {
                owner_of(o)
            } else {
                None
            };
        }
        Ok(None)
    }

    // ---- evaluation -----------------------------------------------------------------

    pub fn charge_query_knots(&self, k: &Kernel) -> Result<()> {
        let Some(work) = k.context.proof_work() else {
            return Ok(());
        };
        let base = match &self.kind {
            CurveKind::BSpline(c) => Some(c),
            CurveKind::Ellipse(c) => Some(c.base()),
            CurveKind::Hyperbola(c) => Some(c.base()),
            CurveKind::Parabola(c) => Some(c.base()),
            CurveKind::Line(c) => Some(c.base()),
            _ => None,
        };
        let cost = base
            .and_then(|c| c.gw_nurb())
            .and_then(|c| u64::try_from(c.knots().len()).ok())
            .and_then(|n| n.checked_mul(2)?.checked_add(8))
            .and_then(|n| n.checked_mul(48)?.checked_add(48));
        if !work.charge(cost) {
            return Err(work.stopped(OP_BASE));
        }
        Ok(())
    }

    pub fn clone_detached_for_optional_proof(
        &self,
        work: &crate::geom::context::ProofWork,
    ) -> Result<Option<Self>> {
        let Some(mut copy) = self.clone_for_optional_proof(work)? else {
            return Ok(None);
        };
        copy.owner = None;
        copy.owner_zone_tol_3d = None;
        Ok(Some(copy))
    }

    // Only optional_proof_view attaches work to a modeling Kernel. The real
    // Boolean Kernel and ordinary cache snapshots keep this attachment absent.
    pub fn charge_query_evaluation(&self, k: &Kernel, order: usize, nonzero: bool) -> Result<()> {
        let Some(work) = k.context.proof_work() else {
            return Ok(());
        };
        if let CurveKind::Line(_) = &self.kind {
            let cost = u64::try_from(order)
                .ok()
                .and_then(|n| n.checked_add(1))
                .and_then(|n| n.checked_mul(50))
                .and_then(|n| n.checked_add(25));
            if order <= 3 && work.charge(cost) {
                return Ok(());
            }
            work.disable();
            return Err(work.stopped(OP_EVAL));
        }
        let base = match &self.kind {
            CurveKind::BSpline(c) => Some(c),
            CurveKind::Ellipse(c) => Some(c.base()),
            CurveKind::Hyperbola(c) => Some(c.base()),
            CurveKind::Parabola(c) => Some(c.base()),
            _ => None,
        };
        let Some(base) = base else {
            work.disable();
            return Err(work.stopped(OP_EVAL));
        };
        base.charge_query_native(k, order, nonzero, OP_EVAL)
    }

    // Point's actual native family differs from Evaluate(order=0). Analytic
    // Line keeps its existing fixed fee; unsupported query kinds stay unknown.
    pub fn charge_query_point(&self, k: &Kernel) -> Result<()> {
        let Some(work) = k.context.proof_work() else {
            return Ok(());
        };
        if let CurveKind::Line(_) = &self.kind {
            return self.charge_query_evaluation(k, 0, false);
        }
        let base = match &self.kind {
            CurveKind::BSpline(c) => Some(c),
            CurveKind::Ellipse(c) => Some(c.base()),
            CurveKind::Hyperbola(c) => Some(c.base()),
            CurveKind::Parabola(c) => Some(c.base()),
            _ => None,
        };
        let Some(base) = base else {
            work.disable();
            return Err(work.stopped(OP_EVAL));
        };
        base.charge_query_point(k, OP_EVAL)
    }

    /// `STEPInversion` (base: `SM_ERR`), without point classification.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for kinds without the inversion.
    pub fn step_inversion(&self, k: &Kernel, point: Point3) -> Result<f64> {
        match &self.kind {
            CurveKind::Hyperbola(c) => c.step_inversion(point, false).map(|(t, _)| t),
            CurveKind::Ellipse(c) => Ok(c.step_inversion(k, point, false, 0.0).0),
            CurveKind::Parabola(c) => Ok(c.step_inversion(point, false).0),
            CurveKind::Line(c) => Ok(c.step_inversion(point).0),
            CurveKind::BSpline(_)
            | CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::Composite(_) => Err(base_err(BaseCurveMethod::StepInversion)),
        }
    }

    /// Not upstream (#22596): this curve's geometry set back to `kind`, a copy of its kind from
    /// before a temporary move away, in place of the move back
    /// ([`crate::topology::brep::p5::transform_temporarily`]): the owner and identity stay, the
    /// memo empties as a transform empties it.
    pub fn restore_kind(&mut self, kind: CurveKind) {
        self.memo = CurveMemo::new();
        self.kind = kind;
    }

    /// Whether [`Curve::transform`] is this kind's own edit of its own data: a line, a conic
    /// section or a B-spline. `false` for a kind with no transform (the base `SM_ERR`: Hermite,
    /// conic, iso, offset) and for a kind that moves through other geometry it holds (a
    /// composite's pieces, a projection's or a curve on a surface's surface, a volume's), whose
    /// move is that geometry's to refuse. Read by a caller that must know before it moves a
    /// copy whether the move is the curve's alone (#27205).
    #[must_use]
    pub fn transforms_by_itself(&self) -> bool {
        match &self.kind {
            CurveKind::BSpline(_)
            | CurveKind::Hyperbola(_)
            | CurveKind::Ellipse(_)
            | CurveKind::Parabola(_)
            | CurveKind::Line(_) => true,
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::Composite(_)
            | CurveKind::Projected(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_) => false,
        }
    }

    /// A B-spline curve reparametrised linearly onto `ivl` (every point of it kept);
    /// `false`, the curve unchanged, for any other kind.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineCurve::reparam_to`].
    pub fn reparam_bspline_to(&mut self, ivl: &Extent1d) -> Result<bool> {
        let CurveKind::BSpline(c) = &mut self.kind else {
            return Ok(false);
        };
        self.memo = CurveMemo::new();
        c.reparam_to(ivl)?;
        Ok(true)
    }

    /// Canonical optional output/comparison work; reads lengths, never scans data.
    pub fn source_domain_observation_work(&self) -> Option<usize> {
        let base = match self.kind() {
            CurveKind::BSpline(c) => c,
            CurveKind::Line(c) => c.base(),
            CurveKind::Ellipse(c) => c.base(),
            _ => return None,
        };
        // At most two actual knot-write comparisons per knot; twelve u64
        // words cover the three tagged ranges and copy/status output state.
        base.gw_nurb().map_or(Some(12 * 8), |n| {
            n.knots()
                .len()
                .checked_mul(2)
                .and_then(|n| n.checked_add(12 * 8))
        })
    }
}

/// `SmCurve::Notify`: drops the curve's object cache before an edit and on
/// destruction, then passes the notification to `SmAObject::Notify`.
///
/// # Errors
///
/// Those of `SmCacheMgr::DeleteObjectsCache` and `SmAObject::Notify`.
pub fn notify<T>(
    caches: &mut CacheStore<T>,
    object: &mut AObject,
    attributes: &mut AttributeStore,
    context: Option<&mut Context>,
    operation: NotifyOperation,
    this: ObjectRef,
    data1: Option<ObjectRef>,
    data2: Option<ObjectRef>,
    data3: Option<ObjectRef>,
) -> Result<()> {
    match operation {
        NotifyOperation::PreEdit | NotifyOperation::Destruction => {
            // delete the object cache
            a_object::delete_objects_cache(caches, object)?;
        }
        // SM_NO_UNKNOWN only prints a message; every other event has nothing to do here
        _ => {}
    }

    // Propagate notification up hierarchy
    a_object::notify(attributes, context, operation, this, data1, data2, data3)
}

/// [`ParameterDomains`] of the curve solvers: upstream's solution object is the
/// `SmCurve*` a curve tree's cache owns (`SmTree::GetOwnerObject`), whose
/// `GetNaturalInterval` `IdenticalSolutions` reads. A handle the tree names as its
/// owner object resolves to the curve the solver decomposes with that tree; any
/// other handle answers for itself.
pub struct TreeCurves<'a, O> {
    pub trees: [Option<&'a Tree<O>>; 2],
    pub curves: [Option<&'a Curve>; 2],
}

impl<O: SolutionObject> ParameterDomains<O> for TreeCurves<'_, O> {
    fn natural_interval(&self, curve: &O) -> Option<Extent1d> {
        curve.natural_interval().or_else(|| {
            self.trees
                .iter()
                .zip(&self.curves)
                .find_map(|(tree, c)| {
                    let owner = tree.as_ref()?.owner_object().ok()??;
                    (owner == *curve).then_some(*c).flatten()
                })
                .map(Curve::natural_interval)
        })
    }
}

/// Not upstream: the content digest ([`crate::geom::content`]): the kind. The owner, the
/// tolerance recorded from it (a copy has neither) and the notification identity say which
/// object the curve is and who owns it, not what it is; a digest of a neighbourhood writes
/// the owner's tolerance itself. The cache memo is a cache. Kinds that hold surfaces, volumes or other curves with state of their own
/// have no digest yet.
impl crate::geom::content::Content for Curve {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            kind,
            owner: _,
            notify_identity: _,
            memo: _,
            owner_zone_tol_3d: _,
        } = self;
        match kind {
            CurveKind::BSpline(c) => {
                d.tag(1);
                c.content(d)
            }
            CurveKind::Line(c) => {
                d.tag(2);
                c.content(d)
            }
            CurveKind::Ellipse(c) => {
                d.tag(3);
                c.content(d)
            }
            CurveKind::Hermite(_)
            | CurveKind::Hyperbola(_)
            | CurveKind::Parabola(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::Conic(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::Composite(_) => None,
        }
    }
}
