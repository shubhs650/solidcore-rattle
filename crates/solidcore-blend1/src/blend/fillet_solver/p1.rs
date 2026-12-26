// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p1` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::edge_support::FanParameter;
use crate::blend::fillet_classification::{FilletClassObject, LegacyClassificationObjects};
use crate::blend::fillet_custom_solver::{InitialValues, JacobianLoad, OffsetSurface, SurfaceId};
use crate::blend::fillet_geom::p1::BoundaryTrimmingType;
use crate::blend::fillet_geom::p1::FilletGeom;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletGeomType;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::blend::fillet_intersector::HandlingAlgorithmType;
use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_standard_solver::p1::CircularCrossSectionFsg;
use crate::blend::fillet_standard_solver::p1::LinearCrossSectionFsg;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::error::blend::{BaseSolverMethod, BlendFailure, SolverFailure};
use crate::error::{ignore_status, ignored, EntityRef, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::matrix::Matrix;
use crate::geom::object::OBJECT_TYPE;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::point_class::{ClassObject, PointClassType};
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQ, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::cone::Cone;
use crate::surface::offset_surface::{closed_turn, SS_UNKNOWN};
use crate::surface::sphere::Sphere;
use crate::surface::surface::p1::evaluate_1st_derivatives;
use crate::surface::surface::p2::drop_vectors;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::torus::Torus;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::face::p2 as face_p2;
use crate::topology::{edge, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, VertexId};
use crate::topology::{vertex, VertexuseId};

pub const OP: &str = "blend::fillet_solver::p1";

/// `SmFilletSolver_TYPE` (`TOPO_BASE_TYPE + 37`).
pub const FILLET_SOLVER_TYPE: i64 = 16037;

/// `static int cbiLinear` of `SetupOffsetExtension`: never changed, so the linear
/// extension branch is never taken.
pub const CBI_LINEAR: i32 = 0;

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Upstream `if (call != SM_SUCCESS) return SM_ERR;` after loading the equations: any
/// failure becomes `SM_ERR`, as [`SolverFailure::JacobianNotLoaded`] caused by the
/// failure; [`SolidError::Unported`] and [`SolidError::InvalidInput`] (a path that is
/// undefined upstream, not a status) pass through.
pub fn as_sm_err(e: SolidError, op: &'static str) -> SolidError {
    match e {
        // a certificate's work budget spent: never flattened into a status
        e if e.is_not_certified() => e,
        SolidError::Unported { .. }
        | SolidError::Cancelled { .. }
        | SolidError::OutOfFuel { .. }
        | SolidError::InvalidInput { .. }
        | SolidError::PortInvariant { .. } => e,
        _ => Failure::new(op, BlendFailure::Solver(SolverFailure::JacobianNotLoaded))
            .caused_by(e)
            .into_error(),
    }
}

// ---- small types ----------------------------------------------------------------------

/// `SmFilStatus` (`SmFilletGeom.h`) is unit `blend.fillet_geom_p1`'s
/// [`FilStatus`] (one type per class): the
/// processing status of a solver and of fillet geometries, vertices and edges.
pub(crate) use crate::blend::fillet_geom::p1::FilStatus;

/// `SmFilletSurfaceGeneratorType`; the original kinds keep their upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FilletSurfaceGeneratorType {
    /// `SM_FSG_UNKNOWN`.
    Unknown = 0,
    /// `SM_FSG_LINEAR`.
    Linear = 1,
    /// `SM_FSG_CIRCULAR`.
    Circular = 2,
    /// `SM_FSG_BLEND_CURVE`.
    BlendCurve = 3,
    /// A tangent conic between two independently offset rails.
    Conic = 4,
}

/// A fillet surface generator (`SmFilletSurfaceGenerator` and its derived classes):
/// the cross-section shape of the fillet surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FilletSurfaceGenerator {
    /// `SmFilletSurfaceGenerator` itself.
    Base,
    /// `SmLinearCrossSectionFSG`: a ruled surface (the generator has no members:
    /// [`LinearCrossSectionFsg`] of `blend.fillet_standard_solver_p1`).
    Linear,
    /// A tangent conic between two independently offset rails.
    Conic,
    /// `SmCircularCrossSectionFSG` (its members and `CreateSurfaceFromCurves`:
    /// [`CircularCrossSectionFsg`] of `blend.fillet_standard_solver_p1`).
    Circular(CircularCrossSectionFsg),
    /// `SmEiffelTowerCrossSectionFSG` (unit `blend.fillet_custom_solver`).
    EiffelTower,
    /// The fork's `SmGnSectionFSG` (tangency-labs/smlib@11ea2d9; [`GnSectionFsg`]), of
    /// type `SM_FSG_BLEND_CURVE`: every blend-curve request is built by it.
    /// `SmBlendCurveCrossSectionFSG` is retired with its flag (WR-685, #2273).
    GnSection(GnSectionFsg),
}

impl FilletSurfaceGenerator {
    /// `SmCircularCrossSectionFSG(bApproximateArcs, dTolPercentRadius, bMirror,
    /// bComplement)`.
    #[must_use]
    pub const fn circular(
        approximate_arcs: bool,
        tol_percent_radius: f64,
        mirror: bool,
        complement: bool,
    ) -> Self {
        Self::Circular(CircularCrossSectionFsg {
            approximate_arcs,
            tol_percent_radius,
            mirror,
            complement,
        })
    }

    /// `SmCircularCrossSectionFSG()` with its default arguments (`TRUE, 0.05, FALSE,
    /// FALSE`).
    #[must_use]
    pub const fn circular_default() -> Self {
        Self::circular(true, 0.05, false, false)
    }

    /// `MeetsItsFacesTangentially` (virtual; the fork's, tangency-labs/smlib `8bffb23`):
    /// whether each cross section is tangent, at its ends on the rails, to the faces the
    /// fillet rolls on. The linear section cuts across both faces, an arc about the ball's
    /// centre is square to the faces at each rail unless mirrored about the rails' chord,
    /// and a G^n section takes its end tangents from that arc; the base generator and any
    /// custom one are not known to.
    #[must_use]
    pub const fn meets_its_faces_tangentially(&self) -> bool {
        match self {
            Self::Circular(g) => !g.mirror,
            Self::GnSection(_) | Self::Conic => true,
            Self::Base | Self::Linear | Self::EiffelTower => false,
        }
    }

    /// `GetFilletSurfaceGeneratorType` (virtual).
    #[must_use]
    pub const fn fillet_surface_generator_type(&self) -> FilletSurfaceGeneratorType {
        match self {
            Self::Base | Self::EiffelTower => FilletSurfaceGeneratorType::Unknown,
            Self::Linear => FilletSurfaceGeneratorType::Linear,
            Self::Conic => FilletSurfaceGeneratorType::Conic,
            Self::Circular(_) => FilletSurfaceGeneratorType::Circular,
            Self::GnSection(_) => FilletSurfaceGeneratorType::BlendCurve,
        }
    }

    /// `SmGnSectionFSG::GetThumbweight` (`None` for the other kinds).
    #[must_use]
    pub const fn thumbweight(&self) -> Option<f64> {
        match self {
            Self::GnSection(g) => Some(g.thumbweight),
            _ => None,
        }
    }

    /// `SmGnSectionFSG::GetOrder` (`None` for the other kinds).
    #[must_use]
    pub const fn continuity(&self) -> Option<u32> {
        match self {
            #[allow(clippy::cast_possible_truncation)]
            Self::GnSection(g) => Some(g.order as u32),
            _ => None,
        }
    }

    /// `CreateSurface(rFilletSolver, pCenterLine, pRail1Curve, pRail2Curve,
    /// crFilletPoints, pSurf1, pUV1, pSurf2, pUV2, rpFilletSurface)` (virtual): `SM_ERR`
    /// for the base, else the generator's surface. The solver is read only for its
    /// `GetThisApproxTol3d()` (`approx_tol_3d`) and `GetSolverType()`
    /// (`solver_type`); `center_line` is `None` for `NULL`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for [`FilletSurfaceGenerator::Base`]; those of
    /// `SmEiffelTowerCrossSectionFSG::CreateSurface`,
    /// `SmLinearCrossSectionFSG::CreateSurface` ([`LinearCrossSectionFsg::create_surface`])
    /// and the circular and G^n generators' `CreateSurface`;
    /// [`SolidError::InvalidInput`] for a missing centre line of the circular and
    /// G^n generators (upstream dereferences `NULL`).
    #[allow(clippy::too_many_arguments)]
    pub fn create_surface(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        solver_type: FilletSolverType,
        center_line: Option<&mut BSplineCurve>,
        rail1: &mut BSplineCurve,
        rail2: &mut BSplineCurve,
        points: &[TsectPnt],
        side1: crate::blend::fillet_standard_solver::p1::RailSurface<'_>,
        side2: crate::blend::fillet_standard_solver::p1::RailSurface<'_>,
    ) -> Result<Surface> {
        let no_center = || SolidError::invalid_input(OP, "NULL centre line");
        let surface = match self {
            Self::Base => Err(SolidError::blend_solver(
                OP,
                SolverFailure::GeneratorBuildsNoSurface,
            )),
            Self::EiffelTower => {
                crate::blend::fillet_custom_solver::EiffelTowerCrossSectionFsg::new()
                    .create_surface(k, approx_tol_3d, rail1, rail2, points)
            }
            Self::Conic => Err(SolidError::Unsupported {
                operation: "two-distance fillet",
                reason: "the selected edge does not admit an exact conic blend",
            }),
            // the ruled surface between the rails (SER)
            Self::Linear => LinearCrossSectionFsg.create_surface(rail1, rail2),
            Self::Circular(g) => g.create_surface(
                k,
                approx_tol_3d,
                solver_type,
                center_line.ok_or_else(no_center)?,
                rail1,
                rail2,
            ),
            Self::GnSection(g) => {
                // the uv curves rebuilt on the stations are dropped: a caller that owns
                // them uses `create_surface_replacing_uv` (which also keeps the equal area
                // thumbweight the build resolves; this copy does not)
                let none = |side, uv_curve| {
                    SolidError::blend_solver(
                        OP,
                        SolverFailure::GnSideInputMissing { side, uv_curve },
                    )
                };
                let s1 = side1.surface.ok_or_else(|| none(0, false))?;
                let s2 = side2.surface.ok_or_else(|| none(1, false))?;
                let mut uv1 = side1.uv_curve.ok_or_else(|| none(0, true))?.clone();
                let mut uv2 = side2.uv_curve.ok_or_else(|| none(1, true))?.clone();
                let mut g = *g;
                // (a blend by its definition, 4a10ed8)
                return g.create_surface(
                    k,
                    approx_tol_3d,
                    center_line.ok_or_else(no_center)?,
                    [rail1, rail2],
                    [s1, s2],
                    [&mut uv1, &mut uv2],
                );
            }
        };
        surface.map(Surface::from)
    }

    /// [`FilletSurfaceGenerator::create_surface`] for a caller that owns the rails' uv
    /// curves: the G^n section generator rebuilds them on its stations with the rails,
    /// as the fork's `SmGnSectionFSG::CreateSurface` does through `pUV1`, `pUV2`; every
    /// other generator reads them.
    ///
    /// # Errors
    ///
    /// Those of [`FilletSurfaceGenerator::create_surface`] and
    /// [`GnSectionFsg::create_surface`].
    ///
    /// The G^n section generator keeps what its build resolves (the equal area
    /// thumbweight, the certificate), as the fork's generator object does.
    ///
    /// `ball`: what the circular generator reads off the solver (`None` where the caller
    /// has no such solver); with it a constant
    /// round between NURBS faces is its definition, the rails and uv curves rebuilt on its
    /// stations ([`CircularCrossSectionFsg::definition_surface`], the fork's cc08236).
    /// With it, a round whose centre line or a
    /// rail turns at a knot (a corner of its radius law) is skinned piece by piece between
    /// the turns and the pieces joined there
    /// ([`CircularCrossSectionFsg::piecewise_surface`], the fork's 6eecf04); for a ball
    /// whose radius varies the pieces are returned too, for the solver to keep (the fork's
    /// `AddLawCornerPieces`, 7babe17).
    #[allow(clippy::too_many_arguments)]
    pub fn create_surface_replacing_uv(
        &mut self,
        k: &Kernel,
        approx_tol_3d: f64,
        solver_type: FilletSolverType,
        center_line: Option<&mut BSplineCurve>,
        rail1: &mut BSplineCurve,
        rail2: &mut BSplineCurve,
        points: &[TsectPnt],
        surfaces: [&Surface; 2],
        uv: [&mut BSplineCurve; 2],
        ball: Option<&crate::blend::fillet_standard_solver::p2::CircleBall>,
    ) -> Result<(Surface, Option<crate::blend::law_corners::LawCornerPieces>)> {
        use crate::blend::fillet_standard_solver::p1::RailSurface;
        use crate::blend::fillet_standard_solver::touch_circle::{
            corner_angle, fillet_curve_corners,
        };
        if let Self::GnSection(g) = self {
            let center =
                center_line.ok_or_else(|| SolidError::invalid_input(OP, "NULL centre line"))?;
            return g
                .create_surface(k, approx_tol_3d, center, [rail1, rail2], surfaces, uv)
                .map(|s| (s, None));
        }
        let [uv1, uv2] = uv;
        let mut center_line = center_line;
        if let (Self::Circular(g), Some(ball), Some(center)) =
            (&*self, ball, center_line.as_deref_mut())
        {
            if let Some(s) = g.definition_surface(
                k,
                approx_tol_3d,
                solver_type,
                center,
                [&mut *rail1, &mut *rail2],
                points,
                surfaces,
                [&mut *uv1, &mut *uv2],
                ball,
            )? {
                return Ok((s, None));
            }
            // the fork's `SmGnSectionFSG::CircleSurface` (6eecf04, 5fbffc9): where the
            // centre line or a rail turns, the round skinned piece by piece and joined
            let corners =
                fillet_curve_corners(center, rail1, rail2, corner_angle(ball.ang_tol_rad))?;
            if !corners.is_empty() {
                // (each piece by its definition where it is one, #430)
                let definition = crate::blend::fillet_standard_solver::p2::PieceDefinitionInputs {
                    points,
                    surfaces,
                    uv: [&mut *uv1, &mut *uv2],
                    ball,
                };
                let (s, kept) = g.piecewise_surface(
                    k,
                    approx_tol_3d,
                    solver_type,
                    center,
                    rail1,
                    rail2,
                    &corners,
                    Some(definition),
                )?;
                return Ok((Surface::from(s), kept));
            }
            // Refine a collapsed contact for a radius bound on the extension
            // used to trim a fitted support. At a cusp the first round can be
            // the only fitted support, opposite an analytic wall (#3750).
            if solver_type == FilletSolverType::ConstRadius && !ball.square_to_edge() {
                let has_fitted_support = surfaces.iter().any(|s| {
                    matches!(s.kind(), SurfaceKind::OffsetSurface(offset)
                        if matches!(offset.base_surface().kind(), SurfaceKind::BSpline(_)))
                });
                if let Some([r, _]) = ball
                    .radii
                    .filter(|[a, b]| has_fitted_support && a == b && *a > approx_tol_3d)
                {
                    return g
                        .create_radius_checked_skin(k, approx_tol_3d, r, center, [rail1, rail2])
                        .map(|skin| (Surface::from(skin), None));
                }
            }
        }
        // (a chamfer between NURBS faces is its definition, the chord: #2486)
        if let (Self::Linear, Some(ball), Some(center)) = (&*self, ball, center_line.as_deref()) {
            if let Some(s) = LinearCrossSectionFsg.definition_surface(
                k,
                approx_tol_3d,
                solver_type,
                center,
                [&mut *rail1, &mut *rail2],
                surfaces,
                [&mut *uv1, &mut *uv2],
                ball,
            )? {
                return Ok((s, None));
            }
            if ball
                .chamfer
                .and_then(
                    crate::surface::procedural_blend::chamfer::ChamferDefinition::station_setbacks,
                )
                .is_some()
            {
                return Err(SolidError::surface(
                    OP,
                    crate::error::surface::SurfaceFailure::NetNotCertified,
                ));
            }
        }
        // (a round square to its edge: the circles in its stations' planes, about the
        // centre line through both rails)
        if let (Self::Circular(g), Some(ball), Some(center)) =
            (&*self, ball, center_line.as_deref_mut())
        {
            if ball.square_to_edge() {
                return g
                    .create_surface_of_sections(k, approx_tol_3d, false, center, rail1, rail2)
                    .map(|s| (Surface::from(s), None));
            }
        }
        let uv = [uv1, uv2];
        let [s1, s2] = surfaces;
        let [uv1, uv2] = uv;
        self.create_surface(
            k,
            approx_tol_3d,
            solver_type,
            center_line,
            rail1,
            rail2,
            points,
            RailSurface {
                surface: Some(s1),
                uv_curve: Some(uv1),
            },
            RailSurface {
                surface: Some(s2),
                uv_curve: Some(uv2),
            },
        )
        .map(|s| (s, None))
    }
}

/// The fillet surface self-intersection handler that steps back and makes a blending
/// surface in the area of a self intersection (`SmMakeSurfaceBlendSIH`). Its
/// `SmoothOutIntersection` is a no-op and `CreateBlends` has no caller upstream.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MakeSurfaceBlendSih {
    /// `m_dStepBackDistFactor`: factor of the fillet radius to step back from an
    /// intersection before making blends between fillet surfaces.
    pub step_back_dist_factor: f64,
}

impl MakeSurfaceBlendSih {
    /// `SmMakeSurfaceBlendSIH(dStepBackDistFactor)`.
    #[must_use]
    pub const fn new(step_back_dist_factor: f64) -> Self {
        Self {
            step_back_dist_factor,
        }
    }

    /// `GetAlgorithmType`: `SM_HA_BLENDING`.
    #[must_use]
    pub const fn algorithm_type(&self) -> HandlingAlgorithmType {
        HandlingAlgorithmType::Blending
    }
}

/// Whether the solver's native executive back pointer is set.
/// The operation passes its one executive explicitly as context.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FilletExecutiveRef;

/// An offset surface owned by a solver, with the identity of the `SmOffsetSurface*`
/// upstream compares.
#[derive(Debug, Clone)]
pub struct OffsetSurfaceSlot {
    /// Equal keys are the same `SmOffsetSurface` object.
    pub key: u64,
    /// The surface.
    pub surface: OffsetSurface,
}

/// The tangent-rollover UV guesses `SmConstantRadiusFS::LoadInitialValues` reads from
/// the rails of the geometry for the surfaces (`SM_FG_TANGENT_ROLLOVER`): taken before
/// `SmFilletGeom::RailEdgeuseIntersect`'s solve, which does not change the
/// pseudo-B-rep they come from.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RolloverGuesses {
    /// Whether the geometry is of type `SM_FG_TANGENT_ROLLOVER`.
    pub tangent_rollover: bool,
    /// Per rail index: `None` without the rail (upstream dereferences `NULL`), else the
    /// other surface's UV of the rail's first `SM_FV_RAIL_X_EDGEUSE` vertex use with a
    /// set intersection point (`Some(None)`: no such vertex use).
    pub rails: [Option<Option<Point2>>; 2],
}

/// `SmFilletSolverOffsetsData`: saved offset surfaces and orientations (roll-over).
#[derive(Debug, Clone)]
pub struct FilletSolverOffsetsData {
    /// `m_pSurfaces`.
    pub surfaces: [Option<OffsetSurfaceSlot>; 2],
    /// `m_dOrientations`.
    pub orientations: [f64; 2],
}

impl Default for FilletSolverOffsetsData {
    /// No surfaces, orientations `1.0`.
    fn default() -> Self {
        Self {
            surfaces: [None, None],
            orientations: [1.0, 1.0],
        }
    }
}

// ---- the solver ------------------------------------------------------------------------

/// A sharp edge a rail rolled onto: its support is the edge's pipe, over the fan the parameter
/// `fan` runs along.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RolledEdge {
    /// The edge.
    pub edge: EdgeId,
    /// The parameter of the support that runs over the fan between the edge's faces.
    pub fan: FanParameter,
}

/// Not upstream (tangency-labs/solidcraft#21940): how [`FilletSolver`]'s rail ends' feet on a
/// closed base are named before the trace (`c1_collect_points`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum RailEndNames {
    /// On their edge use's trim curve's side of the seam where some lie across it and some do
    /// not: the ball's contact crosses the seam between the rail's ends.
    #[default]
    TrimCurveSide,
    /// On the base of rail `rail` (0 or 1), in its natural domain: the rails never cross its
    /// seam, which ends short of them (a closed blend's Join whose side seam ends inside the
    /// band, `FilletCorner::seam_short_of_rails`); the other base as [`Self::TrimCurveSide`].
    InDomain {
        /// The rail whose base's seam ends short of the rails.
        rail: usize,
    },
}

/// Not upstream (solidcore-native, #18411): how a solver's whole-length rollover
/// ([`FilletSolver::rolled_faces`]) is accepted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RolloverProof {
    /// Proposed before the trace from the ball's sections: each rolled rail is proved on the
    /// face beyond after the trace, as trimmed, or the blend is refused.
    #[default]
    AfterTrace,
    /// Decided in closed form
    /// ([`crate::blend::fillet_tangent_rollover::tangent_rollover_supports`]) for the blend's
    /// only round, or for a round no other round's edge meets, at its edge or on a face it may
    /// roll off or onto, rolling onto planes or cylinders parallel to its edge only: not proved
    /// again.
    ClosedForm,
}

/// Not upstream (solidcore-native, #15767): how a base surface that closes on itself in a
/// direction bounds a plane solve ([`FilletSolver::seam_domain`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SeamDomain {
    /// Over its natural domain extended past its ends (`SetupOffsetExtension`), as upstream.
    #[default]
    Extended,
    /// Over its natural interval in each direction in which it closes ([`seam_periods`]),
    /// wrapping across its seam: a root just past the seam is found on the same surface, where
    /// the extension past the seam is no longer the closed surface.
    Wrapped,
}

/// Not upstream (solidcore-native, #15767): each parameter direction, `(u, v)`, in which
/// `surface` closes on itself over its natural domain, with its natural interval there: the
/// directions `IsPeriodic` finds periodic, the test [`FilletSolver::setup_offset_extension`]
/// extends a periodic direction by. `None` in a direction that does not close, and where the
/// test fails (the solve is then bounded there as before). Wrapping a direction only widens
/// where a solve looks for its root: the root it returns is a point of the surface wherever it
/// is found, and is judged as such by its caller.
///
/// # Errors
///
/// [`SolidError::Unported`], a cancellation and a not-certified result from the evaluations.
pub fn seam_periods(k: &Kernel, surface: &Surface) -> Result<[Option<Extent1d>; 2]> {
    let natural = surface.natural_uv_domain_with_nurb(k)?;
    let mut out = [None, None];
    for (slot, (dir, interval)) in out.iter_mut().zip([
        (SurfParamType::U, natural.u_interval()),
        (SurfParamType::V, natural.v_interval()),
    ]) {
        let periodic = match surface.is_periodic(k, &natural, dir) {
            Ok(periodic) => periodic,
            Err(e)
                if matches!(
                    e,
                    SolidError::Unported { .. }
                        | SolidError::Cancelled { .. }
                        | SolidError::OutOfFuel { .. }
                ) || e.is_not_certified() =>
            {
                return Err(e);
            }
            Err(_) => false,
        };
        if periodic && interval.max() > interval.min() {
            *slot = Some(interval);
        }
    }
    Ok(out)
}

/// Not upstream: the name of the point `uv` of `surface` nearest `near`. A surface that
/// closes on itself in a direction ([`seam_periods`]) names each of its points once per
/// period there; a solve that continues from `near` across the seam (a trace along an edge
/// use, a section solved from its parameters) needs the name on `near`'s side of the seam,
/// not the one the surface's own interval gives. `uv` is moved by whole periods only, so it
/// stays the same point of the surface. Not along a direction that collapses at `near` (a
/// sphere's pole): there `near`'s parameter is an arbitrary label, not a side of the seam,
/// and the name nearest it could lie a quarter period outside the domain; a predicate that
/// cannot evaluate reads as collapsed, and `uv` keeps its name.
///
/// # Errors
///
/// Those of [`seam_periods`], and an unported or cancelled singularity test.
pub fn period_name_nearest(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    near: Point2,
) -> Result<Point2> {
    let sing = match surface.is_singularity(k, near, EFF_ZERO, false) {
        Ok(sing) => sing,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => crate::surface::surface::p5::Singularity {
            singular: true,
            direction: SurfParamType::Neither,
        },
    };
    let collapsed = |dir: SurfParamType| {
        sing.direction == dir
            || (sing.singular
                && matches!(sing.direction, SurfParamType::Neither | SurfParamType::Both))
    };
    let mut named = uv;
    let periods = seam_periods(k, surface)?;
    for (period, (value, near, dir)) in periods.iter().zip([
        (&mut named.x, near.x, SurfParamType::U),
        (&mut named.y, near.y, SurfParamType::V),
    ]) {
        if let Some(interval) = period {
            if !collapsed(dir) {
                let length = interval.length();
                *value += length * ((near - *value) / length).round();
            }
        }
    }
    Ok(named)
}

/// Not upstream (solidcore-native, #15767): the solve parameters `index` and `index + 1`,
/// `surface`'s `u` and `v`, over its natural interval and wrapping there, in each direction in
/// which it closes on itself ([`seam_periods`]); the others as they were. A parameter the solve
/// does not have is left alone.
///
/// # Errors
///
/// Those of [`seam_periods`].
pub fn wrap_closed_directions(
    k: &Kernel,
    surface: &Surface,
    intervals: &mut ExtentNd,
    periodicities: &mut [bool],
    index: usize,
) -> Result<()> {
    for (i, period) in (index..).zip(seam_periods(k, surface)?) {
        let Some(interval) = period else {
            continue;
        };
        if let (Some(slot), Some(periodic)) = (intervals.get_mut(i), periodicities.get_mut(i)) {
            *slot = interval;
            *periodic = true;
        }
    }
    Ok(())
}

/// An `SmBoolean` query whose failed evaluation upstream returns the status, read as
/// `TRUE` (`SER` inside a boolean function); [`SolidError::Unported`] propagates.
pub fn bool_status(r: Result<bool>) -> Result<bool> {
    match r {
        Ok(v) => Ok(v),
        Err(e)
            if matches!(
                e,
                SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }
            ) || e.is_not_certified() =>
        {
            Err(e)
        }
        Err(_) => Ok(true),
    }
}

/// [`bool_status`] for `IsSingularity`: a failure reads as singular, direction
/// unknown (the V branch).
pub fn singularity_status(
    r: Result<crate::surface::surface::p5::Singularity>,
) -> Result<crate::surface::surface::p5::Singularity> {
    match r {
        Ok(v) => Ok(v),
        Err(e)
            if matches!(
                e,
                SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }
            ) || e.is_not_certified() =>
        {
            Err(e)
        }
        Err(_) => Ok(crate::surface::surface::p5::Singularity {
            singular: true,
            direction: SurfParamType::Neither,
        }),
    }
}

pub fn vertex_of_edgeuse(b: &Brep, e: EdgeuseId) -> Result<Option<VertexId>> {
    let vu = eu::vertexuse(b, e)?.ok_or_else(|| invalid("edge use without vertex use"))?;
    vertexuse::vertex(b, vu)
}

/// `pOffSurf->Copy(ctx, pSurf)`: `None` for no surface; a failed copy is returned (upstream
/// ignores it and leaves `pSurf` `NULL`; the fork passes it on, WR-661). The copy shares the base surface
/// (the solvers' offsets do not own theirs), so it keeps the base identity.
pub fn copy_offset_surface(k: &Kernel, s: Option<&OffsetSurfaceSlot>) -> Result<Option<OffsetSurface>> {
    let Some(slot) = s else {
        return Ok(None);
    };
    // fork 66b02de passes this on (SER)
    Ok(Some(OffsetSurface {
        surface: slot.surface.surface.copy(k)?,
        base_id: slot.surface.base_id,
    }))
}

/// `Evaluate1stDerivatives(uv, TRUE, TRUE, ..)` of an offset surface (the inherited
/// `SmSurface` body over `SmOffsetSurface::Evaluate`); an extension of the base it
/// makes is kept, as upstream's `const` evaluators do.
pub fn offset_evaluate_1st(
    k: &Kernel,
    s: &mut OffsetSurface,
    uv: Point2,
) -> Result<(Point3, Vec3, Vec3)> {
    s.surface
        .with_evaluator(|e| evaluate_1st_derivatives(k, e, uv, Side::Left, Side::Left))
}

/// `EvaluateNormal(uv, TRUE, TRUE, ..)` of an offset surface
/// (`SmOffsetSurface::EvaluateNormal`), keeping an extension it makes.
pub fn offset_evaluate_normal(k: &Kernel, s: &mut OffsetSurface, uv: Point2) -> Result<Vec3> {
    s.surface
        .evaluate_normal_extending(k, uv, Side::Left, Side::Left)
}

pub fn x_at(x: &[f64], i: usize) -> Result<f64> {
    x.get(i)
        .copied()
        .ok_or_else(|| invalid("crX index out of range"))
}

pub fn set_f(f: &mut [f64], i: usize, v: f64) -> Result<()> {
    let slot = f
        .get_mut(i)
        .ok_or_else(|| invalid("rF index out of range"))?;
    *slot = v;
    Ok(())
}

pub fn f_at(f: &[f64], i: usize) -> Result<f64> {
    f.get(i)
        .copied()
        .ok_or_else(|| invalid("rF index out of range"))
}

pub fn set_j(j: &mut Matrix, r: usize, c: usize, v: f64) -> Result<()> {
    j.set_at(r, c, v)
        .map_err(|_| invalid("Jacobian index out of range"))
}

/// Zeroes the Jacobian and the matching `rF` rows, or all of `rF` without a Jacobian.
pub fn zero_outputs(f: &mut [f64], jacobian: Option<&mut Matrix>) -> Result<()> {
    if let Some(j) = jacobian {
        for ll in 0..j.num_rows() {
            for mm in 0..j.num_columns() {
                set_j(j, ll, mm, 0.0)?;
            }
            set_f(f, ll, 0.0)?;
        }
    } else {
        for v in f.iter_mut() {
            *v = 0.0;
        }
    }
    Ok(())
}

/// `EvaluatePoint` of a base surface with `SmBSplineSurface` out-of-bounds evaluation
/// temporarily enabled (`SmTemporaryChangeValue` on `GetOutOfBoundsEnabled` of
/// `SM_CAST_PTR(SmBSplineSurface, ..)`: B-splines, planes and surfaces of revolution;
/// only the `SmBSplineSurface` member changes, not a revolution's generator).
pub fn evaluate_point_out_of_bounds(k: &Kernel, base: &Surface, uv: Point2) -> Result<Point3> {
    // the flag is set on the surface itself upstream: evaluate an exact copy
    let mut s = base.clone_for_evaluation()?;
    match s.kind_mut() {
        SurfaceKind::BSpline(b) => *b.out_of_bounds_enabled_mut() = true,
        SurfaceKind::ProceduralBlend(pb) => {
            let b = pb.net_mut();
            *b.out_of_bounds_enabled_mut() = true;
        }
        SurfaceKind::BallPatch(bp) => {
            let b = bp.net_mut();
            *b.out_of_bounds_enabled_mut() = true;
        }
        SurfaceKind::Plane(p) => *p.out_of_bounds_enabled_mut() = true,
        SurfaceKind::SurfOfRevolution(r) => *r.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::SurfOfExtrusion(r) => *r.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::Cone(c) => *c.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::Sphere(c) => *c.base.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::Torus(c) => *c.base.base_mut().out_of_bounds_enabled_mut() = true,
        // an SmOffsetSurface is not an SmBSplineSurface either
        SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::SrfInVolume(_)
        | SurfaceKind::OffsetSurface(_) => {}
    }
    s.evaluate_point(k, uv)
}

/// `SmFilletSolver::ComputeUVVectors(rTsectPnt)`: each surface's UV tangent of the
/// curve tangent (`smsurf_DropVectors` on the surface's first derivatives).
///
/// # Errors
///
/// Those of `smsurf_DropVectors` (the first surface's result is kept when the second
/// fails, as upstream).
pub fn compute_uv_vectors(tsect: &mut TsectPnt) -> Result<()> {
    for j in 0..2 {
        let pv = tsect
            .surface_pv
            .get(j)
            .ok_or_else(|| invalid("surface index out of range"))?;
        let du = pv[1][0];
        let dv = pv[0][1];
        let v = match along_the_only_partial(du, dv, tsect.curve_pv[1]) {
            Some(v) => v,
            None => drop_vectors(du, dv, &[tsect.curve_pv[1]])?
                .first()
                .copied()
                .ok_or_else(|| invalid("short drop result"))?,
        };
        if let Some(uvp) = tsect.uv_curve_pv.get_mut(j) {
            uvp[1] = v;
        }
    }
    Ok(())
}

/// Not upstream (T-7758): the UV tangent of `t` at a point where one of the surface's
/// partials vanishes and the other does not, as on a boundary that collapses to a point (the
/// end of a chamfer that pinches out where its faces meet tangentially, a degenerate corner):
/// there every UV along the collapsed partial is the same 3D point, and `t` moves along the
/// other partial alone. `smsurf_DropVectors` gives the zero vector there (its tangents must
/// both be nonzero), so the trace's finite differences from such a corner step nowhere on
/// that surface, the stepped-off normals stay parallel and the round is not traced. `None`
/// where both partials or neither vanish (`smsurf_DropVectors`'s own cases).
///
/// A partial counts as vanished where it is zero or below `COLLAPSED` of the other: a boundary
/// collapsed only to within its spline's fit (|Sv| ~ 1e-10 against |Su| ~ 1 at the pinched end
/// of a chamfer) reads a rate along it of ~1e10 per unit step, which throws the step off the
/// domain.
fn along_the_only_partial(du: Vec3, dv: Vec3, t: Vec3) -> Option<Vec2> {
    /// The ratio of the partials' lengths below which the shorter one has collapsed.
    const COLLAPSED: f64 = 1.0e-8;
    let (lu, lv) = (du.length_squared(), dv.length_squared());
    let gone = |l: f64, other: f64| l < EFF_ZERO_SQ || l < COLLAPSED * COLLAPSED * other;
    match (gone(lu, lv), gone(lv, lu)) {
        (false, true) => Some(Vec2::new(t.dot(du) / lu, 0.0)),
        (true, false) => Some(Vec2::new(0.0, t.dot(dv) / lv)),
        _ => None,
    }
}

// ---- static helpers --------------------------------------------------------------------

/// `sm_CheckEdgeCurveDomains(pContext, pEdge, pCurve, bExtendBefore, bExtendAfter,
/// sDelCurve)`: when the edge's curve reaches beyond the edge's interval (by more than
/// `SM_EFF_ZERO`) at an end that is not extended, a copy trimmed to the edge interval
/// at those ends. Returns the copy (`TRUE`, `pCurve` the copy) or `None` (`FALSE`,
/// `pCurve` the edge's curve).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge without curve (upstream dereferences
/// `NULL`). The copy's and the trim's statuses are ignored as upstream
/// ([`SolidError::Unported`] still propagates); as the fork does (tangency-labs/smlib
/// 66b02de), a copy that cannot be trimmed is no trimmed curve (`None`), where upstream
/// returned the untrimmed copy.
pub fn check_edge_curve_domains(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    extend_before: bool,
    extend_after: bool,
) -> Result<Option<Curve>> {
    let curve = edge::curve(b, e)?.ok_or_else(|| invalid("edge without curve"))?;
    let edge_ivl = edge::interval(b, e)?;
    let curv_ivl = curve.natural_interval();
    let mut t0 = curv_ivl.min();
    let mut t1 = curv_ivl.max();
    let mut trim = false;
    if !extend_before && curv_ivl.min() < edge_ivl.min() - EFF_ZERO {
        trim = true;
        t0 = edge_ivl.min();
    }
    if !extend_after && curv_ivl.max() > edge_ivl.max() + EFF_ZERO {
        trim = true;
        t1 = edge_ivl.max();
    }
    if trim {
        // a failed copy is NULL, checked next
        if let Some(mut copy) = ignored(curve.copy(k))? {
            let mut trim_ivl = Extent1d::from_min_max(t0, t1);
            let trimmed = ignored(copy.trim(k, &mut trim_ivl, TrimMode::Notify))?;
            // as the fork's change (66b02de): a copy that could not be trimmed is no
            // trimmed curve
            if trimmed.is_some() {
                return Ok(Some(copy));
            }
        }
    }
    Ok(None)
}

/// The `SmBSplineSurface*` [`test_analytic_surface`] tests: a [`Surface`] (which may
/// hold an `SmCone` / `SmCylinder`), a bare cone, or an `SmSphere` or `SmTorus`, which
/// no [`Surface`] kind holds yet.
#[derive(Debug, Clone, Copy)]
pub enum AnalyticTestSurface<'a> {
    /// A surface of one of the [`Surface`] kinds.
    Surface(&'a Surface),
    /// A cone or cylinder (`SmCone_TYPE` / `SmCylinder_TYPE`).
    Cone(&'a Cone),
    /// A sphere.
    Sphere(&'a Sphere),
    /// A torus.
    Torus(&'a Torus),
}

/// `sm_TestAnalyticSurface(pSurface)`: a plane by type (`GetType()`), a cone or
/// cylinder (`IsKindOf(SmCone_TYPE)`), or a surface that is planar (`IsPlanar()`,
/// tolerance `SM_EFF_ZERO`) or a canonical cone (`SmCone::IsNurbSurfaceCone`).
///
/// # Errors
///
/// Those of `IsPlanar` and of the cone test (`SmCone::IsNurbSurfaceCone`);
/// `InvalidInput` for a surface kind that is not an
/// `SmBSplineSurface` (a plane is accepted by type before).
pub fn test_analytic_surface(k: &Kernel, surface: AnalyticTestSurface<'_>) -> Result<bool> {
    use crate::surface::surface::p2::{CONE_TYPE, PLANE_TYPE};
    let type_code = match surface {
        AnalyticTestSurface::Surface(s) => s.type_code(),
        AnalyticTestSurface::Cone(c) => c.type_code(),
        AnalyticTestSurface::Sphere(s) => s.type_code(),
        AnalyticTestSurface::Torus(t) => t.type_code(),
    };
    // return TRUE when surface type is Plane or Cone
    if type_code == PLANE_TYPE {
        return Ok(true);
    }
    let kind_of_cone = match surface {
        AnalyticTestSurface::Surface(s) => s.is_kind_of(CONE_TYPE)?,
        AnalyticTestSurface::Cone(c) => c.is_kind_of(CONE_TYPE)?,
        AnalyticTestSurface::Sphere(s) => s.is_kind_of(CONE_TYPE)?,
        AnalyticTestSurface::Torus(t) => t.is_kind_of(CONE_TYPE)?,
    };
    if kind_of_cone {
        return Ok(true);
    }

    // test NurbSurface to see if its a canonical Plane (SmSurface::IsPlanar: cones,
    // cylinders, spheres and tori inherit it and the SmBSplineSurface bounding box,
    // which is that of their SmSurfOfRevolution base)
    let planar = match surface {
        AnalyticTestSurface::Surface(s) => s.is_planar(k, EFF_ZERO)?,
        AnalyticTestSurface::Cone(c) => Surface::from(c.rev().clone()).is_planar(k, EFF_ZERO)?,
        AnalyticTestSurface::Sphere(s) => Surface::from(s.base().clone()).is_planar(k, EFF_ZERO)?,
        AnalyticTestSurface::Torus(t) => Surface::from(t.base.clone()).is_planar(k, EFF_ZERO)?,
    };
    if planar.is_planar {
        return Ok(true);
    }
    // test NurbSurface to see if its a canonical cone (the SmBSplineSurface part of the
    // surface, default dToleranceScale = 1)
    let bss = match surface {
        AnalyticTestSurface::Surface(s) => match s.kind_with_nurb(k)? {
            SurfaceKind::BSpline(b) => b,
            SurfaceKind::Plane(p) => p.base(),
            SurfaceKind::SurfOfRevolution(r) => r.base(),
            SurfaceKind::SurfOfExtrusion(r) => r.base(),
            SurfaceKind::Cone(c) => c.rev().base(),
            SurfaceKind::Sphere(s) => s.base().base(),
            SurfaceKind::Torus(s) => s.base().base(),
            // (the fork's SmProceduralBlend is an SmBSplineSurface: its net, its corner
            // points the definition's, below)
            SurfaceKind::ProceduralBlend(pb) => pb.net(),
            // (the fork's SmBallPatch is an SmBSplineSurface too: its net)
            SurfaceKind::BallPatch(pb) => pb.net(),
            // not an SmBSplineSurface: upstream's parameter type excludes these
            _ => {
                return Err(SolidError::InvalidInput {
                    operation: "blend::fillet_solver::test_analytic_surface",
                    reason: "surface is not an SmBSplineSurface",
                })
            }
        },
        AnalyticTestSurface::Cone(c) => c.rev().base(),
        AnalyticTestSurface::Sphere(s) => s.base().base(),
        AnalyticTestSurface::Torus(t) => t.base().base(),
    };
    let this = match surface {
        AnalyticTestSurface::Surface(s) if matches!(s.kind(), SurfaceKind::ProceduralBlend(_)) => {
            Some(s)
        }
        _ => None,
    };
    Ok(Cone::is_nurb_surface_cone_on(k, bss, 1.0, this)?.is_some())
}

/// `SE(pEU->EvaluateBinormal(dParameter, FALSE, rPnt, rBinVec, NULL, &rFaceuseNormal))`
/// into outputs the caller default-constructed (`SM_UNDEF_DOUBLE` components): the
/// point, binormal and face use normal. A failing status is ignored, and the outputs
/// are then what upstream leaves in them: all undefined when the edge use is not in a
/// loop (that check fails before the outputs are initialised); otherwise the point and
/// the normal zeroed and the binormal undefined (they are assigned only on success).
///
/// # Errors
///
/// [`SolidError::Unported`]; `NotFound` and `InvalidInput` (a dangling id or a `NULL`
/// upstream dereferences) also propagate.
fn binormal_status_ignored(
    k: &Kernel,
    b: &mut Brep,
    edge_use: EdgeuseId,
    parameter: f64,
) -> Result<(Point3, Vec3, Vec3)> {
    let undefined = Vec3::new(UNDEF_DOUBLE, UNDEF_DOUBLE, UNDEF_DOUBLE);
    let zero = Vec3::new(0.0, 0.0, 0.0);
    let in_loop = eu::is_loop_edgeuse(b, edge_use)?;
    let options = BinormalOptions::default();
    match evaluate_binormal(k, b, edge_use, parameter, false, &options) {
        Ok(r) => Ok((r.point, r.binormal, r.face_normal)),
        Err(e)
            if e.is_unported_or_cancelled()
                || matches!(
                    e,
                    SolidError::NotFound { .. }
                        | SolidError::InvalidInput { .. }
                        | SolidError::PortInvariant { .. }
                ) =>
        {
            Err(e)
        }
        Err(_) if !in_loop => Ok((undefined, undefined, undefined)),
        Err(_) => Ok((zero, undefined, zero)),
    }
}

/// `sm_TestManifoldTangentRollover(pE, rbOppositeNormals, dTangencyTolRad,
/// iDebugLevel)`: whether the faces at the edge are tangent (the second edge use's
/// binormal is within `tangency_tol_rad` of perpendicular to the first face use
/// normal), and whether their face use normals oppose. Returns `(tangent,
/// opposite_normals)`.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] where upstream dereferences `NULL` (an edge without
/// primary edge use, an edge use without face use, radial or mate); the binormal
/// evaluation's [`SolidError::Unported`], `NotFound` and `InvalidInput` (its status
/// is otherwise ignored, see `binormal_status_ignored`).
pub fn test_manifold_tangent_rollover(
    k: &Kernel,
    b: &mut Brep,
    e: EdgeId,
    tangency_tol_rad: f64,
) -> Result<(bool, bool)> {
    k.work_counters.add_tangent_rollover_test();
    let test_param = edge::interval(b, e)?.evaluate(0.34);
    test_manifold_tangent_rollover_at(k, b, e, test_param, tangency_tol_rad)
}

/// Test support tangency at the rail's actual crossing of the edge.
///
/// # Errors
/// As [`test_manifold_tangent_rollover`].
pub fn test_manifold_tangent_rollover_at(
    k: &Kernel,
    b: &mut Brep,
    e: EdgeId,
    test_param: f64,
    tangency_tol_rad: f64,
) -> Result<(bool, bool)> {
    let edge_use = eu::primary_edgeuse(b, e)?.ok_or_else(|| invalid("edge without edge use"))?;
    // SE(EvaluateBinormal(dTestParam, FALSE, sPnt, sBinVec, NULL, &sFaceuseNormal))
    let (_pnt, _bin_vec, mut faceuse_normal) = binormal_status_ignored(k, b, edge_use, test_param)?;
    let fu = eu::faceuse(b, edge_use)?.ok_or_else(|| invalid("edge use without face use"))?;
    if eu::faceuse_orientation(b, fu)? == OrientType::Opposite {
        faceuse_normal = -faceuse_normal;
    }
    let radial = eu::radial(b, edge_use)?.ok_or_else(|| invalid("edge use without radial"))?;
    let other_eu = eu::mate(b, radial)?.ok_or_else(|| invalid("radial edge use without mate"))?;
    // SE(EvaluateBinormal(dTestParam, FALSE, sPnt2, sBinVec2, NULL, &sFaceuseNormal2))
    let (_pnt2, bin_vec2, mut faceuse_normal2) =
        binormal_status_ignored(k, b, other_eu, test_param)?;
    let fu2 = eu::faceuse(b, other_eu)?.ok_or_else(|| invalid("edge use without face use"))?;
    if eu::faceuse_orientation(b, fu2)? == OrientType::Opposite {
        faceuse_normal2 = -faceuse_normal2;
    }
    let opposite_normals = faceuse_normal.dot(faceuse_normal2) < 0.0;

    // Test tangency. Note, we're comparing vectors that would be perpendicular when
    // the Faces are tangent.
    let dot_limit = det::cos(PI / 2.0 - tangency_tol_rad); // [B683]
    if bin_vec2.dot(faceuse_normal).abs() > dot_limit {
        return Ok((false, opposite_normals));
    }
    Ok((true, opposite_normals))
}

/// `sm_TestSideEdgeConvexity(pSideEdge, bIsTangentialSideEdge)`: whether a radial
/// sector of the side edge is convex: for each edge use (the mate of one whose shell
/// lies in the B-rep's infinite region), `IsConvexRadialSector(10, step_off)`, stepping
/// off for a tangential side edge; true at the first convex one.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge use without shell or mate (upstream
/// dereferences `NULL`); those of `IsConvexRadialSector`.
pub fn test_side_edge_convexity(
    k: &Kernel,
    b: &mut Brep,
    side_edge: EdgeId,
    is_tangential: bool,
) -> Result<bool> {
    let eus = edge::edgeuses(b, side_edge, None, None)?;
    for eu0 in eus {
        let mut eu_id = eu0;
        let shell = eu::shell(b, eu_id)?.ok_or_else(|| invalid("edge use without shell"))?;
        // pShell->GetBrep()->GetInfiniteRegion(): the shell's B-rep is `b`
        let infinite_reg = b.infinite_region();
        if b.shell(shell)?.region == infinite_reg {
            eu_id = eu::mate(b, eu_id)?.ok_or_else(|| invalid("edge use without mate"))?;
        }

        let step_off = is_tangential;
        if crate::topology::edgeuse::p2::is_convex_radial_sector(k, b, eu_id, 10, step_off, 0.0)? {
            return Ok(true);
        }
    } // end for each Edgeuse

    Ok(false)
}

/// `sm_FindNextGoodInterval(pCC, lStartSearch, rbFound, rlFoundIndex)`: the first
/// interval from `start` whose interior is on a face or an edge.
#[must_use]
pub fn find_next_good_interval<O: ClassObject + 'static>(
    cc: &CurveClassification<O>,
    start: usize,
) -> Option<usize> {
    cc.intervals()
        .iter()
        .enumerate()
        .skip(start)
        .find(|(_, ivl)| {
            let pc = ivl.mid.point_class();
            pc == PointClassType::Face || pc == PointClassType::Edge
        })
        .map(|(i, _)| i)
}

/// `sm_TrimRail(pRail, crTrimInterval)`: trims the rail's 3D curve and the UV trim
/// curves of its primary edge use and of the mate (`SmEdgeuse::GetUVTrimCurve`, which
/// reads the mate's curve when the edge use holds none), each to the interval the
/// previous trim may have snapped.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a rail without primary edge use or mate (upstream
/// dereferences `NULL`); `SM_ERR_NULL_POINTER` for a curve that is not an
/// `SmBSplineCurve` or a missing UV curve (`NER`); those of the trims.
pub fn trim_rail(k: &Kernel, b: &mut Brep, rail: EdgeId, trim_interval: &Extent1d) -> Result<()> {
    const OP_T: &str = "blend::fillet_solver::p1::trim_rail";
    let prim = eu::primary_edgeuse(b, rail)?.ok_or_else(|| invalid("rail without edge use"))?;
    let mate = eu::mate(b, prim)?.ok_or_else(|| invalid("rail edge use without mate"))?;
    let is_bspline = edge::curve(b, rail)?.is_some_and(|c| c.is_kind_of(BSplineCurve::TYPE));
    if !is_bspline {
        return Err(SolidError::blend_null_defect(
            OP_T,
            "the rail has no B-spline curve: the kernel builds each rail's curve as a \
             B-spline",
        ));
    }
    let (uv, uv_owner) = eu::uv_trim_curve(b, prim)?;
    let uv_owner = uv_owner.filter(|_| uv.is_some()).ok_or_else(|| {
        SolidError::blend_null_defect(
            OP_T,
            "the rail's edge use has no uv trim curve: the kernel builds each rail \
                 with the uv curve on its face",
        )
    })?;
    let (orig, orig_owner) = eu::uv_trim_curve(b, mate)?;
    let orig_owner = orig_owner.filter(|_| orig.is_some()).ok_or_else(|| {
        SolidError::blend_null_defect(
            OP_T,
            "the rail's mate edge use has no uv trim curve: the kernel builds each \
                 rail with the uv curve on its mate's surface",
        )
    })?;
    let mut trim = *trim_interval;
    // `SmBSplineCurve::Trim` reads `SmTol::GetZoneTol3d(this)`: for a curve owned by an
    // edge, or by an edge use of an edge (the UV trim curves), that is the edge's
    // tolerance (`SM_USE_OLDTOL`), not the system zone tolerance the owner-less
    // `Curve::trim` reads from its kernel. All three curves belong to the rail, so
    // they trim with a kernel whose zone tolerance is the rail's tolerance.
    let mut tk = Kernel::new(&crate::kernel::KernelOptions {
        tolerances: crate::kernel::Tolerances {
            zone_tol_3d: edge::tolerance(b, rail)?,
            ..k.tolerances
        },
        ..crate::kernel::KernelOptions::default()
    });
    // the caller's seed carries over; the caller's `context` (marks, notify
    // callbacks owned by boxed trait objects) cannot be cloned and nothing on the trim
    // path reads it
    tk.seed = k.seed;
    tk.cancel.clone_from(&k.cancel);
    b.edge_mut(rail)?
        .curve
        .as_mut()
        .ok_or_else(|| {
            SolidError::blend_null_defect(
                OP_T,
                "the rail's curve is gone after it was checked to be a B-spline: nothing \
                 between the check and the trim removes it",
            )
        })?
        .trim(&tk, &mut trim, TrimMode::Notify)?;
    b.edgeuse_mut(uv_owner)?
        .uv_trim_curve
        .as_mut()
        .ok_or_else(|| {
            SolidError::blend_null_defect(
                OP_T,
                "the rail edge use's uv trim curve is gone after it was read: the rail's \
                 trim removes no uv curve",
            )
        })?
        .trim(&tk, &mut trim, TrimMode::Notify)?;
    b.edgeuse_mut(orig_owner)?
        .uv_trim_curve
        .as_mut()
        .ok_or_else(|| {
            SolidError::blend_null_defect(
                OP_T,
                "the mate edge use's uv trim curve is gone after it was read: the trims \
                 before it remove no uv curve",
            )
        })?
        .trim(&tk, &mut trim, TrimMode::Notify)?;
    Ok(())
}
pub(crate) use crate::blend::ids::FilletSolverType;
