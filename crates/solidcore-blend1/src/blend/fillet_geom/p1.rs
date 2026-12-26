// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Fillet geometry, part 1: the fillet vertex use, fillet vertex, fillet edge use,
//! fillet edge, fillet geometry and pseudo B-rep records with their accessors, and the
//! static helpers of `SmFilletGeom.cpp` (surface point drops, two-point surface/surface
//! intersection, seam handling, end-point/tangent interpolation, capping, rail/B-rep
//! edge matching, fillet-surface boundary repair).
//!
//! Upstream: `source/SMLib/inc/SmFilletGeom.h`, `source/SMLib/src/SmFilletGeom.cpp`.
//!
//! | Rust                                            | Upstream                                   |
//! |-------------------------------------------------|--------------------------------------------|
//! | [`FilletErrorType`], [`FilletCornerType`], [`FilStatus`], [`FilletVertexType`], [`BoundaryTrimmingType`], [`FilletEdgeType`], [`FilletGeomType`] | the enums of `SmFilletGeom.h` |
//! | [`FilletBrep`]                                  | `SmFilletBrep` (`SmFilletBrep()` CO-PORTED from `blend.fillet_geom_p6`; `~SmFilletBrep` is `Drop`) |
//! | [`FilletBrep::add_edge`], [`FilletBrep::remove_edge`] | `SmFilletBrep::AddEdge`, `RemoveEdge`  |
//! | [`CornerLookup`]                                | a vertex's / edge's `GetFilletCorner()` dereferenced (the executive's `m_vFilletCorners`, or the running corner's `this`) and the executive's `m_vExtendedSurfacesMap` |
//! | [`FilletVertexuse`], [`FilletVertexuse::new`]   | `SmFilletVertexuse` members, `SmFilletVertexuse()` (`~SmFilletVertexuse` is `Drop`) |
//! | [`FilletVertexuse::tsect_pnt`], [`FilletVertexuse::tsect_pnt_mut`], [`FilletVertexuse::uv_point`], [`FilletVertexuse::set_uv_point`], [`FilletVertexuse::set_tsect_pnt`] | `GetTsectPnt`, `GetUVPoint`, `SetUVPoint`, `SetTsectPnt` |
//! | [`FilletBrep::set_vertexuse_property`]          | `SmFilletVertexuse::SetProperty`           |
//! | [`fillet_vertexuse_is_kind_of`], [`FILLET_VERTEXUSE_TYPE`], [`FILLET_VERTEXUSE_CLASS_STRING`], [`FILLET_VERTEXUSE_TYPE_STRING`] | `SmFilletVertexuse::IsKindOf`, `GetType`, `GetClassString`, `GetTypeString` |
//! | [`FilletVertex`], [`FilletVertex::new`]         | `SmFilletVertex` members, `SmFilletVertex(SmFilletCorner*)` (CO-PORTED from `blend.fillet_geom_p2`) |
//! | [`FilletBrep::delete_fillet_vertex`]            | `SmFilletVertex::~SmFilletVertex`          |
//! | [`FilletVertex::copy_point_class`], [`FilletVertex::mate`], [`FilletVertex::status`], [`FilletVertex::point_classification`], [`FilletVertex::point_classification_mut`], [`FilletVertex::original_t_param`], [`FilletVertex::original_uv`], [`FilletVertex::point_class`], [`FilletVertex::point_class_object`], [`FilletVertex::fillet_corner`], [`FilletVertex::fillet_vertex_type`], [`FilletVertex::is_processed`] | `CopyPointClass`, `GetMate`, `GetStatus`, `GetPointClassification`, `GetOriginalTParam`, `GetOriginalUV`, `GetPointClass`, `GetPointClassObject`, `GetFilletCorner`, `GetFilletVertexType`, `IsProcessed` |
//! | [`FilletBrep::vertex_point`]                    | `SmFilletVertex::GetPoint`                 |
//! | [`FilletVertex::set_mate`], [`FilletVertex::set_status`], [`FilletVertex::set_fillet_corner`], [`FilletVertex::set_fillet_vertex_type`], [`FilletVertex::set_original_t_param`], [`FilletVertex::set_original_uv`], [`FilletVertex::set_point_class`] | `SetMate`, `SetStatus`, `SetFilletCorner`, `SetFilletVertexType`, `SetOriginalTParam`, `SetOriginalUV`, `SetPointClass` |
//! | [`FilletBrep::calc_vert_on_vert`]               | `SmFilletVertex::CalcVertOnVert`           |
//! | [`FilletBrep::calc_cliff_rail_int_edge`]        | `SmFilletVertex::CalcCliffRailIntEdge`     |
//! | [`FilletBrep::update_split_face`]               | `SmFilletVertex::UpdateSplitFace`          |
//! | [`FilletBrep::vertex_fillet_geoms`]             | `SmFilletVertex::GetFilletGeoms`           |
//! | [`FilletBrep::vu_at_rail_end`]                  | `SmFilletVertex::GetVUAtRailEnd`           |
//! | [`fillet_vertex_is_kind_of`], [`FILLET_VERTEX_TYPE`], [`FILLET_VERTEX_CLASS_STRING`], [`FILLET_VERTEX_TYPE_STRING`] | `SmFilletVertex::IsKindOf`, `GetType`, `GetClassString`, `GetTypeString` |
//! | [`FilletEdgeuse`], [`FilletBrep::new_fillet_edgeuse`] | `SmFilletEdgeuse` members, `SmFilletEdgeuse(SmFilletBrep*)` (`~SmFilletEdgeuse` is `Drop`) |
//! | [`FilletEdgeuse::fillet_geom`], [`FilletBrep::set_edgeuse_fillet_geom`], [`FilletBrep::set_edgeuse_fillet_vertexuse`], [`FilletBrep::set_edgeuse_uv_curve`] | `GetFilletGeom`, `SetFilletGeom`, `SetFilletVertexuse`, `SetUVCurve` |
//! | [`fillet_edgeuse_is_kind_of`], [`FILLET_EDGEUSE_TYPE`], [`FILLET_EDGEUSE_CLASS_STRING`], [`FILLET_EDGEUSE_TYPE_STRING`] | `SmFilletEdgeuse::IsKindOf`, `GetType`, `GetClassString`, `GetTypeString` |
//! | [`FilletEdge`], [`FilletBrep::new_fillet_edge`] | `SmFilletEdge` members, `SmFilletEdge(SmFilletBrep*, SmFilletCorner*)` (CO-PORTED from `blend.fillet_geom_p2`) |
//! | [`FilletBrep::delete_fillet_edge`]              | `SmFilletEdge::~SmFilletEdge`              |
//! | [`FilletEdge::curve_class`], [`FilletEdge::fillet_brep_edge`], [`FilletEdge::fillet_brep_edges`], [`FilletEdge::fillet_corner`], [`FilletEdge::fillet_edge_type`], [`FilletEdge::name`], [`FilletEdge::original_edge`], [`FilletEdge::original_face`], [`FilletEdge::split_faces`], [`FilletEdge::status`] | `GetCurveClass`, `GetFilletBrepEdge`, `GetFilletBrepEdges`, `GetFilletCorner`, `GetFilletEdgeType`, `GetName`, `GetOriginalEdge`, `GetOriginalFace`, `GetSplitFaces`, `GetStatus` |
//! | [`FilletBrep::original_uv_curve`]               | `SmFilletEdge::GetOriginalUVCurve`         |
//! | [`FilletEdge::set_curve_class`], [`FilletEdge::set_fillet_edge_type`], [`FilletEdge::set_fillet_corner`], [`FilletEdge::set_original_edge`], [`FilletEdge::set_original_face`], [`FilletEdge::add_split_face`], [`FilletEdge::set_status`] | `SetCurveClass`, `SetFilletEdgeType`, `SetFilletCorner`, `SetOriginalEdge`, `SetOriginalFace`, `AddSplitFace`, `SetStatus` |
//! | [`FilletEdge::clear_fillet_brep_edges`]         | `SmFilletEdge::ClearFilletBrepEdges`       |
//! | [`FilletBrep::find_fillet_brep_edge`]           | `SmFilletEdge::FindFilletBrepEdge`         |
//! | [`fillet_edge_is_kind_of`], [`FILLET_EDGE_TYPE`], [`FILLET_EDGE_CLASS_STRING`], [`FILLET_EDGE_TYPE_STRING`] | `SmFilletEdge::IsKindOf`, `GetType`, `GetClassString`, `GetTypeString` |
//! | [`FilletGeom`], [`FilletGeom::new`]             | `SmFilletGeom` members, `SmFilletGeom(SmFilletSolver*, SmFilletGeomType)` (CO-PORTED from `blend.fillet_geom_p5`) |
//! | [`FilletGeom::add_referenced_fillet_edgeuse`], [`FilletGeom::add_side_fillet_edgeuse`] | `AddReferencedFilletEdgeuse`, `AddSideFilletEdgeuse` |
//! | [`FilletGeom::fillet_geom_type`], [`FilletGeom::fillet_solver`], [`FilletGeom::status`], [`FilletGeom::split_flag`], [`FilletGeom::fillet_edges`], [`FilletGeom::center_line_curve`], [`FilletGeom::center_line_geometry`], [`FilletGeom::fillet_surface`], [`FilletGeom::rail`] | `GetFilletGeomType`, `GetFilletSolver`, `GetStatus`, `GetSplitFlag`, `GetFilletEdges`, `GetCenterLineCurve`, `GetFilletSurface`, `GetRail` |
//! | [`FilletGeom::offset_surface`], [`FilletGeom::set_offset_surface`] | `GetOffsetSurface`, `SetOffsetSurface` |
//! | [`FilletSurfaceOwner`], [`FilletSurfaceStorage`] | the B-rep owning `m_pFilletSurface` once `MakeFaceBrep` transferred it to a face |
//! | [`FilletBrep::rail_vertexuse`]                  | `SmFilletGeom::GetRailVertexuse`           |
//! | [`FilletGeom::set_fillet_surface`], [`FilletGeom::set_fillet_geom_type`], [`FilletGeom::set_rail`] | `SetFilletSurface`, `SetFilletGeomType`, `SetRail` |
//! | [`FilletBrep::trim_geom`]                       | `SmFilletGeom::Trim`                       |
//! | [`evaluate_mate`]                               | `sm_EvaluateMate`                          |
//! | [`surface_drop_point`]                          | `sm_SurfaceDropPoint`                      |
//! | [`two_pnts_intersection`]                       | `sm_TwoPntsIntersection`                   |
//! | [`SurfaceHandle`] (private `CliffHandle` for `CalcCliffRailIntEdge`) | the surface object `SmSolution` names in a surface point solve |
//! | [`find_stepoff_uv`]                             | `sm_FindStepoffUV`                         |
//! | [`classify_face_point`]                         | `sm_ClassifyFacePoint`                     |
//! | [`interpolate_endpts_and_tangents`]             | `sm_InterpolateEndptsAndTangents`          |
//! | [`adjust_uv_on_seam`]                           | `sm_AdjustUVOnSeam`                        |
//! | [`create_cubic_rail_rail_interpolant`]          | `sm_CreateCubicRailRailInterpolant`        |
//! | [`cleanup_noise`], [`clean_up_noise`]           | `sm_CleanupNoise`, `smos_CleanUpNoise` (`SmMath.cpp`, no owning unit) |
//! | [`examine_n_fix_fillet_geoms`], [`examine_n_fix_fillet_geoms_with_solvers`] | `sm_ExamineNFixFilletGeoms` |
//! | [`join_verts_by_capping`]                       | `JoinVertsByCapping`                       |
//! | [`check_seam_out`], [`check_seam_on`]           | `sm_CheckSeamOut`, `sm_CheckSeamOn`        |
//! | [`is_order_correct`]                            | `sm_IsOrderCorrect`                        |
//! | [`set_surface_closure`]                         | `sm_SetSurfaceClosure`                     |
//!
//! Deviations:
//! - **Failures (#15034).** A step that fails here through the kernel's fault (an
//!   object or record the kernel built that is not there, a closest-point solve over a
//!   bounded domain that found nothing, two adjacent fillet surfaces that both need
//!   adjusting) is a [`BlendFailure::Defect`] whose reason (one of the named `const`s at
//!   the end of the file) says why, built where it happens (its origin is that file and
//!   line) and keeping upstream's status for the goldens: `SM_ERR_NULL_POINTER` for a
//!   `NER`, `SM_ERR` otherwise. A surface cache the point drop cannot build keeps the
//!   cache's error as its cause. A search that can find nothing on valid geometry is a
//!   named cause: a fillet surface that does not cross the cliff edge's curve
//!   ([`BlendFailure::CliffSurfaceMissesEdge`]), a fillet edge that matches no edge of the
//!   fillet B-rep ([`BlendFailure::FilletEdgeMatchesNoBrepEdge`]), two rails whose crossing
//!   the local solve did not find ([`BlendFailure::RailCrossingNotConverged`]). A mate's
//!   face whose surface is not of a B-spline class is an unsupported kind
//!   ([`BlendFailure::MateFaceSurfaceNotBSpline`]). The surface drop's miss (upstream's
//!   `SM_ERR` "Unable to drop point") is control flow, not a failure: every caller takes
//!   it as "no curve through these points", so [`surface_drop_point`] and
//!   [`two_pnts_intersection`] answer it with `None`.
//! - **A rail the fillet B-rep splits** (WR-19502, not upstream).
//!   [`FilletBrep::fillet_brep_pieces_along`] finds the edges of the stitched fillet B-rep
//!   that cover a rail end to end where none matches it whole, so that the edge map can
//!   split the rail there.
//! - **Object model.** Upstream's `SmFilletVertexuse`, `SmFilletVertex`,
//!   `SmFilletEdgeuse` and `SmFilletEdge` derive from the topology classes and live in
//!   the pseudo B-rep `SmFilletBrep` (an `SmBrep`). Here [`FilletBrep`] owns a
//!   [`topology::Brep`](crate::topology::Brep) holding the topology records of the pseudo B-rep and keeps the
//!   fillet-specific members in side tables keyed by the topology ids
//!   ([`FilletBrep::fillet_vertex`], ...); every pseudo-B-rep vertex, edge, edge use and
//!   vertex use made by the fillet code has an entry. `m_pEdgeListHead` is
//!   [`FilletBrep::edge_list`]. The `SmFilletGeom` objects referenced from the pseudo
//!   B-rep's edge uses (upstream: owned by the fillet solvers) are stored in the
//!   [`FilletBrep`] as well and addressed by [`FilletGeomId`]. `SmFilletSolver*`,
//!   `SmFilletCorner*` and `SmFilletGeom*` pointers are the opaque [`FilletSolverId`],
//!   [`FilletCornerId`] and [`FilletGeomId`] (identity only, never dereferenced here).
//!   `m_pOrigEdge`, `m_pOrigFace` and `m_apSplitFaces` are ids into the *target*
//!   B-rep, `m_pFilletBrepEdge1/2` ids into the *fillet* B-rep; callers pass those
//!   B-reps explicitly.
//! - **Destructors.** The topology arenas are append-only, so `~SmFilletVertex` and
//!   `~SmFilletEdge` ([`FilletBrep::delete_fillet_vertex`],
//!   [`FilletBrep::delete_fillet_edge`]) unlink the deleted uses from their owners'
//!   lists (`SmTopology::~SmTopology`) and from every fillet geometry's referenced and
//!   side edge uses (not upstream, #16936), drop the fillet side-table entries, and for an
//!   edge drop its curve and remove it from [`FilletBrep::edge_list`]; the unlinked
//!   topology records stay in the arenas, unreferenced. As upstream, a deleted vertex's
//!   edge uses keep their (dangling) vertex use id.
//! - **Constructors.** `SmFilletEdgeuse(SmFilletBrep*)` needs the pseudo B-rep's
//!   infinite region and its first shell (`SmBrep::GetInfiniteRegion`,
//!   `SmBrep::MakeShellVertexTopology`, `SmRegion::GetShells`): `GetShells` is
//!   `topology.shell`'s, with no attribute filter as upstream's default;
//!   `GetInfiniteRegion` is `topology.brep_p1`'s accessor. `SmFilletBrep()` runs
//!   `SmBrep()`, which creates that region: [`FilletBrep::new`] makes it as
//!   `topology.brep_p3`'s constructor does ([`Brep::new_with_infinite_region`]).
//!   It has no kernel, so the rest of `SmBrep()` (the context's zone tolerance and size
//!   settings, and the `SM_NO_CONSTRUCTION` notification) is not applied to the pseudo
//!   B-rep; it keeps `Brep::new`'s tolerance. `MakeShellVertexTopology` is
//!   `topology.brep_p2`'s; the rest of the edge use constructor (the shell-owned edge
//!   use with no fillet geometry) is ported behind them. `SmFilletGeom(pFilletSolver, eType)` copies the
//!   solver's offset surfaces with `SmOffsetSurface::Copy` (the kernel stands for the
//!   solver's creation context; its status is ignored upstream, so a failed copy leaves
//!   `NULL`, and only [`SolidError::Unported`] propagates). That constructor leaves `m_dOrientations` and `m_bCapped`
//!   uninitialised; they start as `0.0` and `false` here.
//! - **Transferred fillet surface.** After `MakeFaceBrep` the surface belongs to a face of
//!   the intermediate fillet B-rep and upstream's `GetFilletSurface()` keeps returning the
//!   pointer. [`FilletGeom::fillet_surface`] / [`FilletGeom::fillet_surface_mut`] take
//!   that B-rep ([`FilletSurfaceOwner`]) and resolve the face's surface in it; callers
//!   that run before any face is made pass `None`, and a transferred surface without
//!   (or with another) owner is refused with `InvalidInput`.
//! - **Trim failures (#483, WR-604).** `trim_geom` returns curve/surface trim and
//!   interval-intersection errors, as the fork does; upstream drops them and installs
//!   unset intersections. Earlier successful edits and parameter snapping remain;
//!   the operation is not transactional.
//! - **The cubic round a rail crossing (solidcore-native, #29150).**
//!   `sm_CreateCubicRailRailInterpolant`'s curve is [`cubic_rail_rail_curve`]: a cubic
//!   whose handles lie on the two tangent lines, the bulge factor of the way to the rails'
//!   crossing, the same from either end. Upstream builds it with degree 2 over a cubic's
//!   knots (one handle is then dropped, by which rail comes first) and scales the handles
//!   by the lengths of the derivative vectors it is given: at one end of a rib's tip the
//!   curve left the face and the corner did not return, at the mirror end it doubled back
//!   and the corner was refused.
//! - **Arguments.** Out-params become return values; `SmContext` arguments are the
//!   [`Kernel`]; `int iDebugLevel` arguments and debug drawing are dropped.
//!   `sm_TwoPntsIntersection` takes the start and end *points* of its `SmVertex`
//!   arguments. The `SmFilletSolver` of `sm_FindStepoffUV` is the co-ported
//!   [`ConstantRadiusAssistedFs`] (its edge uses and `GetThisApproxTol3d`);
//!   [`FilletGeom::new`] and [`FilletGeom::offset_surface`] take the solver base
//!   ([`FilletSolver`]) they copy from or fall back to explicitly.
//!   `SmSurfParamType` closures are [`SurfParamType`]. `sm_IsOrderCorrect` indexes a
//!   slice of [`TsectPnt`] values (upstream: an array of pointers) and fails on an index
//!   out of range.
//!   `sm_ExamineNFixFilletGeoms` takes the two geometries' solvers (upstream:
//!   `GetFilletSolver()`, an opaque id here) as co-ported [`ConstantRadiusAssistedFs`]
//!   values; a geometry whose adjusting path needs a solver it does not have is a
//!   null-pointer error (upstream dereferences it). Upstream's `pAdjustFS` is any
//!   `SmFilletSolver` and only base members are read (`GetSurface(k)`, `m_pSurfaces`);
//!   the signature commits to the one solver kind; it could take the
//!   [`crate::blend::fillet_solver::p1::FilletSolver`] base that every solver of
//!   `blend.fillet_standard_solver_p1` and `blend.fillet_custom_solver` now holds.
//! - **Surface cache flags.** `sm_SurfaceDropPoint` and `sm_FindStepoffUV` temporarily
//!   turn off the surface cache's point test (`m_bPointTestEnabled`) and turn on its
//!   boundary-curve processing around `GlobalPointSolve`, so every solution is kept
//!   unclassified. The port solves with
//!   [`Surface::global_point_solve_point_test_off`] (the same switch for this solve,
//!   so a face-owned surface's solutions are not classified against the trim
//!   boundaries); `m_bProcessBoundaryCurves` defaults to `TRUE`, so its switch changes
//!   nothing. `sm_SurfaceDropPoint`'s
//!   own cache fetch (`smsurf_GetSurfaceCache` + `NER`) is ported: a surface whose
//!   cache cannot be built (its Bezier decomposition fails, as for UB-166's u direction)
//!   returns `SM_ERR_NULL_POINTER` before any solve; the solve then fetches the cache
//!   again (there is no cache manager yet), which costs time, not results.
//! - **Statuses.** Ignored upstream statuses (`Unitize` in
//!   `sm_InterpolateEndptsAndTangents`, `Trim` and `Intersect` in `SmFilletGeom::Trim`)
//!   are ignored here too (`Unitize` of a zero vector yields `(0, 0, 1)`, a failed
//!   interval intersection the "inside out" interval), except that an
//!   [`SolidError::Unported`] is always propagated. Null dereferences upstream
//!   (missing rails, curves, uses) are blend failures with
//!   `SM_ERR_NULL_POINTER`; a point classification object of the wrong kind where
//!   upstream casts blindly is [`SolidError::InvalidInput`].
//! - **Record writes.** `SmVertex::SetPoint` (in `CalcVertOnVert`,
//!   `CalcCliffRailIntEdge`) and `pRail->SetCurve(pIsoCrv, TRUE)` (in
//!   `sm_ExamineNFixFilletGeoms`) notify `SM_NO_CHANGE_GEOMETRY`; the pseudo B-rep has
//!   no notification environment, so the port applies the resets that notification
//!   performs directly: the cached gaps of the vertex's uses, and for the edge the UV
//!   trim curve, drop-curve record and cached edge/face gap of each edge use (its
//!   mate's gap too) and the cached gaps of their vertex uses. The examine routine
//!   then drops the new rail onto the solver's offset surface with its offset distance
//!   at `0` over its `GetNaturalUVDomain`: `SmSurface::DropCurve`
//!   (`intersect.surface_drop_lib_p3`, the general drop on a copy of the offset surface)
//!   then runs; a failed drop skips the rail and a single UV curve becomes the mate
//!   edge use's UV curve through `SetUVCurve` with its defaults.
//! - **Difftest coverage.** The shim builds plain `SmBSplineSurface` / `SmBSplineCurve`
//!   geometry, except for [`evaluate_mate`], which is also compared on a real `SmPlane`
//!   (with and without its NURB) and a canonical `SmSurfOfRevolution` of a line (an
//!   `SmCylinder` / `SmCone` cannot be a [`Surface`] yet: the cone kind's dispatch gap
//!   in `surface.cone_p1`); analytic-kind paths inside the other surface callees are
//!   never compared.
//! - **Tolerance classes.** A `double` handed to an `SmZoneTol3d` / `SmApproxTol3d`
//!   parameter is converted exactly there ([`zone_tol3d`], [`approx_tol3d`]:
//!   `USE_DEFAULT` substitution, then `fabs`): `sm_SurfaceDropPoint` and
//!   `sm_FindStepoffUV` (`GlobalPointSolve`), `sm_ClassifyFacePoint` (the face
//!   tolerance returned as an `SmZoneTol3d`), `JoinVertsByCapping` (`LiftCurve`) and the
//!   examine path (`DropCurve`). `sm_TwoPntsIntersection` hands its tolerance to
//!   `PointBasedSurfaceIntersect` through `SM_CAST_APPROXTOL3D_PTR` (a pointer cast, no
//!   conversion), so it stays raw there.
//! - **Unported callees.** `SmSurface::GlobalCurveIntersect` (in
//!   [`FilletBrep::calc_cliff_rail_int_edge`]) stops at the unwired
//!   `SmSurfaceDropCurve::DoTrace` call of `intersect.surface_drop_lib_p1` (its stub
//!   carries the label `intersect.surface_drop_curve`);
//!   `SmFace::CreateUVTrimCurves` (`topology.face_p3`, reached through the wired
//!   `SmFace::CalculateUVDomainFromUVTrimCurves` of `topology.face_p1`) and the
//!   unported callees of `SmFace::Point3DClassify` (wired to `query::face::p1`) in
//!   `sm_ClassifyFacePoint`;
//!   `SmTemporaryRadiusChange` (`blend.fillet_executive_p2`) inside the wired
//!   `SmFilletSolver::RailRailIntersect` of `sm_CreateCubicRailRailInterpolant` (the
//!   cubic built from its result is ported behind it; the solvers are `SmFilletSolver*`
//!   upstream, here `&mut` [`FilletSolver`]s because its virtual callees may change
//!   them). Every stub replaces only its call.
//! - **Bounds.** `sm_ExamineNFixFilletGeoms` copies at most the smaller control net
//!   row; indices are checked. No input-driven recursion.
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::collections::BTreeMap;

use crate::blend::fillet_classification::FilletClassObject;
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::Curve;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::blend::{BlendFailure, FilletSetUp};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject};
use crate::geom::tol::{approx_tol3d, zone_tol3d, USE_DEFAULT};
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::nurbs::math::CPoint;
use crate::surface::surface::p1::{cache_tolerances, make_surface_cache};
use crate::surface::surface::p2::PointIntersection;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edge::{self as edge_unit, set_interval};
use crate::topology::edgeuse::p1::{self as eu1, face as edgeuse_face, mate, primary_edgeuse};
use crate::topology::edgeuse::p2::{evaluate_binormal_step_off, StepOffOptions};
use crate::topology::face::p1::calculate_uv_domain_from_uv_trim_curves;
use crate::topology::face::p2 as face2;
use crate::topology::vertex::vertexuses;
use crate::topology::vertexuse as vertexuse_unit;
use crate::topology::{
    Brep, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, FaceId, RegionId, ShellId, VertexId,
    VertexuseId, VertexuseOwner,
};

const OP_EVALUATE_MATE: &str = "blend::fillet_geom::p1::evaluate_mate";
const OP_SURFACE_DROP_POINT: &str = "blend::fillet_geom::p1::surface_drop_point";
const OP_TWO_PNTS: &str = "blend::fillet_geom::p1::two_pnts_intersection";
pub const OP_STEPOFF: &str = "blend::fillet_geom::p1::find_stepoff_uv";
const OP_CLASSIFY: &str = "blend::fillet_geom::p1::classify_face_point";
pub const OP_EXAMINE: &str = "blend::fillet_geom::p1::examine_n_fix_fillet_geoms";
const OP_ORDER: &str = "blend::fillet_geom::p1::is_order_correct";
pub const OP_VERTEX: &str = "blend::fillet_geom::p1::FilletBrep::fillet_vertex";
pub const OP_EDGE: &str = "blend::fillet_geom::p1::FilletBrep::fillet_edge";
pub const OP_EDGEUSE: &str = "blend::fillet_geom::p1::FilletBrep::fillet_edgeuse";
pub const OP_VERTEXUSE: &str = "blend::fillet_geom::p1::FilletBrep::fillet_vertexuse";
pub const OP_GEOM: &str = "blend::fillet_geom::p1::FilletBrep::geom";
pub const OP_VERT_ON_VERT: &str = "blend::fillet_geom::p1::FilletBrep::calc_vert_on_vert";
pub const OP_CLIFF: &str = "blend::fillet_geom::p1::FilletBrep::calc_cliff_rail_int_edge";
pub const OP_FIND_EDGE: &str = "blend::fillet_geom::p1::FilletBrep::find_fillet_brep_edge";
pub const OP_RAIL_VU: &str = "blend::fillet_geom::p1::FilletBrep::rail_vertexuse";
pub const OP_TRIM: &str = "blend::fillet_geom::p1::FilletBrep::trim_geom";
pub const OP_OFFSET: &str = "blend::fillet_geom::p1::FilletGeom::offset_surface";
const OP_SET_OFFSET: &str = "blend::fillet_geom::p1::FilletGeom::set_offset_surface";

pub(crate) use crate::blend::ids::{
    FilStatus, FilletCornerType, FilletErrorType, FilletGeomId, FilletVertexType,
};
/// `SM_ERR_BAD_INTERSECTIONS`.
pub(crate) use crate::error::SM_ERR_BAD_INTERSECTIONS;

/// `SM_DEG2RAD`.
fn deg2rad(deg: f64) -> f64 {
    deg * (PI / 180.0)
}

// ---- enums --------------------------------------------------------------------------

/// How a fillet surface is trimmed (`SmBoundaryTrimmingType`); discriminants are the
/// upstream values. `blend.fillet_standard_solver_p1` (PR #168) re-exports it at
/// `blend::fillet_standard_solver::p1::BoundaryTrimmingType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum BoundaryTrimmingType {
    /// `SM_BT_NONE`.
    #[default]
    None = 0,
    /// `SM_BT_MINIMAL`.
    Minimal = 1,
    /// `SM_BT_MAXIMAL`.
    Maximal = 2,
    /// `SM_BT_BEVEL`.
    Bevel = 3,
    /// `SM_BT_BLEND`.
    Blend = 4,
}

/// `SmFilletEdgeType`: what a fillet edge is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FilletEdgeType {
    /// `SM_FE_BLENDING_RAIL`.
    BlendingRail = 0,
    /// `SM_FE_CROSS_SECTION`.
    CrossSection = 1,
    /// `SM_FE_CLIFF_RAIL`.
    CliffRail = 2,
    /// `SM_FE_FILLET_END`.
    FilletEnd = 3,
    /// `SM_FE_FILLET_X_FILLET`.
    FilletXFillet = 4,
    /// `SM_FE_FILLET_X_SIDE_FACE`.
    FilletXSideFace = 5,
    /// `SM_FE_ON_EDGE`.
    OnEdge = 6,
    /// `SM_FE_ON_EXTEND_EDGE`.
    OnExtendEdge = 7,
    /// `SM_FE_PRECOMPUTED`.
    Precomputed = 8,
    /// `SM_FE_RAIL`.
    Rail = 9,
    /// `SM_FE_RAIL_EXTENSION`.
    RailExtension = 10,
    /// `SM_FE_RAIL_RAIL_INTERPOLATION`.
    RailRailInterpolation = 11,
    /// `SM_FE_SETBACK_RAIL`.
    SetbackRail = 12,
    /// `SM_FE_SPLIT_FACE`.
    SplitFace = 13,
    /// `SM_FE_UNKNOWN`.
    #[default]
    Unknown = 14,
}

impl FilletEdgeType {
    /// The type with upstream's enum value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i64) -> Option<Self> {
        Some(match code {
            0 => Self::BlendingRail,
            1 => Self::CrossSection,
            2 => Self::CliffRail,
            3 => Self::FilletEnd,
            4 => Self::FilletXFillet,
            5 => Self::FilletXSideFace,
            6 => Self::OnEdge,
            7 => Self::OnExtendEdge,
            8 => Self::Precomputed,
            9 => Self::Rail,
            10 => Self::RailExtension,
            11 => Self::RailRailInterpolation,
            12 => Self::SetbackRail,
            13 => Self::SplitFace,
            14 => Self::Unknown,
            _ => return None,
        })
    }
}

/// `SmFilletGeomType`: what a fillet geometry is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FilletGeomType {
    /// `SM_FG_DEFAULT`.
    #[default]
    Default = 0,
    /// `SM_FG_BLENDS`.
    Blends = 1,
    /// `SM_FG_CLIFF_ROLLOVER`.
    CliffRollover = 2,
    /// `SM_FG_TANGENT_ROLLOVER`.
    TangentRollover = 3,
    /// `SM_FG_CLIFF_SIDE_PATCH`.
    CliffSidePatch = 4,
    /// `SM_FG_GAP_FILLER`.
    GapFiller = 5,
    /// `SM_FG_CORNER_FILLET`.
    CornerFillet = 6,
}

impl FilletGeomType {
    /// The type with upstream's enum value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i64) -> Option<Self> {
        Some(match code {
            0 => Self::Default,
            1 => Self::Blends,
            2 => Self::CliffRollover,
            3 => Self::TangentRollover,
            4 => Self::CliffSidePatch,
            5 => Self::GapFiller,
            6 => Self::CornerFillet,
            _ => return None,
        })
    }
}

// ---- opaque identities ---------------------------------------------------------------

/// The identity of an `SmFilletSolver*` (unit `blend.fillet_solver_p1`): a back
/// pointer that is never dereferenced here.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct FilletSolverId(pub u32);

/// The identity of an `SmFilletCorner*` (unit `blend.fillet_corner_p1`): a back
/// pointer that is never dereferenced here.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct FilletCornerId(pub u32);

pub const OP_CORNER: &str = "blend::fillet_geom::p1::CornerLookup::corner";

// ---- type codes ----------------------------------------------------------------------

/// `SmFilletEdgeuse_TYPE` (`TOPO_BASE_TYPE + 31`).
pub const FILLET_EDGEUSE_TYPE: i64 = 16031;
/// `SmFilletVertexuse_TYPE` (`TOPO_BASE_TYPE + 32`).
pub const FILLET_VERTEXUSE_TYPE: i64 = 16032;
/// `SmFilletEdge_TYPE` (`TOPO_BASE_TYPE + 33`).
pub const FILLET_EDGE_TYPE: i64 = 16033;
/// `SmFilletVertex_TYPE` (`TOPO_BASE_TYPE + 34`).
pub const FILLET_VERTEX_TYPE: i64 = 16034;
/// `SmFilletGeom_TYPE` (`TOPO_BASE_TYPE + 35`).
pub const FILLET_GEOM_TYPE: i64 = 16035;
/// `SmFilletBrep_TYPE` (`CONT_BASE_TYPE + 94`).
pub const FILLET_BREP_TYPE: i64 = 12094;

/// `SmFilletEdgeuse::GetClassString`.
pub const FILLET_EDGEUSE_CLASS_STRING: &str = "SmFilletEdgeuse";
/// `SmFilletEdgeuse::GetTypeString`.
pub const FILLET_EDGEUSE_TYPE_STRING: &str = "SmFilletEdgeuse_TYPE";
/// `SmFilletVertexuse::GetClassString`.
pub const FILLET_VERTEXUSE_CLASS_STRING: &str = "SmFilletVertexuse";
/// `SmFilletVertexuse::GetTypeString`.
pub const FILLET_VERTEXUSE_TYPE_STRING: &str = "SmFilletVertexuse_TYPE";
/// `SmFilletEdge::GetClassString`.
pub const FILLET_EDGE_CLASS_STRING: &str = "SmFilletEdge";
/// `SmFilletEdge::GetTypeString`.
pub const FILLET_EDGE_TYPE_STRING: &str = "SmFilletEdge_TYPE";
/// `SmFilletVertex::GetClassString`.
pub const FILLET_VERTEX_CLASS_STRING: &str = "SmFilletVertex";
/// `SmFilletVertex::GetTypeString`.
pub const FILLET_VERTEX_TYPE_STRING: &str = "SmFilletVertex_TYPE";

/// `SmFilletVertexuse::IsKindOf`: [`FILLET_VERTEXUSE_TYPE`], then the `SmVertexuse`
/// chain.
#[must_use]
pub const fn fillet_vertexuse_is_kind_of(t: i64) -> bool {
    t == FILLET_VERTEXUSE_TYPE || crate::topology::vertexuse::is_kind_of(t)
}

/// `SmFilletVertex::IsKindOf`: [`FILLET_VERTEX_TYPE`], then the `SmVertex` chain.
#[must_use]
pub const fn fillet_vertex_is_kind_of(t: i64) -> bool {
    t == FILLET_VERTEX_TYPE || crate::topology::vertex::is_kind_of(t)
}

/// `SmFilletEdgeuse::IsKindOf`: [`FILLET_EDGEUSE_TYPE`], then the `SmEdgeuse` chain.
#[must_use]
pub const fn fillet_edgeuse_is_kind_of(t: i64) -> bool {
    t == FILLET_EDGEUSE_TYPE || eu1::is_kind_of(t)
}

/// `SmFilletEdge::IsKindOf`: [`FILLET_EDGE_TYPE`], then the `SmEdge` chain.
#[must_use]
pub const fn fillet_edge_is_kind_of(t: i64) -> bool {
    t == FILLET_EDGE_TYPE || edge_unit::is_kind_of(t)
}

// ---- records -------------------------------------------------------------------------

/// The fillet members of a pseudo-B-rep vertex use (`SmFilletVertexuse`): the UV
/// parameter of the use on the fillet surface and the fillet solver's result.
#[derive(Debug, Clone, PartialEq)]
pub struct FilletVertexuse {
    /// `m_vUVPoint`: the UV parameter on the fillet surface.
    pub uv_point: Point2,
    /// `m_vTsectPnt`: the computed result of the fillet solver.
    pub tsect_pnt: TsectPnt,
}

impl Default for FilletVertexuse {
    fn default() -> Self {
        Self::new()
    }
}

impl FilletVertexuse {
    /// `SmFilletVertexuse()`: both surfaces' UV positions and derivatives of the
    /// intersection point set to `(-SM_BIG_DOUBLE, -SM_BIG_DOUBLE)`; the UV point is
    /// `SmPoint2d()`'s `(SM_UNDEF_DOUBLE, SM_UNDEF_DOUBLE)`.
    #[must_use]
    pub fn new() -> Self {
        let mut tsect_pnt = TsectPnt::new();
        for srf in [SrfIndex::First, SrfIndex::Second] {
            *tsect_pnt.uv_pos_mut(srf) = Point2::new(-BIG_DOUBLE, -BIG_DOUBLE);
            *tsect_pnt.uv_deriv_mut(srf) = Vec2::new(-BIG_DOUBLE, -BIG_DOUBLE);
        }
        Self {
            uv_point: Point2::UNDEF,
            tsect_pnt,
        }
    }

    /// `GetTsectPnt`.
    #[must_use]
    pub const fn tsect_pnt(&self) -> &TsectPnt {
        &self.tsect_pnt
    }

    /// `GetTsectPnt` (the reference upstream returns, for writing).
    pub fn tsect_pnt_mut(&mut self) -> &mut TsectPnt {
        &mut self.tsect_pnt
    }

    /// `GetUVPoint`.
    #[must_use]
    pub const fn uv_point(&self) -> Point2 {
        self.uv_point
    }

    /// `SetUVPoint`.
    pub fn set_uv_point(&mut self, uv_point: Point2) {
        self.uv_point = uv_point;
    }

    /// `SetTsectPnt`.
    pub fn set_tsect_pnt(&mut self, tsect_pnt: &TsectPnt) {
        self.tsect_pnt = tsect_pnt.clone();
    }
}

/// The fillet members of a pseudo-B-rep vertex (`SmFilletVertex`).
#[derive(Debug, Clone, PartialEq)]
pub struct FilletVertex {
    /// `m_eType`.
    pub vertex_type: FilletVertexType,
    /// `m_vPointClass`: the map to the original (target) B-rep.
    pub point_class: PointClassification<EntityRef>,
    /// `m_pMate[2]`: the matching vertices on the other rail curves.
    pub mates: [Option<VertexId>; 2],
    /// `m_eStatus`.
    pub status: FilStatus,
    /// `m_cpCorner`: the corner this vertex belongs to.
    pub corner: Option<FilletCornerId>,
    /// `m_bTangentEnd` (the fork's tangency-labs/smlib@856b54e, WR-600): a rail's tangent
    /// end, where it crosses a tangent seam into the end face.
    pub tangent_end: bool,
    /// Not upstream (#23834): the edge use N the rail's search took past its side edge's far
    /// end, where the end face runs on tangentially into a face H
    /// (`side_edgeuse_across_end_face_run_on`); `None` where it took no such step. The End
    /// sends a rail end on N to the global merge.
    pub end_face_run_on: Option<EdgeuseId>,
    /// Not upstream (#32020): the vertex at the far end of the side edge (or of the last of its
    /// pieces, split by seams) the rail's search found no meeting on, where another End of the
    /// blend stands: the two Ends face each other along that edge. `None` otherwise.
    pub facing_end: Option<VertexId>,
}

impl FilletVertex {
    /// `SmFilletVertex(SmFilletCorner*)` (CO-PORTED from `blend.fillet_geom_p2`): type
    /// unknown, an empty classification with the system zone tolerance
    /// (`SmTol::GetZoneTol3d()`), no mates, unprocessed.
    #[must_use]
    pub fn new(k: &Kernel, corner: Option<FilletCornerId>) -> Self {
        Self {
            vertex_type: FilletVertexType::Unknown,
            point_class: PointClassification::new(zone_tol3d(k, USE_DEFAULT)),
            mates: [None, None],
            status: FilStatus::Unprocessed,
            corner,
            tangent_end: false,
            end_face_run_on: None,
            facing_end: None,
        }
    }

    /// `IsTangentEnd` (the fork's tangency-labs/smlib@856b54e).
    #[must_use]
    pub const fn is_tangent_end(&self) -> bool {
        self.tangent_end
    }

    /// `SetTangentEnd` (the fork's tangency-labs/smlib@856b54e).
    pub fn set_tangent_end(&mut self, tangent_end: bool) {
        self.tangent_end = tangent_end;
    }

    /// Not upstream (#23834): the edge use the rail's search took across an end face's
    /// run-on ([`FilletVertex::end_face_run_on`]).
    #[must_use]
    pub const fn end_face_run_on(&self) -> Option<EdgeuseId> {
        self.end_face_run_on
    }

    /// Not upstream (#23834): records the edge use the rail's search took across an end
    /// face's run-on, or `None`.
    pub fn set_end_face_run_on(&mut self, eu: Option<EdgeuseId>) {
        self.end_face_run_on = eu;
    }

    /// `CopyPointClass`.
    pub fn copy_point_class(&mut self, pc: &PointClassification<EntityRef>) {
        self.point_class = *pc;
    }

    /// `GetMate(lIndex)`; `None` for an index past the two mates (upstream reads out
    /// of bounds).
    #[must_use]
    pub fn mate(&self, index: usize) -> Option<VertexId> {
        self.mates.get(index).copied().flatten()
    }

    /// `GetStatus`.
    #[must_use]
    pub const fn status(&self) -> FilStatus {
        self.status
    }

    /// `GetPointClassification`.
    #[must_use]
    pub const fn point_classification(&self) -> &PointClassification<EntityRef> {
        &self.point_class
    }

    /// `GetPointClassification` (the reference upstream returns, for writing).
    pub fn point_classification_mut(&mut self) -> &mut PointClassification<EntityRef> {
        &mut self.point_class
    }

    /// `GetOriginalTParam`.
    #[must_use]
    pub const fn original_t_param(&self) -> f64 {
        self.point_class.t_param()
    }

    /// `GetOriginalUV`.
    #[must_use]
    pub const fn original_uv(&self) -> Point2 {
        self.point_class.uv_param()
    }

    /// `GetPointClass`.
    #[must_use]
    pub const fn point_class(&self) -> PointClassType {
        self.point_class.point_class()
    }

    /// `GetPointClassObject`: the target B-rep object the classification maps to.
    #[must_use]
    pub const fn point_class_object(&self) -> Option<EntityRef> {
        self.point_class.object()
    }

    /// `GetFilletCorner`.
    #[must_use]
    pub const fn fillet_corner(&self) -> Option<FilletCornerId> {
        self.corner
    }

    /// `GetFilletVertexType`.
    #[must_use]
    pub const fn fillet_vertex_type(&self) -> FilletVertexType {
        self.vertex_type
    }

    /// `IsProcessed`.
    #[must_use]
    pub fn is_processed(&self) -> bool {
        self.status == FilStatus::Processed
    }

    /// `SetMate(lIndex, pMate)`; an index past the two mates is ignored (upstream
    /// writes out of bounds).
    pub fn set_mate(&mut self, index: usize, mate: Option<VertexId>) {
        if let Some(slot) = self.mates.get_mut(index) {
            *slot = mate;
        }
    }

    /// `SetStatus`.
    pub fn set_status(&mut self, status: FilStatus) {
        self.status = status;
    }

    /// `SetFilletCorner`.
    pub fn set_fillet_corner(&mut self, corner: Option<FilletCornerId>) {
        self.corner = corner;
    }

    /// `SetFilletVertexType`.
    pub fn set_fillet_vertex_type(&mut self, vertex_type: FilletVertexType) {
        self.vertex_type = vertex_type;
    }

    /// `SetOriginalTParam` (`SetTParam(dT)` without snapping).
    pub fn set_original_t_param(&mut self, t: f64) {
        self.point_class.set_t_param(t, false);
    }

    /// `SetOriginalUV`.
    pub fn set_original_uv(&mut self, uv: Point2) {
        self.point_class.set_uv_param(uv);
    }

    /// `SetPointClass`.
    pub fn set_point_class(&mut self, point_class: PointClassType, object: Option<EntityRef>) {
        self.point_class.set_class_object(point_class, object);
    }
}

/// The fillet members of a pseudo-B-rep edge use (`SmFilletEdgeuse`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FilletEdgeuse {
    /// `m_pFilletGeom`: the fillet geometry owning this use.
    pub fillet_geom: Option<FilletGeomId>,
}

impl FilletEdgeuse {
    /// `GetFilletGeom`.
    #[must_use]
    pub const fn fillet_geom(&self) -> Option<FilletGeomId> {
        self.fillet_geom
    }
}

/// The fillet members of a pseudo-B-rep edge (`SmFilletEdge`).
#[derive(Debug, Clone, PartialEq)]
pub struct FilletEdge {
    /// `m_eType`.
    pub edge_type: FilletEdgeType,
    /// `m_dDeviation`: deviation of the curve.
    pub deviation: f64,
    /// `m_pOrigEdge`: the target B-rep edge this curve is on.
    pub orig_edge: Option<EdgeId>,
    /// `m_pOrigFace`: the target B-rep face this curve attaches to.
    pub orig_face: Option<FaceId>,
    /// `m_apSplitFaces`: the new target B-rep faces when `orig_face` was split by this
    /// edge.
    pub split_faces: Vec<FaceId>,
    /// `m_pCurveClass`: the classification of the rail.
    pub curve_class: Option<CurveClassification<FilletClassObject>>,
    /// `m_cpCorner`: the fillet corner that made this edge.
    pub corner: Option<FilletCornerId>,
    /// `m_eStatus`.
    pub status: FilStatus,
    /// `m_pFilletBrepEdge1`: the fillet B-rep edge matching this edge geometrically.
    pub fillet_brep_edge1: Option<EdgeId>,
    /// `m_pFilletBrepEdge2`: a second fillet B-rep edge, when this edge was split.
    pub fillet_brep_edge2: Option<EdgeId>,
}

impl FilletEdge {
    /// The members `SmFilletEdge(SmFilletBrep*, SmFilletCorner*)` initialises
    /// (CO-PORTED from `blend.fillet_geom_p2`); the constructor itself is
    /// [`FilletBrep::new_fillet_edge`].
    #[must_use]
    pub const fn with_corner(corner: Option<FilletCornerId>) -> Self {
        Self {
            edge_type: FilletEdgeType::Unknown,
            deviation: 0.0,
            orig_edge: None,
            orig_face: None,
            split_faces: Vec::new(),
            curve_class: None,
            corner,
            status: FilStatus::Unprocessed,
            fillet_brep_edge1: None,
            fillet_brep_edge2: None,
        }
    }

    /// `GetCurveClass`.
    #[must_use]
    pub const fn curve_class(&self) -> Option<&CurveClassification<FilletClassObject>> {
        self.curve_class.as_ref()
    }

    /// `GetFilletBrepEdge`.
    #[must_use]
    pub const fn fillet_brep_edge(&self) -> Option<EdgeId> {
        self.fillet_brep_edge1
    }

    /// `GetFilletBrepEdges`: the non-null fillet B-rep edges, first then second.
    #[must_use]
    pub fn fillet_brep_edges(&self) -> Vec<EdgeId> {
        let mut edges = Vec::new();
        if let Some(e) = self.fillet_brep_edge1 {
            edges.push(e);
        }
        if let Some(e) = self.fillet_brep_edge2 {
            edges.push(e);
        }
        edges
    }

    /// `GetFilletCorner`.
    #[must_use]
    pub const fn fillet_corner(&self) -> Option<FilletCornerId> {
        self.corner
    }

    /// `GetFilletEdgeType`.
    #[must_use]
    pub const fn fillet_edge_type(&self) -> FilletEdgeType {
        self.edge_type
    }

    /// `GetName`: the type's name, or `None` for the types `GetName` leaves the buffer
    /// untouched for.
    #[must_use]
    pub const fn name(&self) -> Option<&'static str> {
        Some(match self.edge_type {
            FilletEdgeType::CrossSection => "SM_FE_CROSS_SECTION",
            FilletEdgeType::FilletXFillet => "SM_FE_FILLET_X_FILLET",
            FilletEdgeType::FilletXSideFace => "SM_FE_FILLET_X_SIDE_FACE",
            FilletEdgeType::RailRailInterpolation => "SM_FE_RAIL_RAIL_INTERPOLATION",
            FilletEdgeType::OnEdge => "SM_FE_ON_EDGE",
            FilletEdgeType::OnExtendEdge => "SM_FE_ON_EXTEND_EDGE",
            FilletEdgeType::FilletEnd => "SM_FE_FILLET_END",
            FilletEdgeType::SetbackRail => "SM_FE_SETBACK_RAIL",
            FilletEdgeType::RailExtension => "SM_FE_RAIL_EXTENSION",
            FilletEdgeType::Rail => "SM_FE_RAIL",
            _ => return None,
        })
    }

    /// `GetOriginalEdge`.
    #[must_use]
    pub const fn original_edge(&self) -> Option<EdgeId> {
        self.orig_edge
    }

    /// `GetOriginalFace`.
    #[must_use]
    pub const fn original_face(&self) -> Option<FaceId> {
        self.orig_face
    }

    /// `GetSplitFaces`.
    #[must_use]
    pub fn split_faces(&self) -> &[FaceId] {
        &self.split_faces
    }

    /// `GetStatus`.
    #[must_use]
    pub const fn status(&self) -> FilStatus {
        self.status
    }

    /// `SetCurveClass`.
    pub fn set_curve_class(&mut self, curve_class: Option<CurveClassification<FilletClassObject>>) {
        self.curve_class = curve_class;
    }

    /// Install an indexed classification with its explicit legacy namespace.
    ///
    /// # Errors
    /// Handle-conversion errors; no existing record is replaced on failure.
    pub fn set_indexed_curve_class(
        &mut self,
        class: Option<&CurveClassification<EntityRef>>,
    ) -> Result<()> {
        self.curve_class = class
            .map(|class| class.map_objects(&mut |o| Ok(FilletClassObject::Legacy(o))))
            .transpose()?;
        Ok(())
    }

    /// `SetFilletEdgeType`.
    pub fn set_fillet_edge_type(&mut self, edge_type: FilletEdgeType) {
        self.edge_type = edge_type;
    }

    /// `SetFilletCorner`.
    pub fn set_fillet_corner(&mut self, corner: Option<FilletCornerId>) {
        self.corner = corner;
    }

    /// `SetOriginalEdge`.
    pub fn set_original_edge(&mut self, edge: Option<EdgeId>) {
        self.orig_edge = edge;
    }

    /// `SetOriginalFace`.
    pub fn set_original_face(&mut self, face: Option<FaceId>) {
        self.orig_face = face;
    }

    /// `AddSplitFace` (`AddUnique`).
    pub fn add_split_face(&mut self, face: FaceId) {
        if !self.split_faces.contains(&face) {
            self.split_faces.push(face);
        }
    }

    /// `SetStatus`.
    pub fn set_status(&mut self, status: FilStatus) {
        self.status = status;
    }

    /// `ClearFilletBrepEdges`: clears each fillet B-rep edge pointer that is in
    /// `edges` (called when those edges were deleted).
    pub fn clear_fillet_brep_edges(&mut self, edges: &[EdgeId]) {
        for &e in edges {
            if self.fillet_brep_edge1 == Some(e) {
                self.fillet_brep_edge1 = None;
            }
            if self.fillet_brep_edge2 == Some(e) {
                self.fillet_brep_edge2 = None;
            }
        }
    }
}

/// The one physical storage location of a fillet surface.
#[derive(Debug, Clone)]
pub enum FilletSurfaceStorage {
    /// The geometry still owns the original surface before face installation.
    Owned(Box<Surface>),
    /// The actual face owns the original surface after installation.
    ManagedFace {
        /// The issued identity of the owning body (not an arena-offset namespace).
        body: crate::geom::object::ObjectRef,
        /// The face containing the actual surface, including a failed partial face.
        face: FaceId,
    },
}

/// The intermediate fillet B-rep that owns a transferred fillet surface, with the
/// identity `MakeFaceBrep` recorded for it in [`FilletSurfaceStorage::ManagedFace`]
/// (upstream reaches the face's surface through the retained pointer).
#[derive(Debug, Clone, Copy)]
pub struct FilletSurfaceOwner<B> {
    /// The issued identity of `body` (`key_of(EntityRef::Brep(..))` at installation).
    pub identity: crate::geom::object::ObjectRef,
    /// The body (`&Brep` or `&mut Brep`).
    pub body: B,
}

pub const OP_FILLET_SURFACE: &str = "blend::fillet_geom::fillet_surface";

/// The owning body of a transferred surface recorded as `body`, or an error when the
/// caller passed none or another body.
fn managed_owner<B>(
    owner: Option<FilletSurfaceOwner<B>>,
    body: crate::geom::object::ObjectRef,
) -> Result<B> {
    let owner = owner.ok_or_else(|| {
        SolidError::invalid_input(
            OP_FILLET_SURFACE,
            "transferred fillet surface needs its owning body",
        )
    })?;
    if owner.identity != body {
        return Err(SolidError::invalid_input(
            OP_FILLET_SURFACE,
            "fillet surface names a foreign managed body",
        ));
    }
    Ok(owner.body)
}

/// The geometry of one fillet surface (`SmFilletGeom`): two rails, the optional centre
/// line, the fillet surface and the records of the topology built on it.
#[derive(Debug, Clone)]
pub struct FilletGeom {
    /// `m_eType`.
    pub geom_type: FilletGeomType,
    /// `m_pFilletSolver`: the solver defining the implicit geometry.
    pub solver: Option<FilletSolverId>,
    /// `m_vRails[2]`: the 3D rails (pseudo-B-rep edges).
    pub rails: [Option<EdgeId>; 2],
    /// `m_vOtherRails1`: rail edges appended to rail 0.
    pub other_rails1: Vec<EdgeId>,
    /// `m_vOtherRails2`: rail edges appended to rail 1.
    pub other_rails2: Vec<EdgeId>,
    /// `m_pCenterLineCurve`.
    pub center_line_curve: Option<Curve>,
    /// `m_pFilletSurface` (`SM_FILLETSURF_TYPE` is `SmSurface`).
    pub fillet_surface: Option<FilletSurfaceStorage>,
    /// `m_pOffSurfs[2]`: this geometry's own offset surfaces (may differ from the
    /// solver's).
    pub off_surfs: [Option<OffsetSurface>; 2],
    /// `m_dOrientations[2]`: offset directions, `+-1.0`.
    pub orientations: [f64; 2],
    /// `m_dDeviations[2]`: deviation of each 3D rail from its surface.
    pub deviations: [f64; 2],
    /// `m_bCapped[2]`: whether each end required capping.
    pub capped: [bool; 2],
    /// `m_bNeedSplit`.
    pub need_split: bool,
    /// `m_eStatus`.
    pub status: FilStatus,
    /// `m_vEdges`: the edges this geometry owns (other than rails).
    pub edges: Vec<EdgeId>,
    /// `m_vVertices`: the vertices this geometry owns.
    pub vertices: Vec<VertexId>,
    /// `m_vRefEUs`: every referenced edge use.
    pub ref_eus: Vec<EdgeuseId>,
    /// `m_vSideEUs`: the side curves' edge uses (excluding rails).
    pub side_eus: Vec<EdgeuseId>,
    /// Not upstream (tangency-labs/solidcore#2489): the surface was built by the round's
    /// exact class ([`crate::blend::fillet_exact::calc_exact_fillet_geom`]), not traced.
    /// Read only by the check that every blend face is a definition
    /// ([`crate::blend::definition_check`]).
    pub exact_class: bool,
}

impl FilletGeom {

    /// `AddReferencedFilletEdgeuse` (`AddUnique`).
    pub fn add_referenced_fillet_edgeuse(&mut self, eu: EdgeuseId) {
        if !self.ref_eus.contains(&eu) {
            self.ref_eus.push(eu);
        }
    }

    /// `AddSideFilletEdgeuse` (`AddUnique`).
    pub fn add_side_fillet_edgeuse(&mut self, eu: EdgeuseId) {
        if !self.side_eus.contains(&eu) {
            self.side_eus.push(eu);
        }
    }

    /// `GetFilletGeomType`.
    #[must_use]
    pub const fn fillet_geom_type(&self) -> FilletGeomType {
        self.geom_type
    }

    /// `GetFilletSolver`.
    #[must_use]
    pub const fn fillet_solver(&self) -> Option<FilletSolverId> {
        self.solver
    }

    /// `GetStatus`.
    #[must_use]
    pub const fn status(&self) -> FilStatus {
        self.status
    }

    /// `GetSplitFlag`.
    #[must_use]
    pub const fn split_flag(&self) -> bool {
        self.need_split
    }

    /// `GetFilletEdges`: appends the owned edges to `edges`.
    pub fn fillet_edges(&self, edges: &mut Vec<EdgeId>) {
        edges.extend_from_slice(&self.edges);
    }

    /// The B-spline base of the actual retained centerline, for base-only callers.
    /// Virtual operations must use [`Self::center_line_geometry`] to retain analytic state.
    #[must_use]
    pub fn center_line_curve(&self) -> Option<&BSplineCurve> {
        use crate::curve::curve::CurveKind;
        match self.center_line_curve.as_ref()?.kind() {
            CurveKind::BSpline(curve) => Some(curve),
            CurveKind::Line(curve) => Some(curve.base()),
            CurveKind::Ellipse(curve) => Some(curve.base()),
            CurveKind::Hyperbola(curve) => Some(curve.base()),
            CurveKind::Parabola(curve) => Some(curve.base()),
            _ => None,
        }
    }

    /// `GetCenterLineCurve`: the actual object, including its analytic derived type.
    #[must_use]
    pub const fn center_line_geometry(&self) -> Option<&Curve> {
        self.center_line_curve.as_ref()
    }

    /// `GetFilletSurface() != NULL`: whether the geometry has a fillet surface, owned
    /// here or already transferred into a face (the pointer upstream keeps either way).
    #[must_use]
    pub const fn has_fillet_surface(&self) -> bool {
        self.fillet_surface.is_some()
    }

    /// `GetFilletSurface()`: the fillet surface, owned here or, after `MakeFaceBrep`
    /// transferred it, the surface of its face in the intermediate fillet B-rep.
    ///
    /// `owner` is that B-rep with the identity `MakeFaceBrep` recorded for it. Callers
    /// that run before any face is made pass `None` (no owning body exists yet).
    ///
    /// # Errors
    /// [`SolidError::InvalidInput`] for a transferred surface when `owner` is `None` or
    /// names another body; the face's own lookup errors, and
    /// [`BlendFailure::BoundSurfaceRemoved`] at the face (`SM_ERR_NULL_POINTER`) when the
    /// caller's `owner` body no longer has a surface on that face.
    pub fn fillet_surface<'a>(
        &'a self,
        owner: Option<FilletSurfaceOwner<&'a Brep>>,
    ) -> Result<Option<&'a Surface>> {
        match self.fillet_surface.as_ref() {
            None => Ok(None),
            Some(FilletSurfaceStorage::Owned(surface)) => Ok(Some(surface)),
            Some(FilletSurfaceStorage::ManagedFace { body, face }) => {
                let owner = managed_owner(owner, *body)?;
                Ok(Some(
                    owner
                        .face(*face)?
                        .surface
                        .as_ref()
                        .ok_or_else(|| bound_surface_removed(*face))?,
                ))
            }
        }
    }

    /// `GetFilletSurface()` for writing: the surface owned here or, once transferred,
    /// the surface of its face in `owner` (see [`Self::fillet_surface`]).
    ///
    /// # Errors
    /// As [`Self::fillet_surface`].
    pub fn fillet_surface_mut<'a>(
        &'a mut self,
        owner: Option<FilletSurfaceOwner<&'a mut Brep>>,
    ) -> Result<Option<&'a mut Surface>> {
        match self.fillet_surface.as_mut() {
            None => Ok(None),
            Some(FilletSurfaceStorage::Owned(surface)) => Ok(Some(surface)),
            Some(FilletSurfaceStorage::ManagedFace { body, face }) => {
                let owner = managed_owner(owner, *body)?;
                Ok(Some(
                    owner
                        .face_mut(*face)?
                        .surface
                        .as_mut()
                        .ok_or_else(|| bound_surface_removed(*face))?,
                ))
            }
        }
    }

    /// `GetRail(lRailIndex)`; `None` for an index past the two rails (upstream reads
    /// out of bounds).
    #[must_use]
    pub fn rail(&self, rail_index: usize) -> Option<EdgeId> {
        self.rails.get(rail_index).copied().flatten()
    }

    /// (Not upstream; #19502, #23835) The side (0 or 1) whose rails hold `rail`, its main rail
    /// or one of its other rails; `None` for a rail not this geometry's.
    #[must_use]
    pub fn rail_side(&self, rail: EdgeId) -> Option<usize> {
        (0..2).find(|&side| {
            self.rail(side) == Some(rail)
                || if side == 0 {
                    self.other_rails1.contains(&rail)
                } else {
                    self.other_rails2.contains(&rail)
                }
        })
    }

    /// (Not upstream; #19502, #23835) Puts `pieces`, split off the end of `rail` in the order
    /// they follow it, among the other rails of `rail`'s side right after it: before the
    /// side's other rails when `rail` is the side's main rail. A side's rails then still run
    /// in order from the main rail's start, as the face reads them
    /// (`FilletBrep::make_face_brep`). `false`, and nothing changed, for a rail not this
    /// geometry's.
    pub fn insert_rail_pieces_after(
        &mut self,
        rail: EdgeId,
        pieces: impl IntoIterator<Item = EdgeId>,
    ) -> bool {
        let Some(side) = self.rail_side(rail) else {
            return false;
        };
        let others = if side == 0 {
            &mut self.other_rails1
        } else {
            &mut self.other_rails2
        };
        let at = others.iter().position(|&o| o == rail).map_or(0, |k| k + 1);
        *others = others
            .iter()
            .take(at)
            .copied()
            .chain(pieces)
            .chain(others.iter().skip(at).copied())
            .collect();
        true
    }

    /// `SetOffsetSurface(lWhichSrf, pNewOffSrf)`: replaces (deleting) the rail's offset
    /// surface.
    ///
    /// # Errors
    ///
    /// [`SolidError::Upstream`] (`SM_ERR_INVALID_INPUT`) for a rail index past 1.
    pub fn set_offset_surface(
        &mut self,
        which: usize,
        new_off_srf: Option<OffsetSurface>,
    ) -> Result<()> {
        let slot = self.off_surfs.get_mut(which).ok_or_else(|| {
            SolidError::invalid_input(OP_SET_OFFSET, "offset surface index above 1")
        })?;
        *slot = new_off_srf;
        Ok(())
    }

    /// `SetFilletSurface`.
    pub fn set_fillet_surface(&mut self, surface: Option<Surface>) {
        self.fillet_surface = surface.map(|surface| FilletSurfaceStorage::Owned(Box::new(surface)));
        // (not upstream, #2489) a new surface is traced unless its exact class marks it
        self.exact_class = false;
    }

    /// `SetFilletGeomType`.
    pub fn set_fillet_geom_type(&mut self, geom_type: FilletGeomType) {
        self.geom_type = geom_type;
    }

    /// `SetRail(lIndex, pRailE)`; an index past the two rails is ignored (upstream
    /// writes out of bounds).
    pub fn set_rail(&mut self, index: usize, rail: Option<EdgeId>) {
        if let Some(slot) = self.rails.get_mut(index) {
            *slot = rail;
        }
    }
}

/// Not upstream: the knee of a round's end rib at a tangent end its end surface crosses at
/// a small angle (`tangent_end_rib::TangentEndRib::knee`), as points of the rib, which the
/// result's edge along the rib is found by once the fillet faces are in the target.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EndRibKnee {
    /// The rib's tangent end.
    pub tangent_end: Point3,
    /// The rib's point where the knee ends.
    pub at: Point3,
}

/// The solution handles of `SmFilletVertex::CalcCliffRailIntEdge`'s intersection:
/// upstream's solutions point at the target curve and the fillet surface, whose
/// natural domains the solver reads back (`SmSolution::GetParameterInterval`).
#[derive(Clone, Copy)]
pub enum CliffHandle<'a> {
    Curve(&'a Curve),
    Surface(&'a Surface),
}

impl PartialEq for CliffHandle<'_> {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Curve(a), Self::Curve(b)) => std::ptr::eq(core::ptr::from_ref(*a), core::ptr::from_ref(*b)),
            (Self::Surface(a), Self::Surface(b)) => std::ptr::eq(core::ptr::from_ref(*a), core::ptr::from_ref(*b)),
            _ => false,
        }
    }
}

impl SolutionObject for CliffHandle<'_> {
    fn kind(&self) -> ObjectKind {
        match self {
            Self::Curve(_) => ObjectKind::Curve,
            Self::Surface(_) => ObjectKind::Surface,
        }
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        match self {
            Self::Curve(c) => Some(c.natural_interval()),
            Self::Surface(_) => None,
        }
    }

    fn natural_uv_domain(&self) -> Option<Extent2d> {
        match self {
            Self::Curve(_) => None,
            // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
            Self::Surface(s) => Some(s.natural_uv_domain_if_built()),
        }
    }
}

/// The surface the point solves of `sm_SurfaceDropPoint` (and so of
/// `sm_TwoPntsIntersection`) name: upstream's solutions point at `pSurface`
/// (`SmSurface::GlobalPointSolve`, `this`, SmFilletGeom.cpp:161), whose natural UV domain
/// `SmSolution::GetParameterInterval` reads back. `SmGlobalSolver::IdenticalSolutions`
/// (SmGlobalSolver.cpp:1910-1931) merges two solutions whose parameters differ by less
/// than `1e-4` of that domain's sides, so a seam point dropped onto a closed surface keeps
/// exactly the solutions upstream keeps (`sm_TwoPntsIntersection` branches on
/// `GetSize() == 2`, SmFilletGeom.cpp:286). Compares by identity, like a pointer.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceHandle<'a>(pub &'a Surface);

impl PartialEq for SurfaceHandle<'_> {
    fn eq(&self, other: &Self) -> bool {
        std::ptr::eq(core::ptr::from_ref(self.0), core::ptr::from_ref(other.0))
    }
}

impl SolutionObject for SurfaceHandle<'_> {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Surface
    }

    fn natural_uv_domain(&self) -> Option<Extent2d> {
        // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
        Some(self.0.natural_uv_domain_if_built())
    }
}

/// The curve object a curve solve's solutions name (upstream the curve itself, `this`
/// of `SmCurve::GlobalPointSolve` / `GlobalCurveIntersect`, or the analytic replacement
/// its curve cache may make of it), with the natural interval
/// `SmSolution::GetParameterInterval` reads back from it. `SmGlobalSolver::IdenticalSolutions`
/// (SmGlobalSolver.cpp:1910-1931) merges two solutions whose parameters differ by less
/// than `1e-4` of that interval, so the solutions must name the curve, as upstream's do.
///
/// `id` tells the objects of one solve apart (two curves, and their analytic
/// replacements). Assumption: an analytic replacement carries the same interval as its
/// curve (`ivl` of the handle for it is the curve's own). That holds only if the curve
/// cache's analytic replacement keeps the B-spline's parameterisation; upstream reads the
/// replacement's own `GetNaturalInterval()`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveObjectHandle {
    /// Which object of the solve this is.
    pub id: u8,
    /// Its natural parameter interval.
    pub ivl: Extent1d,
}

impl SolutionObject for CurveObjectHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.ivl)
    }
}

// ---- static helpers ---------------------------------------------------------------------

/// The UV point of a surface point-solve solution.
pub fn solution_uv<O: SolutionObject>(solutions: &SolutionArray<O>, index: usize) -> Point2 {
    solutions.get(index).map_or(Point2::new(0.0, 0.0), |s| {
        Point2::new(
            s.start.parameters.first().copied().unwrap_or(0.0),
            s.start.parameters.get(1).copied().unwrap_or(0.0),
        )
    })
}

/// `sm_EvaluateMate`: the point of a `SM_FV_MATE` vertex on `face`'s surface at `uv`,
/// using the surface's extension when `uv` is outside its natural domain.
///
/// # Errors
///
/// A blend failure (`SM_ERR_NULL_POINTER`) for a face without a surface or one
/// that is not a B-spline surface (the `SM_CAST_PTR` upstream); those of the
/// evaluations.
pub fn evaluate_mate(k: &Kernel, brep: &Brep, face: FaceId, uv: Point2) -> Result<Point3> {
    let surface = face2::surface(brep, face)?
        .ok_or_else(|| broken_link(OP_EVALUATE_MATE, MATE_FACE_NO_SURFACE))?;
    // SM_CAST_PTR(SmBSplineSurface, ..) and NER before the domain test: B-spline surfaces
    // and the kinds deriving from them (planes, surfaces of revolution, cones, spheres,
    // tori); the other kinds fail the cast
    if !matches!(
        surface.kind(),
        SurfaceKind::BSpline(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
    ) {
        return Err(Failure::new(
            OP_EVALUATE_MATE,
            BlendFailure::MateFaceSurfaceNotBSpline {
                face,
                kind: surface.type_string(),
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .at(EntityRef::Face(face))
        .into_error());
    }
    let natural_uv_domain = surface.natural_uv_domain_with_nurb(k)?;
    if natural_uv_domain.contains_point(uv, 0.0) {
        surface.evaluate_point(k, uv)
    } else {
        match surface.kind_with_nurb(k)? {
            SurfaceKind::BSpline(s) => s.evaluate_point_on_extended_surface(uv),
            SurfaceKind::Plane(p) => p.base_for_query().evaluate_point_on_extended_surface(uv),
            SurfaceKind::SurfOfRevolution(s) => s.base().evaluate_point_on_extended_surface(uv),
            SurfaceKind::SurfOfExtrusion(s) => s.base().evaluate_point_on_extended_surface(uv),
            SurfaceKind::Cone(c) => c.rev().base().evaluate_point_on_extended_surface(uv),
            SurfaceKind::Sphere(s) => s.base().base().evaluate_point_on_extended_surface(uv),
            SurfaceKind::Torus(s) => s.base().base().evaluate_point_on_extended_surface(uv),
            // (the fork's SmProceduralBlend: the net's extension, NLib on its NURB)
            SurfaceKind::ProceduralBlend(pb) => pb.net().evaluate_point_on_extended_surface(uv),
            // (the fork's SmBallPatch is an SmBSplineSurface too: its net)
            SurfaceKind::BallPatch(pb) => pb.net().evaluate_point_on_extended_surface(uv),
            _ => Err(broken_link(OP_EVALUATE_MATE, MATE_KIND_CHECKED)),
        }
    }
}

/// `sm_SurfaceDropPoint`: drops a point known to be on the surface onto it
/// (`GlobalPointSolve` with `SM_SO_INTERSECT`, every solution kept) with a tolerance
/// starting at `approx_tol / 100` and multiplied by 10 up to four times until a solution
/// is found.
///
/// `None` when no tolerance finds a solution (upstream's `SM_ERR` "Unable to drop
/// point"): the point is not on the surface after all. Its callers take that as "no
/// curve here" and go on, so it is an answer, not a failure.
///
/// # Errors
///
/// A blend failure (`SM_ERR_NULL_POINTER`) when the surface cache cannot be built; those
/// of the point solve.
///
/// `handle` names `surface` in the solutions (upstream's solutions point at it).
pub fn surface_drop_point<O: SolutionObject>(
    k: &Kernel,
    surface: &Surface,
    handle: Option<O>,
    pnt: Point3,
    approx_tol: f64,
) -> Result<Option<SolutionArray<O>>> {
    // the untrimmed surface cache the solves below use (point testing is off below);
    // during a Boolean or filleting operation match the deferred tree build instead
    // of building and discarding a subdivision tree before the point solves; a
    // surface whose cache cannot be built (its Bezier decomposition fails, UB-166's
    // u direction) is a null pointer here
    let cache_ok = if k.context.doing_boolean() {
        cache_tolerances(k, surface).map(|_| ())
    } else {
        make_surface_cache(k, surface, handle).map(|_| ())
    };
    if let Err(e) = cache_ok {
        return Err(if e.is_unported_or_cancelled() {
            e
        } else {
            Failure::new(
                OP_SURFACE_DROP_POINT,
                BlendFailure::Defect {
                    why: NO_SURFACE_CACHE,
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .caused_by(e)
            .into_error()
        });
    }
    let domain = surface.natural_uv_domain_with_nurb(k)?;

    // for a sequence of intersection tolerance distances
    let mut dropping_tol = approx_tol / 100.0;
    for _ in 0..5 {
        // intersect the point with the surface; the double converts to the solve's
        // SmZoneTol3d parameter (USE_DEFAULT -> zone tolerance, then fabs)
        // with point testing off (`m_bPointTestEnabled = FALSE` around the solves), so
        // every solution is kept without classifying it against the trim boundaries
        let solutions = surface.global_point_solve_point_test_off::<O>(
            k,
            handle,
            &domain,
            SolverOperation::Intersect,
            pnt,
            zone_tol3d(k, dropping_tol),
            None,
            SolutionRequested::All,
        )?;
        if !solutions.is_empty() {
            return Ok(Some(solutions));
        }
        dropping_tol *= 10.0;
    }

    // Unable to drop point
    Ok(None)
}

/// Whether the surface is closed in `param` over `domain` (`IsClosed`).
fn is_closed(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    param: SurfParamType,
) -> Result<bool> {
    Ok(surface.is_closed(k, domain, param, None, false)?.0)
}

/// `sm_TwoPntsIntersection`: the surface/surface intersection curve through a start
/// point (and optionally an end point) known to be on both surfaces, headed along
/// `direction`. The points are dropped onto both surfaces (on a closed surface, the
/// seam copy on the side `direction` points to), then `PointBasedSurfaceIntersect` traces
/// the curve at `tol_3d` with a 30 degree angle tolerance.
///
/// The drops' solutions name their surface ([`SurfaceHandle`]), as upstream's do
/// (`sm_SurfaceDropPoint`, SmFilletGeom.cpp:161): `SmGlobalSolver::IdenticalSolutions`
/// then merges seam near-duplicates within `1e-4` of the surface's UV domain, and the
/// `solutions.len() == 2` seam test (cpp:286) counts what upstream counts (review of
/// #264; with the object-less handle the tolerance was only `100 * EFF_ZERO * (1 + |s|)`).
///
/// `None` when a point does not drop onto a surface ([`surface_drop_point`]'s `None`,
/// upstream's `SM_ERR` from that drop), before `direction` is touched: there is no curve
/// through the points.
///
/// # Errors
///
/// Those of the point drops ([`surface_drop_point`]) and of
/// [`Surface::point_based_surface_intersect`]; [`SolidError::InvalidInput`] for a zero
/// direction. `direction` is unitised in place before the intersection (upstream
/// `pDirection->Unitize()`).
pub fn two_pnts_intersection(
    k: &Kernel,
    start_pnt: Point3,
    opt_end_pnt: Option<Point3>,
    direction: &mut Vec3,
    opt_end_direction: Option<Vec3>,
    surf1: &Surface,
    surf2: &Surface,
    tol_3d: f64,
) -> Result<Option<PointIntersection>> {
    // surface size locals
    let domain1 = surf1.natural_uv_domain_with_nurb(k)?;
    let domain2 = surf2.natural_uv_domain_with_nurb(k)?;

    let ssi_tol = tol_3d; // use caller-specified tol for SSI.
    let angle_tol = deg2rad(30.0);
    let dropping_tol = ssi_tol;

    // Drop start point onto surf1 - watch for closed surfaces
    let mut surface1_points: Vec<Point2> = Vec::new();
    let mut surface2_points: Vec<Point2> = Vec::new();
    // (the solutions name the surface they were dropped onto, as upstream's do)
    let Some(solutions) = surface_drop_point(
        k,
        surf1,
        Some(SurfaceHandle(surf1)),
        start_pnt,
        dropping_tol,
    )?
    else {
        return Ok(None);
    };
    let mut index11 = 0;
    // Please note that it is possible that this point lies on the seam of a closed surface.
    if solutions.len() == 2 {
        // Closed surface
        let uv = solution_uv(&solutions, 0);
        let uv_dir = drop_vector(k, surf1, uv, *direction)?;
        if (is_closed(k, surf1, &domain1, SurfParamType::U)? && uv_dir.x < 0.0)
            || (is_closed(k, surf1, &domain1, SurfParamType::V)? && uv_dir.y < 0.0)
        {
            index11 = 1;
        }
    }
    let uv11 = solution_uv(&solutions, index11);

    // Drop start point onto surf2 - watch for closed surfaces
    let Some(solutions) = surface_drop_point(
        k,
        surf2,
        Some(SurfaceHandle(surf2)),
        start_pnt,
        dropping_tol,
    )?
    else {
        return Ok(None);
    };
    let mut index21 = 0;
    if solutions.len() == 2 {
        // Closed surface
        let uv = solution_uv(&solutions, 0);
        let uv_dir = drop_vector(k, surf2, uv, *direction)?;
        if (is_closed(k, surf2, &domain2, SurfParamType::U)? && uv_dir.x < 0.0)
            || (is_closed(k, surf2, &domain2, SurfParamType::V)? && uv_dir.y < 0.0)
        {
            index21 = 1;
        }
    }
    let uv21 = solution_uv(&solutions, index21);

    // add start points into surfacePoint arrays
    surface1_points.push(uv11);
    surface2_points.push(uv21);

    // when given a stop point - drop it onto the surfaces
    if let Some(end_pnt) = opt_end_pnt {
        // Drop end point onto surf1 - watch for closed surfaces
        let Some(solutions) =
            surface_drop_point(k, surf1, Some(SurfaceHandle(surf1)), end_pnt, dropping_tol)?
        else {
            return Ok(None);
        };
        let mut index12 = 0;
        if solutions.len() == 2 {
            // Closed surface
            for ii in 0..2 {
                let uv = solution_uv(&solutions, ii);
                let uv_dir = drop_vector(k, surf1, uv, *direction)?;
                if uv_dir.dot(uv - uv11) < 0.0 {
                    index12 = 1;
                    break;
                }
            }
        }
        let uv12 = solution_uv(&solutions, index12);

        // Drop end point onto surf2 - watch for closed surfaces
        let Some(solutions) =
            surface_drop_point(k, surf2, Some(SurfaceHandle(surf2)), end_pnt, dropping_tol)?
        else {
            return Ok(None);
        };
        let mut index22 = 0;
        if solutions.len() == 2 {
            // Closed surface
            for ii in 0..2 {
                let uv = solution_uv(&solutions, ii);
                let uv_dir = drop_vector(k, surf2, uv, *direction)?;
                if uv_dir.dot(uv - uv21) < 0.0 {
                    index22 = 1;
                }
            }
        }
        let uv22 = solution_uv(&solutions, index22);

        // add dropped endPoints to SurfacePoint arrays
        surface1_points.push(uv12);
        surface2_points.push(uv22);
    }

    // SER(pDirection->Unitize()): a zero direction is stored as (0,0,1) before the
    // error is returned
    *direction = match direction.unitize() {
        Ok(unit) => unit,
        Err(e) => {
            *direction = Vec3::Z;
            return Err(e);
        }
    };

    surf1
        .point_based_surface_intersect(
            k,
            &domain1,
            surf2,
            &domain2,
            &surface1_points,
            &surface2_points,
            [false, false],
            [Some(*direction), opt_end_direction],
            Some(ssi_tol),
            Some(angle_tol),
        )
        .map(Some)
}

/// `DropVectors(uv, TRUE, TRUE, 1, &direction, &uv_dir)`.
fn drop_vector(k: &Kernel, surface: &Surface, uv: Point2, direction: Vec3) -> Result<Vec2> {
    let dropped = drop_vectors_at(k, surface, uv, Side::Left, Side::Left, &[direction])?;
    dropped
        .first()
        .copied()
        .ok_or_else(|| defect(OP_TWO_PNTS, NO_DROPPED_VECTOR))
}

/// `CalculateUVDomainFromUVTrimCurves(rNewFaceDomain)` with upstream's defaults
/// (`bLimitDomain = TRUE`, no loop gaps) and its status ignored, as upstream does: on
/// any error but an unported callee the input domain stands.
fn uv_domain_from_uv_trim_curves(
    k: &Kernel,
    brep: &mut Brep,
    face: FaceId,
    domain: Extent2d,
) -> Result<Extent2d> {
    match calculate_uv_domain_from_uv_trim_curves(k, brep, face, true, false, false) {
        Ok(d) => Ok(d.domain),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(domain),
    }
}

/// `SmFace::Point3DClassify` ([`crate::query::face::p1::point_3d_classify`]): the
/// classification's point class and whether the call returned `SM_SUCCESS` (upstream
/// compares the status and does not propagate it). `zone_tol_3d` is
/// `SmTol::GetZoneTol3d(pOrigFace)` for both faces; the flags are upstream's `TRUE`
/// (check boundaries first), `FALSE` (target loops only), `NULL` (target loops) and
/// `TRUE` (okay to work in UV space). A failed call keeps the class written before the
/// failure; an unported callee propagates.
#[allow(clippy::too_many_arguments)]
fn point_3d_classify(
    k: &Kernel,
    brep: &mut Brep,
    face: FaceId,
    pos: Point3,
    zone_tol_3d: f64,
    check_boundaries_first: bool,
    guess_uv: Option<Point2>,
    target_loops_only: bool,
    target_loops: Option<&[crate::topology::LoopId]>,
    ok_in_uv_space: bool,
) -> Result<(PointClassType, bool)> {
    let mut pc = PointClassification::<EntityRef>::new(zone_tol_3d);
    let r = crate::query::face::p1::point_3d_classify(
        k,
        brep,
        face,
        pos,
        zone_tol_3d,
        check_boundaries_first,
        &mut pc,
        crate::query::face::p1::Point3dClassifyOptions {
            guess_uv,
            tgt_loops_only: target_loops_only,
            tgt_loops: target_loops,
            uv_space_okay: ok_in_uv_space,
        },
    );
    match r {
        Ok(()) => Ok((pc.point_class(), true)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok((pc.point_class(), false)),
    }
}

/// What a split's updates know about it, kept for all its objects (#2811, #6478).
#[derive(Clone, Copy, Default)]
pub struct SplitHints<'a> {
    /// A proved box holding the split-off face: an object farther than the zone tolerance
    /// from it cannot lie on that face.
    pub new_face_box: Option<&'a Extent3d>,
    /// The split's two faces' UV domains, worked out at its first classification.
    pub domains: Option<&'a FaceDomains>,
}

/// Each face's UV domain from its trim curves ([`uv_domain_from_uv_trim_curves`]), worked
/// out once and kept for one split's updates. They do not change the two faces' trims (a
/// classification makes any missing UV trim curve before it reads the domain, and a made one
/// is not made again), so every later classification of the split would work out the same
/// domain. On the pegboard of #6478 this was a pass over all edge uses of a face with hundreds
/// of hole loops, about 12 times per split.
#[derive(Default)]
pub struct FaceDomains(std::cell::RefCell<Vec<(FaceId, Extent2d)>>);

impl FaceDomains {
    fn get(&self, k: &Kernel, brep: &mut Brep, face: FaceId) -> Result<Extent2d> {
        if let Some(&(_, d)) = self.0.borrow().iter().find(|(f, _)| *f == face) {
            return Ok(d);
        }
        let d = face_trim_domain(k, brep, face)?;
        self.0.borrow_mut().push((face, d));
        Ok(d)
    }
}

/// The face's UV domain from its trim curves, as [`classify_face_point`] reads it.
fn face_trim_domain(k: &Kernel, brep: &mut Brep, face: FaceId) -> Result<Extent2d> {
    k.work_counters.add_face_trim_domain();
    let domain = face2::uv_domain(brep, face)?;
    uv_domain_from_uv_trim_curves(k, brep, face, domain)
}

/// `sm_ClassifyFacePoint`: which of two faces that were one face before a split
/// contains `pos`: `0` neither, `1` `orig_face` only, `2` `new_face` only, `3` both.
/// Both surfaces get a normalised point drop (success only inside the face's trimmed UV
/// domain); when that does not decide (both or neither drop, gaps within a factor 20),
/// each face's `Point3DClassify` does.
///
/// # Errors
///
/// [`SolidError::Unported`]: `SmFace::CreateUVTrimCurves` (`topology.face_p3`, through
/// `SmFace::CalculateUVDomainFromUVTrimCurves`), the unported callees of
/// `SmFace::Point3DClassify` ([`crate::query::face::p1::point_3d_classify`]);
/// a blend failure (`SM_ERR_NULL_POINTER`) for a face without a surface.
pub fn classify_face_point(
    k: &Kernel,
    brep: &mut Brep,
    pos: Point3,
    orig_face: FaceId,
    new_face: FaceId,
) -> Result<i32> {
    classify_face_point_in(k, brep, pos, orig_face, new_face, None)
}

/// [`classify_face_point`] reading the faces' domains from `domains`, the ones its split
/// already worked out (#6478).
pub fn classify_face_point_in(
    k: &Kernel,
    brep: &mut Brep,
    pos: Point3,
    orig_face: FaceId,
    new_face: FaceId,
    domains: Option<&FaceDomains>,
) -> Result<i32> {
    k.work_counters.add_fillet_split_face_classification();
    let face_domain1 = match domains {
        Some(d) => d.get(k, brep, orig_face)?,
        None => face_trim_domain(k, brep, orig_face)?,
    };

    // Use Normalize: it should be over the Face it's in, and don't bother finding the
    // closest approach if it's not.
    let (stat1, mut success1, uv1, gap1) = normalized_drop(k, brep, orig_face, pos, &face_domain1)?;
    if success1 && !face_domain1.contains_point(uv1, 0.0) {
        success1 = false;
    }

    let face_domain2 = match domains {
        Some(d) => d.get(k, brep, new_face)?,
        None => face_trim_domain(k, brep, new_face)?,
    };

    let (stat2, mut success2, uv2, gap2) = normalized_drop(k, brep, new_face, pos, &face_domain2)?;
    if success2 && !face_domain2.contains_point(uv2, 0.0) {
        success2 = false;
    }

    // Best situation: the point drops to one Face and not the other.
    if stat1 && !stat2 {
        return Ok(1);
    }
    if success1 && !success2 {
        return Ok(1);
    }
    if stat2 && !stat1 {
        return Ok(2);
    }
    if success2 && !success1 {
        return Ok(2);
    }

    // SmTol::GetZoneTol3d(pOrigFace): the face's tolerance returned as an SmZoneTol3d,
    // used for both faces
    let tol = zone_tol3d(k, face2::tolerance(brep, orig_face)?);

    // If both succeeded, check gaps. (not upstream: only a gap past the tolerance says the
    // point is off a face. Below it the point lies on both surfaces, and the ratio of two
    // gaps of rounding size says nothing: a point on the new face's boundary, dropped
    // there within a trimmed domain that ends 1e-11 short of it, went to the other face,
    // and its rail with it, #25836.)
    if success1 && gap1.max(gap2) > tol {
        if gap2 > 0.0 && gap1 > gap2 * 20.0 {
            return Ok(2);
        }
        if gap1 > 0.0 && gap2 > gap1 * 20.0 {
            return Ok(1);
        }
    }

    // If we're still here, we'll have to do the more expensive point-in-Face test.
    let guess_uv = if success1 { Some(uv1) } else { None };
    let (class1, stat1) = point_3d_classify(
        k, brep, orig_face, pos, tol, true, guess_uv, false, None, true,
    )?;
    let success1 = class1 != PointClassType::Unknown;

    let guess_uv = if success2 { Some(uv2) } else { None };
    let (class2, stat2) = point_3d_classify(
        k, brep, new_face, pos, tol, true, guess_uv, false, None, true,
    )?;
    let success2 = class2 != PointClassType::Unknown;

    if stat1 && !stat2 {
        return Ok(1);
    }
    if success1 && !success2 {
        return Ok(1);
    }
    if stat2 && !stat1 {
        return Ok(2);
    }
    if success2 && !success1 {
        return Ok(2);
    }

    // Here again, bSuccess1 == bSuccess2.
    if success1 {
        return Ok(3);
    }

    // Point is on the surface, and within both Face domains, but it's not actually
    // within the boundaries of either Face. Let the caller deal with it.
    Ok(0)
}

/// `pFace->GetSurface()->DropPoint(pos, domain, NULL, success, uv, gap, multi,
/// SM_SO_NORMALIZE)`: whether the call succeeded, and its outputs.
fn normalized_drop(
    k: &Kernel,
    brep: &Brep,
    face: FaceId,
    pos: Point3,
    domain: &Extent2d,
) -> Result<(bool, bool, Point2, f64)> {
    let surface = face2::surface(brep, face)?
        .ok_or_else(|| broken_link(OP_CLASSIFY, CLASSIFY_FACE_NO_SURFACE))?;
    let opts = DropPointOptions {
        guess_uv: None,
        operation: SolverOperation::Normalize,
        tgt_seam_side: None,
        want_solutions: false,
    };
    match surface.drop_point::<NoObject>(k, pos, domain, &opts) {
        Ok(d) => Ok((true, d.success, d.result_uv, d.gap)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        // DropPoint sets dGap = SM_BIG_DOUBLE before failing
        Err(_) => Ok((false, false, Point2::new(0.0, 0.0), BIG_DOUBLE)),
    }
}

/// `sm_InterpolateEndptsAndTangents`: a curve of dimension `curve_dim` (2 or 3; else 3)
/// from two end points and tangents: a line when the tangents are colinear with the
/// chord, else a conic (a circular arc, or a parabola) through the tangent lines'
/// intersection when it lies between the points and not too close to either, else a
/// cubic Hermite with tangent lengths scaled by the intersection distances. The tangents
/// are unitised, then scaled for the Hermite case, in place.
///
/// # Errors
///
/// Those of the line/line closest point, the angle computation and the curve creation.
pub fn interpolate_endpts_and_tangents(
    start_pnt: Point3,
    end_pnt: Point3,
    start_vec: &mut Vec3,
    end_vec: &mut Vec3,
    curve_dim: u64,
) -> Result<BSplineCurve> {
    let curve_dim = if (2..=3).contains(&curve_dim) {
        curve_dim
    } else {
        3
    };

    // Unitize tangents  // Don't quit just because of zero vectors.
    *start_vec = start_vec.unitize_or_z();
    *end_vec = end_vec.unitize_or_z();

    // Note: IsColinearWith() returns TRUE if the points are coincident.
    let dist_between_pts = start_pnt.distance(end_pnt);

    if dist_between_pts > EFF_ZERO && start_vec.is_colinear_with(*end_vec, start_pnt, end_pnt) {
        // Will create a line first
        return BSplineCurve::create_line_segment(curve_dim, start_pnt, end_pnt);
    }

    // Will attempt to make a conic
    let (t1, t2) = line_line_closest_point(start_pnt, *start_vec, end_pnt, *end_vec)?;

    // If the intersection is between the points, the intersection parameters will
    // have opposite signs.
    let mut can_make_conic = t1 * t2 < -EFF_ZERO;

    // Also don't make conic if it hits right next to one point.
    can_make_conic &= t1.abs() > 0.1 * dist_between_pts;
    can_make_conic &= t2.abs() > 0.1 * dist_between_pts;

    let knots = [0.0, 1.0];
    if can_make_conic {
        // Make conic
        let mid_pnt = start_pnt + *start_vec * t1;
        let cntrl_poly = [start_pnt, mid_pnt, end_pnt];
        let knot_mult = [3usize, 3];
        let mut weights = [1.0, 1.0, 1.0];
        if (t1 + t2).abs() < EFF_ZERO_SQRT {
            // Make circular arc
            let vec = end_pnt - start_pnt;
            let angle = vec.angle_between(*start_vec)?;
            weights[1] = det::cos(angle);
            BSplineCurve::create_canonical(&CanonicalData {
                dim: curve_dim,
                degree: 2,
                control_points: &cntrl_poly,
                form: BSplineCurveForm::Unspecified,
                knot_multiplicities: &knot_mult,
                knots: &knots,
                knot_type: KnotType::Unspecified,
                weights: Some(&weights),
                trim: None,
            })
        } else {
            // Make parabola: no weights.
            BSplineCurve::create_canonical(&CanonicalData {
                dim: curve_dim,
                degree: 2,
                control_points: &cntrl_poly,
                form: BSplineCurveForm::Unspecified,
                knot_multiplicities: &knot_mult,
                knots: &knots,
                knot_type: KnotType::Unspecified,
                weights: None,
                trim: None,
            })
        }
    } else {
        // Can not make conic curve, create cubic Hermite instead
        // First, Adjust the lengths of direction vectors
        let mut t1 = t1.abs();
        let mut t2 = t2.abs();
        // Don't allow zero-length vectors (coincident control points)
        if t1 < t2 / 10.0 {
            t1 = t2 / 10.0;
        }
        if t2 < t1 / 10.0 {
            t2 = t1 / 10.0;
        }
        let sum = t1 + t2;
        *start_vec *= dist_between_pts * t1 / sum;
        *end_vec *= dist_between_pts * t2 / sum;
        let herm = HermiteCurve::new(start_pnt, *start_vec, end_pnt, *end_vec, curve_dim);
        let cntrl_poly = herm.bezier_points();
        let knot_mult = [4usize, 4];
        BSplineCurve::create_canonical(&CanonicalData {
            dim: curve_dim,
            degree: 3,
            control_points: &cntrl_poly,
            form: BSplineCurveForm::Unspecified,
            knot_multiplicities: &knot_mult,
            knots: &knots,
            knot_type: KnotType::Unspecified,
            weights: None,
            trim: None,
        })
    }
}

/// `sm_AdjustUVOnSeam`: when `uv` lies on a seam of a closed surface (within a
/// thousandth of the domain length), moves it to the other side of the seam if the
/// surface derivative across the seam there points away from `ref_direction` (angle
/// above 90 degrees).
///
/// # Errors
///
/// Those of the derivative evaluation and the angle computations.
pub fn adjust_uv_on_seam(
    k: &Kernel,
    surf: &Surface,
    ref_direction: Vec3,
    uv: &mut Point2,
) -> Result<()> {
    let domain = surf.natural_uv_domain_with_nurb(k)?;
    let min = domain.min();
    let max = domain.max();

    let (_pnt, mut du, mut dv) = surf.evaluate_1st_derivatives(k, *uv, true, true)?;

    if is_closed(k, surf, &domain, SurfParamType::U)? {
        let tolerance_2d = domain.x_length() / 1000.0;
        if (uv.x - min.x).abs() < tolerance_2d {
            let angle = du.angle_between(ref_direction)?;
            if angle > PI / 2.0 {
                uv.x += domain.x_length();
            }
        } else if (uv.x - max.x).abs() < tolerance_2d {
            du = -du; // Backwards from top of domain.
            let angle = du.angle_between(ref_direction)?;
            if angle > PI / 2.0 {
                uv.x -= domain.x_length();
            }
        }
    }

    if is_closed(k, surf, &domain, SurfParamType::V)? {
        let tolerance_2d = domain.y_length() / 1000.0;
        if (uv.y - min.y).abs() < tolerance_2d {
            let angle = dv.angle_between(ref_direction)?;
            if angle > PI / 2.0 {
                uv.y += domain.y_length();
            }
        } else if (uv.y - max.y).abs() < tolerance_2d {
            dv = -dv; // Backwards from top of domain.
            let angle = dv.angle_between(ref_direction)?;
            if angle > PI / 2.0 {
                uv.y -= domain.y_length();
            }
        }
    }

    Ok(())
}

/// The curve of [`create_cubic_rail_rail_interpolant`] from its data: a 2D cubic of two
/// spans from `start_pnt` to `end_pnt`, leaving along `start_tangent` and `end_tangent`
/// (each pointing away from its end; only their directions are read) and bending round
/// `crossing`, where the two rails meet. Its control points are the ends, the crossing,
/// and between them one handle on each tangent line, placed so that its projection on
/// the line from its end to the crossing is `bulge_factor` of that line. So the curve
/// stays inside its control polygon, and it is the same curve from either end.
///
/// Not as upstream (#29150). `sm_CreateCubicRailRailInterpolant` passes degree 2 to
/// `SmBSplineCurve::CreateCanonical` with these five control points and the knot
/// multiplicities 4, 1, 4 of a cubic, and `N_IgesCorrectCrvKnots` then drops the start
/// handle only: the curve depended on which rail it started from. It also scales the
/// handles by the lengths of the tangents it is given, which are first derivatives of
/// the rails' interpolant over its parameter range, not directions: a handle's distance
/// grew with the square of the corner's size and went past the crossing (at the rib tip
/// of #29150 by 14.7 mm, off the face).
///
/// # Errors
///
/// Those of the unitisations (a zero tangent), the angle computations and
/// [`BSplineCurve::create_canonical`].
pub fn cubic_rail_rail_curve(
    start_pnt: Point3,
    start_tangent: Vec3,
    end_pnt: Point3,
    end_tangent: Vec3,
    crossing: Point3,
    bulge_factor: f64,
) -> Result<BSplineCurve> {
    let handle = |end: Point3, tangent: Vec3| -> Result<Point3> {
        let direction = tangent.unitize()?;
        let to_crossing = crossing - end;
        let angle = direction.angle_between(to_crossing)?;
        let len = (bulge_factor * to_crossing.length() / det::cos(angle)).abs();
        Ok(end + direction * len)
    };
    let p1 = handle(start_pnt, start_tangent)?;
    let p2 = handle(end_pnt, end_tangent)?;

    let cntrl_poly = [start_pnt, p1, crossing, p2, end_pnt];
    let knots = [0.0, 0.5, 1.0];
    let knot_mult = [4, 1, 4];
    BSplineCurve::create_canonical(&CanonicalData {
        dim: 2,
        degree: 3,
        control_points: &cntrl_poly,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &knot_mult,
        knots: &knots,
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })
}

/// `smos_CleanUpNoise`: removes floating-point noise up to four decimal places
/// (`1.1300000000007` becomes `1.13`); a value with no such noise is returned
/// unchanged.
#[must_use]
pub fn clean_up_noise(x: f64) -> f64 {
    const NUM_DECIMAL_PLACES: u32 = 4;
    // let   x = dRound + dDecimals
    // where  dRound    = largest integer smaller than x
    // and    dDecimals = the decimals in x.
    let mut tol_scaled = EFF_ZERO * (1.0 + x.abs());
    let mut round = x.floor();
    let mut decimals = x - round;
    let mut incr = 1.0;
    for _ in 1..=NUM_DECIMAL_PLACES {
        // if dDecimals are equal to 1.0
        if 1.0 - decimals < tol_scaled {
            // return integer value (dRound + 1)
            round += incr;
            return round;
        }

        // when dDecimals are equal to 0.0
        if decimals < tol_scaled {
            // return integer value (dRound)
            return round;
        }

        // left shift (base 10) dDecimals so that its largest numeral is now an integer
        incr *= 0.1;
        decimals *= 10.0;
        tol_scaled *= 10.0;
        let one_digit = decimals.floor();
        decimals -= one_digit;
        round += incr * one_digit;
    }
    x // No change
}

/// `sm_CleanupNoise`: [`clean_up_noise`] on both coordinates.
#[must_use]
pub fn cleanup_noise(uv: Point2) -> Point2 {
    Point2::new(clean_up_noise(uv.x), clean_up_noise(uv.y))
}

/// Whether `surface` holds each of `points` within `tol`, inside its domain: at the parameters
/// given with it, or at its foot on the surface sought from there.
pub fn holds_both(
    k: &Kernel,
    surface: &Surface,
    points: [(Point3, Point2); 2],
    tol: f64,
) -> Result<bool> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    for (pnt, uv) in points {
        if surface.evaluate_point(k, uv)?.distance(pnt) < tol {
            continue;
        }
        let on = crate::blend::blend_corner::foot_on_surface(k, surface, pnt, uv)?
            .filter(|&foot| domain.contains_point(foot, 0.0))
            .map(|foot| surface.evaluate_point(k, foot))
            .transpose()?;
        if !on.is_some_and(|on| pnt.distance(on) < tol) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `sm_ExamineNFixFilletGeoms`'s copy of the good fillet's end row (`from_row`) into the
/// end of `bs` the join is at (its first row `to_at_start`, else its last): the whole row
/// where the two are as wide, else only its two end points, reversed where the two
/// geometries run opposite ways (`orient`).
pub fn write_end_row(
    bs: &mut BSplineSurface,
    from_row: &[CPoint],
    to_at_start: bool,
    orient: [OrientType; 2],
) -> Result<()> {
    let from_count = from_row.len().saturating_sub(1);
    let gw = bs.get_or_create_gw_nurb()?;
    let to_count = gw.m();
    let copy_end_points_only = from_count != to_count;
    let row_index = if to_at_start { 0 } else { gw.n() };

    let from_at = |kk: usize| -> Result<CPoint> {
        from_row
            .get(kk)
            .copied()
            .ok_or_else(|| SolidError::invalid_input(OP_EXAMINE, "control net row too short"))
    };
    let [orient0, orient1] = orient;
    if orient0 == orient1 {
        if copy_end_points_only {
            *gw.cpt_mut(row_index, 0)? = from_at(0)?;
            *gw.cpt_mut(row_index, to_count)? = from_at(from_count)?;
        } else {
            for kk in 0..=to_count {
                *gw.cpt_mut(row_index, kk)? = from_at(kk)?;
            }
        }
    } else if copy_end_points_only {
        *gw.cpt_mut(row_index, 0)? = from_at(from_count)?;
        *gw.cpt_mut(row_index, to_count)? = from_at(0)?;
    } else {
        for kk in 0..=to_count {
            *gw.cpt_mut(row_index, kk)? = from_at(to_count - kk)?;
        }
    }
    Ok(())
}

/// The B-spline net of a fillet surface that `IsKindOf(SmBSplineSurface_TYPE)`: a
/// B-spline surface, or the base net of a surface of revolution; a plane never gets
/// here (its degree 1 fails the degree check).
pub fn b_spline_net_mut(surface: &mut Surface) -> Option<&mut BSplineSurface> {
    match surface.kind_mut() {
        SurfaceKind::BSpline(bs) => Some(bs),
        SurfaceKind::SurfOfRevolution(s) => Some(s.base_mut()),
        SurfaceKind::SurfOfExtrusion(s) => Some(s.base_mut()),
        // (the fork's SmProceduralBlend: its net's control points)
        SurfaceKind::ProceduralBlend(pb) => Some(pb.net_mut()),
        // (the fork's SmBallPatch is an SmBSplineSurface too: its net)
        SurfaceKind::BallPatch(pb) => Some(pb.net_mut()),
        _ => None,
    }
}

/// `SmEdge::SetCurve(pCurve, TRUE)` on a pseudo-B-rep rail: the `SM_NO_CHANGE_GEOMETRY`
/// notification clears each edge use's UV trim curve and drop-curve record and resets
/// its cached edge/face gap (its mate's too) and the cached gaps of the edge's vertex
/// uses; then the curve replaces the old one.
pub fn set_rail_curve(brep: &mut Brep, rail: EdgeId, curve: Curve) -> Result<()> {
    for eu in edge_unit::edgeuses(brep, rail, None, None)? {
        let mate_eu = mate(brep, eu)?;
        let rec = brep.edgeuse_mut(eu)?;
        rec.uv_trim_curve = None;
        rec.drop_curve_fail = None;
        rec.max_edge_face_gap.reset();
        let vu = rec.vertexuse;
        if let Some(m) = mate_eu {
            brep.edgeuse_mut(m)?.max_edge_face_gap.reset();
        }
        if let Some(vu) = vu {
            let vu = brep.vertexuse_mut(vu)?;
            vu.vertex_edge_gap.reset();
            vu.vertex_face_gap.reset();
        }
    }
    brep.edge_mut(rail)?.curve = Some(curve);
    Ok(())
}

/// `SmBrep::GetInfiniteRegion` ([`Brep::infinite_region`], unit `topology.brep_p1`):
/// `m_pInfiniteRegion`, which may be NULL.
pub fn infinite_region(brep: &Brep) -> Option<RegionId> {
    brep.infinite_region()
}

/// `SmRegion::GetShells(rShells)` ([`Region::get_shells`](crate::topology::Region::get_shells))
/// with upstream's default `pOptAttributeId = NULL`: no attribute filter, so the
/// attribute lookup is never called.
pub fn region_shells(brep: &Brep, region: RegionId) -> Result<Vec<ShellId>> {
    brep.region(region)?.get_shells(None, |_, _| Ok(false))
}

/// `SmBrep::MakeShellVertexTopology(pRegion, rpShell, rpVertex)`
/// ([`topology::brep::p2::make_shell_vertex_topology`](crate::topology::brep::p2::make_shell_vertex_topology)):
/// the new shell and vertex.
pub fn make_shell_vertex_topology(brep: &mut Brep, region: RegionId) -> Result<(ShellId, VertexId)> {
    crate::topology::brep::p2::make_shell_vertex_topology(brep, Some(region))
}

/// `SmOffsetSurface::Copy(crContext, rpNewSurf)` ([`OffsetSurface::copy`](crate::surface::offset_surface::OffsetSurface::copy);
/// the solver's creation context is the kernel). A solver's offset surface does not own
/// its base (`SmOffsetSurface(d, rSurface, FALSE, ..)`), so the copy shares the base
/// pointer and keeps its [`SurfaceId`](crate::blend::fillet_custom_solver::SurfaceId).
pub fn offset_surface_copy(k: &Kernel, surface: &OffsetSurface) -> Result<OffsetSurface> {
    Ok(OffsetSurface {
        surface: surface.surface.copy(k)?,
        base_id: surface.base_id,
    })
}

/// `SmOffsetSurface::GetNaturalUVDomain`
/// ([`OffsetSurface::natural_uv_domain`](crate::surface::offset_surface::OffsetSurface::natural_uv_domain)).
pub fn offset_natural_uv_domain(surface: &OffsetSurface) -> Extent2d {
    surface.surface.natural_uv_domain()
}

/// `SmSurface::DropCurve(crContext, crDropDomain, cr3DCurve, crInterval, dDistTol,
/// rdMaxDistToSurf, rdDeviation, rUVCurves)` on an offset surface (unit
/// `intersect.surface_drop_lib_p3`): the out-parameters `(rdMaxDistToSurf,
/// rdDeviation, rUVCurves)`.
pub fn offset_surface_drop_curve(
    k: &Kernel,
    surface: &OffsetSurface,
    drop_domain: &Extent2d,
    curve_3d: &Curve,
    interval: &Extent1d,
    dist_tol: f64,
) -> Result<(f64, f64, Vec<Curve>)> {
    // `SmOffsetSurface` does not override `DropCurve`: the general drop
    // (`bKeepAllDropCurves = TRUE`, no fail record) runs on the offset surface as a
    // surface; the port's drop takes a `Surface`, so it runs on a copy of the offset.
    let as_surface = Surface::from(surface.surface.copy(k)?);
    let dropped = as_surface.drop_curve::<NoObject>(
        k,
        drop_domain,
        curve_3d,
        interval,
        dist_tol,
        true,
        None,
        true,
    )?;
    Ok((
        dropped.max_drop_to_surf,
        dropped.max_approx_dev,
        dropped.uv_curves,
    ))
}

/// `JoinVertsByCapping`: when the end of `uv_curve1` (at its max parameter, or min when
/// `orient1` is opposite) and the end of `uv_curve2` (likewise with `orient2`) do not
/// coincide on the fillet surface, fills the gap with up to three iso-parameter UV
/// lines (to the U domain boundary on curve 1's side, along it, and back to curve 2),
/// each lifted to a 3D curve at `this_approx_tol_3d`; the new UV curves, 3D curves and
/// `SM_OT_SAME` orientations are appended to the three lists.
///
/// # Errors
///
/// Those of the curve evaluations, the line creation and [`Surface::lift_curve`].
pub fn join_verts_by_capping(
    k: &Kernel,
    this_approx_tol_3d: f64,
    surface: &Surface,
    uv_curve1: &Curve,
    orient1: OrientType,
    uv_curve2: &Curve,
    orient2: OrientType,
    curves_3d: &mut Vec<Curve>,
    uv_curves: &mut Vec<Curve>,
    orients: &mut Vec<OrientType>,
) -> Result<()> {
    // locals
    let ivl1 = uv_curve1.natural_interval();
    let ivl2 = uv_curve2.natural_interval();
    let t_val1 = if orient1 == OrientType::Opposite {
        ivl1.min()
    } else {
        ivl1.max()
    };
    let t_val2 = if orient2 == OrientType::Opposite {
        ivl2.min()
    } else {
        ivl2.max()
    };
    let domain = surface.natural_uv_domain_with_nurb(k)?;

    // let sUV1 = UVTrimCurve1 UV endPoint
    let pnt = uv_curve1.evaluate_point(k, t_val1)?;
    let uv1 = Point2::new(pnt.x, pnt.y);

    // let sUV4 = UVTrimCurve2 UV endPoint
    let pnt = uv_curve2.evaluate_point(k, t_val2)?;
    let uv4 = Point2::new(pnt.x, pnt.y);

    // let sUV2 = UVTrimCurve1->EndPoint moved to Surface V_Dir domain boundary
    // let sUV3 = UVTrimCurve2->EndPoint moved to Surface V_Dir domain boundary
    let uv2 = Point2::new(
        if orient1 == OrientType::Opposite {
            domain.u_min()
        } else {
            domain.u_max()
        },
        uv1.y,
    );
    let uv3 = Point2::new(uv2.x, uv4.y);

    for (a, b) in [(uv1, uv2), (uv2, uv3), (uv3, uv4)] {
        // when the gap is more than tol, make a curve to fill it
        if a.distance(b) > EFF_ZERO_SQRT {
            // create a isoParameter UV Line
            let uv_curve = Curve::from(BSplineCurve::create_line_segment(
                2,
                Point3::new(a.x, a.y, 0.0),
                Point3::new(b.x, b.y, 0.0),
            )?);

            // let p3DCurve = SurfaceProjection of new UV Line
            let lifted = surface.lift_curve(
                k,
                &domain,
                &uv_curve,
                &uv_curve.natural_interval(),
                // the double converts to LiftCurve's SmApproxTol3d parameter
                approx_tol3d(k, this_approx_tol_3d),
                false,
            )?;

            // add the curves to the output arrays
            uv_curves.push(uv_curve);
            curves_3d.push(lifted.curve);
            orients.push(OrientType::Same);
        }
    }

    Ok(())
}

/// Whether the UV point carries the "unset" marker `-SM_BIG_DOUBLE` (or below).
fn is_unset_uv(uv: Point2) -> bool {
    uv.x <= -BIG_DOUBLE || uv.y <= -BIG_DOUBLE
}

/// `sm_CheckSeamOut`: when `uv` is outside the surface's natural domain (by more than
/// `tol`) in a closed direction of `closure`, moves it in by one period and returns
/// `true`; an unset `uv` or no closure returns `false`.
#[must_use]
pub fn check_seam_out(surf: &Surface, uv: &mut Point2, tol: f64, closure: SurfParamType) -> bool {
    if closure == SurfParamType::Neither {
        return false;
    }
    if is_unset_uv(*uv) {
        return false;
    }

    // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
    let dom = surf.natural_uv_domain_if_built();

    if dom.contains_point(*uv, tol) {
        return false;
    }

    let mut ret = false;

    if closure == SurfParamType::U || closure == SurfParamType::Both {
        let dom_u = dom.u_interval();
        if uv.x < dom_u.min() - tol {
            uv.x += dom_u.length();
            ret = true;
        }
        if uv.x > dom_u.max() + tol {
            uv.x -= dom_u.length();
            ret = true;
        }
    }

    if closure == SurfParamType::V || closure == SurfParamType::Both {
        let dom_v = dom.v_interval();
        if uv.y < dom_v.min() - tol {
            uv.y += dom_v.length();
            ret = true;
        }
        if uv.y > dom_v.max() + tol {
            uv.y -= dom_v.length();
            ret = true;
        }
    }

    ret
}

/// `sm_CheckSeamOn`: when `uv` is on a domain boundary (within `tol`) that is a seam
/// (a closed direction of `closure`), moves it to the other side of the seam and
/// returns `true`; an unset `uv` or no closure returns `false`.
#[must_use]
pub fn check_seam_on(surf: &Surface, uv: &mut Point2, tol: f64, closure: SurfParamType) -> bool {
    if closure == SurfParamType::Neither {
        return false;
    }
    if is_unset_uv(*uv) {
        return false;
    }

    // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
    let dom = surf.natural_uv_domain_if_built();

    let mut ret = false;

    if closure == SurfParamType::U || closure == SurfParamType::Both {
        let dom_u = dom.u_interval();
        if (uv.x - dom_u.min()).abs() < tol {
            uv.x = dom_u.max();
            ret = true;
        } else if (uv.x - dom_u.max()).abs() < tol {
            uv.x = dom_u.min();
            ret = true;
        }
    }

    if closure == SurfParamType::V || closure == SurfParamType::Both {
        let dom_v = dom.v_interval();
        if (uv.y - dom_v.min()).abs() < tol {
            uv.y = dom_v.max();
            ret = true;
        } else if (uv.y - dom_v.max()).abs() < tol {
            uv.y = dom_v.min();
            ret = true;
        }
    }

    ret
}

/// `sm_IsOrderCorrect`: whether the intersection point at `idx1` points towards the one
/// at `idx2` (the 3D tangent at `idx1` has a positive dot product with the chord).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an index past the slice.
pub fn is_order_correct(tsect_pnts: &[TsectPnt], idx1: usize, idx2: usize) -> Result<bool> {
    let tsp1 = tsect_pnts
        .get(idx1)
        .ok_or_else(|| SolidError::invalid_input(OP_ORDER, "index 1 out of range"))?;
    let tsp2 = tsect_pnts
        .get(idx2)
        .ok_or_else(|| SolidError::invalid_input(OP_ORDER, "index 2 out of range"))?;

    let diff = tsp2.crv_pos() - tsp1.crv_pos();
    let tan = tsp1.crv_deriv();

    Ok(diff.dot(tan) > 0.0)
}

/// `sm_SetSurfaceClosure`: the surface's closure over `domain`: `U`, `V`, `Both` or
/// `Neither`.
///
/// # Errors
///
/// Those of the closure tests.
pub fn set_surface_closure(k: &Kernel, surf: &Surface, domain: &Extent2d) -> Result<SurfParamType> {
    let mut ret = SurfParamType::Neither;

    if is_closed(k, surf, domain, SurfParamType::U)? {
        ret = SurfParamType::U;
    }
    if is_closed(k, surf, domain, SurfParamType::V)? {
        ret = if ret == SurfParamType::Neither {
            SurfParamType::V
        } else {
            SurfParamType::Both
        };
    }

    Ok(ret)
}

/// A defect ([`BlendFailure::Defect`]) with the status `SM_ERR` of the `SER` it replaces.
#[track_caller]
pub fn defect(op: &'static str, why: &'static str) -> SolidError {
    SolidError::blend(op, BlendFailure::Defect { why })
}

/// A defect ([`BlendFailure::Defect`]) of an object the kernel built and that is not
/// there, with the status `SM_ERR_NULL_POINTER` of the `NER` it replaces.
#[track_caller]
pub fn broken_link(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// The face a fillet surface was transferred to has no surface in the `owner` body the
/// caller passed: the caller removed it after `MakeFaceBrep`, so a check of the caller's
/// input ([`BlendFailure::BoundSurfaceRemoved`] at the face, status
/// `SM_ERR_NULL_POINTER`), as for the insertion's stale surface binding.
#[track_caller]
fn bound_surface_removed(face: FaceId) -> SolidError {
    Failure::new(OP_FILLET_SURFACE, BlendFailure::BoundSurfaceRemoved)
        .at(EntityRef::Face(face))
        .into_error()
}

/// The caller passed no solver where a geometry without its own offset surface needs
/// the solver's: the geometry and its solvers are the caller's arguments (`FilletGeom::new`
/// takes no solver), so a check of the caller's set-up
/// ([`BlendFailure::FilletSetUpInvalid`] of [`FilletSetUp::RailOffsetSurface`], status
/// `SM_ERR_NULL_POINTER` of the `NULL` upstream dereferences).
#[track_caller]
pub fn no_solver_passed(op: &'static str) -> SolidError {
    Failure::new(
        op,
        BlendFailure::FilletSetUpInvalid(FilletSetUp::RailOffsetSurface),
    )
    .into_error()
}

/// Why a corner id resolves to no corner ([`CornerLookup::corner`]).
pub const CORNER_NOT_RECORDED: &str = "the corner id is neither the running corner nor a corner \
     the executive or the table holds, though every corner id a fillet vertex or edge keeps \
     was set when the kernel made that corner";
/// Why the pseudo B-rep has no infinite region.
pub const NO_INFINITE_REGION: &str = "the pseudo B-rep has no infinite region, though \
     FilletBrep::new makes one in every pseudo B-rep";
/// Why the infinite region has no shell.
pub const NO_SHELL_AFTER_MAKE: &str = "the infinite region has no shell, though one was just made \
     in it because it had none";
/// Why a rail has no curve classification.
pub const RAIL_NOT_CLASSIFIED: &str = "the rail has no curve classification, though every caller \
     sets the rail's classification before it classifies with it";
/// Why a fillet vertex has no classification object.
pub const VERTEX_NOT_CLASSIFIED: &str = "the fillet vertex has no classification object, though \
     the kernel takes the vertex's type from what it classified the vertex to";
/// Why an edge use has no edge.
pub const EU_NO_EDGE: &str = "an edge use has no edge, though the kernel links every edge use to \
     its edge";
/// Why the edge a vertex is classified to has no curve.
pub const CLASS_EDGE_NO_CURVE: &str = "the body's edge the fillet vertex is classified to has no \
     curve, though the classification found the vertex on that curve";
/// Why an intersection solution has no parameter.
pub const SOLUTION_NO_PARAMETER: &str = "the curve/surface intersection's first solution has no \
     curve parameter, though the intersection writes one into every solution";
/// Why a vertex use has no edge use.
pub const VU_NO_EU: &str = "a use of the fillet vertex belongs to no edge use, though the callers \
     ask only about vertices at the ends of live fillet edges, whose uses belong to edge uses";
/// Why an edge use has no vertex use.
pub const EU_NO_VU: &str = "an edge use has no vertex use, though the kernel makes every edge use \
     with its vertex use";
/// Why a vertex use has no vertex.
pub const VU_NO_VERTEX: &str = "a vertex use has no vertex, though the kernel makes every vertex \
     use at its vertex";
/// Why a fillet edge has no primary edge use.
pub const FE_NO_PRIMARY_EU: &str = "a fillet edge has no primary edge use, though the kernel makes \
     every fillet edge with its edge uses";
/// Why an edge use has no mate.
pub const EU_NO_MATE: &str = "an edge use of a fillet edge has no mate, though the kernel makes the \
     edge uses of a fillet edge in mated pairs";
/// Why a fillet edge has no curve when its B-rep edge is looked for.
pub const FE_NO_CURVE: &str = "the fillet edge has no curve, though the edge map is built only \
     after every fillet edge's curve is calculated";
/// Why an edge of the fillet B-rep has no curve.
pub const BREP_EDGE_NO_CURVE: &str = "an edge of the fillet B-rep has no curve, though the B-rep's \
     faces are made from fillet surfaces whose boundary edges all carry curves";
/// Why a geometry has no rail.
pub const GEOM_NO_RAIL: &str = "the fillet geometry has no rail at that index, though the solver \
     makes every geometry with its two rails";
/// Why the face of a mate vertex has no surface.
const MATE_FACE_NO_SURFACE: &str = "the face the mate vertex is classified to has no surface, \
     though the classification found the vertex on that surface";
/// Why a B-spline class surface's NURB form is of another kind.
const MATE_KIND_CHECKED: &str = "the surface's form with its NURB is of none of the kinds whose \
     extension is evaluated, though the surface just passed the test of those kinds";
/// Why the surface cache a point drop needs is not there.
const NO_SURFACE_CACHE: &str = "the surface cache the point drops solve on could not be built \
     (the cause says why), though the surface is a fillet or face surface the kernel evaluates \
     elsewhere";
/// Why a vector dropped into a surface's UV space is not there.
const NO_DROPPED_VECTOR: &str = "the drop of one vector into the surface's UV space succeeded \
     but returned none, though the drop returns one vector for each vector given";
/// Why a solver lacks an edge use.
pub const SOLVER_NO_EU: &str = "the solver lacks one of its two edge uses, though every solver is \
     made on the two edge uses of the edge it blends";
/// Why a solver's edge use has no face.
pub const SOLVER_EU_NO_FACE: &str = "an edge use of the solver has no face, though a solver is made \
     only on the edge uses of the two faces that meet at its edge";
/// Why the face of a solver's edge use has no surface.
pub const SOLVER_FACE_NO_SURFACE: &str = "the face of the solver's edge use has no surface, though \
     the solver made its offset surface from that face's surface";
/// Why the stepped-off point has no foot on the face's surface.
pub const STEPOFF_NO_FOOT: &str = "the closest-point solve of the stepped-off point on the face's \
     surface found nothing, though a closest point over the face's bounded UV domain always \
     exists";
/// Why the face to classify a point on has no surface.
const CLASSIFY_FACE_NO_SURFACE: &str = "the face a fillet vertex is classified against has no \
     surface, though the callers pass a face of the body the vertex was classified to and its \
     piece split off it, both made with the original face's surface";
/// Why a solver has no edge use at a rail's index.
pub const RAIL_INDEX_NO_EU: &str = "the solver has no edge use at the rail index \
     FindIndexOfRailOnFace returned, though that index names one of the solver's two edge \
     uses";
/// Why a rail index is past the two rails.
pub const RAIL_INDEX_PAST: &str = "the rail index is past the solver's two rails, though \
     FindIndexOfRailOnFace returns 0 or 1";
/// Why a geometry has no fillet surface.
pub const GEOM_NO_SURFACE: &str = "the fillet geometry has no fillet surface, though the solver \
     gives every geometry its surface before the joins between geometries are examined";
/// Why both fillet surfaces of a join need adjusting.
pub const BOTH_NEED_ADJUSTING: &str = "the ends of both fillet surfaces at the join are farther \
     than the distance tolerance from the corner's section vertices, though the kernel built \
     the surfaces and the vertices from the same solve, so one surface at least ends on them";
/// Why a solver has no offset surface.
pub const SOLVER_NO_OFFSET_SURFACE: &str = "the solver has no offset surface for the rail, though \
     the solver makes both offset surfaces before it traces its geometries";
/// Why a rebuilt rail has no curve.
pub const REBUILT_RAIL_NO_CURVE: &str = "the rebuilt rail has no curve, though its iso curve was set \
     just before";
