// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::face::p3::*;
pub(crate) use ::solidcore_geometry4::topology::face::p3::*;
pub(crate) use ::solidcore_geometry6::topology::face::p3::*;
pub(crate) use ::solidcore_geometry7::topology::face::p3::*;
pub(crate) use ::solidcore_geometry8::topology::face::p3::*;
pub(crate) use ::solidcore_brep1::topology::face::p3::*;
use crate::methods::*;

use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::curve::composite_curve::CompositeCurve;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::check_memo;
use crate::geom::content::{ContentId, Digest};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, MAX_TREES};
use crate::geom::tol::{xsect_tol3d, xsect_tol_3d_from_zones};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::heal::face_props::{FaceProps, LoopObject, PropStage, Tri};
use crate::intersect::curve_class::p1::{CurveClassification, SourceReach};
use crate::intersect::curve_class::p5::ExtractOptions;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::mass::loop_area::{loop_area_sign, LoopAreaSign};
use crate::mass::loop_moments::{
    pieces_length, projected_area_sign, sign_cuts, CoordinatePlane, LoopPiece,
};
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::{BrepFaceServices, FaceCaches, SideObject, SidedFaceServices};
use crate::query::face::p2 as qf2;
use crate::surface::normal_cone::intersection_reach;
use crate::surface::surface::p1::map_to_2d;
use crate::surface::surface::p2::{smos_max, TsectCurveType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::topology as topo;
use crate::topology::topology_traverser::face_edges;
use crate::topology::vertex;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, BrepId, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseId, VertexId, VertexuseId,
};
use std::collections::BTreeMap;

pub(crate) use crate::topology::topology_traverser::has_lamina_edge;

/// `GetEdges(sEdges, NULL, TRUE)`: the edges of the outer loop only.
fn outer_loop_edges(b: &Brep, f: FaceId) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, f, None, true, None)
}

/// `new SmCurveClassification(pCurve, sInterval, pUVCurve, sSrcZoneTol3d)`.
pub fn curve_classification<O: ClassObject + 'static>(
    k: &Kernel,
    curve: O,
    interval: &Extent1d,
    uv_curve: Option<O>,
    src_zone_tol_3d: f64,
) -> Result<CurveClassification<O>> {
    // the remaining constructor arguments default: no interval storage, the curve not
    // owned and current, no surfaces, no topology intersector
    CurveClassification::with_curve(
        k,
        &crate::intersect::curve_class::ClassificationInit {
            curve: Some(curve),
            interval: *interval,
            uv_curve,
            src_zone_tol_3d,
            opt_data_size: 0,
            is_curve_owned: false,
            is_curve_current: true,
            surface1: None,
            surface2: None,
            uv_curve2: None,
            ti: None,
        },
    )
}

/// `GetSurface()->CoincidenceCheck(other, tol, rbAreCoincident, rdDist, FALSE, ..)`:
/// whether the surfaces coincide and their largest distance.
pub fn coincidence_check(
    k: &Kernel,
    surface: &Surface,
    other: &Surface,
    tol: f64,
) -> Result<(bool, f64)> {
    let c = surface.coincidence_check(k, other, tol, false)?;
    Ok((c.are_coincident, c.max_distance))
}

/// `pFace->Point3DClassify(sPoint, tol, TRUE, sPC)` of a face of a B-rep lent mutably
/// (the classification makes the face's trimmed cache and UV trim curves on it): the
/// point's class. A failed classification is returned (upstream ignores its status and
/// reads `SM_PC_UNKNOWN`; the fork passes it on, tangency-labs/smlib 6997962). Also the
/// test of a planar section's touch points
/// ([`crate::topology::brep::planar_section::create_planar_section_curves`]).
pub fn point_3d_classify(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    point: Point3,
    tol: f64,
) -> Result<PointClassType> {
    let mut pc = PointClassification::<EntityRef>::new(tol);
    crate::query::face::p1::point_3d_classify(
        k,
        b,
        f,
        point,
        tol,
        true,
        &mut pc,
        crate::query::face::p1::Point3dClassifyOptions::default(),
    )?;
    Ok(pc.point_class())
}

// ---- small accessors ----------------------------------------------------------------------

/// Not upstream: how far across itself the intersection curve `curve` of the two faces'
/// surfaces is known over `interval` (docs/booleans.md, "Seams and poles"): the tolerance
/// over the sine of the least angle between the surfaces along it, enclosed
/// ([`intersection_reach`]), or unbounded where none is proved. Read only where it
/// decides something, a face with a seam; a face without one meets the curve at its
/// boundary edges, within both tolerances.
pub fn intersection_curve_reach(
    k: &Kernel,
    faces: [(&Brep, FaceId); 2],
    curve: &Curve,
    interval: &Extent1d,
    tolerance: f64,
    seams: [Option<bool>; 2],
) -> Result<SourceReach> {
    // (#18705) the faces' seams as found once for the face pair; a face whose edges
    // could not be read is scanned here, failing as before
    let mut seam = false;
    for ((b, f), known) in faces.into_iter().zip(seams) {
        if let Some(known) = known {
            seam = seam || known;
            continue;
        }
        for e in face_edges(b, f)? {
            k.work_counters.add_seam_test();
            seam = seam || edge::face_on_both_sides(b, e, f)?;
        }
    }
    if !seam {
        return Ok(SourceReach::Unbounded);
    }
    let [(b1, f1), (b2, f2)] = faces;
    let reach = intersection_reach(
        k,
        curve,
        interval,
        surface_of(b1, f1)?,
        surface_of(b2, f2)?,
        tolerance,
    )?;
    Ok(reach.map_or(SourceReach::Unbounded, SourceReach::Across))
}

// ---- lamina tests ---------------------------------------------------------------------------

/// `IsLamina`: whether every edge of the face is lamina (`true` for a face without
/// edges).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for missing
/// topology links (those of the edge walk).
pub fn is_lamina(b: &Brep, f: FaceId) -> Result<bool> {
    let edges = face_edges(b, f)?;

    // Check each edge, returning False if any non-lamina edge is found.
    for e in edges {
        if !eu1::edge_is_lamina(b, e)? {
            return Ok(false);
        }
    }

    // arrive here when all face->Edges are lamina
    Ok(true)
}

/// `HasConsecutiveLaminaEdges`: whether two consecutive edges of the outer loop
/// (wrapping from the last to the first) are lamina.
///
/// # Errors
///
/// [`SolidError::Unported`]: `SmFace::GetEdges` of the outer loop (`topology.face_p4`).
pub fn has_consecutive_lamina_edges(b: &Brep, f: FaceId) -> Result<bool> {
    // JGU: taking advantage of GWC 603 updates. Not actually bug 603
    let edges = outer_loop_edges(b, f)?;
    let mut first_edge = false;
    let mut prior_edge = false;

    let Some(&first) = edges.first() else {
        return Ok(false);
    };

    // Check first edge
    if eu1::edge_is_lamina(b, first)? {
        first_edge = true;
        prior_edge = true;
    }

    // Check edges 1 to end
    for &e in edges.iter().skip(1) {
        if eu1::edge_is_lamina(b, e)? {
            if prior_edge {
                // Previous edge was lamina, so 2 in a row
                return Ok(true);
            }
            prior_edge = true;
        } else {
            prior_edge = false; // Reset SmBoolean, since not lamina
        }
    }

    // check first and last edge
    if first_edge && prior_edge {
        return Ok(true);
    }

    // arrive here when adjacent edges not lamina
    Ok(false)
}

/// Every face of `b` whose tolerance is below the body's (not upstream), raised to it with its
/// edges ([`set_tolerance`], tolerances only grow): the check holds a face's tolerance at the
/// body's or above (`SmBrep` Test #6). A body whose tolerance an offset raised to cover a net it
/// fitted coarser (a runaway fit of an imported loft's offset) keeps its other faces, the ones
/// the operation copied from its input, at the tolerance they had; this states them at the
/// body's. No face of a body whose faces already are is touched.
///
/// # Errors
///
/// Those of the face walk and [`set_tolerance`].
pub fn raise_faces_to_body_tolerance(b: &mut Brep) -> Result<()> {
    let body = b.tolerance();
    for f in crate::topology::brep::p1::faces(b, None)? {
        if b.face(f)?.tolerance < body {
            set_tolerance(b, f, body, true, true)?;
        }
    }
    Ok(())
}

/// `delete pFace`: `~SmFace` notifies `SM_NO_DESTRUCTION` (`Notify(op, this, NULL,
/// NULL)` through the face's context, `GetContext()`: the environment's, else `k`'s;
/// no trim cache), whose status it ignores ([`SolidError::Unported`] propagates); the
/// surface it owns is dropped with its record; `~SmAObject` (`ClearAttributes`)
/// removes it from every attribute it uses.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; the notification's
/// [`SolidError::Unported`]; those of `ClearAttributes`.
pub fn destroy(k: &mut Kernel, b: &mut Brep, f: FaceId, env: &mut NotifyEnv<'_>) -> Result<()> {
    b.face(f)?;
    let this = (env.key_of)(EntityRef::Face(f));
    edge::with_object_context(k, env, |n| {
        ignore_status(notify(
            b,
            f,
            n,
            None,
            NotifyOperation::Destruction,
            [Some(this), None, None],
        ))
    })?;
    b.remove_face_record(f)?;
    env.attributes.clear_attributes(this.key)
}

// ---- composites ---------------------------------------------------------------------------

/// `CreateComposites`: one closed composite curve per loop of the face use with
/// orientation `SM_OT_SAME`, made of copies of the loop's 3D edge curves with their
/// senses (`false` for an edge use running opposite to its loop). The B-rep is mutable:
/// `CreateCurvesFromFace` may create missing UV trim curves.
///
/// # Errors
///
/// Those of [`face2::create_curves_from_face`] (including [`SolidError::Unported`] for
/// edge loops); [`SolidError::InvalidInput`] when the loop counts exceed the curves or
/// orientations returned (upstream reads past them).
pub fn create_composites(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<Vec<CompositeCurve>> {
    Ok(create_composites_with_edges(k, b, f)?
        .into_iter()
        .map(|(composite, _)| composite)
        .collect())
}

/// [`create_composites`], each composite with the edge of each of its segments, in
/// segment order (not upstream: the skin's face sources, tangency-labs/solidcore#3139).
///
/// # Errors
///
/// Those of [`create_composites`].
pub fn create_composites_with_edges(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
) -> Result<Vec<(CompositeCurve, Vec<EdgeId>)>> {
    // init output
    let mut composites = Vec::new();

    // Create List of Curves from Face Loops
    let fc = face2::create_curves_from_face(k, b, f, OrientType::Same, true, false)?;
    let mut curves = fc.curves_3d.unwrap_or_default().into_iter();
    let mut edges = fc.edges.into_iter();

    // for every loop
    let mut count = 0usize;
    for &num_crv in &fc.curve_loops {
        let mut senses = Vec::new();
        let mut loop_curves = Vec::new();
        let mut loop_edges = Vec::new();

        // for every edge in the loop
        for _ in 0..num_crv {
            let curve = curves
                .next()
                .ok_or_else(|| null("CreateComposites: fewer curves than loop edges"))?;
            let orient = fc
                .curve_orients
                .get(count)
                .copied()
                .ok_or_else(|| null("CreateComposites: fewer orientations than curves"))?;
            count += 1;

            // build Curve and Senses array
            loop_curves.push(curve);
            senses.push(orient != OrientType::Opposite);
            // (the edges add no failure: a caller checks there is one per segment)
            loop_edges.extend(edges.next());
        }

        // build CompositeCurve
        composites.push((
            CompositeCurve::with_curves(3, loop_curves, true, Some(&senses), None)?,
            loop_edges,
        ));
    }

    // all done
    Ok(composites)
}

/// [`compute_loop_orientation`] with `do_3d_loop_computation` (`TRUE`), which reads the
/// B-rep only: the UV trim curves are neither used nor made.
///
/// # Errors
///
/// As [`compute_loop_orientation`].
pub fn compute_loop_orientation_3d(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    l: LoopId,
    mut uv_bounds: Option<&mut Extent2d>,
) -> Result<OrientType> {
    // init output
    if let Some(bounds) = uv_bounds.as_deref_mut() {
        *bounds = Extent2d::new();
    }

    // get Loopuses
    let (lu1, _lu2) = lu1::loop_loopuses(b, l)?;

    // VertexLoops are InnerLoops
    if lu1::is_vertex_loopuse(b, lu1)? {
        return Ok(OrientType::Opposite);
    }
    let edgeuses = lu1::edgeuses(b, lu1, None, None)?;
    loop_orientation_3d(k, b, f, &edgeuses, uv_bounds)
}

// ---- degeneracy ---------------------------------------------------------------------------

/// The geometry behind the edge handles of [`is_degenerate`]'s classifications.
pub struct EdgeGeometry<'a> {
    b: &'a Brep,
}

impl ClassGeometry<EntityRef> for EdgeGeometry<'_> {
    fn curve(&self, o: EntityRef) -> Option<&Curve> {
        match o {
            EntityRef::Edge(e) => self.b.edge(e).ok()?.curve.as_ref(),
            _ => None,
        }
    }
    fn surface(&self, o: EntityRef) -> Option<&Surface> {
        match o {
            EntityRef::Face(f) => self.b.face(f).ok()?.surface.as_ref(),
            _ => None,
        }
    }
    fn volume(&self, _o: EntityRef) -> Option<&Volume> {
        None
    }
    fn point(&self, o: EntityRef) -> Option<Point3> {
        match o {
            EntityRef::Vertex(v) => Some(self.b.vertex(v).ok()?.point),
            _ => None,
        }
    }
    // the handles are the face's B-rep entities: the topology members
    // (`SmEdge::GetTolerance`, ...) read them there
    fn topology_entity(&self, o: EntityRef) -> Option<(&Brep, EntityRef)> {
        Some((self.b, o))
    }
    fn topology_handle(&self, e: EntityRef) -> Option<EntityRef> {
        Some(e)
    }
}

/// The curve objects of [`is_degenerate`]'s coincidence solutions (upstream passes the
/// edge curves): their natural intervals.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveHandle(Extent1d);

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }
    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

/// `IsClosedSurfaceWithVertexLoops`: whether the face is a whole closed surface whose
/// only boundaries are isolated vertex loops (closed in U and V, or closed in one
/// direction with poles at both ends of the other). Isolated vertices do not trim a
/// closed surface to a smaller patch. `opt_face_props` (upstream default `None`) gives
/// the cached closure when it describes this face and stage 2 has set it.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the loop use queries, the
/// closure tests and the singularities.
pub fn is_closed_surface_with_vertex_loops<O: LoopObject + 'static>(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    opt_face_props: Option<&FaceProps<O>>,
) -> Result<bool> {
    let Some(fu) = b.face(f)?.faceuse else {
        return Ok(false);
    };
    let Some(surface) = face2::surface(b, f)? else {
        return Ok(false);
    };
    let loopuses = &b.faceuse(fu)?.loopuses;
    if loopuses.is_empty() {
        return Ok(false);
    }
    for &lu in loopuses {
        if !lu1::is_vertex_loopuse(b, lu)? {
            return Ok(false);
        }
    }

    // Stage 2 sets closure before calling HasSeamProblem, while its stage is 2a.
    if let Some(props) = opt_face_props {
        if props.face == Some(f)
            && props.has_surface
            && props.prop_stage >= PropStage::Stage2A
            && props.closed_surf != Tri::Unsure
        {
            return Ok(props.closed_surf == Tri::True);
        }
    }

    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let face_tol = face2::tolerance(b, f)?;
    let xsect_tol = xsect_tol_3d_from_zones(k, face_tol, face_tol);
    let closed_u = surface
        .is_closed(k, &domain, SurfParamType::U, Some(xsect_tol), false)?
        .0;
    let closed_v = surface
        .is_closed(k, &domain, SurfParamType::V, Some(xsect_tol), false)?
        .0;
    let poles = surface
        .get_singularities_of_face(k, face_tol, false, false)?
        .singular;

    Ok((closed_u && closed_v)
        || (closed_u && (poles & SS_VMIN) != 0 && (poles & SS_VMAX) != 0)
        || (closed_v && (poles & SS_UMIN) != 0 && (poles & SS_UMAX) != 0))
}

/// `IsDegenerate`: whether every edge of the face is degenerate or completely
/// coincident with other edges of the face (all its boundaries within tolerance of
/// other boundaries). Unless `skip_quick_check`, a point stepped `2 * tol` into the
/// face from the first non-degenerate edge that classifies inside the face proves it
/// non-degenerate. `opt_zone_tol_3d` replaces the edge (and step) tolerances. Upstream
/// defaults: `false`, `None`.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for an edge
/// without curve; those of the degeneracy tests; [`SolidError::Unported`] (the
/// classification of a curve, `intersect.curve_class_p4`; `NormalizedEvaluate`;
/// `InsertTopologyIntersections`). A failing coincidence check returns `false`, as
/// upstream.
#[allow(clippy::too_many_lines)] // one upstream routine
pub fn is_degenerate(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    skip_quick_check: bool,
    opt_zone_tol_3d: Option<f64>,
) -> Result<bool> {
    // A missing natural boundary does not make the retained closed surface a sliver.
    if is_closed_surface_with_vertex_loops::<EntityRef>(k, b, f, None)? {
        return Ok(false);
    }

    // return value
    let mut face_degenerate = true;

    // locals
    let mut non_degen_edgeuse: Option<EdgeuseId> = None;

    // get Face->edges
    let edges = face_edges(b, f)?;
    let mut classify: Vec<Option<CurveClassification<EntityRef>>> = Vec::new();

    // for every edge - check for degeneracy
    for &e in &edges {
        let interval = b.edge(e)?.interval;
        let edge_tol = b.edge(e)?.tolerance;
        let zone_tol = opt_zone_tol_3d.unwrap_or(edge_tol);

        // when edge is degenerate - its classification is NULL
        if edge_curve(b, e)?.is_degenerate(k, zone_tol, Some(&interval))? {
            classify.push(None);
        } else {
            classify.push(Some(curve_classification(
                k,
                EntityRef::Edge(e),
                &interval,
                None,
                edge_tol,
            )?));

            // init pNonDegenEdgeuse with 1st NonDegen Edge->Edgeuse connected to this face
            if non_degen_edgeuse.is_none() {
                non_degen_edgeuse = edge::upward_edgeuse_of_face(b, e, Some(f))?;
            }
        }
    }

    // no work - all Face->edges are degen
    let Some(non_degen_eu) = non_degen_edgeuse else {
        return Ok(true);
    };

    // 1st quick check - Step into face by 2*tol from 1st NonDegenEdge NearMidPt
    if !skip_quick_check {
        let face_zone_tol = face2::tolerance(b, f)?;
        let non_degen_edge = eu1::edge(b, non_degen_eu)?
            .ok_or_else(|| null("IsDegenerate: edge use without edge"))?;
        let edge_zone_tol = b.edge(non_degen_edge)?.tolerance;

        // evaluate pNonDegenEdgeuse OffsetIntoFace pt near EdgeMidPoint
        if let Some((uv_pt, uv_deriv)) =
            ignored(normalized_evaluate(k, b, non_degen_eu, 0.51, true, true))?
        {
            let uv_deriv = uv_deriv.unwrap_or(Vec3::UNDEF);
            // Rotate the UV derivative 90 degrees CCW: points 'inside' face.
            let mut uv_deriv = Vec3::new(-uv_deriv.y, uv_deriv.x, uv_deriv.z);

            // We have to get the magnitude of this vector in 3d.
            let uv_2d = Point2::new(uv_pt.x, uv_pt.y);
            let eval = ignored(surface_of(b, f)?.evaluate_1st_derivatives(k, uv_2d, false, false))?;
            if let Some((_srf_pt, su, sv)) = eval {
                // get 3d vector from edge pointing into face - sized to Edge 1st Deriv
                let vec_3d = su * uv_deriv.x + sv * uv_deriv.y;
                let len_3d = vec_3d.length();

                // when 3d vector length is larger than FaceZoneTol3d - resize it to
                // 2*FaceZoneTol3d and classify
                if len_3d > face_zone_tol {
                    uv_deriv *= match opt_zone_tol_3d {
                        Some(t) => 2.0 * t / len_3d,
                        None => 2.0 * face_zone_tol / len_3d,
                    };
                    let uv_test_pt = Point2::new(uv_pt.x + uv_deriv.x, uv_pt.y + uv_deriv.y);
                    let mut pc = PointClassification::<EntityRef>::new(face_zone_tol);
                    let classified = ignored(qf2::point_classify(
                        k,
                        b,
                        f,
                        uv_test_pt,
                        &mut pc,
                        qf2::PointClassifyOptions {
                            src_zone_tol_3d: edge_zone_tol,
                            do_boundary_intersections: false,
                            use_uv_classification: true,
                            ..qf2::PointClassifyOptions::default()
                        },
                    ))?;

                    // if the point classify is in the face - the face is not degenerate
                    if classified.is_some() && pc.point_class() == PointClassType::Face {
                        return Ok(false);
                    }
                }
            }
        }
    }

    // arrive here: Quick check was skipped or failed to identify the face as
    // NonDegenerate - find and mark every nonDegenerate edge/edge coincidence
    let mut coincidences = vec![false; edges.len()];

    // for every FaceEdge - check for coincidence with some other FaceEdge
    for ii in 0..edges.len() {
        let e1 = edges
            .get(ii)
            .copied()
            .ok_or_else(|| null("IsDegenerate: edge index"))?;
        let zone_tol1 = opt_zone_tol_3d.unwrap_or(b.edge(e1)?.tolerance);

        // skip degenerate edges
        if classify.get(ii).and_then(Option::as_ref).is_none() {
            continue;
        }

        // compare Edge1 with all other nonDegenerate edges for coincidence
        for jj in ii + 1..edges.len() {
            let e2 = edges
                .get(jj)
                .copied()
                .ok_or_else(|| null("IsDegenerate: edge index"))?;
            let zone_tol2 = opt_zone_tol_3d.unwrap_or(b.edge(e2)?.tolerance);
            let xsect_tol = xsect_tol_3d_from_zones(k, zone_tol1, zone_tol2);

            // skip degenerate edges or if they are both known to be coincident
            let c1 = coincidences.get(ii).copied().unwrap_or(false);
            let c2 = coincidences.get(jj).copied().unwrap_or(false);
            if classify.get(jj).and_then(Option::as_ref).is_none() || (c1 && c2) {
                continue;
            }

            // check for coincidence (the pre SM_TOLERANT_XSECT version, no snapping)
            let ivl1 = b.edge(e1)?.interval;
            let ivl2 = b.edge(e2)?.interval;
            let curve1 = edge_curve(b, e1)?;
            let curve2 = edge_curve(b, e2)?;
            let found = curve1.global_coincidence_checker(
                k,
                &ivl1,
                curve2,
                &ivl2,
                xsect_tol,
                false,
                [
                    Some(CurveHandle(curve1.natural_interval())),
                    Some(CurveHandle(curve2.natural_interval())),
                ],
            );

            // failure case - quit and return False as the do the least harm answer
            let found = match found {
                Ok(c) => c,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => return Ok(false),
            };

            // Solution objects are SmCurve pointers. For Compatibility with upcoming
            // calls switch solution objects from SmCurve to SmEdge pointers
            let solutions: Vec<Solution<EntityRef>> = found
                .solutions
                .iter()
                .map(|sol| Solution {
                    solution_type: sol.solution_type,
                    num_variables: sol.num_variables,
                    start: sol.start,
                    end: sol.end,
                    num_objects: sol.num_objects,
                    objects: {
                        let mut o = [None; MAX_TREES];
                        if let Some(x) = o.get_mut(0) {
                            *x = Some(EntityRef::Edge(e1));
                        }
                        if let Some(x) = o.get_mut(1) {
                            *x = Some(EntityRef::Edge(e2));
                        }
                        o
                    },
                    nodes: sol.nodes,
                    contact: sol.contact,
                    unique: sol.unique,
                    shared_contact: sol.shared_contact,
                    limit_root: sol.limit_root,
                })
                .collect();

            if !solutions.is_empty() {
                let geometry = EdgeGeometry { b };
                // insert any GlobalCoincidenceChecker() solutions into both curve
                // classifications
                let (left, right) = classify.split_at_mut(jj);
                let cc1 = left
                    .get_mut(ii)
                    .and_then(Option::as_mut)
                    .ok_or_else(|| null("IsDegenerate: classification"))?;
                let cc2 = right
                    .first_mut()
                    .and_then(Option::as_mut)
                    .ok_or_else(|| null("IsDegenerate: classification"))?;
                // statuses ignored upstream
                ignore_status(cc1.insert_topology_intersections(k, &geometry, &solutions, 0))?;
                ignore_status(cc2.insert_topology_intersections(k, &geometry, &solutions, 1))?;

                // done with this edge once it is completely coincident
                if cc1.is_coincident(k, &geometry, &ivl1, zone_tol1)? {
                    if let Some(c) = coincidences.get_mut(ii) {
                        *c = true;
                    }
                }
                if cc2.is_coincident(k, &geometry, &ivl2, zone_tol2)? {
                    if let Some(c) = coincidences.get_mut(jj) {
                        *c = true;
                    }
                }
            }
        }

        // when CrvClassification for pEdge1 is completely coincident
        let ivl1 = b.edge(e1)?.interval;
        let cc1 = classify
            .get(ii)
            .and_then(Option::as_ref)
            .ok_or_else(|| null("IsDegenerate: classification"))?;
        if !coincidences.get(ii).copied().unwrap_or(false)
            && cc1.is_coincident(k, &EdgeGeometry { b }, &ivl1, zone_tol1)?
        {
            if let Some(c) = coincidences.get_mut(ii) {
                *c = true;
            }
        }

        // If pEdge1 is not degenerate and not completely coincident the face is not
        // degenerate
        if !coincidences.get(ii).copied().unwrap_or(false) {
            face_degenerate = false;
            break;
        }
    }

    // all done
    Ok(face_degenerate)
}

/// The options of [`face_intersect`]: which optional outputs are wanted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(clippy::struct_excessive_bools)] // upstream's optional output pointers
pub struct FaceIntersectOptions {
    /// `pOptThisUVCurves`.
    pub want_this_uv_curves: bool,
    /// `pOptOtherUVCurves`.
    pub want_other_uv_curves: bool,
    /// `pOpt3DPoints`.
    pub want_points: bool,
    /// `pOptThisCrvClasses`.
    pub want_this_classes: bool,
    /// `pOptOtherCrvClasses`.
    pub want_other_classes: bool,
    /// `pOptCC3DCrvs`, `pOptThisCCUVCrvs`, `pOptOtherCCUVCrvs`. The curves are returned
    /// also when either classification array is requested (the classifications index
    /// them).
    pub want_cc_curves: bool,
    /// `pbOptCoincidenceFlag`: whether the surfaces are known to be coincident (`None`:
    /// run the coincidence check).
    pub coincidence: Option<bool>,
}

/// Points at which [`cap_centre_within_tolerance`] measures a curve: the midpoints of
/// equal parameter steps, so no sample sits on a closed curve's joint.
const CAP_SAMPLES: u32 = 8;

/// The centre of the cap a crossing curve bounds, when the two surfaces stay within
/// `tol` of each other over the whole of it (not upstream; WR-79, #2412).
///
/// Near a contact the separation of the surfaces is to second order a quadratic `g`
/// whose zero set is the crossing curve. At a point of the curve the surfaces cross at
/// `theta` (`|grad g|`, the angle of their normals) and the curve bends with curvature
/// `kappa`; a closed level set of a quadratic is an ellipse, and the separation at its
/// centre is the geometric mean of `theta / (2 kappa)` at its two axis ends, so no larger
/// than that quotient's largest value along the curve. For a sphere of radius `R` cut
/// by a plane `gap` inside its tangent plane the quotient is `R sin(theta) / 2` over the
/// circle of radius `r = R sin(theta)`, which is `r^2 / (2 R)`, the cap height `gap` to
/// second order; for two spheres it is the sum of both caps.
///
/// When the quotient is within `tol` at every sample and the centre lies within `tol`
/// of both surfaces, the curve bounds a region where
/// the faces are coincident at that tolerance: at the B-rep's tolerance the contact is a
/// touch at the cap's centre, not a crossing. An edge on such a curve would join faces
/// that stay within tolerance of each other across a band `tol / theta` wide, far wider
/// than the cap, and the boolean cannot tell which side of it is which (#2412). The
/// centre is the curve's mean centre of curvature (the circle's own centre).
///
/// `None` as soon as one sample's quotient is above `tol`, or when the curve is straight,
/// cannot be evaluated or a surface point cannot be found there: the curve is then kept
/// as the intersector gave it. A surface's UV curve, when there is one, gives the guess
/// for the point's drop onto that surface.
///
/// # Errors
///
/// [`SolidError::Unported`] and a cancellation; every other failure is `None`.
pub fn cap_centre_within_tolerance(
    k: &Kernel,
    curve: &Curve,
    surfaces: [(&Surface, &Extent2d, Option<&Curve>, SideObject); 2],
    context: &mut SidedFaceServices<'_>,
    tol: f64,
) -> Result<Option<Point3>> {
    match cap_centre_samples(k, curve, surfaces, context, tol) {
        Ok(centre) => Ok(centre),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// The samples of [`cap_centre_within_tolerance`], with every failure an error.
fn cap_centre_samples(
    k: &Kernel,
    curve: &Curve,
    surfaces: [(&Surface, &Extent2d, Option<&Curve>, SideObject); 2],
    context: &mut SidedFaceServices<'_>,
    tol: f64,
) -> Result<Option<Point3>> {
    let ivl = curve.natural_interval();
    let mut centre = Vec3::new(0.0, 0.0, 0.0);
    for i in 0..CAP_SAMPLES {
        let s = (f64::from(i) + 0.5) / f64::from(CAP_SAMPLES);
        let d = curve.evaluate(k, ivl.min() + (ivl.max() - ivl.min()) * s, 2, false, false)?;
        let (Some(&point), Some(&d1), Some(&d2)) = (d.first(), d.get(1), d.get(2)) else {
            return Ok(None);
        };
        let speed2 = d1.length_squared();
        if speed2 <= EFF_ZERO {
            return Ok(None);
        }
        // the curvature vector, d2's part across the tangent over the squared speed
        let bend = (d2 - d1 * (d2.dot(d1) / speed2)) * (1.0 / speed2);
        let kappa = bend.length();
        if kappa <= EFF_ZERO {
            return Ok(None);
        }
        let mut normals = [Vec3::new(0.0, 0.0, 0.0); 2];
        for (&(surface, domain, uv_curve, handle), normal) in
            surfaces.iter().zip(normals.iter_mut())
        {
            let guess_uv = match uv_curve {
                Some(uv) => {
                    let uv_ivl = uv.natural_interval();
                    let p =
                        uv.evaluate_point(k, uv_ivl.min() + (uv_ivl.max() - uv_ivl.min()) * s)?;
                    Some(Point2::new(p.x, p.y))
                }
                None => None,
            };
            let options = DropPointOptions {
                guess_uv,
                ..DropPointOptions::default()
            };
            let drop = surface.drop_point_with_context(
                k,
                point,
                domain,
                &options,
                Some(handle),
                context,
            )?;
            if !drop.success {
                return Ok(None);
            }
            *normal = surface.evaluate_normal(k, drop.result_uv, Side::Left, Side::Left)?;
        }
        let [n1, n2] = normals;
        if n1.cross(n2).length() > 2.0 * kappa * tol {
            return Ok(None);
        }
        centre = centre + point + bend * (1.0 / (kappa * kappa));
    }
    // the cap's centre is a point of contact: within the tolerance of both surfaces (a
    // tangent curve, along which the surfaces do not cross, has its centre of curvature
    // far from them)
    let centre = centre * (1.0 / f64::from(CAP_SAMPLES));
    for &(surface, domain, _, handle) in &surfaces {
        let drop = surface.drop_point_with_context(
            k,
            centre,
            domain,
            &DropPointOptions::default(),
            Some(handle),
            context,
        )?;
        if !drop.success || drop.gap > tol {
            return Ok(None);
        }
    }
    Ok(Some(centre))
}

/// Not upstream (#15049): whether the crossing curve `crossing` of two faces' surfaces runs
/// beside their tangent curve `tangent` as the other edge of one contact, so that the two
/// are one contact at the tolerance `tol` and the crossing is no event.
///
/// Two surfaces tangent along a curve stay within the tolerance of each other across a
/// band about it, about `√(2ρτ)` wide for their relative radius of curvature `ρ`, and
/// a hair's overlap makes them cross again inside that band: the intersector then gives
/// the tangent curve and a crossing beside it, wherever the rounding of the surfaces puts
/// it (a cut whose profile has an arc running tangentially into a line, swept onto a face
/// that line sweeps onto, crossed it 9.4e-5 from the tangent curve, and the imprint failed).
/// Between two zeros of the surfaces' separation `g` a distance `D` apart, to second order
/// `g` is a quadratic, no larger than `θ D / 4` with `θ` the angle of the surfaces'
/// normals at the zeros (its slope there); where that is within `tol` the surfaces are
/// within the tolerance of each other all across the band, one contact, as the cap rule
/// reads a closed crossing ([`cap_centre_within_tolerance`]).
///
/// `D` is the curves' distance as wholes, proved on enclosures
/// ([`curve_runs_along`](crate::intersect::curve_class::p3::curve_runs_along)) at one and
/// a half times the largest distance of [`CAP_SAMPLES`] points of either from the other,
/// and at most a thousand times `tol` (the largest a local tolerance may be). `θ` is read
/// at the same samples of both curves, as the cap rule reads it, and at each sample the
/// band's middle (halfway to the other curve) must lie within `tol` of both surfaces
/// together, which a separation larger between the curves than the quadratic refuses.
/// These are readings, not an enclosure of the separation over the whole band (open). `false`
/// when a curve cannot be evaluated or a point dropped, or either reading fails.
///
/// # Errors
///
/// The unported and cancelled statuses of the evaluations and drops.
pub fn crossing_beside_tangent_contact(
    k: &Kernel,
    crossing: &Curve,
    tangent: &Curve,
    surfaces: &[(&Surface, Extent2d, SideObject); 2],
    context: &mut SidedFaceServices<'_>,
    tol: f64,
) -> Result<bool> {
    match crossing_beside_tangent_samples(k, crossing, tangent, surfaces, context, tol) {
        Ok(beside) => Ok(beside),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(false),
    }
}

/// The readings of [`crossing_beside_tangent_contact`], with every failure an error.
fn crossing_beside_tangent_samples(
    k: &Kernel,
    crossing: &Curve,
    tangent: &Curve,
    surfaces: &[(&Surface, Extent2d, SideObject); 2],
    context: &mut SidedFaceServices<'_>,
    tol: f64,
) -> Result<bool> {
    if tol.is_nan() || tol <= 0.0 {
        return Ok(false);
    }
    let mut apart: f64 = 0.0;
    let mut theta: f64 = 0.0;
    for (from, to) in [(crossing, tangent), (tangent, crossing)] {
        let ivl = from.natural_interval();
        let to_ivl = to.natural_interval();
        for i in 0..CAP_SAMPLES {
            let s = (f64::from(i) + 0.5) / f64::from(CAP_SAMPLES);
            let point = from.evaluate_point(k, ivl.min() + (ivl.max() - ivl.min()) * s)?;
            let near = to.drop_point(
                k,
                &to_ivl,
                point,
                None,
                0.0,
                None,
                crate::geom::global_solver::SolverOperation::Minimize,
            )?;
            if !near.success {
                return Ok(false);
            }
            apart = apart.max(near.distance);
            // the band's middle: the surfaces there within `tol` of each other (a point of
            // one within the sum of the two gaps of the other), so a separation that is not
            // quadratic across the band (larger between the curves than at them) refuses
            let mid = (point + to.evaluate_point(k, near.parameter)?) * 0.5;
            let mut band = 0.0;
            for &(surface, ref domain, handle) in surfaces {
                let drop = surface.drop_point_with_context(
                    k,
                    mid,
                    domain,
                    &DropPointOptions::default(),
                    Some(handle),
                    context,
                )?;
                if !drop.success {
                    return Ok(false);
                }
                band += drop.gap;
            }
            if band.is_nan() || band > tol {
                return Ok(false);
            }
            let mut normals = [Vec3::new(0.0, 0.0, 0.0); 2];
            for (&(surface, ref domain, handle), normal) in surfaces.iter().zip(normals.iter_mut())
            {
                let drop = surface.drop_point_with_context(
                    k,
                    point,
                    domain,
                    &DropPointOptions::default(),
                    Some(handle),
                    context,
                )?;
                if !drop.success {
                    return Ok(false);
                }
                *normal = surface.evaluate_normal(k, drop.result_uv, Side::Left, Side::Left)?;
            }
            let [n1, n2] = normals;
            theta = theta.max(n1.cross(n2).length());
        }
    }
    let reach = 1.5 * apart;
    // (a NaN reading refuses: every comparison below is false for it)
    let within = reach > 0.0 && reach <= 1000.0 * tol && theta * reach / 4.0 <= tol;
    if !within {
        return Ok(false);
    }
    crate::intersect::curve_class::p3::curve_runs_along(
        k,
        crossing,
        &crossing.natural_interval(),
        tangent,
        &tangent.natural_interval(),
        reach,
    )
}

/// Removes entry `ii` of each of the intersector's parallel lists that has one.
pub fn remove_intersection_entry(
    curves: &mut Vec<Curve>,
    uv1: &mut Vec<Option<Curve>>,
    uv2: &mut Vec<Option<Curve>>,
    types: &mut Vec<TsectCurveType>,
    ii: usize,
) {
    drop_entry(curves, ii);
    drop_entry(uv1, ii);
    drop_entry(uv2, ii);
    drop_entry(types, ii);
}

/// Drops entry `ii` of `list`, if it has one, keeping the others in order.
fn drop_entry<T>(list: &mut Vec<T>, ii: usize) {
    let mut at = 0;
    list.retain(|_| {
        let keep = at != ii;
        at += 1;
        keep
    });
}

/// The B-reps of the two faces of [`face_intersect_breps`]: one B-rep holding both,
/// or this face's and the other face's. They are lent mutably because the surface
/// intersection makes the faces' trimmed caches on them (`smsurf_GetSurfaceCache`,
/// which creates the faces' UV trim curves).
#[derive(Debug)]
pub enum FaceBreps<'a> {
    /// Both faces are of this B-rep.
    One(&'a mut Brep),
    /// This face's B-rep and the other face's.
    Two(&'a mut Brep, &'a mut Brep),
}

/// What [`face_intersect_breps_cached`] learns of one B-rep's faces and keeps for its next
/// call on the same unchanged B-rep.
#[derive(Default)]
pub struct FaceIntersectCaches {
    /// The trimmed surface caches the surface intersection makes on the faces
    /// (`smsurf_GetSurfaceCache`; upstream keeps them on the surfaces).
    pub surfaces: FaceCaches,
    /// Not upstream: whether each face has a seam edge ([`qf2::face_has_seam`]), so that
    /// a face is scanned once for all the faces it meets, not once for each (#18705).
    pub seams: BTreeMap<FaceId, Option<bool>>,
}

impl core::fmt::Debug for FaceIntersectCaches {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("FaceIntersectCaches")
            .field("surfaces", &self.surfaces.len())
            .field("seams", &self.seams)
            .finish()
    }
}

impl FaceIntersectCaches {
    /// No caches.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Drops every cache: the B-rep they were made on may have changed.
    pub fn clear(&mut self) {
        self.surfaces.clear();
        self.seams.clear();
    }

    /// Whether face `f` of `b` has a seam edge, kept for the next ask.
    fn face_has_seam(&mut self, k: &Kernel, b: &Brep, f: FaceId) -> Option<bool> {
        *self
            .seams
            .entry(f)
            .or_insert_with(|| qf2::face_has_seam(k, b, f))
    }
}

/// Whether face `f` of `b` has a seam edge: from `caches` when they hold it, and kept
/// there when they are given.
pub fn cached_face_has_seam(
    k: &Kernel,
    caches: Option<&mut FaceIntersectCaches>,
    b: &Brep,
    f: FaceId,
) -> Option<bool> {
    match caches {
        Some(c) => c.face_has_seam(k, b, f),
        None => qf2::face_has_seam(k, b, f),
    }
}

/// The axis aligned box of edge `e`'s curve over its interval, grown by the edge's tolerance;
/// `None` when it cannot be computed or holds nothing.
pub fn edge_box(k: &Kernel, b: &Brep, e: EdgeId) -> Option<Extent3d> {
    let request = crate::nurbs::b_spline_curve::p2::BoundingBoxRequest {
        normal: true,
        pseudo: false,
        polar: false,
    };
    let mut x = crate::query::edge::calculate_bounding_box(k, b, e, request, false)
        .ok()?
        .normal
        .filter(|x| !x.has_negative_volume())?;
    x.expand_absolute(edge::tolerance(b, e).ok()?);
    Some(x)
}
