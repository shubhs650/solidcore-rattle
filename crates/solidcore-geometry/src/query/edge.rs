// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::edge` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::euclidian_step_off;
use crate::curve::curve::Curve;
use crate::error::query::QueryFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BoundingBoxRequest, BoundingBoxes};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::surface::surface::SurfaceKind;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId};
const OP_BBOX: &str = "query::edge::calculate_bounding_box";
const OP_TIGHT: &str = "query::edge::calculate_tight_bounding_box";
const OP_VERTICES: &str = "query::edge::edge_vertices";

/// A null pointer upstream dereferences.
pub fn null(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::invalid_input(operation, reason)
}

// ---- co-ported from topology.edge -------------------------------------------------------

/// `SmEdge::GetVertices` (array form, CO-PORTED from unit `topology.edge`): the start
/// vertex, then the end vertex when it differs; empty without primary edge use. The
/// start is the primary edge use's vertex when it runs with the curve
/// ([`OrientType::Same`]), else its mate's.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a
/// missing vertex use, mate or vertex (upstream dereferences or returns it).
pub fn edge_vertices(brep: &Brep, edge: EdgeId) -> Result<Vec<VertexId>> {
    let mut out = Vec::new();
    let Some(prim) = eu1::primary_edgeuse(brep, edge)? else {
        return Ok(out);
    };
    let vertex_of = |eu: EdgeuseId| -> Result<Option<VertexId>> {
        let vu = eu1::vertexuse(brep, eu)?
            .ok_or_else(|| null(OP_VERTICES, "edge use without vertex use"))?;
        Ok(brep.vertexuse(vu)?.vertex)
    };
    let mate = eu1::mate(brep, prim)?.ok_or_else(|| null(OP_VERTICES, "edge use without mate"))?;
    let (v1, v2) = if eu1::orientation(brep, prim)? == OrientType::Same {
        (vertex_of(prim)?, vertex_of(mate)?)
    } else {
        (vertex_of(mate)?, vertex_of(prim)?)
    };
    // upstream adds a NULL start vertex, which every caller dereferences
    let v1 = v1.ok_or_else(|| null(OP_VERTICES, "vertex use without vertex"))?;
    out.push(v1);
    if let Some(v2) = v2 {
        if v2 != v1 {
            out.push(v2);
        }
    }
    Ok(out)
}

// ---- bounding boxes ---------------------------------------------------------------------

/// `SmEdge::CalculateBoundingBox`: the asked-for boxes of the edge's curve over the
/// edge's interval. With `tight` the axis aligned box is
/// [`calculate_tight_bounding_box`] and the other boxes come from the curve; otherwise
/// all come from [`Curve::calculate_bounding_box`] (with its default box expansion).
/// An edge without curve gives the initialised boxes.
///
/// # Errors
///
/// Those of [`Curve::calculate_bounding_box`]; with `tight`, `SM_ERR` when either call
/// fails; [`SolidError::Unported`] from unported callees.
pub fn calculate_bounding_box(
    k: &Kernel,
    brep: &Brep,
    edge: EdgeId,
    req: BoundingBoxRequest,
    tight: bool,
) -> Result<BoundingBoxes> {
    // init the asked-for boxes (the pseudo box keeps its basis, the polar box its
    // basis and domain)
    let mut out = BoundingBoxes {
        normal: req.normal.then(Extent3d::new),
        pseudo: req.pseudo.then(|| {
            let mut b = PseudoBox::default();
            b.init();
            b
        }),
        polar: req.polar.then(|| {
            let mut b = PolarBox::default();
            b.reset();
            b
        }),
    };

    // no work - no curve
    let e = brep.edge(edge)?;
    let Some(curve) = e.curve.as_ref() else {
        return Ok(out);
    };

    // when asked for a tight Axis Aligned Box
    if tight {
        // the first box's error, which the failure passes on
        let mut failed: Option<SolidError> = None;

        if req.normal {
            match calculate_tight_bounding_box(k, brep, edge) {
                Ok(Some(b)) => out.normal = Some(b),
                Ok(None) => {}
                Err(err) if err.is_unported_or_cancelled() => return Err(err),
                Err(err) => failed = Some(err),
            }
        }

        if req.pseudo || req.polar {
            let sub = BoundingBoxRequest {
                normal: false,
                pseudo: req.pseudo,
                polar: req.polar,
            };
            match curve.calculate_bounding_box(k, &e.interval, sub, true) {
                Ok(b) => {
                    out.pseudo = b.pseudo;
                    out.polar = b.polar;
                }
                Err(err) if err.is_unported_or_cancelled() => return Err(err),
                Err(err) => {
                    failed.get_or_insert(err);
                }
            }
        }

        // all done
        let Some(err) = failed else {
            return Ok(out);
        };
        return Err(
            crate::error::Failure::new(OP_BBOX, QueryFailure::BoundingBoxNotFound)
                .caused_by(err)
                .into_error(),
        );
    }

    // get all the bounding boxes from the curve
    curve.calculate_bounding_box(k, &e.interval, req, true)
}

/// `SmEdge::CalculateTightBoundingBox`: the box of the edge's vertices, grown by the
/// curve's tight box over the edge's interval unless the curve's loose box already
/// lies inside it (within `SM_EFF_ZERO * (1 + its largest dimension)`). `None` for an
/// edge without curve (upstream returns without setting the box).
///
/// # Errors
///
/// Those of [`edge_vertices`], [`Curve::calculate_bounding_box`] and
/// [`Curve::calculate_tight_bounding_box`].
pub fn calculate_tight_bounding_box(
    k: &Kernel,
    brep: &Brep,
    edge: EdgeId,
) -> Result<Option<Extent3d>> {
    // Method: get the BBox of the vertices.
    // Then get the loose BBox of the curve.
    // If it's within the BBox so far (from the vertices),
    // then we're done,
    // otherwise calculate the tight BBox of the curve and union it in.
    let mut edge_bbox = Extent3d::new();
    for v in edge_vertices(brep, edge)? {
        edge_bbox.add_point(brep.vertex(v)?.point);
    }

    // Now our curve.
    let e = brep.edge(edge)?;
    let Some(curve) = e.curve.as_ref() else {
        return Ok(None);
    };

    let req = BoundingBoxRequest {
        normal: true,
        pseudo: false,
        polar: false,
    };
    let curve_bbox = curve
        .calculate_bounding_box(k, &e.interval, req, true)?
        .normal
        .ok_or_else(|| {
            SolidError::query(OP_TIGHT, QueryFailure::Defect { why: "the curve's bounding box was asked for with its normal box, which the box of every curve kind computes when asked" })
        })?;

    let tol = EFF_ZERO * (1.0 + curve_bbox.max_dimension());

    if !curve_bbox.is_contained_by(&edge_bbox, tol) {
        // Do the tight BBox computation.
        k.work_counters.add_edge_tight_box_solve();
        let curve_bbox = curve.calculate_tight_bounding_box(k, &e.interval)?;

        edge_bbox = edge_bbox.union(&curve_bbox);
    }

    Ok(Some(edge_bbox))
}
