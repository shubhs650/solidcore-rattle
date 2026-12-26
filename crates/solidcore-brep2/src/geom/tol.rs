// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::tol` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::geom::tol::*;
pub(crate) use ::solidcore_geom::geom::tol::*;
pub(crate) use ::solidcore_geometry6::geom::tol::*;
pub(crate) use ::solidcore_geometry8::geom::tol::*;
pub(crate) use ::solidcore_geometry9::geom::tol::*;
pub(crate) use ::solidcore_geometry10::geom::tol::*;

use crate::math::det;
use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::Curve;
use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::kernel::{Kernel, Tolerances};
use crate::math::{
    max2, max3, max4, min2, rad_to_deg, Vec3, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_RAD, EFF_ZERO_SQ,
    EFF_ZERO_SQRT, PI,
};
use crate::nurbs::math::gamma;
use crate::surface::volume::Volume;
use crate::topology::{Brep, EdgeId, FaceId, VertexId};

/// The scaled zero of a B-rep: that of its bounding box
/// (`SmTol::GetScaledZero(const SmBrep&)`; `SmBrep::CalculateBoundingBox` with its
/// default arguments).
///
/// # Errors
///
/// Those of [`crate::query::brep::calculate_bounding_box`] (upstream ignores the
/// status).
pub fn scaled_zero_of_brep(k: &Kernel, b: &Brep) -> Result<f64> {
    let bbox = crate::query::brep::calculate_bounding_box(
        k,
        b,
        crate::query::brep::BoundingBoxOptions::default(),
    )?;
    Ok(bbox.scaled_zero())
}

/// `SmFace::SetTolerance(tol)`.
fn face_set_tolerance(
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

/// `SmTol::UpdateObjectTolerance(pTopo, dThisGap, dThisTol, bCheckGaps)` (CO-PORTED
/// in unit `boolean.topology_intersector_p1`): raises the object's tolerance to the
/// larger of `1.001 * this_gap` and `this_tol` (`SetTolerance` with
/// `bUpdateOnlyIfLarger`; a face only when larger). An edge updates its two vertices
/// the same way, a face its edges. With `check_gaps`, a vertex's (edge's) cached gaps
/// to its edges and faces (faces) raise those objects' tolerances to `2.001` times the
/// gap (`SmBrep::UpdateAndValidateTolerances` checks against half the tolerance): an
/// edge with `bUpdateOnlyIfLarger`, a face only when its tolerance is below the gap
/// (less `SM_EFF_ZERO`). `None` (a null object) does nothing.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` (as [`SolidError::Upstream`]) when the tolerance to use is
/// below `SM_EFF_ZERO`; [`SolidError::Unported`] for `SmFace::GetEdges`
/// (`topology.face_p4`); those of `SmFace::SetTolerance`, the
/// setters and gap queries.
pub fn update_object_tolerance(
    k: &Kernel,
    b: &mut Brep,
    topo: Option<TopologyToUpdate>,
    this_gap: f64,
    this_tol: f64,
    check_gaps: bool,
) -> Result<()> {
    update_object_tolerance_impl(k, b, topo, this_gap, this_tol, check_gaps, None)
}

/// [`update_object_tolerance`] for a construction that knows the other entity of the
/// measured gap: the object grows only to `max(current, this_tol) + neighbour_tol`, the
/// bound validity §8 certifies for two entities that stand for the same exact one, and a
/// gap past it is refused ([`GeomFailure::ToleranceGrowthPastBound`]). Imported data (the
/// stitch, the healer) keeps [`update_object_tolerance`]'s unbounded growth: there the gap
/// is the data's own error, not a false certificate.
///
/// # Errors
///
/// Those of [`update_object_tolerance`], and [`GeomFailure::ToleranceGrowthPastBound`].
pub fn update_object_tolerance_within(
    k: &Kernel,
    b: &mut Brep,
    topo: Option<TopologyToUpdate>,
    this_gap: f64,
    this_tol: f64,
    check_gaps: bool,
    neighbour_tol: f64,
) -> Result<()> {
    update_object_tolerance_impl(
        k,
        b,
        topo,
        this_gap,
        this_tol,
        check_gaps,
        Some(neighbour_tol),
    )
}

fn update_object_tolerance_impl(
    k: &Kernel,
    b: &mut Brep,
    topo: Option<TopologyToUpdate>,
    this_gap: f64,
    this_tol: f64,
    check_gaps: bool,
    neighbour_tol: Option<f64>,
) -> Result<()> {
    // SM_ASSERT_TOL(dThisTol) only reports

    // no work - no target object
    let Some(topo) = topo else {
        return Ok(());
    };

    let mut tol_to_use = max2(1.001 * this_gap, this_tol); // cbiTolProj: some places do 2*.

    // If both input gap and tol are zero, there's nothing to do.
    if tol_to_use < EFF_ZERO {
        return Err(SolidError::geom(
            OP_UPDATE,
            GeomFailure::ToleranceTooSmall {
                tolerance: tol_to_use,
            },
        ));
    }

    // Validity §8: a construction grows an object only to the bound its inputs certify,
    // the object's own (or inherited) tolerance plus the other entity's. A gap past it
    // refutes one of the two certificates; covering it would make the body claim a wrong
    // construction. Within the bound the object grows no further than it: the sum is the
    // largest tolerance the two inputs prove, so a measured gap never sets one beyond it.
    if let Some(neighbour) = neighbour_tol {
        let current = topology_tolerance(b, topo)?;
        let bound = max2(current, this_tol) + neighbour;
        if gap_past_bound(this_gap, bound) {
            return Err(SolidError::geom(
                OP_UPDATE,
                GeomFailure::ToleranceGrowthPastBound {
                    needed: this_gap,
                    bound,
                },
            ));
        }
        tol_to_use = min2(tol_to_use, bound);
    }

    match topo {
        TopologyToUpdate::Vertex(v) => {
            // (SmZoneTol3d(dTolToUse): SM_USE_DEFAULT becomes the system tolerance)
            crate::topology::vertex::set_tolerance(b, v, zone_tol3d(k, tol_to_use), true, true)?; // TRUE: update only if larger.
                                                                                                  // when asked - update tolerance from current gap sizes
            if check_gaps {
                // Get gaps to connected edges and faces
                let mut gaps = Vec::new();
                // MaxGap3d = Max( Vertex/Edge Vertex/Face Gap ); the status is ignored
                ignore_soft(crate::topology::vertex::max_gap_3d(
                    k,
                    b,
                    v,
                    Some(&mut gaps),
                    None,
                ))?;

                // for every vertex/ConnectedNeighbor gap
                for held in gaps {
                    let gap: crate::heal::gap::Gap = match held.gap {
                        crate::topology::vertex::VertexGap::Edge(g) => g.into(),
                        crate::topology::vertex::VertexGap::Face(g) => g.into(),
                    };
                    let gap_length = gap.length();

                    // Note, SmBrep::UpdateAndValidateTolerances() checks against tol/2,
                    // so have to double the gap (plus a little).
                    let mut new_tol = 2.001 * gap_length;

                    // Validity §8: a cached gap past the two objects' tolerances refutes
                    // one of them; within their sum the neighbour grows no further than it.
                    if neighbour_tol.is_some() {
                        let current = topology_tolerance(b, topo)?;
                        let neighbour = match gap.edge(b, 0)? {
                            Some(e) => crate::topology::edge::tolerance(b, e)?,
                            None => match gap.face(b)? {
                                Some(f) => crate::topology::face::p2::tolerance(b, f)?,
                                None => f64::INFINITY,
                            },
                        };
                        let bound = current + neighbour;
                        if gap_past_bound(gap_length, bound) {
                            return Err(SolidError::geom(
                                OP_UPDATE,
                                GeomFailure::ToleranceGrowthPastBound {
                                    needed: gap_length,
                                    bound,
                                },
                            ));
                        }
                        new_tol = min2(new_tol, bound);
                    }
                    if let Some(e) = gap.edge(b, 0)? {
                        crate::topology::edge::set_tolerance(
                            b,
                            e,
                            zone_tol3d(k, new_tol),
                            true,
                            true,
                        )?;
                        // TRUE: update only if larger.
                    }

                    if let Some(f) = gap.face(b)? {
                        if crate::topology::face::p2::tolerance(b, f)? < gap_length - EFF_ZERO {
                            face_set_tolerance(b, f, zone_tol3d(k, new_tol), true, true)?;
                        }
                    }
                } // end iter every gap
            }
        }

        TopologyToUpdate::Edge(e) => {
            crate::topology::edge::set_tolerance(b, e, zone_tol3d(k, tol_to_use), true, true)?; // TRUE: update only if larger.

            // We have to update lower-dimensional topology.  [cbiTolProj]
            // (the nested statuses are ignored upstream; they inherit the capped
            // tolerance, not the gap's 1.001 margin past it)
            let vtx = crate::topology::edge::start_vertex(b, e)?;
            ignore_soft(update_object_tolerance_impl(
                k,
                b,
                vtx.map(TopologyToUpdate::Vertex),
                0.0,
                tol_to_use,
                false,
                None,
            ))?;
            let vtx = crate::topology::edge::other_vertex(b, e, vtx)?;
            ignore_soft(update_object_tolerance_impl(
                k,
                b,
                vtx.map(TopologyToUpdate::Vertex),
                0.0,
                tol_to_use,
                false,
                None,
            ))?;

            if check_gaps {
                // (the status is ignored: no gaps on failure)
                let gaps = ignore_soft(crate::topology::edge::max_gap_3d(k, b, e, true, None))?
                    .and_then(|g| g.gaps)
                    .unwrap_or_default();
                for edge_gap in gaps {
                    let gap: crate::heal::gap::Gap = match edge_gap {
                        crate::topology::edge::EdgeGap::EdgeFace(g) => g.into(),
                        crate::topology::edge::EdgeGap::VertexEdge(g) => g.into(),
                    };
                    let gap_length = gap.length();

                    if let Some(f) = gap.face(b)? {
                        let face_tol = crate::topology::face::p2::tolerance(b, f)?;
                        // Note, SmBrep::UpdateAndValidateTolerances() checks against tol/2,
                        // so have to double the gap (plus a little).
                        let mut new_tol = 2.001 * gap_length;
                        // Validity §8: a cached gap past the two objects' tolerances
                        // refutes one of them; within their sum the face grows no further.
                        if neighbour_tol.is_some() {
                            let current = topology_tolerance(b, topo)?;
                            let bound = current + face_tol;
                            if gap_past_bound(gap_length, bound) {
                                return Err(SolidError::geom(
                                    OP_UPDATE,
                                    GeomFailure::ToleranceGrowthPastBound {
                                        needed: gap_length,
                                        bound,
                                    },
                                ));
                            }
                            new_tol = min2(new_tol, bound);
                        }
                        if face_tol < gap_length - EFF_ZERO {
                            face_set_tolerance(b, f, zone_tol3d(k, new_tol), true, true)?;
                        }
                    }
                }
            }
        }

        TopologyToUpdate::Face(f) => {
            let face_tol = crate::topology::face::p2::tolerance(b, f)?;
            if tol_to_use > face_tol {
                face_set_tolerance(b, f, zone_tol3d(k, tol_to_use), true, true)?;
            }

            // We have to update lower-dimensional topology.  [cbiTolProj]
            // Edges are sufficient, as they will take care of their vertices (just above).
            // They inherit the capped tolerance, not the gap's 1.001 margin past it.
            let edges = face_edges(b, f)?;
            for e in edges {
                // (the status is ignored upstream)
                ignore_soft(update_object_tolerance_impl(
                    k,
                    b,
                    Some(TopologyToUpdate::Edge(e)),
                    0.0,
                    tol_to_use,
                    false,
                    None,
                ))?;
            }
        }
    } // end switch

    Ok(())
}
