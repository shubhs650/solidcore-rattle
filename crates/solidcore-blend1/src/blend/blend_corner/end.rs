// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::end` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use super::{
    bad_input, bad_input_with, bad_setup, edge_use_without_edge, edge_use_without_face,
    edge_without_curve, face_without_surface, missing_defect, solver_input, unbuildable,
    unbuildable_with,
};
use crate::blend::fillet_cliff_overflow::distance_to_surface;
use crate::blend::fillet_corner::topology::same_convexity_edges_round_vertex;
use crate::blend::fillet_corner::topology::{
    check_tangential_edgeuse_at_vertex, find_side_edgeuse, same_convexity_edges,
};
use crate::blend::fillet_geom::p1::FilStatus;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::blend::fillet_solver::p1::OffsetSurfaceSlot;
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerShape, CornerStep, FilletSetUp, SolverFailure,
};
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::c_general;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::zone_tol3d;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::knots::Side;
use crate::query::brep::{BrepFaceServices, FaceCaches};
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub const OP: &str = "blend::blend_corner::end";

/// The face of `eu`; [`edge_use_without_face`] without one.
pub fn face_of(target: &Brep, eu: EdgeuseId) -> Result<FaceId> {
    eu1::face(target, eu)?.ok_or_else(|| edge_use_without_face(OP, eu))
}

/// The radial edge use of `eu`; [`FilletSetUp::RadialEdgeUse`] at `eu` without one.
pub fn radial_of(target: &Brep, eu: EdgeuseId) -> Result<EdgeuseId> {
    eu1::radial(target, eu)?
        .ok_or_else(|| bad_setup(OP, FilletSetUp::RadialEdgeUse, Some(EntityRef::Edgeuse(eu))))
}

/// The face of the radial edge use of `eu`.
pub fn radial_face(target: &Brep, eu: EdgeuseId) -> Result<FaceId> {
    face_of(target, radial_of(target, eu)?)
}

/// The edge of `eu`; [`edge_use_without_edge`] without one.
pub fn edge_of(b: &Brep, eu: EdgeuseId) -> Result<EdgeId> {
    eu1::edge(b, eu)?.ok_or_else(|| edge_use_without_edge(OP, eu))
}

/// The curve of `e`; [`edge_without_curve`] without one.
pub fn curve_of(b: &Brep, e: EdgeId) -> Result<&Curve> {
    edge::curve(b, e)?.ok_or_else(|| edge_without_curve(OP, e))
}

/// The edges of `all_eus` (edge uses of the edges round `vertex`) that the edge of `fil_eu`
/// runs on into at `vertex`, tangentially, each of its convexity (the fork's
/// `EndAtSmoothVertex`'s test, 41a39ec; `first`: only the first found). Such an edge runs
/// on along one of the edge's faces and leaves the vertex opposite to it, within
/// `tan_tol_deg` (two edges leaving it the same way meet in a cusp, a knife edge's tip,
/// which nothing continues).
///
/// An edge whose faces meet tangentially (a flat side running onto a round end) has no
/// convexity and is no such edge: the End on the end face takes the vertex (the fork's
/// a763ac1, smlib#130). Nor is an edge of a face in `earlier_pass_faces`, the faces an
/// earlier pass of the same blend made (`cpExec->IsEarlierPassFace`, the fork's 9822462):
/// the two rounds meet as one blend's corner, never with an End and its cap between them.
///
/// Not the fork's (tangency-labs/solidcore#2656): nor is an edge into which the blend, run on
/// past the vertex, runs out of the part (`run_on_leaves_the_part`: the edge turns into
/// their shared face away from the blended edge continued, as an earlier round's end arc
/// does). There the End on the end face runs the blend on, as before smlib#124, instead of
/// capping it with a face square to the blends at the vertex. `run_out` asks for that test:
/// the End's question; without it, the edges the blended edge continues into tangentially,
/// whether or not a blend run on would stay in the part (a tangent chain's).
///
/// # Errors
/// `SM_ERR_NULL_POINTER` for an edge use without face, radial or edge; those of the
/// convexity test.
#[allow(clippy::too_many_arguments)] // the fork's test, with what it is asked for
pub fn continuing_edges(
    k: &Kernel,
    target: &mut Brep,
    vertex: VertexId,
    fil_eu: EdgeuseId,
    all_eus: &[EdgeuseId],
    tan_tol_deg: f64,
    earlier_pass_faces: &[FaceId],
    first: bool,
    run_out: bool,
) -> Result<Vec<EdgeId>> {
    continuing_edges_inner(
        k,
        target,
        vertex,
        fil_eu,
        all_eus,
        tan_tol_deg,
        earlier_pass_faces,
        first,
        run_out,
        false,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn continuing_edges_inner(
    k: &Kernel,
    target: &mut Brep,
    vertex: VertexId,
    fil_eu: EdgeuseId,
    all_eus: &[EdgeuseId],
    tan_tol_deg: f64,
    earlier_pass_faces: &[FaceId],
    first: bool,
    run_out: bool,
    include_smooth_faces: bool,
) -> Result<Vec<EdgeId>> {
    let mut found = Vec::new();
    let fil_edge = edge_of(target, fil_eu)?;
    let fil_faces = [face_of(target, fil_eu)?, radial_face(target, fil_eu)?];
    // When deciding whether to cap at a smooth vertex (`end_at_smooth_vertex`), also recognize
    // an edge between two faces that smoothly continue both sides of `fil_eu` across tangential
    // edges at `vertex` (such as a mitre edge between two earlier rim rounds meeting a pocket's
    // vertical corner, #33409). Tangent-chain callers keep `include_smooth_faces = false` so
    // tangent propagation never climbs an earlier blend's mitre seam.
    let mut smooth_cont: [Vec<FaceId>; 2] = [Vec::new(), Vec::new()];
    if include_smooth_faces {
        for &t_eu in all_eus {
            let t_edge = edge_of(target, t_eu)?;
            if t_edge == fil_edge {
                continue;
            }
            if !check_tangential_edgeuse_at_vertex(k, target, t_eu, vertex, tan_tol_deg)? {
                continue;
            }
            let [tf0, tf1] = [face_of(target, t_eu)?, radial_face(target, t_eu)?];
            for (f, cont) in fil_faces.into_iter().zip(&mut smooth_cont) {
                if tf0 == f && tf1 != f && !cont.contains(&tf1) {
                    cont.push(tf1);
                } else if tf1 == f && tf0 != f && !cont.contains(&tf0) {
                    cont.push(tf0);
                }
            }
        }
    }
    for &eu in all_eus {
        let other = edge_of(target, eu)?;
        if other == fil_edge || found.contains(&other) {
            continue;
        }
        // an edge whose faces meet tangentially (a flat side running onto a round end) has
        // no convexity: it is no edge of a tangent chain, and the End on the end face takes
        // the vertex (the fork's a763ac1)
        if check_tangential_edgeuse_at_vertex(k, target, eu, vertex, tan_tol_deg)? {
            continue;
        }
        // the edge running on along one of the blended edge's faces (or between faces smoothly
        // continuing both of the blended edge's faces across tangential edges at `vertex`)
        let faces = [face_of(target, eu)?, radial_face(target, eu)?];
        // an edge of a round an earlier pass of this blend made (the rounds that overflow
        // go first) is the other round of one blend: the two meet as the corner of both,
        // as when they go together, never with an End and its cap between them (the
        // fork's 9822462)
        if faces.iter().any(|f| earlier_pass_faces.contains(f)) {
            continue;
        }
        let along_its_face = faces.iter().any(|f| fil_faces.contains(f))
            || (smooth_cont[0].contains(&faces[0]) && smooth_cont[1].contains(&faces[1]))
            || (smooth_cont[0].contains(&faces[1]) && smooth_cont[1].contains(&faces[0]));
        // the other edge leaves the vertex opposite to the blended edge (it runs on;
        // leaving the same way, the two edges meet in a cusp, a knife edge's tip, which
        // nothing continues)
        let mut leave = [Vec3::ZERO, Vec3::ZERO];
        let mut leaves = true;
        for (ee, e) in [fil_edge, other].into_iter().enumerate() {
            if !leaves {
                break;
            }
            if edge::start_vertex(target, e)? == edge::end_vertex(target, e)? {
                leaves = false;
                continue;
            }
            let at_start = edge::start_vertex(target, e)? == Some(vertex);
            let Ok(tangent) = edge::end_tangent(k, target, e, at_start) else {
                leaves = false;
                continue;
            };
            let Ok(mut tangent) = tangent.unitize() else {
                leaves = false;
                continue;
            };
            if !at_start {
                tangent = -tangent;
            }
            if let Some(slot) = leave.get_mut(ee) {
                *slot = tangent;
            }
        }
        let [leave0, leave1] = leave;
        if along_its_face
            && leaves
            && leave0.dot(leave1) < -det::cos(tan_tol_deg * (PI / 180.0))
            && same_convexity_edges_round_vertex(k, target, fil_eu, other)?
            && !(run_out && run_on_leaves_the_part(k, target, vertex, fil_eu, eu, leave0)?)
        {
            found.push(other);
            if first {
                break;
            }
        }
    }
    Ok(found)
}

/// Whether the blend of the edge of `fil_eu`, run on past `vertex` along the edge of
/// `other_eu` that continues it there tangentially, runs out of the part, so the blend ends
/// there by running on (the End on the end face) and needs no cap (tangency-labs/solidcore#2656;
/// not the fork's).
///
/// The two edges E (blended) and E' (continuing) share a face A, and leave the vertex V
/// opposite to each other, within the corner's tangency tolerance of one tangent. The blend
/// run on past V keeps its section, the
/// corner between A and E's other face continued; the part there is bounded on A by E'.
/// Where E' turns into A away from E continued (towards the blend's side of E: the rail on A
/// lies that way), the part falls away from the blend run on, which takes off (or, concave,
/// fills) what is left of its corner and runs out of the part: an edge running on into an
/// earlier round's end arc, or into a round between two faces of a corner. Otherwise the
/// blend run on would go on along E', and the End at the smooth vertex caps it: E' straight
/// past a curved E (a rounded corner arc running on into a straight side,
/// tangency-labs/solidcore#2176), E' along E continued, or one face round V (#453's rim).
///
/// The two curves are compared in A's binormal `d` into A at V (unit, square to the edge),
/// each as its height `c1 x + c2 x^2 + c3 x^3` along `d` over the distance `x` past V along
/// E's tangent, from its derivatives at V (E's run on past V; E's `c1` is zero, `d` being
/// square to it), over the shorter of the two edges' chords from V, against A's zone
/// tolerance.
///
/// First the bend. E' leaving V on the far side of E continued from the blend (its `c1`
/// below E's) runs under E continued until their curvatures bring it back, if they do
/// ([`depth_under_edge_continued`]). Where that is deeper than the tolerance, the part
/// stands across the blend run on from V on, which cannot run out through it, whatever E'
/// does farther along, and the cap stays: an arc meeting a circle a few degrees off
/// tangent, where the circle crosses the arc continued a second time past V. A bend the
/// other way, or one that takes E' no deeper than the tolerance, decides nothing.
///
/// Then the turn, at the chord's end. Where the second orders' difference
/// there exceeds both third orders, it decides: E' turns away where its height exceeds E's
/// continued. Otherwise the curvatures nearly agree (an edge of a curvature-continuous round,
/// which leaves its face with little curvature and turns as it goes), and E' turns away only
/// where its own third order does: E's says how E turns into itself, away from V, not past it.
///
/// Where an edge's curve cannot give the derivatives at V (a tangent field, a composite, a
/// short evaluation), the run-on is undecided and the cap stays, as in the other undecided
/// cases (tangency-labs/solidcore#2679).
///
/// # Errors
/// [`SolidError::Cancelled`] when the kernel's token is cancelled; `SM_ERR_NULL_POINTER`
/// for an edge use without face, radial or edge, or an edge without curve; those of the
/// binormal and the curve evaluations (their cancels and unported calls included).
fn run_on_leaves_the_part(
    k: &Kernel,
    target: &mut Brep,
    vertex: VertexId,
    fil_eu: EdgeuseId,
    other_eu: EdgeuseId,
    leave: Vec3,
) -> Result<bool> {
    use crate::curve::curve::CurveKind;
    use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
    k.check_cancelled(OP)?;
    let fil_radial = radial_of(target, fil_eu)?;
    let other_radial = radial_of(target, other_eu)?;
    let fil_faces = [face_of(target, fil_eu)?, face_of(target, fil_radial)?];
    let other_faces = [face_of(target, other_eu)?, face_of(target, other_radial)?];
    // one face round the vertex: the blend run on would follow the edge
    if fil_faces.iter().all(|f| other_faces.contains(f)) {
        return Ok(false);
    }
    // E's use on the shared face A, or both uses when `other_eu` runs between smooth
    // continuations of both of E's faces (#33409).
    let check_eus: &[EdgeuseId] = if other_faces.contains(&fil_faces[0]) {
        std::slice::from_ref(&fil_eu)
    } else if other_faces.contains(&fil_faces[1]) {
        std::slice::from_ref(&fil_radial)
    } else {
        &[fil_eu, fil_radial]
    };
    let fil_edge = edge_of(target, fil_eu)?;
    let other_edge = edge_of(target, other_eu)?;
    let at_start = |target: &Brep, e: EdgeId| -> Result<bool> {
        Ok(edge::start_vertex(target, e)? == Some(vertex))
    };
    let param_at = |target: &Brep, e: EdgeId| -> Result<f64> {
        let ivl = edge::interval(target, e)?;
        Ok(if at_start(target, e)? {
            ivl.min()
        } else {
            ivl.max()
        })
    };
    // A curve that cannot give the derivatives the comparison needs leaves the run-on
    // undecided, and the cap stays (tangency-labs/solidcore#2679): a tangent field, whose
    // values are cross tangents rather than points and which differentiates only once
    // (`SmTangentField::Evaluate`'s SM_ERR past the first derivative), and a composite,
    // which evaluates only through its segments (`Curve::evaluate`'s SM_ERR). Every other
    // failure of the evaluations below (a cancel, an unported call) is the caller's.
    for e in [fil_edge, other_edge] {
        let c = curve_of(target, e)?;
        if matches!(
            c.kind(),
            CurveKind::TangentField(_) | CurveKind::Composite(_)
        ) {
            return Ok(false);
        }
    }
    // over the shorter of the two edges' chords from V
    let at = vertex::point(target, vertex)?;
    let mut span = BIG_DOUBLE;
    for e in [fil_edge, other_edge] {
        if let Some(far) = edge::other_vertex(target, e, Some(vertex))? {
            span = span.min(vertex::point(target, far)?.distance(at));
        }
    }
    if !(span > 0.0 && span < BIG_DOUBLE) {
        return Ok(false);
    }
    let options = BinormalOptions::default();
    let t_fil = param_at(target, fil_edge)?;
    // past V, along the continuing edge
    let along = -leave;
    for &eu_a in check_eus {
        let on_a = evaluate_binormal(k, target, eu_a, t_fil, true, &options)?;
        let Ok(d) = on_a.binormal.unitize() else {
            return Ok(false);
        };
        // (c1, c2, c3) of an edge's curve at V, its parameter turned to run past V along `along`:
        // the height h over the distance x, both functions of the parameter, differentiated
        // by x
        let heights = |target: &Brep, e: EdgeId| -> Result<Option<(f64, f64, f64)>> {
            let start = at_start(target, e)?;
            let c = curve_of(target, e)?;
            let ds = c.evaluate(k, param_at(target, e)?, 3, !start, true)?;
            // a kind that returns fewer derivatives than asked: undecided, the cap stays
            let (Some(&d1), Some(&d2), Some(&d3)) = (ds.get(1), ds.get(2), ds.get(3)) else {
                return Ok(None);
            };
            let (mut d1, mut d3) = (d1, d3);
            if d1.dot(along) < 0.0 {
                d1 = -d1;
                d3 = -d3;
            }
            let x1 = d1.dot(along);
            if x1 <= 0.0 {
                return Ok(None);
            }
            let (x2, x3) = (d2.dot(along), d3.dot(along));
            let (h1, h2, h3) = (d1.dot(d), d2.dot(d), d3.dot(d));
            let c1 = h1 / x1;
            // h'' x' - h' x'', the second derivative by x times x'^3
            let turn = h2 * x1 - h1 * x2;
            let c2 = turn / (2.0 * x1 * x1 * x1);
            let c3 = ((h3 * x1 - h1 * x3) * x1 - 3.0 * x2 * turn) / (6.0 * x1 * x1 * x1 * x1 * x1);
            Ok(Some((c1, c2, c3)))
        };
        let (Some((e1, e2, e3)), Some((o1, o2, o3))) =
            (heights(target, fil_edge)?, heights(target, other_edge)?)
        else {
            return Ok(false);
        };
        let tol = zone_tol3d(k, target.face(face_of(target, eu_a)?)?.tolerance);
        // the bend: the part stands across the blend run on from V on
        if depth_under_edge_continued(o1 - e1, o2 - e2, span) > tol {
            return Ok(false);
        }
        let second = (o2 - e2) * span * span;
        let leaves = if second.abs() > (o3.abs() + e3.abs()) * span * span * span {
            second > tol
        } else {
            o3 * span * span * span > tol
        };
        if !leaves {
            return Ok(false);
        }
    }
    Ok(true)
}

/// How deep the bend at V takes the continuing edge E' under the blended edge E continued,
/// on the far side of it from the blend ([`run_on_leaves_the_part`]): E' stands
/// `first x + second x^2` over E continued at the distance `x` past V, to second order
/// (`first` the bend's slope, `second` the difference of the two edges' second orders), over
/// `0 < x <= span`.
///
/// 0 where E' leaves V on the blend's side or along E continued (`first >= 0`). Else, where
/// the curvatures bring E' back (`second > 0`), its depth where it turns back, at
/// `x = -first / (2 second)`: `first^2 / (4 second)`, or its depth at `span` where it turns
/// back past it. Where they never do (`second <= 0`), the bend's own share at `span`,
/// `-first span`: the second order's share there is the turn's to judge, as without a bend.
pub fn depth_under_edge_continued(first: f64, second: f64, span: f64) -> f64 {
    if first >= 0.0 {
        return 0.0;
    }
    if second > 0.0 {
        let x = (-first / (2.0 * second)).min(span);
        -first * x - second * x * x
    } else {
        -first * span
    }
}
