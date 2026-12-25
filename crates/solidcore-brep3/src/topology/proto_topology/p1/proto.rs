// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p1::proto` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::p2::Curve;
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::certified::next_up;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{within_coincidence_tol, xsect_tol3d, zone_tol3d, GAP_REMEASURE_ULPS};
use crate::intersect::curve_class::{src_zone_tol_3d_of, CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::math::gamma;
use crate::query::api_queries::face_normal_at_uv;
use crate::query::face::p2 as face_p2;
use crate::surface::surface::Surface;
use crate::topology::brep::p2 as brep_p2;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2_topology;
use crate::topology::proto_topology::p2::EXACT_TOL_FACTOR;
use crate::topology::topology as topo;
use crate::topology::{edge, vertex, vertexuse, Brep, EdgeId, FaceId, VertexId};

use crate::curve::curve::p1::GlobalPointSolveOptions;

pub const OP: &str = "topology::proto_topology::p1";
pub const OP_REMOVE_COINCIDENT: &str =
    "topology::proto_topology::p1::remove_coincident_no_edge_proto_vertex";

/// The factor of `CanCombineEdgeDefinitions`: the distance allowed between the curves of
/// two combinable edge definitions, in units of their summed tolerances (upstream's).
pub const ED_TOL_FACTOR: f64 = 5.0;
const OP_POSITION: &str = "topology::proto_topology::p1::find_position_from_pcs";
const OP_RESOLVE: &str =
    "topology::proto_topology::p1::ProtoTopologyManager::resolve_vertex_definition";
const OP_SET_POSITION: &str = "topology::proto_topology::p1::VertexDefinition::set_position";
pub const OP_EVALUATE: &str = "topology::proto_topology::p1::ProtoTopologyManager::proto_edge_evaluate";
const OP_SRC_TOPO: &str = "topology::proto_topology::p1::VertexDefinition::set_src_topo";
pub const OP_DEGEN: &str = "topology::proto_topology::p1::find_ed_on_degen_face";
pub const OP_END: &str = "topology::proto_topology::p1::ProtoTopologyManager::end_position";

use crate::error::topology::TopologyFailure;

/// `SmProtoTopologyManager_TYPE` (`TOPO_BASE_TYPE + 680`).
pub const MANAGER_TYPE: i64 = 16680;

/// `SmProtoTopologyManager::GetTypeString`.
pub const MANAGER_TYPE_STRING: &str = "SmProtoTopologyManager_TYPE";

/// `SmProtoTopologyManager::GetClassString`.
pub const MANAGER_CLASS_STRING: &str = "SmProtoTopologyManager";

/// `SmProtoTopologyManager::IsKindOf`: [`MANAGER_TYPE`], then the `SmTopology` chain.
#[must_use]
pub const fn manager_is_kind_of(t: i64) -> bool {
    if t == MANAGER_TYPE {
        true
    } else {
        topo::is_kind_of(t)
    }
}

macro_rules! proto_id {
    ($(#[$doc:meta])* $name:ident) => {
        $(#[$doc])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(pub u32);

        impl $name {
            /// The creation index of the object in its manager.
            #[must_use]
            pub const fn index(self) -> u32 {
                self.0
            }

            /// The id with creation index `index`.
            #[must_use]
            pub const fn from_index(index: u32) -> Self {
                Self(index)
            }
        }
    };
}

proto_id!(
    /// Identifies a [`VertexDefinition`] of a [`ProtoTopologyManager`].
    VertexDefId
);
proto_id!(
    /// Identifies an [`EdgeDefinition`] of a [`ProtoTopologyManager`].
    EdgeDefId
);
proto_id!(
    /// Identifies a [`ProtoVertex`] of a [`ProtoTopologyManager`].
    ProtoVertexId
);
proto_id!(
    /// Identifies a [`ProtoEdge`] of a [`ProtoTopologyManager`].
    ProtoEdgeId
);
proto_id!(
    /// Identifies a [`ProtoFace`] of a [`ProtoTopologyManager`].
    ProtoFaceId
);

/// An [`EntityRef`] of `kind`, else an invalid-input error (a failed `dynamic_cast`
/// that upstream never reaches).
pub fn vertex_id(o: EntityRef) -> Result<VertexId> {
    match o {
        EntityRef::Vertex(v) => Ok(v),
        _ => Err(dangling("handle is not a vertex")),
    }
}

pub fn edge_id(o: EntityRef) -> Result<EdgeId> {
    match o {
        EntityRef::Edge(e) => Ok(e),
        _ => Err(dangling("handle is not an edge")),
    }
}

/// The handle the curve point solves name (only the solution count is used).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveHandle(pub Extent1d);

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

/// A dereference of a null pointer or a deleted object upstream (undefined
/// behaviour).
pub const fn dangling(reason: &'static str) -> SolidError {
    SolidError::InvalidInput {
        operation: OP,
        reason,
    }
}

/// `SM_CAST_PTR(SmTopology, obj)`: the object when it is a topology object.
pub fn as_topology<O: ClassObject + 'static>(o: Option<O>) -> Option<O> {
    o.filter(|o| {
        matches!(
            o.class_kind(),
            ClassObjectKind::Vertex
                | ClassObjectKind::Edge
                | ClassObjectKind::Face
                | ClassObjectKind::Loop
                | ClassObjectKind::Region
                | ClassObjectKind::Vertexuse
                | ClassObjectKind::Edgeuse
                | ClassObjectKind::Faceuse
                | ClassObjectKind::Loopuse
        )
    })
}

/// The curve behind `o` (a `NULL` dereference upstream for none).
pub fn curve_of<O: Copy>(geometry: &impl ClassGeometry<O>, o: Option<O>) -> Result<&Curve> {
    // Rattle port: a `match` in place of a closure, whose proof would need a bound on the lifetime of `geometry`.
    let curve = match o {
        Some(o) => geometry.curve(o),
        None => None,
    };
    curve.ok_or(dangling("curve handle is null or unknown"))
}

/// `FindObjPoint3d` with its status ignored: the object point, `SetUninitialized`
/// on failure.
fn obj_point<O: ClassObject + 'static>(
    k: &Kernel,
    pc: &PointClassification<O>,
    geometry: &impl ClassGeometry<O>,
) -> Result<Point3> {
    Ok(ignored(pc.find_obj_point_3d(k, geometry))?.unwrap_or(Vec3::UNDEF))
}

/// `FindObjPoint3d` of a vertex definition's classification `pc`, the definition being
/// at `position`. A classification without parameters (an interval's midpoint after a
/// split, a region) has no object point, and upstream's `FindObjPoint3d` fails on it,
/// its status ignored and the unset point read. Not upstream (#18927): such a side gives
/// no evidence against the definition, whose position `sm_FindPositionFromPCs` took from
/// the other side, so its object point is `position`; the definition is then moved only
/// by a gap between two real object points. Every other failure is passed on, as the
/// fork does (bcc6f01).
pub fn definition_object_point<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    pc: &PointClassification<O>,
    position: Point3,
) -> Result<Point3> {
    if !pc.are_parameters_set() || pc.point_class() == PointClassType::Region {
        return Ok(position);
    }
    pc.find_obj_point_3d(k, geometry)
}

/// `EvaluatePoint` as the fork reads it (bcc6f01): `None` for a point that cannot be
/// evaluated, where the answer is then "no" ("no value, no evidence"; upstream reads
/// the unset point).
pub fn eval_point_or_no(k: &Kernel, curve: &Curve, t: f64) -> Result<Option<Point3>> {
    ignored(curve.evaluate_point(k, t))
}

// ---- static helpers ------------------------------------------------------------------

/// Whether a classification of type `t` can be imprinted (`sm_CanImprint`): regions,
/// faces, edges and vertices.
#[must_use]
pub fn can_imprint(t: PointClassType) -> bool {
    t == PointClassType::Region
        || t == PointClassType::Face
        || t == PointClassType::Edge
        || t == PointClassType::Vertex
}

/// The dimension of a topology object (`sm_TopoDimension`): 0 for a vertex, 1 for an
/// edge, 2 for a face, -1 otherwise.
#[must_use]
pub fn topo_dimension<O: ClassObject + 'static>(topo: O) -> i32 {
    match topo.class_kind() {
        ClassObjectKind::Vertex => 0,
        ClassObjectKind::Edge => 1,
        ClassObjectKind::Face => 2,
        _ => -1,
    }
}

/// The result of [`find_position_from_pcs`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PositionFromPcs {
    /// `rPosition`: the position the two classifications agree on.
    pub position: Point3,
    /// `rdDeviation`: the distance between the two object points (0 when only one
    /// was known at the start).
    pub deviation: f64,
}

/// Not upstream: the curve of the seam `pc` classifies onto: the seam edge its vertex ends
/// ([`vertex::seam_edge`]), or the seam edge itself when `pc` lies on one
/// ([`vertex::is_seam_edge`]), where the definition's vertex will split it and end both
/// pieces. `None` when `pc` is on neither, or the adapter cannot resolve its handle.
///
/// # Errors
///
/// Those of [`vertex::seam_edge`], [`vertex::is_seam_edge`] and [`edge::curve`].
pub fn seam_curve<'g, O: ClassObject + 'static>(
    geometry: &'g (impl ClassGeometry<O> + 'g),
    pc: &PointClassification<O>,
) -> Result<Option<&'g Curve>> {
    let Some((b, entity)) = pc.object().and_then(|o| geometry.topology_entity(o)) else {
        return Ok(None);
    };
    match (pc.point_class(), entity) {
        (PointClassType::Vertex, EntityRef::Vertex(v)) => match vertex::seam_edge(b, v)? {
            Some(e) => edge::curve(b, e),
            None => Ok(None),
        },
        (PointClassType::Edge, EntityRef::Edge(e)) if vertex::is_seam_edge(b, e)? => {
            edge::curve(b, e)
        }
        _ => Ok(None),
    }
}

/// Not upstream: the point of the seam `curve` that `p` lies over: `p`'s foot on the curve
/// over its natural interval, moved along the curve's tangent there by `p`'s offset along
/// that tangent. With the foot inside the interval the offset is zero and the point is the
/// seam's nearest to `p`; where the curve stops short of `p` (a seam line ending at the
/// vertex, `p` past that end) it carries on along the seam's direction, as the seam of the
/// closed surface does.
///
/// # Errors
///
/// Those of [`Curve::drop_point`] and [`Curve::evaluate`]; a topology failure when `p`
/// does not drop onto the curve.
pub fn onto_seam(k: &Kernel, curve: &Curve, p: Point3) -> Result<Point3> {
    let natural = curve.natural_interval();
    let foot = curve.drop_point(k, &natural, p, None, 0.0, None, SolverOperation::Minimize)?;
    if !foot.success {
        return Err(SolidError::topology(
            OP_RESOLVE,
            TopologyFailure::NoFootOnSeam,
        ));
    }
    let eval = curve.evaluate(k, foot.parameter, 1, false, false)?;
    let (Some(&at), Some(&tangent)) = (eval.first(), eval.get(1)) else {
        return Err(SolidError::topology(
            OP_RESOLVE,
            TopologyFailure::Defect {
                why: "the seam's evaluation with one derivative at the definition's foot gave \
                      no point or no tangent, though it returns both at every parameter it \
                      evaluates",
            },
        ));
    };
    let len2 = tangent.dot(tangent);
    if len2 <= 0.0 {
        return Ok(at);
    }
    Ok(at + ((p - at).dot(tangent) / len2) * tangent)
}

/// The position two point classifications define (`sm_FindPositionFromPCs`). A
/// classification without parameters gets them from the other's object point when
/// possible. With both points known, the lower-dimensional object wins; at equal
/// dimension the points are blended towards the one with the smaller gap.
///
/// # Errors
///
/// `SM_ERR` when neither classification has parameters; those of
/// [`PointClassification::find_obj_point_3d`] and of the objects' zone tolerances
/// ([`SolidError::Unported`] for topology objects).
pub fn find_position_from_pcs<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    pc1: &mut PointClassification<O>,
    pc2: &mut PointClassification<O>,
) -> Result<PositionFromPcs> {
    let mut pt1 = Vec3::UNDEF;
    let mut pt2 = Vec3::UNDEF;

    // These should have been set in the SmVertexDefinition constructor.
    let mut found1 = pc1.are_parameters_set();
    let mut found2 = pc2.are_parameters_set();

    // error - both Parameters are not Set
    if !found1 && !found2 {
        return Err(SolidError::topology(
            OP_POSITION,
            TopologyFailure::ClassificationParametersUnset,
        ));
    }

    if found1 {
        pt1 = pc1.find_obj_point_3d(k, geometry)?;
    }
    if found2 {
        pt2 = pc2.find_obj_point_3d(k, geometry)?;
    }

    // (SmTol::GetXSectTol3d of the two objects only feeds a diagnostic message when
    // the deviation exceeds it; it is not computed here.)

    // deviation = dist between PtClassifyObjects when both point classifies have
    // ParametersSet, else 0.0
    let deviation = if found1 && found2 {
        pt1.distance(pt2)
    } else {
        0.0
    };

    let mut position = Vec3::UNDEF;
    if !found1 {
        // See if we can find a position for rPC1 from sPt2.
        let ok = ignored(pc1.compute_point_parameters(k, geometry, pt2))?.is_some();
        if ok && pc1.are_parameters_set() {
            pt1 = pc1.find_obj_point_3d(k, geometry)?;
            found1 = true;
        } else {
            position = pt2;
        }
    } else if !found2 {
        // See if we can find a position for rPC2 from sPt1.
        let ok = ignored(pc2.compute_point_parameters(k, geometry, pt1))?.is_some();
        if ok && pc2.are_parameters_set() {
            pt2 = pc2.find_obj_point_3d(k, geometry)?;
            found2 = true;
        } else {
            position = pt1;
        }
    }

    // when both PCs have Parameters
    if found1 && found2 {
        // high dimension means low weight
        let dim1 = as_topology(pc1.object()).map_or(3, topo_dimension);
        let dim2 = as_topology(pc2.object()).map_or(3, topo_dimension);

        // Give more weight to the one with lower dimension.
        position = match dim1.cmp(&dim2) {
            core::cmp::Ordering::Less => pt1,
            core::cmp::Ordering::Greater => pt2,
            core::cmp::Ordering::Equal => {
                // Same dimension. Give more weight to the one with the tighter gap.
                let gap1 = pc1.gap_3d(k, geometry, None)?;
                let gap2 = pc2.gap_3d(k, geometry, None)?;
                let sum = gap1 + gap2;
                let frac = if sum > EFF_ZERO { gap1 / sum } else { 0.5 };
                (1.0 - frac) * pt1 + frac * pt2
            }
        };
    }

    Ok(PositionFromPcs {
        position,
        deviation,
    })
}

/// Whether two intersection curves are meant to be the same (`sm_AreSameCurve`): the
/// same curve over the same interval, or the midpoint of the first drops onto the
/// second (an intersecting drop, guessed at the second interval's middle) closer than
/// `tol`.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a missing curve that is dereferenced (undefined
/// upstream); [`SolidError::Unported`] from the drop.
pub fn are_same_curve<O: Copy + PartialEq>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    crv1: Option<O>,
    ivl1: &Extent1d,
    crv2: Option<O>,
    ivl2: &Extent1d,
    tol: f64,
) -> Result<bool> {
    // low work - same curve.
    if crv1 == crv2 {
        // return TRUE when intervals are the same
        return Ok(ivl1.are_same(ivl2));
    }

    // return TRUE when DropPoint() succeeded and DropDist < dTol
    Ok(midpoint_drop_distance(k, geometry, crv1, ivl1, crv2, ivl2, tol)?.is_some_and(|d| d < tol))
}

/// Not upstream (#18475): how many times the two curves' tolerances together a midpoint of a
/// definition must lie from an incoming curve between the same two proto vertices for the
/// two to be different edges ([`ProtoTopologyManager::is_same_edge_definition`]). The two arcs
/// of the nearly aligned crossing holes are 850 reaches apart, the halves of a loop in
/// `boolean.api_brep`'s `more0068` 33, and the two circles of a shaft's built-twice end chamfer
/// 1.5 (one offset along their whole lengths, one edge).
pub const TWO_BRANCHES_BEYOND_REACH: f64 = 10.0;

/// The distance [`are_same_curve`] reads: the midpoint of the first curve's interval dropped
/// onto the second curve (an intersecting drop within `tol`, guessed at the second interval's
/// middle). `None` when the midpoint cannot be evaluated or the drop does not succeed.
///
/// # Errors
///
/// As [`are_same_curve`].
pub fn midpoint_drop_distance<O: Copy + PartialEq>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    crv1: Option<O>,
    ivl1: &Extent1d,
    crv2: Option<O>,
    ivl2: &Extent1d,
    tol: f64,
) -> Result<Option<f64>> {
    // locals
    let param1 = ivl1.mid();
    let guess = ivl2.mid();

    // Crv1 mid point
    let Some(mid_pt1) = eval_point_or_no(k, curve_of(geometry, crv1)?, param1)? else {
        return Ok(None);
    };

    // Drop Crv1 mid point to Crv2 - get drop distance
    let dropped = ignored(curve_of(geometry, crv2)?.drop_point(
        k,
        ivl2,
        mid_pt1,
        None,
        tol,
        Some(guess),
        SolverOperation::Intersect,
    ))?;
    Ok(dropped.and_then(|d| d.success.then_some(d.distance)))
}

/// Not upstream (#15718): whether `p` lies within `tol` of the segment `seg`, with an upper
/// bound of the distance: the distance to the nearer end when the computed foot falls
/// outside the segment (an end is a point of the segment, so that bounds the distance
/// whatever the foot's rounding), and otherwise the distance to the segment's line plus the
/// rounding of the foot and the line distance (the differences carry a few units in the
/// last place of the coordinates, amplified by `|p - a| / |b - a|`). `false` for a segment
/// of zero length and for any NaN.
pub fn end_within_segment(p: Point3, seg: [Point3; 2], tol: f64) -> bool {
    use crate::nurbs::math::gamma;
    let [a, b] = seg;
    let along = b - a;
    let length = along.length();
    let usable = length > 0.0;
    if !usable {
        return false;
    }
    let w = p - a;
    let s = w.dot(along) / (length * length);
    let scale = p.length() + a.length() + b.length();
    let bound = if s <= 0.0 {
        p.distance(a) + gamma(8) * (p.length() + a.length())
    } else if s >= 1.0 {
        p.distance(b) + gamma(8) * (p.length() + b.length())
    } else {
        w.cross(along).length() / length + gamma(16) * scale * (1.0 + w.length() / length)
    };
    bound < tol
}

/// Whether `param` is strictly inside `domain` of `curve`, also in 3d
/// (`sm_IsInterior`): inside the domain, and its point farther than `zone_tol_3d`
/// from both end points.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a missing curve; [`SolidError::Unported`] from
/// the evaluations.
pub fn is_interior<O: Copy>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    curve: Option<O>,
    domain: &Extent1d,
    param: f64,
    zone_tol_3d: f64,
) -> Result<bool> {
    // low work - When Param is outside of Curve domain - it's not interior
    if !domain.contains_value(param, 0.0) {
        return Ok(false);
    }

    // next: Check 3d Pts. if this param's Pt3d is within ZoneTol3d dist of a crv
    // endpoint it on the boundary not the interior
    let c = curve_of(geometry, curve)?;
    let (Some(crv_pt), Some(start_pt), Some(end_pt)) = (
        eval_point_or_no(k, c, param)?,
        eval_point_or_no(k, c, domain.min())?,
        eval_point_or_no(k, c, domain.max())?,
    ) else {
        return Ok(false);
    };

    if crv_pt.closer_than(zone_tol_3d, start_pt) {
        return Ok(false);
    }
    if crv_pt.closer_than(zone_tol_3d, end_pt) {
        return Ok(false);
    }
    Ok(true)
}

/// Drops `point` onto `curve` over `domain` (intersecting within `tol`, guessed at
/// `guess`) and tests the drop parameter with [`is_interior`].
pub fn drop_is_interior<O: Copy>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    curve: Option<O>,
    domain: &Extent1d,
    point: Point3,
    tol: f64,
    guess: f64,
) -> Result<bool> {
    let c = curve_of(geometry, curve)?;
    let dropped = ignored(c.drop_point(
        k,
        domain,
        point,
        None,
        tol,
        Some(guess),
        SolverOperation::Intersect,
    ))?;
    match dropped {
        Some(d) if d.success => is_interior(k, geometry, curve, domain, d.parameter, tol),
        _ => Ok(false),
    }
}

// ---- SmVertexDefinition -----------------------------------------------------------------

/// One point intersection between a topology object of each B-rep
/// (`SmVertexDefinition`).
#[derive(Debug, Clone, PartialEq)]
pub struct VertexDefinition<O> {
    /// `m_sPC1`: the B-rep 1 classification of the point.
    pub pc1: PointClassification<O>,
    /// `m_sPC2`: the B-rep 2 classification of the point.
    pub pc2: PointClassification<O>,
    /// `m_sPosition`.
    pub position: Point3,
    /// `m_dTol`.
    pub tol: f64,
    /// `m_dGap`.
    pub gap: f64,
    /// `m_pMyProtoVertex`.
    pub proto_vertex: Option<ProtoVertexId>,
    /// `m_pFinalVtx1`.
    pub final_vtx1: Option<O>,
    /// `m_pFinalVtx2`.
    pub final_vtx2: Option<O>,
    /// Not upstream (WR-410, tangency-labs/solidcore#1059; the SolidCraft fork's
    /// `m_dCrossingSine`): the sine of the angle at which the intersection curve that
    /// placed this definition crosses its source edge; `-1` when no such crossing placed
    /// it ([`VertexDefinition::place_by_crossing`]).
    pub crossing_sine: f64,
    /// Not upstream (WR-410): the classifications this definition had when the first
    /// crossing reached it, from which every later placement's stretch is certified
    /// ([`VertexDefinition::place_by_crossing`]); `None` before that.
    pub first_placement: Option<[PointClassification<O>; 2]>,
    /// Not upstream (WR-410): the intersection curve whose crossing placed this definition
    /// first and its parameter at that end; `None` before the first crossing or when the
    /// crossing named no curve.
    pub first_curve: Option<(O, f64)>,
    /// Not upstream (WR-306): the certain hull points of the curves this definition
    /// absorbed (`resolve_proto_edge`), each with the error bound of its coordinates,
    /// which [`VertexDefinition::set_position`] keeps within the tolerance.
    pub absorbed_hull: Vec<(Point3, f64)>,
    /// Not upstream: the B-rep (1 or 2) whose imprint keeps its vertex at the position, and
    /// the position this holds for: `resolve_vertex_definition` put that position on a seam
    /// edge of the other B-rep, and this B-rep's classification is on no seam
    /// ([`VertexDefinition::kept_on_seam_in`]). `None` before that, and when both
    /// classifications or neither are on a seam.
    pub seam_kept: Option<(i32, Point3)>,
}

/// Not upstream (WR-410; the SolidCraft fork's `sm_CrossingError`): how far along its
/// edge a crossing at angle `asin(crossing_sine)`, whose points lie `gap` apart, may
/// misplace a vertex definition: the gap over the sine, or `BIG_DOUBLE` when the curve
/// runs along the edge (within the angular tolerance) or the angle is unknown.
fn crossing_error(gap: f64, crossing_sine: f64) -> f64 {
    // (upstream's `!(sine >= min)`: a NaN sine is unknown too)
    if crossing_sine.partial_cmp(&det::sin(crate::geom::tol::ang_tol_rad()))
        == Some(core::cmp::Ordering::Less)
        || crossing_sine.is_nan()
    {
        return BIG_DOUBLE;
    }
    max2(gap, 0.0) / crossing_sine
}

/// Not upstream (WR-410): whether a vertex definition placed by `from` (its classifications
/// at the first crossing, made by the intersection curve `first_curve` at its parameter
/// there) and placed again by `to` stays one point. For each side classified on an edge
/// whose parameter moved, two certificates over the stretch of the edge between its two
/// parameters ([`curve_piece_gap_bound`], a bound over the whole piece with rounding
/// counted), both at most `tol`:
///
/// - the edge stays within `tol` of the other side's object all along it: its vertex's
///   point, its face's surface (matched by the straight map between the face's two
///   parameters) or its edge's curve (likewise), so every point of the stretch is a point of
///   both source objects;
/// - the edge stays within `tol` of the first crossing's curve all along it, matched to the
///   curve's piece from its parameter at the first crossing to the one nearest the new
///   point (a local drop, a witness only: the bound holds for any parameter; the straight
///   map is onto that piece, so each of the two lies within the bound of the other), so the
///   first crossing does not fix where along the stretch the curve meets the edge, and the
///   curve reaches the new point. A new point past the curve's end drops onto the end, and
///   the whole stretch must then lie within `tol` of that one point.
///
/// A steep first crossing leaves the edge at once, so it certifies only a stretch within
/// the tolerance; a grazing one runs along the edge as far as it stays within it, and no
/// farther (no reach argued from the angle). A side on a vertex has no stretch of its own;
/// its other side's edge bounds it. A side on a face whose uv moved is certified only as the
/// target of the other side's moved edge stretch (its surface piece between the two uv's);
/// a uv move without one is `false`. `false` also when a
/// classification's kind or object changed since `from`, the first crossing named no
/// curve, a drop or a bound is not made (another curve kind, a surface without a net) or a
/// bound is past `tol` (NaN included): the definition then keeps its placement.
///
/// # Errors
///
/// Those of resolving the classifications' objects and the kernel's unported and cancelled
/// statuses.
fn crossing_stretch_certified<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    from: &[PointClassification<O>; 2],
    first_curve: Option<(O, f64)>,
    to: [&PointClassification<O>; 2],
    tol: f64,
) -> Result<bool> {
    use crate::geom::global_solver::SolverOperation;
    use crate::query::curve_surface_gap::{curve_piece_gap_bound, PieceTarget};
    // (`bound <= tol`; NaN or no bound refuses)
    let within = |bound: Option<f64>| {
        matches!(
            bound.and_then(|g| g.partial_cmp(&tol)),
            Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal)
        )
    };
    for (a, b) in from.iter().zip(to) {
        if a.point_class() != b.point_class() || as_topology(a.object()) != as_topology(b.object())
        {
            return Ok(false);
        }
    }
    for (i, j) in [(0_usize, 1_usize), (1, 0)] {
        let (Some(a), Some(b), Some(oa), Some(ob)) =
            (from.get(i), to.get(i), from.get(j), to.get(j))
        else {
            return Ok(false);
        };
        // (a face's uv that moved is certified only as the target of the other side's
        // moved edge stretch, below; with no such stretch the move is not certified)
        if b.point_class() == PointClassType::Face
            && a.uv_param() != b.uv_param()
            && (ob.point_class() != PointClassType::Edge || oa.t_param() == ob.t_param())
        {
            return Ok(false);
        }
        // (only an edge's parameter moves along a stretch; equal ones have none)
        if b.point_class() != PointClassType::Edge || a.t_param() == b.t_param() {
            continue;
        }
        let Some(edge) = b.curve_object(geometry)? else {
            return Ok(false);
        };
        let stretch = [a.t_param(), b.t_param()];
        let target = match ob.point_class() {
            PointClassType::Vertex => PieceTarget::Point(ob.find_obj_point_3d(k, geometry)?),
            PointClassType::Face => {
                let Some(s) = ob.surface_object(geometry)? else {
                    return Ok(false);
                };
                PieceTarget::Surface(s, [oa.uv_param(), ob.uv_param()])
            }
            PointClassType::Edge => {
                let Some(c) = ob.curve_object(geometry)? else {
                    return Ok(false);
                };
                PieceTarget::Curve(c, [oa.t_param(), ob.t_param()])
            }
            _ => return Ok(false),
        };
        let on_other = curve_piece_gap_bound(k, edge, stretch, target, 0.01 * tol, tol)?;
        // the first crossing's curve, from its crossing to its point nearest the new one
        let Some((curve, s0)) = first_curve.and_then(|(o, s)| Some((geometry.curve(o)?, s))) else {
            return Ok(false);
        };
        let to_point = b.find_obj_point_3d(k, geometry)?;
        let dropped = match curve.drop_point(
            k,
            &curve.natural_interval(),
            to_point,
            None,
            tol,
            Some(s0),
            SolverOperation::Minimize,
        ) {
            Ok(d) => d,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(false),
        };
        if !dropped.success {
            return Ok(false);
        }
        // (the edge against the curve, matched end to end: the straight map is onto the
        // curve's piece, so every point of either lies within the bound of the other; a
        // drop onto the crossing itself makes the piece that point)
        let along = curve_piece_gap_bound(
            k,
            edge,
            stretch,
            PieceTarget::Curve(curve, [s0, dropped.parameter]),
            0.01 * tol,
            tol,
        )?;
        if !(within(on_other) && within(along)) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The most Newton steps [`common_point`] takes: a bound on the loop; convergence is
/// checked at each step, never assumed.
const COMMON_POINT_STEPS: usize = 32;

/// Not upstream (#3062): the value at `x` of the implicit equation of `a` and its gradient
/// (a plane, a cylinder or cone, a sphere; `None` for a torus, whose equation is quartic).
fn implicit_value(a: &crate::surface::implicit::Implicit, x: Point3) -> Option<(f64, Vec3)> {
    use crate::surface::implicit::Implicit;
    Some(match *a {
        Implicit::Plane { origin, normal } => ((x - origin).dot(normal), normal),
        Implicit::Cone {
            origin,
            axis,
            radius,
            tan_angle,
        } => {
            let u = x - origin;
            let h = u.dot(axis);
            let radial = u - axis * h;
            let r = radius + tan_angle * h;
            let f = radial.dot(radial) - r * r;
            let g = (radial - axis * (r * tan_angle)) * 2.0;
            (f, g)
        }
        Implicit::Sphere { centre, radius } => {
            let u = x - centre;
            (u.dot(u) - radius * radius, u * 2.0)
        }
        Implicit::Torus { .. } => return None,
    })
}

/// Not upstream (#3062): the common point of three analytic surfaces nearest `start`, by
/// Newton's method on their implicit equations: `None` where one is not a plane, cylinder,
/// cone or sphere, the normals do not span space at a step, or it does not converge in
/// [`COMMON_POINT_STEPS`] steps to within rounding of `start`'s size.
fn common_point(surfaces: [&Surface; 3], start: Point3) -> Option<Point3> {
    use crate::surface::implicit::AnalyticSupport;
    let of = |s: &Surface| AnalyticSupport::of(s).map(|a| a.implicit());
    let [s0, s1, s2] = surfaces;
    let eq = [of(s0)?, of(s1)?, of(s2)?];
    let size = 1.0 + start.max_dimension();
    let mut x = start;
    for _ in 0..COMMON_POINT_STEPS {
        let mut rows = [(0.0, Vec3::ZERO); 3];
        for (row, a) in rows.iter_mut().zip(&eq) {
            *row = implicit_value(a, x)?;
        }
        let [(f0, g0), (f1, g1), (f2, g2)] = rows;
        let det = g0.dot(g1.cross(g2));
        let scale = g0.length() * g1.length() * g2.length();
        if det.is_nan() || det.abs() <= EFF_ZERO * scale {
            return None;
        }
        // Cramer's rule for g_i . dx = -f_i
        let dx = (g1.cross(g2) * -f0 + g2.cross(g0) * -f1 + g0.cross(g1) * -f2) / det;
        x += dx;
        if dx.length() <= 4.0 * f64::EPSILON * size {
            return Some(x);
        }
    }
    None
}

/// The largest curvature of `a` at `x`, a bound on how fast its normal turns along it: none
/// for a plane, one over the radius there for a cylinder or cone (a cone's normal turns by
/// less, its radius's cosine over it), one over the radius for a sphere; infinite at a cone's
/// apex, `None` for a torus.
fn curvature_bound(a: &crate::surface::implicit::Implicit, x: Point3) -> Option<f64> {
    use crate::surface::implicit::Implicit;
    Some(match *a {
        Implicit::Plane { .. } => 0.0,
        Implicit::Cone {
            origin,
            axis,
            radius,
            tan_angle,
        } => {
            let r = (radius + tan_angle * (x - origin).dot(axis)).abs();
            if r > 0.0 {
                1.0 / r
            } else {
                f64::INFINITY
            }
        }
        Implicit::Sphere { radius, .. } => 1.0 / radius.abs(),
        Implicit::Torus { .. } => return None,
    })
}

/// Whether surfaces `a` and `b` are tangent at `x` as far as a point within `tol` of it can
/// tell (`None` where one is not a plane, cylinder, cone or sphere). Where two surfaces touch
/// along a line, at a point `d` off it each one's normal has turned from the shared one by at
/// most its curvature times `d`: within `tol`, their normals differ by up to `tol` times the
/// sum of the curvatures. Tangent there, the two do not cross at `x`, and with a third surface
/// they have no one common point: their equations meet in a double root, which rounding moves
/// along the line (a sheet's web running into its bend: 2.8e-6 at a hole across their line).
fn tangent_within(a: &Surface, b: &Surface, x: Point3, tol: f64) -> Option<bool> {
    use crate::surface::implicit::AnalyticSupport;
    implicits_tangent_within(
        &AnalyticSupport::of(a)?.implicit(),
        &AnalyticSupport::of(b)?.implicit(),
        x,
        tol,
    )
}

/// [`tangent_within`] on the surfaces' implicit equations.
pub fn implicits_tangent_within(
    a: &crate::surface::implicit::Implicit,
    b: &crate::surface::implicit::Implicit,
    x: Point3,
    tol: f64,
) -> Option<bool> {
    let (_, ga) = implicit_value(a, x)?;
    let (_, gb) = implicit_value(b, x)?;
    let sine = ga.cross(gb).length() / (ga.length() * gb.length());
    let turn = tol * (curvature_bound(a, x)? + curvature_bound(b, x)?);
    // (a NaN sine, from a zero gradient, is not a crossing either)
    Some(sine.is_nan() || sine <= turn)
}

impl<O: ClassObject + 'static> VertexDefinition<O> {
    /// Not upstream (#3062): where this definition is a crossing of an edge of one B-rep
    /// (between two faces) and a face of the other, all three on planes, cylinders, cones or
    /// spheres, it is placed at their common point, solved on the surfaces from its
    /// position: a curve crossing the edge at a grazing angle fixes the crossing along the
    /// edge only to the tolerance over the angle's sine, and the curves meeting there each
    /// come within tolerance of the third face at a different point. Moved only within the
    /// definition's own tolerance. Returns whether it moved.
    ///
    /// # Errors
    ///
    /// Those of the topology walks.
    pub fn place_on_three_surfaces(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
    ) -> Result<bool> {
        let (edge_pc, face_pc) = match (self.pc1.point_class(), self.pc2.point_class()) {
            (PointClassType::Edge, PointClassType::Face) => (self.pc1, self.pc2),
            (PointClassType::Face, PointClassType::Edge) => (self.pc2, self.pc1),
            _ => return Ok(false),
        };
        let (Some(eo), Some(fo)) = (edge_pc.object(), face_pc.object()) else {
            return Ok(false);
        };
        let (Some((eb, EntityRef::Edge(e))), Some((fb, EntityRef::Face(f)))) =
            (geometry.topology_entity(eo), geometry.topology_entity(fo))
        else {
            return Ok(false);
        };
        let [a, b] = edge::faces(eb, e, None)?[..] else {
            return Ok(false);
        };
        let (Some(sa), Some(sb), Some(sf)) = (
            crate::topology::face::p2::surface(eb, a)?,
            crate::topology::face::p2::surface(eb, b)?,
            crate::topology::face::p2::surface(fb, f)?,
        ) else {
            return Ok(false);
        };
        // An edge whose two faces are tangent where it is crossed (a flat running into a
        // round) is not a crease the three surfaces fix a point on: left where the crossing put it.
        if tangent_within(sa, sb, self.position, self.tolerance(k)) != Some(false) {
            return Ok(false);
        }
        let Some(x) = common_point([sa, sb, sf], self.position) else {
            return Ok(false);
        };
        let moved = x.distance(self.position);
        if moved.is_nan() || moved > self.tolerance(k) {
            return Ok(false);
        }
        // Already at the common point to rounding: left as it is, bit for bit, so a vertex
        // the crossing placed exactly is not nudged by the last digits of the solve.
        if moved <= 8.0 * f64::EPSILON * (1.0 + self.position.max_dimension()) {
            return Ok(false);
        }
        self.position = x;
        Ok(true)
    }

    /// `SmVertexDefinition(pCtx, cpPC1, cpPC2, rPosition, dTol, dGap, pOwner)`: copies
    /// the classifications and computes their parameters at `position` when unset
    /// (statuses ignored); a non-positive `gap` becomes the distance between the two
    /// object points, at least either classification's gap.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the classifications (topology objects, surface
    /// point solves).
    pub fn new(
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pc1: &PointClassification<O>,
        pc2: &PointClassification<O>,
        position: Point3,
        tol: f64,
        gap: f64,
        owner: Option<ProtoVertexId>,
    ) -> Result<Self> {
        let mut vd = Self {
            pc1: *pc1,
            pc2: *pc2,
            position,
            tol,
            gap,
            proto_vertex: owner,
            final_vtx1: None,
            final_vtx2: None,
            crossing_sine: -1.0,
            first_placement: None,
            first_curve: None,
            absorbed_hull: Vec::new(),
            seam_kept: None,
        };

        if !vd.pc1.are_parameters_set() {
            ignore_status(vd.pc1.compute_point_parameters(k, geometry, position))?;
        }
        if !vd.pc2.are_parameters_set() {
            ignore_status(vd.pc2.compute_point_parameters(k, geometry, position))?;
        }

        if gap <= 0.0 {
            let pt1 = obj_point(k, &vd.pc1, geometry)?;
            let pt2 = obj_point(k, &vd.pc2, geometry)?;
            vd.gap = pt1.distance(pt2);
            vd.gap = max2(vd.gap, pc1.gap_3d(k, geometry, None)?);
            vd.gap = max2(vd.gap, pc2.gap_3d(k, geometry, None)?);
        }
        Ok(vd)
    }

    /// The position (`GetPosition`).
    #[must_use]
    pub const fn position(&self) -> Point3 {
        self.position
    }

    /// Not upstream (WR-410, tangency-labs/solidcore#1059; the SolidCraft fork's
    /// `SmVertexDefinition::PlaceByCrossing`): places this definition by another
    /// intersection curve's crossing of its source edge (`pc1`, `pc2`, the crossing's
    /// classifications against this definition's objects, at angle
    /// `asin(crossing_sine)`) when that crossing fixes it more closely. The first
    /// crossing placed it. A later one replaces the point parameters on the source
    /// objects (an edge's t, a face's uv), the gap, the position and the crossing angle
    /// only when its points lie within both objects' tolerance of each other (a farther
    /// one is another point the proto vertex took in), its misplacement bound
    /// (`crossing_error`) is smaller, and the stretch between the first placement and the
    /// new one is certified one point ([`crossing_stretch_certified`]): every point of the
    /// source edge between its two parameters lies within this definition's tolerance of
    /// the other object and of the first crossing's curve (`curve`, the intersection curve
    /// and its parameter at this end, kept from the first crossing), by bounds over the
    /// whole piece with rounding counted. Without
    /// that certificate the definition keeps its placement (the first crossing's, as
    /// upstream). Each later crossing is certified from the first placement, so which one
    /// places the definition last does not depend on the order they arrive in (the least
    /// misplacement bound among the certified ones; of equal ones, the first). Returns
    /// whether it was placed again.
    ///
    /// # Errors
    ///
    /// Those of `FindObjPoint3d`, the objects' zone tolerances and
    /// [`find_position_from_pcs`].
    pub fn place_by_crossing(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pc1: &PointClassification<O>,
        pc2: &PointClassification<O>,
        crossing_sine: f64,
        curve: Option<(O, f64)>,
    ) -> Result<bool> {
        if self.crossing_sine < 0.0 {
            // The first crossing to reach this VertexDefinition placed it.
            self.crossing_sine = crossing_sine;
            self.first_placement = Some([self.pc1, self.pc2]);
            self.first_curve = curve;
            return Ok(false);
        }

        // This VertexDefinition with the crossing's point parameters.
        let mut pcs = [self.pc1, self.pc2];
        for (pc, new) in pcs.iter_mut().zip([pc1, pc2]) {
            if !new.are_parameters_set() {
                return Ok(false);
            }
            match pc.point_class() {
                PointClassType::Edge => pc.set_t_param(new.t_param(), false),
                PointClassType::Face => pc.set_uv_param(new.uv_param()),
                _ => continue,
            }
            pc.set_gap_3d(new.gap_3d(k, geometry, None)?);
        }
        let [mut pc1, mut pc2] = pcs;
        let pt1 = pc1.find_obj_point_3d(k, geometry)?;
        let pt2 = pc2.find_obj_point_3d(k, geometry)?;
        let gap = max2(
            max2(pt1.distance(pt2), pc1.gap_3d(k, geometry, None)?),
            pc2.gap_3d(k, geometry, None)?,
        );

        // Points farther apart than both source objects' tolerances are no point on
        // both: the crossing is another point that the ProtoVertex's containment radius
        // took in (the far end of a short curve it absorbs), not this one placed again.
        let obj_tol = max2(
            pc1.obj_zone_tol_3d(k, geometry)?,
            pc2.obj_zone_tol_3d(k, geometry)?,
        );
        // (upstream's `!(gap <= tol)` and `!(new < old)`: NaN keeps the placement)
        if !matches!(
            gap.partial_cmp(&obj_tol),
            Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal)
        ) {
            return Ok(false);
        }
        let (new_error, old_error) = (
            crossing_error(gap, crossing_sine),
            crossing_error(self.gap, self.crossing_sine),
        );
        if new_error.partial_cmp(&old_error) != Some(core::cmp::Ordering::Less) {
            return Ok(false);
        }

        let position = find_position_from_pcs(k, geometry, &mut pc1, &mut pc2)?;
        // Both points lie on both objects, but they are one point only where the objects
        // stay within the same tolerance of each other all the way between them; else the
        // crossing is another point the proto vertex took in, and moving there would carry
        // the proto vertex away from what placed it.
        let Some(first) = self.first_placement else {
            return Ok(false);
        };
        if !crossing_stretch_certified(
            k,
            geometry,
            &first,
            self.first_curve,
            [&pc1, &pc2],
            self.tolerance(k),
        )? {
            return Ok(false);
        }
        self.pc1 = pc1;
        self.pc2 = pc2;
        self.position = position.position;
        self.tol = max2(self.tol, position.deviation);
        self.gap = gap;
        self.crossing_sine = crossing_sine;
        Ok(true)
    }

    /// The tolerance (`GetTolerance`, as an `SmZoneTol3d`).
    #[must_use]
    pub fn tolerance(&self, k: &Kernel) -> f64 {
        zone_tol3d(k, self.tol)
    }

    /// The gap between the two source objects (`GetGap`).
    #[must_use]
    pub const fn gap(&self) -> f64 {
        self.gap
    }

    /// The vertex made in B-rep `which` (1, else 2) by the imprint
    /// (`GetFinalVertex`).
    #[must_use]
    pub const fn final_vertex(&self, which: i32) -> Option<O> {
        if which == 1 {
            self.final_vtx1
        } else {
            self.final_vtx2
        }
    }

    /// The owning proto vertex (`GetProtoVertex`).
    #[must_use]
    pub const fn proto_vertex(&self) -> Option<ProtoVertexId> {
        self.proto_vertex
    }

    /// The B-rep 1 topology object (`GetBrep1Topo`: the classification object when
    /// it is topology).
    #[must_use]
    pub fn brep1_topo(&self) -> Option<O> {
        as_topology(self.pc1.object())
    }

    /// The B-rep 2 topology object (`GetBrep2Topo`).
    #[must_use]
    pub fn brep2_topo(&self) -> Option<O> {
        as_topology(self.pc2.object())
    }

    /// The B-rep 1 classification type (`GetBrep1TopoType`).
    #[must_use]
    pub const fn brep1_topo_type(&self) -> PointClassType {
        self.pc1.point_class()
    }

    /// The B-rep 2 classification type (`GetBrep2TopoType`).
    #[must_use]
    pub const fn brep2_topo_type(&self) -> PointClassType {
        self.pc2.point_class()
    }

    /// The topology object in B-rep `which` (1, else 2) (`GetSrcTopo`).
    #[must_use]
    pub fn src_topo(&self, which: i32) -> Option<O> {
        if which == 1 {
            self.brep1_topo()
        } else {
            self.brep2_topo()
        }
    }

    /// The classification type in B-rep `which` (`GetSrcTopo_TYPE`).
    #[must_use]
    pub const fn src_topo_type(&self, which: i32) -> PointClassType {
        if which == 1 {
            self.brep1_topo_type()
        } else {
            self.brep2_topo_type()
        }
    }

    /// The edge parameter in B-rep `which` (`GetBrepTParam`).
    #[must_use]
    pub const fn brep_t_param(&self, which: i32) -> f64 {
        if which == 1 {
            self.pc1.t_param()
        } else {
            self.pc2.t_param()
        }
    }

    /// The face parameters in B-rep `which` (`GetBrepUVParam`).
    #[must_use]
    pub const fn brep_uv_param(&self, which: i32) -> Point2 {
        if which == 1 {
            self.pc1.uv_param()
        } else {
            self.pc2.uv_param()
        }
    }

    /// The classification in B-rep `which` (`GetBrepPointClassif`).
    #[must_use]
    pub const fn brep_point_classif(&self, which: i32) -> &PointClassification<O> {
        if which == 1 {
            &self.pc1
        } else {
            &self.pc2
        }
    }

    /// Mutable access to the classification in B-rep `which` (`GetBrepPointClassif`).
    pub fn brep_point_classif_mut(&mut self, which: i32) -> &mut PointClassification<O> {
        if which == 1 {
            &mut self.pc1
        } else {
            &mut self.pc2
        }
    }

    /// Not upstream: the B-rep (1 or 2) whose imprint keeps its vertex at the position:
    /// `resolve_vertex_definition` put the position on a seam edge of the other B-rep, this
    /// B-rep's classification was on no seam then, and the position has not moved since.
    /// `None` otherwise: each B-rep's vertex is then placed as upstream places it.
    #[must_use]
    pub fn kept_on_seam_in(&self) -> Option<i32> {
        self.seam_kept
            .filter(|&(_, at)| at == self.position)
            .map(|(which, _)| which)
    }

    /// Not upstream (WR-306): the tolerance this definition needs at `position` to keep
    /// every absorbed hull point ([`VertexDefinition::absorb_hull`]) covered, by the same
    /// rounded distance `resolve_proto_edge` took it in by,
    /// `|p - position| * (1 + gamma(8)) + 2 * err`, and never below its tolerance now;
    /// `None` when a distance is not finite.
    #[must_use]
    pub fn covering_tolerance(&self, k: &Kernel, position: Point3) -> Option<f64> {
        let mut needed = self.tolerance(k);
        for &(p, err) in &self.absorbed_hull {
            let d = p.distance(position) * (1.0 + gamma(8)) + 2.0 * err;
            if !d.is_finite() {
                return None;
            }
            needed = max2(needed, d);
        }
        Some(needed)
    }

    /// Sets the position (`SetPosition`). Not upstream (WR-306): the tolerance then grows,
    /// never shrinks, to [`VertexDefinition::covering_tolerance`] at the new position, so
    /// each curve the definition absorbed stays within its tolerance.
    ///
    /// # Errors
    ///
    /// [`SolidError::Failed`] (a topology failure) when a hull point's distance from
    /// `position` is not finite; the definition is left unchanged then.
    pub fn set_position(&mut self, k: &Kernel, position: Point3) -> Result<()> {
        let needed = self.covering_tolerance(k, position).ok_or_else(|| {
            SolidError::topology(
                OP_SET_POSITION,
                TopologyFailure::AbsorbedCurveAtNoFiniteDistance,
            )
        })?;
        self.position = position;
        if needed > self.tolerance(k) {
            self.tol = needed;
        }
        Ok(())
    }

    /// Not upstream (WR-306): records the certain hull points (each with the error bound
    /// of its coordinates) of a curve this definition absorbed, for
    /// [`VertexDefinition::set_position`] to keep covered.
    pub fn absorb_hull(&mut self, points: impl IntoIterator<Item = (Point3, f64)>) {
        self.absorbed_hull.extend(points);
    }

    /// Not upstream (WR-306): the hull points recorded by
    /// [`VertexDefinition::absorb_hull`].
    #[must_use]
    pub fn absorbed_hull(&self) -> &[(Point3, f64)] {
        &self.absorbed_hull
    }

    /// Not upstream (WR-306): takes over the hull points `points` of a definition combined
    /// into this one, and grows the tolerance, never shrinks it, to
    /// [`VertexDefinition::covering_tolerance`] where the definition is, so the curves that
    /// definition absorbed stay within this one's tolerance.
    ///
    /// # Errors
    ///
    /// [`SolidError::Failed`] (a topology failure) when a point's distance from the
    /// position is not finite; the definition is left unchanged then.
    pub fn take_over_hull(&mut self, k: &Kernel, points: &[(Point3, f64)]) -> Result<()> {
        let kept = self.absorbed_hull.len();
        self.absorbed_hull.extend_from_slice(points);
        let position = self.position;
        if let Err(e) = self.set_position(k, position) {
            self.absorbed_hull.truncate(kept);
            return Err(e);
        }
        Ok(())
    }

    /// Sets the owning proto vertex (`SetProtoVertex`).
    pub fn set_proto_vertex(&mut self, pv: Option<ProtoVertexId>) {
        self.proto_vertex = pv;
    }

    /// Sets the vertex of B-rep `which` (1, else 2) (`SetFinalVertex`).
    pub fn set_final_vertex(&mut self, which: i32, vertex: Option<O>) {
        if which == 1 {
            self.final_vtx1 = vertex;
        } else {
            self.final_vtx2 = vertex;
        }
    }

    /// Sets the classification object of B-rep `which` (`SetSrcTopo`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `which` other than 1 and 2.
    pub fn set_src_topo(&mut self, which: i32, t: PointClassType, topo: Option<O>) -> Result<()> {
        if which == 1 {
            self.pc1.set_class_object(t, topo);
        } else if which == 2 {
            self.pc2.set_class_object(t, topo);
        } else {
            return Err(SolidError::topology(
                OP_SRC_TOPO,
                TopologyFailure::BrepSideNotOneOrTwo { which },
            ));
        }
        Ok(())
    }

    /// Recomputes both classifications' parameters at the position
    /// (`SetPointParameters`; statuses ignored upstream, passed on as the fork does,
    /// bcc6f01).
    ///
    /// # Errors
    ///
    /// Those of the classifications.
    pub fn set_point_parameters(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
    ) -> Result<()> {
        self.pc1
            .compute_point_parameters(k, geometry, self.position)?;
        self.pc2
            .compute_point_parameters(k, geometry, self.position)?;
        Ok(())
    }
}

// ---- SmEdgeDefinition -------------------------------------------------------------------

/// The `SM_TYPE` of a source topology object, as an [`EdgeDefinition`] caches it
/// (`m_pSrcTopo1_TYPE`).
pub fn src_type<O: ClassObject + 'static>(topo: O) -> ClassObjectKind {
    topo.class_kind()
}

// ---- SmProtoVertex ----------------------------------------------------------------------

/// A set of vertex definitions at about the same position (`SmProtoVertex`).
#[derive(Debug, Clone, PartialEq)]
pub struct ProtoVertex {
    /// `m_sPosition`.
    pub position: Point3,
    /// `m_dTol`.
    pub tol: f64,
    /// `m_sVertexDefinitions`.
    pub vertex_defs: Vec<VertexDefId>,
    /// `m_sProtoEdges` (a closed proto edge is listed twice).
    pub proto_edges: Vec<ProtoEdgeId>,
    /// The SMLib fork's `m_bAbsorbedProtoEdge`: a degenerate proto edge of ours was dropped,
    /// so our vertices stand for its curve (WR-306, opt-in).
    pub absorbed_proto_edge: bool,
    /// Not upstream (#16637): the computed points (positions and object points) of the
    /// vertex definitions combined away at this proto vertex, the attached curve ends
    /// evaluated when it combined them, and the points of the definitions that remained
    /// when it moved, which every write of its position covers
    /// ([`ProtoVertex::set_position`]).
    pub absorbed_points: Vec<Point3>,
    /// Not upstream (#16637): a point to absorb here (of a definition combined away or an
    /// attached curve end) could not be computed, so `absorbed_points` is incomplete and
    /// `resolve_proto_vertex` leaves the position where upstream puts it.
    pub absorbed_unbounded: bool,
}

impl ProtoVertex {
    /// Whether a degenerate proto edge of this proto vertex was dropped (the fork's
    /// `AbsorbedProtoEdge`, WR-306).
    #[must_use]
    pub const fn absorbed_proto_edge(&self) -> bool {
        self.absorbed_proto_edge
    }

    /// Not upstream (#16637): the computed points (positions and object points) of the
    /// vertex definitions combined away at this proto vertex, the attached curve ends
    /// evaluated when it combined them, and, when it moved, the points of the definitions
    /// that remained and the attached curve ends that trace to them.
    #[must_use]
    pub fn absorbed_points(&self) -> &[Point3] {
        &self.absorbed_points
    }

    /// Not upstream (#16637): whether a point to absorb here could not be computed (so
    /// [`ProtoVertex::absorbed_points`] is incomplete).
    #[must_use]
    pub const fn absorbed_unbounded(&self) -> bool {
        self.absorbed_unbounded
    }

    /// Not upstream (#16637): records the computed points of vertex definitions combined
    /// away at this proto vertex, and whether every point of them was computed. It does not
    /// change the tolerance: the caller places the vertex ([`ProtoVertex::set_position`])
    /// or covers the points where it is ([`ProtoVertex::cover_absorbed`]).
    pub fn absorb(&mut self, points: &[Point3], bounded: bool) {
        self.absorbed_points.extend_from_slice(points);
        self.absorbed_unbounded = self.absorbed_unbounded || !bounded;
    }

    /// Not upstream (#16637): widens the tolerance to reach every absorbed point from the
    /// position: the largest computed distance, rounded up by `γ_4` for the distance's own
    /// rounding. Distances between computed points only, no stored gap and no estimate.
    /// A non-finite distance (a non-finite position, or a distance that overflows) never
    /// widens, so the tolerance stays finite; that point is then not covered, so it marks
    /// the absorbed points unbounded ([`ProtoVertex::absorbed_unbounded`]: no later move).
    pub fn cover_absorbed(&mut self) {
        use crate::nurbs::math::gamma;
        let mut reach = 0.0_f64;
        for &at in &self.absorbed_points {
            let r = self.position.distance(at) * (1.0 + gamma(4));
            if !r.is_finite() {
                self.absorbed_unbounded = true;
            } else if r > reach {
                reach = r;
            }
        }
        if reach > self.tol {
            self.tol = reach;
        }
    }

    /// Not upstream: the largest distance from `centre` to any point in
    /// [`ProtoVertex::absorbed_points`], or `0.0` when none are recorded, the set is
    /// incomplete ([`ProtoVertex::absorbed_unbounded`]), or any distance is non-finite.
    #[must_use]
    pub fn absorbed_reach(&self, centre: Point3) -> f64 {
        if self.absorbed_points.is_empty() || self.absorbed_unbounded {
            return 0.0;
        }
        let mut reach = 0.0_f64;
        for &at in &self.absorbed_points {
            let d = centre.distance(at);
            if !d.is_finite() {
                return 0.0;
            }
            if d > reach {
                reach = d;
            }
        }
        reach
    }

    /// Marks a degenerate proto edge of this proto vertex as dropped (the fork's
    /// `SetAbsorbedProtoEdge`, WR-306).
    pub fn set_absorbed_proto_edge(&mut self) {
        self.absorbed_proto_edge = true;
    }

    /// The position (`GetPosition`).
    #[must_use]
    pub const fn position(&self) -> Point3 {
        self.position
    }

    /// Sets the position (through `GetPosition`'s reference). Not upstream (#16637): the
    /// tolerance then grows to cover every absorbed point from there
    /// ([`ProtoVertex::cover_absorbed`]); with none absorbed it is upstream's write. A
    /// vertex that absorbed points is not moved to a non-finite position, from which no
    /// distance to them could be measured: it stays where it is, still covering them.
    pub fn set_position(&mut self, position: Point3) {
        let finite = position.x.is_finite() && position.y.is_finite() && position.z.is_finite();
        if finite || self.absorbed_points.is_empty() {
            self.position = position;
        }
        self.cover_absorbed();
    }

    /// The tolerance (`GetTolerance`, as an `SmZoneTol3d`).
    #[must_use]
    pub fn tolerance(&self, k: &Kernel) -> f64 {
        zone_tol3d(k, self.tol)
    }

    /// The raw tolerance `m_dTol`.
    #[must_use]
    pub const fn raw_tolerance(&self) -> f64 {
        self.tol
    }

    /// Sets the raw tolerance `m_dTol` (the writes of `AddVertexDefinition`).
    pub fn set_raw_tolerance(&mut self, tol: f64) {
        self.tol = tol;
    }

    /// `GetNumVertexDefinitions`.
    #[must_use]
    pub fn num_vertex_definitions(&self) -> usize {
        self.vertex_defs.len()
    }

    /// `GetNumProtoEdges`.
    #[must_use]
    pub fn num_proto_edges(&self) -> usize {
        self.proto_edges.len()
    }

    /// The vertex definitions (`GetVertexDefinitions`).
    #[must_use]
    pub fn vertex_definitions(&self) -> &[VertexDefId] {
        &self.vertex_defs
    }

    /// Mutable access to the vertex definitions (`GetVertexDefinitions`).
    pub fn vertex_definitions_mut(&mut self) -> &mut Vec<VertexDefId> {
        &mut self.vertex_defs
    }

    /// The connected proto edges (`GetProtoEdges`).
    #[must_use]
    pub fn proto_edges(&self) -> &[ProtoEdgeId] {
        &self.proto_edges
    }

    /// Mutable access to the connected proto edges (`GetProtoEdges`).
    pub fn proto_edges_mut(&mut self) -> &mut Vec<ProtoEdgeId> {
        &mut self.proto_edges
    }

    /// Forgets the vertex definitions (`ClearVertexDefinitions`).
    pub fn clear_vertex_definitions(&mut self) {
        self.vertex_defs.clear();
    }

    /// Lists `pe`, even when already listed (`AddProtoEdge`, design decision DD1).
    pub fn add_proto_edge(&mut self, pe: ProtoEdgeId) {
        self.proto_edges.push(pe);
    }

    /// Unlists the first entry `vd` (`RemoveVertexDefinition`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `vd` is not listed.
    pub fn remove_vertex_definition(&mut self, vd: VertexDefId) -> Result<()> {
        match self.vertex_defs.iter().position(|&x| x == vd) {
            Some(i) => {
                self.vertex_defs.remove(i);
                Ok(())
            }
            None => Err(SolidError::topology(OP, TopologyFailure::NotOnOwnerList)),
        }
    }

    /// Unlists the first entry `pe` (`RemoveProtoEdge`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `pe` is not listed.
    pub fn remove_proto_edge(&mut self, pe: ProtoEdgeId) -> Result<()> {
        match self.proto_edges.iter().position(|&x| x == pe) {
            Some(i) => {
                self.proto_edges.remove(i);
                Ok(())
            }
            None => Err(SolidError::topology(OP, TopologyFailure::NotOnOwnerList)),
        }
    }
}

// ---- SmProtoEdge ------------------------------------------------------------------------

/// A set of edge definitions along about the same curve between two proto vertices
/// (`SmProtoEdge`).
#[derive(Debug, Clone, PartialEq)]
pub struct ProtoEdge {
    /// `m_pXSectInterval`.
    pub xsect_interval: Extent1d,
    /// `m_pStartPV`.
    pub start_pv: Option<ProtoVertexId>,
    /// `m_pEndPV`.
    pub end_pv: Option<ProtoVertexId>,
    /// `m_sEdgeDefs`.
    pub edge_defs: Vec<EdgeDefId>,
    /// `m_dTol`.
    pub tol: f64,
    /// `m_sOverlappingPEs`.
    pub overlapping_pes: Vec<ProtoEdgeId>,
    /// `m_sCoincPFs`.
    pub coinc_pfs: Vec<ProtoFaceId>,
}

impl ProtoEdge {
    /// The interval (`GetXSectInterval`).
    #[must_use]
    pub const fn xsect_interval(&self) -> Extent1d {
        self.xsect_interval
    }

    /// The tolerance (`GetTolerance`, as an `SmZoneTol3d`).
    #[must_use]
    pub fn tolerance(&self, k: &Kernel) -> f64 {
        zone_tol3d(k, self.tol)
    }

    /// The raw tolerance `m_dTol`.
    #[must_use]
    pub const fn raw_tolerance(&self) -> f64 {
        self.tol
    }

    /// Sets the raw tolerance `m_dTol` (the write of `CombineProtoEdge`).
    pub fn set_raw_tolerance(&mut self, tol: f64) {
        self.tol = tol;
    }

    /// The start proto vertex (`GetStartProtoVertex`).
    #[must_use]
    pub const fn start_proto_vertex(&self) -> Option<ProtoVertexId> {
        self.start_pv
    }

    /// The end proto vertex (`GetEndProtoVertex`).
    #[must_use]
    pub const fn end_proto_vertex(&self) -> Option<ProtoVertexId> {
        self.end_pv
    }

    /// The overlapping proto edges (`GetOverlappingPEs`).
    #[must_use]
    pub fn overlapping_pes(&self) -> &[ProtoEdgeId] {
        &self.overlapping_pes
    }

    /// Empties the overlapping proto edges (`GetOverlappingPEs().ReSet()`).
    pub fn clear_overlapping_pes(&mut self) {
        self.overlapping_pes.clear();
    }

    /// `GetNumEdgeDefinitions`.
    #[must_use]
    pub fn num_edge_definitions(&self) -> usize {
        self.edge_defs.len()
    }

    /// The edge definitions (`GetEdgeDefinitions`).
    #[must_use]
    pub fn edge_definitions(&self) -> &[EdgeDefId] {
        &self.edge_defs
    }

    /// Mutable access to the edge definitions (`GetEdgeDefinitions`).
    pub fn edge_definitions_mut(&mut self) -> &mut Vec<EdgeDefId> {
        &mut self.edge_defs
    }

    /// The coincident proto faces this edge bounds (`GetCoincProtoFaces`).
    #[must_use]
    pub fn coinc_proto_faces(&self) -> &[ProtoFaceId] {
        &self.coinc_pfs
    }

    /// The coincident proto faces, for the edits upstream makes to `m_sCoincPFs`.
    pub fn coinc_proto_faces_mut(&mut self) -> &mut Vec<ProtoFaceId> {
        &mut self.coinc_pfs
    }

    /// Sets the interval (`SetXSectInterval`).
    pub fn set_xsect_interval(&mut self, interval: Extent1d) {
        self.xsect_interval = interval;
    }

    /// Sets the start proto vertex (`SetStartProtoVertex`).
    pub fn set_start_proto_vertex(&mut self, pv: Option<ProtoVertexId>) {
        self.start_pv = pv;
    }

    /// Sets the end proto vertex (`SetEndProtoVertex`).
    pub fn set_end_proto_vertex(&mut self, pv: Option<ProtoVertexId>) {
        self.end_pv = pv;
    }

    /// Lists an overlapping proto edge (`AddOverlappingPE`).
    pub fn add_overlapping_pe(&mut self, pe: ProtoEdgeId) {
        self.overlapping_pes.push(pe);
    }

    /// Lists overlapping proto edges (`AppendOverlappingPEs`).
    pub fn append_overlapping_pes(&mut self, pes: &[ProtoEdgeId]) {
        self.overlapping_pes.extend_from_slice(pes);
    }

    /// Forgets the edge definitions (`ClearEdgeDefinitions`).
    pub fn clear_edge_definitions(&mut self) {
        self.edge_defs.clear();
    }

    /// Replaces `old_pv` by `new_pv` at either end (`ReplaceProtoVertex`).
    pub fn replace_proto_vertex(
        &mut self,
        old_pv: Option<ProtoVertexId>,
        new_pv: Option<ProtoVertexId>,
    ) {
        if self.start_pv == old_pv {
            self.start_pv = new_pv;
        }
        if self.end_pv == old_pv {
            self.end_pv = new_pv;
        }
    }

    /// Unlists the first entry `ed` (`RemoveEdgeDefinition`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `ed` is not listed.
    pub fn remove_edge_definition(&mut self, ed: EdgeDefId) -> Result<()> {
        match self.edge_defs.iter().position(|&x| x == ed) {
            Some(i) => {
                self.edge_defs.remove(i);
                Ok(())
            }
            None => Err(SolidError::topology(OP, TopologyFailure::NotOnOwnerList)),
        }
    }

    /// Clears the ends equal to `pv` (`RemoveProtoVertex`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when neither end is `pv`.
    pub fn remove_proto_vertex(&mut self, pv: Option<ProtoVertexId>) -> Result<()> {
        let mut deleted = false;
        if pv == self.start_pv {
            self.start_pv = None;
            deleted = true;
        }
        if pv == self.end_pv {
            self.end_pv = None;
            deleted = true;
        }
        if deleted {
            Ok(())
        } else {
            Err(SolidError::topology(
                OP,
                TopologyFailure::ProtoVertexNotAnEnd,
            ))
        }
    }
}

// ---- SmProtoFace ------------------------------------------------------------------------

/// A coincident face pair of the two B-reps and the proto edges bounding it
/// (`SmProtoFace`).
#[derive(Debug, Clone, PartialEq)]
pub struct ProtoFace<O> {
    /// `m_pBrep1Face`.
    pub brep1_face: Option<O>,
    /// `m_pBrep2Face`.
    pub brep2_face: Option<O>,
    /// `m_sCoincPEs`.
    pub coinc_pes: Vec<ProtoEdgeId>,
}

impl<O: ClassObject + 'static> ProtoFace<O> {
    /// The face of B-rep `which` (1, else 2) (`GetSrcTopo`).
    #[must_use]
    pub const fn src_topo(&self, which: i32) -> Option<O> {
        if which == 1 {
            self.brep1_face
        } else {
            self.brep2_face
        }
    }

    /// Always [`PointClassType::Face`] (`GetSrcTopo_TYPE`).
    #[must_use]
    pub const fn src_topo_type(&self, _which: i32) -> PointClassType {
        PointClassType::Face
    }

    /// The bounding proto edges (`GetCoincProtoEdges`).
    #[must_use]
    pub fn coinc_proto_edges(&self) -> &[ProtoEdgeId] {
        &self.coinc_pes
    }

    /// The bounding proto edges, for the edits of the list upstream makes through the
    /// pointer `GetCoincProtoEdges` returns.
    pub fn coinc_proto_edges_mut(&mut self) -> &mut Vec<ProtoEdgeId> {
        &mut self.coinc_pes
    }

    /// Sets the face of B-rep `which` (1, else 2): the object when it is a face
    /// (`SetSrcTopo`, `SM_CAST_PTR(SmFace, pTopo)`).
    pub fn set_src_topo(&mut self, which: i32, _t: PointClassType, topo: Option<O>) {
        let face = topo.filter(|t| t.class_kind() == ClassObjectKind::Face);
        if which == 1 {
            self.brep1_face = face;
        } else {
            self.brep2_face = face;
        }
    }
}

/// Minimum listed proto-vertex count before activating the 3D spatial grid so tiny
/// booleans (e.g. single-cylinder sequential cuts) pay zero grid allocation overhead.
pub const PV_SPATIAL_THRESHOLD: usize = 24;

/// Derived per-PV region index storing `(region_seq, DeclaredContact)` in exact
/// chronological `self.regions` order. Ignored by `PartialEq`.
#[derive(Debug, Clone, Default)]
pub struct PvRegionIndex {
    next_seq: u64,
    by_pv: Vec<Vec<(u64, DeclaredContact)>>,
}

impl PartialEq for PvRegionIndex {
    fn eq(&self, _other: &Self) -> bool {
        true
    }
}

impl PvRegionIndex {
    pub fn clear(&mut self) {
        self.next_seq = 0;
        self.by_pv.clear();
    }

    pub fn push(&mut self, pv: ProtoVertexId, region: DeclaredContact) {
        let idx = pv.0 as usize;
        if self.by_pv.len() <= idx {
            self.by_pv.resize_with(idx + 1, Vec::new);
        }
        let seq = self.next_seq;
        self.next_seq = seq.wrapping_add(1);
        if let Some(list) = self.by_pv.get_mut(idx) {
            list.push((seq, region));
        }
    }

    pub fn of(&self, pv: ProtoVertexId) -> &[(u64, DeclaredContact)] {
        self.by_pv.get(pv.0 as usize).map_or(&[], Vec::as_slice)
    }

    pub fn clear_pv(&mut self, pv: ProtoVertexId) {
        if let Some(list) = self.by_pv.get_mut(pv.0 as usize) {
            list.clear();
        }
    }

    pub fn merge_into(&mut self, target: ProtoVertexId, source: ProtoVertexId) {
        if target == source {
            return;
        }
        let Some(src) = self.by_pv.get_mut(source.0 as usize).map(core::mem::take) else {
            return;
        };
        if src.is_empty() {
            return;
        }
        let dst_idx = target.0 as usize;
        if self.by_pv.len() <= dst_idx {
            self.by_pv.resize_with(dst_idx + 1, Vec::new);
        }
        let Some(dst) = self.by_pv.get_mut(dst_idx) else {
            return;
        };
        if dst.is_empty() {
            *dst = src;
            return;
        }
        let old_dst = core::mem::take(dst);
        let mut merged = Vec::new();
        let (mut i, mut j) = (0usize, 0usize);
        while let (Some(&a), Some(&b)) = (old_dst.get(i), src.get(j)) {
            if a.0 <= b.0 {
                merged.push(a);
                i += 1;
            } else {
                merged.push(b);
                j += 1;
            }
        }
        if let Some(rest) = old_dst.get(i..) {
            merged.extend_from_slice(rest);
        }
        if let Some(rest) = src.get(j..) {
            merged.extend_from_slice(rest);
        }
        *dst = merged;
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PvGridSlot {
    Cell((i64, i64, i64)),
    Wide,
}

/// Computes the 3D uniform grid cell for `pos` when every coordinate is finite and within
/// `1e12 * cell` (guarantees `|floor(a) - floor(b)| <= 1` whenever `|px - qx| <= 0.5 * cell`,
/// with no `i64` overflow or precision loss).
fn pv_point_cell(pos: Point3, cell: f64) -> Option<(i64, i64, i64)> {
    let max_coord = 1e12 * cell;
    if !max_coord.is_finite() {
        return None;
    }
    let axis = |c: f64| -> Option<i64> {
        if !(c.is_finite() && c.abs() <= max_coord) {
            return None;
        }
        let q = (c / cell).floor();
        if !(q.is_finite() && q.abs() <= 1e13) {
            return None;
        }
        Some(q as i64)
    };
    Some((axis(pos.x)?, axis(pos.y)?, axis(pos.z)?))
}

fn pv_valid_cell_size(capture_distance: f64) -> Option<f64> {
    if !(capture_distance.is_finite() && capture_distance > 0.0) {
        return None;
    }
    let cell = 2.0 * capture_distance;
    cell.is_finite().then_some(cell)
}

/// Derived 3D spatial grid (`cell = 2 * capture_distance`) for listed `ProtoVertex`
/// queries (`find_proto_vertex`, `find_proto_vertex_within_if`,
/// `proto_vertex_not_apart_from`). Ignored by `PartialEq`.
#[derive(Debug, Clone, Default)]
pub struct PvSpatialIndex {
    /// Inactive while `pvs.len() <= PV_SPATIAL_THRESHOLD` (zero allocation on small cuts).
    pub active: bool,
    /// When `true`, `&self` queries fall back to scanning `self.pvs` directly.
    pub dirty: bool,
    pub capture_distance: f64,
    pub cell_size: Option<f64>,
    pub next_seq: u64,
    pub pv_seq: Vec<Option<u64>>,
    pub pv_slot: Vec<Option<PvGridSlot>>,
    pub cells: BTreeMap<(i64, i64, i64), Vec<ProtoVertexId>>,
    /// PVs whose `raw_tol` is non-finite / negative / `> capture_distance` or whose
    /// position is non-finite / exceeds `1e12 * cell`; always checked on every query.
    pub wide: Vec<ProtoVertexId>,
}

impl PartialEq for PvSpatialIndex {
    fn eq(&self, _other: &Self) -> bool {
        true
    }
}

impl PvSpatialIndex {
    pub fn clear(&mut self) {
        self.active = false;
        self.dirty = false;
        self.capture_distance = 0.0;
        self.cell_size = None;
        self.next_seq = 0;
        self.pv_seq.clear();
        self.pv_slot.clear();
        self.cells.clear();
        self.wide.clear();
    }

    pub fn mark_dirty(&mut self) {
        self.dirty = true;
        self.pv_seq.clear();
        self.pv_slot.clear();
        self.cells.clear();
        self.wide.clear();
    }

    pub fn reset_for_rebuild(&mut self, capture_distance: f64) {
        self.active = true;
        self.dirty = false;
        self.capture_distance = capture_distance;
        self.cell_size = pv_valid_cell_size(capture_distance);
        self.next_seq = 0;
        self.pv_seq.clear();
        self.pv_slot.clear();
        self.cells.clear();
        self.wide.clear();
    }

    fn seq(&self, pv: ProtoVertexId) -> Option<u64> {
        self.pv_seq.get(pv.0 as usize).copied().flatten()
    }

    pub fn is_listed(&self, pv: ProtoVertexId) -> bool {
        self.seq(pv).is_some()
    }

    fn classify_slot(&self, pos: Point3, raw_tol: f64) -> Option<PvGridSlot> {
        let cell = self.cell_size?;
        if !(raw_tol.is_finite() && raw_tol >= 0.0 && raw_tol <= self.capture_distance) {
            return Some(PvGridSlot::Wide);
        }
        match pv_point_cell(pos, cell) {
            Some(key) => Some(PvGridSlot::Cell(key)),
            None => Some(PvGridSlot::Wide),
        }
    }

    fn push_to_slot(&mut self, pv: ProtoVertexId, slot: PvGridSlot) {
        match slot {
            PvGridSlot::Cell(key) => {
                self.cells.entry(key).or_default().push(pv);
            }
            PvGridSlot::Wide => {
                self.wide.push(pv);
            }
        }
    }

    fn remove_from_slot(&mut self, pv: ProtoVertexId, slot: PvGridSlot) {
        match slot {
            PvGridSlot::Cell(key) => {
                let empty = if let Some(bucket) = self.cells.get_mut(&key) {
                    bucket.retain(|&x| x != pv);
                    bucket.is_empty()
                } else {
                    false
                };
                if empty {
                    self.cells.remove(&key);
                }
            }
            PvGridSlot::Wide => {
                self.wide.retain(|&x| x != pv);
            }
        }
    }

    pub fn insert(&mut self, pv: ProtoVertexId, pos: Point3, raw_tol: f64) {
        let idx = pv.0 as usize;
        if self.pv_seq.len() <= idx {
            self.pv_seq.resize(idx + 1, None);
        }
        if let Some(s) = self.pv_seq.get_mut(idx) {
            *s = Some(self.next_seq);
            self.next_seq = self.next_seq.wrapping_add(1);
        }
        if let Some(slot) = self.classify_slot(pos, raw_tol) {
            if self.pv_slot.len() <= idx {
                self.pv_slot.resize(idx + 1, None);
            }
            if let Some(s) = self.pv_slot.get_mut(idx) {
                *s = Some(slot);
            }
            self.push_to_slot(pv, slot);
        }
    }

    pub fn update(&mut self, pv: ProtoVertexId, pos: Point3, raw_tol: f64) {
        let Some(new_slot) = self.classify_slot(pos, raw_tol) else {
            return;
        };
        let idx = pv.0 as usize;
        let old_slot = self.pv_slot.get(idx).copied().flatten();
        if old_slot == Some(new_slot) {
            return;
        }
        if let Some(old) = old_slot {
            self.remove_from_slot(pv, old);
        }
        if self.pv_slot.len() <= idx {
            self.pv_slot.resize(idx + 1, None);
        }
        if let Some(s) = self.pv_slot.get_mut(idx) {
            *s = Some(new_slot);
        }
        self.push_to_slot(pv, new_slot);
    }

    pub fn remove(&mut self, pv: ProtoVertexId) {
        let idx = pv.0 as usize;
        if let Some(s) = self.pv_seq.get_mut(idx) {
            *s = None;
        }
        if let Some(old) = self.pv_slot.get_mut(idx).and_then(Option::take) {
            self.remove_from_slot(pv, old);
        }
    }

    /// Returns candidate listed PVs in exact `self.pvs` order for `position`, or `None`
    /// when the grid is inactive, dirty, has an invalid cell size, or `position` is
    /// non-finite / outside the representable grid range.
    pub fn query_candidates(&self, position: Point3) -> Option<Vec<ProtoVertexId>> {
        if !self.active || self.dirty {
            return None;
        }
        let cell = self.cell_size?;
        let (qx, qy, qz) = pv_point_cell(position, cell)?;
        let mut ranked: Vec<(u64, ProtoVertexId)> = Vec::new();
        for dx in -1i64..=1 {
            for dy in -1i64..=1 {
                for dz in -1i64..=1 {
                    if let Some(bucket) = self.cells.get(&(qx + dx, qy + dy, qz + dz)) {
                        for &pv in bucket {
                            if let Some(seq) = self.seq(pv) {
                                ranked.push((seq, pv));
                            }
                        }
                    }
                }
            }
        }
        for &pv in &self.wide {
            if let Some(seq) = self.seq(pv) {
                ranked.push((seq, pv));
            }
        }
        ranked.sort_unstable_by_key(|&(seq, _)| seq);
        ranked.dedup_by_key(|&mut (seq, _)| seq);
        Some(ranked.into_iter().map(|(_, pv)| pv).collect())
    }
}

/// Resolves an optional handle through `ClassGeometry::topology_entity`.
/// `Ok(None)` = `None` handle, `Ok(Some(e))` = resolved `EntityRef`, `Err(())` = `Some`
/// handle that `topology_entity` did not resolve (e.g. unit-test mock handles).
pub fn resolve_opt_entity<O: Copy>(
    geometry: &impl ClassGeometry<O>,
    obj: Option<O>,
) -> core::result::Result<Option<EntityRef>, ()> {
    match obj {
        None => Ok(None),
        Some(o) => match geometry.topology_entity(o) {
            Some((_, entity)) => Ok(Some(entity)),
            None => Err(()),
        },
    }
}

/// Not upstream: a point a proto vertex took in on one face of a B-rep across that face's
/// seam from a definition of its own on the same objects
/// ([`ProtoTopologyManager::note_seam_straddle`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeamStraddle {
    /// The proto vertex.
    pub pv: ProtoVertexId,
    /// Its definition on the same objects, on the other side of the seam.
    pub vd: VertexDefId,
    /// The B-rep (1 or 2) whose face the two points lie on.
    pub side: i32,
    /// The point taken in.
    pub point: Point3,
}

/// Not upstream: a contact point that a rule of the intersector proves one point although
/// it spans more than the combined tolerance of the points in it (docs/booleans.md, "One
/// point or two"): every point within `radius` of the segment from `a` to `b`. Two points
/// both in it may share a proto vertex however far apart they are
/// ([`ProtoTopologyManager::find_proto_vertex_within`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DeclaredContact {
    /// One end of the segment.
    pub a: Point3,
    /// The other end.
    pub b: Point3,
    /// How far from the segment its points reach.
    pub radius: f64,
}

impl DeclaredContact {
    /// The uncertainty region of a point `p` known to `tolerance` that a curve fixes on an
    /// edge of unit direction `along` there (docs/booleans.md, "One point or two"): across
    /// the edge the point is known to `tolerance`, along it only to the enclosed reach
    /// (the tolerance over the sine of the crossing angle:
    /// [`crate::curve::curve::Curve::crossing_reach`]; `limit`, the capture distance, how
    /// far proto vertices are looked for at all, where none is proved or it is longer).
    /// `reach` is that reach with how far the edge strays from the line through `p` along
    /// `along` within it ([`crate::curve::curve::Curve::stray_from_line`]), so the region is
    /// the segment that far either way along the edge, widened by the tolerance and the
    /// stray; a stray enclosed over a longer reach bounds it over `limit` too. With no
    /// enclosure of the edge (`None`) the region is the ball of `limit` and the tolerance:
    /// every point the lookup considers.
    #[must_use]
    pub fn of_crossing(
        p: Point3,
        tolerance: f64,
        along: Vec3,
        reach: Option<(f64, f64)>,
        limit: f64,
    ) -> Self {
        match reach {
            Some((reach, stray)) => {
                let reach = reach.min(limit);
                Self {
                    a: p - along * reach,
                    b: p + along * reach,
                    radius: (tolerance + stray) * (1.0 + gamma(1)),
                }
            }
            None => Self {
                a: p,
                b: p,
                radius: (tolerance + limit) * (1.0 + gamma(1)),
            },
        }
    }

    /// The region of a point with no crossing angle: the ball of its tolerance.
    #[must_use]
    pub const fn of_point(p: Point3, tolerance: f64) -> Self {
        Self {
            a: p,
            b: p,
            radius: tolerance,
        }
    }

    /// Whether this region and `other` are not proved apart: a lower bound of the distance
    /// between their segments is within the coincidence rule of their radii
    /// ([`within_coincidence_tol`]: the larger radius, at least the contact tolerance, and
    /// the rounding of the copies past it; docs/booleans.md, "One point or two"), where
    /// upstream's intersection tolerance would take their sum. The bound is the gap
    /// between the two segments' projections onto one direction, which no pair of their
    /// points is closer than whatever the direction, with the projections' rounding
    /// (`γ_4` of each point's distance from `other.a` times the direction's length)
    /// taken off. The direction is that of the closest pair found by clamping each
    /// segment's foot on the other in turn: only where to look, so a pair an ill-conditioned
    /// solve gets wrong (near-parallel segments) gives a smaller bound, never a larger one.
    /// The regions are taken for overlapping in doubt. A NaN is apart.
    #[must_use]
    pub fn overlaps(&self, k: &Kernel, other: &Self) -> bool {
        let (d1, d2, r) = (self.b - self.a, other.b - other.a, self.a - other.a);
        let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
        let unit = |x: f64| x.clamp(0.0, 1.0);
        let (s, t) = if a <= 0.0 && e <= 0.0 {
            (0.0, 0.0)
        } else if a <= 0.0 {
            (0.0, unit(f / e))
        } else {
            let c = d1.dot(r);
            if e <= 0.0 {
                (unit(-c / a), 0.0)
            } else {
                let b = d1.dot(d2);
                let denom = a * e - b * b;
                let mut s = if denom > 0.0 {
                    unit((b * f - c * e) / denom)
                } else {
                    0.0
                };
                let mut t = (b * s + f) / e;
                if t < 0.0 {
                    t = 0.0;
                    s = unit(-c / a);
                } else if t > 1.0 {
                    t = 1.0;
                    s = unit((b - c) / a);
                }
                (s, t)
            }
        };
        let w = self.a + d1 * s - (other.a + d2 * t);
        let width = w.length();
        // the points relative to `other.a`, each difference rounded once per coordinate
        let rb = self.b - other.a;
        let least = if width > 0.0 {
            let mine = (r.dot(w)).min(rb.dot(w));
            let theirs = d2.dot(w).max(0.0);
            let rounding = gamma(4) * width * (r.length() + rb.length() + d2.length());
            let gap = (mine - theirs) * (1.0 - gamma(1)) - rounding;
            if gap > 0.0 || gap.is_nan() {
                gap / width * (1.0 - gamma(4))
            } else {
                0.0
            }
        } else {
            width
        };
        let size = [self.a, self.b, other.a, other.b]
            .iter()
            .fold(0.0_f64, |m, p| m.max(largest_coordinate(*p)));
        within_coincidence_tol(k, least, self.radius, other.radius, size)
    }

    /// Whether `p` is within the radius of the segment, by an upper bound of its distance:
    /// the parameter of the nearest point is clamped to the segment, so any rounding of it
    /// only moves that point along the segment (the distance is at least the true one, as
    /// the true nearest point is no farther); the difference and the norm round by `γ_4`
    /// of `|p - a| + |b - a|`. A NaN distance is out.
    #[must_use]
    pub fn holds(&self, p: Point3) -> bool {
        let along = self.b - self.a;
        let w = p - self.a;
        let len2 = along.dot(along);
        let t = if len2 > 0.0 {
            (w.dot(along) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let distance = ((w - along * t).length() + gamma(4) * (w.length() + along.length()))
            * (1.0 + gamma(2));
        !(distance.is_nan() || distance > self.radius)
    }
}

/// The largest magnitude of `p`'s coordinates: the size whose rounding the coincidence rule
/// allows past its tolerance ([`within_coincidence_tol`]). A NaN coordinate is passed over
/// (`f64::max`); a NaN distance is apart whatever the size.
pub fn largest_coordinate(p: Point3) -> f64 {
    p.x.abs().max(p.y.abs()).max(p.z.abs())
}

pub fn push_store<T>(store: &mut Vec<Option<T>>, item: T) -> Result<u32> {
    let index = u32::try_from(store.len()).map_err(|_| dangling("store is full"))?;
    store.push(Some(item));
    Ok(index)
}
