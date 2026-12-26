// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::brep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::query::brep::*;
pub(crate) use ::solidcore_geometry4::query::brep::*;
pub(crate) use ::solidcore_geometry6::query::brep::*;
pub(crate) use ::solidcore_brep1::query::brep::*;

pub mod ray;
pub(crate) use ray::PreparationRequest;
pub(crate) use ray::RayPreparation;
pub(crate) use ray::RaySurfaceContext;
pub use ray::{
    BrepFaceServices, CurveFaceObject, CurveFaceServices, FaceCaches, KeptFaceCaches,
    LiveBrepObjects, SideObject, SidedFaceServices,
};

use core::cell::OnceCell;

use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::query::QueryFailure;
use crate::error::{native_failure, EntityRef, Result, SolidError};
use crate::geom::attribute::{Attribute, AttributeValue, Behavior};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::api_intersectors::CURVE_TOLERANCE;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::{Counted, Kernel};
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::knots::Side;
use crate::primitive::api_curves::create_line_segment;
use crate::query::api_queries::surface_closest_point;
use crate::query::edge as qe;
use crate::query::face::{p1 as qf1, p3 as qf3};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::{p1 as bp1, p2 as bp2};
use crate::topology::brep_cache::{
    arena_identity, make_brep_cache, BrepCache, BrepObjects, CacheObject, CacheSource,
};
use crate::topology::{edge, face, vertex, Brep, BrepEdit, BrepId, FaceId, NamingScheme, RegionId};

/// The axis aligned box only (`CalculateBoundingBox(&box, NULL, NULL, ..)`).
pub const NORMAL_BOX: BoundingBoxRequest = BoundingBoxRequest {
    normal: true,
    pseudo: false,
    polar: false,
};

// ---- bounding boxes -----------------------------------------------------------------

/// With [`BoundingBoxOptions::approx`], a B-rep of more vertices than this (and more
/// edges than [`APPROX_EDGES`]) is boxed by its vertices only.
pub const APPROX_VERTICES: usize = 500;
/// See [`APPROX_VERTICES`].
pub const APPROX_EDGES: usize = 100;

/// The arguments of [`calculate_bounding_box`]; [`Default`] gives upstream's default
/// arguments.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoundingBoxOptions {
    /// `bApprox` (default `FALSE`): leave out the faces and, on a B-rep with more than
    /// [`APPROX_VERTICES`] vertices and more than [`APPROX_EDGES`] edges, the edges too.
    pub approx: bool,
    /// `bTight` (default `FALSE`): the tight box of every edge and face (expensive).
    pub tight: bool,
    /// `bExpandByZoneTol3d` (default `TRUE`): expand each vertex, edge and face box by
    /// that entity's tolerance.
    pub expand_by_zone_tol_3d: bool,
}

impl Default for BoundingBoxOptions {
    fn default() -> Self {
        Self {
            approx: false,
            tight: false,
            expand_by_zone_tol_3d: true,
        }
    }
}

/// `SmBrep::CalculateBoundingBox`: the locked box when there is one; else the union of
/// the B-rep's vertex points, the boxes of its edges with a curve and, unless
/// `approx`, the boxes of its faces (each expanded by the entity's tolerance with
/// `expand_by_zone_tol_3d`), in list order. With `approx` on a B-rep of more than
/// [`APPROX_VERTICES`] vertices and [`APPROX_EDGES`] edges only the vertices are used.
///
/// # Errors
///
/// Those of the B-rep lists, [`qe::calculate_bounding_box`] and
/// [`qf1::calculate_bounding_box`].
pub fn calculate_bounding_box<'a>(
    k: &Kernel,
    b: impl Into<LazyBrep<'a>>,
    opts: BoundingBoxOptions,
) -> Result<Extent3d> {
    let mut lb = b.into();
    let b = lb.get();
    // when LockedBoundingBox exists - return that value
    if let Some(locked) = b.locked_bounding_box() {
        return Ok(locked);
    }

    let mut brep_bbox = Extent3d::new();

    // add every Brep->Vertex->point to Bounding box
    let vertices = bp1::vertices(b, None)?;

    // for every vertex - union location into BBox
    for &v in &vertices {
        let mut v_bbox = Extent3d::from_point(vertex::point(b, v)?);

        if opts.expand_by_zone_tol_3d {
            v_bbox.expand_absolute(vertex::tolerance(b, v)?); // SM_USE_OLDTOL
        }

        // union vertex bounding box into brep bounding box
        brep_bbox = brep_bbox.union(&v_bbox);
    } // end iter every vertex

    // Union in every Brep->Edge bounding box
    let edges = bp1::edges(b, None)?;

    // when asked - if this is a large brep, settle for a fast approximation
    if opts.approx && vertices.len() > APPROX_VERTICES && edges.len() > APPROX_EDGES {
        return Ok(brep_bbox);
    }

    // (not upstream) each edge's loose box, kept for the face pass: a face whose surface is
    // linear in U or V is boxed from its edges' curve boxes over their intervals, the same
    // call the edge pass makes, so each is computed once per B-rep instead of once more for
    // every face of the edge. Only an edge whose curve gave a box is kept; any other is
    // computed again by the face as before (and fails there as before).
    let keep_edge_boxes = !opts.tight && !opts.approx;
    let mut edge_boxes: std::collections::HashMap<crate::topology::EdgeId, Extent3d> =
        std::collections::HashMap::new();

    // for every edge - union together edge BBoxes
    for &e in &edges {
        if b.edge(e)?.curve.is_some() {
            let normal = qe::calculate_bounding_box(k, b, e, NORMAL_BOX, opts.tight)?.normal;
            if keep_edge_boxes {
                if let Some(kept) = normal {
                    edge_boxes.insert(e, kept);
                }
            }
            let mut e_bbox = normal.unwrap_or_default();

            if opts.expand_by_zone_tol_3d {
                e_bbox.expand_absolute(edge::tolerance(b, e)?); // SM_USE_OLDTOL
            }

            // union edge bounding box into brep bounding box
            brep_bbox = brep_bbox.union(&e_bbox);
        }
    }

    // when asked - union in every Brep->Face bounding box
    if !opts.approx {
        // for every face
        for f in bp1::faces(b, None)? {
            let mut f_bbox = if keep_edge_boxes {
                qf1::calculate_bounding_box_with_edges(k, lb.get(), f, &edge_boxes)?
            } else {
                qf1::calculate_bounding_box_in(k, &mut lb, f, opts.tight)?
            };

            if opts.expand_by_zone_tol_3d {
                f_bbox.expand_absolute(face::p2::tolerance(lb.get(), f)?); // SM_USE_OLDTOL
            }

            // union face bounding box into brep bounding box
            brep_bbox = brep_bbox.union(&f_bbox);
        }
    }

    Ok(brep_bbox)
}

// ---- point classification -----------------------------------------------------------

/// The identities a B-rep's cache is keyed by (upstream: the B-rep's own pointers):
/// the B-rep in the caller's shape store, the key of each of its cache objects, and
/// the owners of intermediate geometry (as for `Curve::edge`).
#[derive(Clone, Copy)]
pub struct BrepIdentity<'a> {
    /// The B-rep in the caller's shape store.
    pub brep_id: BrepId,
    /// The identity of each cache object.
    pub keys: &'a dyn Fn(CacheObject) -> ObjectRef,
    /// The owner of an intermediate generated curve or edge use.
    pub owner_of: &'a dyn Fn(ObjectRef) -> Option<ObjectRef>,
}

impl core::fmt::Debug for BrepIdentity<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("BrepIdentity")
            .field("brep_id", &self.brep_id)
            .finish_non_exhaustive()
    }
}

/// No intermediate geometry owners.
pub fn no_owner(_: ObjectRef) -> Option<ObjectRef> {
    None
}

impl BrepIdentity<'static> {
    /// The identities of a B-rep whose geometry is owned by its records'
    /// [`arena_identity`] (such as imported B-reps), without intermediate owners. For a
    /// B-rep whose naming scheme may be [`NamingScheme::Notify`], use [`Self::of_brep`].
    #[must_use]
    pub fn arena(brep_id: BrepId) -> Self {
        Self {
            brep_id,
            keys: &arena_identity,
            owner_of: &no_owner,
        }
    }
}

impl BrepIdentity<'static> {
    /// The base identities of `b` at `brep_id` by its recorded naming scheme alone
    /// ([`Brep::naming`]): the Euler operators' notification identities for a
    /// [`NamingScheme::Notify`] B-rep (one built through `new_brep` and the face
    /// builders), else [`BrepIdentity::arena`]. It ignores the proven owner keys `b`
    /// records (`Brep::geometry_owner_keys`), so it misses the geometry of a copy whose
    /// owners are the caller's keys ([`crate::topology::brep::p3::api_brep_copy`] under
    /// a caller `key_of`): prefer [`Self::of_brep_with_id`].
    #[must_use]
    pub fn of_naming_with_id(brep_id: BrepId, b: &Brep) -> Self {
        match b.naming() {
            NamingScheme::Notify => Self {
                brep_id,
                keys: &notify_identity,
                owner_of: &no_owner,
            },
            _ => Self::arena(brep_id),
        }
    }

    /// The identities `b`'s geometry owners use, at `brep_id`: its naming scheme
    /// ([`Self::of_naming_with_id`]) overridden by the proven producer owner keys it
    /// records (`Brep::geometry_owner_keys`), as [`ProvenBrepIdentity::new`]. The
    /// overrides are owned, so the result is a [`ProvenBrepIdentity`]; pass
    /// [`ProvenBrepIdentity::identity`] where a [`BrepIdentity`] is taken. A query
    /// under the wrong identities resolves no geometry owner and finds nothing
    /// (finding "two owner-naming schemes"; #1440).
    #[must_use]
    pub fn of_brep_with_id(brep_id: BrepId, b: &Brep) -> ProvenBrepIdentity<'static> {
        ProvenBrepIdentity::new(Self::of_naming_with_id(brep_id, b), b)
    }

    /// [`Self::of_brep_with_id`] at [`BrepId`] `0`.
    #[must_use]
    pub fn of_brep(b: &Brep) -> ProvenBrepIdentity<'static> {
        Self::of_brep_with_id(BrepId::from_index(0), b)
    }
}

pub type ProvenKeyFn<'a> = Box<dyn Fn(CacheObject) -> ObjectRef + 'a>;

/// A [`BrepIdentity`] with the proven producer owner keys of its B-rep
/// (`Brep::geometry_owner_keys`) overriding the base keys where they differ: what
/// [`BrepIdentity::of_brep`] and [`BrepQuery::of_brep`] resolve a B-rep's records by.
/// It owns its overrides and does not borrow the B-rep.
pub struct ProvenBrepIdentity<'a> {
    pub base: BrepIdentity<'a>,
    pub proven_keys: Option<ProvenKeyFn<'a>>,
}

impl core::fmt::Debug for ProvenBrepIdentity<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("ProvenBrepIdentity")
            .field("base", &self.base)
            .field("overridden", &self.proven_keys.is_some())
            .finish()
    }
}

impl<'a> ProvenBrepIdentity<'a> {
    /// `base` without overrides.
    #[must_use]
    pub const fn plain(base: BrepIdentity<'a>) -> Self {
        Self {
            base,
            proven_keys: None,
        }
    }

    /// `base`, overriding edge/face keys where `b` records a proven producer
    /// geometry-owner key (`Brep::geometry_owner_keys`) that differs from `base.keys`
    /// for geometry actually owned by it. Unowned (`None`) and foreign-owned geometry
    /// not recorded in `b.geometry_owner_keys()` is still excluded.
    #[must_use]
    pub fn new(base: BrepIdentity<'a>, b: &Brep) -> Self {
        use core::ops::Bound;
        let base_keys = base.keys;
        let mut overrides = std::collections::BTreeMap::new();
        // Only `Face` and `Edge` entries can differ from `base_keys` (other `EntityRef`
        // variants, notably the ~4x more numerous `Edgeuse` trim owners, always match).
        // Scan only the two contiguous `EntityRef` variant ranges in `geometry_owner_keys`.
        let owners = b.geometry_owner_keys();
        let faces = owners.range((
            Bound::Included(EntityRef::Face(FaceId::from_index(0))),
            Bound::Excluded(EntityRef::Loop(crate::topology::LoopId::from_index(0))),
        ));
        let edges = owners.range((
            Bound::Included(EntityRef::Edge(crate::topology::EdgeId::from_index(0))),
            Bound::Excluded(EntityRef::Vertex(crate::topology::VertexId::from_index(0))),
        ));
        for (&entity, &proven) in faces.chain(edges) {
            let matches_base = match entity {
                EntityRef::Edge(e) => b
                    .edges()
                    .get(e)
                    .and_then(|edge| edge.curve.as_ref())
                    .and_then(Curve::owner)
                    .is_some_and(|actual| actual == base_keys(CacheObject::Edge(e))),
                EntityRef::Face(f) => b
                    .faces()
                    .get(f)
                    .and_then(|face| face.surface.as_ref())
                    .and_then(Surface::owner)
                    .is_some_and(|actual| actual == base_keys(CacheObject::Face(f))),
                _ => true,
            };
            if !matches_base {
                overrides.insert(entity, proven);
            }
        }
        let proven_keys: Option<ProvenKeyFn<'a>> = (!overrides.is_empty()).then(|| {
            Box::new(move |object| {
                let entity = match object {
                    CacheObject::Edge(e) | CacheObject::Curve(e) => Some(EntityRef::Edge(e)),
                    CacheObject::Face(f) | CacheObject::Surface(f) => Some(EntityRef::Face(f)),
                    _ => None,
                };
                entity
                    .and_then(|e| overrides.get(&e).copied())
                    .unwrap_or_else(|| base_keys(object))
            }) as ProvenKeyFn<'a>
        });
        Self { base, proven_keys }
    }

    /// The base identities, without the overrides.
    #[must_use]
    pub const fn base(&self) -> BrepIdentity<'a> {
        self.base
    }

    /// The effective identities: the base with the proven overrides applied.
    #[must_use]
    pub fn identity(&self) -> BrepIdentity<'_> {
        BrepIdentity {
            brep_id: self.base.brep_id,
            keys: match &self.proven_keys {
                Some(keys) => keys.as_ref(),
                None => self.base.keys,
            },
            owner_of: self.base.owner_of,
        }
    }
}

/// The cache-object identities of a [`NamingScheme::Notify`] B-rep
/// ([`crate::topology::loopuse::notify_ref`] for its edges, faces and vertices).
fn notify_identity(object: CacheObject) -> ObjectRef {
    crate::topology::brep::p2::caller_cache_key(&crate::topology::loopuse::notify_ref, object)
}

impl Default for BrepIdentity<'_> {
    /// [`BrepIdentity::arena`] of the first B-rep of the caller's store (a caller
    /// querying one B-rep at a time).
    fn default() -> Self {
        BrepIdentity::arena(BrepId::from_index(0))
    }
}
