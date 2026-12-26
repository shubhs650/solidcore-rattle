// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::object` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::object::*;
pub(crate) use ::solidcore_geometry4::geom::object::*;
pub(crate) use ::solidcore_geometry6::geom::object::*;
pub(crate) use ::solidcore_geometry10::geom::object::*;
use crate::methods::*;

use std::collections::BTreeSet;

use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::context::{with_mark_lock, CallbackEvent, Context, ALL_MARKS};
use crate::geom::extent3d::Extent3d;
use crate::geom::tree::{NodeGeomType, Tree};
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::query;
use crate::query::brep::BoundingBoxOptions;
use crate::query::edge as qe;
use crate::query::face::p1 as qf1;
use crate::query::face::p2::face_vertices;
use crate::topology::brep::p1 as bp1;
use crate::topology::topology_traverser as traverser;
use crate::topology::{edge, vertex, Brep, BrepId, EdgeId, FaceId, VertexId};

/// Methods of [`Shape`] that need more than its own crate has.
pub trait ShapeInBrep5: Sized {
    fn new(
        k: &mut Kernel,
        store: &dyn BrepStore,
        breps: &[BrepId],
        faces: &[FaceKey],
        edges: &[EdgeKey],
        vertices: &[VertexKey],
    ) -> Result<Self>;
    #[allow(clippy::too_many_arguments)]
    fn load_trees<'s>(
        k: &Kernel,
        brep_of: &dyn Fn(BrepId) -> Result<&'s Brep>,
        breps: &[BrepId],
        faces: &[FaceKey],
        edges: &[EdgeKey],
        vertices: &[VertexKey],
        members: &mut ShapeMembers,
        trees: &mut ShapeTrees,
    ) -> Result<()>;
}

impl ShapeInBrep5 for Shape {
    /// Builds a shape from whole B-reps, faces, edges and vertices
    /// (`SmShape::SmShape`), their B-reps resolved in `store`. The lower-level members
    /// of a listed entity need not be listed again.
    ///
    /// The trees cover the union of the listed B-reps' boxes, the listed faces' boxes
    /// and those of their edges, the listed edges' boxes and the listed vertices; the
    /// statuses of these boxes and of the tree insertions are ignored, as upstream (a
    /// failed box is the empty one). Each face, edge and vertex is loaded into its tree
    /// once: B-reps first, then faces (with their edges and vertices), edges (with
    /// their vertices) and vertices.
    ///
    /// With every list empty the shape is empty and its three trees cover the box
    /// `(0,0,0)-(1,1,1)` (upstream also reports an `SE_MSG` error and continues).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a key whose B-rep `store` does not hold or a
    /// missing face surface, edge curve or edge vertex (upstream dereferences them), and
    /// when the last listed object is a B-rep without infinite region (upstream builds
    /// the trees in its null context); those of the topology lists; [`SolidError::Unported`]
    /// from the box computations.
    fn new(
        k: &mut Kernel,
        store: &dyn BrepStore,
        breps: &[BrepId],
        faces: &[FaceKey],
        edges: &[EdgeKey],
        vertices: &[VertexKey],
    ) -> Result<Self> {
        let brep_of = |id: BrepId| {
            store
                .brep(id)
                .ok_or_else(|| SolidError::invalid_input(OP_NEW, "B-rep not in the store"))
        };
        let mut members = ShapeMembers::default();
        let mut bbox_union = Extent3d::new();
        // `pTopo != NULL` for the last listed object (it carries the trees' context)
        let mut has_context = false;

        // Compute the union of all of the extents of the input objects
        for &id in breps {
            let b = brep_of(id)?;
            has_context = b.infinite_region().is_some();
            // (status not checked upstream; the box is written only on success)
            let bbox = ignored(query::brep::calculate_bounding_box(
                k,
                b,
                BoundingBoxOptions::default(),
            ))?
            .unwrap_or_default();
            bbox_union = bbox_union.union(&bbox);
        }

        // union in face bounding boxes
        for &(id, f) in faces {
            let b = brep_of(id)?;
            has_context = true;
            members.faces.add_unique((id, f));
            // (`GetSurface()->GetFace()` is the face itself)
            face_surface(b, f)?;
            let bbox = ignored(qf1::calculate_bounding_box(k, b, f, false))?.unwrap_or_default();
            bbox_union = bbox_union.union(&bbox);

            // Load edge->curves of the face
            for e in traverser::face_edges(b, f)? {
                let bbox = edge_box(k, b, e)?;
                bbox_union = bbox_union.union(&bbox);
            }
        }

        // union in edge bounding boxes
        for &(id, e) in edges {
            let b = brep_of(id)?;
            has_context = true;
            members.edges.add_unique((id, e));
            let bbox = edge_box(k, b, e)?;
            bbox_union = bbox_union.union(&bbox);
        }

        // union in vertex bounding boxes
        for &(id, v) in vertices {
            let b = brep_of(id)?;
            has_context = true;
            members.vertices.add_unique((id, v));
            let bbox = Extent3d::from_point(vertex::point(b, v)?);
            bbox_union = bbox_union.union(&bbox);
        }

        // signal an error for empty shapes
        let empty = breps.is_empty() && faces.is_empty() && edges.is_empty() && vertices.is_empty();
        if !has_context {
            if !empty {
                // `new (*cpContext) SmTree` with a null context
                return Err(SolidError::invalid_input(
                    OP_NEW,
                    "no context: the last object is a B-rep without infinite region",
                ));
            }
            // specify BBox to be anything reasonable
            bbox_union.set_min_max(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0))?;
        }

        // init trees for each topology item to be stored
        let mut trees = ShapeTrees {
            vertices: Tree::new_spatial(&bbox_union),
            curves: Tree::new_spatial(&bbox_union),
            surfaces: Tree::new_spatial(&bbox_union),
        };

        // Now add topology item->shapes in a unique way to the appropriate trees
        // (`SmNewMarkAndLock` claims a context mark; the sets of loaded keys mark)
        if !empty {
            with_mark_lock(k, ALL_MARKS, |k, _| {
                Self::load_trees(
                    k,
                    &brep_of,
                    breps,
                    faces,
                    edges,
                    vertices,
                    &mut members,
                    &mut trees,
                )
            })??;
        }

        Ok(Self {
            vertex_tree: trees.vertices,
            curve_tree: trees.curves,
            surface_tree: trees.surfaces,
            faces: members.faces.list,
            edges: members.edges.list,
            vertices: members.vertices.list,
        })
    }

    /// The tree loads of [`Shape::new`] under its mark: B-reps, then faces, edges and
    /// vertices, each object once.
    #[allow(clippy::too_many_arguments)] // the constructor's lists and outputs
    fn load_trees<'s>(
        k: &Kernel,
        brep_of: &dyn Fn(BrepId) -> Result<&'s Brep>,
        breps: &[BrepId],
        faces: &[FaceKey],
        edges: &[EdgeKey],
        vertices: &[VertexKey],
        members: &mut ShapeMembers,
        trees: &mut ShapeTrees,
    ) -> Result<()> {
        let mut marked = ShapeMarks::default();

        for &id in breps {
            let b = brep_of(id)?;
            // Load Brep vertices into vertex tree
            for v in bp1::vertices(b, None)? {
                if marked.vertices.insert((id, v)) {
                    members.vertices.add_unique((id, v));
                    trees.add_vertex(b, (id, v))?;
                }
            }
            // Now load brep edges into the Edge Tree
            for e in bp1::edges(b, None)? {
                if marked.edges.insert((id, e)) {
                    members.edges.add_unique((id, e));
                    trees.add_curve(k, b, (id, e))?;
                }
            }
            // Now load the brep faces into the Face Tree
            for f in bp1::faces(b, None)? {
                if marked.faces.insert((id, f)) {
                    members.faces.add_unique((id, f));
                    trees.add_surface(k, b, (id, f))?;
                }
            }
        } // end iter every Brep loading its vertices, edge->curves, and face->surfaces to trees

        // Load individual face->Surfaces
        for &(id, f) in faces {
            if !marked.faces.insert((id, f)) {
                continue;
            }
            let b = brep_of(id)?;
            trees.add_surface(k, b, (id, f))?;
            // Load edge->curves of the face
            for e in traverser::face_edges(b, f)? {
                if marked.edges.insert((id, e)) {
                    members.edges.add_unique((id, e));
                    trees.add_curve(k, b, (id, e))?;
                }
            }
            // Load vertices of the face
            for v in face_vertices(b, f, false, None)? {
                if marked.vertices.insert((id, v)) {
                    members.vertices.add_unique((id, v));
                    trees.add_vertex(b, (id, v))?;
                }
            }
        } // end iter every face loading their vertices, edge->curves, and face->surfaces to trees

        // Now load edge objects and adjacent vertices
        for &(id, e) in edges {
            if !marked.edges.insert((id, e)) {
                continue;
            }
            let b = brep_of(id)?;
            trees.add_curve(k, b, (id, e))?;
            // Load vertices of the edge
            for v in edge::vertices(b, e, None)? {
                let v = v.ok_or_else(|| {
                    SolidError::invalid_input(OP_NEW, "edge vertex use without vertex")
                })?;
                if marked.vertices.insert((id, v)) {
                    members.vertices.add_unique((id, v));
                    trees.add_vertex(b, (id, v))?;
                }
            }
        } // end iter every edge loading their vertices and edge->curves to trees

        // Now load vertex objects
        for &(id, v) in vertices {
            if marked.vertices.insert((id, v)) {
                trees.add_vertex(brep_of(id)?, (id, v))?;
            }
        }
        Ok(())
    }
}

/// The shape's trees while they are loaded.
pub struct ShapeTrees {
    vertices: Tree<VertexKey>,
    curves: Tree<EdgeKey>,
    surfaces: Tree<FaceKey>,
}

impl ShapeTrees {
    /// `SE(m_pVertexTree->AddToSpatialTree(SmExtent3d(pV->GetPoint()), pV))`.
    fn add_vertex(&mut self, b: &Brep, key: VertexKey) -> Result<()> {
        let bbox = Extent3d::from_point(vertex::point(b, key.1)?);
        ignore_status(
            self.vertices
                .add_to_spatial_tree(&bbox, Some(key), NodeGeomType::Default),
        )
    }

    /// `SE(pCurve->CalculateBoundingBox(pEdge->GetInterval(), &sEBBox))`, then
    /// `SE(m_pCurveTree->AddToSpatialTree(sEBBox, pCurve))` (the curve keyed by its
    /// edge).
    fn add_curve(&mut self, k: &Kernel, b: &Brep, key: EdgeKey) -> Result<()> {
        let e = b.edge(key.1)?;
        let curve = e
            .curve
            .as_ref()
            .ok_or_else(|| SolidError::invalid_input(OP_NEW, "edge without curve"))?;
        let bbox = ignored(curve.calculate_bounding_box(k, &e.interval, NORMAL_BOX, true))?
            .and_then(|boxes| boxes.normal)
            .unwrap_or_default();
        ignore_status(
            self.curves
                .add_to_spatial_tree(&bbox, Some(key), NodeGeomType::Default),
        )
    }

    /// `SE(pFace->CalculateBoundingBox(sFBBox))`, then
    /// `SE(m_pSurfaceTree->AddToSpatialTree(sFBBox, pSurface))` (the surface keyed by its
    /// face).
    fn add_surface(&mut self, k: &Kernel, b: &Brep, key: FaceKey) -> Result<()> {
        face_surface(b, key.1)?;
        let bbox = ignored(qf1::calculate_bounding_box(k, b, key.1, false))?.unwrap_or_default();
        ignore_status(
            self.surfaces
                .add_to_spatial_tree(&bbox, Some(key), NodeGeomType::Default),
        )
    }
}
