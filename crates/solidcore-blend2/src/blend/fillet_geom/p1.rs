// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_geom::p1::*;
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

pub(crate) use crate::blend::ids::{
    FilStatus, FilletCornerType, FilletErrorType, FilletGeomId, FilletVertexType,
};
/// `SM_ERR_BAD_INTERSECTIONS`.
pub(crate) use crate::error::SM_ERR_BAD_INTERSECTIONS;

// ---- the pseudo B-rep ----------------------------------------------------------------

/// The pseudo B-rep holding the fillet edges and vertices (`SmFilletBrep`), with the
/// fillet members of its topology records and the fillet geometries referenced from
/// them.
#[derive(Debug)]
pub struct FilletBrep {
    /// The topology records (`SmBrep`).
    brep: Brep,
    /// `m_pEdgeListHead`'s list, in list order.
    edge_list: Vec<EdgeId>,
    vertices: BTreeMap<VertexId, FilletVertex>,
    edges: BTreeMap<EdgeId, FilletEdge>,
    edgeuses: BTreeMap<EdgeuseId, FilletEdgeuse>,
    vertexuses: BTreeMap<VertexuseId, FilletVertexuse>,
    geoms: Vec<FilletGeom>,
    /// `m_bEditingEnabled`.
    editing_enabled: bool,
    /// Not upstream: the knees of the end ribs built at tangent ends
    /// ([`FilletBrep::note_end_rib_knee`]).
    end_rib_knees: Vec<EndRibKnee>,
}

impl Default for FilletBrep {
    /// [`FilletBrep::new`] (editing enabled, as `SmFilletBrep()` leaves it).
    fn default() -> Self {
        Self::new()
    }
}

impl FilletBrep {
    /// `SmFilletBrep()` (CO-PORTED from `blend.fillet_geom_p6`): an empty B-rep with
    /// editing enabled and `SmBrep()`'s infinite void region
    /// ([`Brep::new_with_infinite_region`]; see the module's Constructors).
    #[must_use]
    pub fn new() -> Self {
        // (cannot fail on an empty B-rep; were it to, the region stays missing and
        // `new_fillet_edgeuse` refuses it as the null upstream never has)
        let brep = Brep::new_with_infinite_region().unwrap_or_else(|_| Brep::new());
        Self {
            brep,
            edge_list: Vec::new(),
            vertices: BTreeMap::new(),
            edges: BTreeMap::new(),
            edgeuses: BTreeMap::new(),
            vertexuses: BTreeMap::new(),
            geoms: Vec::new(),
            editing_enabled: true,
            end_rib_knees: Vec::new(),
        }
    }

    /// Not upstream: notes the knee of an end rib just built ([`EndRibKnee`]).
    pub fn note_end_rib_knee(&mut self, knee: EndRibKnee) {
        self.end_rib_knees.push(knee);
    }

    /// Not upstream: the knees noted ([`FilletBrep::note_end_rib_knee`]), taken out.
    pub fn take_end_rib_knees(&mut self) -> Vec<EndRibKnee> {
        std::mem::take(&mut self.end_rib_knees)
    }

    /// `m_bEditingEnabled`.
    #[must_use]
    pub const fn editing_enabled(&self) -> bool {
        self.editing_enabled
    }

    /// The topology records.
    #[must_use]
    pub const fn brep(&self) -> &Brep {
        &self.brep
    }

    /// The topology records, for the friend writes of construction (the fillet corner
    /// and solver units build the pseudo B-rep's topology).
    pub fn brep_mut(&mut self) -> &mut Brep {
        &mut self.brep
    }

    /// `m_pEdgeListHead`'s edges in list order.
    #[must_use]
    pub fn edge_list(&self) -> &[EdgeId] {
        &self.edge_list
    }

    /// The fillet vertices in id order.
    pub fn fillet_vertices(&self) -> impl Iterator<Item = (VertexId, &FilletVertex)> + '_ {
        self.vertices.iter().map(|(&id, v)| (id, v))
    }

    /// The fillet geometries in id order.
    #[must_use]
    pub fn geoms(&self) -> &[FilletGeom] {
        &self.geoms
    }

    /// Records the fillet members of the pseudo-B-rep vertex `v` (a friend write of
    /// construction: `new (pPseudoBrep) SmFilletVertex(..)`).
    pub fn insert_fillet_vertex(&mut self, v: VertexId, record: FilletVertex) {
        self.vertices.insert(v, record);
    }

    /// Records the fillet members of the pseudo-B-rep edge `e` without adding it to
    /// [`FilletBrep::edge_list`] (a friend write of construction).
    pub fn insert_fillet_edge(&mut self, e: EdgeId, record: FilletEdge) {
        self.edges.insert(e, record);
    }

    /// Records the fillet members of the pseudo-B-rep edge use `eu` (a friend write of
    /// construction).
    pub fn insert_fillet_edgeuse(&mut self, eu: EdgeuseId, record: FilletEdgeuse) {
        self.edgeuses.insert(eu, record);
    }

    /// Records the fillet members of the pseudo-B-rep vertex use `vu` (a friend write
    /// of construction).
    pub fn insert_fillet_vertexuse(&mut self, vu: VertexuseId, record: FilletVertexuse) {
        self.vertexuses.insert(vu, record);
    }

    /// Stores a fillet geometry and returns its id.
    pub fn add_geom(&mut self, geom: FilletGeom) -> FilletGeomId {
        let id = FilletGeomId(self.geoms.len() as u32);
        self.geoms.push(geom);
        id
    }

    /// `SmFilletEdge(SmFilletBrep*, SmFilletCorner*)` (CO-PORTED from
    /// `blend.fillet_geom_p2`): a new pseudo-B-rep edge between `start` and `end`
    /// (`SmEdge()`: no curve, no uses), its fillet members, added to the edge list
    /// (`pPseudoBrep->AddEdge(this)`).
    ///
    /// # Errors
    ///
    /// Those of [`Brep::add_edge`].
    pub fn new_fillet_edge(
        &mut self,
        start: VertexId,
        end: VertexId,
        corner: Option<FilletCornerId>,
    ) -> Result<EdgeId> {
        let e = self.brep.add_edge(start, end)?;
        // SmEdge(): m_sZoneTol3d(0.0)
        self.brep.edge_mut(e)?.tolerance = 0.0;
        self.edges.insert(e, FilletEdge::with_corner(corner));
        self.add_edge(e);
        Ok(e)
    }

    /// `SmFilletEdgeuse(SmFilletBrep*)`: a new edge use connected to the first shell of
    /// the pseudo B-rep's infinite region (made with `MakeShellVertexTopology` when the
    /// region has none).
    ///
    /// # Errors
    ///
    /// The errors of `SmBrep::MakeShellVertexTopology` when the region has no shell;
    /// a blend failure (`SM_ERR_NULL_POINTER`) without an infinite region
    /// (upstream dereferences it; `SmBrep()` always makes one); a blend failure
    /// (`SM_ERR_NULL_POINTER`) when the region still has no shell (upstream reads
    /// `sShells[0]` of an empty array).
    pub fn new_fillet_edgeuse(&mut self) -> Result<EdgeuseId> {
        // upstream dereferences m_pInfiniteRegion unchecked: SmFilletBrep() runs SmBrep(),
        // which always creates the infinite region, so it is never NULL there
        let Some(reg) = infinite_region(&self.brep) else {
            return Err(broken_link(OP_EDGEUSE, NO_INFINITE_REGION));
        };
        let mut shells = region_shells(&self.brep, reg)?;
        if shells.is_empty() {
            // Just an artifact vertex
            let (_shell, _new_v) = make_shell_vertex_topology(&mut self.brep, reg)?;
            shells = region_shells(&self.brep, reg)?;
        }
        let shell = *shells
            .first()
            .ok_or_else(|| broken_link(OP_EDGEUSE, NO_SHELL_AFTER_MAKE))?;
        // SmEdgeuse(), then m_pSorLU = sShells[0], m_tEdgeuseType = SmShell_TYPE
        let eu = self.brep.add_edgeuse_record(Edgeuse {
            owner: EdgeuseOwner::Shell(Some(shell)),
            ..Edgeuse::default()
        })?;
        // m_pFilletGeom(NULL)
        self.edgeuses.insert(eu, FilletEdgeuse::default());
        Ok(eu)
    }

    /// `SmFilletBrep::AddEdge`: appends the edge to the edge list (`PostInsert`).
    pub fn add_edge(&mut self, e: EdgeId) {
        self.edge_list.push(e);
    }

    /// `SmFilletBrep::RemoveEdge`: unlinks the edge from the edge list (the record is
    /// kept).
    pub fn remove_edge(&mut self, e: EdgeId) {
        self.edge_list.retain(|&x| x != e);
    }

    /// The fillet members of vertex `v`.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] when `v` is not a fillet vertex.
    pub fn fillet_vertex(&self, v: VertexId) -> Result<&FilletVertex> {
        self.vertices.get(&v).ok_or(SolidError::NotFound {
            operation: OP_VERTEX,
            entity: EntityRef::Vertex(v),
        })
    }

    /// The fillet members of vertex `v`, for writing.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] when `v` is not a fillet vertex.
    pub fn fillet_vertex_mut(&mut self, v: VertexId) -> Result<&mut FilletVertex> {
        self.vertices.get_mut(&v).ok_or(SolidError::NotFound {
            operation: OP_VERTEX,
            entity: EntityRef::Vertex(v),
        })
    }

    /// The fillet members of edge `e`.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] when `e` is not a fillet edge.
    pub fn fillet_edge(&self, e: EdgeId) -> Result<&FilletEdge> {
        self.edges.get(&e).ok_or(SolidError::NotFound {
            operation: OP_EDGE,
            entity: EntityRef::Edge(e),
        })
    }

    /// The fillet members of edge `e`, for writing.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] when `e` is not a fillet edge.
    pub fn fillet_edge_mut(&mut self, e: EdgeId) -> Result<&mut FilletEdge> {
        self.edges.get_mut(&e).ok_or(SolidError::NotFound {
            operation: OP_EDGE,
            entity: EntityRef::Edge(e),
        })
    }

    /// Lend actual pseudo topology and its attached rail classification separately.
    ///
    /// # Errors
    /// Missing rail/classification, or the callback's error with partial writes retained.
    pub fn with_rail_classification<T>(
        &mut self,
        rail: EdgeId,
        call: impl FnOnce(&Brep, &mut CurveClassification<FilletClassObject>) -> Result<T>,
    ) -> Result<T> {
        let record = self.edges.get_mut(&rail).ok_or_else(|| {
            SolidError::invalid_input(
                "blend::fillet_geom::with_rail_classification",
                "fillet edge is not live",
            )
        })?;
        let class = record.curve_class.as_mut().ok_or_else(|| {
            broken_link(
                "blend::fillet_geom::with_rail_classification",
                RAIL_NOT_CLASSIFIED,
            )
        })?;
        call(&self.brep, class)
    }

    /// The fillet members of edge use `eu`.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] when `eu` is not a fillet edge use.
    pub fn fillet_edgeuse(&self, eu: EdgeuseId) -> Result<&FilletEdgeuse> {
        self.edgeuses.get(&eu).ok_or(SolidError::NotFound {
            operation: OP_EDGEUSE,
            entity: EntityRef::Edgeuse(eu),
        })
    }

    /// The fillet members of vertex use `vu`.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] when `vu` is not a fillet vertex use.
    pub fn fillet_vertexuse(&self, vu: VertexuseId) -> Result<&FilletVertexuse> {
        self.vertexuses.get(&vu).ok_or(SolidError::NotFound {
            operation: OP_VERTEXUSE,
            entity: EntityRef::Vertexuse(vu),
        })
    }

    /// The fillet members of vertex use `vu`, for writing.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] when `vu` is not a fillet vertex use.
    pub fn fillet_vertexuse_mut(&mut self, vu: VertexuseId) -> Result<&mut FilletVertexuse> {
        self.vertexuses.get_mut(&vu).ok_or(SolidError::NotFound {
            operation: OP_VERTEXUSE,
            entity: EntityRef::Vertexuse(vu),
        })
    }

    /// The fillet geometry `g`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an unknown id.
    pub fn geom(&self, g: FilletGeomId) -> Result<&FilletGeom> {
        self.geoms
            .get(g.0 as usize)
            .ok_or_else(|| SolidError::invalid_input(OP_GEOM, "unknown fillet geometry"))
    }

    /// The fillet geometry `g`, for writing.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an unknown id.
    pub fn geom_mut(&mut self, g: FilletGeomId) -> Result<&mut FilletGeom> {
        self.geoms
            .get_mut(g.0 as usize)
            .ok_or_else(|| SolidError::invalid_input(OP_GEOM, "unknown fillet geometry"))
    }

    // ---- SmFilletVertexuse ----------------------------------------------------------

    /// `SmFilletVertexuse::SetProperty(pEU)`: the vertex use becomes the use at the
    /// start of edge use `eu` (`m_tVertexuseType = SmEdgeuse_TYPE`, `m_pSorLUorEU`).
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling vertex use id.
    pub fn set_vertexuse_property(&mut self, vu: VertexuseId, eu: EdgeuseId) -> Result<()> {
        self.brep.vertexuse_mut(vu)?.owner = VertexuseOwner::Edgeuse(Some(eu));
        Ok(())
    }

    // ---- SmFilletVertex -------------------------------------------------------------

    /// `SmFilletVertex::GetPoint` (`m_vPoint`).
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling id.
    pub fn vertex_point(&self, v: VertexId) -> Result<Point3> {
        Ok(self.brep.vertex(v)?.point)
    }

    /// `SmFilletVertex::~SmFilletVertex`: deletes the vertex's vertex uses (unlinking
    /// them from the vertex, `SmTopology::~SmTopology`) and clears the mate pointers
    /// pointing back at it; then drops the fillet members (the `SmVertex` record stays
    /// in the arena, unreferenced).
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] when `v` is not a fillet vertex.
    pub fn delete_fillet_vertex(&mut self, v: VertexId) -> Result<()> {
        let record = self.fillet_vertex(v)?.clone();

        // delete all vertexuses
        let uses = vertexuses(&self.brep, v)?;
        for vu in uses {
            self.vertexuses.remove(&vu);
            // ~SmTopology: m_pListOwner->Remove(this)
            self.brep.vertex_mut(v)?.vertexuses.retain(|&x| x != vu);
        }

        // clear mate pointers
        for mate in record.mates.into_iter().flatten() {
            if let Some(m) = self.vertices.get_mut(&mate) {
                if m.mates.first().copied().flatten() == Some(v) {
                    m.set_mate(0, None);
                } else if m.mates.get(1).copied().flatten() == Some(v) {
                    m.set_mate(1, None);
                }
            }
        }

        self.vertices.remove(&v);
        Ok(())
    }

    /// `SmFilletVertex::CalcVertOnVert`: a vertex of type `SM_FV_ON_VERTEX` takes the
    /// position of the target B-rep vertex its classification maps to and is
    /// processed.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when the classification object is not a vertex
    /// (upstream casts blindly); [`SolidError::NotFound`] for dangling ids.
    pub fn calc_vert_on_vert(&mut self, v: VertexId, target: &Brep) -> Result<()> {
        let point = match self.fillet_vertex(v)?.point_class_object() {
            Some(EntityRef::Vertex(tv)) => target.vertex(tv)?.point,
            Some(_) => {
                return Err(SolidError::invalid_input(
                    OP_VERT_ON_VERT,
                    "classification object is not a vertex",
                ))
            }
            None => return Err(broken_link(OP_VERT_ON_VERT, VERTEX_NOT_CLASSIFIED)),
        };
        self.set_vertex_point(v, point)?;
        self.fillet_vertex_mut(v)?.set_status(FilStatus::Processed);
        Ok(())
    }

    /// `SmVertex::SetPoint`: `Notify(SM_NO_CHANGE_GEOMETRY)` resets the cached gaps of
    /// every vertex use of the vertex, then the point is stored.
    pub fn set_vertex_point(&mut self, v: VertexId, point: Point3) -> Result<()> {
        for vu in self.brep.vertex(v)?.vertexuses.clone() {
            let vu = self.brep.vertexuse_mut(vu)?;
            vu.vertex_edge_gap.reset();
            vu.vertex_face_gap.reset();
        }
        self.brep.vertex_mut(v)?.point = point;
        Ok(())
    }

    /// `SmFilletVertex::CalcCliffRailIntEdge`: sets the vertex to the intersection of
    /// the fillet surface with the target B-rep curve of the edge use its
    /// classification maps to, within `this_approx_tol_3d`, and marks it processed.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when the classification object is not an edge use
    /// (upstream casts blindly); a blend failure (`SM_ERR_NULL_POINTER`) for
    /// an edge without a curve; `SM_ERR` when no intersection is found; those of
    /// [`Surface::global_curve_intersect`].
    pub fn calc_cliff_rail_int_edge(
        &mut self,
        k: &Kernel,
        v: VertexId,
        target: &Brep,
        fillet_surface: &Surface,
        this_approx_tol_3d: f64,
    ) -> Result<()> {
        // get origBrep object mapping to this FilletVertex - known to be an Edgeuse
        let eu = match self.fillet_vertex(v)?.point_class_object() {
            Some(EntityRef::Edgeuse(eu)) => eu,
            Some(_) => {
                return Err(SolidError::invalid_input(
                    OP_CLIFF,
                    "classification object is not an edge use",
                ))
            }
            None => return Err(broken_link(OP_CLIFF, VERTEX_NOT_CLASSIFIED)),
        };
        let edge = target
            .edgeuse(eu)?
            .edge
            .ok_or_else(|| broken_link(OP_CLIFF, EU_NO_EDGE))?;
        let curve_3d = target
            .edge(edge)?
            .curve
            .as_ref()
            .ok_or_else(|| broken_link(OP_CLIFF, CLASS_EDGE_NO_CURVE))?;
        let ivl = curve_3d.natural_interval();

        // get FilletSurface/OrigBrepCurve intersection marking this FilletVertex Position3d
        let solutions = fillet_surface.global_curve_intersect(
            k,
            [
                CliffHandle::Curve(curve_3d),
                CliffHandle::Surface(fillet_surface),
            ],
            &fillet_surface.natural_uv_domain_with_nurb(k)?,
            curve_3d,
            &ivl,
            this_approx_tol_3d,
        )?;
        let first = solutions.get(0).ok_or_else(|| {
            Failure::new(
                OP_CLIFF,
                BlendFailure::CliffSurfaceMissesEdge {
                    edge,
                    tolerance: this_approx_tol_3d,
                },
            )
            .at(EntityRef::Edge(edge))
            .into_error()
        })?;

        // side effect: Set SmFilletVertex::m_vPoint = XSectPoint(FilletSurface, Orig BrepCurve)
        let t = first
            .start
            .parameters
            .first()
            .copied()
            .ok_or_else(|| defect(OP_CLIFF, SOLUTION_NO_PARAMETER))?;
        let pnt = curve_3d.evaluate_point(k, t)?;
        self.set_vertex_point(v, pnt)?;
        self.fillet_vertex_mut(v)?.set_status(FilStatus::Processed);
        Ok(())
    }

    /// `SmFilletVertex::UpdateSplitFace`: when the target face `orig_face` was split
    /// into it and `new_face`, moves this vertex's classification to `new_face` if the
    /// vertex now lies in it ([`classify_face_point`] returns `2`).
    ///
    /// # Errors
    ///
    /// Those of [`classify_face_point`] (deferred: `topology.face_p3` and the unported
    /// callees of `SmFace::Point3DClassify`);
    /// [`SolidError::NotFound`] for dangling ids.
    pub fn update_split_face(
        &mut self,
        k: &Kernel,
        v: VertexId,
        target: &mut Brep,
        orig_face: FaceId,
        new_face: FaceId,
    ) -> Result<()> {
        self.update_split_face_apart_from(k, v, target, orig_face, new_face, SplitHints::default())
    }

    /// [`Self::update_split_face`] with a proved box holding the split-off face: a
    /// vertex farther than the classification's zone tolerance from it cannot move to
    /// that face, so it is left as upstream would leave it without classifying. A
    /// saving only; not upstream (#2811).
    pub fn update_split_face_apart_from(
        &mut self,
        k: &Kernel,
        v: VertexId,
        target: &mut Brep,
        orig_face: FaceId,
        new_face: FaceId,
        split: SplitHints<'_>,
    ) -> Result<()> {
        let pos = self.vertex_point(v)?;
        let fv = self.fillet_vertex_mut(v)?;
        let pc = &mut fv.point_class;
        if let Some(new_box) = split.new_face_box {
            let would_classify = pc.face_object() == Some(EntityRef::Face(orig_face))
                || pc.face() == Some(EntityRef::Face(orig_face));
            if would_classify {
                let zone = zone_tol3d(k, face2::tolerance(target, orig_face)?);
                if Extent3d::from_point(pos).min_distance(new_box) > zone {
                    return Ok(());
                }
            }
        }
        let mut which_face: i32 = -1; // Unset. values: 0: neither Face; 1: 1st Face; 2: 2nd Face; 3: both.

        if pc.face_object() == Some(EntityRef::Face(orig_face)) {
            which_face =
                classify_face_point_in(k, target, pos, orig_face, new_face, split.domains)?;
            if which_face == 2 {
                pc.set_class_object(PointClassType::Face, Some(EntityRef::Face(new_face)));
            }
        }

        // It also has another Face pointer:
        if pc.face() == Some(EntityRef::Face(orig_face)) {
            if which_face < 0 {
                which_face =
                    classify_face_point_in(k, target, pos, orig_face, new_face, split.domains)?;
            }
            if which_face == 2 {
                pc.set_face(Some(EntityRef::Face(new_face)));
            }
        }

        Ok(())
    }

    /// `SmFilletVertex::GetFilletGeoms`: the fillet geometries of the `SM_FE_RAIL`
    /// edges connected to the vertex, in vertex use order.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for dangling ids or a use that is not a fillet record;
    /// a blend failure (`SM_ERR_NULL_POINTER`) for a vertex use without an
    /// edge use or an edge use without an edge.
    pub fn vertex_fillet_geoms(&self, v: VertexId) -> Result<Vec<FilletGeomId>> {
        let mut geoms = Vec::new();
        for vu in vertexuses(&self.brep, v)? {
            let eu = eu1::vertexuse_edgeuse(&self.brep, vu)?
                .ok_or_else(|| broken_link(OP_VERTEX, VU_NO_EU))?;
            let e = self
                .brep
                .edgeuse(eu)?
                .edge
                .ok_or_else(|| broken_link(OP_VERTEX, EU_NO_EDGE))?;

            // skip edges not of type SM_FE_RAIL
            if self.fillet_edge(e)?.fillet_edge_type() != FilletEdgeType::Rail {
                continue;
            }

            // accumulate all the FilletEdgeuse->FilletGeoms
            if let Some(g) = self.fillet_edgeuse(eu)?.fillet_geom() {
                geoms.push(g);
            }
        }
        Ok(geoms)
    }

    /// `SmFilletVertex::GetVUAtRailEnd`: the first vertex use of `v` attached to an
    /// `SM_FE_RAIL` or `SM_FE_CLIFF_RAIL` edge, skipping `opt_exclude_vu`, uses whose
    /// edge use's fillet geometry is not `opt_fillet_geom` (when given) and uses on
    /// rails other than `opt_fillet_rail` (when given); `None` when there is none.
    ///
    /// # Errors
    ///
    /// As [`FilletBrep::vertex_fillet_geoms`].
    pub fn vu_at_rail_end(
        &self,
        v: VertexId,
        opt_fillet_geom: Option<FilletGeomId>,
        opt_exclude_vu: Option<VertexuseId>,
        opt_fillet_rail: Option<EdgeId>,
    ) -> Result<Option<VertexuseId>> {
        for vu in vertexuses(&self.brep, v)? {
            let eu = eu1::vertexuse_edgeuse(&self.brep, vu)?
                .ok_or_else(|| broken_link(OP_VERTEX, VU_NO_EU))?;
            let e = self
                .brep
                .edgeuse(eu)?
                .edge
                .ok_or_else(|| broken_link(OP_VERTEX, EU_NO_EDGE))?;
            let edge_type = self.fillet_edge(e)?.fillet_edge_type();

            // when edge is a RAIL or CLIFF_RAIL type
            if edge_type == FilletEdgeType::Rail || edge_type == FilletEdgeType::CliffRail {
                // skip excluded filletVertices
                if opt_exclude_vu == Some(vu) {
                    continue;
                }

                // skip excluded filletGeoms
                let fg = self.fillet_edgeuse(eu)?.fillet_geom();
                if opt_fillet_geom.is_some() && fg != opt_fillet_geom {
                    continue;
                }

                // skip excluded fillet Rails
                if opt_fillet_rail.is_some_and(|rail| rail != e) {
                    continue;
                }

                return Ok(Some(vu));
            }
        }
        Ok(None) // Could not find it!
    }

    // ---- SmFilletEdgeuse ------------------------------------------------------------

    /// `SmFilletEdgeuse::SetFilletGeom`: sets the back pointer, adding the use to the
    /// geometry's referenced edge uses.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] when `eu` is not a fillet edge use;
    /// [`SolidError::InvalidInput`] for an unknown geometry.
    pub fn set_edgeuse_fillet_geom(
        &mut self,
        eu: EdgeuseId,
        fillet_geom: Option<FilletGeomId>,
    ) -> Result<()> {
        if !self.edgeuses.contains_key(&eu) {
            return Err(SolidError::NotFound {
                operation: OP_EDGEUSE,
                entity: EntityRef::Edgeuse(eu),
            });
        }
        if let Some(g) = fillet_geom {
            self.geom_mut(g)?.add_referenced_fillet_edgeuse(eu);
        }
        if let Some(rec) = self.edgeuses.get_mut(&eu) {
            rec.fillet_geom = fillet_geom;
        }
        Ok(())
    }

    /// `SmFilletEdgeuse::SetFilletVertexuse` (`m_pVU`).
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling edge use id.
    pub fn set_edgeuse_fillet_vertexuse(
        &mut self,
        eu: EdgeuseId,
        vu: Option<VertexuseId>,
    ) -> Result<()> {
        self.brep.edgeuse_mut(eu)?.vertexuse = vu;
        Ok(())
    }

    /// `SmFilletEdgeuse::SetUVCurve(pUVTrimCurve, bDeleteOldCurve, bDbgWarnLeaks)`:
    /// replaces the edge use's UV trim curve (an old curve that is not deleted is
    /// leaked upstream and only warned about; here it is always dropped).
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling edge use id.
    pub fn set_edgeuse_uv_curve(
        &mut self,
        eu: EdgeuseId,
        uv_trim_curve: Option<Curve>,
        delete_old_curve: bool,
        dbg_warn_leaks: bool,
    ) -> Result<()> {
        let _ = (delete_old_curve, dbg_warn_leaks);
        self.brep.edgeuse_mut(eu)?.uv_trim_curve = uv_trim_curve;
        Ok(())
    }

    // ---- SmFilletEdge ---------------------------------------------------------------

    /// Drops edge use `eu`'s fillet record and takes it off every geometry's referenced and
    /// side edge uses: a use re-pointed to another geometry stays listed by the first
    /// ([`FilletBrep::set_edgeuse_fillet_geom`] only adds), so every list is searched.
    /// Not upstream: `~SmFilletEdgeuse` leaves the deleted use in `m_vRefEUs` and
    /// `m_vSideEUs`, which `SmFilletGeom::TopologySplit` then reads (#16936).
    fn drop_fillet_edgeuse(&mut self, eu: EdgeuseId) {
        self.edgeuses.remove(&eu);
        for geom in &mut self.geoms {
            geom.ref_eus.retain(|&x| x != eu);
            geom.side_eus.retain(|&x| x != eu);
        }
    }

    /// `SmFilletEdge::~SmFilletEdge`: deletes the curve classification, every edge use
    /// of the edge and its vertex use (unlinked from the vertex, `SmVertex::Remove`),
    /// then (`~SmEdge`, `~SmTopology`) the edge's curve and its place in the edge
    /// list; the fillet members are dropped (the topology records stay in the arena,
    /// unreferenced).
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] when `e` is not a fillet edge or an id dangles;
    /// a blend failure (`SM_ERR_NULL_POINTER`) for an edge use without a
    /// vertex use or a vertex use without a vertex.
    pub fn delete_fillet_edge(&mut self, e: EdgeId) -> Result<()> {
        self.fillet_edge(e)?;

        // delete all connected edgeuses and the edgeuses' connected vertexuses
        let uses = edge_unit::edgeuses(&self.brep, e, None, None)?;
        for eu in uses {
            let vu = self
                .brep
                .edgeuse(eu)?
                .vertexuse
                .ok_or_else(|| broken_link(OP_EDGE, EU_NO_VU))?;
            let v = self
                .brep
                .vertexuse(vu)?
                .vertex
                .ok_or_else(|| broken_link(OP_EDGE, VU_NO_VERTEX))?;
            self.brep.vertex_mut(v)?.vertexuses.retain(|&x| x != vu);
            // delete pEU (~SmTopology: unlinked from the edge's list)
            self.brep.edge_mut(e)?.edgeuses.retain(|&x| x != eu);
            self.drop_fillet_edgeuse(eu);
            // delete pVU
            self.vertexuses.remove(&vu);
        }

        // ~SmEdge: the owned curve; ~SmTopology: the edge list
        self.brep.edge_mut(e)?.curve = None;
        self.edge_list.retain(|&x| x != e);
        self.edges.remove(&e);
        Ok(())
    }

    /// `pFilletEdge->GetBrep()->DeleteEdge(pFilletEdge)` on this pseudo-B-rep: the wire
    /// edge is deleted by `SmBrep::DeleteEdge` ([`crate::topology::brep::p4::delete_edge`],
    /// which unlinks its edge uses and vertex uses, keeps a vertex use as a shell
    /// vertex use where its vertex would be left without any, and splits the shell as
    /// needed); `~SmFilletEdge` then finds no edge uses left. The fillet records of the
    /// edge, of its edge uses and of the vertex uses `DeleteEdge` deleted go with them.
    ///
    /// # Errors
    /// Those of the deletion (`SmBrep::DeleteEdge`'s checks among them).
    pub fn delete_wire_fillet_edge(&mut self, k: &mut Kernel, e: EdgeId) -> Result<()> {
        // upstream checks m_bEditingEnabled first: it is never off here, since nothing
        // turns off the flag `FilletBrep::new` sets
        self.fillet_edge(e)?;
        let uses = edge_unit::edgeuses(&self.brep, e, None, None)?;
        let mut vus = Vec::new();
        for &eu in &uses {
            if let Some(vu) = self.brep.edgeuse(eu)?.vertexuse {
                vus.push(vu);
            }
        }
        // The pseudo-B-rep's m_bEditingEnabled is this record's flag (checked above).
        let inner_editing = self.brep.editing_enabled();
        self.brep.set_editing_enabled(true);
        let deleted = crate::topology::brep::p4::with_local_env(|d| {
            crate::topology::brep::p4::delete_edge(k, &mut self.brep, d, e, None)
        });
        self.brep.set_editing_enabled(inner_editing);
        deleted?;
        for eu in uses {
            self.drop_fillet_edgeuse(eu);
        }
        for vu in vus {
            if self.brep.vertexuse(vu).is_err() {
                self.vertexuses.remove(&vu);
            }
        }
        self.edge_list.retain(|&x| x != e);
        self.edges.remove(&e);
        Ok(())
    }

    /// `SmFilletEdge::GetOriginalUVCurve`: the UV trim curve of the primary edge use's
    /// mate.
    ///
    /// # Errors
    ///
    /// A blend failure (`SM_ERR_NULL_POINTER`) for an edge without a primary
    /// edge use or a primary use without a mate.
    pub fn original_uv_curve(&self, e: EdgeId) -> Result<Option<&Curve>> {
        let primary = primary_edgeuse(&self.brep, e)?
            .ok_or_else(|| broken_link(OP_EDGE, FE_NO_PRIMARY_EU))?;
        let mate_eu = mate(&self.brep, primary)?.ok_or_else(|| broken_link(OP_EDGE, EU_NO_MATE))?;
        Ok(self.brep.edgeuse(mate_eu)?.uv_trim_curve.as_ref())
    }

    /// `SmFilletEdge::FindFilletBrepEdge`: matches this fillet edge's curve to an edge
    /// of `fillet_brep` among `edges` (the fillet B-rep's edges) and records it as the
    /// fillet B-rep edge. Without `find_multiple_edges`, the first edge whose midpoint
    /// is within the edge tolerance of the curve midpoint (exactly, else the closest
    /// such); with it, the first two edges whose midpoints lie on the curve within the
    /// edge tolerance (exactly, else the two closest).
    ///
    /// # Errors
    ///
    /// A blend failure (`SM_ERR_NULL_POINTER`) for an edge without a curve,
    /// `SM_ERR` when no edge matches; those of the curve evaluations and point solve.
    pub fn find_fillet_brep_edge(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        fillet_brep: &Brep,
        edges: &[EdgeId],
        find_multiple_edges: bool,
    ) -> Result<()> {
        self.fillet_edge(e)?;

        // get this Fillet Edge's curve
        let curve_3d = self
            .brep
            .edge(e)?
            .curve
            .as_ref()
            .ok_or_else(|| broken_link(OP_FIND_EDGE, FE_NO_CURVE))?;
        if curve_3d.is_degenerate(k, EFF_ZERO, None)? {
            return Ok(());
        }

        // let sPnt = curve's midPoint
        let ivl = curve_3d.natural_interval();
        let pnt = curve_3d.evaluate_point(k, ivl.evaluate(0.5))?;

        // These values are for checking tolerance slop.
        let mut best_edge1: Option<EdgeId> = None;
        let mut best_edge2: Option<EdgeId> = None;
        let mut best_dist1 = BIG_DOUBLE;
        let mut best_dist2 = BIG_DOUBLE;
        let scaled_zero = 10.0 * EFF_ZERO * (1.0 + pnt.max_dimension());

        let record = self.edges.get_mut(&e).ok_or(SolidError::NotFound {
            operation: OP_EDGE,
            entity: EntityRef::Edge(e),
        })?;

        // First just look for a matching midpoint.
        for &pe in edges {
            let edge = fillet_brep.edge(pe)?;
            let edge_curve = edge
                .curve
                .as_ref()
                .ok_or_else(|| broken_link(OP_FIND_EDGE, BREP_EDGE_NO_CURVE))?;

            // let sEdgePnt = edge midPoint
            let edge_pnt = edge_curve.evaluate_point(k, edge.interval.evaluate(0.5))?;

            if find_multiple_edges {
                // Drop the point onto p3DCurve
                let solutions = curve_3d.global_point_solve::<NoObject>(
                    k,
                    &ivl,
                    SolverOperation::Intersect,
                    edge_pnt,
                    edge.tolerance,
                    SolutionRequested::Single,
                    &GlobalPointSolveOptions::default(),
                )?;

                // when EdgePnt is within tolerance of FilletEdge->Curve
                if let Some(first) = solutions.get(0) {
                    let dist = first.start.solution_value;
                    if dist < scaled_zero {
                        if record.fillet_brep_edge1.is_none() {
                            record.fillet_brep_edge1 = Some(pe);
                        } else if record.fillet_brep_edge2.is_none() {
                            record.fillet_brep_edge2 = Some(pe);
                            break; // Found two good ones, all done.
                        }
                        // else: "Unexpected branch" (debug warning only)
                    } else {
                        // Close, but not a great result.
                        if dist < best_dist1 {
                            best_dist2 = best_dist1;
                            best_dist1 = dist;
                            best_edge2 = best_edge1;
                            best_edge1 = Some(pe);
                        } else if dist < best_dist2 {
                            best_dist2 = dist;
                            best_edge2 = Some(pe);
                        }
                    }
                }
            } else {
                // when distance between midpoints is less than tolerance
                let dist = edge_pnt.distance(pnt);
                if dist < edge.tolerance {
                    if dist < scaled_zero {
                        // Remember that this edge maps to this fillet edge.
                        record.fillet_brep_edge1 = Some(pe);
                        return Ok(());
                    }

                    // Close, but not a great result.
                    if dist < best_dist1 {
                        best_edge1 = Some(pe);
                        best_dist1 = dist;
                    }
                }
            }
        }

        // WR-612 (fork ceb3272): looking for both
        // edges of a fillet edge split in two, one half's midpoint can lie on the curve to
        // scaled zero while the other's lies on it only to the edges' tolerance. The close
        // one is the other half: kept as the second edge, not dropped, when its ends lie on
        // the curve too (a different curve passing near the midpoint [B332] is not taken).
        if find_multiple_edges
            && record.fillet_brep_edge1.is_some()
            && record.fillet_brep_edge2.is_none()
        {
            if let Some(best) = best_edge1.filter(|&b| Some(b) != record.fillet_brep_edge1) {
                let edge = fillet_brep.edge(best)?;
                let edge_curve = edge
                    .curve
                    .as_ref()
                    .ok_or_else(|| broken_link(OP_FIND_EDGE, BREP_EDGE_NO_CURVE))?;
                let mut on_curve = true;
                for end in 0..2 {
                    if !on_curve {
                        break;
                    }
                    let t = if end == 0 {
                        edge.interval.min()
                    } else {
                        edge.interval.max()
                    };
                    let end_pnt = edge_curve.evaluate_point(k, t)?;
                    let ends = curve_3d.global_point_solve::<NoObject>(
                        k,
                        &ivl,
                        SolverOperation::Intersect,
                        end_pnt,
                        edge.tolerance,
                        SolutionRequested::Single,
                        &GlobalPointSolveOptions::default(),
                    )?;
                    on_curve = ends.get(0).is_some();
                }
                if on_curve {
                    record.fillet_brep_edge2 = Some(best);
                }
            }
        }

        // every filletEdge should map to a Brep edge
        if record.fillet_brep_edge1.is_some() {
            return Ok(());
        }

        // Didn't set it.  See if we have a close approach.
        record.fillet_brep_edge1 = best_edge1;
        if find_multiple_edges {
            record.fillet_brep_edge2 = best_edge2;
        }

        // If that got it, we're done.
        if record.fillet_brep_edge1.is_some() {
            return Ok(());
        }

        // (not upstream) a fillet edge shorter than the stitch's reach, a rail's piece between
        // a crease and the section it ends at, is squeezed out of the fillet B-rep when its
        // faces are stitched (`squeeze_small_edges`): its two ends become one vertex and no
        // edge is left to match. It maps to none, as a degenerate one does above, where the
        // whole of it lies within that vertex's tolerance: the points whose hull holds the
        // curve, each with its error bound, not samples of it. Only for an edge whose ends lie
        // more than the zone tolerance apart, the ones the face builder makes edges of their
        // own (`make_face_with_curves`); a shorter one, such as a chamfer's rail collapsed onto
        // an axis, still matches none and is refused as before.
        let ends_apart = curve_3d
            .evaluate_point(k, ivl.min())?
            .distance(curve_3d.evaluate_point(k, ivl.max())?);
        if ends_apart > fillet_brep.tolerance() {
            if let Some(hull) = curve_3d.piece_hull_points(&ivl) {
                for &v in fillet_brep.vertex_list() {
                    let vertex = fillet_brep.vertex(v)?;
                    if hull
                        .iter()
                        .all(|&(p, err)| p.distance(vertex.point) + err <= vertex.tolerance)
                    {
                        return Ok(());
                    }
                }
            }
        }

        Err(SolidError::blend(
            OP_FIND_EDGE,
            BlendFailure::FilletEdgeMatchesNoBrepEdge {
                candidates: edges.len(),
            },
        ))
    }

    /// (Not upstream; #19502) Where the stitch split rail `e` in the fillet B-rep: the
    /// intervals of `e`'s curve that edges of `fillet_brep` (of `edges`), each proved to
    /// follow it, cover end to end, two or more, in the order of the curve's parameter.
    /// `None` when an edge matches `e`
    /// as [`Self::find_fillet_brep_edge`] finds one (by its midpoint), or when the edges
    /// proved to follow `e`'s curve (`coincidence_bound`, within each edge's tolerance) do
    /// not cover it end to end.
    ///
    /// Two rounds whose rails meet along part of one of them (a full round whose rails run
    /// unequal lengths) share one edge there in the stitched fillet B-rep, and the longer
    /// rail runs on as another: no one edge has its midpoint, so each piece is mapped on
    /// its own once the rail is split where the fillet B-rep splits it.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for an edge that is not a fillet edge or a dangling id;
    /// those of the evaluations and the drops.
    pub fn fillet_brep_pieces_along(
        &self,
        k: &Kernel,
        e: EdgeId,
        fillet_brep: &Brep,
        edges: &[EdgeId],
    ) -> Result<Option<Vec<Extent1d>>> {
        self.fillet_edge(e)?;
        let Some(curve_3d) = self.brep.edge(e)?.curve.as_ref() else {
            return Ok(None);
        };
        if curve_3d.is_degenerate(k, EFF_ZERO, None)? {
            return Ok(None);
        }
        let ivl = curve_3d.natural_interval();
        let pnt = curve_3d.evaluate_point(k, ivl.evaluate(0.5))?;

        // the parameter of `p` on the rail's curve, where it lies on it within `tol`
        let on_rail = |p: Point3, tol: f64| -> Result<Option<f64>> {
            let dropped =
                curve_3d.drop_point(k, &ivl, p, None, tol, None, SolverOperation::Minimize)?;
            if !dropped.success {
                return Ok(None);
            }
            let q = curve_3d.evaluate_point(k, dropped.parameter)?;
            Ok((q.distance(p) <= tol).then_some(dropped.parameter))
        };

        let ends = [
            curve_3d.evaluate_point(k, ivl.min())?,
            curve_3d.evaluate_point(k, ivl.max())?,
        ];
        // First, by evaluations alone: an edge with the rail's midpoint and ends is the
        // rail's whole (FindFilletBrepEdge's match), and there is nothing to split. This is
        // every rail of a fillet that built before, so the drops below run only for a rail
        // no edge matches whole. An edge with the rail's midpoint alone is a middle piece,
        // the rail running on past both its ends (a plate at each end of a wall). A rail
        // is split only where two or more edges cover it end to end, so one matched by its
        // midpoint with ends a little off it maps as before.
        for &pe in edges {
            let edge = fillet_brep.edge(pe)?;
            let Some(edge_curve) = edge.curve.as_ref() else {
                continue;
            };
            let tol = edge.tolerance;
            let mid = edge_curve.evaluate_point(k, edge.interval.evaluate(0.5))?;
            if mid.distance(pnt) >= tol {
                continue;
            }
            let a = edge_curve.evaluate_point(k, edge.interval.min())?;
            let b = edge_curve.evaluate_point(k, edge.interval.max())?;
            let whole = |p: Point3| ends.iter().any(|e| e.distance(p) <= tol);
            if whole(a) && whole(b) {
                return Ok(None);
            }
        }

        let mut pieces: Vec<(f64, f64, f64)> = Vec::new();
        for &pe in edges {
            let edge = fillet_brep.edge(pe)?;
            let Some(edge_curve) = edge.curve.as_ref() else {
                continue;
            };
            let tol = edge.tolerance;
            let a = edge_curve.evaluate_point(k, edge.interval.min())?;
            let b = edge_curve.evaluate_point(k, edge.interval.max())?;
            let (Some(ta), Some(tb)) = (on_rail(a, tol)?, on_rail(b, tol)?) else {
                continue;
            };
            // the edge follows the rail over the piece: proved over the whole of both, never
            // sampled (`Curve::proved_together`: lines, B-splines rational or not, and
            // conics; the glued edge may carry the other rail's curve, a rational circle
            // where a round meets a boss's round, #23835)
            let piece = Extent1d::from_min_max(ta.min(tb), ta.max(tb));
            if !edge_curve.proved_together(k, &edge.interval, curve_3d, &piece, tol, &[])? {
                continue;
            }
            pieces.push((piece.min(), piece.max(), tol));
        }
        if pieces.len() < 2 {
            return Ok(None);
        }
        pieces.sort_by(|x, y| x.0.total_cmp(&y.0));

        // end to end: from the curve's start, each piece starting where the one before
        // ends, to its end
        let at = |t: f64| curve_3d.evaluate_point(k, t);
        let mut out = Vec::new();
        let mut from = ivl.min();
        for (i, &(t0, t1, tol)) in pieces.iter().enumerate() {
            if at(from)?.distance(at(t0)?) > tol || t1 <= from {
                return Ok(None);
            }
            let to = if i + 1 == pieces.len() {
                if at(t1)?.distance(at(ivl.max())?) > tol {
                    return Ok(None);
                }
                ivl.max()
            } else {
                t1
            };
            out.push(Extent1d::from_min_max(from, to));
            from = to;
        }
        Ok(Some(out))
    }

    // ---- SmFilletGeom ---------------------------------------------------------------

    /// `SmFilletGeom::GetRailVertexuse(lRailIndex, lEndIndex)`: the vertex use of the
    /// rail's edge use at the given end (the primary edge use's, or its mate's when the
    /// primary use is reversed; the other mate for the end `1`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an index past 1; a blend failure
    /// (`SM_ERR_NULL_POINTER`) for a missing rail, primary edge use or mate (upstream
    /// asserts); [`SolidError::NotFound`] for dangling ids.
    pub fn rail_vertexuse(
        &self,
        g: FilletGeomId,
        rail_index: usize,
        end_index: usize,
    ) -> Result<Option<VertexuseId>> {
        if rail_index >= 2 || end_index >= 2 {
            return Err(SolidError::invalid_input(OP_RAIL_VU, "index past 1"));
        }
        let rail = self
            .geom(g)?
            .rail(rail_index)
            .ok_or_else(|| broken_link(OP_RAIL_VU, GEOM_NO_RAIL))?;
        let mut eu = primary_edgeuse(&self.brep, rail)?
            .ok_or_else(|| broken_link(OP_RAIL_VU, FE_NO_PRIMARY_EU))?;
        if self.brep.edgeuse(eu)?.orientation == OrientType::Opposite {
            eu = mate(&self.brep, eu)?.ok_or_else(|| broken_link(OP_RAIL_VU, EU_NO_MATE))?;
        }
        if end_index != 0 {
            eu = mate(&self.brep, eu)?.ok_or_else(|| broken_link(OP_RAIL_VU, EU_NO_MATE))?;
        }
        Ok(self.brep.edgeuse(eu)?.vertexuse)
    }

    /// `SmFilletGeom::Trim(rTrimInterval)`: trims the rails and other rails (curve and
    /// edge interval), the centre line and the fillet surface's U domain to
    /// `trim_interval` (the curve trims may snap it to existing knots).
    ///
    /// # Errors
    ///
    /// A blend failure (`SM_ERR_NULL_POINTER`) for a missing rail;
    /// [`SolidError::NotFound`] for dangling ids; every curve/surface trim and
    /// interval-intersection error (upstream drops them and goes on with an unset
    /// interval; WR-604). Earlier successful edits and parameter snapping remain when a
    /// later step fails.
    pub fn trim_geom(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        trim_interval: &mut Extent1d,
    ) -> Result<()> {
        // upstream drops these statuses; fork 9b7cd48 passes them on (SER)
        let geom = self.geom(g)?;
        let mut rails: Vec<EdgeId> = Vec::new();
        for rail in geom.rails {
            rails.push(rail.ok_or_else(|| broken_link(OP_TRIM, GEOM_NO_RAIL))?);
        }
        rails.extend_from_slice(&geom.other_rails1);
        rails.extend_from_slice(&geom.other_rails2);

        // Rails and OtherRails:
        for rail in rails {
            // `Trim` reads `SmTol::GetZoneTol3d(pRailCurve)`: the rail edge's tolerance
            let rail_tol = super::p5::held_curve_zone_tol_3d(k, &self.brep, Some(rail))?;
            let edge = self.brep.edge_mut(rail)?;
            if let Some(curve) = edge.curve.as_mut() {
                // may snap sIvl by tol to existing knots
                curve.trim_with_zone_tol(k, trim_interval, TrimMode::Notify, rail_tol)?;
                let temp = edge.interval.intersect(trim_interval)?;
                set_interval(&mut self.brep, rail, &temp)?;
            }
        }

        let geom = self.geom_mut(g)?;

        // Spine curve:
        if let Some(center) = geom.center_line_curve.as_mut() {
            center.trim(k, trim_interval, TrimMode::Notify)?;
        }

        // Fillet Surface:
        if let Some(surface) = geom.fillet_surface_mut(None)? {
            let mut domain = surface.natural_uv_domain_with_nurb(k)?;
            // Trimming is in the u-direction.
            let u_domain = domain.u_interval();
            let temp = u_domain.intersect(trim_interval)?;
            domain.set_u_interval(&temp);

            // trim to domain
            surface.trim_with_domain(k, &mut domain)?;
        }

        Ok(())
    }
}
