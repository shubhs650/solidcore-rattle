// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache::p1` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::object;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::SmallTopoType;
use crate::geom::tree::{
    AuxDataType, NodeClass, NodeData, NodeGeomType, NodeId, SplitDir, SurfaceAux, Tree, TreeNode,
};
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, BoundingBoxes, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::NOW;
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::surface::surface::p1::SurfaceBoxes;
use crate::surface::surface::p5::SS_NONE;

thread_local! {
    /// The polar boxes of surface patches this thread's cache trees computed (each a pass over
    /// the patch's control net): a count of work read by tests, the same on every machine. Only
    /// counting: nothing reads it to decide anything.
    pub static POLAR_BOXES_BUILT: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// How many polar boxes of surface patches this thread's surface caches have computed so far
/// (a count of work, never of time). Tests read it before and after a call to see the work the
/// call did; nothing else reads it.
#[must_use]
pub fn polar_boxes_built() -> u64 {
    POLAR_BOXES_BUILT.with(std::cell::Cell::get)
}

/// `SmSurfaceCache_TYPE` (`SURF_BASE_TYPE + 100`).
pub const TYPE: i64 = 15100;

/// `SmSurfaceCache::GetTypeString`.
pub const TYPE_STRING: &str = "SmSurfaceCache_TYPE";

/// `SM_PB_SAMPLECOUNT`: sample points stored per bounding plane.
pub const PB_SAMPLE_COUNT: usize = 5;

/// `SM_MAX_ALT_CACHES`: alternate caches a surface cache can hold.
pub const MAX_ALT_CACHES: usize = 5;

pub const OP_BOUNDARY: &str =
    "surface::surface_cache::p1::PatchBoundaryBoundingPlanes::create_boundary_curve_for_index";
pub const OP_PLANES: &str =
    "surface::surface_cache::p1::PatchBoundaryBoundingPlanes::compute_bounding_planes";
const OP_PLANE3: &str = "surface::surface_cache::p1::compute_plane_from_3_points";
const OP_HALFSPACE: &str = "surface::surface_cache::p1::check_bounding_plane_separating_halfspace";
pub const OP_COPY: &str = "surface::surface_cache::p1::AltSrfCache::copy_of_curves";
pub const OP_AUX: &str = "surface::surface_cache::p1::SurfaceCache::aux";
pub const OP_POLAR: &str = "surface::surface_cache::p1::SurfaceCache::build_polar_box";
pub const OP_BASE_TREE: &str = "surface::surface_cache::p1::SurfaceCache::build_tree_for_derived_cache";
pub const OP_FIND: &str = "surface::surface_cache::p1::SurfaceCache::find_unmarked_leaf_node";
pub const OP_CONT: &str = "surface::surface_cache::p1::SurfaceCache::surface_continuity";
pub const OP_REGION: &str = "surface::surface_cache::p1::SurfaceCache::connected_region";
pub const OP_MARK: &str = "surface::surface_cache::p1::SurfaceCache::mark_face_containment";
pub const OP_TOP: &str = "surface::surface_cache::p1::SurfaceCache::build_tree_top";
pub const OP_PATCH: &str = "surface::surface_cache::p1::SurfaceCache::patch_at";
pub const OP_CLASSIFY: &str = "surface::surface_cache::p1::SurfaceCache::point_classify";
pub const OP_IMPLANT_EU: &str = "surface::surface_cache::p1::SurfaceCache::implant_edgeuse";
pub const OP_IMPLANT_PE: &str = "surface::surface_cache::p1::SurfaceCache::implant_poly_edge";

/// True for `SmSurfaceCache_TYPE` and its base `SmObject_TYPE`
/// (`SmSurfaceCache::IsKindOf`).
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    t == TYPE || object::is_kind_of(t)
}

pub fn invalid(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::InvalidInput { operation, reason }
}

/// `smos_Max`.
pub fn max2(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `smos_Min`.
pub fn min2(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `smos_3Max`.
pub fn max3(a: f64, b: f64, c: f64) -> f64 {
    max2(max2(a, b), c)
}

/// `smos_3Min`.
pub fn min3(a: f64, b: f64, c: f64) -> f64 {
    min2(min2(a, b), c)
}

// ---- bounding planes ------------------------------------------------------------

/// The plane through three sample points ([`compute_plane_from_3_points`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneFrom3Points {
    /// `rbPlaneExistsArg`: the points span a plane.
    pub plane_exists: bool,
    /// `rb3PointsCollinearArg`: the points are collinear (no plane).
    pub collinear: bool,
    /// `rsPlaneBaseArg`: the points' centroid, when the plane exists.
    pub base: Option<Point3>,
    /// `rsPlaneNormalArg`: the unit plane normal, when the plane exists.
    pub normal: Option<Vec3>,
}

/// `sm_ComputePlaneFrom3Points`: the plane through three boundary curve samples,
/// unless an edge of their triangle is shorter than `tol` or the points are (nearly)
/// collinear.
///
/// # Errors
///
/// `SM_ERR` when the three corner normals disagree in sense (cannot happen for real
/// triangles).
pub fn compute_plane_from_3_points(
    p1: Point3,
    p2: Point3,
    p3: Point3,
    tol: f64,
) -> Result<PlaneFrom3Points> {
    let mut out = PlaneFrom3Points {
        plane_exists: false,
        collinear: false,
        base: None,
        normal: None,
    };

    // Avoiding insanity:
    let p12v = p1 - p2;
    let p23v = p2 - p3;
    let p31v = p3 - p1;

    if p12v.length() < tol || p23v.length() < tol || p31v.length() < tol {
        return Ok(out);
    }

    let p12v = p12v.unitize_or_z();
    let p23v = p23v.unitize_or_z();
    let p31v = p31v.unitize_or_z();

    let angle_tol = 0.01;

    let p123 = p12v.cross(p23v);
    let p231 = p23v.cross(p31v);
    let p312 = p31v.cross(p12v);

    let sin12 = p123.length();
    let sin23 = p231.length();
    let sin31 = p312.length();

    if sin12 < angle_tol || sin23 < angle_tol || sin31 < angle_tol {
        if sin12 < EFF_ZERO_SQRT && sin23 < EFF_ZERO_SQRT && sin31 < EFF_ZERO_SQRT {
            out.collinear = true;
        }
        return Ok(out);
    }

    // Check for safety (should be OK):
    if p123.dot(p231) < 0.0 || p231.dot(p312) < 0.0 || p312.dot(p123) < 0.0 {
        return Err(SolidError::surface(
            OP_PLANE3,
            SurfaceFailure::PointsDoNotTurnOneWay,
        ));
    }

    // If made it here, there exists a plane:
    out.plane_exists = true;
    out.base = Some((p1 + p2 + p3) / 3.0);
    out.normal = Some(((p123 + p231 + p312) / 3.0).unitize_or_z());
    Ok(out)
}

/// `sm_CheckBoundingPlaneSeparatingHalfspace`: whether every control point of
/// `bss` farther than `sqrt(SM_EFF_ZERO)` from the plane lies on one side of it
/// (`.0`), and, if so, whether that side is the normal's (`.1`, the normal must be
/// inverted to point off the surface).
///
/// # Errors
///
/// Those of `GetCanonical`.
pub fn check_bounding_plane_separating_halfspace(
    bss: &BSplineSurface,
    plane_base_point: Point3,
    plane_normal: Vec3,
) -> Result<(bool, bool)> {
    let num_control_points =
        bss.number_control_points(SurfParamType::U) * bss.number_control_points(SurfParamType::V);

    let canonical = bss.canonical()?;
    let control_points = canonical.control_points;

    if num_control_points != control_points.len() {
        return Err(SolidError::surface(
            OP_HALFSPACE,
            SurfaceFailure::Defect {
                why: "the canonical form of a B-spline surface holds one point per control \
                      net entry, so a count that differs from the net's size is the kernel's",
            },
        ));
    }

    let mut sign = 0i32;
    for cp in &control_points {
        let signed_dist = plane_normal.dot(*cp - plane_base_point);

        if signed_dist.abs() < EFF_ZERO_SQRT {
            continue;
        }

        // If there is a sign difference: the plane is not a separating halfspace
        if (signed_dist > 0.0 && sign == -1) || (signed_dist < 0.0 && sign == 1) {
            return Ok((false, false));
        }

        sign = if signed_dist > 0.0 { 1 } else { -1 };
    }

    // All points are expected to be in the 'material side' of the plane
    // (the normal pointing out of it):
    Ok((true, sign == 1))
}

/// One corner of [`compute_bezier_approximation`]: its uv, the signs of the u and v
/// steps into the domain and of the twist term, and the net indices of the corner
/// control point, its u and v neighbours and the twist control point.
#[derive(Debug, Clone, Copy)]
pub struct HermiteCorner {
    pub uv: Point2,
    pub su: f64,
    pub sv: f64,
    pub twist: f64,
    pub net: [(usize, usize); 4],
}

impl HermiteCorner {
    pub const fn new(uv: Point2, su: f64, sv: f64, twist: f64, net: [(usize, usize); 4]) -> Self {
        Self {
            uv,
            su,
            sv,
            twist,
            net,
        }
    }
}

pub fn set_knot(knots: &mut [f64], i: usize, value: f64) {
    if let Some(k) = knots.get_mut(i) {
        *k = value;
    }
}

/// `sm_CullArray`: removes every second element of `arr`, always keeping the first
/// and the last. An empty array becomes `[0.0]`, as upstream's `SetSize(1)` on an
/// empty `SmTArray`.
pub fn cull_array(arr: &mut Vec<f64>) {
    let size = arr.len();
    let mut ii = 2;
    let mut jj = 1;
    while ii < size {
        if let Some(&v) = arr.get(ii) {
            if let Some(slot) = arr.get_mut(jj) {
                *slot = v;
            }
        }
        ii += 2;
        jj += 1;
    }
    // Make sure the last element is retained.
    if ii == size {
        if let Some(&last) = size.checked_sub(1).and_then(|l| arr.get(l)) {
            if let Some(slot) = arr.get_mut(jj) {
                *slot = last;
            }
        }
        jj += 1;
    }
    // SetSize: shrinks, or grows an empty array by zero-filled elements (calloc)
    arr.resize(jj, 0.0);
}

// ---- decomposition node data ----------------------------------------------------------

/// One entry of a node's vertex list (`SmVertexList`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VertexListItem<O> {
    /// `m_pVU`: the vertex use.
    pub vertexuse: Option<O>,
    /// `m_vUVPoint`.
    pub uv_point: Point2,
    /// `m_vUVTol`.
    pub uv_tol: Vec2,
}

/// The decomposition data of a surface subdivision tree node (`SmBezierAux2d`),
/// apart from the fields the tree reads (kept in the node's [`SurfaceAux`]: split
/// direction, mark, class, face and surface).
#[derive(Debug, Clone, PartialEq)]
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean members
pub struct BezierAux2d<O> {
    /// `m_sPolarBox`: bounds the surface normals over the node's domain (built
    /// lazily, see [`SurfaceCache::polar_box`]).
    pub polar_box: PolarBox,
    /// `m_bIsTessOnly`: node built for tessellation after the initial construction.
    pub is_tess_only: bool,
    /// `m_sUVDomain`: the node's parametric domain.
    pub uv_domain: Extent2d,
    /// `m_hasInsidePart`: the node or a child is inside.
    pub has_inside_part: bool,
    /// `m_CornerNode`: bottom-left, bottom-right, top-right, top-left node of the
    /// subtree.
    pub corner_nodes: [Option<NodeId>; 4],
    /// `m_vVertexList`.
    pub vertex_list: Vec<VertexListItem<O>>,
    /// `m_sEdgeuseList`: edge uses in the domain.
    pub edgeuse_list: Vec<O>,
    /// `m_sPolyEdgeList`: poly edges in the domain.
    pub poly_edge_list: Vec<O>,
    /// `m_bChordHeightSatisfied` (construction only).
    pub chord_height_satisfied: bool,
    /// `m_bAngleTolSatisfied` (construction only).
    pub angle_tol_satisfied: bool,
    /// `m_pOwningTreeNode`: the node owning this data.
    pub owning_tree_node: Option<NodeId>,
}

impl<O> Default for BezierAux2d<O> {
    /// Zero-filled block memory (`SmMemBlockMgr`): uninitialised polar box, zero
    /// domain, empty lists.
    fn default() -> Self {
        Self {
            polar_box: PolarBox::new(),
            is_tess_only: false,
            uv_domain: Extent2d::from_bounds(0.0, 0.0, 0.0, 0.0),
            has_inside_part: false,
            corner_nodes: [None; 4],
            vertex_list: Vec::new(),
            edgeuse_list: Vec::new(),
            poly_edge_list: Vec::new(),
            chord_height_satisfied: false,
            angle_tol_satisfied: false,
            owning_tree_node: None,
        }
    }
}

impl<O> BezierAux2d<O> {
    /// The node's parametric domain (`GetUVDomain`).
    #[must_use]
    pub const fn uv_domain(&self) -> &Extent2d {
        &self.uv_domain
    }

    /// The polar box as stored, without building it (`GetPolarBoxPtr`).
    #[must_use]
    pub const fn polar_box_stored(&self) -> &PolarBox {
        &self.polar_box
    }

    /// Replaces the stored polar box.
    pub fn set_polar_box(&mut self, polar_box: PolarBox) {
        self.polar_box = polar_box;
    }
}

/// A leaf of the initial surface decomposition (`SmBezierPatch`): its
/// [`BezierAux2d`] data, the Bezier patch used during construction, the continuity
/// at its sides and a tight box.
#[derive(Debug, Clone, PartialEq)]
pub struct BezierPatch<O> {
    /// The `SmBezierAux2d` base.
    pub aux: BezierAux2d<O>,
    /// `m_pBezier`: the subdivision Bezier patch during construction (`None` after).
    pub bezier: Option<NurbSurface>,
    /// `m_eUCurveConts`: continuity at the minimum and maximum u of the patch.
    pub u_curve_conts: [ContinuityType; 2],
    /// `m_eVCurveConts`: continuity at the minimum and maximum v of the patch.
    pub v_curve_conts: [ContinuityType; 2],
    /// `m_sPseudoBox`: tight (parallelepiped) box.
    pub pseudo_box: PseudoBox,
}

impl<O> Default for BezierPatch<O> {
    /// Zero-filled block memory.
    fn default() -> Self {
        Self {
            aux: BezierAux2d::default(),
            bezier: None,
            u_curve_conts: [ContinuityType::Undefined; 2],
            v_curve_conts: [ContinuityType::Undefined; 2],
            pseudo_box: PseudoBox::new(),
        }
    }
}

impl<O> BezierPatch<O> {
    /// The patch's pseudo box (`GetPseudoBox`).
    #[must_use]
    pub const fn pseudo_box(&self) -> &PseudoBox {
        &self.pseudo_box
    }

    /// The patch's pseudo box, mutable (`GetPseudoBox` returns a reference).
    pub fn pseudo_box_mut(&mut self) -> &mut PseudoBox {
        &mut self.pseudo_box
    }

    /// The construction Bezier patch (`GetBezierPtr`).
    #[must_use]
    pub const fn bezier(&self) -> Option<&NurbSurface> {
        self.bezier.as_ref()
    }
}

// ---- alternate caches ---------------------------------------------------------------------

/// The kind of curves an [`AltSrfCache`] holds (`SmAltSrfCacheType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AltSrfCacheType {
    /// `SM_AS_SILHOUETTE`: silhouette curves trimmed to the natural domain.
    Silhouette,
    /// `SM_AS_TRIMMED_SILHOUETTE`: silhouette curves trimmed to the face boundaries.
    TrimmedSilhouette,
}

/// The optional user data an [`AltSrfCache`] is keyed by (`cpUserVec`, `cpUserBool`,
/// `cpUserLong`, `cpUserDouble`, `cpUserPointer`; `None` is a null pointer). The
/// user pointer is an opaque identity.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct AltCacheKey {
    /// `cpUserVec`.
    pub vec: Option<Vec3>,
    /// `cpUserBool`.
    pub boolean: Option<bool>,
    /// `cpUserLong`.
    pub long: Option<i64>,
    /// `cpUserDouble`.
    pub double: Option<f64>,
    /// `cpUserPointer`.
    pub pointer: Option<u64>,
}

// ---- the cache ---------------------------------------------------------------------------

/// The tessellation controls of a [`SurfaceCache`] (the constructor arguments of
/// `SmSurfaceCache`); a zero value is ignored.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceCacheOptions {
    /// `dChordHeightTolerance`: largest control point to base plane distance.
    pub chord_height_tolerance: f64,
    /// `dAngTolRad`: largest control polygon turning angle, radians.
    pub ang_tol_rad: f64,
    /// `dAspectRatio3D`: largest base polygon aspect ratio.
    pub aspect_ratio_3d: f64,
    /// `dMaxSideLength3D`: largest base polygon side length.
    pub max_side_length_3d: f64,
    /// `dMinSideLength3D`: smallest base polygon side length.
    pub min_side_length_3d: f64,
    /// `dMinSideLengthRatioUV`: smallest element side / domain size ratio.
    pub min_side_length_ratio_uv: f64,
}

impl Default for SurfaceCacheOptions {
    /// Upstream's default arguments (only `dMinSideLengthRatioUV` is non-zero,
    /// `0.001`).
    fn default() -> Self {
        Self {
            chord_height_tolerance: 0.0,
            ang_tol_rad: 0.0,
            aspect_ratio_3d: 0.0,
            max_side_length_3d: 0.0,
            min_side_length_3d: 0.0,
            min_side_length_ratio_uv: 0.001,
        }
    }
}

/// The tessellation algorithm of a surface cache (`SmTessAlgorithmType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum TessAlgorithmType {
    /// `SM_TA_FASTER_TESSELLATION` (default).
    #[default]
    FasterTessellation,
    /// `SM_TA_FEWER_POLYGONS`.
    FewerPolygons,
}

/// The state of `m_bFaceContainmentDone` (an `SmBoolean` that also takes `2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum FaceContainment {
    /// `FALSE`: not done.
    #[default]
    NotDone,
    /// `2`: under construction.
    UnderConstruction,
    /// `TRUE`: complete.
    Done,
}

/// Size measures of a patch ([`SurfaceCache::size_tolerances_from_corners`],
/// [`SurfaceCache::size_tolerances_from_surface`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SizeTolerances {
    /// `rAspectRatio`: `[max u / max v, max v / max u]` (`0.5` when the divisor is
    /// below the scaled zero).
    pub aspect_ratio: Vec2,
    /// `rMaxSideLength3D`: `[max u, max v]` side lengths.
    pub max_side_length_3d: Vec2,
    /// `rMinSideLength3D`: `[min u, min v]` side lengths (the max when below the
    /// scaled zero).
    pub min_side_length_3d: Vec2,
}

/// The four corners of a patch ([`SurfaceCache::corners`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Corners {
    /// `rU0V0Point`.
    pub u0v0: Point3,
    /// `rU1V0Point`.
    pub u1v0: Point3,
    /// `rU1V1Point`.
    pub u1v1: Point3,
    /// `rU0V1Point`.
    pub u0v1: Point3,
    /// `rDomain`: the domain of the corners (`None`: upstream leaves the output
    /// unchanged, for a knot vector running backwards).
    pub domain: Option<Extent2d>,
}

/// The output of [`SurfaceCache::connected_region`].
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ConnectedRegion {
    /// `rConnectedNodes`: the region, starting with the start node.
    pub nodes: Vec<NodeId>,
    /// `rpClassifiedNeighborLeafNode`: the first marked neighbour classified inside
    /// or outside.
    pub classified_neighbor: Option<NodeId>,
}

/// The most kernel inputs [`LazyPolarBoxes`] keeps boxes for at once (a boolean's kernel and
/// its operand's check differ only by the Boolean flag); the oldest goes first.
pub const LAZY_POLAR_INPUTS: usize = 4;

/// The most nodes' boxes [`PolarMemo`] keeps under one set of kernel inputs; past it a box
/// is built and not kept.
pub const POLAR_MEMO_BOXES: usize = 1 << 16;

/// The domain and the basis guess a polar box is built for, bit for bit
/// ([`PolarBox::bits`]).
pub type PolarMemoKey = ([u64; 4], Option<[u64; 14]>);

/// A node's data with its object handles translated by `map`.
pub fn map_aux<O: Copy, P>(
    a: &BezierAux2d<O>,
    map: &impl Fn(O) -> Result<P>,
) -> Result<BezierAux2d<P>> {
    let mut vertex_list = Vec::new();
    for v in &a.vertex_list {
        vertex_list.push(VertexListItem {
            vertexuse: v.vertexuse.map(map).transpose()?,
            uv_point: v.uv_point,
            uv_tol: v.uv_tol,
        });
    }
    Ok(BezierAux2d {
        polar_box: a.polar_box,
        is_tess_only: a.is_tess_only,
        uv_domain: a.uv_domain,
        has_inside_part: a.has_inside_part,
        corner_nodes: a.corner_nodes,
        vertex_list,
        edgeuse_list: a
            .edgeuse_list
            .iter()
            .map(|&o| map(o))
            .collect::<Result<_>>()?,
        poly_edge_list: a
            .poly_edge_list
            .iter()
            .map(|&o| map(o))
            .collect::<Result<_>>()?,
        chord_height_satisfied: a.chord_height_satisfied,
        angle_tol_satisfied: a.angle_tol_satisfied,
        owning_tree_node: a.owning_tree_node,
    })
}

/// The settings and state bits of a [`SurfaceCache`] that are plain values: those a build
/// of its tree can read, and those it can write.
#[derive(Debug, Clone, Copy)]
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean members
pub struct BaseTreeScalars {
    pub uv_domain: Extent2d,
    pub opts: SurfaceCacheOptions,
    pub iso_curve_tolerance: f64,
    pub tessellation_algorithm: TessAlgorithmType,
    pub start_fast_subdivision_angle_deg: f64,
    pub switch_to_fast_subdivision: bool,
    pub trim_subdivision_factor: f64,
    pub trimmed_dispatch: bool,
    pub have_t_surface_cache: bool,
    pub face_was_modified: bool,
    pub process_boundary_curves: bool,
    pub point_test_enabled: bool,
    pub face_containment_done: FaceContainment,
    pub subdivision_handle_count: u64,
}

/// [`BaseTreeScalars`] to compare: the numbers bit for bit.
pub type BaseTreeScalarBits = (
    [u64; 13],
    TessAlgorithmType,
    [bool; 6],
    FaceContainment,
    u64,
);

impl BaseTreeScalars {
    pub fn bits(&self) -> BaseTreeScalarBits {
        (
            [
                self.uv_domain.min().x.to_bits(),
                self.uv_domain.min().y.to_bits(),
                self.uv_domain.max().x.to_bits(),
                self.uv_domain.max().y.to_bits(),
                self.opts.chord_height_tolerance.to_bits(),
                self.opts.ang_tol_rad.to_bits(),
                self.opts.aspect_ratio_3d.to_bits(),
                self.opts.max_side_length_3d.to_bits(),
                self.opts.min_side_length_3d.to_bits(),
                self.opts.min_side_length_ratio_uv.to_bits(),
                self.iso_curve_tolerance.to_bits(),
                self.start_fast_subdivision_angle_deg.to_bits(),
                self.trim_subdivision_factor.to_bits(),
            ],
            self.tessellation_algorithm,
            [
                self.switch_to_fast_subdivision,
                self.trimmed_dispatch,
                self.have_t_surface_cache,
                self.face_was_modified,
                self.process_boundary_curves,
                self.point_test_enabled,
            ],
            self.face_containment_done,
            self.subdivision_handle_count,
        )
    }
}

/// The state bits of a [`SurfaceCache`] that `GlobalPointSolve`'s fast-drop face test
/// reads (whether the cache is trimmed, point testing, the modified-face bit, and the
/// face the cache is bound to), read from the cache without copying it:
/// [`SurfaceCache::state`] for the cache itself, [`SurfaceCache::mapped_state`] for the
/// copy [`SurfaceCache::map_handles`] would hand out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SurfaceCacheState<O> {
    /// [`SurfaceCache::is_trimmed`].
    pub trimmed: bool,
    /// [`SurfaceCache::point_test_enabled`].
    pub point_test_enabled: bool,
    /// [`SurfaceCache::face_was_modified`].
    pub face_was_modified: bool,
    /// The face the cache's surface reaches (`Surface::face`).
    pub surface_face: Option<object::ObjectRef>,
    /// The owner key the cache's face handle was bound under.
    pub face_key: Option<object::ObjectRef>,
    /// The cache's face handle.
    pub face: Option<O>,
}

impl<O: Copy> SurfaceCacheState<O> {
    /// [`SurfaceCache::is_trimmed`] of the cache read.
    #[must_use]
    pub const fn is_trimmed(&self) -> bool {
        self.trimmed
    }

    /// [`SurfaceCache::face`] of the cache read.
    ///
    /// # Errors
    ///
    /// As [`SurfaceCache::face`].
    pub fn face(&self) -> Result<Option<O>> {
        bound_face(self.surface_face, self.face_key, self.face)
    }
}

/// The face a cache answers (`GetFace`) from the face its surface reaches
/// (`surface_face`) and its face binding (`face_key`, `face`).
pub fn bound_face<O>(
    surface_face: Option<object::ObjectRef>,
    face_key: Option<object::ObjectRef>,
    face: Option<O>,
) -> Result<Option<O>> {
    match surface_face {
        None if face_key.is_none() => Ok(None),
        Some(key) if face_key == Some(key) => face.map(Some).ok_or_else(|| {
            SolidError::unported("mapped face of trimmed cache", "topology.face_p2")
        }),
        // An object key is not a typed arena index or a caller handle.
        // UNPORTED(topology.face_p2): SmSurface::GetFace (the SmFace handle of a
        // face-owned surface whose cache was made without its face). Reachable: a
        // solve on a B-rep face's surface without face context lands here (seen in
        // blend.fillet_geom_p6 on own-reader targets, which now pass the face's
        // B-rep through BrepFaceServices). Callers thread it with the
        // `*_with_context` variants or `get_surface_cache_with_face`.
        Some(_) if face_key.is_none() => Err(SolidError::unported(
            "SmFace handle of a surface's face",
            "topology.face_p2",
        )),
        None | Some(_) => Err(invalid(OP_CLASSIFY, "surface cache face binding is stale")),
    }
}

/// `SM_PC_FACE` (`SmPointClassificationType`).
pub const POINT_CLASS_FACE: i32 = 102;

/// The shared tail of the `ComputeSizeTolerances` versions.
pub fn size_output(max_u: f64, max_v: f64, min_u: f64, min_v: f64, scaled_zero: f64) -> SizeTolerances {
    let mut min_u = min_u;
    let mut min_v = min_v;
    // snap MinU and MinV values to MaxV when less than dTol
    if min_u < scaled_zero {
        min_u = max_u;
    }
    if min_v < scaled_zero {
        min_v = max_v;
    }
    SizeTolerances {
        aspect_ratio: Vec2::new(
            if max_v > scaled_zero {
                max_u / max_v
            } else {
                0.5
            },
            if max_u > scaled_zero {
                max_v / max_u
            } else {
                0.5
            },
        ),
        max_side_length_3d: Vec2::new(max_u, max_v),
        min_side_length_3d: Vec2::new(min_u, min_v),
    }
}

/// Sets the mark of a subdivision node.
pub fn set_marked<O>(tree: &mut Tree<O>, node: NodeId) -> Result<()>
where
    O: Copy + PartialEq,
{
    match &mut tree.node_mut(node)?.data {
        NodeData::Surface(a) => {
            a.is_marked = true;
            Ok(())
        }
        _ => Err(invalid(OP_REGION, "node has no surface subdivision data")),
    }
}
