// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_cache::p1::*;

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

/// The bounding planes of the four iso-parametric boundary curves of a rectangular
/// surface sub-domain (`SmPatchBoundaryBoundingPlanes`). Boundary `i` is
/// `0` = minimum v, `1` = maximum u, `2` = maximum v, `3` = minimum u. A boundary has a
/// plane when its 3D curve is planar and the whole surface lies on one side of that
/// plane; the normal points off the surface.
#[derive(Debug, Clone, PartialEq)]
pub struct PatchBoundaryBoundingPlanes {
    /// `m_sUVDomain`: the sub-domain.
    pub uv_domain: Extent2d,
    /// `m_bPlanesComputed`.
    pub planes_computed: bool,
    /// `m_bBoundaryCurvePlanar`: boundary `i` has a bounding plane.
    pub boundary_curve_planar: [bool; 4],
    /// `m_bBoundaryCurveDegenerate`: boundary `i` is degenerate.
    pub boundary_curve_degenerate: [bool; 4],
    /// `m_vBasePoint`: base point of each plane.
    pub base_point: [Point3; 4],
    /// `m_vNormalVector`: normal of each plane.
    pub normal_vector: [Vec3; 4],
    /// `m_vSamplePoint`: boundary curve samples at 0, 1/4, 1/2, 3/4 and 1.
    pub sample_point: [[Point3; PB_SAMPLE_COUNT]; 4],
    /// `m_dPlaneTolerance`: largest distance of the curve to its plane.
    pub plane_tolerance: [f64; 4],
}

impl PatchBoundaryBoundingPlanes {
    /// Planes of `uv_domain`, not computed yet (`SmPatchBoundaryBoundingPlanes(const
    /// SmSurface*, const SmExtent2d&)`; the surface is passed to the methods).
    #[must_use]
    pub const fn new(uv_domain: Extent2d) -> Self {
        Self {
            uv_domain,
            planes_computed: false,
            boundary_curve_planar: [false; 4],
            boundary_curve_degenerate: [false; 4],
            base_point: [Vec3::UNDEF; 4],
            normal_vector: [Vec3::UNDEF; 4],
            sample_point: [[Vec3::UNDEF; PB_SAMPLE_COUNT]; 4],
            plane_tolerance: [0.0; 4],
        }
    }

    /// The sub-domain (`m_sUVDomain`).
    #[must_use]
    pub const fn uv_domain(&self) -> &Extent2d {
        &self.uv_domain
    }

    /// Whether the planes have been computed (`ArePlanesComputed`).
    #[must_use]
    pub const fn are_planes_computed(&self) -> bool {
        self.planes_computed
    }

    /// Whether boundary `i` has a bounding plane (`m_bBoundaryCurvePlanar[i]`).
    #[must_use]
    pub fn is_boundary_planar(&self, i: usize) -> bool {
        self.boundary_curve_planar.get(i).copied().unwrap_or(false)
    }

    /// Whether boundary `i` is degenerate (`m_bBoundaryCurveDegenerate[i]`).
    #[must_use]
    pub fn is_boundary_degenerate(&self, i: usize) -> bool {
        self.boundary_curve_degenerate
            .get(i)
            .copied()
            .unwrap_or(false)
    }

    /// The plane of boundary `i` when it has one: base point, normal, sample points
    /// and the curve's largest distance to the plane.
    #[must_use]
    pub fn plane(&self, i: usize) -> Option<(Point3, Vec3, [Point3; PB_SAMPLE_COUNT], f64)> {
        if !self.is_boundary_planar(i) {
            return None;
        }
        Some((
            *self.base_point.get(i)?,
            *self.normal_vector.get(i)?,
            *self.sample_point.get(i)?,
            *self.plane_tolerance.get(i)?,
        ))
    }

    /// The corner on boundary `index` and its iso-parameter direction: minimum v
    /// (`0`), maximum u (`1`), maximum v (`2`), minimum u (`3`).
    pub fn iso_of(&self, index: usize) -> (SurfParamType, f64) {
        let corner = if index == 0 || index == 3 {
            self.uv_domain.min()
        } else {
            self.uv_domain.max()
        };
        if index == 0 || index == 2 {
            (SurfParamType::V, corner.y)
        } else {
            (SurfParamType::U, corner.x)
        }
    }

    /// The UV end points of boundary `index` (`GetBoundaryUVEndPoints`).
    #[must_use]
    pub fn boundary_uv_end_points(&self, index: usize) -> (Point2, Point2) {
        let (_, param) = self.iso_of(index);
        if index == 0 || index == 2 {
            (
                Point2::new(self.uv_domain.min().x, param),
                Point2::new(self.uv_domain.max().x, param),
            )
        } else {
            (
                Point2::new(param, self.uv_domain.min().y),
                Point2::new(param, self.uv_domain.max().y),
            )
        }
    }

    pub fn set_flags(&mut self, i: usize, planar: bool, degenerate: bool) {
        if let Some(p) = self.boundary_curve_planar.get_mut(i) {
            *p = planar;
        }
        if let Some(d) = self.boundary_curve_degenerate.get_mut(i) {
            *d = degenerate;
        }
    }
}

/// The kernel inputs a polar box is built under: [`crate::curve::curve::p5::CurveMemoKey`]
/// (tolerances, context, fixes), the blend net tolerance's bits and whether geometry is
/// certified.
pub type LazyPolarInputs = (crate::curve::curve::p5::CurveMemoKey, u64, bool);

/// Not upstream (T-3586): the polar boxes [`SurfaceCache::polar_box_unstored`] built, by the
/// kernel inputs they were built under and the node, as upstream keeps the box it builds
/// lazily (`SmBezierAux2d::GetPolarBox`). A caller that holds the cache shared (each face
/// pair's intersector) could not store a box, so every one of them built each node's box
/// again from the tree's root. A kept box is the box built again: each is built by the same
/// steps from the same stored boxes, tree and surfaces, and every method that can change any
/// of those takes the cache `&mut` and empties this first ([`Self::clear`]). Behind a
/// [`std::sync::Mutex`] so a cache shared between threads stays `Sync`; a copy of the cache
/// starts empty.
#[derive(Debug, Default)]
pub struct LazyPolarBoxes(
    pub std::sync::Mutex<
        Vec<(
            LazyPolarInputs,
            std::collections::BTreeMap<NodeId, PolarBox>,
        )>,
    >,
);

impl LazyPolarBoxes {
    /// Forgets every kept box (the cache is about to change).
    pub fn clear(&mut self) {
        match self.0.get_mut() {
            Ok(v) => v.clear(),
            Err(poisoned) => poisoned.into_inner().clear(),
        }
    }
}

/// The polar boxes kept under one set of kernel inputs.
pub type PolarMemoBoxes = Vec<(
    LazyPolarInputs,
    std::collections::BTreeMap<PolarMemoKey, PolarBox>,
)>;

/// Not upstream: the polar boxes of a surface's value ([`SurfaceCache`]'s
/// `compute_polar_box`, `CalculateBoundingBox` asked for the polar box alone), by the
/// kernel inputs they are built under ([`LazyPolarInputs`], as [`LazyPolarBoxes`]), the
/// domain and the basis guess. Every cache of a surface builds its nodes' boxes again from
/// the tree's root, each with its parent's box as guess, and the copies a solve takes of
/// a cache ([`SurfaceCache::map_handles`], [`SurfaceCache::clone_for_evaluation`]) start
/// with none: a split of one face by many tools built the same chains of boxes for every
/// tool, each over the whole control net. The box is a function of the surface's value,
/// the domain, the guess and those inputs, so an exact copy (an evaluation copy,
/// [`Surface::clone_exact_bounded`]) shares the memo, a [`Clone`] (the copy constructor,
/// which may fix the knot vectors up) starts an empty one and an edit through `&mut`
/// replaces it with an empty one, as the surface's continuity memo; a hit gives what a
/// fresh build gives, so no result depends on the memo or on who filled it. Only the
/// kinds whose box reads their own value alone are kept ([`polar_memo_kind`]).
#[derive(Default)]
pub struct PolarMemo(std::sync::OnceLock<std::sync::Arc<std::sync::Mutex<PolarMemoBoxes>>>);

impl core::fmt::Debug for PolarMemo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // the memo is not part of the surface's observable state
        f.write_str("PolarMemo")
    }
}

impl PolarMemo {
    /// An empty memo of its own.
    pub(crate) const fn new() -> Self {
        Self(std::sync::OnceLock::new())
    }

    /// A memo shared with this one (for an exact copy of the surface).
    pub(crate) fn share(&self) -> Self {
        let slot = std::sync::Arc::clone(self.0.get_or_init(std::sync::Arc::default));
        let shared = std::sync::OnceLock::new();
        let _ = shared.set(slot);
        Self(shared)
    }

    /// The box kept for `key` under `inputs` (only built boxes are kept: a build that
    /// gives none is done again each time).
    pub fn get(&self, inputs: &LazyPolarInputs, key: &PolarMemoKey) -> Option<PolarBox> {
        let slot = self.0.get()?;
        let kept = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        kept.iter()
            .find(|(i, _)| i == inputs)
            .and_then(|(_, boxes)| boxes.get(key))
            .copied()
    }

    /// Keeps `b`, the box built for `key` under `inputs`.
    pub fn put(&self, inputs: LazyPolarInputs, key: PolarMemoKey, b: PolarBox) {
        let slot = self.0.get_or_init(std::sync::Arc::default);
        let mut kept = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let at = if let Some(at) = kept.iter().position(|(i, _)| *i == inputs) {
            at
        } else {
            if kept.len() >= LAZY_POLAR_INPUTS {
                // (the oldest inputs' boxes go first; rebuilt from an iterator, which
                // cannot panic, where `Vec::remove` can)
                *kept = core::mem::take(&mut *kept).into_iter().skip(1).collect();
            }
            kept.push((inputs, std::collections::BTreeMap::new()));
            kept.len() - 1
        };
        if let Some((_, boxes)) = kept.get_mut(at) {
            if boxes.len() < POLAR_MEMO_BOXES {
                boxes.insert(key, b);
            }
        }
    }
}

/// What a build of a trimmed cache's base tree reads besides the surface's value: the
/// kernel inputs ([`LazyPolarInputs`], with the owner zone tolerance of the cache's
/// surface), the face that surface reaches, the cache's own settings as the build
/// finds them ([`BaseTreeScalars`]), and what the surface says of its net besides its
/// value: whether it holds a definition and whether the net is fitted. Copies that share
/// the memo can differ in those two (an evaluation copy drops the definition, an exact
/// copy keeps it), and the build reads them for the tree's
/// [`Tree::boxes_hold_pieces`]. The cache is otherwise as it was made
/// ([`SurfaceCache::base_tree_key`]).
pub type BaseTreeKey = (
    LazyPolarInputs,
    Option<object::ObjectRef>,
    BaseTreeScalarBits,
    [bool; 2],
);

/// What a build of a trimmed cache's base tree writes: the tree, the patches with their
/// construction Beziers, the node data, the continuities, the bounding planes and the
/// settings after it. Every object handle in them is the cache's surface handle, held
/// here as `()`.
#[derive(Debug)]
pub struct BaseTreeParts {
    pub tree: Tree<()>,
    pub patches: Vec<BezierPatch<()>>,
    pub auxs: Vec<BezierAux2d<()>>,
    pub u_continuities: Vec<ContinuityType>,
    pub v_continuities: Vec<ContinuityType>,
    pub bounding_planes: PatchBoundaryBoundingPlanes,
    pub scalars: BaseTreeScalars,
}

/// What a [`BaseTreeMemo`] keeps under a key.
#[derive(Debug, Clone)]
pub enum BaseTreeKept {
    /// A build under the key was seen.
    Noted,
    /// What the second build under the key made.
    Parts(std::sync::Arc<BaseTreeParts>),
}

/// One key's entry of a [`BaseTreeMemo`].
pub type BaseTreeEntry = (BaseTreeKey, BaseTreeKept);

/// Not upstream (#26359): the decomposition a trimmed cache of a surface starts from (the
/// tree `SmSurfaceCache::BuildTree` builds for a derived cache, before any face boundary
/// is implanted), kept on the surface. A face cut by many tools in turn has its trimmed
/// cache made again after each cut, since its boundary changed, and each of them built
/// this same decomposition from the surface's whole net. The decomposition is a function
/// of the surface's value and of [`BaseTreeKey`], so the memo follows the rules of the
/// surface's continuity memo, which carries it: an exact copy (an evaluation copy,
/// [`Surface::clone_exact_bounded`]) shares it, a [`Clone`] starts an empty one and an
/// edit through `&mut` replaces it with an empty one. The first build under a key is
/// only noted and the second is kept, so a surface whose cache is made once copies and
/// keeps nothing; one key is kept at a time. A hit gives what a fresh build gives, so no
/// result depends on the memo or on who filled it. Only the kinds whose value is their
/// own are kept ([`polar_memo_kind`]).
#[derive(Default)]
pub struct BaseTreeMemo(
    std::sync::OnceLock<std::sync::Arc<std::sync::Mutex<Option<BaseTreeEntry>>>>,
);

impl core::fmt::Debug for BaseTreeMemo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // the memo is not part of the surface's observable state
        f.write_str("BaseTreeMemo")
    }
}

impl BaseTreeMemo {
    /// An empty memo of its own.
    pub(crate) const fn new() -> Self {
        Self(std::sync::OnceLock::new())
    }

    /// A memo shared with this one (for an exact copy of the surface).
    pub(crate) fn share(&self) -> Self {
        let slot = std::sync::Arc::clone(self.0.get_or_init(std::sync::Arc::default));
        let shared = std::sync::OnceLock::new();
        let _ = shared.set(slot);
        Self(shared)
    }

    /// What is kept under `key`: `None` when no build under it was seen.
    pub fn get(&self, key: &BaseTreeKey) -> Option<BaseTreeKept> {
        let slot = self.0.get()?;
        let kept = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        kept.as_ref()
            .filter(|(k, _)| k == key)
            .map(|(_, kept)| kept.clone())
    }

    /// Keeps `kept` under `key`, in place of what was kept.
    pub fn put(&self, key: &BaseTreeKey, kept: BaseTreeKept) {
        let slot = self.0.get_or_init(std::sync::Arc::default);
        let mut slot_kept = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        *slot_kept = Some((*key, kept));
    }
}
