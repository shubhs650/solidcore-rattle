// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p6::*;

use std::sync::{Arc, Mutex, OnceLock};

use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p5::CurveMemoKey;
use crate::curve::line::Line;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    PreferredSolution, SolutionPairType, SolutionRequested, SolverOperation,
};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::solution_array::{
    Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::are_same;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest as CurveBoxRequest;
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use super::p2::TangencyType;
use super::p4::NoObject;
use super::p5::DropPointOptions;
use crate::surface::surface_cache::p1::{BaseTreeMemo, PolarMemo};

/// The memo of a surface's [`SurfaceContinuities`] (not upstream): computed on first use
/// through `&self` and kept with the kernel inputs it was computed under
/// ([`CurveMemoKey::of_kernel`]). The arrays are a function of the surface's value, so an
/// exact copy (an evaluation copy, [`Surface::clone_exact_bounded`]) shares the memo, a
/// [`Clone`] (the copy constructor, which may fix the knot vectors up) starts an empty
/// one, and an edit through `&mut` replaces it with an empty one. A hit gives what a
/// fresh computation gives, so no result depends on the memo or on who filled it. It also
/// carries the surface's [`PolarMemo`] and [`BaseTreeMemo`], which follow the same rules.
#[derive(Default)]
pub struct ContinuityMemo(
    OnceLock<Arc<Mutex<Option<ContinuityMemoEntry>>>>,
    PolarMemo,
    BaseTreeMemo,
    ClosedMemo,
    SphereSpanMemo,
);

/// What [`base_is_closed`](super::p7::base_is_closed) is asked: the kernel inputs
/// ([`CurveMemoKey::of_kernel`]), the domain's bits, the direction, the tolerance's bits and
/// whether the continuity is wanted.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClosedMemoKey {
    pub kernel: CurveMemoKey,
    pub domain: [u64; 4],
    pub param: SurfParamType,
    pub tol: Option<u64>,
    pub want_continuity: bool,
}

/// Not upstream: the answers of [`base_is_closed`](super::p7::base_is_closed) for a
/// surface's value. A boolean's imprint asks whether a face's surface is closed for every
/// vertex it sectors and every loop it redistributes (`is_on_seam`), each time evaluating
/// the surface at its domain's ends: a cylinder drilled through a plate was asked hundreds
/// of times the same question. The answer is a function of the surface's value, the kernel
/// inputs and the question, so the memo follows the rules of the surface's continuity
/// memo: an exact copy shares it, a [`Clone`] starts an empty one and an edit through
/// `&mut` replaces it with an empty one, and a hit gives what a fresh computation gives.
/// Only the kinds whose closure reads their own value alone are kept
/// ([`closed_memo_key`]).
#[derive(Default)]
pub struct ClosedMemo(OnceLock<Arc<Mutex<ClosedAnswers>>>);

/// The answers one [`ClosedMemo`] keeps, oldest first.
pub type ClosedAnswers = Vec<(ClosedMemoKey, ClosedAnswer)>;

impl core::fmt::Debug for ClosedMemo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // the memo is not part of the surface's observable state
        f.write_str("ClosedMemo")
    }
}

impl ClosedMemo {
    /// An empty memo of its own.
    pub(crate) const fn new() -> Self {
        Self(OnceLock::new())
    }

    /// A memo shared with this one (for an exact copy of the surface).
    pub(crate) fn share(&self) -> Self {
        let slot = Arc::clone(self.0.get_or_init(Arc::default));
        let shared = OnceLock::new();
        let _ = shared.set(slot);
        Self(shared)
    }

    /// Whether it keeps no answer.
    #[cfg(feature = "test-support")]
    pub fn is_empty(&self) -> bool {
        self.0.get().is_none_or(|slot| {
            slot.lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .is_empty()
        })
    }

    /// The answer kept for `key`.
    pub fn get(&self, key: &ClosedMemoKey) -> Option<ClosedAnswer> {
        let slot = self.0.get()?;
        let kept = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        kept.iter().find(|(k, _)| k == key).map(|(_, a)| *a)
    }

    /// Keeps `answer`, the answer to `key`.
    pub fn put(&self, key: ClosedMemoKey, answer: ClosedAnswer) {
        let slot = self.0.get_or_init(Arc::default);
        let mut kept = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if kept.iter().any(|(k, _)| *k == key) {
            return;
        }
        if kept.len() >= CLOSED_MEMO_ANSWERS {
            // (the oldest answer goes first; rebuilt from an iterator, which cannot panic,
            // where `Vec::remove` can)
            *kept = core::mem::take(&mut *kept).into_iter().skip(1).collect();
        }
        kept.push((key, answer));
    }
}

/// One memoised computation: its key and its arrays.
#[derive(Debug)]
pub struct ContinuityMemoEntry {
    key: CurveMemoKey,
    continuities: Arc<SurfaceContinuities>,
}

impl core::fmt::Debug for ContinuityMemo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // the memo is not part of the surface's observable state
        f.write_str("ContinuityMemo")
    }
}

impl ContinuityMemo {
    /// An empty memo of its own.
    pub const fn new() -> Self {
        Self(
            OnceLock::new(),
            PolarMemo::new(),
            BaseTreeMemo::new(),
            ClosedMemo::new(),
            SphereSpanMemo::new(),
        )
    }

    /// A memo shared with this one (for an exact copy of the surface).
    pub fn share(&self) -> Self {
        let slot = Arc::clone(self.0.get_or_init(Arc::default));
        let shared = OnceLock::new();
        let _ = shared.set(slot);
        Self(
            shared,
            self.1.share(),
            self.2.share(),
            self.3.share(),
            self.4.share(),
        )
    }

    /// The surface's closure memo ([`ClosedMemo`]), shared, started afresh and replaced
    /// with this one.
    pub const fn closed(&self) -> &ClosedMemo {
        &self.3
    }

    /// The surface's sphere span memo ([`SphereSpanMemo`]), shared, started afresh and
    /// replaced with this one.
    pub const fn sphere_spans(&self) -> &SphereSpanMemo {
        &self.4
    }

    /// The surface's polar box memo, shared, started afresh and replaced with this one.
    pub const fn polar(&self) -> &PolarMemo {
        &self.1
    }

    /// The surface's base tree memo, shared, started afresh and replaced with this one.
    pub const fn base_tree(&self) -> &BaseTreeMemo {
        &self.2
    }

    pub fn get(&self, key: &CurveMemoKey) -> Option<Arc<SurfaceContinuities>> {
        let slot = self.0.get()?;
        let entry = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        entry
            .as_ref()
            .filter(|e| e.key == *key)
            .map(|e| Arc::clone(&e.continuities))
    }

    pub fn put(&self, key: &CurveMemoKey, continuities: &Arc<SurfaceContinuities>) {
        let slot = self.0.get_or_init(Arc::default);
        let mut entry = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        *entry = Some(ContinuityMemoEntry {
            key: *key,
            continuities: Arc::clone(continuities),
        });
    }
}
