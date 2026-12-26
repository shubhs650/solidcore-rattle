// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_solver::p5::*;
pub(crate) use ::solidcore_blend2::blend::fillet_solver::p5::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::p1::{FilletSolver, FilletSolverOps};
use crate::blend::fillet_classification::{FilletClassObject, LegacyClassificationObjects};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilletBrep, FilletCornerId, FilletCornerType, FilletGeomId, FilletGeomType,
};
use crate::blend::fillet_geom::p3::SplitCorners;
#[cfg(feature = "test-support")]
use crate::curve::curve::p2::OwnerChange;
use crate::error::{ignored, EntityRef, Result, SolidError};
#[cfg(feature = "test-support")]
use crate::geom::object::ObjectRef;
use crate::intersect::curve_class::p1::{CurveClassification, IntervalPosition};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::query::face::p2::{curve_on_classify, CurveOnClassifyObjects};
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::topology::{edge, edgeuse::p1 as eu, edgeuse::p2, Brep, EdgeId, EdgeuseId};

#[path = "p5/rails_fit.rs"]
pub mod rails_fit;
#[cfg(feature = "test-support")]
pub(crate) use rails_fit::PassedCrossing;
pub(crate) use rails_fit::{
    edge_bounds_material, edge_bounds_material_linked, inside_material, is_concave_edge,
    is_knife_edge, RailsFit,
};

/// Actual identity and classification services, borrowed only during each classification.
pub trait RailClassificationContext {
    /// Actual retained rail curve identity.
    fn rail_curve(&self, rail: EdgeId) -> FilletClassObject;
    /// Actual retained mate UV identity, when present.
    fn rail_mate_uv_curve(&self, pseudo: &Brep, mate: EdgeuseId) -> Option<FilletClassObject>;
    /// Classify the attached record using the two actual topology domains.
    ///
    /// # Errors
    /// Classifier errors, retaining all partial record writes.
    fn classify(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        pseudo: &Brep,
        face: crate::topology::FaceId,
        class: &mut CurveClassification<FilletClassObject>,
    ) -> Result<()>;
    /// Not the fork's (owner 2026-12-06: overflow builds): whether a concave blend whose rail
    /// runs off its face across convex rims is trimmed by the planar walls beyond them
    /// ([`RailsFit::concave_overflow_trim`]) instead of refused as a concave
    /// overflow. The live session's says what its caller set
    /// (`FilletSession::set_concave_overflow_trim`); on everywhere else.
    fn trims_concave_overflow(&self) -> bool {
        true
    }
    /// The planar cliff closing this rim at the blend's joined endpoint.
    fn continued_cliff(
        &self,
        _vertex: crate::topology::VertexId,
        _rim: EdgeId,
    ) -> Option<crate::topology::FaceId> {
        None
    }

    /// Actual corner kind.
    ///
    /// # Errors
    /// An unresolved corner.
    fn corner_type(&self, corner: FilletCornerId) -> Result<FilletCornerType>;
    /// Whether the corner is one closed blend meeting itself (the fork's `IsClosedJoin()`,
    /// 543d25a, or a closed Turn, #2349: [`FilletCorner::meets_itself`]), and
    /// `IsEndOnEndFace()` (the fork's 53c47b8; WR-697). The default, for a context without
    /// blend corners: neither, and an end on its end face exactly at an Nx1 corner.
    ///
    /// [`FilletCorner::meets_itself`]: crate::blend::fillet_corner::p3::FilletCorner::meets_itself
    ///
    /// # Errors
    /// An unresolved corner.
    fn corner_blend_tests(&self, corner: FilletCornerId) -> Result<(bool, bool)> {
        Ok((false, self.corner_type(corner)? == FilletCornerType::NByOne))
    }
    /// `GetFilletExecutive()->GetFilletCornerOfVertex(vertex)` of the fork's
    /// `EndSectionsFitTheirFaces` (tangency-labs/smlib `a307480`): the corner of a
    /// target vertex.
    ///
    /// # Errors
    /// [`SolidError::Unported`] for a context without an executive.
    fn corner_of_vertex(
        &self,
        vertex: crate::topology::VertexId,
    ) -> Result<Option<FilletCornerId>> {
        let _ = vertex;
        Err(SolidError::unported(
            "SmFilletExecutive::GetFilletCornerOfVertex (fork EndSectionsFitTheirFaces)",
            "blend.fillet_executive_p3",
        ))
    }
    /// `SmFace::CurveOnClassify(TRUE, SmCurveClassification(curve, interval, uv, tol),
    /// TRUE)` of a curve in no body (the fork's end section, tangency-labs/smlib
    /// `a307480`) against target face `face`: its intervals.
    ///
    /// # Errors
    /// [`SolidError::Unported`] for a context without live bodies; the classifier's.
    #[allow(clippy::too_many_arguments)]
    fn classify_free_curve(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        pseudo: &Brep,
        face: crate::topology::FaceId,
        curve: &crate::curve::curve::Curve,
        interval: crate::geom::extent1d::Extent1d,
        uv_curve: Option<&crate::curve::curve::Curve>,
        zone_tol_3d: f64,
    ) -> Result<Vec<crate::intersect::curve_class::p1::CurveInterval<FilletClassObject>>> {
        let _ = (
            k,
            target,
            pseudo,
            face,
            curve,
            interval,
            uv_curve,
            zone_tol_3d,
        );
        Err(SolidError::unported(
            "SmFace::CurveOnClassify of a free curve (fork EndSectionsFitTheirFaces)",
            "blend.fillet_executive_p3",
        ))
    }
    /// The executive's corner table (`m_vFilletCorners`), which the rollover
    /// recovery's `CalcRailIntEdgeuse` reads.
    fn corners(&self) -> CornerLookup<'_>;
    /// Run `f` on the executive's corners as `ProcessRollOver` reaches them (the
    /// corner type, `CalcRailIntEdgeuse`'s table, and `TopologySplit`'s
    /// `GetFilletCornerOfVertex` and `AddFilletVertex`). The default is this
    /// context's [`Self::corner_type`] and [`Self::corners`] without a vertex-corner
    /// map (a caller without an executive).
    ///
    /// # Errors
    /// Those of `f`.
    fn with_split_corners(
        &mut self,
        f: &mut dyn FnMut(&mut dyn SplitCorners) -> Result<()>,
    ) -> Result<()>
    where
        Self: Sized,
    {
        f(&mut ContextCorners(&*self))
    }
}

/// A [`RailClassificationContext`]'s corner type and table as [`SplitCorners`]: no
/// vertex has a corner (`GetFilletCornerOfVertex` is `NULL`).
pub struct ContextCorners<'c, C>(&'c C);

impl<C: RailClassificationContext> SplitCorners for ContextCorners<'_, C> {
    fn corner_of_vertex(&self, _vertex: crate::topology::VertexId) -> Option<FilletCornerId> {
        None
    }
    fn lookup(&self) -> CornerLookup<'_> {
        self.0.corners()
    }
    fn corner_mut(
        &mut self,
        _id: FilletCornerId,
    ) -> Result<&mut crate::blend::fillet_corner::p3::FilletCorner> {
        Err(SolidError::blend_null_defect(
            OP,
            "a split asked this context for a corner to change: the context maps no vertex to \
             a corner (`corner_of_vertex` is always `None`), and a split changes only the \
             corner of the vertex it ends on",
        ))
    }
    fn corner_type(&self, id: FilletCornerId) -> Result<FilletCornerType> {
        self.0.corner_type(id)
    }
    fn meets_itself(&self, id: FilletCornerId) -> Result<bool> {
        Ok(self.0.corner_blend_tests(id)?.0)
    }
}

pub struct LegacyRolloverContext<'a, T>(pub &'a T);
impl<T: RolloverObjects> RailClassificationContext for LegacyRolloverContext<'_, T> {
    fn rail_curve(&self, rail: EdgeId) -> FilletClassObject {
        FilletClassObject::Legacy(self.0.rail_curve(rail))
    }
    fn rail_mate_uv_curve(&self, _: &Brep, mate: EdgeuseId) -> Option<FilletClassObject> {
        self.0
            .rail_mate_uv_curve(mate)
            .map(FilletClassObject::Legacy)
    }
    fn classify(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        _: &Brep,
        face: crate::topology::FaceId,
        class: &mut CurveClassification<FilletClassObject>,
    ) -> Result<()> {
        curve_on_classify(
            k,
            target,
            face,
            &LegacyClassificationObjects(self.0),
            true,
            class,
            true,
            false,
            true,
        )?;
        Ok(())
    }
    fn corner_type(&self, corner: FilletCornerId) -> Result<FilletCornerType> {
        self.0.corner_type(corner)
    }
    /// The legacy entry points hold no executive: an empty corner table.
    fn corners(&self) -> CornerLookup<'_> {
        CornerLookup::default()
    }
}

pub(crate) use super::p1::RailOwnership as RolloverOwnership;
