// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::face_props` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::heal::face_props::*;
pub(crate) use ::solidcore_brep1::heal::face_props::*;
pub(crate) use ::solidcore_brep3::heal::face_props::*;
use crate::methods::*;

use crate::error::heal::HealFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{brep_size_zone_tol_3d, xsect_tol_3d_from_zones, zone_tol3d};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::curve_class::p1::{
    get_connected_touches, get_winding_count, CrvDirOnFaceType, CurveClassification, TouchData,
};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::ClassObject;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p2::{CurveOnClassifyCache, FaceBrep};
use crate::topology::edge as edge_mod;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2;
use crate::topology::face::p4 as face_p4;
use crate::topology::loopuse;
use crate::topology::vertex as vertex_mod;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseStart, VertexId, VertexuseId,
};

/// `SM_ERR_NOTYET_HEAL_FACE` (`SmMessages.h`): a face with a problem the healer does
/// not support yet.
pub(crate) use crate::error::SM_ERR_NOTYET_HEAL_FACE;

/// `m_pFace->HasSeamProblem(*m_pCrvClassU, *m_pCrvClassV, crossed, missing, nearMiss,
/// FALSE, &m_bClosedU, &m_bClosedV, this)` for the callers of
/// [`FaceProps::set_props_stage2`], which hold no classification objects: the face's own
/// B-rep objects ([`crate::topology::face::p4::has_seam_problem_in_brep`]; callers that
/// have their own objects use [`FaceProps::set_props_stage2_with`]). An `UNSURE` closed
/// flag reads as `TRUE`; the returned flag is dropped, as upstream.
fn face_has_seam_problem<O: LoopObject + 'static>(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    class_u: &mut CurveClassification<O>,
    class_v: &mut CurveClassification<O>,
    props: &mut FaceProps<O>,
    cache: &mut CurveOnClassifyCache,
) -> Result<SeamProblem> {
    let (closed_u, closed_v) = (props.closed_u != Tri::False, props.closed_v != Tri::False);
    let check = crate::topology::face::p4::has_seam_problem_in_brep_cached(
        k,
        b,
        f,
        crate::topology::face::p4::HasSeamProblemOptions {
            outer_loop_only: false,
            periodic_u: Some(closed_u),
            periodic_v: Some(closed_v),
            face_props: Some(props),
        },
        cache,
    )?;
    *class_u = check.class_u;
    *class_v = check.class_v;
    Ok(SeamProblem {
        crossed: check.problem.crossed,
        missing: check.problem.missing,
        near_miss: check.problem.near_miss,
    })
}

/// [`face_has_seam_problem`] on the face's B-rep in place
/// ([`crate::topology::face::p4::has_seam_problem_in_brep_mut`]).
fn face_has_seam_problem_mut<O: LoopObject + 'static>(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    class_u: &mut CurveClassification<O>,
    class_v: &mut CurveClassification<O>,
    props: &mut FaceProps<O>,
) -> Result<SeamProblem> {
    let (closed_u, closed_v) = (props.closed_u != Tri::False, props.closed_v != Tri::False);
    let check = crate::topology::face::p4::has_seam_problem_in_brep_mut(
        k,
        b,
        f,
        crate::topology::face::p4::HasSeamProblemOptions {
            outer_loop_only: false,
            periodic_u: Some(closed_u),
            periodic_v: Some(closed_v),
            face_props: Some(props),
        },
    )?;
    *class_u = check.class_u;
    *class_v = check.class_v;
    Ok(SeamProblem {
        crossed: check.problem.crossed,
        missing: check.problem.missing,
        near_miss: check.problem.near_miss,
    })
}

/// Methods of [`FaceProps`] that need more than its own crate has.
pub trait FacePropsInBrep6<O: LoopObject + 'static>: Sized {
    fn set_props(
        &mut self,
        k: &Kernel,
        b: &Brep,
        stage: PropStage,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()>;
    fn set_props_with_query_gaps(
        &mut self,
        k: &Kernel,
        b: &mut Brep,
        stage: PropStage,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()>;
    fn set_props_with_seam(
        &mut self,
        k: &Kernel,
        b: &mut PropsBrep<'_>,
        stage: PropStage,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
        cache: &mut CurveOnClassifyCache,
    ) -> Result<()>;
    fn set_props_stage2(
        &mut self,
        k: &Kernel,
        b: &Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()>;
    #[allow(clippy::mut_mut)]
    fn set_props_stage2_mut(
        &mut self,
        k: &Kernel,
        b: &mut Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()>;
    fn set_props_stage2_with<C: FaceBrep>(
        &mut self,
        k: &Kernel,
        b: &mut C,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
        seam: &mut SeamProblemFn<'_, C, O>,
    ) -> Result<()>;
    fn set_props_stage3(
        &mut self,
        k: &Kernel,
        b: &Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()>;
    fn set_props_stage3_mut(
        &mut self,
        k: &Kernel,
        b: &mut Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()>;
    fn finish_stage3_after_copyback(
        &mut self,
        k: &Kernel,
        b: &mut Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()>;
    fn set_props_stage3_cached(
        &mut self,
        k: &Kernel,
        b: &Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
        cache: &mut CurveOnClassifyCache,
    ) -> Result<()>;
    fn set_props_stage3_inner(
        &mut self,
        k: &Kernel,
        b: &Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
        cache: &mut CurveOnClassifyCache,
    ) -> Result<()>;
}

impl<O: LoopObject + 'static> FacePropsInBrep6<O> for FaceProps<O> {
    /// `SetProps`: sets the properties through `stage`, calling [`FaceProps::set_props_gaps`],
    /// [`FaceProps::set_props_stage2`] and [`FaceProps::set_props_stage3`] as needed. The
    /// result is the status of the last stage call made.
    ///
    /// # Errors
    ///
    /// The status of the last stage call; [`SolidError::Unported`] from any of them at
    /// once.
    fn set_props(
        &mut self,
        k: &Kernel,
        b: &Brep,
        stage: PropStage,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()> {
        let mut cache = CurveOnClassifyCache::default();
        self.set_props_with_seam(
            k,
            &mut PropsBrep::Copy(b),
            stage,
            face,
            face_index,
            exe_heal_op,
            &mut cache,
        )
    }

    /// The healer's `SetProps` call on its B-rep: what the lazy face queries leave on the
    /// B-rep (the UV trim curves `HasSeamProblem` and `ClassifyLoops`' bisectors make,
    /// the tolerance growth and the gap caches) stays on `b`, as upstream's `const` face
    /// queries leave it. `SetProps_Stage2`'s seam check runs on `b` in place; stage 3
    /// still runs on a copy whose edits are copied back (the temporary deviation of
    /// `query::face::p2`), even if a query fails after invalidating a sibling's cache.
    fn set_props_with_query_gaps(
        &mut self,
        k: &Kernel,
        b: &mut Brep,
        stage: PropStage,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()> {
        let mut cache = CurveOnClassifyCache::default();
        let result = self.set_props_with_seam(
            k,
            &mut PropsBrep::InPlace(&mut *b),
            stage,
            face,
            face_index,
            exe_heal_op,
            &mut cache,
        );
        if let Err(error) = cache.apply_uv_trim_updates(b) {
            if self.prop_stage >= PropStage::Stage3A {
                self.prop_stage = PropStage::Stage2;
            }
            return Err(error);
        }
        result?;
        if stage == PropStage::Stage3 {
            self.finish_stage3_after_copyback(k, b, face, face_index, exe_heal_op)?;
        }
        Ok(())
    }

    fn set_props_with_seam(
        &mut self,
        k: &Kernel,
        b: &mut PropsBrep<'_>,
        stage: PropStage,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
        cache: &mut CurveOnClassifyCache,
    ) -> Result<()> {
        // init rtn
        let mut rtn: Result<()> = Ok(());
        let some_face = Some(face);

        // SetProps_Gaps
        if stage == PropStage::Gaps
            || (stage > PropStage::Gaps && !self.has_props(PropStage::Gaps, some_face))
        {
            rtn = self.set_props_gaps(k, b.brep(), face, face_index, exe_heal_op);
            keep_unported(&rtn)?;
        }

        // SetProps_Stage2
        if stage == PropStage::Stage2
            || (stage > PropStage::Stage2 && !self.has_props(PropStage::Stage2, some_face))
        {
            rtn = match b {
                PropsBrep::Copy(b) => self.set_props_stage2_with(
                    k,
                    b,
                    face,
                    face_index,
                    exe_heal_op,
                    &mut |k, b, f, cu, cv, p| {
                        face_has_seam_problem(k, b, f, cu, cv, p, &mut *cache)
                    },
                ),
                PropsBrep::InPlace(b) => self.set_props_stage2_with(
                    k,
                    b,
                    face,
                    face_index,
                    exe_heal_op,
                    &mut |k, b, f, cu, cv, p| face_has_seam_problem_mut(k, b, f, cu, cv, p),
                ),
            };
            keep_unported(&rtn)?;
        }

        // SetProps_Stage3
        if stage == PropStage::Stage3
            || (stage > PropStage::Stage3 && !self.has_props(PropStage::Stage3, some_face))
        {
            rtn = self.set_props_stage3_cached(k, b.brep(), face, face_index, exe_heal_op, cache);
            keep_unported(&rtn)?;
        }

        // all done
        rtn
    }

    /// `SetProps_Stage2`: sets the surface values that do not depend on edge use data
    /// (after `Fix_TolSizes`): the natural domain, the sheet flag, the closed and pole
    /// classification, the flat corners and the seam problems.
    ///
    /// # Errors
    ///
    /// `SM_ERR` ([`SolidError::Upstream`]) when `exe_heal_op` is before
    /// [`HealerOpType::FixTolsizes`]; [`SolidError::InvalidInput`] for a face without
    /// surface or face use, and for a handle type that cannot name the face's B-rep
    /// objects (`SmFace::HasSeamProblem`, see the module docs); the errors of the
    /// surface queries and the seam check.
    fn set_props_stage2(
        &mut self,
        k: &Kernel,
        b: &Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()> {
        let mut cache = CurveOnClassifyCache::default();
        self.set_props_stage2_with(
            k,
            &mut &*b,
            face,
            face_index,
            exe_heal_op,
            &mut |k, b, f, cu, cv, p| face_has_seam_problem(k, b, f, cu, cv, p, &mut cache),
        )
    }

    /// [`FaceProps::set_props_stage2`] on the face's B-rep in place: what its seam check
    /// leaves on `b` (UV trim curves, the trimmed cache's tolerance growth, gap caches)
    /// stays there, as upstream's `SetProps_Stage2` leaves it.
    ///
    /// # Errors
    ///
    /// As [`FaceProps::set_props_stage2`].
    // `C = &mut Brep`, the only `FaceBrep` over a bare Brep, so the stage takes `&mut &mut Brep`.
    #[allow(clippy::mut_mut)]
    fn set_props_stage2_mut(
        &mut self,
        k: &Kernel,
        b: &mut Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()> {
        self.set_props_stage2_with(
            k,
            &mut &mut *b,
            face,
            face_index,
            exe_heal_op,
            &mut |k, b, f, cu, cv, p| face_has_seam_problem_mut(k, b, f, cu, cv, p),
        )
    }

    /// [`FaceProps::set_props_stage2`] with `seam` as its `SmFace::HasSeamProblem` call
    /// (`m_pFace->HasSeamProblem(*m_pCrvClassU, *m_pCrvClassV, .., FALSE, &m_bClosedU,
    /// &m_bClosedV, this)`, made at [`PropStage::Stage2A`]): a caller holding the
    /// classification objects passes [`crate::topology::face::p4::has_seam_problem`].
    ///
    /// # Errors
    ///
    /// As [`FaceProps::set_props_stage2`], with `seam`'s errors for its seam call.
    fn set_props_stage2_with<C: FaceBrep>(
        &mut self,
        k: &Kernel,
        b: &mut C,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
        seam: &mut SeamProblemFn<'_, C, O>,
    ) -> Result<()> {
        // no work - already done or being done
        if self.prop_stage >= PropStage::Stage2A {
            return Ok(());
        }

        // no work - called before SmHealData::Fix_TolSizes() has run on this Brep
        if exe_heal_op < HealerOpType::FixTolsizes {
            return Err(SolidError::heal(OP_STAGE2, HealFailure::HealStepNotRun));
        }

        // extra work - get props that need to be built before these props
        // (UB-131: for a stage at or past GapsA the call returns at once, so the re-run
        // that `self.face != Some(face)` asks for never happens; upstream then reads
        // `m_pFace` unchecked below. Here a missing face is `InvalidInput`, and the
        // props keep the other face's values if the face differs.)
        if self.prop_stage < PropStage::Gaps || self.face != Some(face) {
            self.set_props_gaps(k, b.brep(), face, face_index, exe_heal_op)?;
        }

        // Init props about to be computed - also resets SM_PROPSTAGE_3 values
        self.reset(PropStage::Stage2);

        // increment PropState here - prevent infinite loops
        self.prop_stage = PropStage::Stage2A;

        // manage contained memory - CrvClass U and V
        // (the classifications were deleted by the ReSet above; the else branches are
        // upstream's dead code)
        let mut class_u = match self.crv_class_u.take() {
            None => CurveClassification::new(k),
            Some(mut c) => {
                curve_classification_reset(k, &mut c)?;
                c
            }
        };
        class_u.set_ok_to_set_tolerance(false);
        let mut class_v = match self.crv_class_v.take() {
            None => CurveClassification::new(k),
            Some(mut c) => {
                curve_classification_reset(k, &mut c)?;
                c
            }
        };
        class_v.set_ok_to_set_tolerance(false);

        // locals and queries
        let xsect_tol_3d = xsect_tol_3d_from_zones(k, self.zone_tol_3d, self.zone_tol_3d);
        let Some(m_face) = self.face else {
            return Err(null(OP_STAGE2, "no face"));
        };
        let Some(surface) = face_p2::surface(b.brep(), m_face)? else {
            return Err(null(OP_STAGE2, "face without surface"));
        };
        self.has_surface = true;
        self.natural_uv_domain = surface.natural_uv_domain_with_nurb(k)?;

        let (up_faceuse, down_faceuse) = face_p2::faceuses(b.brep(), m_face)?;
        let (Some(up_faceuse), Some(down_faceuse)) = (up_faceuse, down_faceuse) else {
            return Err(null(OP_STAGE2, "face without face uses"));
        };

        // Major Face->Surface properties that force the face to be checked for
        // problems and healing
        self.sheet = if eu1::faceuse_shell(b.brep(), up_faceuse)?
            == eu1::faceuse_shell(b.brep(), down_faceuse)?
        {
            MixedLinkType::HasProp
        } else {
            MixedLinkType::NoProp
        };

        // Closed pFace->Surface classification: m_bClosedU, m_bClosedV, m_eClosedValU,
        // m_eClosedValV
        let (closed_u, val_u) = surface.is_closed(
            k,
            &self.natural_uv_domain,
            SurfParamType::U,
            Some(xsect_tol_3d),
            true,
        )?;
        self.closed_u = Tri::from(closed_u);
        if let Some(c) = val_u {
            self.closed_val_u = c;
        }
        let (closed_v, val_v) = surface.is_closed(
            k,
            &self.natural_uv_domain,
            SurfParamType::V,
            Some(xsect_tol_3d),
            true,
        )?;
        self.closed_v = Tri::from(closed_v);
        if let Some(c) = val_v {
            self.closed_val_v = c;
        }

        // Singularity classification: m_lPoles, m_lApproxPoles, m_sPolePoints,
        // m_sPoleNormals
        // (GetSingularities has no status; its evaluation errors other than Unported are
        // ignored inside, as upstream does)
        // (the approximation tolerance is half the face's zone tolerance,
        // `SmTol::GetApproxTol3d(this)` of the face's surface: passed with the face)
        let sing = surface.get_singularities_of_face(
            k,
            face_p2::tolerance(b.brep(), m_face)?,
            true,
            true,
        )?;
        self.poles = u64::from(sing.singular);
        self.pole_points = sing.pole_points.map(|p| p.to_vec()).unwrap_or_default();
        self.pole_normals = sing.pole_normals.map(|p| p.to_vec()).unwrap_or_default();
        self.approx_poles = u64::from(sing.approx_singular);

        // Closed pFace->Surface = tori or spheres
        let closed_surf = (closed_u && closed_v)
            || (closed_v && (self.poles & SS_UMIN) != 0 && (self.poles & SS_UMAX) != 0)
            || (closed_u && (self.poles & SS_VMIN) != 0 && (self.poles & SS_VMAX) != 0);
        self.closed_surf = Tri::from(closed_surf);

        // find any poles not marked by a vertex (this can be okay if the pole is not
        // 'in' or 'on the boundary' of the face): m_lNoVertexPoles
        if self.poles == SS_NONE {
            self.poles_link = MixedLinkType::NoProp;
        } else {
            let vertices = face_vertices(b.brep(), m_face)?;
            let mut found_vertices: u64 = 0;
            let zone_tol_3d_sq = self.zone_tol_3d * self.zone_tol_3d;
            let sides = [SS_UMIN, SS_VMIN, SS_UMAX, SS_VMAX];

            // for every pole
            for (ii, &side) in sides.iter().enumerate() {
                // no work - no pole
                if (self.poles & side) == 0 {
                    continue;
                }
                let pole = at(&self.pole_points, ii, OP_STAGE2)?;

                // for every vertex
                for &v in &vertices {
                    let dist_sq = vertex_mod::point(b.brep(), v)?.distance_squared(pole);

                    // note any poles that we find marked with a vertex
                    if dist_sq < zone_tol_3d_sq {
                        found_vertices |= side;
                        break;
                    }
                }
            }

            // set the missing pole value
            self.no_vertex_poles = !found_vertices & self.poles;
            self.poles_link = if self.no_vertex_poles == SS_NONE {
                MixedLinkType::Okay
            } else {
                MixedLinkType::Prob
            };
        }

        // Find a boundary edge passing through a pole, using defining 3D geometry.
        // Endpoints already on the pole do not need splitting. Cache one crossing:
        // the repair refreshes Stage 2 after each split before consuming another.
        self.bad_crossed_pole = Tri::False;
        self.crossed_pole_edge = None;
        self.crossed_pole_parameter = 0.0;
        if self.poles_link == MixedLinkType::Prob {
            self.find_crossed_pole(k, b.brep(), m_face)?;
        }

        // Flat Corner Surface Classification: m_lBadFlatCorners (GetFlatCorners with
        // the points array and the default angle tolerance SM_EFF_ZERO_DEG)
        let flat = surface.flat_corners(k, crate::math::EFF_ZERO_DEG, true)?;
        self.bad_flat_corners = u64::from(flat.flags);
        self.flat_corner_points = flat.points.map_or_else(Vec::new, |p| p.to_vec());

        // when pFace->Surface is closed the seam classifications, touch lists and the
        // bad seam directions are set by this SmFace::HasSeamProblem call
        if self.closed_u.is_true() || self.closed_v.is_true() {
            let seam = seam(k, b, m_face, &mut class_u, &mut class_v, self);
            self.crv_class_u = Some(class_u);
            self.crv_class_v = Some(class_v);
            let seam = seam?;
            self.bad_crossed_seam_dir = seam.crossed;
            self.bad_missing_seam_dir = seam.missing;
            self.bad_near_miss_seam_dir = seam.near_miss;

            // set the boolean error flags
            self.bad_missing_seam = Tri::from(self.bad_missing_seam_dir != SurfParamType::Neither);
            self.bad_crossed_seam = Tri::from(self.bad_crossed_seam_dir != SurfParamType::Neither);
            self.bad_near_miss_seam =
                Tri::from(self.bad_near_miss_seam_dir != SurfParamType::Neither);
        } else {
            self.crv_class_u = Some(class_u);
            self.crv_class_v = Some(class_v);
        }

        // all done
        self.prop_stage = PropStage::Stage2;
        Ok(())
    }

    /// `SetProps_Stage3`: sets the loop values (after `Fix_SplitEdgesAtSeam`): the
    /// per-loop props, the closed loop count, and from `SmFace::ClassifyLoops` the
    /// containment, orientation and the loop problem counts.
    /// A failed stage remains incomplete and can be retried (upstream keeps its
    /// in-progress marker `SM_PROPSTAGE_3a`, WR-266).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `exe_heal_op` is before [`HealerOpType::FixSplitedgeAtseam`];
    /// `SM_ERR_NOTYET_HEAL_FACE` ([`SM_ERR_NOTYET_HEAL_FACE`]) for a face
    /// `ClassifyLoops` cannot classify; the errors of [`FaceProps::set_props_stage2`]
    /// and [`LoopProps::set_props`]; [`SolidError::InvalidInput`] where upstream reads
    /// outside an array; the errors of `SmFace::ClassifyLoops`.
    fn set_props_stage3(
        &mut self,
        k: &Kernel,
        b: &Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()> {
        let mut cache = CurveOnClassifyCache::default();
        self.set_props_stage3_cached(k, b, face, face_index, exe_heal_op, &mut cache)
    }

    /// [`FaceProps::set_props_stage3`] on the face's B-rep: what `ClassifyLoops`' lazy
    /// queries leave (the loop bisectors' UV trim curves, the tolerance growth and the gap
    /// caches) is copied back to `b`, as upstream's `const` face queries leave it on the
    /// B-rep (the Stage 2 props it builds first still run on a copy, as in
    /// [`FaceProps::set_props_with_query_gaps`]).
    ///
    /// # Errors
    ///
    /// As [`FaceProps::set_props_stage3`]; the copy-back's lookup errors.
    fn set_props_stage3_mut(
        &mut self,
        k: &Kernel,
        b: &mut Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()> {
        let mut cache = CurveOnClassifyCache::default();
        let result = self.set_props_stage3_cached(k, b, face, face_index, exe_heal_op, &mut cache);
        if let Err(error) = cache.apply_uv_trim_updates(b) {
            if self.prop_stage >= PropStage::Stage3A {
                self.prop_stage = PropStage::Stage2;
            }
            return Err(error);
        }
        result?;
        self.finish_stage3_after_copyback(k, b, face, face_index, exe_heal_op)
    }

    /// Reconcile Stage 3 with the tolerances actually copied onto the B-rep.
    /// A reclassification can create trims and admit further loops. Every pass
    /// commits its query edits, including on classification failure. Copy-back
    /// only grows tolerances and does not change topology or edge geometry, so
    /// a loop can enter the classified set at most once.
    fn finish_stage3_after_copyback(
        &mut self,
        k: &Kernel,
        b: &mut Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
    ) -> Result<()> {
        if self.prop_stage == PropStage::Stage3A {
            return Ok(());
        }
        let loop_count = face_p2::loops(b, face, false, None)?.len();
        // Each further rebuild admits at least one loop. Allow the initial
        // reconciliation too; never publish an unstable completed cache.
        for _ in 0..=loop_count {
            if self.refresh_cached_loop_closure(k, b, face)? {
                return Ok(());
            }
            let mut cache = CurveOnClassifyCache::default();
            let result =
                self.set_props_stage3_cached(k, b, face, face_index, exe_heal_op, &mut cache);
            if let Err(error) = cache.apply_uv_trim_updates(b) {
                self.prop_stage = PropStage::Stage2;
                return Err(error);
            }
            result?;
        }
        if self.refresh_cached_loop_closure(k, b, face)? {
            return Ok(());
        }
        self.prop_stage = PropStage::Stage2;
        Err(SolidError::heal(
            OP_STAGE3,
            HealFailure::Defect {
                why: "loop participation did not stabilize after monotone tolerance copy-back",
            },
        ))
    }

    /// [`FaceProps::set_props_stage3`] on the query state `cache`: what `ClassifyLoops`'
    /// loop bisectors leave on its snapshot stays there for the caller to keep
    /// ([`CurveOnClassifyCache::apply_uv_trim_updates`]).
    fn set_props_stage3_cached(
        &mut self,
        k: &Kernel,
        b: &Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
        cache: &mut CurveOnClassifyCache,
    ) -> Result<()> {
        let result = self.set_props_stage3_inner(k, b, face, face_index, exe_heal_op, cache);
        if result.is_err() && self.prop_stage == PropStage::Stage3A {
            // Keep diagnostics, but an unfinished stage is not a cached success.
            self.prop_stage = PropStage::Stage2;
        }
        result
    }

    fn set_props_stage3_inner(
        &mut self,
        k: &Kernel,
        b: &Brep,
        face: FaceId,
        face_index: u64,
        exe_heal_op: HealerOpType,
        cache: &mut CurveOnClassifyCache,
    ) -> Result<()> {
        // Preserve the reentrancy guard. A completed stage, in contrast,
        // may have stale closure verdicts after tolerances changed.
        if self.prop_stage == PropStage::Stage3A {
            return Ok(());
        }
        if self.refresh_cached_loop_closure(k, b, face)? {
            return Ok(());
        }

        // no work - called before SmHealData::Fix_SplitEdgesAtSeam() has run
        if exe_heal_op < HealerOpType::FixSplitedgeAtseam {
            return Err(SolidError::heal(OP_STAGE3, HealFailure::HealStepNotRun));
        }

        // extra work - get props that need to be built before these props
        if self.prop_stage < PropStage::Stage2 || self.face != Some(face) {
            self.set_props_stage2(k, b, face, face_index, exe_heal_op)?;
        }

        // Init props about to be computed - also resets any future higher stage values
        self.reset(PropStage::Stage3);

        // increment PropState here - prevent infinite loops
        self.prop_stage = PropStage::Stage3A;

        // Get Face->Loops
        let Some(m_face) = self.face else {
            return Err(null(OP_STAGE3, "no face"));
        };
        let loops = face_p2::loops(b, m_face, false, None)?;

        // for every Loop - set the loop props marked '*' upstream: SmLoopProps::SetProps
        // (the props '##' are set later from the ClassifyLoops results)
        let mut loop_props = vec![LoopProps::new(); loops.len()];
        let mut closed_loops: Vec<LoopId> = Vec::new();
        let built = self.build_loop_props(k, b, &loops, &mut loop_props, &mut closed_loops);
        self.loop_props = loop_props;
        built?;

        // closed Loop count
        self.closed_loop_cnt = closed_loops.len() as u64;

        // Call SmFace::ClassifyLoops to get loop orientations and containment for all
        // non-wire loops
        let mut scratch = CurveClassification::new(k);
        let mut classified = ClassifyLoopsOut {
            looptree: self.looptree.take(),
            ..ClassifyLoopsOut::default()
        };
        let mut target_loops = closed_loops;
        let classify_result = crate::query::face::p4::classify_loops_cached(
            k,
            b,
            m_face,
            &mut target_loops,
            &mut classified,
            &mut scratch,
            self,
            cache,
        );
        let ClassifyLoopsOut {
            classifiable,
            classify_loop_ios,
            classify_loop_io_slack,
            start_type: classify_crv_start_type,
            stop_type: classify_crv_stop_type,
            ordered_no_area_indices,
            looptree,
        } = classified;
        self.looptree = looptree;
        // WR-268: preserve the owned tree and problem classification on error, but
        // do not consume output arrays that the failed classification did not fill.
        self.not_yet_face_type = classifiable;
        classify_result?;

        // watch out for problem faces that defy ClassifyLoops
        if classifiable != HealNotYetFaceType::NoProbs {
            // remember this problem - return an error
            self.not_yet_face_type = classifiable;
            return Err(not_yet_heal_face(OP_STAGE3));
        }

        // for every Loop - set the containment, orientation and desired orientation
        // from the ClassifyLoops results
        let n = loops.len();
        let mut ii = 0usize;
        let mut jj = 0usize;
        while ii < n {
            // WireLoops were skipped when building the sClassifyLoopIO array
            while ii < n && self.loop_skipped_in_classify(ii)? {
                ii += 1;
            }
            if ii >= n {
                break;
            }

            // match SmClassifyLoopIO and m_sLoopProps indices
            let p_loop = at(&loops, ii, OP_STAGE3)?;
            let io = classify_io_at(&classify_loop_ios, &classify_loop_io_slack, jj)?;

            // guard against NULL m_pLooptreeRoot - can happen when ClassifyLoops cannot
            // process loops (a failed status is checked upstream by SE_MSG only)
            let Some(root) = self.looptree.as_ref().and_then(Looptree::root) else {
                self.not_yet_face_type = HealNotYetFaceType::NoLoopTreeRoot;
                return Err(not_yet_heal_face(OP_STAGE3));
            };
            let found = match self.looptree.as_ref() {
                Some(tree) => tree.find_item(root, Some(p_loop))?,
                None => None,
            };

            // update the TreeLoop objects - store LoopProps, remove old pClassifyLoopIO
            // refs (owned by the classify records)
            if let (Some(found), Some(tree)) = (found, self.looptree.as_mut()) {
                let item = tree.item_mut(found.item)?;
                if item.loop_ == Some(p_loop) {
                    item.loop_props = Some(ii);
                    item.classify_loop_io = None;
                } else if item.partner_loop == Some(p_loop) {
                    item.partner_loop_props = Some(ii);
                    item.partner_classify_loop_io = None;
                }
            }

            // move ClassifyLoops results to m_sLoopProps (yuk!)
            let lp = self
                .loop_props
                .get_mut(ii)
                .ok_or_else(|| null(OP_STAGE3, "loop props out of range"))?;
            lp.containment = io.containment;
            lp.loop_orient = io.orient;
            lp.area_loop = io.area_loop;

            // Set DesiredLoop Orientations
            lp.desired_loop_orient = if lp.loopuse_type == LoopuseType::Unknown {
                OrientType::Unknown
            } else {
                match lp.containment {
                    ContainmentType::OuterLoop | ContainmentType::NestedLoopEven => {
                        OrientType::Same
                    }
                    ContainmentType::InnerLoop | ContainmentType::NestedLoopOdd => {
                        OrientType::Opposite
                    }
                    // SM_OT_UPPERDOMAIN
                    ContainmentType::BotLoop => OrientType::Same,
                    // SM_OT_LOWERDOMAIN
                    ContainmentType::TopLoop => OrientType::Opposite,
                    _ => OrientType::Unknown,
                }
            };

            // remember okay/problem orientations
            lp.good_orient = Tri::from(lp.loop_orient == lp.desired_loop_orient);

            ii += 1;
            jj += 1;
        }

        // iter all the loops again (tree items are initialized) counting loop
        // properties and problems
        let mut ii = 0usize;
        let mut cnt = 0usize;
        while ii < n {
            // Skip WireLoops - they have no associated sClassifyLoopIO entry
            while ii < n && self.loop_wire(ii)? {
                ii += 1;
            }
            if ii >= n {
                if cnt == 0 {
                    // All ProblemLoop counts are zero - no non-wire loops
                    self.outer_loop_cnt = 0;
                    self.bad_orient_loop_cnt = 0;
                    self.bad_no_area_loop_cnt = 0;
                    self.bad_nested_loop_cnt = 0;
                    self.bad_closed_3d_loop_cnt = 0;
                    self.bad_closed_ptr_loop_cnt = 0;
                }
                break;
            }

            // find the Loop's LooptreeItem
            let lp = at(&self.loop_props, ii, OP_STAGE3)?;
            let p_loop = lp.loop_;
            let Some(tree) = self.looptree.as_ref() else {
                return Err(null(OP_STAGE3, "no loop tree"));
            };
            let Some(root) = tree.root() else {
                return Err(null(OP_STAGE3, "no loop tree"));
            };
            let tree_item = match tree.find_item(root, p_loop)? {
                Some(f) => Some(*tree.item(f.item)?),
                None => None,
            };

            // 1. count the OuterLoops - NoArea_Loop pairs count as well
            if cnt == 0 {
                self.outer_loop_cnt = 0;
            }
            if lp.containment == ContainmentType::OuterLoop
                || tree_item.is_some_and(|item| item.loop_ == p_loop && item.is_no_area_pair())
            {
                self.outer_loop_cnt = self.outer_loop_cnt.wrapping_add(1);
            }

            // 2. count the problem orientations
            if cnt == 0 {
                self.bad_orient_loop_cnt = 0;
            }
            if lp.good_orient == Tri::False {
                self.bad_orient_loop_cnt = self.bad_orient_loop_cnt.wrapping_add(1);
            }

            // 3. count the NoArea_Loops
            if cnt == 0 {
                self.bad_no_area_loop_cnt = 0;
            }
            if lp.containment == ContainmentType::BotLoop
                || lp.containment == ContainmentType::TopLoop
            {
                self.bad_no_area_loop_cnt = self.bad_no_area_loop_cnt.wrapping_add(1);
            }

            // 4. count the problem nested Loops
            if cnt == 0 {
                self.bad_nested_loop_cnt = 0;
            }
            if lp.containment == ContainmentType::NestedLoopEven
                || lp.containment == ContainmentType::NestedLoopOdd
            {
                self.bad_nested_loop_cnt = self.bad_nested_loop_cnt.wrapping_add(1);
            }

            // 5. count the problem closed loops
            if cnt == 0 {
                self.bad_closed_3d_loop_cnt = 0;
                self.bad_closed_ptr_loop_cnt = 0;
            }
            if lp.good_closed == Tri::False {
                if lp.closed_3d == Tri::False {
                    self.bad_closed_3d_loop_cnt = self.bad_closed_3d_loop_cnt.wrapping_add(1);
                } else {
                    self.bad_closed_ptr_loop_cnt = self.bad_closed_ptr_loop_cnt.wrapping_add(1);
                }
            }

            ii += 1;
            cnt += 1;
        }

        // 5. m_bBadOuterLoopOrder from m_lOuterLoopCnt and Loop orientations
        let first_containment = self.loop_props.first().map(|p| p.containment);
        self.bad_outer_loop_order = Tri::from(
            self.outer_loop_cnt == 1
                && first_containment != Some(ContainmentType::OuterLoop)
                && first_containment != Some(ContainmentType::BotLoop),
        );

        // 6. m_lBadMissingPoles: the pole of a side that has no vertex, is on a closed
        // surface and is contained in the lowest no-area loop
        // (upstream indexes `sClassifyLoopIOs[sOrderedNoAreaIndices[0]]` only after the
        // short-circuiting tests of each side, so the lookup is lazy here as well)
        let pole_in = |side: u64,
                       type_: CrvDirOnFaceType,
                       closed: Tri,
                       want: ContainmentType|
         -> Result<u64> {
            if type_ == CrvDirOnFaceType::PoleNoVertex
                && (self.no_vertex_poles & side) != 0
                && closed.is_true()
            {
                let lowest = match ordered_no_area_indices.first() {
                    Some(&i) => Some(
                        classify_io_at(&classify_loop_ios, &classify_loop_io_slack, i)?.containment,
                    ),
                    None => None,
                };
                if lowest == Some(want) {
                    return Ok(side);
                }
            }
            Ok(SS_NONE)
        };
        let mut missing = SS_NONE;
        // UMIN missing pole
        missing |= pole_in(
            SS_UMIN,
            classify_crv_start_type,
            self.closed_u,
            ContainmentType::TopLoop,
        )?;
        // VMIN missing pole
        missing |= pole_in(
            SS_VMIN,
            classify_crv_stop_type,
            self.closed_v,
            ContainmentType::BotLoop,
        )?;
        // UMAX missing pole
        missing |= pole_in(
            SS_UMAX,
            classify_crv_stop_type,
            self.closed_u,
            ContainmentType::TopLoop,
        )?;
        // VMAX missing pole
        missing |= pole_in(
            SS_VMAX,
            classify_crv_stop_type,
            self.closed_v,
            ContainmentType::BotLoop,
        )?;
        self.bad_missing_poles = missing;

        // 7. m_bBadUnpairedNoArea_Loop from m_lBadMissingPoles bit array
        let start_extra = u64::from(
            (self.bad_missing_poles & (SS_UMIN | SS_VMIN)) != 0
                && classify_crv_start_type == CrvDirOnFaceType::PoleNoVertex,
        );
        let stop_extra = u64::from(
            (self.bad_missing_poles & (SS_UMAX | SS_VMAX)) != 0
                && classify_crv_stop_type == CrvDirOnFaceType::PoleNoVertex,
        );
        let total = start_extra
            .wrapping_add(ordered_no_area_indices.len() as u64)
            .wrapping_add(stop_extra);
        self.bad_unpaired_no_area_loop = Tri::from(total % 2 == 1);

        // The aggregate reads Stage 3 counters only after the stage is complete.
        self.prop_stage = PropStage::Stage3;
        self.bad_loop_problems = Tri::from(self.has_problems(4));
        Ok(())
    }
}
