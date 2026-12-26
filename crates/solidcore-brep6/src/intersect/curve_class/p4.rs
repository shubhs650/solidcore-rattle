// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::intersect::curve_class::p4::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p4::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p4::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p4::*;
pub(crate) use ::solidcore_brep2::intersect::curve_class::p4::*;
pub(crate) use ::solidcore_brep3::intersect::curve_class::p4::*;
use crate::methods::*;

use super::p1::{missing_defect, EVAL_1ST};
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::{Extent2d, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::global_solver::SolverOperation;
use crate::geom::periodic_extent1d::PeriodicExtent1d;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{
    are_same, eff_zero, is_degenerate_vec3, scaled_zero2, scaled_zero_of_curve,
    xsect_tol_3d_from_zones, zone_tol_3d, SmallTopoType, ANG_TOL_DEG,
};
use crate::heal::face_props::{FaceProps, HealerOpType, LoopObject, PropStage, Tri, UNDEF_ULONG};
use crate::intersect::curve_class::p1::{
    get_connected_touches, remove_non_crossings, CrvDirOnFaceType, CurveClassification, TouchData,
};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::curve_class::p3::curve_is_degenerate;
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p1::{map_to_2d, map_to_2d_dir};
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::Surface;
use crate::topology::edge as topo_edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as topo_eu3;
use crate::topology::face::p2 as face_p2;
use crate::topology::loopuse;
use crate::topology::vertex as topo_vertex;
use crate::topology::vertexuse as topo_vertexuse;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexuseId};
use crate::error::intersect::IntersectFailure;

/// `SmFaceProps::SetProps_Stage2(face, faceIndex, SM_HO_ALL)` (unit `heal.face_props`) on
/// the face of `face`, its status ignored as upstream; a `NULL` face (dereferenced upstream,
/// UB-131) and a face handle `geometry` does not resolve are errors.
fn set_props_stage_2<O: LoopObject + 'static, G: ClassGeometry<O>>(
    k: &Kernel,
    geometry: &G,
    props: &mut FaceProps<O>,
    face: Option<O>,
    face_index: u64,
) -> Result<()> {
    let face =
        face.ok_or_else(|| SolidError::invalid_input(OP_CROSS, "loop without a face (UB-131)"))?;
    let (b, f) = face_id(geometry, face, OP_CROSS)?;
    // an `InvalidInput` of `FaceProps` is an upstream null dereference (UB-131 for the
    // face pointer `SetProps_Gaps` left unset): it propagates instead of being ignored
    match props.set_props_stage2(k, b, f, face_index, HealerOpType::All) {
        Err(e @ (SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. })) => Err(e),
        r => ignore_status(r),
    }
}

/// [`set_props_stage_2`] on the face's B-rep in place
/// ([`FaceProps::set_props_stage2_mut`]).
fn set_props_stage_2_mut<O: LoopObject + 'static, G: ClassGeometryMut<O>>(
    k: &Kernel,
    geometry: &mut G,
    props: &mut FaceProps<O>,
    face: Option<O>,
    face_index: u64,
) -> Result<()> {
    let face =
        face.ok_or_else(|| SolidError::invalid_input(OP_CROSS, "loop without a face (UB-131)"))?;
    let Some((b, EntityRef::Face(f))) = geometry.topology_entity_mut(face) else {
        return Err(SolidError::invalid_input(
            OP_CROSS,
            "unresolved mutable face",
        ));
    };
    match props.set_props_stage2_mut(k, b, f, face_index, HealerOpType::All) {
        Err(e @ (SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. })) => Err(e),
        r => ignore_status(r),
    }
}

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInBrep6Part3<O: ClassObject + 'static>: Sized {
    fn get_loop_touches<G: ClassGeometry<O>>(
        &self,
        k: &Kernel,
        geometry: &G,
        loops: &[O],
        face_props: Option<&mut FaceProps<O>>,
    ) -> Result<Vec<TouchData<O>>>
    where
        O: LoopObject + 'static,;
    fn get_loop_touches_mut<G: ClassGeometryMut<O>>(
        &self,
        k: &Kernel,
        geometry: &mut G,
        loops: &[O],
        face_props: Option<&mut FaceProps<O>>,
    ) -> Result<Vec<TouchData<O>>>
    where
        O: LoopObject + 'static,;
    fn loop_touches_with_props<G: ClassGeometry<O>>(
        &self,
        k: &Kernel,
        geometry: &G,
        loops: &[O],
        props: &mut FaceProps<O>,
    ) -> Result<(Vec<TouchData<O>>, Option<SolidError>)>
    where
        O: LoopObject + 'static,;
    fn loop_touches_with_props_mut<G: ClassGeometryMut<O>>(
        &self,
        k: &Kernel,
        geometry: &mut G,
        loops: &[O],
        props: &mut FaceProps<O>,
    ) -> Result<(Vec<TouchData<O>>, Option<SolidError>)>
    where
        O: LoopObject + 'static,;
    fn get_loop_crossings<G: ClassGeometry<O>>(
        &self,
        k: &Kernel,
        geometry: &G,
        loops: &[O],
        face_props: Option<&mut FaceProps<O>>,
    ) -> Result<LoopCrossings<O>>
    where
        O: LoopObject + 'static,;
    fn get_loop_crossings_mut<G: ClassGeometryMut<O>>(
        &self,
        k: &Kernel,
        geometry: &mut G,
        loops: &[O],
        face_props: Option<&mut FaceProps<O>>,
    ) -> Result<LoopCrossings<O>>
    where
        O: LoopObject + 'static,;
}

impl<O: ClassObject + 'static> CurveClassificationInBrep6Part3<O> for CurveClassification<O> {
    /// The ordered encounters of the classification curve with `loops`
    /// (`GetLoopTouches`): one arrive/depart pair per point classification on a loop,
    /// tangent, coincident, vertex-loop, pole and seam encounters included. A closed
    /// curve's two seam ends stay distinct records at their own parameters; an end on a
    /// seam side no edge use bounds is [`CrvDirOnFaceType::SeamNoEdgeuse`]. Which
    /// encounters are crossings is the consumer's decision
    /// ([`CurveClassification::get_loop_crossings`]).
    ///
    /// `face_props` are the face's properties when already at stage 2
    /// ([`PropStage::Stage2A`] or later); otherwise `SetProps_Stage2` computes them (into
    /// `face_props` when given).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a face without surface or a classification without
    /// curve (upstream dereferences them before its `NULL` checks, UB-124), a loop without
    /// face when stage 2 is computed (UB-131) and a topology handle `geometry` does not
    /// resolve, a null pointer `SmEdgeuse::EvaluateBinormal` dereferences, and those of
    /// `SetProps_Stage2` and [`CurveClassification::point_classifies_connected_to`]; the
    /// status of `EvaluateBinormal` itself is ignored as upstream; `SM_ERR` and the
    /// evaluation and projection errors of the seam-side classification of the ends.
    fn get_loop_touches<G: ClassGeometry<O>>(
        &self,
        k: &Kernel,
        geometry: &G,
        loops: &[O],
        face_props: Option<&mut FaceProps<O>>,
    ) -> Result<Vec<TouchData<O>>>
    where
        O: LoopObject + 'static,
    {
        let mut local_props = FaceProps::<O>::new();
        let props: &mut FaceProps<O> = match face_props {
            Some(p) => p,
            None => &mut local_props,
        };
        match self.loop_touches_with_props(k, geometry, loops, props)? {
            (_, Some(e)) => Err(e),
            (raw, None) => Ok(raw),
        }
    }

    /// [`CurveClassification::get_loop_touches`] over mutable classification objects:
    /// the `SetProps_Stage2` it may run edits the face's B-rep in place
    /// ([`FaceProps::set_props_stage2_mut`] on the B-rep of the first loop's face).
    ///
    /// # Errors
    ///
    /// As [`CurveClassification::get_loop_touches`]; [`SolidError::InvalidInput`] for a
    /// face handle `geometry` cannot resolve mutably when stage 2 is computed.
    fn get_loop_touches_mut<G: ClassGeometryMut<O>>(
        &self,
        k: &Kernel,
        geometry: &mut G,
        loops: &[O],
        face_props: Option<&mut FaceProps<O>>,
    ) -> Result<Vec<TouchData<O>>>
    where
        O: LoopObject + 'static,
    {
        let mut local_props = FaceProps::<O>::new();
        let props: &mut FaceProps<O> = match face_props {
            Some(p) => p,
            None => &mut local_props,
        };
        match self.loop_touches_with_props_mut(k, geometry, loops, props)? {
            (_, Some(e)) => Err(e),
            (raw, None) => Ok(raw),
        }
    }

    /// `GetLoopTouches` on the caller's face props.
    fn loop_touches_with_props<G: ClassGeometry<O>>(
        &self,
        k: &Kernel,
        geometry: &G,
        loops: &[O],
        props: &mut FaceProps<O>,
    ) -> Result<(Vec<TouchData<O>>, Option<SolidError>)>
    where
        O: LoopObject + 'static,
    {
        // no work - no TgtLoops
        let Some(&loop0) = loops.first() else {
            return Ok((Vec::new(), None));
        };

        // must have Face SM_PROPSTAGE_2 Props - when pOptFaceProps is not given
        if props.prop_stage < PropStage::Stage2A {
            let face = loop_face(geometry, loop0)?;
            let face_index = if props.face_index == UNDEF_ULONG {
                0
            } else {
                props.face_index
            };
            set_props_stage_2(k, geometry, props, face, face_index)?;
        }
        self.loop_touches_at_stage_2(k, geometry, loops, props, loop0)
    }

    /// [`Self::loop_touches_with_props`] with `SetProps_Stage2` editing the B-rep in place.
    fn loop_touches_with_props_mut<G: ClassGeometryMut<O>>(
        &self,
        k: &Kernel,
        geometry: &mut G,
        loops: &[O],
        props: &mut FaceProps<O>,
    ) -> Result<(Vec<TouchData<O>>, Option<SolidError>)>
    where
        O: LoopObject + 'static,
    {
        // no work - no TgtLoops
        let Some(&loop0) = loops.first() else {
            return Ok((Vec::new(), None));
        };

        // must have Face SM_PROPSTAGE_2 Props - when pOptFaceProps is not given
        if props.prop_stage < PropStage::Stage2A {
            let face = loop_face(&*geometry, loop0)?;
            let face_index = if props.face_index == UNDEF_ULONG {
                0
            } else {
                props.face_index
            };
            set_props_stage_2_mut(k, geometry, props, face, face_index)?;
        }
        self.loop_touches_at_stage_2(k, &*geometry, loops, props, loop0)
    }

    /// The number of times the classification curve crosses each of `loops` in UV space
    /// (`GetLoopCrossings`), from the encounters of
    /// [`CurveClassification::get_loop_touches`] (returned whole as the raw touches): a
    /// closed curve's last arrival and first departure are joined into one encounter
    /// (with a coincident run continuing through that join), then a copy is filtered to
    /// transverse crossings ([`remove_non_crossings`]). An open curve ending on a seam is
    /// not joined (upstream only warns that its count may be unreliable).
    ///
    /// `face_props` are the face's properties when already at stage 2
    /// ([`PropStage::Stage2A`] or later); otherwise `SetProps_Stage2` computes them (into
    /// `face_props` when given).
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::get_loop_touches`]; an
    /// [`IntersectFailure::TouchesUnpaired`] for a closed curve whose seam end pair is
    /// incomplete (`AERN`); those of
    /// [`remove_non_crossings`].
    fn get_loop_crossings<G: ClassGeometry<O>>(
        &self,
        k: &Kernel,
        geometry: &G,
        loops: &[O],
        face_props: Option<&mut FaceProps<O>>,
    ) -> Result<LoopCrossings<O>>
    where
        O: LoopObject + 'static,
    {
        let mut local_props = FaceProps::<O>::new();
        let props: &mut FaceProps<O> = match face_props {
            Some(p) => p,
            None => &mut local_props,
        };
        let (raw, status) = self.loop_touches_with_props(k, geometry, loops, props)?;
        self.crossings_from_touches(k, geometry, loops, props, raw, status)
    }

    /// [`CurveClassification::get_loop_crossings`] over mutable classification objects:
    /// the `SetProps_Stage2` it may run edits the face's B-rep in place
    /// ([`FaceProps::set_props_stage2_mut`] on the B-rep of the first loop's face), so
    /// the UV trim curves, the tolerance growth and the gap caches of its seam check stay
    /// there, as upstream's `GetLoopCrossings` leaves them.
    ///
    /// # Errors
    ///
    /// As [`CurveClassification::get_loop_crossings`]; [`SolidError::InvalidInput`] for
    /// a face handle `geometry` cannot resolve mutably when stage 2 is computed.
    fn get_loop_crossings_mut<G: ClassGeometryMut<O>>(
        &self,
        k: &Kernel,
        geometry: &mut G,
        loops: &[O],
        face_props: Option<&mut FaceProps<O>>,
    ) -> Result<LoopCrossings<O>>
    where
        O: LoopObject + 'static,
    {
        let mut local_props = FaceProps::<O>::new();
        let props: &mut FaceProps<O> = match face_props {
            Some(p) => p,
            None => &mut local_props,
        };
        let (raw, status) = self.loop_touches_with_props_mut(k, geometry, loops, props)?;
        self.crossings_from_touches(k, &*geometry, loops, props, raw, status)
    }
}
