// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::classification` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::classification::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_classification::{FilletBody, FilletClassObject};
use crate::curve::curve::Curve;
use crate::error::EntityRef;
use crate::geom::object::ObjectRef;
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::point_class::ClassGeometry;
use crate::math::Point3;
use crate::query::face::p2::{
    curve_on_classify_mut, CurveOnClassifyBrep, CurveOnClassifyObjects, FaceBrep,
};
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::{Brep, BrepId, EdgeId, EdgeuseId, FaceId, LoopId, VertexId, VertexuseId};

/// Live retained corner resolution; geometry borrows exist only inside `classify`.
pub struct Context<'a> {
    pub corners: &'a [crate::blend::fillet_corner::p3::FilletCorner],
}

impl crate::blend::fillet_solver::p5::RailClassificationContext for Context<'_> {
    fn rail_curve(&self, edge: EdgeId) -> FilletClassObject {
        FilletClassObject::Curve(FilletBody::Pseudo, edge)
    }
    fn rail_mate_uv_curve(&self, pseudo: &Brep, edgeuse: EdgeuseId) -> Option<FilletClassObject> {
        pseudo.edgeuse(edgeuse).ok()?.uv_trim_curve.as_ref()?;
        Some(FilletClassObject::TrimCurve(FilletBody::Pseudo, edgeuse))
    }
    fn classify(
        &mut self,
        k: &crate::kernel::Kernel,
        target: &mut Brep,
        pseudo: &Brep,
        face: FaceId,
        cc: &mut crate::intersect::curve_class::p1::CurveClassification<FilletClassObject>,
    ) -> crate::error::Result<()> {
        let mut objects = ObjectsMut::new(target, pseudo);
        curve_on_classify_mut(k, face, &mut objects, true, cc, true, false, true).map(|_| ())
    }
    fn classify_free_curve(
        &mut self,
        k: &crate::kernel::Kernel,
        target: &mut Brep,
        pseudo: &Brep,
        face: FaceId,
        curve: &Curve,
        interval: crate::geom::extent1d::Extent1d,
        uv_curve: Option<&Curve>,
        zone_tol_3d: f64,
    ) -> crate::error::Result<
        Vec<crate::intersect::curve_class::p1::CurveInterval<FilletClassObject>>,
    > {
        let mut cc = crate::intersect::curve_class::p1::CurveClassification::new(k);
        cc.reset(
            k,
            &crate::intersect::curve_class::p2::ResetOptions {
                curve: Some(FilletClassObject::FreeCurve(0)),
                interval: Some(interval),
                uv_curve: uv_curve.map(|_| FilletClassObject::FreeCurve(1)),
                zone_tol_3d,
                ..crate::intersect::curve_class::p2::ResetOptions::default()
            },
        )?;
        let mut objects = ObjectsMut::new(target, pseudo);
        objects.free = [Some(curve), uv_curve];
        curve_on_classify_mut(k, face, &mut objects, true, &mut cc, true, false, true)?;
        Ok(cc.intervals().to_vec())
    }
    fn corner_type(
        &self,
        id: crate::blend::fillet_geom::p1::FilletCornerId,
    ) -> crate::error::Result<crate::blend::fillet_geom::p1::FilletCornerType> {
        self.corners
            .get(id.0 as usize)
            .map(crate::blend::fillet_corner::p3::FilletCorner::corner_type)
            .ok_or_else(|| super::invalid("rollover corner is not live in this session"))
    }
    fn corner_blend_tests(
        &self,
        id: crate::blend::fillet_geom::p1::FilletCornerId,
    ) -> crate::error::Result<(bool, bool)> {
        self.corners
            .get(id.0 as usize)
            .map(|c| (c.meets_itself(), c.is_end_on_end_face()))
            .ok_or_else(|| super::invalid("rollover corner is not live in this session"))
    }
    fn corners(&self) -> crate::blend::fillet_geom::p1::CornerLookup<'_> {
        crate::blend::fillet_geom::p1::CornerLookup::table(self.corners)
    }
}
