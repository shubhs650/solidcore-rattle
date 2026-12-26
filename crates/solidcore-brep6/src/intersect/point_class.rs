// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::point_class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::point_class::*;
pub(crate) use ::solidcore_geometry3::intersect::point_class::*;
pub(crate) use ::solidcore_geometry4::intersect::point_class::*;
pub(crate) use ::solidcore_geometry5::intersect::point_class::*;
pub(crate) use ::solidcore_geometry6::intersect::point_class::*;
pub(crate) use ::solidcore_geometry8::intersect::point_class::*;
pub(crate) use ::solidcore_brep2::intersect::point_class::*;
pub(crate) use ::solidcore_brep3::intersect::point_class::*;
use crate::methods::*;

use crate::curve::curve::p2::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::labels::{FACE_TYPE, SPACE_BEND_TYPE, SPACE_UNBEND_TYPE};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{self, ObjectRef};
use crate::geom::solution_array::{ObjectKind, SolutionEnd, SolutionObject};
use crate::geom::tol::{
    xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d, zone_tol_3d, SmallTopoType, UNINIT_TOL,
    ZONE_TOL_3D,
};
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::knots::Side;
use crate::surface::surface::p4::{global_point_solve_starts, NoObject};
use crate::surface::surface::{Surface, TrimCacheSlot};
use crate::surface::volume::Volume;
use crate::topology::{
    edge, edgeuse, face, loopuse, vertex, vertexuse, Brep, BrepId, EdgeId, FaceId,
};

/// Methods of [`PointClassification`] that need more than its own crate has.
pub trait PointClassificationInBrep6<O: ClassObject + 'static>: Sized {
    fn compute_point_parameters_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        point: Point3,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> PointClassificationInBrep6<O> for PointClassification<O> {
    /// [`PointClassification::compute_point_parameters`] over topology it may change:
    /// the point solve of a face's surface makes the face's trimmed surface cache that
    /// its fast-drop trim test reads (`smsurf_GetSurfaceCache`, which may create the
    /// face's UV trim curves) and classifies on the B-rep that
    /// [`ClassGeometryMut::topology_entity_mut`] resolves the face to, as upstream. A
    /// face the adapter cannot resolve mutably is solved as by
    /// [`PointClassification::compute_point_parameters`].
    ///
    /// # Errors
    ///
    /// Those of [`PointClassification::compute_point_parameters`].
    fn compute_point_parameters_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        point: Point3,
    ) -> Result<()> {
        self.compute_point_parameters_in(k, &mut MutableDrop(geometry), point)
    }
}

/// Mutable access ([`PointClassification::compute_point_parameters_mut`]).
pub struct MutableDrop<'g, G>(&'g mut G);

impl<O: ClassObject + 'static, G: ClassGeometryMut<O>> SurfaceDrop<O> for MutableDrop<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn global_point_solve(
        &mut self,
        k: &Kernel,
        target: DropTarget<O>,
        uv_domain: &Extent2d,
        point: Point3,
        zone_tol_3d: f64,
    ) -> Result<Vec<SolutionEnd>> {
        let face = match target {
            DropTarget::Face(o) => Some(o),
            DropTarget::Surface(o) => {
                let geometry = &*self.0;
                geometry
                    .surface(o)
                    .and_then(|s| owner_face(geometry, s))
                    .and_then(|(b, f)| geometry.topology_handle_in(b, EntityRef::Face(f)))
            }
        };
        if let Some((b, EntityRef::Face(f))) =
            face.and_then(|o| self.0.topology_entity_for_query(o))
        {
            return live_surface_global_point_solve(k, b, f, uv_domain, point, zone_tol_3d);
        }
        ReadOnlyDrop(&*self.0).global_point_solve(k, target, uv_domain, point, zone_tol_3d)
    }
}
