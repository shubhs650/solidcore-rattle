// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::face::p1::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::ignored;
use crate::error::query::QueryFailure;
use crate::geom::certified::{above, gamma};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::{coincidence_tol_3d, xsect_tol_3d_from_zones, zone_tol3d};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::point_class::{ClassGeometry, PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::{NOW, NOZ};
use crate::query::brep::LazyBrep;
use crate::query::face::p2::stored_face_surface_cache;
use crate::query::face::p2::FaceSurfaceCache;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::volume::Volume;
use crate::topology::face::p2 as fp2;
use crate::topology::shell::{self, ShellType};
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::vertex;
use crate::topology::Brep;
use crate::topology::BrepEdit;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::LoopId;
use crate::topology::LoopuseStart;
use crate::topology::RegionId;
use crate::topology::ShellId;
use crate::{EntityRef, Result, SolidError};

/// The geometry and stored topology tolerances of one B-rep, for a classification of
/// its entities.
pub struct BrepGeometry<'a> {
    pub b: &'a Brep,
}

impl ClassGeometry<EntityRef> for BrepGeometry<'_> {
    fn curve(&self, o: EntityRef) -> Option<&Curve> {
        match o {
            EntityRef::Edge(e) => edge::curve(self.b, e).ok().flatten(),
            _ => None,
        }
    }

    fn surface(&self, o: EntityRef) -> Option<&Surface> {
        match o {
            EntityRef::Face(f) => fp2::surface(self.b, f).ok().flatten(),
            _ => None,
        }
    }

    fn volume(&self, _o: EntityRef) -> Option<&Volume> {
        None
    }

    fn point(&self, o: EntityRef) -> Option<Point3> {
        match o {
            EntityRef::Vertex(v) => vertex::point(self.b, v).ok(),
            _ => None,
        }
    }

    fn classification_vertex_point(&self, v: EntityRef) -> Option<Point3> {
        self.point(v)
    }

    fn topology_zone_tol_3d(&self, o: EntityRef) -> Option<f64> {
        match o {
            EntityRef::Vertex(v) => vertex::tolerance(self.b, v).ok(),
            EntityRef::Edge(e) => edge::tolerance(self.b, e).ok(),
            EntityRef::Face(f) => fp2::tolerance(self.b, f).ok(),
            _ => None,
        }
    }
}

pub struct FaceSurfaceCacheGuard(pub Option<FaceSurfaceCache>);

impl Drop for FaceSurfaceCacheGuard {
    fn drop(&mut self) {
        if let Some(lease) = self.0.take() {
            lease.release();
        }
    }
}
