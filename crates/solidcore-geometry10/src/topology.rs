// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::*;
pub(crate) use ::solidcore_geom::topology::*;
pub(crate) use ::solidcore_geometry1::topology::*;
pub(crate) use ::solidcore_geometry3::topology::*;
pub(crate) use ::solidcore_geometry4::topology::*;
pub(crate) use ::solidcore_geometry5::topology::*;
pub(crate) use ::solidcore_geometry6::topology::*;
pub(crate) use ::solidcore_geometry7::topology::*;
pub(crate) use ::solidcore_geometry8::topology::*;

pub mod brep;
pub mod brep_constructor;
pub(crate) mod edge {
    pub(crate) use ::solidcore_base::topology::edge::*;
    pub(crate) use ::solidcore_geometry3::topology::edge::*;
    pub(crate) use ::solidcore_geometry4::topology::edge::*;
    pub(crate) use ::solidcore_geometry6::topology::edge::*;
}
pub(crate) mod edgeuse {
    pub(crate) use ::solidcore_geometry4::topology::edgeuse::*;
    pub(crate) use ::solidcore_geometry6::topology::edgeuse::*;
    pub(crate) use ::solidcore_geometry7::topology::edgeuse::*;
    pub(crate) use ::solidcore_geometry8::topology::edgeuse::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::topology::edgeuse::p1::*;
        pub(crate) use ::solidcore_geometry6::topology::edgeuse::p1::*;
        pub(crate) use ::solidcore_geometry8::topology::edgeuse::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry4::topology::edgeuse::p2::*;
        pub(crate) use ::solidcore_geometry6::topology::edgeuse::p2::*;
        pub(crate) use ::solidcore_geometry8::topology::edgeuse::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry4::topology::edgeuse::p3::*;
        pub(crate) use ::solidcore_geometry6::topology::edgeuse::p3::*;
        pub(crate) use ::solidcore_geometry7::topology::edgeuse::p3::*;
        pub(crate) use ::solidcore_geometry8::topology::edgeuse::p3::*;
    }
}
pub(crate) mod face {
    pub(crate) use ::solidcore_base::topology::face::*;
    pub(crate) use ::solidcore_geometry1::topology::face::*;
    pub(crate) use ::solidcore_geometry3::topology::face::*;
    pub(crate) use ::solidcore_geometry4::topology::face::*;
    pub(crate) use ::solidcore_geometry6::topology::face::*;
    pub(crate) use ::solidcore_geometry7::topology::face::*;
    pub(crate) use ::solidcore_geometry8::topology::face::*;
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_base::topology::face::p2::*;
        pub(crate) use ::solidcore_geometry3::topology::face::p2::*;
        pub(crate) use ::solidcore_geometry4::topology::face::p2::*;
        pub(crate) use ::solidcore_geometry6::topology::face::p2::*;
        pub(crate) use ::solidcore_geometry8::topology::face::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry1::topology::face::p3::*;
        pub(crate) use ::solidcore_geometry4::topology::face::p3::*;
        pub(crate) use ::solidcore_geometry6::topology::face::p3::*;
        pub(crate) use ::solidcore_geometry7::topology::face::p3::*;
        pub(crate) use ::solidcore_geometry8::topology::face::p3::*;
    }
    pub(crate) mod p4 {
        pub(crate) use ::solidcore_geometry4::topology::face::p4::*;
        pub(crate) use ::solidcore_geometry6::topology::face::p4::*;
    }
}
pub(crate) mod geometry_write {
    pub(crate) use ::solidcore_geometry4::topology::geometry_write::*;
    pub(crate) use ::solidcore_geometry5::topology::geometry_write::*;
    pub(crate) use ::solidcore_geometry6::topology::geometry_write::*;
}
pub(crate) mod loopuse {
    pub(crate) use ::solidcore_geometry4::topology::loopuse::*;
    pub(crate) use ::solidcore_geometry6::topology::loopuse::*;
    pub(crate) use ::solidcore_geometry7::topology::loopuse::*;
    pub(crate) use ::solidcore_geometry8::topology::loopuse::*;
}
pub(crate) mod shell {
    pub(crate) use ::solidcore_base::topology::shell::*;
    pub(crate) use ::solidcore_geometry4::topology::shell::*;
    pub(crate) use ::solidcore_geometry6::topology::shell::*;
}
pub(crate) mod vertex {
    pub(crate) use ::solidcore_geometry3::topology::vertex::*;
    pub(crate) use ::solidcore_geometry4::topology::vertex::*;
    pub(crate) use ::solidcore_geometry6::topology::vertex::*;
    pub(crate) use ::solidcore_geometry8::topology::vertex::*;
}
pub(crate) mod vertexuse {
    pub(crate) use ::solidcore_geometry4::topology::vertexuse::*;
    pub(crate) use ::solidcore_geometry6::topology::vertexuse::*;
    pub(crate) use ::solidcore_geometry8::topology::vertexuse::*;
}

pub(crate) use ids::{
    ArenaId, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, RegionId, ShellId,
    VertexId, VertexuseId,
};

use core::marker::PhantomData;
use stamped::{Origin, Stamp, Stamped, WriteLog};
use std::sync::Arc;

use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{Attribute, AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::IdentitySlot;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{USE_DEFAULT, ZONE_TOL_3D};
use crate::geom::vector2d::Point2;
use crate::heal::gap::{EdgeEdgeGap, EdgeFaceGap, VertexEdgeGap, VertexFaceGap};
use crate::math::{Point3, BIG_DOUBLE};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::poly::PolyVertexId;
use crate::surface::surface::p2::DropCurveFail;
use crate::surface::surface::Surface;
