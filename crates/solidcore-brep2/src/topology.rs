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
pub(crate) use ::solidcore_geometry10::topology::*;
pub(crate) use ::solidcore_brep1::topology::*;

pub mod brep;
pub mod brep_cache;
pub(crate) mod brep_constructor {
    pub(crate) use ::solidcore_geometry5::topology::brep_constructor::*;
    pub(crate) use ::solidcore_geometry10::topology::brep_constructor::*;
}
pub mod brep_data;
pub mod brep_data_write;
pub mod edge;
pub mod edgeuse;
pub mod face;
pub(crate) mod geometry_write {
    pub(crate) use ::solidcore_geometry4::topology::geometry_write::*;
    pub(crate) use ::solidcore_geometry5::topology::geometry_write::*;
    pub(crate) use ::solidcore_geometry6::topology::geometry_write::*;
    pub(crate) use ::solidcore_brep1::topology::geometry_write::*;
}
pub(crate) mod integrity {
    pub(crate) use ::solidcore_geometry6::topology::integrity::*;
    pub(crate) use ::solidcore_brep1::topology::integrity::*;
}
pub(crate) mod loopuse {
    pub(crate) use ::solidcore_geometry4::topology::loopuse::*;
    pub(crate) use ::solidcore_geometry6::topology::loopuse::*;
    pub(crate) use ::solidcore_geometry7::topology::loopuse::*;
    pub(crate) use ::solidcore_geometry8::topology::loopuse::*;
    pub(crate) use ::solidcore_brep1::topology::loopuse::*;
}
pub(crate) mod proto_topology {
    pub(crate) use ::solidcore_geometry1::topology::proto_topology::*;
    pub(crate) use ::solidcore_brep1::topology::proto_topology::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry1::topology::proto_topology::p1::*;
        pub(crate) use ::solidcore_brep1::topology::proto_topology::p1::*;
        pub(crate) mod owning_topology {
            pub(crate) use ::solidcore_geometry1::topology::proto_topology::p1::owning_topology::*;
            pub(crate) use ::solidcore_brep1::topology::proto_topology::p1::owning_topology::*;
        }
    }
}
pub mod shell;
pub(crate) mod topology {
    pub(crate) use ::solidcore_geometry1::topology::topology::*;
    pub(crate) use ::solidcore_brep1::topology::topology::*;
}
pub mod topology_traverser;
pub mod trimming_tools;
pub mod vertex;
pub(crate) mod vertexuse {
    pub(crate) use ::solidcore_geometry4::topology::vertexuse::*;
    pub(crate) use ::solidcore_geometry6::topology::vertexuse::*;
    pub(crate) use ::solidcore_geometry8::topology::vertexuse::*;
    pub(crate) use ::solidcore_brep1::topology::vertexuse::*;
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
