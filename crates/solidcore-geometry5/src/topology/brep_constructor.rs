// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep_constructor` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::error::topology::{ConstructorPart, TopologyFailure};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::USE_DEFAULT;
use crate::geom::vector2d::Point2;
use crate::math::{Point3, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p4 as face4;
use crate::topology::loopuse::{self, notify_ref};
use crate::topology::shell::{self, ShellType};
use crate::topology::face;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::EdgeuseOwner;
use crate::topology::FaceId;
use crate::topology::Faceuse;
use crate::topology::FaceuseId;
use crate::topology::Loop;
use crate::topology::LoopId;
use crate::topology::Loopuse;
use crate::topology::LoopuseId;
use crate::topology::LoopuseStart;
use crate::topology::RegionId;
use crate::topology::ShellId;
use crate::topology::Vertex;
use crate::topology::VertexId;
use crate::topology::VertexuseId;
use crate::topology::VertexuseOwner;

pub const OP: &str = "topology::brep_constructor";
