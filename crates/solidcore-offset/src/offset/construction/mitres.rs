// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::construction::mitres` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::construction::mitres::*;
pub use ::solidcore_offset2::offset::construction::mitres::*;
pub use ::solidcore_offset3::offset::construction::mitres::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
pub mod edges;

use std::collections::{BTreeMap, BTreeSet};

use solidcore_kernel::curve::curve::{Curve, CurveKind};
use solidcore_kernel::curve::ellipse::{Ellipse, EllipseOptions};
use solidcore_kernel::curve::line::Line;
use solidcore_kernel::error::offset::OffsetFailure;
use solidcore_kernel::error::{
    ErrorKind, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT,
};
use solidcore_kernel::geom::extent1d::Extent1d;
use solidcore_kernel::geom::extent2d::Extent2d;
use solidcore_kernel::geom::geom_utility::p2::ContinuityType;
use solidcore_kernel::geom::global_solver::{SolutionRequested, SolverOperation};
use solidcore_kernel::geom::vector2d::Point2;
use solidcore_kernel::geom::vector3d::{Point3, Vec3};
use solidcore_kernel::kernel::Kernel;
use solidcore_kernel::math::{EFF_ZERO_SQRT, PI};
use solidcore_kernel::nurbs::crv_adv::p1::CurveEnd;
use solidcore_kernel::nurbs::knots::Side;
use solidcore_kernel::offset::construction::sheets::SheetClass;
use solidcore_kernel::surface::surface::p2::{Surface, SurfaceKind};
use solidcore_kernel::surface::surface::p4::NoObject;
use solidcore_kernel::topology::brep::p1 as bp1;
use solidcore_kernel::topology::{
    edge, edgeuse::p1 as eu1, loopuse, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId,
};

use self::edges::{
    build_step_wall_surface, classify_edge_pair, edgeuse_vertices, expected_edge_midpoint,
    expected_edge_point, is_lamina_edge, offset_edge_curve, orient_trimmed_curve,
    select_curve_for_endpoints, sharp_edge_tangent_line, sharp_mitre_curves,
    trim_curve_between_points, StepWallSurface,
};
use self::sheets::{build_offset_sheets, PreparedSheet, SheetPlan};
use self::vertices::solve_vertex_mitre;

pub use self::verify::{ClosednessDefect, ClosednessReport};
