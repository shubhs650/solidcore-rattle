// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::swept` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::blend_refusal::BlendRefusal;
use crate::blend::fillet_corner::p1::face_by_two_edgeuses;
use crate::blend::fillet_corner::topology::{
    check_tangential_edgeuse_at_vertex, find_side_edgeuse,
};
use crate::blend::fillet_geom::p1::{FilletBrep, FilletErrorType, FilletSolverId};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Result, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::Surface;
use crate::surface::torus::{Torus, TorusOptions};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, VertexId};

use super::{
    bad_input, bad_setup, edge_use_without_edge, edge_without_curve, face_without_surface, located,
    missing_defect, solver_input, unbuildable, unbuildable_with,
};

pub const OP_CLASSIFY: &str = "blend::blend_corner::swept::classify_swept";
pub const OP_BUILD: &str = "blend::blend_corner::swept::swept_corner_edge_geom";
pub const OP_PATCH: &str = "blend::blend_corner::swept::create_swept_patch";

/// A Swept turn's own members on its corner: the side edge use (`m_pSideEU`) and, from
/// the edge geometry until the patch takes them, the torus (`m_pTurnSurface`) and its
/// loop (`m_vTurn3d`, `m_vTurnUV`, `m_vTurnOrients`).
#[derive(Debug, Clone)]
pub struct SweptTurn {
    /// `m_pSideEU`: the side edge's edge use the first round's rails meet.
    pub side_eu: EdgeuseId,
    /// `m_pTurnSurface`.
    pub surface: Option<Surface>,
    /// `m_vTurn3d`: the loop's natural iso-curves (the pole at S left out).
    pub curves_3d: Vec<Curve>,
    /// `m_vTurnUV`: their UV lines.
    pub uv_curves: Vec<Curve>,
    /// `m_vTurnOrients`: their orientations in the loop.
    pub orients: Vec<OrientType>,
}

impl SweptTurn {
    /// A Swept turn at `side_eu` with no surface yet.
    #[must_use]
    pub const fn new(side_eu: EdgeuseId) -> Self {
        Self {
            side_eu,
            surface: None,
            curves_3d: Vec::new(),
            uv_curves: Vec::new(),
            orients: Vec::new(),
        }
    }

    /// `DeleteSweptSurface`.
    pub fn delete_surface(&mut self) {
        self.curves_3d.clear();
        self.uv_curves.clear();
        self.orients.clear();
        self.surface = None;
    }
}

/// `sm_TurnNotBuilt`: a turn the blend corner does not build, with the error and the
/// reason the executive notes at the corner's vertex (`NoteError(vertex, SM_FIL_FAILURE,
/// error, why)`); no corner is made.
#[derive(Debug, Clone, PartialEq)]
pub struct TurnRefusal {
    /// `eError`: [`FilletErrorType::NoRoom`] or [`FilletErrorType::CornerUnsupported`].
    pub error: FilletErrorType,
    /// `cpWhy`.
    pub comment: String,
    /// The edge whose blend no size builds (the fork's `NoteFitRadius(0.0, edge)` before
    /// the refusal), for the executive to note: the first round's edge at a sharp side edge
    /// the ball cannot pass.
    pub fit_edge: Option<EdgeId>,
    /// Not the fork's: the refusal as data where it names a size, at a sharp side edge the
    /// ball cannot pass ([`BlendRefusal::SweptTurnPastSharpEdge`]); `None` for a turn not
    /// built yet.
    pub refusal: Option<BlendRefusal>,
}

/// `smos_Min`.
pub fn min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `smos_Max`.
pub fn max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `%g` of a finite `v`: six significant digits, trailing zeros dropped, exponent form
/// below `1e-4` and from `1e6`.
pub fn fmt_g(v: f64) -> String {
    if v == 0.0 || !v.is_finite() {
        return format!("{v}");
    }
    let sci = format!("{v:.5e}");
    let (mantissa, exp) = sci.split_once('e').unwrap_or((sci.as_str(), "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let trim = |s: &str| -> String {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_owned()
        } else {
            s.to_owned()
        }
    };
    if !(-4..6).contains(&exp) {
        let sign = if exp < 0 { '-' } else { '+' };
        return format!("{}e{sign}{:02}", trim(mantissa), exp.abs());
    }
    let decimals = usize::try_from(5 - exp).unwrap_or(0);
    trim(&format!("{v:.decimals$}"))
}

/// `sm_TangentAtVertex`: the unit tangent of `e`'s curve at its end on `vertex`.
pub fn tangent_at_vertex(k: &Kernel, b: &Brep, e: EdgeId, vertex: VertexId) -> Result<Vec3> {
    let curve = edge::curve(b, e)?.ok_or_else(|| edge_without_curve(OP_CLASSIFY, e))?;
    let ivl = edge::interval(b, e)?;
    let t = if edge::start_vertex(b, e)? == Some(vertex) {
        ivl.min()
    } else {
        ivl.max()
    };
    let pv = curve.evaluate(k, t, 1, true, true)?;
    pv.get(1)
        .copied()
        .ok_or_else(|| {
            missing_defect(
                OP_CLASSIFY,
                "the curve's evaluation to the first derivative returned no derivative",
            )
        })?
        .unitize()
}

/// `sm_MeridianAngleDeg`: the angle (degrees) of `w` in the frame (`x`, `z`) of a meridian
/// plane, `atan2(w.z, w.x)`.
pub fn meridian_angle_deg(w: Vec3, x: Vec3, z: Vec3) -> f64 {
    rad_to_deg(det::atan2(w.dot(z), w.dot(x)))
}

/// The edge of `eu`, an edge use of the caller's body; [`edge_use_without_edge`] without
/// one.
pub fn edge_of(b: &Brep, eu: EdgeuseId, op: &'static str) -> Result<EdgeId> {
    eu1::edge(b, eu)?.ok_or_else(|| edge_use_without_edge(op, eu))
}

/// The caller's Turn gives `given` blended edge uses, fewer than two (status
/// `SM_ERR_NULL_POINTER`, the `NER` of the second).
pub fn not_two_blended(op: &'static str, given: usize) -> crate::error::SolidError {
    bad_input(
        op,
        CornerInput::TurnWithoutTwoBlendedEdgeUses { given },
        None,
    )
}
