// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::curve_surface_gap` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::*;

use crate::math::det;
use cad_geom::interval::{next_down, next_up};
use core::cell::{Cell, RefCell};
use std::collections::{btree_map::Entry, BTreeMap};

use crate::blend::fillet_section::certificate::{
    below_continuity, curve_derivs_over, curve_derivs_over_about, curve_derivs_over_centred,
    knot_cuts, partials_hull, past_one_low_line, EndContinuation, NurbsCurve,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::offset_box::{
    offset_and_base_partials_over_piece, offset_and_base_partials_over_piece_shifted,
    pw_is_far_from_origin,
};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::knot;
use crate::blend::fillet_section::station::nurbs_partials;
use crate::blend::fillet_section::station::span;
use crate::blend::fillet_section::station::Nurbs;
use crate::blend::fillet_section::station::Partials;
use crate::curve::line::Line;
use crate::geom::certificates::Certificate;
use crate::geom::certificates::Rigor;
use crate::geom::nurbs_enclosure::{
    nurbs_partials_over_piece, partials_over_piece_memo, MiddleMemo, Shift,
};
use crate::math::Point2;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::trim_row_gap::bezier_chain;
use crate::surface::surface::trim_row_gap::end_row;
use crate::surface::surface::trim_row_gap::minus;
use crate::surface::surface::trim_row_gap::norm_upper;
use crate::surface::surface::trim_row_gap::point_of;
use crate::surface::surface::trim_row_gap::psi_shift;
use crate::surface::surface::trim_row_gap::row_lipschitz;
use crate::{Result, SolidError};

pub mod cone_residual;

/// [`net_to_surface_bound`] of a plane: the largest distance at the net's four corners.
pub fn plane_net_to_surface_bound(plane: &crate::surface::plane::Plane, net: &Nurbs) -> Option<f64> {
    bilinear_net(net)?;
    let (&u0, &u1, &v0, &v1) = (net.u.get(1)?, net.u.get(2)?, net.v.get(1)?, net.v.get(2)?);
    let ivl3 = |p: crate::math::Vec3| V3 {
        x: Ivl::from(p.x),
        y: Ivl::from(p.y),
        z: Ivl::from(p.z),
    };
    let position = plane.position();
    let (o, x, y) = (
        ivl3(position.origin()),
        ivl3(position.x_axis()),
        ivl3(position.y_axis()),
    );
    let scale = plane.uv_scale();
    let mut worst = 0.0_f64;
    // (the net's control points: u-major, `P_ij` at `(i nv + j) 4`)
    for (i, u) in [u0, u1].into_iter().enumerate() {
        for (j, v) in [v0, v1].into_iter().enumerate() {
            if !plane.is_out_of_bounds_enabled()
                && !plane
                    .step_uv_domain()
                    .contains_point(Point2::new(u, v), 0.0)
            {
                return None;
            }
            let s = net.pw.get(4 * (2 * i + j)..4 * (2 * i + j) + 4)?;
            let p = [*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?];
            let exact = exact_corner_offset(p, position, [u, v], [scale.x, scale.y]);
            let corner = if let Some(d) = exact {
                d
            } else {
                let on_net = point_of(p)?;
                let on_plane = plus(
                    o,
                    plus(
                        scaled(x, Ivl::from(u) * Ivl::from(scale.x)),
                        scaled(y, Ivl::from(v) * Ivl::from(scale.y)),
                    ),
                );
                minus(on_net, on_plane)
            };
            worst = worst.max(norm_upper(corner)?);
        }
    }
    worst.is_finite().then_some(worst)
}
