// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::definition_box` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::blend::fillet_section::definition_box::*;
pub use ::solidcore_geometry5::blend::fillet_section::definition_box::*;
pub use ::solidcore_geometry6::blend::fillet_section::definition_box::*;
pub use ::solidcore_geometry7::blend::fillet_section::definition_box::*;
pub use ::solidcore_geometry8::blend::fillet_section::definition_box::*;
pub use ::solidcore_geometry9::blend::fillet_section::definition_box::*;
pub use ::solidcore_geometry10::blend::fillet_section::definition_box::*;

use super::certificate::{
    every_crossing_face_held, feet_cross_a_knot, gn_enclose_on_held_pieces, gn_enclose_over_using,
    gn_w_root, is_foot_past_domain_end, knot_cuts, law_series, no_part_of_the_box,
    onto_leader_ends, partials_hull, Enclosure, EndContinuation, GnLaw, NurbsCurve, SpanAt,
};
use super::definition::{t2_pow, tv_dot, T2Of, TvOf};
use super::feet_tm::Ft;
use super::form::{gn_form, gn_form_t, GnSectionForm};
use super::interval::{cmax, cmin, Ivl};
use super::section::{gn_equal_area_w, GN_MAX_ORDER, GN_THUMBWEIGHT_EQUAL_AREA};
use super::series::{Trunc, VSer, MAX_S, V3};
use super::station::{
    as_b_spline, gn_solve_station_with, knot, smax, Nurbs, Partials, StationOptions,
};
use super::tay::{gn_half_angle, gn_invert, gn_target, gn_wedge_cos, GnAreaCells, Tay, TAY};
use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::NOW;
use crate::surface::procedural_blend::{ProceduralBlend, PROCEDURAL_BLEND_TYPE};
use crate::surface::surface::{Surface, SurfaceKind};
use std::sync::Arc;

pub mod rows {
    pub use ::solidcore_geometry5::blend::fillet_section::definition_box::rows::*;
    pub use ::solidcore_geometry7::blend::fillet_section::definition_box::rows::*;
    pub use ::solidcore_geometry10::blend::fillet_section::definition_box::rows::*;
}

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn a_linear_radius_law_requires_complete_finite_curve_data() {
        use crate::nurbs::math::CPoint;

        let points = [
            CPoint::new(1.0, 0.0, 0.0, NOW),
            CPoint::new(2.0, 0.0, 0.0, NOW),
        ];
        let full = [0.0, 0.0, 1.0, 1.0];
        let make =
            |u: &[f64], p: &[CPoint]| BSplineCurve::from_data(3, 1, u.len() - 1, 1, p, u).unwrap();
        assert!(is_linear_radius_law(&make(&full, &points)));
        assert!(!is_linear_radius_law(&make(&[0.0, 0.0, 1.0], &points)));
        let [a, b] = points;
        let nonfinite = [
            a,
            CPoint {
                x: f64::INFINITY,
                ..b
            },
        ];
        assert!(!is_linear_radius_law(&make(&full, &nonfinite)));
    }

    /// [`onto_net`] cuts a finite box to the net's knots, and leaves a side with a NaN or an
    /// infinite end as it is, so that the box is still refused later: `f64::max` and `min` drop
    /// a NaN, which turned `[NaN, 0.75]` into the finite `[0, 0.75]`.
    #[test]
    fn a_box_end_that_is_not_finite_is_not_cut_onto_the_net() {
        let net = Nurbs {
            p: 1,
            q: 1,
            nu: 2,
            nv: 2,
            u: vec![0.0, 0.0, 1.0, 1.0],
            v: vec![0.0, 0.0, 1.0, 1.0],
            pw: vec![0.0; 16],
        };
        assert_eq!(
            onto_net(&net, [-0.25, 0.75, 0.5, 1.5]),
            [0.0, 0.75, 0.5, 1.0]
        );
        let [ua, ub, va, vb] = onto_net(&net, [f64::NAN, 0.75, 0.25, 0.5]);
        assert!(ua.is_nan(), "{ua}");
        assert_eq!([ub, va, vb], [0.75, 0.25, 0.5]);
        let cut = onto_net(&net, [0.25, 0.5, f64::NEG_INFINITY, f64::INFINITY]);
        assert_eq!(cut, [0.25, 0.5, f64::NEG_INFINITY, f64::INFINITY]);
    }

    /// A cancel or the work budget spent is found in a failure's chain of causes and comes out
    /// as it was raised, so [`reseeded`] passes it through rather than reading it as "not
    /// proved"; any other failure has none.
    #[test]
    fn a_stop_is_found_in_a_failures_causes_and_nothing_else_is() {
        let cancel = SolidError::cancelled("blend::station");
        let spent = SolidError::OutOfFuel {
            operation: "blend::station",
            spent: 10,
            limit: 10,
        };
        let failed = |cause: Option<SolidError>| {
            let f = Failure::new(
                "blend::fillet_section::definition_box",
                BlendFailure::Defect {
                    why: "the station did not solve",
                },
            );
            match cause {
                Some(c) => f.caused_by(c).into_error(),
                None => f.into_error(),
            }
        };
        for stop in [cancel, spent] {
            assert_eq!(stop_in(&stop), Some(stop.clone()));
            assert_eq!(stop_in(&failed(Some(stop.clone()))), Some(stop.clone()));
            let deeper = failed(Some(failed(Some(stop.clone()))));
            assert_eq!(stop_in(&deeper), Some(stop));
        }
        assert_eq!(stop_in(&failed(None)), None);
        assert_eq!(stop_in(&failed(Some(failed(None)))), None);
    }
}
