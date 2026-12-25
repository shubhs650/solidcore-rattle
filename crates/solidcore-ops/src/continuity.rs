// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `continuity` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::continuity::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::curve::proximity::Overlap;
use solidcore::geom::object::Shape;
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::query::api_queries::face_closest_point_in_shape;
use solidcore::query::brep::{BrepQuery, LiveBrepObjects};
use solidcore::query::continuity::{
    closed_seam_along, continuity_along, continuity_over, edge_comb, iso_comb, ContinuityStation,
    CurvatureAt,
};
use solidcore::query::tangent_edge::{tangent_all_along, Tangency};
use solidcore::topology::edgeuse::p1 as eu1;
use solidcore::topology::face::p2 as face_p2;
use solidcore::topology::{edge, Brep, BrepId, EdgeId, FaceId, FaceuseId};
use solidcore::Vec3;

use crate::body::Body;
use crate::measure::outer_faceuse;
use crate::order::{self, Order};
use crate::session::{answer, read_body, run_on, with_body};
use crate::{Error, Result};

#[cfg(test)]
pub mod tests {

    use super::*;
    use solidcore::math::{Point2, Point3};
    use solidcore::query::continuity::ContinuityAt;

    fn station(frac: f64, gap: f64, normal_angle: f64) -> ContinuityStation {
        ContinuityStation {
            edge_fraction: frac,
            measure: ContinuityAt {
                point: Point3::ZERO,
                feet: [Point3::ZERO, Point3::ZERO],
                uv: [Point2::ZERO, Point2::ZERO],
                gap,
                normal_angle,
                curvatures: [0.0, 0.0],
                jumps: [0.0, 0.0, 0.0],
            },
            normal_angle_deg: normal_angle * (180.0 / std::f64::consts::PI),
        }
    }

    #[test]
    fn report_propagates_nan_regardless_of_station_order() {
        let tol = [1e-3, 1e-3, 1e-3, 1e-3, 1e-3];
        let clean = station(0.0, 0.0, 0.0);
        let nan_angle = station(1.0, 0.0, f64::NAN);

        let r_nan_first = report(0, vec![nan_angle, clean], tol, G1AllAlong::Tangent).unwrap();
        let r_nan_second = report(0, vec![clean, nan_angle], tol, G1AllAlong::Tangent).unwrap();
        assert_eq!(r_nan_first.order_at_stations, Some(0));
        assert_eq!(r_nan_second.order_at_stations, Some(0));
        assert_eq!(r_nan_first.worst[1], 0);
        assert_eq!(r_nan_second.worst[1], 1);

        let r_clean = report(0, vec![clean, clean], tol, G1AllAlong::Tangent).unwrap();
        assert_eq!(r_clean.order_at_stations, Some(4));

        let finite = vec![
            station(0.0, 0.0, 0.1),
            station(0.5, 0.0, 0.5),
            station(1.0, 0.0, 0.2),
        ];
        let r_finite = report(0, finite, tol, G1AllAlong::Tangent).unwrap();
        assert_eq!(r_finite.worst[1], 1);
    }
}
