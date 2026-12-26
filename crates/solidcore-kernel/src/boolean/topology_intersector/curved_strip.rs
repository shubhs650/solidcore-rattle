// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::curved_strip` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::boolean::topology_intersector::curved_strip::*;
pub use ::solidcore_brep7::boolean::topology_intersector::curved_strip::*;

use crate::curve::curve::p2::Curve;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::solution_array::SolutionObject;
use crate::intersect::curve_class::p1::CurveInterval;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::nurbs_crv::{is_clamped, nonempty_spans};
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::nurbs::srf_tool::p1::{extract_patch, snap as patch_snap};
use crate::query::curve_surface_gap::curve_uv_gap_bound;
use crate::surface::implicit::{off_surface_bound, AnalyticSupport, Implicit};
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;
use crate::topology::brep::p1::uv_copy_3d;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, VertexId};
use crate::EntityRef;

use super::coincident_strip::FacePairIntersection;
use super::p2::IntersectorBrepP2;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::math::det;

    const N: EdgeId = EdgeId::from_index(7);
    const V: VertexId = VertexId::from_index(1);
    const W: VertexId = VertexId::from_index(2);

    /// V's end of an edge is found by identity; a closed edge (both ends V) and an edge
    /// not at V are refused, whatever their points' distances.
    #[test]
    fn the_end_at_v_is_found_by_identity_and_a_closed_edge_is_refused() {
        assert_eq!(end_at(Some(V), Some(W), V), Some(true));
        assert_eq!(end_at(Some(W), Some(V), V), Some(false));
        assert_eq!(end_at(Some(V), Some(V), V), None);
        assert_eq!(end_at(Some(W), Some(W), V), None);
        assert_eq!(end_at(None, None, V), None);
    }

    /// A junction of two UV points of one 3D point: near points (a ten-thousandth of the
    /// domain apart) close it with the box of both end boxes; points across a periodic
    /// seam (u 0.001 and 0.999 of a domain 0..1: a period less 0.002 apart), or not
    /// numbers, are refused.
    #[test]
    fn a_junction_across_a_seam_is_refused() {
        let domain = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let a = Extent2d::from_bounds(0.40, 0.10, 0.45, 0.20);
        let b = Extent2d::from_bounds(0.45, 0.20, 0.50, 0.30);
        let got = junction(
            a,
            b,
            Point2::new(0.45, 0.2),
            Point2::new(0.4501, 0.2),
            &domain,
        )
        .unwrap();
        assert_eq!(got.min(), Point2::new(0.40, 0.10));
        assert_eq!(got.max(), Point2::new(0.50, 0.30));
        let seam_u = junction(
            a,
            b,
            Point2::new(0.001, 0.2),
            Point2::new(0.999, 0.2),
            &domain,
        );
        assert!(seam_u.is_none());
        let seam_v = junction(a, b, Point2::new(0.4, 0.0), Point2::new(0.4, 1.0), &domain);
        assert!(seam_v.is_none());
        let nan = junction(
            a,
            b,
            Point2::new(f64::NAN, 0.2),
            Point2::new(0.4, 0.2),
            &domain,
        );
        assert!(nan.is_none());
    }

    /// An interval end on N inside the certified piece (its ends included), or at N's far
    /// end when the piece reaches it, is an event that refuses the drop; an end on N past
    /// the piece, at V, at N's far end the piece does not reach, on another edge or
    /// elsewhere is not; a parameter that is not a number refuses.
    #[test]
    fn an_event_on_the_piece_of_n_refuses_the_drop() {
        let piece = Extent1d::from_min_max(0.0, 0.25);
        let other = EdgeId::from_index(8);
        let at = |end| event_in_piece(end, N, V, Some(W), 1.0, piece);
        assert!(at(EndOn::Edge(N, 0.1)));
        assert!(at(EndOn::Edge(N, 0.0)));
        assert!(at(EndOn::Edge(N, 0.25)));
        assert!(at(EndOn::Edge(N, f64::NAN)));
        assert!(!at(EndOn::Edge(N, 0.5)));
        assert!(!at(EndOn::Edge(other, 0.1)));
        assert!(!at(EndOn::Vertex(V)));
        assert!(!at(EndOn::Vertex(W)));
        assert!(!at(EndOn::Elsewhere));
        // (the piece reaching N's far end W: an end at W is on it)
        let whole = Extent1d::from_min_max(0.0, 1.0);
        assert!(event_in_piece(EndOn::Vertex(W), N, V, Some(W), 1.0, whole));
    }

    /// The bilinear patch z = 1e-3 x (x, y in 0..1) against the plane z = 0, over the
    /// strip x in 0..0.5 (its boundary's boxes): the strip reaches 5e-4 from the plane, so
    /// it is within 1e-3 and the curve beside it is dropped, but a strip off B by more
    /// than the tolerance keeps its curve: held to 4e-4, or within 1e-3 with a net bound of
    /// 6e-4 added, it is not within.
    #[test]
    fn a_strip_off_b_keeps_its_curve() {
        use crate::nurbs::b_spline_curve::KnotType;
        use crate::nurbs::b_spline_surface::{BSplineSurfaceForm, CanonicalSurfaceData};
        let net = BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 1,
            v_degree: 1,
            control_points: &[
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(1.0, 0.0, 1e-3),
                Point3::new(1.0, 1.0, 1e-3),
            ],
            form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &[2, 2],
            v_multiplicities: &[2, 2],
            u_knots: &[0.0, 1.0],
            v_knots: &[0.0, 1.0],
            knot_type: KnotType::Unspecified,
            weights: Some(&[1.0; 4]),
            uv_domain: None,
        })
        .unwrap();
        let plane = Implicit::Plane {
            origin: crate::math::Vec3::ZERO,
            normal: crate::math::Vec3::Z,
        };
        let k = Kernel::default();
        // (the strip's boundary: its sides x = 0 and x = 0.5, and its ends y = 0 and 1)
        let boxes = [
            Extent2d::from_bounds(0.0, 0.0, 0.0, 1.0),
            Extent2d::from_bounds(0.5, 0.0, 0.5, 1.0),
            Extent2d::from_bounds(0.0, 0.0, 0.5, 0.0),
            Extent2d::from_bounds(0.0, 1.0, 0.5, 1.0),
        ];
        assert!(strip_within(&k, &net, 0.0, &boxes, &plane, 1e-3).unwrap());
        assert!(!strip_within(&k, &net, 0.0, &boxes, &plane, 4e-4).unwrap());
        assert!(!strip_within(&k, &net, 6e-4, &boxes, &plane, 1e-3).unwrap());
        // (not a number is not within)
        assert!(!strip_within(&k, &net, f64::NAN, &boxes, &plane, 1e-3).unwrap());
        // (a cancelled kernel stops the enclosure: cancellation, not a refusal)
        let token = crate::kernel::CancelToken::default();
        token.cancel();
        let cancelled = Kernel {
            cancel: Some(token),
            ..Kernel::default()
        };
        let stopped = strip_within(&cancelled, &net, 0.0, &boxes, &plane, 1e-3);
        assert!(
            matches!(&stopped, Err(e) if e.is_cancelled()),
            "{stopped:?}"
        );
    }

    /// [`gap_within`] of a line 4.2e-7 above the plane patch z = 0 at the UV line under it
    /// (the same parameters): within a reach of 5e-6, not within 1e-7 (the curve is not
    /// the image of its UV curve there), nor within 5e-6 once a net bound of 5e-6 is added.
    #[test]
    fn a_curve_off_its_uv_image_is_not_tied() {
        use crate::nurbs::b_spline_curve::{BSplineCurve, KnotType};
        use crate::nurbs::b_spline_surface::{BSplineSurfaceForm, CanonicalSurfaceData};
        use crate::nurbs::crv_basic::Curve as NurbCurve;
        use crate::nurbs::math::{CPoint, NOW};
        let k = Kernel::default();
        let net = BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 1,
            v_degree: 1,
            control_points: &[
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(1.0, 1.0, 0.0),
            ],
            form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &[2, 2],
            v_multiplicities: &[2, 2],
            u_knots: &[0.0, 1.0],
            v_knots: &[0.0, 1.0],
            knot_type: KnotType::Unspecified,
            weights: Some(&[1.0; 4]),
            uv_domain: None,
        })
        .unwrap();
        let surface = Surface::from(net.clone());
        let line = |z: f64| {
            let c = NurbCurve::new(
                vec![CPoint::new(0.2, 0.3, z, NOW), CPoint::new(0.7, 0.6, z, NOW)],
                1,
                vec![0.0, 0.0, 1.0, 1.0],
            )
            .unwrap();
            Curve::from(BSplineCurve::from_nurb(c, 3, false))
        };
        let (curve, uv) = (line(4.2e-7), line(0.0));
        let b = Brep::new();
        let face = |net_bound| FaceA {
            b: &b,
            fa: FaceId::from_index(0),
            surface: &surface,
            net: net.clone(),
            net_bound,
        };
        let tied =
            |a: &FaceA<'_>, reach| gap_within(&k, a, &curve, &uv, [0.0, 1.0], reach, 1e-9).unwrap();
        assert!(tied(&face(0.0), 5e-6));
        assert!(!tied(&face(0.0), 1e-7));
        assert!(!tied(&face(5e-6), 5e-6));
    }

    /// A box past the net's domain by more than the extraction's snapping (a boundary
    /// piece running across a seam, or off the face) has no bound.
    #[test]
    fn a_box_past_the_net_has_no_bound() {
        use crate::nurbs::b_spline_curve::KnotType;
        use crate::nurbs::b_spline_surface::{BSplineSurfaceForm, CanonicalSurfaceData};
        let net = BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 1,
            v_degree: 1,
            control_points: &[
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(1.0, 1.0, 0.0),
            ],
            form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &[2, 2],
            v_multiplicities: &[2, 2],
            u_knots: &[0.0, 1.0],
            v_knots: &[0.0, 1.0],
            knot_type: KnotType::Unspecified,
            weights: Some(&[1.0; 4]),
            uv_domain: None,
        })
        .unwrap();
        let plane = Implicit::Plane {
            origin: crate::math::Vec3::ZERO,
            normal: crate::math::Vec3::Z,
        };
        let inside = Extent2d::from_bounds(0.25, 0.25, 0.75, 0.75);
        let on = net_bound_over(&net, &inside, &plane).unwrap();
        assert!((0.0..=1e-13).contains(&on), "{on:e}");
        let past = Extent2d::from_bounds(0.25, 0.25, 1.01, 0.75);
        assert_eq!(net_bound_over(&net, &past, &plane), None);
    }

    /// r4 B8: the sub-patch whose bound is taken is A's own surface. A cubic net in u with
    /// an interior knot at 0.5 and a box starting 1.9e-8 past it: the widened end
    /// (0.5 − 1.1e-8) is outside the extraction's snapping (1e-8) but within the knot
    /// fixup's 1.2e-8, which `copy_sub_patch` ran and moved the knot by 1.1e-9 without
    /// moving a control point. The cut keeps the knot 0.5 bit for bit; a box whose
    /// widened end falls within the snapping starts at the knot exactly (no
    /// reparametrisation); both cover their boxes and have a bound.
    #[test]
    fn the_cut_keeps_the_nets_knots() {
        use crate::nurbs::b_spline_curve::KnotType;
        use crate::nurbs::b_spline_surface::{BSplineSurfaceForm, CanonicalSurfaceData};
        let points: Vec<Point3> = (0..5)
            .flat_map(|i| {
                (0..2).map(move |j| {
                    let x = f64::from(i) / 4.0;
                    Point3::new(x, f64::from(j), 0.1 * det::sin(3.0 * x))
                })
            })
            .collect();
        let net = BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 3,
            v_degree: 1,
            control_points: &points,
            form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &[4, 1, 4],
            v_multiplicities: &[2, 2],
            u_knots: &[0.0, 0.5, 1.0],
            v_knots: &[0.0, 1.0],
            knot_type: KnotType::Unspecified,
            weights: None,
            uv_domain: None,
        })
        .unwrap();
        let plane = Implicit::Plane {
            origin: crate::math::Vec3::ZERO,
            normal: crate::math::Vec3::Z,
        };
        // past the snapping, inside the fixup's reach
        let near = Extent2d::from_bounds(0.5 + 1.9e-8, 0.25, 0.9, 0.75);
        let lo = near.min().x;
        let wide = lo - 2.0e-8 * (1.0 + lo);
        assert!(0.5 - wide > 1e-8 && 0.5 - wide < 1.2e-8, "{:e}", 0.5 - wide);
        let cut = net_cut(&net, &near).unwrap();
        let (_, _, r, _) = cut.array_sizes();
        let u = &cut.u_knots()[..=r];
        assert_eq!(u.iter().filter(|&&k| k == 0.5).count(), 1, "{u:?}");
        assert!(u[0] <= lo && 0.9 <= u[r], "{u:?}");
        assert!(net_bound_over(&net, &near, &plane).is_some());
        // within the snapping: the cut starts at the knot
        let snapped = Extent2d::from_bounds(0.5 + 2.5e-8, 0.25, 0.9, 0.75);
        let cut = net_cut(&net, &snapped).unwrap();
        assert_eq!(cut.u_knots()[0], 0.5);
        assert!(net_bound_over(&net, &snapped, &plane).is_some());
    }

    /// r5 B9: where A has distinct knots closer than the snapping, the extraction would
    /// snap an end already snapped onto `k_i` again, to an earlier `k_j`, and reparametrise
    /// `[k_j, k_l]` back to `[k_i, k_m]`: a translation (exact for these dyadic knots) whose
    /// knots pass the bitwise check while the patch is A shifted in u (2.0 off A here). A
    /// cubic net with 31 knots 2⁻²⁸ apart, zig-zag points (set without a knot fixup), and
    /// a box whose widened ends fall 8e-9 above `k_3` and `k_25`: the cut is refused, and
    /// any cut that were given would have to be A.
    #[test]
    fn a_cut_whose_ends_the_extraction_would_snap_again_is_refused() {
        use crate::nurbs::b_spline_curve::KnotType;
        use crate::nurbs::b_spline_surface::{BSplineSurfaceForm, CanonicalSurfaceData};
        use crate::nurbs::knots::Side;
        let g = det::powi(2f64, -28);
        let interior: Vec<f64> = (0..31).map(|t| 0.5 + f64::from(t) * g).collect();
        let points: Vec<Point3> = (0..35u32)
            .flat_map(|i| {
                (0..2u32).map(move |j| Point3::new(f64::from(i), f64::from(j), f64::from(i % 2)))
            })
            .collect();
        // built with spaced knots, then the dense ones set without a fixup (borrowed)
        let mut knots = vec![0.0];
        knots.extend((0..31).map(|t| 0.1 + 0.025 * f64::from(t)));
        knots.push(1.0);
        let mut mults = vec![4];
        mults.extend(std::iter::repeat_n(1, 31));
        mults.push(4);
        let base = BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 3,
            v_degree: 1,
            control_points: &points,
            form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &mults,
            v_multiplicities: &[2, 2],
            u_knots: &knots,
            v_knots: &[0.0, 1.0],
            knot_type: KnotType::Unspecified,
            weights: None,
            uv_domain: None,
        })
        .unwrap();
        let mut nurb = base.gw_nurb().unwrap().clone();
        for (k, &x) in nurb.u_knots_mut()[4..4 + 31].iter_mut().zip(&interior) {
            *k = x;
        }
        let net = BSplineSurface::from_nurb(nurb.clone(), true);
        // widened ends within the snapping above k_3 and k_25, outside it above k_2, k_24
        let (kn_i, kn_m) = (interior[3], interior[25]);
        let mut lo = (kn_i + 8.0e-9 + 2.0e-8) / (1.0 - 2.0e-8);
        while lo - 2.0e-8 * (1.0 + lo) < kn_i - g + 1.0e-8 {
            lo += 1e-12;
        }
        let mut hi = (kn_m + 8.0e-9 - 2.0e-8) / (1.0 + 2.0e-8);
        while hi + 2.0e-8 * (1.0 + hi) < kn_m - g + 1.0e-8 {
            hi += 1e-12;
        }
        assert!(lo < hi, "{lo} {hi}");
        let bx = Extent2d::from_bounds(lo, 0.25, hi, 0.75);
        if let Some(cut) = net_cut(&net, &bx) {
            let (_, _, r, _) = cut.array_sizes();
            let (a, b) = (cut.u_knots()[0], cut.u_knots()[r]);
            let worst = (0..=20)
                .map(|t| {
                    let u = a + (b - a) * f64::from(t) / 20.0;
                    let on_a = nurb.eval(u, 0.5, Side::Left, Side::Left).unwrap();
                    let on_cut = cut.eval(u, 0.5, Side::Left, Side::Left).unwrap();
                    (on_a - on_cut).length()
                })
                .fold(0.0f64, f64::max);
            panic!("a cut over [{a}, {b}] was given, {worst:e} off A");
        }
        let plane = Implicit::Plane {
            origin: crate::math::Vec3::ZERO,
            normal: crate::math::Vec3::Z,
        };
        assert_eq!(net_bound_over(&net, &bx, &plane), None);
    }

    /// r6 B10: the extraction takes the net as clamped. On a cubic net with unclamped u
    /// knots `0, 1, …, 11` (valid domain `[3, 8]`; set without a knot fixup), a box whose
    /// widened end snaps onto `k_{r-p} = 8` or `k_p = 3` was cut to a patch that is not A
    /// (1.30 and 1.46 off it), and with these control-point heights the bound over the
    /// upper box was 0.50000006 while A is 0.545 off the plane inside it. Both cuts are
    /// refused; any cut that were given would have to be A.
    #[test]
    fn a_net_with_unclamped_knots_is_not_cut() {
        use crate::nurbs::b_spline_curve::KnotType;
        use crate::nurbs::b_spline_surface::{BSplineSurfaceForm, CanonicalSurfaceData};
        use crate::nurbs::knots::Side;
        let z = [0.0, 0.0, 0.0, -1.0, 1.0, -1.0, 0.0, 0.0];
        let points: Vec<Point3> = (0..8u32)
            .flat_map(|i| {
                (0..2u32).map(move |j| Point3::new(f64::from(i), f64::from(j), z[i as usize]))
            })
            .collect();
        let base = BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 3,
            v_degree: 1,
            control_points: &points,
            form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &[4, 1, 1, 1, 1, 4],
            v_multiplicities: &[2, 2],
            u_knots: &[0.0, 0.2, 0.4, 0.6, 0.8, 1.0],
            v_knots: &[0.0, 1.0],
            knot_type: KnotType::Unspecified,
            weights: None,
            uv_domain: None,
        })
        .unwrap();
        let mut nurb = base.gw_nurb().unwrap().clone();
        let (_, _, r, _) = nurb.array_sizes();
        assert_eq!(r, 11);
        for (i, k) in nurb.u_knots_mut()[..=r].iter_mut().enumerate() {
            *k = i as f64;
        }
        let net = BSplineSurface::from_nurb(nurb.clone(), true);
        let plane = Implicit::Plane {
            origin: crate::math::Vec3::ZERO,
            normal: crate::math::Vec3::Z,
        };
        let hi = (8.0 - 5e-9 - 2e-8) / (1.0 + 2e-8);
        let lo = (3.0 + 5e-9 + 2e-8) / (1.0 - 2e-8);
        for (a, b) in [(5.0, hi), (lo, 6.0)] {
            let bx = Extent2d::from_bounds(a, 0.25, b, 0.75);
            if let Some(cut) = net_cut(&net, &bx) {
                let (_, _, cr, _) = cut.array_sizes();
                let (ca, cb) = (cut.u_knots()[0], cut.u_knots()[cr]);
                let worst = (0..=40)
                    .map(|t| {
                        let u = ca + (cb - ca) * f64::from(t) / 40.0;
                        let on_a = nurb.eval(u, 0.5, Side::Left, Side::Left).unwrap();
                        let on_cut = cut.eval(u, 0.5, Side::Left, Side::Left).unwrap();
                        (on_a - on_cut).length()
                    })
                    .fold(0.0f64, f64::max);
                let bound = net_bound_over(&net, &bx, &plane);
                panic!("box [{a}, {b}]: a cut over [{ca}, {cb}] was given, {worst:e} off A, bound {bound:?}");
            }
            assert_eq!(net_bound_over(&net, &bx, &plane), None);
        }
    }

    /// A cubic × linear net of 8 × 2 points at heights `z` (one per u row), built clamped
    /// and then given the u knots `u` without a knot fixup (borrowed).
    fn cubic_net_with_u_knots(u: &[f64; 12], z: &[f64; 8]) -> (BSplineSurface, NurbSurface) {
        use crate::nurbs::b_spline_curve::KnotType;
        use crate::nurbs::b_spline_surface::{BSplineSurfaceForm, CanonicalSurfaceData};
        let points: Vec<Point3> = (0..8u32)
            .flat_map(|i| {
                (0..2u32).map(move |j| Point3::new(f64::from(i), f64::from(j), z[i as usize]))
            })
            .collect();
        let base = BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 3,
            v_degree: 1,
            control_points: &points,
            form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &[4, 1, 1, 1, 1, 4],
            v_multiplicities: &[2, 2],
            u_knots: &[0.0, 0.2, 0.4, 0.6, 0.8, 1.0],
            v_knots: &[0.0, 1.0],
            knot_type: KnotType::Unspecified,
            weights: None,
            uv_domain: None,
        })
        .unwrap();
        let mut nurb = base.gw_nurb().unwrap().clone();
        let (_, _, r, _) = nurb.array_sizes();
        assert_eq!(r, 11);
        nurb.u_knots_mut()[..=r].copy_from_slice(u);
        (BSplineSurface::from_nurb(nurb.clone(), true), nurb)
    }

    /// The largest `|A.z|` over the box at 101 × 5 parameters, for a panic's diagnostic only.
    fn sampled_height(nurb: &NurbSurface, bx: &Extent2d) -> f64 {
        use crate::nurbs::knots::Side;
        let (lo, hi) = (bx.min(), bx.max());
        (0..=100)
            .flat_map(|s| (0..=4).map(move |t| (s, t)))
            .filter_map(|(s, t)| {
                let u = lo.x + (hi.x - lo.x) * f64::from(s) / 100.0;
                let v = lo.y + (hi.y - lo.y) * f64::from(t) / 4.0;
                nurb.eval(u, v, Side::Left, Side::Left).ok()
            })
            .fold(0.0f64, |m, p| m.max(p.z.abs()))
    }

    /// r7 B11: knots that are clamped but not non-decreasing (`0⁴, 0.6, 0.4, 0.7, 0.8, 1⁴`)
    /// break the extraction's insertion ratios in `[0, 1]`, and the bitwise knot check
    /// matches them in order; the review measured a bound of 1.6949e-4 against A 1.6980e-4
    /// off the plane inside such a box. The net is not cut.
    #[test]
    fn a_net_with_decreasing_knots_is_not_cut() {
        let u = [0.0, 0.0, 0.0, 0.0, 0.6, 0.4, 0.7, 0.8, 1.0, 1.0, 1.0, 1.0];
        let z = [0.3, -0.2, 1.0, 0.5, -0.7, 0.2, 0.9, -0.4];
        let (net, nurb) = cubic_net_with_u_knots(&u, &z);
        let plane = Implicit::Plane {
            origin: crate::math::Vec3::ZERO,
            normal: crate::math::Vec3::Z,
        };
        for (a, b) in [(-5e-9, 0.6), (0.3, 0.9), (0.0, 1.0)] {
            let bx = Extent2d::from_bounds(a, 0.0, b, 1.0);
            if net_cut(&net, &bx).is_some() {
                let bound = net_bound_over(&net, &bx, &plane);
                let height = sampled_height(&nurb, &bx);
                panic!("box [{a}, {b}]: a cut was given, bound {bound:?}, A sampled {height:e}");
            }
            assert_eq!(net_bound_over(&net, &bx, &plane), None);
        }
    }

    /// A net whose knot range overflows (`(−1e308)⁴, −1, 0, 1, 2, (1e308)⁴`): finite,
    /// non-decreasing and clamped, but `1e308 − (−1e308)` is infinite, so an insertion's
    /// ratio over the end span is 0 and the cut is not the net. The net is not cut.
    #[test]
    fn a_net_whose_knot_range_overflows_is_not_cut() {
        let (lo, hi) = (-1e308, 1e308);
        let u = [lo, lo, lo, lo, -1.0, 0.0, 1.0, 2.0, hi, hi, hi, hi];
        let z = [0.3, -0.2, 1.0, 0.5, -0.7, 0.2, 0.9, -0.4];
        let (net, nurb) = cubic_net_with_u_knots(&u, &z);
        let plane = Implicit::Plane {
            origin: crate::math::Vec3::ZERO,
            normal: crate::math::Vec3::Z,
        };
        for (a, b) in [(-0.5, 0.5), (-1.0, 2.0), (0.25, 0.75)] {
            let bx = Extent2d::from_bounds(a, 0.0, b, 1.0);
            if net_cut(&net, &bx).is_some() {
                let bound = net_bound_over(&net, &bx, &plane);
                let height = sampled_height(&nurb, &bx);
                panic!("box [{a}, {b}]: a cut was given, bound {bound:?}, A sampled {height:e}");
            }
            assert_eq!(net_bound_over(&net, &bx, &plane), None);
        }
    }

    /// The net certified is the face's own: a plain B-spline face whose knots are closer
    /// than the knot fixup's 1.2e-8 (`0⁴, 0.2, 0.4, 0.4 + 5e-9, 0.8, 1⁴`) keeps them bit
    /// for bit (`clone` would spread them, moving the surface without its bound).
    #[test]
    fn the_net_of_a_face_keeps_its_knots() {
        let u = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.2,
            0.4,
            0.4 + 5e-9,
            0.8,
            1.0,
            1.0,
            1.0,
            1.0,
        ];
        let z = [0.3, -0.2, 1.0, 0.5, -0.7, 0.2, 0.9, -0.4];
        let (net, _) = cubic_net_with_u_knots(&u, &z);
        let (of, bound) = net_of(&Surface::from(net)).unwrap();
        assert_eq!(bound, 0.0);
        let knots = of.gw_nurb().unwrap().u_knots();
        assert_eq!(knots.get(..12), Some(&u[..]), "{knots:?}");
    }

    /// r7 B11: a start knot of multiplicity `p + 2` (`0⁵, 0.4, 0.6, 0.8, 1⁴`): the first
    /// control point has no support, but the evaluator still returns it at exactly `u = 0`,
    /// and the cut starts at the second one, so the bound missed A's point at the domain
    /// end (review: 4.342e-5 against 6.482e-5). The same at both ends. The net is not cut.
    #[test]
    fn a_net_with_an_end_knot_above_degree_plus_one_is_not_cut() {
        let z = [0.3, -0.2, 1.0, 0.5, -0.7, 0.2, 0.9, -0.4];
        let start = [0.0, 0.0, 0.0, 0.0, 0.0, 0.4, 0.6, 0.8, 1.0, 1.0, 1.0, 1.0];
        let both = [0.0, 0.0, 0.0, 0.0, 0.0, 0.4, 0.6, 1.0, 1.0, 1.0, 1.0, 1.0];
        let plane = Implicit::Plane {
            origin: crate::math::Vec3::ZERO,
            normal: crate::math::Vec3::Z,
        };
        for u in [start, both] {
            let (net, nurb) = cubic_net_with_u_knots(&u, &z);
            for (a, b) in [(-5e-9, 0.0), (0.0, 0.37), (0.55, 1.0)] {
                let bx = Extent2d::from_bounds(a, 0.25, b, 0.75);
                if net_cut(&net, &bx).is_some() {
                    let bound = net_bound_over(&net, &bx, &plane);
                    let height = sampled_height(&nurb, &bx);
                    panic!("knots {u:?} box [{a}, {b}]: a cut was given, bound {bound:?}, A sampled {height:e}");
                }
                assert_eq!(net_bound_over(&net, &bx, &plane), None);
            }
        }
    }

    /// r8 N6: the knot guard holds in v too. The transposed net (linear in u, cubic in v
    /// with 8 points) with v knots `0⁵, 0.4, 0.6, 0.8, 1⁴`, set without a knot fixup, is
    /// not cut.
    #[test]
    fn a_net_with_an_end_knot_above_degree_plus_one_in_v_is_not_cut() {
        use crate::nurbs::b_spline_curve::KnotType;
        use crate::nurbs::b_spline_surface::{BSplineSurfaceForm, CanonicalSurfaceData};
        let z = [0.3, -0.2, 1.0, 0.5, -0.7, 0.2, 0.9, -0.4];
        let points: Vec<Point3> = (0..2u32)
            .flat_map(|i| {
                (0..8u32).map(move |j| Point3::new(f64::from(i), f64::from(j), z[j as usize]))
            })
            .collect();
        let base = BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 1,
            v_degree: 3,
            control_points: &points,
            form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &[2, 2],
            v_multiplicities: &[4, 1, 1, 1, 1, 4],
            u_knots: &[0.0, 1.0],
            v_knots: &[0.0, 0.2, 0.4, 0.6, 0.8, 1.0],
            knot_type: KnotType::Unspecified,
            weights: None,
            uv_domain: None,
        })
        .unwrap();
        let mut nurb = base.gw_nurb().unwrap().clone();
        let (_, _, _, s) = nurb.array_sizes();
        assert_eq!(s, 11);
        let v = [0.0, 0.0, 0.0, 0.0, 0.0, 0.4, 0.6, 0.8, 1.0, 1.0, 1.0, 1.0];
        nurb.v_knots_mut()[..=s].copy_from_slice(&v);
        let net = BSplineSurface::from_nurb(nurb, true);
        let plane = Implicit::Plane {
            origin: crate::math::Vec3::ZERO,
            normal: crate::math::Vec3::Z,
        };
        for (a, b) in [(-5e-9, 0.0), (0.0, 0.37), (0.55, 1.0)] {
            let bx = Extent2d::from_bounds(0.25, a, 0.75, b);
            assert!(
                net_cut(&net, &bx).is_none(),
                "box v [{a}, {b}]: a cut was given"
            );
            assert_eq!(net_bound_over(&net, &bx, &plane), None);
        }
    }

    /// r7 M1: an interior knot of multiplicity `p + 1` (`0⁴, 0.5⁴, 1⁴`) is a valid clamped
    /// net, and its cut is A's, but the Bézier decomposition fails on it. That is no
    /// bound (a refusal, the pair goes down today's path), not an error of the boolean.
    #[test]
    fn a_bound_that_cannot_be_made_is_a_refusal() {
        let u = [0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0];
        let z = [0.3, -0.2, 1.0, 0.5, -0.7, 0.2, 0.9, -0.4];
        let (net, _) = cubic_net_with_u_knots(&u, &z);
        let plane = Implicit::Plane {
            origin: crate::math::Vec3::ZERO,
            normal: crate::math::Vec3::Z,
        };
        let bx = Extent2d::from_bounds(0.3, 0.0, 0.9, 1.0);
        assert!(net_cut(&net, &bx).is_some());
        assert_eq!(net_bound_over(&net, &bx, &plane), None);
    }

    /// The fixture of `tests/wr_614_coincident_strip_crossing.rs`
    /// (`curved_strip_join_union_is_one_valid_solid`): the body and the kept part, read
    /// with every fix on.
    fn curved_strip_join(k: &mut Kernel) -> (Brep, Brep) {
        use crate::geom::attribute::AttributeStore;
        use crate::topology::api_files::read_brep_from_file;
        use crate::topology::brep::p10::TopologyEnv;
        use crate::topology::topology::NotifyRecords;
        let mut load = |bytes: &[u8]| {
            let fresh = Brep::new();
            let mut store = AttributeStore::new();
            let mut records = NotifyRecords::new();
            let key_of = |e| fresh.owner_identity(e);
            let mut env = TopologyEnv {
                all_attributes: &[],
                attributes: &mut store,
                key_of: &key_of,
                records: &mut records,
                next_key: 1 << 50,
            };
            let mut b =
                read_brep_from_file(k, Some(bytes.to_vec()), false, false, &mut env).unwrap();
            b.refresh_cached_topology();
            b
        };
        let body = load({ static FILE: ::std::sync::OnceLock<Vec<u8>> = ::std::sync::OnceLock::new(); FILE.get_or_init(|| ::std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/curved_strip_join_body.smb")).unwrap()).as_slice() });
        let kept = load({ static FILE: ::std::sync::OnceLock<Vec<u8>> = ::std::sync::OnceLock::new(); FILE.get_or_init(|| ::std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/curved_strip_join_kept.smb")).unwrap()).as_slice() });
        (body, kept)
    }

    /// The drop decided on the fixture's real intersection list (the kernel's test seam
    /// runs [`drop_strip_crossings`] on a copy of it where the union's topology intersector
    /// calls it): the dropped curve C goes at the intersector's tolerance 5e-6 (one
    /// interval), and at 1e-7, above every certified quantity (C's interval starts where
    /// C leaves E, on E: MEASURED the strip's enclosure 9.8e-11, C's gap 2.7e-11 and N's
    /// piece's gap 1.38e-8, each plus the net's bound `ε` 1.21e-8, all below 2.6e-8), and
    /// stays (none) when any one check refuses:
    /// - at 1e-8 (below the net's bound `ε`, MEASURED 1.21e-8): the strip's enclosure and
    ///   other checks refuse (likewise);
    /// - at 5e-6 with 1 added to the strip's enclosure ([`strip_within`]), to C's gap or
    ///   to N's piece's gap ([`gap_within`]), or with a synthetic interval end on N at the
    ///   middle of its piece ([`Strip::other_event_on`]).
    ///
    /// The union itself goes on with the real drop at the real tolerance.
    ///
    /// Since `det` calls the libm crate (#13866) the join's surface/surface intersection no
    /// longer makes C: the face pairs that are not coincident hold 31 curve intervals where
    /// they held 32 (MEASURED; `det::sin` and `det::cos` alone account for it), so no run
    /// finds a curve to drop and every run drops none. The union is the same body either way
    /// (MEASURED 14 faces, 36 edges and 24 vertices with C dropped and without C), which is
    /// what the drop is for: C is no event (module docs). The refusals each run checked are
    /// held by the unit tests above on their own fixtures.
    #[test]
    fn the_strip_drop_keeps_the_curve_when_a_check_refuses() {
        use crate::boolean::api_brep::boolean_union;
        use crate::kernel::{StripProbeRun, UpstreamFixes};
        let mut k = Kernel {
            fixes: UpstreamFixes::all(),
            ..Kernel::default()
        };
        let (body, kept) = curved_strip_join(&mut k);
        let run = |tol: f64, extra: [f64; 3], event_on_n: bool| StripProbeRun {
            tol,
            extra,
            event_on_n,
        };
        let runs = vec![
            run(5e-6, [0.0; 3], false),
            run(1e-7, [0.0; 3], false),
            run(1e-8, [0.0; 3], false),
            run(5e-6, [1.0, 0.0, 0.0], false),
            run(5e-6, [0.0, 1.0, 0.0], false),
            run(5e-6, [0.0, 0.0, 1.0], false),
            run(5e-6, [0.0; 3], true),
        ];
        k.strip_probe.lock().unwrap().runs = runs;
        let joined = boolean_union(&mut k, body, kept).unwrap();
        let dropped = core::mem::take(&mut k.strip_probe.lock().unwrap().dropped);
        assert_eq!(dropped, [0; 7]);
        assert_eq!(
            (
                joined.face_list().len(),
                joined.edge_list().len(),
                joined.vertex_list().len()
            ),
            (14, 36, 24)
        );
    }

    /// A body read from its `.smb` bytes with every fix on, as [`curved_strip_join`]'s.
    fn read_fixture(k: &mut Kernel, bytes: &[u8]) -> Brep {
        use crate::geom::attribute::AttributeStore;
        use crate::topology::api_files::read_brep_from_file;
        use crate::topology::brep::p10::TopologyEnv;
        use crate::topology::topology::NotifyRecords;
        let fresh = Brep::new();
        let mut store = AttributeStore::new();
        let mut records = NotifyRecords::new();
        let key_of = |e| fresh.owner_identity(e);
        let mut env = TopologyEnv {
            all_attributes: &[],
            attributes: &mut store,
            key_of: &key_of,
            records: &mut records,
            next_key: 1 << 50,
        };
        let mut b = read_brep_from_file(k, Some(bytes.to_vec()), false, false, &mut env).unwrap();
        b.refresh_cached_topology();
        b
    }

    /// tangency-labs/solidcraft#15417: the drop on the joins of the added material of a G2
    /// round to the body at the boss's foot (the fixtures of
    /// `tests/wr_614_coincident_strip_crossing.rs`, `g2_band_join_union_is_one_valid_solid`),
    /// decided on each join's real intersection list (the kernel's test seam). The round A
    /// leaves the boss's cylinder B at third order along its contact edge, and the
    /// surface/surface curve of A and B runs inside the band where A lies within the
    /// tolerance of B.
    /// - G2 6: the curve runs from A's corner X at one end of the round (z = −24), which an
    ///   earlier boolean of the same build left 4.9e-3 off the contact line, on a 0.116 long
    ///   edge between X and the contact line, to A's edge N at the other end (z = 0),
    ///   1.3e-3 from the contact edge's end V there. E is two edges (that short edge and the contact edge), each with the
    ///   cylinder's coincident piece across it: the strip beside both is certified and the
    ///   curve (one interval) dropped. With 1 added to the strip's enclosure, none.
    /// - G2 7.5: E is one edge, whose trim on A is kept 2D: its hulls are those of a 3D copy,
    ///   and the curve's two intervals in A are dropped. With 1 added, none.
    /// - G2 6 with the boss at its constructed radius (tangency-labs/solidcraft#35485): the
    ///   curve leaves A's edge N0 at the round's top, comes back to it within the tolerance
    ///   after 3.3e-3 and runs to N at the foot. Neither of its two intervals in A bounds a
    ///   strip alone (the first has no candidate, the second's piece of N0 holds the first's
    ///   ends); as one run, joined on N0 inside the piece the event check reads, they are
    ///   certified beside the contact edge and both dropped. With 1 added, none.
    #[test]
    fn a_strip_beside_a_chain_of_edges_or_a_2d_trim_is_dropped() {
        use crate::boolean::api_brep::boolean_union;
        use crate::kernel::{StripProbeRun, UpstreamFixes};
        let joins: [(&[u8], &[u8], usize); 3] = [
            (
                { static FILE: ::std::sync::OnceLock<Vec<u8>> = ::std::sync::OnceLock::new(); FILE.get_or_init(|| ::std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/g2_band_join_body_6.smb")).unwrap()).as_slice() },
                { static FILE: ::std::sync::OnceLock<Vec<u8>> = ::std::sync::OnceLock::new(); FILE.get_or_init(|| ::std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/g2_band_join_kept_6.smb")).unwrap()).as_slice() },
                1,
            ),
            (
                { static FILE: ::std::sync::OnceLock<Vec<u8>> = ::std::sync::OnceLock::new(); FILE.get_or_init(|| ::std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/g2_band_join_body_7_5.smb")).unwrap()).as_slice() },
                { static FILE: ::std::sync::OnceLock<Vec<u8>> = ::std::sync::OnceLock::new(); FILE.get_or_init(|| ::std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/g2_band_join_kept_7_5.smb")).unwrap()).as_slice() },
                2,
            ),
            (
                { static FILE: ::std::sync::OnceLock<Vec<u8>> = ::std::sync::OnceLock::new(); FILE.get_or_init(|| ::std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/g2_band_join_body_6_built_radius.smb")).unwrap()).as_slice() },
                { static FILE: ::std::sync::OnceLock<Vec<u8>> = ::std::sync::OnceLock::new(); FILE.get_or_init(|| ::std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/g2_band_join_kept_6_built_radius.smb")).unwrap()).as_slice() },
                2,
            ),
        ];
        for (body, kept, want) in joins {
            let mut k = Kernel {
                fixes: UpstreamFixes::all(),
                ..Kernel::default()
            };
            let body = read_fixture(&mut k, body);
            let kept = read_fixture(&mut k, kept);
            let run = |extra: [f64; 3]| StripProbeRun {
                tol: 5e-6,
                extra,
                event_on_n: false,
            };
            k.strip_probe.lock().unwrap().runs = vec![run([0.0; 3]), run([1.0, 0.0, 0.0])];
            boolean_union(&mut k, body, kept).unwrap();
            let dropped = core::mem::take(&mut k.strip_probe.lock().unwrap().dropped);
            assert_eq!(dropped, [want, 0]);
        }
    }
}
