// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::run_out` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend6::blend::run_out::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::carried_face::{face_normal_at, plane_normal};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::blend::straight_wedge::{straight_along, straight_wedge, StraightWedge};
use crate::error::SolidError;
use crate::eval::Frame;
use crate::geom::tol::{brep_approx_tol_3d, brep_zone_tol_3d, SmallTopoType};
use crate::math::det;
use crate::math::Vec2;
use crate::math::EFF_ZERO;
use crate::prism::profile::{halves, height, point_of, Region2, H2};
use crate::prism::sheet::planar_face_regions;
use crate::query::api_queries::face_bounding_box;
use crate::query::brep::{calculate_bounding_box, BoundingBoxOptions};
use crate::query::face::p1::point_on_face;
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, vertex, EdgeId, FaceId, VertexId};
use crate::{Brep, Kernel, Point3, Result, Vec3};

#[cfg(test)]
pub mod tests {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::primitive::api_primitives::create_box;

    /// The wedge of `b`'s edge from (0, 0, 10) to (18, 0, 10), and its top face (z = 10) with
    /// the direction into it.
    fn top_front(k: &Kernel, b: &mut Brep) -> Result<(StraightWedge, FaceId, Vec3)> {
        let near = |p: Point3, q: Point3| (p - q).length() < 1e-9;
        let (a, z) = (Point3::new(0.0, 0.0, 10.0), Point3::new(18.0, 0.0, 10.0));
        let mut found = None;
        for e in b.edges().ids().collect::<Vec<_>>() {
            let (Some(s), Some(t)) = (edge::start_vertex(b, e)?, edge::end_vertex(b, e)?) else {
                continue;
            };
            let (p, q) = (vertex::point(b, s)?, vertex::point(b, t)?);
            if (near(p, a) && near(q, z)) || (near(p, z) && near(q, a)) {
                found = Some(e);
            }
        }
        let e = found.ok_or_else(|| SolidError::invalid_input("test", "no top front edge"))?;
        let w = straight_wedge(k, b, e, 1e-9)?
            .ok_or_else(|| SolidError::invalid_input("test", "no wedge"))?;
        let i = usize::from(w.normals[0].z < 0.5);
        Ok((w, w.faces[i], w.into[i]))
    }

    /// A short excursion between the samples of `is_linear` does not cover the line.
    #[test]
    fn straight_span_requires_the_whole_curve() -> Result<()> {
        use crate::curve::curve::Curve;
        use crate::nurbs::b_spline_curve::BSplineCurve;
        use crate::nurbs::crv_basic::Curve as NurbCurve;
        use crate::nurbs::math::{CPoint, NOW};
        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::new(0.0, 0.0, 0.0), 18.0, 10.0, 10.0)?;
        let (w, _, _) = top_front(&k, &mut b)?;
        let span = |b: &Brep| line_span(Span::Certified, &k, b, w.edge, w.start, w.along, 1e-9);
        assert!(span(&b)?.is_some());
        for height in [0.0, 0.01] {
            let controls = [0.0, 0.4, 0.415, 0.43, 1.0]
                .into_iter()
                .enumerate()
                .map(|(i, t)| {
                    let p = w.start + (w.end - w.start) * t;
                    CPoint::new(p.x, if i == 2 { height } else { 0.0 }, p.z, NOW)
                })
                .collect();
            let knots = vec![0.0, 0.0, 0.4, 0.415, 0.43, 1.0, 1.0];
            let spline = NurbCurve::new(controls, 1, knots).unwrap();
            let curve = Curve::from(BSplineCurve::from_nurb(spline, 3, false));
            b.edge_mut(w.edge)?.interval = curve.natural_interval();
            b.edge_mut(w.edge)?.curve = Some(curve);
            assert_eq!(span(&b)?.is_some(), height == 0.0, "bend {height}");
            assert!(line_span(Span::Obstacle, &k, &b, w.edge, w.start, w.along, 1e-9)?.is_some());
        }
        Ok(())
    }

    /// Trimming to an end just past a knot can drop the sliver between them.
    /// That must neither hide a straight edge nor take a bent one for straight.
    #[test]
    fn trim_snapping_does_not_change_straightness() -> Result<()> {
        use crate::curve::curve::Curve;
        use crate::nurbs::b_spline_curve::BSplineCurve;
        use crate::nurbs::crv_basic::Curve as NurbCurve;
        use crate::nurbs::math::{CPoint, NOW};
        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::new(0.0, 0.0, 0.0), 18.0, 10.0, 10.0)?;
        let (w, _, _) = top_front(&k, &mut b)?;
        let carrier = |points: &[(f64, f64)], knots: Vec<f64>| {
            let controls = points
                .iter()
                .map(|&(t, y)| {
                    let p = w.start + (w.end - w.start) * t;
                    CPoint::new(p.x, y, p.z, NOW)
                })
                .collect();
            let spline = NurbCurve::new(controls, 1, knots).unwrap();
            Curve::from(BSplineCurve::from_nurb(spline, 3, false))
        };
        let own = carrier(&[(0.0, 0.0), (1.0, 0.0)], vec![0.0, 0.0, 1.0, 1.0]).natural_interval();
        for eps in [1e-12, 1e-10, 1e-9, 1e-8, 1e-7] {
            let knot = 1.0 - eps;
            // The bulge is within the edge, the tail past its end.
            for (bulge, tail) in [(0.0, 0.0), (3.0, 0.0), (0.0, 3.0)] {
                let curve = carrier(
                    &[(0.0, 0.0), (0.5, bulge), (knot, 0.0), (2.0, tail)],
                    vec![0.0, 0.0, 0.5, knot, 2.0, 2.0],
                );
                b.edge_mut(w.edge)?.interval = own;
                b.edge_mut(w.edge)?.curve = Some(curve);
                let short = edge::create_trimmed_nurbs_curve(&k, &b, w.edge)?
                    .is_some_and(|part| part.natural_interval().max() < own.max());
                assert!(short || eps > 1e-12, "the fixture lost its snap");
                let on = |need| -> Result<bool> {
                    let span = line_span(need, &k, &b, w.edge, w.start, w.along, 1e-9)?;
                    Ok(span.is_some())
                };
                let got = [on(Span::Certified)?, on(Span::Obstacle)?];
                if tail == 0.0 {
                    assert_eq!(got, [bulge == 0.0; 2], "eps {eps} bulge {bulge}");
                } else if short {
                    // The dropped sliver was not read: guarded, not proved.
                    assert_eq!(got, [false, true], "eps {eps} tail {tail}");
                }
            }
        }
        Ok(())
    }

    /// The contact line 1 mm in from an 18 mm box's top front edge, from x = 1 to x = 17, is
    /// held by the top face whole; with a 0.2 mm pocket across it at x 8.4 to 8.6, between the
    /// whole millimetres the line was once tried at, it is not. A band as wide as the face (its
    /// contact line on the face's far edge, 10 mm in) still fits, as on the face; one 0.1 mm
    /// wider does not.
    #[test]
    fn an_opening_across_the_contact_line_between_whole_millimetres_is_found() -> Result<()> {
        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::new(0.0, 0.0, 0.0), 18.0, 10.0, 10.0)?;
        let (w, face, into) = top_front(&k, &mut b)?;
        assert!(holds_contact_line(
            &k,
            &mut b,
            &w,
            face,
            into,
            [1.0, 17.0],
            1.0,
            1e-9
        )?);
        let line = |b: &mut Brep, reach: f64| {
            holds_contact_line(&k, b, &w, face, into, [1.0, 17.0], reach, 1e-9)
        };
        assert!(line(&mut b, 10.0)?);
        assert!(!line(&mut b, 10.1)?);

        let pocket = create_box(&mut k, Point3::new(8.4, 0.5, 9.0), 0.2, 1.0, 2.0)?;
        let mut cut = crate::boolean::api_brep::boolean(
            &mut k,
            b,
            pocket,
            crate::geom::a_object::BooleanOperation::Difference,
        )?
        .result;
        let (w, face, into) = top_front(&k, &mut cut)?;
        // the top face still holds the line at every whole millimetre: only the whole line
        // meets the pocket
        for x in 1..=17 {
            let p = Point3::new(f64::from(x), 1.0, 10.0);
            assert!(point_on_face(&k, &mut cut, face, p, 1e-9)?.is_some(), "{x}");
        }
        assert!(!holds_contact_line(
            &k,
            &mut cut,
            &w,
            face,
            into,
            [1.0, 17.0],
            1.0,
            1e-9
        )?);
        Ok(())
    }

    /// A slab through `origin` along the normal `x × y`, between levels -10 and 0.
    fn slab(origin: Point3, x: Vec3, y: Vec3) -> BackingSlab {
        BackingSlab {
            origin,
            x,
            y,
            rect: [[-50.0, -50.0], [50.0, -50.0], [50.0, 50.0], [-50.0, 50.0]],
            levels: [-10.0, 0.0],
            shift: x.cross(y) * 10.0,
        }
    }

    #[test]
    fn a_box_is_a_prism_along_its_edges_and_not_askew() -> Result<()> {
        let mut k = Kernel::default();
        let b = create_box(&mut k, Point3::new(0.0, 0.0, 0.0), 10.0, 10.0, 10.0)?;
        // along z: four walls straight, the top and bottom at the slab's two levels
        let along_z = slab(
            Point3::new(0.0, 0.0, 10.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        assert!(slab_is_prism(&k, &b, &along_z)?);
        // tilted between x and z: the walls stray across it, the caps are not square to it
        let h = 0.5_f64.sqrt();
        let askew = slab(
            Point3::new(10.0, 0.0, 10.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(-h, 0.0, h),
        );
        assert!(!slab_is_prism(&k, &b, &askew)?);
        // along z, but levels that miss the box's top and bottom: not this slab's prism
        let shifted = slab(
            Point3::new(0.0, 0.0, 12.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        assert!(!slab_is_prism(&k, &b, &shifted)?);
        Ok(())
    }

    /// A box turned about x so that its top edge leans `lean` across z.
    fn leaning_box(k: &mut Kernel, lean: f64) -> Result<Brep> {
        use crate::topology::proto_topology::p1::api_transform::{api_rotate, TransformObject};
        let mut b = create_box(k, Point3::new(0.0, 0.0, 0.0), 10.0, 10.0, 10.0)?;
        let degrees = det::asin(lean / 10.0).to_degrees();
        let (o, x) = (Point3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
        api_rotate(k, Some(TransformObject::Brep(&mut b)), o, x, degrees)?;
        Ok(b)
    }

    #[test]
    fn a_leaning_box_is_a_prism_only_within_its_own_tolerance() -> Result<()> {
        let mut k = Kernel::default();
        let along_z = slab(
            Point3::new(0.0, 0.0, 10.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        let upright = leaning_box(&mut k, 0.0)?;
        let zone = brep_zone_tol_3d(&k, &upright, SmallTopoType::default());
        assert!(zone > 0.0 && zone < 1e-3, "{zone}");
        // leaning a thousandth of its tolerance: its walls moved along z still meet within it
        let slight = leaning_box(&mut k, zone * 1e-3)?;
        assert!(slab_is_prism(&k, &slight, &along_z)?);
        // leaning fifty times its tolerance: its walls moved past the face by the slab's
        // depth would open a gap wider than the tolerance the part keeps
        let leaning = leaning_box(&mut k, zone * 50.0)?;
        assert!(!slab_is_prism(&k, &leaning, &along_z)?);
        Ok(())
    }

    /// #30526: a flat end face narrower than the chamfer that meets a curved cylinder at a sharp
    /// concave crease (not tangentially) must not be planned by [`plan_past_narrow_ends`].
    #[test]
    fn narrow_end_meeting_curved_boss_at_sharp_crease_is_not_run_out() -> Result<()> {
        use crate::primitive::api_primitives::create_cylinder;
        use crate::topology::brep::mirror::transform_matrix;

        let mut k = Kernel::default();
        let shaft = create_box(&mut k, Point3::new(-6.5, -6.75, -33.0), 13.0, 13.5, 29.0)?;
        let mut rod = create_cylinder(&mut k, Point3::new(0.0, 0.0, -7.5), 7.5, 15.0)?;
        let rot = [
            [0.0, 0.0, -1.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        transform_matrix(&mut k, &mut rod, &rot, true)?;
        let mut part = crate::boolean::api_brep::boolean(
            &mut k,
            rod,
            shaft,
            crate::geom::a_object::BooleanOperation::Union,
        )?
        .result;
        // Find the four upright edges at x = +-6.5, y = +-6.75.
        let mut upright = Vec::new();
        for e in part.edges().ids().collect::<Vec<_>>() {
            let (Some(s), Some(t)) = (edge::start_vertex(&part, e)?, edge::end_vertex(&part, e)?)
            else {
                continue;
            };
            let (p, q) = (vertex::point(&part, s)?, vertex::point(&part, t)?);
            if (p.x - q.x).abs() < 1e-9 && (p.y - q.y).abs() < 1e-9 && (p.z - q.z).abs() > 20.0 {
                upright.push(e);
            }
        }
        assert_eq!(upright.len(), 4);
        for d in [0.45, 0.7, 1.0] {
            let planned =
                plan_past_narrow_ends(&k, &mut part, &upright, RunOutKind::Chamfer, &[d; 4])?;
            assert!(
                planned.is_none(),
                "d={d}: sharp concave boss crease must not trigger plan_past_narrow_ends"
            );
        }
        Ok(())
    }

    /// A narrow flat end face tangent to a cylinder still qualifies for [`plan_past_narrow_ends`]
    /// even when its raw surface plane normal points inward (opposite to its outward face normal).
    #[test]
    fn narrow_end_tangent_to_cylinder_with_inward_raw_plane_normal_is_run_out() -> Result<()> {
        use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
        use crate::primitive::api_primitives::create_cylinder;
        use crate::topology::face::p1::swap_uv;
        use crate::topology::face::p2::outer_faceuse;

        let mut k = Kernel::default();
        // Cylinder centered at (0, 0) of radius 5, height 10, unioned with a tangent tab extending
        // to x = 6 across y in [-5, 5]. Swap UV on the y = +5 flat tangent face so its raw plane
        // normal points inward (outer faceuse = OrientType::Opposite) while the y = -5 face keeps
        // an outward raw plane normal (OrientType::Same).
        let cyl = create_cylinder(&mut k, Point3::new(0.0, 0.0, 0.0), 5.0, 10.0)?;
        let tab = create_box(&mut k, Point3::new(0.0, -5.0, 0.0), 6.0, 10.0, 10.0)?;
        let mut part = crate::boolean::api_brep::boolean(
            &mut k,
            cyl,
            tab,
            crate::geom::a_object::BooleanOperation::Union,
        )?
        .result;
        let tol = brep_zone_tol_3d(&k, &part, SmallTopoType::default());
        let mut flipped_one = false;
        for f in part.faces().ids().collect::<Vec<_>>() {
            let Some(n) = plane_normal(&k, &part, f, tol)? else {
                continue;
            };
            if n.y.abs() < 0.99 {
                continue;
            }
            if !flipped_one {
                swap_uv(&k, &mut part, f)?;
                flipped_one = true;
            }
        }
        assert!(flipped_one, "expected tangent flat side face");
        let mut saw_inward_raw_normal = false;
        for f in part.faces().ids().collect::<Vec<_>>() {
            let Some(n) = plane_normal(&k, &part, f, tol)? else {
                continue;
            };
            if n.y.abs() < 0.99 {
                continue;
            }
            if let Some(fu) = outer_faceuse(&part, f)? {
                if part.faceuse(fu)?.orientation == OrientType::Opposite {
                    saw_inward_raw_normal = true;
                }
            }
        }
        assert!(
            saw_inward_raw_normal,
            "test setup must include a tangent flat face whose raw plane normal points inward"
        );
        // Chamfering the top horizontal edge at (x = 6, y in [-5, 5], z = 10) with distance 7
        // (wider than the 6 mm flat end faces y = +-5) must trigger run-out past both tangent
        // flat ends — including the one whose raw plane normal points inward.
        let mut top_front = None;
        for e in part.edges().ids().collect::<Vec<_>>() {
            let (Some(s), Some(t)) = (edge::start_vertex(&part, e)?, edge::end_vertex(&part, e)?)
            else {
                continue;
            };
            let (p, q) = (vertex::point(&part, s)?, vertex::point(&part, t)?);
            if (p.x - 6.0).abs() < 1e-6
                && (q.x - 6.0).abs() < 1e-6
                && (p.z - 10.0).abs() < 1e-6
                && (q.z - 10.0).abs() < 1e-6
            {
                top_front = Some(e);
            }
        }
        let top_front =
            top_front.ok_or_else(|| SolidError::invalid_input("test", "no top edge"))?;
        let w = straight_wedge(&k, &mut part, top_front, tol)?
            .ok_or_else(|| SolidError::invalid_input("test", "no wedge"))?;
        // Check narrow_end_into_curve directly on BOTH y = +5 and y = -5 flat tangent faces.
        let mut checked_inward = false;
        let mut checked_outward = false;
        for (v, at) in w.vertices.into_iter().zip([w.start, w.end]) {
            for f in vertex::faces(&part, v)? {
                if w.faces.contains(&f) {
                    continue;
                }
                let Some(n) = plane_normal(&k, &part, f, tol)? else {
                    continue;
                };
                if n.y.abs() < 0.99 {
                    continue;
                }
                assert!(
                    narrow_end_into_curve(&k, &mut part, &w, f, at, n, 7.0, tol)?,
                    "narrow flat end tangent to cylinder must qualify regardless of raw plane sign"
                );
                let fu = outer_faceuse(&part, f)?
                    .ok_or_else(|| SolidError::invalid_input("test", "no outer faceuse"))?;
                if part.faceuse(fu)?.orientation == OrientType::Opposite {
                    checked_inward = true;
                } else {
                    checked_outward = true;
                }
            }
        }
        assert!(checked_inward && checked_outward);
        Ok(())
    }
}
