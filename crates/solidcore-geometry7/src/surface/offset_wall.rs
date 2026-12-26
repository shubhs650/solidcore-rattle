// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::offset_wall` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::offset_wall::*;

use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};
use crate::nurbs::srf_tool::p1::{extract_patch, insert_knots};
use crate::offset::construction::sheets::certified_offset;
use crate::surface::bspline_coincide::{
    certify_nurbs_full_coincidence_map, certify_nurbs_within_tolerance,
};
use crate::surface::face_surface::FaceSurface;
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::offset_definition::OffsetDefinition;
use crate::surface::procedural_blend::BlendRef;
use crate::surface::surface::{Surface, SurfaceKind};

/// The distance between two analytic surfaces that are offsets of one another, in closed form:
/// parallel planes (the distance between them), coaxial cones of one half-angle, cylinders among
/// them (the distance between their lines, `|r_b - r_a| / sqrt(1 + tan^2)` at one point of the
/// axis), concentric spheres (`|R_a - R_b|`), and tori of one centre, axis and major radius
/// (`|r_a - r_b|`). Parallel and on one line or point within the kernel's angular and zone
/// tolerances, as [`crate::surface::face_pair_cylinder::facing_cylinders`] reads coaxial
/// cylinders. `None` for two surfaces that are not, or not both analytic, or one on the other.
#[must_use]
pub fn analytic_thickness(k: &Kernel, a: &Surface, b: &Surface) -> Option<f64> {
    analytic_wall(k, a, b).map(|(t, _)| t)
}

/// [`analytic_thickness`], with how far the two surfaces are from exactly aligned, as the terms
/// of a bound on how far the wall's thickness departs from it over a span `s` (mm):
/// `offset + slope s`. `offset` is how far the centres or lines lie apart (and the tori's ring
/// radii differ), `slope` the sine of the angle between the normals or axes (and the cones'
/// tangents' difference). Both are 0 for surfaces aligned exactly.
pub fn analytic_wall(k: &Kernel, a: &Surface, b: &Surface) -> Option<(f64, [f64; 2])> {
    let (ia, ib) = (
        AnalyticSupport::of(a)?.implicit(),
        AnalyticSupport::of(b)?.implicit(),
    );
    let tol = k.tolerances;
    let sin_tol = det::sin(tol.ang_tol_rad());
    let zone = tol.zone_tol_3d;
    let parallel = |x: Vec3, y: Vec3| x.cross(y).length() <= sin_tol;
    let thickness: (f64, [f64; 2]) = match (ia, ib) {
        (
            Implicit::Plane {
                origin: oa,
                normal: na,
            },
            Implicit::Plane {
                normal: nb,
                origin: ob,
            },
        ) if parallel(na, nb) => ((ob - oa).dot(na).abs(), [0.0, na.cross(nb).length()]),
        (
            Implicit::Cone {
                origin: oa,
                axis: aa,
                radius: ra,
                tan_angle: ta,
            },
            Implicit::Cone {
                origin: ob,
                axis: ab,
                radius: rb,
                tan_angle: tb,
            },
        ) if parallel(aa, ab) && (ob - oa).cross(aa).length() <= zone => {
            // b's radius along a's axis, measured from a's origin: rb + tb ((oa - ob) . ab) + s tb h
            let s = if aa.dot(ab) < 0.0 { -1.0 } else { 1.0 };
            if (s * tb - ta).abs() > sin_tol {
                return None;
            }
            let rb_at_oa = rb + tb * (oa - ob).dot(ab);
            (
                (rb_at_oa - ra).abs() / (1.0 + ta * ta).sqrt(),
                [
                    (ob - oa).cross(aa).length(),
                    aa.cross(ab).length() + (s * tb - ta).abs(),
                ],
            )
        }
        (
            Implicit::Sphere {
                centre: ca,
                radius: ra,
            },
            Implicit::Sphere {
                centre: cb,
                radius: rb,
            },
        ) if (ca - cb).length() <= zone => ((ra - rb).abs(), [(ca - cb).length(), 0.0]),
        (
            Implicit::Torus {
                centre: ca,
                axis: aa,
                major: ma,
                minor: na,
            },
            Implicit::Torus {
                centre: cb,
                axis: ab,
                major: mb,
                minor: nb,
            },
        ) if (ca - cb).length() <= zone && parallel(aa, ab) && (ma - mb).abs() <= zone => (
            (na - nb).abs(),
            [(ca - cb).length() + (ma - mb).abs(), aa.cross(ab).length()],
        ),
        _ => return None,
    };
    let (t, terms) = thickness;
    (t.is_finite() && t > zone).then_some((t, terms))
}

/// Whether `s`'s net lies within a proved bound of the definition it keeps (its
/// [`Surface::certified_bound`]): true where it keeps none. A blend or offset sheet built with
/// "Certify geometry" off states a sampled bound, and a weld bead's shaped end states one that is
/// never proved: neither may enter a wall's bound as proved.
#[must_use]
pub fn kept_bound_proved(s: &Surface) -> bool {
    !s.offset_definition()
        .is_some_and(OffsetDefinition::is_uncertified)
        && !matches!(s.procedural_blend(), Some(BlendRef::Procedural(pb)) if pb.is_uncertified())
        && !s
            .procedural_blend()
            .and_then(|b| b.foot_blend())
            .is_some_and(crate::blend::foot_blend::FootBlendDefinition::is_uncertified)
}

/// A certified sheet's definition, when the sheet's net was proved against it (not sampled).
pub fn definition(s: &Surface) -> Option<&OffsetDefinition> {
    s.offset_definition().filter(|d| !d.is_uncertified())
}
