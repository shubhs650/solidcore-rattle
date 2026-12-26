// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::shared_profile` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::blend::fillet_section::shared_profile::*;
use crate::methods::*;

use super::series::{GnScalar, Ser, Trunc};
use super::station::{as_b_spline, surface_partials, vec3, Nurbs};
use crate::error::Result;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::math::gamma;
use crate::surface::implicit::{lies_on, Implicit};
use crate::surface::surface::{Surface, SurfaceKind};

/// Methods of [`SharedProfile`] that need more than its own crate has.
pub trait SharedProfileInGeometry8: Sized {
    fn of(
        k: &Kernel,
        faces: [&Surface; 2],
        sides: [f64; 2],
        feet: &[[f64; 4]],
        tol: f64,
    ) -> Result<Option<Self>>;
}

impl SharedProfileInGeometry8 for SharedProfile {
    /// The shared profile of `faces`, the ball on their sides `sides` (along their normals),
    /// where the feet `feet` (the unknowns at stations along the blend, at least one) run at
    /// equal profile parameters within the length `tol`. `None` where the supports have no
    /// shared profile, the ball is inside one tube and outside the other, or the feet do not
    /// run so.
    ///
    /// # Errors
    ///
    /// Those of reading the supports' NURBS forms and of the Bezier decomposition.
    fn of(
        k: &Kernel,
        faces: [&Surface; 2],
        sides: [f64; 2],
        feet: &[[f64; 4]],
        tol: f64,
    ) -> Result<Option<Self>> {
        let [f0, f1] = faces;
        // (a blend's form is its net, not the surface)
        let blend = |s: &Surface| matches!(s.kind(), SurfaceKind::ProceduralBlend(_));
        let Some(&[u0, v0, u1, v1]) = feet.first() else {
            return Ok(None);
        };
        if blend(f0) || blend(f1) {
            return Ok(None);
        }
        let (Some(b0), Some(b1)) = (as_b_spline(k, f0)?, as_b_spline(k, f1)?) else {
            return Ok(None);
        };
        let (n0, n1) = (Nurbs::of(&b0)?, Nurbs::of(&b1)?);
        for (d0, d1) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
            // (each pairing reads and proves both nets whole)
            k.check_cancelled(OP)?;
            let (Some(t0), Some(t1)) = (Tube::read(&n0, d0), Tube::read(&n1, d1)) else {
                continue;
            };
            let Some(n) = common_normal(&t0, &t1) else {
                continue;
            };
            let (Some(p0), Some(p1)) = (Profile::of(&n0, d0, n), Profile::of(&n1, d1, n)) else {
                continue;
            };
            // the branch the feet run on, where only one of the two maps holds at them all
            // (on a profile short enough in its parameter both may: the branch is then not
            // known from the feet)
            let maps = [false, true].map(|reversed| p0.onto(&p1, reversed));
            let mut fits = maps.into_iter().flatten().filter_map(|(slope, shift)| {
                let shared = Self {
                    across: across(n).map(|e| [e.x, e.y, e.z]),
                    at: [d0, 2 + d1],
                    slope,
                    shift,
                    scale: t0.rho,
                };
                feet.iter()
                    .all(|x| shared.holds_at(x, tol))
                    .then_some(shared)
            });
            let (Some(shared), None) = (fits.next(), fits.next()) else {
                continue;
            };
            // the second support is proved on a tube of the first's plane and radius
            let (h, rho) = (t0.centre.dot(n), t0.rho);
            let mut proved = true;
            for (form, tube) in [(&b0, &t0), (&b1, &t1)] {
                proved = proved
                    && match tube.on(n, h, rho) {
                        Some(i) => lies_on(form, &i)?,
                        None => false,
                    };
            }
            if !proved {
                continue;
            }
            // the ball inside both tubes or outside both (a tube's normal keeps its sense)
            let mut outside = [false; 2];
            let rows = outside.iter_mut().zip(faces).zip(sides);
            for (((out, face), side), (tube, [u, v])) in
                rows.zip([(&t0, [u0, v0]), (&t1, [u1, v1])])
            {
                let p = surface_partials(k, face, Point2::new(u, v), 1)?;
                let normal = vec3(p.at(1, 0)).cross(vec3(p.at(0, 1)));
                *out = normal.dot(tube.outward(vec3(p.at(0, 0)))) * side > 0.0;
            }
            let [a, b] = outside;
            if a == b {
                return Ok(Some(shared));
            }
        }
        Ok(None)
    }
}
