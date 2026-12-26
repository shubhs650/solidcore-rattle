// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Whether a surface is a plane, cylinder, cone, sphere or torus within a tolerance, and which
//! one: a query for the exact algorithms (analytic intersections, blends, offsets), so that a
//! face held as a NURBS (as many STEP files and older designs hold every face) takes them like
//! a face held as its analytic surface. The surface is never changed.
//!
//! A surface of one of those kinds answers with its own numbers. A NURBS form is sampled on a
//! grid of points and unit normals, and the candidates are fitted to the samples:
//!
//! - a plane: every normal one direction, every point on the plane through one of them;
//! - a sphere: the point nearest every normal line in the least-squares sense, the mean
//!   distance to it;
//! - a cylinder, cone or torus: these are surfaces of revolution, whose normal lines all meet
//!   the axis. In Plücker coordinates a line `(d, m)` meets the axis `(a, b)` exactly when
//!   `a . m + d . b = 0`, which is linear in the axis, so the axis is the eigenvector of the
//!   least eigenvalue of the normals' 6 x 6 moment matrix (H. Pottmann and T. Randrup,
//!   "Rotational and helical surface approximation for reverse engineering", Computing 60,
//!   1998). Each sample is then a point `(h, rho)` of the meridian, its height along the axis
//!   and its distance from it, and the meridian is fitted by least squares: a line parallel
//!   to the axis (a cylinder), any line (a cone), a circle (a torus).
//!
//! The first candidate, in that order, that holds every sample within the screening tolerance
//! with numbers within [`NUMBERS_REL`] of the form's size names the kind. Where the form has
//! that kind's standard structure (rational quadratic circles), [`AnalyticSupport::derive`]
//! reads the exact numbers and frame off its control
//! points; otherwise the fitted numbers stand. Either is then proved on the form: [`lies_on`]
//! (the form is the shape to the rounding of its stored points, `exact`), or, failing that,
//! every point of a grid of at least four samples per control point and direction within the
//! caller's tolerance of it.
//!
//! Upstream: none (not upstream).
//!
//! | Rust                 | Upstream |
//! |----------------------|----------|
//! | [`analytic_of`]      | (none)   |
//! | [`analytic_of_form`] | (none)   |
//! | [`Recognised`]       | (none)   |
//!
//! Deviations: none (no upstream counterpart). No recursion.
pub(crate) use ::solidcore_geometry5::surface::recognise::*;

use crate::error::{Result, SolidError};
use crate::geom::matrix::Matrix;
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::knots::Side;
use crate::surface::implicit::{lies_on, plane_of_net, AnalyticSupport, Implicit, SupportKind};
use crate::surface::surface::Surface;

/// A recognised analytic surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Recognised {
    /// The surface's implicit form: its kind and numbers.
    pub implicit: Implicit,
    /// Whether the surface is that analytic surface to the rounding of its stored points (an
    /// analytic surface, or a NURBS form proved by [`lies_on`]); otherwise it is within the
    /// tolerance asked for at every sample checked.
    pub exact: bool,
    /// The analytic support with its frame, where the surface has one: an analytic surface's
    /// own, or the one [`AnalyticSupport::derive`] reads off a NURBS form of the standard
    /// structure (proved by [`lies_on`]). [`AnalyticSupport::build`] makes it the analytic
    /// surface on the form's own parametrisation. `implicit` is then this support's.
    pub support: Option<AnalyticSupport>,
}

/// A form's samples: its points, the unit normals where it has one (not at a pole or apex,
/// where a first derivative vanishes and the cross product is rounding), the points' centroid
/// and the diagonal of their box.
pub struct Samples {
    pub points: Vec<Vec3>,
    pub normals: Vec<(Vec3, Vec3)>,
    pub centroid: Vec3,
    pub size: f64,
}

impl Samples {

    /// Whether every sample point is within `tol` of `a`.
    fn holds(&self, a: &Implicit, tol: f64) -> bool {
        self.points.iter().all(|p| at_most(a.distance(*p), tol))
    }

    /// Whether `a`'s numbers are within [`NUMBERS_REL`] of the samples' scale (see the
    /// constant's derivation): a plane's origin is a sample point, the rest are a centre or
    /// axis point measured from the samples' centroid, and the radii.
    fn sane(&self, a: &Implicit) -> bool {
        let d = NUMBERS_REL * self.size;
        let near = |p: Vec3| (p - self.centroid).length() <= d;
        match a {
            Implicit::Plane { .. } => true,
            Implicit::Sphere { centre, radius } => near(*centre) && *radius <= d,
            Implicit::Cone { origin, radius, .. } => near(*origin) && *radius <= d,
            Implicit::Torus {
                centre,
                major,
                minor,
                ..
            } => near(*centre) && *major <= d && *minor <= d,
        }
    }

    /// The first of a plane, sphere, cylinder, cone or torus that holds every sample within
    /// `tol` and whose numbers are within [`NUMBERS_REL`] of the samples' scale.
    pub fn fit(&self, tol: f64) -> Result<Option<Implicit>> {
        let fits = |a: Implicit| (self.sane(&a) && self.holds(&a, tol)).then_some(a);
        if let Some(a) = self.plane().and_then(fits) {
            return Ok(Some(a));
        }
        if let Some(a) = self.sphere()?.and_then(fits) {
            return Ok(Some(a));
        }
        let Some((origin, axis)) = self.axis()? else {
            return Ok(None);
        };
        for candidate in self.revolved(origin, axis)? {
            if let Some(a) = fits(candidate) {
                return Ok(Some(a));
            }
        }
        Ok(None)
    }

    /// The plane through the middle normal's point, square to it.
    fn plane(&self) -> Option<Implicit> {
        let &(origin, normal) = self.normals.get(self.normals.len() / 2)?;
        Some(Implicit::Plane { origin, normal })
    }

    /// The sphere about the point nearest every normal line (least squares: the sum over the
    /// normals of `I - n n^T` applied to the point equals it applied to the sample), of the
    /// mean distance from it.
    fn sphere(&self) -> Result<Option<Implicit>> {
        let mut m = [0.0_f64; 9];
        let mut rhs = [0.0_f64; 3];
        for &(p, n) in &self.normals {
            let q = (p - self.centroid) * (1.0 / self.size);
            let (nv, qv) = ([n.x, n.y, n.z], [q.x, q.y, q.z]);
            for r in 0..3 {
                for c in 0..3 {
                    let eye = if r == c { 1.0 } else { 0.0 };
                    let e = eye - at(&nv, r) * at(&nv, c);
                    if let Some(x) = m.get_mut(r * 3 + c) {
                        *x += e;
                    }
                    if let Some(x) = rhs.get_mut(r) {
                        *x += e * at(&qv, c);
                    }
                }
            }
        }
        let Some(x) = solve(3, &m, &rhs)? else {
            return Ok(None);
        };
        let centre = self.centroid + Vec3::new(at(&x, 0), at(&x, 1), at(&x, 2)) * self.size;
        let radius = mean(self.points.iter().map(|p| (*p - centre).length()));
        Ok((radius.is_finite() && radius > 0.0).then_some(Implicit::Sphere { centre, radius }))
    }

    /// The axis every normal line meets, least squares (the eigenvector of the normals' line
    /// complex of least eigenvalue): a point of it and its unit direction.
    fn axis(&self) -> Result<Option<(Vec3, Vec3)>> {
        let mut m = [0.0_f64; 36];
        for &(p, n) in &self.normals {
            let q = (p - self.centroid) * (1.0 / self.size);
            let moment = q.cross(n);
            let row = [moment.x, moment.y, moment.z, n.x, n.y, n.z];
            for (r, &x) in row.iter().enumerate() {
                for (c, &y) in row.iter().enumerate() {
                    if let Some(e) = m.get_mut(r * 6 + c) {
                        *e += x * y;
                    }
                }
            }
        }
        let Ok(eig) = Matrix::from_row_major(6, 6, m.to_vec())?.eigen_system_jacobi() else {
            return Ok(None);
        };
        // the eigenvalues ascend: column 0 is the least's
        let v = |r| eig.vectors.at(r, 0);
        let a = Vec3::new(v(0)?, v(1)?, v(2)?);
        let b = Vec3::new(v(3)?, v(4)?, v(5)?);
        let Some((len, axis)) = a.length_and_unit() else {
            return Ok(None);
        };
        // the axis's point nearest the centroid, `a x b / |a|^2`, back in place
        let near = axis.cross(b * (1.0 / len));
        Ok(Some((self.centroid + near * self.size, axis)))
    }

    /// The cylinder, cone and torus about the axis through `origin` along the unit `axis`
    /// that fit the samples' meridian points `(h, rho)` best, in that order.
    fn revolved(&self, origin: Vec3, axis: Vec3) -> Result<Vec<Implicit>> {
        let meridian: Vec<(f64, f64)> = self
            .points
            .iter()
            .map(|p| {
                let d = *p - origin;
                let h = d.dot(axis);
                (h, (d - axis * h).length())
            })
            .collect();
        let mut out = Vec::new();
        // a cylinder: rho constant
        let radius = mean(meridian.iter().map(|m| m.1));
        out.push(Implicit::Cone {
            origin,
            axis,
            radius,
            tan_angle: 0.0,
        });
        // a cone: rho = r + t h, heights and radii scaled by the size
        let s = 1.0 / self.size;
        let mut m = [0.0_f64; 4];
        let mut rhs = [0.0_f64; 2];
        for &(h, rho) in &meridian {
            let row = [1.0, h * s];
            for r in 0..2 {
                for c in 0..2 {
                    if let Some(x) = m.get_mut(r * 2 + c) {
                        *x += at(&row, r) * at(&row, c);
                    }
                }
                if let Some(x) = rhs.get_mut(r) {
                    *x += at(&row, r) * rho * s;
                }
            }
        }
        if let Some(x) = solve(2, &m, &rhs)? {
            out.push(Implicit::Cone {
                origin,
                axis,
                radius: at(&x, 0) * self.size,
                tan_angle: at(&x, 1),
            });
        }
        // a torus: the meridian circle (h - h0)^2 + (rho - R)^2 = r^2, linear as
        // h^2 + rho^2 = 2 h0 h + 2 R rho + c
        let mut m = [0.0_f64; 9];
        let mut rhs = [0.0_f64; 3];
        for &(h, rho) in &meridian {
            let (h, rho) = (h * s, rho * s);
            let row = [2.0 * h, 2.0 * rho, 1.0];
            for r in 0..3 {
                for c in 0..3 {
                    if let Some(x) = m.get_mut(r * 3 + c) {
                        *x += at(&row, r) * at(&row, c);
                    }
                }
                if let Some(x) = rhs.get_mut(r) {
                    *x += at(&row, r) * (h * h + rho * rho);
                }
            }
        }
        if let Some(x) = solve(3, &m, &rhs)? {
            let (h0, major, c) = (at(&x, 0), at(&x, 1), at(&x, 2));
            let minor = (c + h0 * h0 + major * major).sqrt();
            if major > 0.0 && minor.is_finite() && minor > 0.0 {
                out.push(Implicit::Torus {
                    centre: origin + axis * (h0 * self.size),
                    axis,
                    major: major * self.size,
                    minor: minor * self.size,
                });
            }
        }
        Ok(out)
    }
}
