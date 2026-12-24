// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::station` has in this crate, besides all that the crates below have under this name.


use std::borrow::Cow;
use std::sync::Arc;

use super::interval::Ivl;
use super::series::{inv_sqrt_scalar, GnScalar, InvSqrtSeries, Ser, Trunc, VSer, MAX_K, MAX_S, V3};
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
pub use crate::nurbs::curve_enclosure::knot;
pub use crate::nurbs::curve_enclosure::span;
pub use crate::nurbs::curve_enclosure::{ders_basis_into, MAX_STACK_DEG};
use crate::nurbs::math::NOW;

/// `sm_Partials`: a face's partial derivatives at a point, `P[a][b] = d^(a+b) S / du^a dv^b`
/// for `a + b <=` the order asked for (`a, b <= MAX_K`).
#[derive(Clone, Debug)]
pub struct Partials<T> {
    stride: usize,
    p: Vec<V3<T>>,
}

impl<T: GnScalar> PartialEq for Partials<T> {
    fn eq(&self, other: &Self) -> bool {
        if self.stride == other.stride {
            return self.p == other.p;
        }
        let n = self.stride.max(other.stride);
        for a in 0..n {
            for b in 0..n {
                if self.at(a, b) != other.at(a, b) {
                    return false;
                }
            }
        }
        true
    }
}

impl<T: GnScalar> Default for Partials<T> {
    fn default() -> Self {
        Self::with_order(MAX_K)
    }
}

impl<T: GnScalar> Partials<T> {
    /// A zero-initialized partials table sized for orders up to `lk` (clamped to `MAX_K`).
    #[must_use]
    pub fn with_order(lk: usize) -> Self {
        let stride = lk.min(MAX_K) + 1;
        let z = V3 {
            x: T::of(0.0),
            y: T::of(0.0),
            z: T::of(0.0),
        };
        Self {
            stride,
            p: vec![z; stride * stride],
        }
    }

    fn grow_to(&mut self, new_stride: usize) {
        let z = V3 {
            x: T::of(0.0),
            y: T::of(0.0),
            z: T::of(0.0),
        };
        let mut next = vec![z; new_stride * new_stride];
        for a in 0..self.stride {
            for b in 0..self.stride {
                if let (Some(&v), Some(slot)) = (
                    self.p.get(a * self.stride + b),
                    next.get_mut(a * new_stride + b),
                ) {
                    *slot = v;
                }
            }
        }
        self.stride = new_stride;
        self.p = next;
    }

    /// `P[a][b]` (0 past `MAX_K`).
    #[must_use]
    pub fn at(&self, a: usize, b: usize) -> V3<T> {
        let z = V3 {
            x: T::of(0.0),
            y: T::of(0.0),
            z: T::of(0.0),
        };
        if a >= self.stride || b >= self.stride {
            return z;
        }
        self.p.get(a * self.stride + b).copied().unwrap_or(z)
    }

    /// Sets `P[a][b]` (ignored past `MAX_K`).
    pub fn set(&mut self, a: usize, b: usize, v: V3<T>) {
        if a > MAX_K || b > MAX_K {
            return;
        }
        if a >= self.stride || b >= self.stride {
            self.grow_to(MAX_K + 1);
        }
        if let Some(x) = self.p.get_mut(a * self.stride + b) {
            *x = v;
        }
    }
}

/// `sm_Nurbs`: a NURBS surface's data, for its partials at any `(u, v)`: a point outside the
/// knots' range is on the analytic continuation of the end span (a plane goes on as the
/// plane, a cylinder's arc as its circle), the face's own surface beyond its trimmed domain.
#[derive(Clone, Debug, PartialEq)]
pub struct Nurbs {
    /// Degree in u.
    pub p: usize,
    /// Degree in v.
    pub q: usize,
    /// Control points in u.
    pub nu: usize,
    /// Control points in v.
    pub nv: usize,
    /// The full u knot vector.
    pub u: Vec<f64>,
    /// The full v knot vector.
    pub v: Vec<f64>,
    /// The homogeneous control points `(x w, y w, z w, w)`, u-major.
    pub pw: Vec<f64>,
}

impl Nurbs {

    pub fn pw_at(&self, i: usize) -> f64 {
        self.pw.get(i).copied().unwrap_or(f64::NAN)
    }
}
