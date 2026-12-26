// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A rational patch on a sphere stored with its definition (not upstream): the
//! sphere's centre and radius. Every point of its net is on that sphere, so its offset
//! is exact: the net scaled about the centre onto the concentric sphere.
//!
//! Not in the pinned upstream: the SolidCraft fork's `source/SMLib/inc/SmBallPatch.h`,
//! `source/SMLib/src/SmBallPatch.cpp`, `SmSurfTypes.h`, `SmSurface::ReadFromDB`'s
//! dispatch and `SmDatabaseIO::IsValidType` (tangency-labs/smlib@f8e6709, smlib#79 step
//! 4c). The blend corner's Ball ([`crate::blend::blend_corner::ball`]) makes one (WR-697),
//! and the file reader reads one.
//!
//! | Rust                                  | Fork                                         |
//! |---------------------------------------|----------------------------------------------|
//! | [`BallPatch`]                         | `SmBallPatch`                                |
//! | [`BallPatch::create`]                 | `SmBallPatch::Create`                        |
//! | [`BallPatch::net`]                    | the `SmBSplineSurface` base                  |
//! | [`BallPatch::centre`], [`BallPatch::radius`] | `GetCentre`, `GetRadius`              |
//! | [`BallPatch::approx_eq`]              | `operator==`                                 |
//! | [`BallPatch::copy`]                   | `Copy`                                       |
//! | `normal_side` (private)               | `NormalSide`                                 |
//! | [`BallPatch::offset_collapses`]       | `OffsetCollapses`                            |
//! | [`BallPatch::create_offset_surface`]  | `CreateOffsetSurface`                        |
//! | [`BallPatch::transform`]              | `Transform`                                  |
//! | [`BallPatch::read_from_db`]           | `ReadFromDB` (the writer: `topology::geometry_write`) |
//! | [`BallPatch::is_kind_of`]             | `IsKindOf`                                   |
//! | [`BallPatch::is_on_sphere`]           | `IsOnSphere` (efb8007; no SMLib caller), by [`crate::eval::sphere`] |
//! | [`BallPatch::is_curve_on_sphere`]     | not in the fork: `IsOnSphere`'s certificate on a curve (#2357) |
//! | [`BallPatch::move_centre`]            | `Transform`'s centre                         |
//! | [`BallPatch::create_certified`]       | the capi import's ball patch (`smlib_flat.cpp` `FlatToBrepData`, bc814a5, smlib#102) |
//! | [`ON_SPHERE_REL_TOL`]                 | `kBallPatchRelTol` (`smlib_flat.cpp`, bc814a5) |
//! | [`BALL_PATCH_TYPE`]                   | `SmBallPatch_TYPE`                           |
//!
//! Deviations: out-params are return values. `IsOnSphere`'s tolerance is not the fork's
//! `rel_tol ((R + |C|) max W)^2`, which grows with the centre's distance from the origin
//! and admits a net millimetres off a sphere far from it: here it is `rel_tol (R max W)^2`
//! plus a forward error bound of computing each coefficient, the one certificate of
//! [`crate::eval::sphere`] (#2357). `SmDatabaseIO::IsValidType` is a debug-build
//! assertion only (not ported for any type). The fork's b439d73 notes that the shell's
//! exact offset of a Ball patch is later put on a tangent-extended B-spline
//! (`GetCreateExtendedSurface`), which no longer carries the sphere (WR-728); here a ball
//! patch with its pole (a side collapsed to a point) is extended as a ball patch on the
//! same sphere (`Surface::extended_sides`). No
//! recursion: the reader reads its net as a plain B-spline record, inside the surface
//! dispatcher's nesting count.
pub(crate) use ::solidcore_geometry4::surface::ball_patch::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::eval;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::p2::ControlPointForm;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// `SmBallPatch`: a rational B-spline patch every point of which is on the sphere of
/// centre `C` and radius `R` (its net is exact, not an approximation); `(C, R)` is its
/// definition, recorded where it is made. Its offset by `d` along its normal is the same
/// patch scaled about `C` by `(R + s d) / R` (`s = +1` where its normal points away from
/// `C`, `-1` towards it), its weights unchanged; it collapses when `R + s d` is not
/// positive. A rigid or uniformly scaled transform moves `(C, R)` with the net.
#[derive(Debug, Clone)]
pub struct BallPatch {
    /// The net (the `SmBSplineSurface` base).
    pub net: BSplineSurface,
    /// `m_sCentre`.
    pub centre: Point3,
    /// `m_dRadius`.
    pub radius: f64,
}

impl BallPatch {
    /// `SmBallPatch::Create`: the patch `net` (copied) on the sphere of centre `centre`
    /// and radius `radius`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] (`SM_ERR_INVALID_INPUT`, named) for a radius not
    /// finite and positive or a centre not finite, and for a net not rational or with a
    /// weight not positive; those of the net's control points.
    pub fn create(net: &BSplineSurface, centre: Point3, radius: f64) -> Result<Self> {
        if !radius.is_finite()
            || !positive(radius)
            || !centre.x.is_finite()
            || !centre.y.is_finite()
            || !centre.z.is_finite()
        {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a ball patch's sphere has a finite centre and a finite, positive radius",
            ));
        }
        let cpn = net.control_point_net()?;
        if !net.is_rational() || cpn.weights.len() != cpn.points.len() {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a ball patch's net is rational",
            ));
        }
        if cpn.weights.iter().any(|&w| !positive(w)) {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a ball patch's net has positive weights",
            ));
        }
        Ok(Self {
            net: net.copy(),
            centre,
            radius,
        })
    }

    /// A patch from data that carries a net and its definition (the fork's capi import of
    /// an `SMLIB_FLAT_SURFACE_BALL_PATCH` face, `FlatToBrepData`, bc814a5): `net` is taken
    /// as the patch on the sphere of centre `centre` and radius `radius` only when
    /// [`Self::is_on_sphere`] certifies it at [`ON_SPHERE_REL_TOL`]; then [`Self::create`].
    /// An importer calls this, never [`Self::create`], for a definition it did not make.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] (`SM_ERR_INVALID_INPUT`, as the import sets it for every
    /// failure) for a net not certified on the sphere, and for any error of the certificate
    /// or of [`Self::create`].
    pub fn create_certified(net: &BSplineSurface, centre: Point3, radius: f64) -> Result<Self> {
        let refused = |reason: &'static str| SolidError::invalid_input(OP_CERTIFIED, reason);
        match Self::is_on_sphere(net, centre, radius, ON_SPHERE_REL_TOL) {
            Ok(true) => {}
            Ok(false) => return Err(refused("the net is not on its definition's sphere")),
            Err(_) => return Err(refused("the net's sphere certificate failed")),
        }
        Self::create(net, centre, radius)
            .map_err(|_| refused("the definition is not a ball patch's"))
    }

    /// `IsOnSphere` (the fork's efb8007): whether every point of `net` is on the sphere of
    /// centre `centre` and radius `radius`, decided on the net, not at sample points, by the
    /// one certificate [`eval::sphere::surface_on_sphere`] (its tolerance `rel_tol (R max W)^2`
    /// past the rounding of computing each coefficient, not the fork's). `false` for a net the
    /// certificate refuses: off the sphere, not finite, or not rational; a radius that is not
    /// finite and positive.
    ///
    /// # Errors
    ///
    /// None: a net without NURB data is not rational, so `false`.
    pub fn is_on_sphere(
        net: &BSplineSurface,
        centre: Point3,
        radius: f64,
        rel_tol: f64,
    ) -> Result<bool> {
        if !net.is_rational() {
            return Ok(false);
        }
        // (never taken: `is_rational` is false without a NURB, and the form is there whenever
        // the NURB is)
        let Some(form) = surface_form(net) else {
            return Ok(false);
        };
        Ok(eval::sphere::surface_on_sphere(&form, xyz(centre), radius, rel_tol).is_ok())
    }

    /// Whether every point of `curve` is on the sphere of centre `centre` and radius
    /// `radius`: [`Self::is_on_sphere`]'s certificate on a curve (not in the fork; the Ball's
    /// loop, #2357), [`eval::sphere::curve_on_sphere`].
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a curve without NURB data.
    pub fn is_curve_on_sphere(
        curve: &BSplineCurve,
        centre: Point3,
        radius: f64,
        rel_tol: f64,
    ) -> Result<bool> {
        // the caller's curve
        let form = curve_form(curve).ok_or_else(|| {
            SolidError::surface(OP_CURVE_ON_SPHERE, SurfaceFailure::CurveWithoutNurb)
        })?;
        Ok(eval::sphere::curve_on_sphere(&form, xyz(centre), radius, rel_tol).is_ok())
    }

    /// The net (the `SmBSplineSurface` base): every evaluation of the patch is its net's.
    #[must_use]
    pub const fn net(&self) -> &BSplineSurface {
        &self.net
    }

    /// The net, mutably (the `SmBSplineSurface` base's inherited edits: they keep the
    /// sphere, as the fork's do).
    pub fn net_mut(&mut self) -> &mut BSplineSurface {
        &mut self.net
    }

    /// `GetCentre`.
    #[must_use]
    pub const fn centre(&self) -> Point3 {
        self.centre
    }

    /// `GetRadius`.
    #[must_use]
    pub const fn radius(&self) -> f64 {
        self.radius
    }

    /// `operator==` past `SmBSplineSurface::operator==` (the net's): the same centre and
    /// radius, compared exactly.
    #[must_use]
    pub fn approx_eq(&self, other: &Self) -> bool {
        self.net.approx_eq(&other.net)
            && self.radius == other.radius
            && self.centre.x == other.centre.x
            && self.centre.y == other.centre.y
            && self.centre.z == other.centre.z
    }

    /// `Copy`: a copy of the net with the same definition.
    #[must_use]
    pub fn copy(&self) -> Self {
        Self {
            net: self.net.copy(),
            centre: self.centre,
            radius: self.radius,
        }
    }

    /// An exact copy whose net shares nothing with this one's (an evaluation copy).
    #[must_use]
    pub fn clone_exact(&self) -> Self {
        Self {
            net: self.net.clone_exact(),
            centre: self.centre,
            radius: self.radius,
        }
    }

    /// `SmBallPatch_TYPE`.
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        BALL_PATCH_TYPE
    }

    /// `"SmBallPatch_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmBallPatch_TYPE"
    }

    /// `"SmBallPatch"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmBallPatch"
    }

    /// `IsKindOf`: this type, or the net's (`SmBSplineSurface` and its bases).
    ///
    /// # Errors
    ///
    /// Those of the net's `IsKindOf`.
    pub fn is_kind_of(&self, t: i64) -> Result<bool> {
        if t == BALL_PATCH_TYPE {
            return Ok(true);
        }
        self.net.is_kind_of(t)
    }

    /// `Transform`: a rigid motion, with at most a uniform scale; the centre moves as the
    /// net's points (a point curve at it, transformed alike) and the radius scales.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a scale that is not uniform and positive; those of the point curve's
    /// and the net's transforms.
    pub fn transform(&mut self, rotate_n_move: &Axis2Placement, scale: Option<Vec3>) -> Result<()> {
        self.transform_notifying(rotate_n_move, scale, &mut |_| Ok(()))
    }

    /// [`BallPatch::transform`] with the edit notifications of the net's transform
    /// ([`BSplineSurface::transform_notifying`]) sent through `notify`.
    ///
    /// # Errors
    ///
    /// Those of [`BallPatch::transform`] and of `notify`.
    pub fn transform_notifying(
        &mut self,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        notify: &mut EditNotify<'_>,
    ) -> Result<()> {
        let mut factor = 1.0;
        if let Some(sc) = scale {
            #[allow(clippy::neg_cmp_op_on_partial_ord)] // the fork's NaN-refusing test
            if !are_same(sc.x, sc.y) || !are_same(sc.x, sc.z) || !(sc.x > EFF_ZERO) {
                return Err(SolidError::surface(
                    OP_TRANSFORM,
                    SurfaceFailure::ScaleNotUniform,
                ));
            }
            factor = sc.x;
        }
        self.centre = Self::move_centre(self.centre, rotate_n_move, scale)?;
        self.radius *= factor;
        self.net.transform_notifying(rotate_n_move, scale, notify)
    }

    /// `Transform`'s centre: `centre` moved as a net's points move (a point curve at it,
    /// transformed alike), so a definition that keeps the sphere moves it to the same bits
    /// as the patch's own.
    ///
    /// # Errors
    ///
    /// Those of the point curve's transform.
    pub fn move_centre(
        centre: Point3,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<Point3> {
        let mut c = BSplineCurve::create_point_curve(centre)?;
        c.transform(rotate_n_move, scale)?;
        c.evaluate_point(c.natural_interval().min())
    }

    /// `ReadFromDB`: the definition (the centre and the radius), then the net's
    /// `SmBSplineSurface` record, made a patch by [`Self::create`].
    ///
    /// # Errors
    ///
    /// `SM_ERR` for an ASCII definition that could not be read; those of the binary
    /// reads, the net's reader and [`Self::create`] (a bad definition is refused).
    pub fn read_from_db(db: &mut DatabaseReader, version: u64) -> Result<Self> {
        let mut values = [0.0_f64; 4];
        if db.file_type() == FileType::Ascii {
            let st = db
                .in_stream_mut()
                .ok_or_else(|| SolidError::surface(OP_READ, SurfaceFailure::NoInputStream))?;
            let mut read = true;
            for v in &mut values {
                match st.extract_double() {
                    Some(x) => *v = x,
                    None => read = false,
                }
            }
            db.go_to_next_line();
            if !read || db.in_stream().is_none_or(InputStream::fail) {
                // "its definition could not be read": the file's record
                return Err(SolidError::surface(
                    OP_READ,
                    SurfaceFailure::BallDefinitionUnreadable,
                ));
            }
        } else {
            let v = db.read_doubles(4)?;
            for (x, &y) in values.iter_mut().zip(&v) {
                *x = y;
            }
        }
        let net = BSplineSurface::read_from_db(db, version)?;
        let [x, y, z, radius] = values;
        Self::create(&net, Point3::new(x, y, z), radius)
    }
}
