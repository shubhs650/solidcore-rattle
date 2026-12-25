// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A convex blend past the faces it rolls on, trimmed at its creases in place (not
//! upstream): the geometry steps of the fork's `TrimAtCreases`.
//!
//! Not upstream: the SolidCraft fork's `source/SMLib/src/SmFilletOverflow.cpp`
//! (tangency-labs/smlib#79 step 6: 99e57b8, 668fe9f, bacd0bb, 2d4b154, bc8c44d, de5df14 and
//! 8832ead, at 5e8c9c1 on `replay/1.0.1`; WR-695, unconditional since its flag
//! `fillet_overflow_trim_at_creases` was removed). A blend whose rails leave their faces across cliffs keeps its surface, built
//! on the faces continued, and the sharp edge moves: each sheet face is sectioned by the
//! body's faces past the cliffs ([`creases`]) and split along the creases inside both
//! faces ([`pieces_in_face`]); a support face whose kept rail runs past its boundary into
//! the material is carried on along its plane ([`extend`], [`make_extension_face`]). The
//! session's `trim_at_creases` (`crate::blend::fillet_executive::session`) runs the steps
//! and sews the sheet in.
//!
//! | Rust                         | Fork                         |
//! |------------------------------|------------------------------|
//! | [`plane_of`]                 | `sm_PlaneOf`                 |
//! | [`distance_to_surface`]      | `sm_DistanceToSurface`       |
//! | [`edge_on_surface`]          | `sm_EdgeOnSurface`           |
//! | [`creases`]                  | `sm_Creases`                 |
//! | [`shallow_bore_creases`]     | none (#32233)                |
//! | [`pieces_in_face`]           | `sm_PiecesInFace`            |
//! | [`pieces_along_edges`]       | none (WR-717)                |
//! | [`in_material`]              | `sm_InMaterial`              |
//! | [`LoopCurve`]                | `sm_LoopCurve`               |
//! | [`Extension`]                | `sm_Extension`               |
//! | `curve_ends` (private)       | `sm_CurveEnds`               |
//! | `add_curve` (private)        | `sm_AddCurve`                |
//! | [`edge_curve`]               | `sm_EdgeCurve`               |
//! | `side_line_through` (private) | `sm_SideLineThrough`        |
//! | `OffRun` (private)           | `sm_OffRun`                  |
//! | `edge_piece` (private)       | `sm_EdgePiece`               |
//! | `edge_arcs` (private)        | `sm_EdgeArcs`                |
//! | `loop_polygon` (private)     | `sm_LoopPolygon`             |
//! | `plane_axes` (private)       | `sm_PlaneAxes`               |
//! | [`extend`], [`Rail`]         | `sm_Extend`                  |
//! | [`make_extension_face`]      | `sm_MakeExtensionFace`       |
//!
//! Deviations:
//! - **Sets.** The fork's pointer-keyed `std::set<SmEdge*>` of blended edges is a slice in
//!   the solvers' order, read for membership and, where the nearest one is looked for, in
//!   that order (the fork's is address order; a tie is kept by the first either way).
//! - **Rails across B-reps.** [`extend`]'s rails are the sheet's edges and its face the
//!   body's: each rail comes as a [`Rail`] (its curve over its interval and its two
//!   vertices, compared by id only), so the body alone is lent.
//! - **Ownership.** Curves are owned values; the fork's `SmObjDelete` cleanup is the drop.
//! - **Bounded walks.** The chain walk (`for(;;)` in the fork) consumes a run each step and
//!   stops when none joins; the way round the face keeps the fork's bound (its edge
//!   count). There is no recursion.
//! - **Refusals.** `rcWhy` is the returned [`ExtendOutcome::Refused`] comment.
use crate::methods::*;


use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CliffInput, OverflowDrop, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::BrepFaceServices;
use crate::query::brep::SideObject;
use crate::query::brep::SidedFaceServices;
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::FaceCurvesInput;
use crate::topology::brep::planar_section::face_planar_section_curves;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, face, vertex, Brep, BrepId, EdgeId, EdgeuseId, FaceId, VertexId};

pub const OP: &str = "blend::fillet_overflow";

/// A face or edge the overflow reads lacks `input` ([`BlendFailure::OverflowInputMissing`]).
/// The helpers read the caller's body and the executive's sheet alike, so the failure names
/// no entity: the executive's refusal carries the error's entity as the target's.
#[track_caller]
pub fn input_missing(input: OverflowInput) -> SolidError {
    SolidError::blend(OP, BlendFailure::OverflowInputMissing(input))
}

/// A step that cannot fail did ([`BlendFailure::Defect`], status `SM_ERR`), `why` saying
/// why it is the kernel's fault.
#[track_caller]
pub fn defect(why: &'static str) -> SolidError {
    SolidError::blend(OP, BlendFailure::Defect { why })
}

/// A missing thing this module built ([`BlendFailure::Defect`] keeping the upstream `NER`
/// status `SM_ERR_NULL_POINTER`), `why` saying why it is always there.
#[track_caller]
pub fn null_defect(why: &'static str) -> SolidError {
    Failure::new(OP, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// Why `IsPlanar`'s normal of a planar surface is never zero.
pub const PLANAR_NORMAL: &str =
    "a surface found planar has a zero normal: `IsPlanar` gives a \
     plane's unit z axis, or its pseudo box's normal across a flat interval, the cross product \
     of two of the box's unit axes";

/// Why a unit normal crossed with the coordinate axis it leans on least is never zero.
pub const PLANE_AXIS: &str =
    "a plane's first axis, its unit normal crossed with the coordinate \
     axis it leans on least, is zero: that axis holds at most 1/sqrt(3) of the normal, so the \
     cross product is at least sqrt(2/3) long";

/// Why every run index of a chain is a run.
pub const CHAIN_RUNS: &str = "a chain of a rail's runs off the face names no run: a chain starts \
     from a run and is extended only by runs it found in the list of runs";

/// Why every vertex of a way round the face is there.
pub const WAY_VERTS: &str = "a way round the face's boundary lacks a vertex: a way starts with \
     its start vertex and pushes one vertex with each edge it takes";

/// `smos_Max` of two doubles.
pub fn smos_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `smos_Min` of two doubles.
fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `sm_PlaneOf`: the plane a planar surface lies on, by a point and its unit normal (an
/// `SmPlane`, or any other surface SMLib finds planar: a loft's planar wall); `None` when
/// it is not planar (`IsPlanar(SM_EFF_ZERO, &at, &normal)`).
///
/// # Errors
/// A [`BlendFailure::Defect`] (`SM_ERR`) for a zero normal; those of `IsPlanar`.
pub fn plane_of(k: &Kernel, surface: &Surface) -> Result<Option<(Point3, Vec3)>> {
    let planar = surface.is_planar(k, EFF_ZERO)?;
    if !planar.is_planar {
        return Ok(None);
    }
    let normal = planar.normal.unitize().map_err(|e| {
        Failure::new(OP, BlendFailure::Defect { why: PLANAR_NORMAL })
            .caused_by(e)
            .into_error()
    })?;
    Ok(Some((planar.point, normal)))
}

/// The plane of a cliff, with the normal facing the body's exterior.
pub fn outward_plane(k: &Kernel, body: &Brep, f: FaceId) -> Result<(Point3, Vec3)> {
    let missing = |input| SolidError::blend(OP, BlendFailure::CliffInputMissing { face: f, input });
    let surface = face::p2::surface(body, f)?.ok_or_else(|| missing(CliffInput::Surface))?;
    let (origin, normal) = plane_of(k, surface)?.ok_or_else(|| missing(CliffInput::Plane))?;
    let outer =
        face::p2::outer_faceuse(body, f)?.ok_or_else(|| missing(CliffInput::OutwardFaceUse))?;
    let orientation = crate::topology::edgeuse::p1::faceuse_orientation(body, outer)?;
    Ok((
        origin,
        if orientation == OrientType::Same {
            normal
        } else {
            -normal
        },
    ))
}

/// The exact analytic surface of a wall continued past a rim (a plane, or a cylinder or
/// cone), with its outward side facing the exterior of the body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ContinuedWall {
    /// A planar wall through `origin` with unit outward normal `outward`.
    Plane {
        /// A point of the plane.
        origin: Point3,
        /// The unit normal facing away from the material.
        outward: Vec3,
    },
    /// A conical wall (a cylinder for `tan_angle = 0`, as [`Implicit::Cone`]) about
    /// `(origin, axis)`; `material_inside` is true when the body's material lies inside the
    /// cone (an outer rim) and false when outside (a bore).
    Cone {
        /// The point of the axis where the radius is `radius`.
        origin: Point3,
        /// The unit axis.
        axis: Vec3,
        /// The radius at `origin`.
        radius: f64,
        /// The radius gained per length along `axis` (the tangent of the semi-angle).
        tan_angle: f64,
        /// Whether the body's material lies inside the cone.
        material_inside: bool,
    },
}

impl ContinuedWall {
    /// Reads a planar or analytic cylindrical or conical wall of `body` with its outward
    /// orientation. Returns `Ok(None)` for faces that are neither planar nor an analytic
    /// cylinder or cone that continues as itself.
    ///
    /// # Errors
    /// Propagates surface, orientation, and evaluation errors.
    pub fn of(k: &Kernel, body: &Brep, f: FaceId) -> Result<Option<Self>> {
        let Some(surface) = face::p2::surface(body, f)? else {
            return Ok(None);
        };
        let Some(outer) = face::p2::outer_faceuse(body, f)? else {
            return Ok(None);
        };
        let orientation = crate::topology::edgeuse::p1::faceuse_orientation(body, outer)?;
        if let Some((origin, normal)) = plane_of(k, surface)? {
            let outward = if orientation == OrientType::Same {
                normal
            } else {
                -normal
            };
            return Ok(Some(Self::Plane { origin, outward }));
        }
        if !OffsetSurface::continues_as_itself(surface) {
            return Ok(None);
        }
        let Some(support) = AnalyticSupport::of(surface) else {
            return Ok(None);
        };
        let Implicit::Cone {
            origin,
            axis,
            radius,
            tan_angle,
        } = support.implicit()
        else {
            return Ok(None);
        };
        let Ok(axis) = axis.unitize() else {
            return Ok(None);
        };
        let domain = face::p2::uv_domain(body, f)?;
        let mid = domain.evaluate(0.5, 0.5);
        let p = surface.evaluate_point(k, mid)?;
        let n_raw = surface.evaluate_normal(k, mid, Side::Left, Side::Left)?;
        let outward = if orientation == OrientType::Same {
            n_raw
        } else {
            -n_raw
        };
        let v = p - origin;
        let s = v.dot(axis);
        let radial = v - axis * s;
        let dot = radial.dot(outward);
        // (the face is on the cone's side of positive radius)
        let here = radius + tan_angle * s;
        if !(here.is_finite() && here > 0.0) || dot.abs() <= EFF_ZERO {
            return Ok(None);
        }
        Ok(Some(Self::Cone {
            origin,
            axis,
            radius,
            tan_angle,
            material_inside: dot > 0.0,
        }))
    }

    /// Signed distance of `point` into the exterior beyond this wall (positive outside the
    /// continued wall, negative on the material side).
    #[must_use]
    pub fn signed_outward_distance(&self, point: Point3) -> f64 {
        match *self {
            Self::Plane { origin, outward } => (point - origin).dot(outward),
            Self::Cone {
                origin,
                axis,
                radius,
                tan_angle,
                material_inside,
            } => {
                let v = point - origin;
                let s = v.dot(axis);
                let r = (v - axis * s).length();
                let out = (r - (radius + tan_angle * s)) / (1.0 + tan_angle * tan_angle).sqrt();
                if material_inside {
                    out
                } else {
                    -out
                }
            }
        }
    }

    /// The unit normal facing away from the material at the point of the continued wall
    /// nearest `point`; `None` on a cone's axis, where it has none.
    #[must_use]
    pub fn outward_normal(&self, point: Point3) -> Option<Vec3> {
        match *self {
            Self::Plane { outward, .. } => Some(outward),
            Self::Cone {
                origin,
                axis,
                tan_angle,
                material_inside,
                ..
            } => {
                let v = point - origin;
                let radial = (v - axis * v.dot(axis)).unitize().ok()?;
                let n = (radial - axis * tan_angle).unitize().ok()?;
                Some(if material_inside { n } else { -n })
            }
        }
    }

    /// Whether `other` is this wall: the same plane with the same outward side, or the same
    /// cylinder or cone (axes along one line, the same radius where `other`'s origin lies on
    /// it, the same opening per length along the axis, material on the same side), to `tol` in
    /// length and `tol` relative in direction and slope.
    #[must_use]
    pub fn same_as(&self, other: &Self, tol: f64) -> bool {
        match (*self, *other) {
            (
                Self::Plane { origin, outward },
                Self::Plane {
                    origin: o2,
                    outward: n2,
                },
            ) => {
                outward.dot(n2) > 0.0
                    && outward.cross(n2).length() <= tol
                    && (o2 - origin).dot(outward).abs() <= tol
            }
            (
                Self::Cone {
                    origin,
                    axis,
                    radius,
                    tan_angle,
                    material_inside,
                },
                Self::Cone {
                    origin: o2,
                    axis: a2,
                    radius: r2,
                    tan_angle: t2,
                    material_inside: m2,
                },
            ) => {
                if material_inside != m2 || axis.cross(a2).length() > tol {
                    return false;
                }
                // `other`'s slope read along this wall's axis
                let t2_here = if axis.dot(a2) < 0.0 { -t2 } else { t2 };
                let v = o2 - origin;
                let s = v.dot(axis);
                let off_axis = (v - axis * s).length();
                off_axis <= tol
                    && (tan_angle - t2_here).abs() <= tol
                    && (radius + tan_angle * s - r2).abs() <= tol
            }
            _ => false,
        }
    }

    /// Unsigned distance of `point` from the infinite continued wall surface.
    #[must_use]
    pub fn distance(&self, point: Point3) -> f64 {
        self.signed_outward_distance(point).abs()
    }
}

/// Whether edge `e` of `eb` lies on the infinite continued wall `wall` within `tol`, checked
/// at five points along the edge (as [`edge_on_surface`] checks a face's surface).
///
/// # Errors
/// [`BlendFailure::OverflowInputMissing`] for an edge without a curve; those of evaluation.
pub fn edge_on_continued_wall(
    k: &Kernel,
    eb: &Brep,
    e: EdgeId,
    wall: &ContinuedWall,
    tol: f64,
) -> Result<bool> {
    let curve = edge::curve(eb, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
    let ivl = edge::interval(eb, e)?;
    let mut on = true;
    let mut i = 0_u32;
    while i <= 4 && on {
        let p = curve.evaluate_point(k, ivl.evaluate(f64::from(i) / 4.0))?;
        i += 1;
        on = wall.distance(p) <= tol;
    }
    Ok(on)
}

/// Continues a cylindrical or conical wall face `f` of `body` ([`ContinuedWall::Cone`]) along
/// its axis so its analytic surface domain covers all `points` (plus a small axial margin) as
/// well as the face itself.
///
/// # Errors
/// Propagates surface continuation and evaluation errors.
pub fn continued_cone_covering(
    k: &Kernel,
    body: &Brep,
    f: FaceId,
    origin: Point3,
    axis: Vec3,
    radius: f64,
    tan_angle: f64,
    points: &[Point3],
    tol: f64,
) -> Result<Surface> {
    let surface =
        face::p2::surface(body, f)?.ok_or_else(|| input_missing(OverflowInput::FaceSurface))?;
    let domain = face::p2::uv_domain(body, f)?;
    let p_mid = surface.evaluate_point(k, domain.evaluate(0.5, 0.5))?;
    let v_mid = p_mid - origin;
    let s_mid = v_mid.dot(axis);
    let radial = (v_mid - axis * s_mid).unitize()?;
    let (mut s_min, mut s_max) = (s_mid, s_mid);
    for &p in points {
        let s = (p - origin).dot(axis);
        s_min = smos_min(s_min, s);
        s_max = smos_max(s_max, s);
    }
    let margin = 0.05 * smos_max(s_max - s_min, 1.0) + 10.0 * tol;
    let at = |s: f64| origin + axis * s + radial * (radius + tan_angle * s);
    let targets = [at(s_min - margin), at(s_max + margin)];
    let continued =
        crate::blend::fillet_cliff_overflow::continued_surface(k, body, f, &targets, tol)?;
    if !continued.gap.is_finite() || continued.gap > 10.0 * tol {
        return Err(SolidError::blend(
            OP,
            BlendFailure::OverflowPointDoesNotDrop(OverflowDrop::ContinuedConeExtent),
        ));
    }
    Ok(continued.surface)
}

/// `sm_DistanceToSurface`: the distance from `point` to face `f`'s surface: to its plane
/// when planar, else to the surface over its own natural domain (`BIG_DOUBLE` when the
/// drop fails).
///
/// # Errors
/// [`BlendFailure::OverflowInputMissing`] (`SM_ERR_NULL_POINTER`) for a face without
/// surface; those of the drop.
pub fn distance_to_surface(k: &Kernel, b: &Brep, f: FaceId, point: Point3) -> Result<f64> {
    let surface =
        face::p2::surface(b, f)?.ok_or_else(|| input_missing(OverflowInput::FaceSurface))?;
    if let Some((at, normal)) = plane_of(k, surface)? {
        return Ok((point - at).dot(normal).abs());
    }
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let dropped =
        surface.drop_point::<NoObject>(k, point, &domain, &DropPointOptions::default())?;
    Ok(if dropped.success {
        dropped.gap
    } else {
        BIG_DOUBLE
    })
}

/// `sm_EdgeOnSurface`: whether edge `e` of `eb` lies on face `f` of `fb`'s surface: its
/// ends and three points between within `tol`.
///
/// # Errors
/// [`BlendFailure::OverflowInputMissing`] (`SM_ERR_NULL_POINTER`) for an edge without curve;
/// those of the distances.
pub fn edge_on_surface(
    k: &Kernel,
    eb: &Brep,
    e: EdgeId,
    fb: &Brep,
    f: FaceId,
    tol: f64,
) -> Result<bool> {
    let curve = edge::curve(eb, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
    let ivl = edge::interval(eb, e)?;
    let mut on = true;
    let mut i = 0_u32;
    while i <= 4 && on {
        let p = curve.evaluate_point(k, ivl.evaluate(f64::from(i) / 4.0))?;
        i += 1;
        on = distance_to_surface(k, fb, f, p)? <= tol;
    }
    Ok(on)
}

/// Whether `curve` (over its natural interval) lies on the surface of face `f` of `fb`
/// within `tol`, at five points ([`edge_on_surface`] for a free curve).
///
/// # Errors
/// Those of the evaluation and of [`distance_to_surface`].
pub fn curve_on_surface(k: &Kernel, curve: &Curve, fb: &Brep, f: FaceId, tol: f64) -> Result<bool> {
    let ivl = curve.natural_interval();
    for i in 0..=4_u32 {
        let p = curve.evaluate_point(k, ivl.evaluate(f64::from(i) / 4.0))?;
        if distance_to_surface(k, fb, f, p)? > tol {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `sm_Creases`: the curves where sheet face `sheet` of `sheet_b` meets face `f` of `fb`:
/// a planar face's plane sections it exactly (`CreatePlanarSectionCurves`), any other
/// surface meets it by SMLib's surface intersection over both faces' domains, its touching
/// points left out. The 3D curves.
///
/// # Errors
/// [`BlendFailure::OverflowInputMissing`] (`SM_ERR_NULL_POINTER`) for a face without
/// surface; those of the section and the intersection.
pub fn creases(
    k: &Kernel,
    sheet_b: &mut Brep,
    sheet: FaceId,
    fb: &mut Brep,
    f: FaceId,
    tol: f64,
) -> Result<Vec<Curve>> {
    let sheet_surface = face::p2::surface(sheet_b, sheet)?
        .ok_or_else(|| input_missing(OverflowInput::FaceSurface))?
        .clone_for_evaluation()?;
    let other = face::p2::surface(fb, f)?
        .ok_or_else(|| input_missing(OverflowInput::FaceSurface))?
        .clone_for_evaluation()?;
    let sheet_domain = face::p2::uv_domain(sheet_b, sheet)?;
    if let Some((at, normal)) = plane_of(k, &other)? {
        let section = face_planar_section_curves(
            k,
            sheet_b,
            sheet,
            &sheet_surface,
            &sheet_domain,
            at,
            normal,
            Some(tol),
            None,
        )?;
        return Ok(section.curves_3d);
    }
    let other_domain = face::p2::uv_domain(fb, f)?;
    // both faces' surfaces through their faces' trimmed caches (the solve's boundary
    // curves), as upstream's surfaces reach their faces
    let mut sided = SidedFaceServices(vec![
        BrepFaceServices::new(sheet_b),
        BrepFaceServices::new(fb),
    ]);
    let all = sheet_surface.global_surface_intersect_with_context(
        k,
        [
            Some(SideObject(0, CacheObject::Surface(sheet))),
            Some(SideObject(1, CacheObject::Surface(f))),
        ],
        &mut sided,
        &sheet_domain,
        &other,
        &other_domain,
        [true, true],
        Some(tol),
        None,
    )?;
    let mut out = Vec::new();
    for (i, curve) in all.curves_3d.iter().enumerate() {
        if all.curve_types.get(i) == Some(&TsectCurveType::Touching) {
            continue;
        }
        out.push(curve.copy(k)?);
    }
    Ok(out)
}

/// The curves where sheet face `sheet` of `sheet_b` meets an already-continued free surface
/// `other` over `other`'s natural UV domain, excluding touching points.
///
/// # Errors
/// [`BlendFailure::OverflowInputMissing`] for a sheet face without a surface; those of the
/// surface intersection.
pub fn creases_with_surface(
    k: &Kernel,
    sheet_b: &mut Brep,
    sheet: FaceId,
    other: &Surface,
    tol: f64,
) -> Result<Vec<Curve>> {
    let sheet_surface = face::p2::surface(sheet_b, sheet)?
        .ok_or_else(|| input_missing(OverflowInput::FaceSurface))?
        .clone_for_evaluation()?;
    let sheet_domain = face::p2::uv_domain(sheet_b, sheet)?;
    let other_domain = other.natural_uv_domain_with_nurb(k)?;
    let mut sided = SidedFaceServices(vec![BrepFaceServices::new(sheet_b)]);
    let all = sheet_surface.global_surface_intersect_with_context(
        k,
        [Some(SideObject(0, CacheObject::Surface(sheet))), None],
        &mut sided,
        &sheet_domain,
        other,
        &other_domain,
        [true, false],
        Some(tol),
        None,
    )?;
    let mut out = Vec::new();
    for (i, curve) in all.curves_3d.iter().enumerate() {
        if all.curve_types.get(i) == Some(&TsectCurveType::Touching) {
            continue;
        }
        out.push(curve.copy(k)?);
    }
    Ok(out)
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum MaterialLocation {
    Inside,
    Outside,
    Boundary,
    Unknown,
}

/// `sm_LoopCurve`: a curve of a loop, owned until a face takes it, and how it runs.
#[derive(Debug, Clone)]
pub struct LoopCurve {
    /// The curve.
    pub curve: Curve,
    /// How it runs in the loop.
    pub orient: OrientType,
}

/// `sm_Extension`: a support face continued to the rails that run past its foot into the
/// material: the loop on its plane (or curved surface when [`Self::surface`] is `Some`) and the
/// face's edges along that loop.
#[derive(Debug, Clone)]
pub struct Extension {
    /// A point of the face's plane (unused when `surface` is `Some`).
    pub at: Point3,
    /// The plane's unit normal (unused when `surface` is `Some`).
    pub normal: Vec3,
    /// For a curved (non-planar) face extension: the parent face's cloned surface.
    pub surface: Option<Surface>,
    /// The loop, as it runs.
    pub lp: Vec<LoopCurve>,
    /// The face's edges the loop runs along (the material it stops at).
    pub along: Vec<EdgeId>,
    /// Pieces of the face's edges it runs along, by their ends.
    pub along_pieces: Vec<(Point3, Point3)>,
    /// The lines from a chain's end to its foot, along a side edge's line (the walls beside
    /// meet the extension there): they lie on those walls, inside them.
    pub foot_runs: Vec<Curve>,
}

impl Extension {
    pub fn new(at: Point3, normal: Vec3) -> Self {
        Self {
            at,
            normal,
            surface: None,
            lp: Vec::new(),
            along: Vec::new(),
            along_pieces: Vec::new(),
            foot_runs: Vec::new(),
        }
    }

    pub fn on_surface(surface: Surface) -> Self {
        Self {
            at: Point3::ZERO,
            normal: Vec3::ZERO,
            surface: Some(surface),
            lp: Vec::new(),
            along: Vec::new(),
            along_pieces: Vec::new(),
            foot_runs: Vec::new(),
        }
    }
}

/// `sm_CurveEnds`: the two ends of a curve over its natural interval.
pub fn curve_ends(k: &Kernel, curve: &Curve) -> Result<(Point3, Point3)> {
    let ivl = curve.natural_interval();
    Ok((
        curve.evaluate_point(k, ivl.min())?,
        curve.evaluate_point(k, ivl.max())?,
    ))
}

/// `sm_AddCurve`: adds `curve` to `lp`, run from `from` to `to`.
pub fn add_curve(
    k: &Kernel,
    lp: &mut Vec<LoopCurve>,
    curve: Curve,
    from: Point3,
    to: Point3,
) -> Result<()> {
    let (start, end) = curve_ends(k, &curve)?;
    let same = start.distance(from) + end.distance(to);
    let opposite = start.distance(to) + end.distance(from);
    let orient = if same <= opposite {
        OrientType::Same
    } else {
        OrientType::Opposite
    };
    lp.push(LoopCurve { curve, orient });
    Ok(())
}

/// `sm_EdgeCurve`: a copy of the edge's curve over the edge's interval.
///
/// # Errors
/// [`BlendFailure::OverflowInputMissing`] (`SM_ERR_NULL_POINTER`) for an edge without curve;
/// those of the copy and the trim.
pub fn edge_curve(k: &Kernel, b: &Brep, e: EdgeId) -> Result<Curve> {
    let curve = edge::curve(b, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
    let mut copy = curve.copy(k)?;
    let ivl = edge::interval(b, e)?;
    if ivl != copy.natural_interval() {
        let mut trim = ivl;
        copy.trim(k, &mut trim, TrimMode::Notify)?;
    }
    Ok(copy)
}

/// The start and end vertices of an edge (`GetStartVertex`, `GetEndVertex`).
pub fn ends_of(b: &Brep, e: EdgeId) -> Result<(VertexId, VertexId)> {
    let s =
        edge::start_vertex(b, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeStartVertex))?;
    let t = edge::end_vertex(b, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeEndVertex))?;
    Ok((s, t))
}

/// `sm_SideLineThrough`: the side edge of face `f` whose line holds `point` (a straight
/// edge of the face that is not blended, `point` within `tol` of the line it lies on), and
/// its end nearer `point`. `None` when none; [`BlendFailure::ExtensionEndOnTwoSideLines`]
/// (`SM_ERR`) for two.
pub fn side_line_through(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    point: Point3,
    blended: &[EdgeId],
    tol: f64,
) -> Result<Option<(EdgeId, VertexId)>> {
    // the lines that hold the point, each with its distance from it
    let mut found: Vec<(f64, EdgeId, VertexId)> = Vec::new();
    for e in face::p4::edges(b, f, None, false, None)? {
        if blended.contains(&e) {
            continue;
        }
        let Some(curve) = edge::curve(b, e)? else {
            continue;
        };
        if !curve.is_linear(k, EFF_ZERO, false)?.linear {
            continue;
        }
        let (sv, ev) = ends_of(b, e)?;
        let (a, bb) = (vertex::point(b, sv)?, vertex::point(b, ev)?);
        let dir = bb - a;
        let len = dir.length();
        if len <= tol {
            continue;
        }
        let dir = dir / len;
        let to = point - a;
        let off = to - dir * to.dot(dir);
        if off.length() > tol {
            continue;
        }
        let foot = if point.distance(a) <= point.distance(bb) {
            sv
        } else {
            ev
        };
        found.push((off.length(), e, foot));
    }
    // Not the fork's (SolidCraft #27668): a point just past a vertex of the face on one
    // edge's line lies within `tol` of the line of the next edge there too. Two lines that
    // share the foot are told apart by which holds the point (the other's distance from it
    // is the point's run past the vertex, seen across that line): the nearer by more than a
    // hundredth of `tol`. Two lines as near as that are still two.
    found.sort_by(|x, y| x.0.total_cmp(&y.0));
    match found.as_slice() {
        [] => Ok(None),
        [(_, e, foot)] => Ok(Some((*e, *foot))),
        [(d0, e, foot), (d1, _, other), ..] if foot == other && d1 - d0 > 0.01 * tol => {
            Ok(Some((*e, *foot)))
        }
        _ => Err(SolidError::blend(
            OP,
            BlendFailure::ExtensionEndOnTwoSideLines,
        )),
    }
}

/// `sm_OffRun`: a run of a kept rail off its support face, in the material: its curve, and
/// at each end the sheet vertex it ends at (where the rail ends there) or the face's edge
/// it crosses there.
#[derive(Debug, Clone)]
pub struct OffRun {
    pub curve: Curve,
    pub ends: [Point3; 2],
    pub vertices: [Option<VertexId>; 2],
    pub crosses: [Option<EdgeId>; 2],
}

/// The drop of `point` onto `curve` over its natural interval (`DropPoint(.., NULL,
/// SM_BIG_DOUBLE, NULL, ..)`): its parameter, or [`BlendFailure::OverflowPointDoesNotDrop`]
/// (`SM_ERR`) when it fails or lies more than `10 tol` off.
fn param_on(k: &Kernel, curve: &Curve, point: Point3, tol: f64) -> Result<f64> {
    let dropped = curve.drop_point(
        k,
        &curve.natural_interval(),
        point,
        None,
        BIG_DOUBLE,
        None,
        SolverOperation::Minimize,
    )?;
    if !dropped.success || dropped.distance > 10.0 * tol {
        return Err(SolidError::blend(
            OP,
            BlendFailure::OverflowPointDoesNotDrop(OverflowDrop::EdgePieceEndOntoEdge),
        ));
    }
    Ok(dropped.parameter)
}

/// `sm_EdgePiece`: a copy of edge `e`'s curve from `from` to `to` (both on it); `None` for
/// a piece of no length.
pub fn edge_piece(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    from: Point3,
    to: Point3,
    tol: f64,
) -> Result<Option<Curve>> {
    let mut curve = edge_curve(k, b, e)?;
    let t = [
        param_on(k, &curve, from, tol)?,
        param_on(k, &curve, to, tol)?,
    ];
    let [t0, t1] = t;
    let mut ivl = Extent1d::new();
    ivl.set_min_max(smos_min(t0, t1), smos_max(t0, t1))?;
    if ivl.length() <= EFF_ZERO {
        return Ok(None);
    }
    if ivl != curve.natural_interval() {
        curve.trim(k, &mut ivl, TrimMode::Notify)?;
    }
    Ok(Some(curve))
}

/// `sm_EdgeArcs`: the pieces of edge `e` from `from` to `to` (both on it), each way along
/// it that does not leave it: the one between them, and round through its vertex as well
/// where it closes on itself.
pub fn edge_arcs(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    from: Point3,
    to: Point3,
    tol: f64,
) -> Result<Vec<Vec<Curve>>> {
    let curve = edge_curve(k, b, e)?;
    let all = curve.natural_interval();
    let t = [
        param_on(k, &curve, from, tol)?,
        param_on(k, &curve, to, tol)?,
    ];
    let [t0, t1] = t;
    let (lo, hi) = (smos_min(t0, t1), smos_max(t0, t1));
    let piece = |a: f64, bb: f64, arc: &mut Vec<Curve>| -> Result<()> {
        if bb - a <= EFF_ZERO * smos_max(1.0, all.length()) {
            return Ok(());
        }
        let mut p = curve.copy(k)?;
        let ivl = Extent1d::from_min_max(a, bb);
        if ivl != p.natural_interval() {
            let mut trim = ivl;
            p.trim(k, &mut trim, TrimMode::Notify)?;
        }
        arc.push(p);
        Ok(())
    };
    let mut arcs = Vec::new();
    // as the arc runs from `from`: from t0 to t1
    let mut between = Vec::new();
    piece(lo, hi, &mut between)?;
    if t0 > t1 {
        between.reverse();
    }
    arcs.push(between);
    let (sv, ev) = ends_of(b, e)?;
    if sv == ev {
        let mut to_end = Vec::new();
        let mut from_start = Vec::new();
        piece(hi, all.max(), &mut to_end)?;
        piece(all.min(), lo, &mut from_start)?;
        // from t0 round through the vertex to t1
        let round = if t0 >= t1 {
            to_end.into_iter().chain(from_start).collect()
        } else {
            from_start.into_iter().chain(to_end).collect()
        };
        arcs.push(round);
    }
    Ok(arcs)
}

/// Determines whether a curved extension's candidate loop `lp` is oriented anticlockwise with
/// respect to the parent face `f`'s natural surface normal (`OrientType::Same`), from exact
/// boundary-edge topology and curve tangents (no sampled polygon).
///
/// On `f`'s `OrientType::Same` faceuse, `f` lies on the left of every non-seam boundary edgeuse.
/// An extension face adjacent to `f` outside `f` therefore lies on the left of `lp` (anticlockwise
/// w.r.t. the surface normal) iff `lp` traverses each shared non-seam boundary edge opposite to
/// `f`'s `OrientType::Same` edgeuse. Returns `None` if no non-seam boundary edge establishes the
/// orientation or if two boundary pieces disagree.
pub fn curved_loop_ccw(
    k: &Kernel,
    target: &Brep,
    same_fu_eus: &[EdgeuseId],
    boundary: &[(EdgeId, usize)],
    lp: &[LoopCurve],
) -> Result<Option<bool>> {
    let mut decided: Option<bool> = None;
    for &(e, lp_idx) in boundary {
        let mut matched: Option<EdgeuseId> = None;
        let mut multiple = false;
        for &eu in same_fu_eus {
            if eu1::edge(target, eu)? == Some(e) {
                if matched.is_some() {
                    multiple = true;
                    break;
                }
                matched = Some(eu);
            }
        }
        // Skip seam/slit edges (two opposite edgeuses on the same faceuse) and edges not on `f`.
        let (Some(eu), false) = (matched, multiple) else {
            continue;
        };
        let Some(lp_curve) = lp.get(lp_idx) else {
            return Ok(None);
        };
        let lp_ivl = lp_curve.curve.natural_interval();
        let d_lp = lp_curve
            .curve
            .evaluate(k, lp_ivl.evaluate(0.5), 1, true, false)?;
        let [p_mid, d1_lp, ..] = *d_lp.as_slice() else {
            return Ok(None);
        };
        let t_loop_raw = if lp_curve.orient == OrientType::Same {
            d1_lp
        } else {
            -d1_lp
        };
        let Ok(t_loop) = t_loop_raw.unitize() else {
            return Ok(None);
        };
        let e_curve =
            edge::curve(target, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
        let e_ivl = edge::interval(target, e)?;
        let dropped = e_curve.drop_point(
            k,
            &e_ivl,
            p_mid,
            None,
            BIG_DOUBLE,
            None,
            SolverOperation::Minimize,
        )?;
        if !dropped.success {
            return Ok(None);
        }
        let d_e = e_curve.evaluate(k, dropped.parameter, 1, true, false)?;
        let [_, d1_e, ..] = *d_e.as_slice() else {
            return Ok(None);
        };
        let eu_orient = eu1::orientation(target, eu)?;
        let t_eu_raw = if eu_orient == OrientType::Same {
            d1_e
        } else {
            -d1_e
        };
        let Ok(t_eu) = t_eu_raw.unitize() else {
            return Ok(None);
        };
        let dot = t_loop.dot(t_eu);
        if dot.abs() <= 0.5 {
            return Ok(None);
        }
        let piece_ccw = dot < 0.0;
        if let Some(prev) = decided {
            if prev != piece_ccw {
                return Ok(None);
            }
        } else {
            decided = Some(piece_ccw);
        }
    }
    Ok(decided)
}

/// Reverses a loop in place, flipping every curve's traversal orientation.
pub fn reverse_loop(lp: &mut [LoopCurve]) {
    lp.reverse();
    for c in lp {
        c.orient = if c.orient == OrientType::Same {
            OrientType::Opposite
        } else {
            OrientType::Same
        };
    }
}

/// `sm_LoopPolygon`: a loop's sampled polygon on the plane `(at, x, y)`, in order (16
/// points per curve, its end left out).
pub fn loop_polygon(
    k: &Kernel,
    lp: &[LoopCurve],
    at: Point3,
    x: Vec3,
    y: Vec3,
    uv: &mut Vec<Point2>,
) -> Result<()> {
    for c in lp {
        let ivl = c.curve.natural_interval();
        for i in 0..16_u32 {
            let t = if c.orient == OrientType::Same {
                f64::from(i) / 16.0
            } else {
                1.0 - f64::from(i) / 16.0
            };
            let p = c.curve.evaluate_point(k, ivl.evaluate(t))?;
            let d = p - at;
            uv.push(Point2::new(d.dot(x), d.dot(y)));
        }
    }
    Ok(())
}

/// `a[1]` when `second`, else `a[0]`.
pub const fn pick<T: Copy>(a: &[T; 2], second: bool) -> T {
    if second {
        a[1]
    } else {
        a[0]
    }
}

/// The signed area of a polygon (twice it: `sum a.x b.y - b.x a.y`).
pub fn twice_area(uv: &[Point2]) -> f64 {
    let mut area = 0.0;
    for (p, a) in uv.iter().enumerate() {
        if let Some(bb) = uv.get((p + 1) % uv.len()) {
            area += a.x * bb.y - bb.x * a.y;
        }
    }
    area
}

/// `sm_PlaneAxes`: axes in the plane square to `normal`.
pub fn plane_axes(normal: Vec3) -> Result<(Vec3, Vec3)> {
    let mut axis = Vec3::new(1.0, 0.0, 0.0);
    if normal.y.abs() < normal.x.abs() && normal.y.abs() <= normal.z.abs() {
        axis = Vec3::new(0.0, 1.0, 0.0);
    } else if normal.z.abs() < normal.x.abs() {
        axis = Vec3::new(0.0, 0.0, 1.0);
    }
    let x = normal.cross(axis).unitize().map_err(|e| {
        Failure::new(OP, BlendFailure::Defect { why: PLANE_AXIS })
            .caused_by(e)
            .into_error()
    })?;
    let y = normal.cross(x);
    Ok((x, y))
}

/// A kept rail of the sheet that lies on the face [`extend`] continues: its curve over its
/// interval ([`edge_curve`]) and its start and end vertices in the sheet.
#[derive(Debug, Clone)]
pub struct Rail {
    /// The rail's curve over its edge's interval.
    pub curve: Curve,
    /// Its start vertex in the sheet.
    pub start: VertexId,
    /// Its end vertex in the sheet.
    pub end: VertexId,
    /// The start vertex's point.
    pub start_point: Point3,
    /// The end vertex's point.
    pub end_point: Point3,
}

/// What [`extend`] makes of one face.
#[derive(Debug)]
pub enum ExtendOutcome {
    /// The extensions (none when no rail runs off the face into the material).
    Extended(Vec<Extension>),
    /// Not an extension this builds: the fork's `rcWhy`.
    Refused(&'static str),
}

/// A way round the face's boundary: its edges and the vertices between them.
pub struct Way {
    pub edges: Vec<EdgeId>,
    pub verts: Vec<VertexId>,
}

/// Underlying surface representation used while building extension loops for a face.
pub enum ExtendSurface {
    Planar {
        at: Point3,
        normal: Vec3,
        x: Vec3,
        y: Vec3,
    },
    Curved {
        surface: Box<Surface>,
        natural: Extent2d,
        same_fu_eus: Vec<EdgeuseId>,
    },
}

/// Certified azimuth change of `bs` over `ivl` about `(origin, axis)`, using the rational
/// B-spline convex-hull property (`w_i > 0`): each sub-interval is accepted only when every
/// control point's radial vector lies strictly inside the open half-plane `{r · u_ref > 0}`,
/// proving `|Δθ| < π` (strictly less than half a period) before calling `atan2`. Sub-intervals
/// failing that certificate are bisected iteratively up to `MAX_DEPTH`; if the bound cannot be
/// established (for example, a curve passing through or within tolerance of a cone's apex),
/// returns `Ok(None)` so callers fall back instead of refusing.
fn certified_azimuth_delta(
    bs: &BSplineCurve,
    ivl: Extent1d,
    origin: Vec3,
    axis: Vec3,
    tol: f64,
) -> Result<Option<f64>> {
    const MAX_DEPTH: u8 = 12;
    let mut stack: Vec<(Extent1d, u8)> = vec![(ivl, 0)];
    let mut total = 0.0_f64;
    let nat = bs.natural_interval();
    while let Some((sub_ivl, depth)) = stack.pop() {
        let mut sub = bs.clone_exact();
        if sub_ivl.min() > nat.min() + EFF_ZERO || sub_ivl.max() < nat.max() - EFF_ZERO {
            let mut trim_ivl = sub_ivl;
            sub.trim_with_zone_tol(&mut trim_ivl, TrimMode::Silent, tol)?;
        }
        let (pts, weights) = sub.control_polygon()?;
        let weights_pos = weights.iter().all(|&w| w > 0.0 && w.is_finite());
        let radial = |p: Point3| -> Vec3 {
            let v = p - origin;
            v - axis * v.dot(axis)
        };
        let certified = if weights_pos {
            if let (Some(&p_first), Some(&p_last)) = (pts.first(), pts.last()) {
                let r0 = radial(p_first);
                let r1 = radial(p_last);
                let l0 = r0.length();
                let l1 = r1.length();
                if l0 > tol && l1 > tol {
                    let u_sum = r0 * (1.0 / l0) + r1 * (1.0 / l1);
                    let ul = u_sum.length();
                    if ul > EFF_ZERO_SQRT {
                        let u_ref = u_sum * (1.0 / ul);
                        if pts.iter().all(|&p| radial(p).dot(u_ref) > 0.0) {
                            Some(crate::math::det::atan2(r0.cross(r1).dot(axis), r0.dot(r1)))
                        } else {
                            None
                        }
                    } else {
                        None
                    }
                } else {
                    None
                }
            } else {
                None
            }
        } else {
            None
        };
        if let Some(delta) = certified {
            total += delta;
        } else if depth < MAX_DEPTH {
            let mid = sub_ivl.evaluate(0.5);
            stack.push((Extent1d::from_min_max(mid, sub_ivl.max()), depth + 1));
            stack.push((Extent1d::from_min_max(sub_ivl.min(), mid), depth + 1));
        } else {
            return Ok(None);
        }
    }
    Ok(Some(total))
}

/// Certified minor (poloidal) winding change of `bs` over `ivl` on a torus `(centre, axis, major)`:
/// each sub-interval is accepted only when (a) its azimuth lies in a half-plane `{r · u_ref > 0}`
/// and (b) the 2D bounding box `[min(r_i · u_ref) - major, max(||r_i||) - major] × [min h_i, max h_i]`
/// (a certified superset of `(ρ(p) - major, h(p))` for all `p` in the convex hull) lies strictly in
/// the open half-plane `{m · m_ref > 0}`, proving `|Δφ| < π`. Returns `Ok(None)` when a step
/// cannot be certified after `MAX_DEPTH` bisections.
fn certified_torus_minor_delta(
    bs: &BSplineCurve,
    ivl: Extent1d,
    centre: Vec3,
    axis: Vec3,
    major: f64,
    tol: f64,
) -> Result<Option<f64>> {
    const MAX_DEPTH: u8 = 12;
    let mut stack: Vec<(Extent1d, u8)> = vec![(ivl, 0)];
    let mut total = 0.0_f64;
    let nat = bs.natural_interval();
    while let Some((sub_ivl, depth)) = stack.pop() {
        let mut sub = bs.clone_exact();
        if sub_ivl.min() > nat.min() + EFF_ZERO || sub_ivl.max() < nat.max() - EFF_ZERO {
            let mut trim_ivl = sub_ivl;
            sub.trim_with_zone_tol(&mut trim_ivl, TrimMode::Silent, tol)?;
        }
        let (pts, weights) = sub.control_polygon()?;
        let weights_pos = weights.iter().all(|&w| w > 0.0 && w.is_finite());
        let mut certified = None;
        if weights_pos {
            if let (Some(&p_first), Some(&p_last)) = (pts.first(), pts.last()) {
                let decomp = |p: Point3| -> (Vec3, f64) {
                    let v = p - centre;
                    let h = v.dot(axis);
                    (v - axis * h, h)
                };
                let (r0, h0) = decomp(p_first);
                let (r1, h1) = decomp(p_last);
                let (l0, l1) = (r0.length(), r1.length());
                if l0 > tol && l1 > tol {
                    let u_sum = r0 * (1.0 / l0) + r1 * (1.0 / l1);
                    let ul = u_sum.length();
                    if ul > EFF_ZERO_SQRT {
                        let u_ref = u_sum * (1.0 / ul);
                        let mut min_rho = f64::INFINITY;
                        let mut max_rho = f64::NEG_INFINITY;
                        let mut min_h = f64::INFINITY;
                        let mut max_h = f64::NEG_INFINITY;
                        let mut az_ok = true;
                        for &p in &pts {
                            let (r, h) = decomp(p);
                            let proj = r.dot(u_ref);
                            if proj <= 0.0 {
                                az_ok = false;
                                break;
                            }
                            min_rho = min_rho.min(proj);
                            max_rho = max_rho.max(r.length());
                            min_h = min_h.min(h);
                            max_h = max_h.max(h);
                        }
                        if az_ok {
                            let m0 = Vec2::new(l0 - major, h0);
                            let m1 = Vec2::new(l1 - major, h1);
                            let (ml0, ml1) = (m0.length(), m1.length());
                            if ml0 > tol && ml1 > tol {
                                let m_sum = m0 * (1.0 / ml0) + m1 * (1.0 / ml1);
                                let ml = m_sum.length();
                                if ml > EFF_ZERO_SQRT {
                                    let m_ref = m_sum * (1.0 / ml);
                                    let corners = [
                                        Vec2::new(min_rho - major, min_h),
                                        Vec2::new(min_rho - major, max_h),
                                        Vec2::new(max_rho - major, min_h),
                                        Vec2::new(max_rho - major, max_h),
                                    ];
                                    if corners.iter().all(|c| c.dot(m_ref) > 0.0) {
                                        certified = Some(crate::math::det::atan2(
                                            m0.x * m1.y - m0.y * m1.x,
                                            m0.dot(m1),
                                        ));
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        if let Some(delta) = certified {
            total += delta;
        } else if depth < MAX_DEPTH {
            let mid = sub_ivl.evaluate(0.5);
            stack.push((Extent1d::from_min_max(mid, sub_ivl.max()), depth + 1));
            stack.push((Extent1d::from_min_max(sub_ivl.min(), mid), depth + 1));
        } else {
            return Ok(None);
        }
    }
    Ok(Some(total))
}

/// Whether a single closed loop `lp` is certified to wrap a full period around a periodic
/// direction of `surface` (non-zero winding number on a cylinder, cone, or torus). A single
/// non-contractible loop on a periodic surface does not bound a compact face on `surface`
/// (#33398). Where winding cannot be certified (a curve without a B-spline part, or a step
/// reaching a cone's apex), returns `Ok(false)` so the candidate falls back to `curved_loop_ccw`
/// without refusing valid input.
pub fn loop_wraps_periodic(
    k: &Kernel,
    surface: &Surface,
    natural: &Extent2d,
    lp: &[LoopCurve],
    tol: f64,
) -> Result<bool> {
    use crate::nurbs::b_spline_surface::p1::SurfParamType;
    let per_u = surface.is_periodic(k, natural, SurfParamType::U)?;
    let per_v = surface.is_periodic(k, natural, SurfParamType::V)?;
    if !per_u && !per_v {
        return Ok(false);
    }
    let Some(rec) = crate::surface::recognise::analytic_of(k, surface, tol)? else {
        return Ok(false);
    };
    match rec.implicit {
        Implicit::Cone { origin, axis, .. } => {
            let mut total = 0.0_f64;
            for lc in lp {
                let ivl = lc.curve.natural_interval();
                let Some(bs) = lc.curve.bspline_part(k)? else {
                    return Ok(false);
                };
                let Some(delta) = certified_azimuth_delta(&bs, ivl, origin, axis, tol)? else {
                    return Ok(false);
                };
                total += if lc.orient == OrientType::Same {
                    delta
                } else {
                    -delta
                };
            }
            Ok(total.abs() > crate::math::PI)
        }
        Implicit::Torus {
            centre,
            axis,
            major,
            ..
        } => {
            let mut total_az = 0.0_f64;
            let mut total_minor = 0.0_f64;
            for lc in lp {
                let ivl = lc.curve.natural_interval();
                let Some(bs) = lc.curve.bspline_part(k)? else {
                    return Ok(false);
                };
                let sign = if lc.orient == OrientType::Same {
                    1.0
                } else {
                    -1.0
                };
                let Some(delta_az) = certified_azimuth_delta(&bs, ivl, centre, axis, tol)? else {
                    return Ok(false);
                };
                let Some(delta_minor) =
                    certified_torus_minor_delta(&bs, ivl, centre, axis, major, tol)?
                else {
                    return Ok(false);
                };
                total_az += sign * delta_az;
                total_minor += sign * delta_minor;
            }
            Ok(total_az.abs() > crate::math::PI || total_minor.abs() > crate::math::PI)
        }
        // Simple closed loops on a plane or sphere are always contractible.
        Implicit::Plane { .. } | Implicit::Sphere { .. } => Ok(false),
    }
}
