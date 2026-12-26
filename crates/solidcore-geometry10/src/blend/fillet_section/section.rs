// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The G^n section generator: the blend surface of the order-n section between the rails,
//! on stations at the knots of the rails and the centre line (and where a foot crosses a
//! face's knot line), certified span by span, and the section's order of contact with a
//! face at a rail.
//!
//! Fork: `SmGnSectionFSG` (`SM_GN_MAX_ORDER`, `SM_GN_DEFAULT_THUMBWEIGHT`, the constructor,
//! `IsValid`, `CreateSurface`, `CreateSurfaceFromCurves`, `Build`, `ContactOrderAt`,
//! `GetOrder`, `GetThumbweight`, `GetCertifiedBound`, `GetCertifiedSpans`) in
//! `source/SMLib/inc/SmFilletSolver.h` and `source/SMLib/src/SmFilletSection.cpp`
//! (tangency-labs/smlib@11ea2d9; the equal area thumbweight resolved at every station
//! 7102bc5, any thumbweight below 1 b9d6a72; a ball whose radius varies, `SmGnLawRound`
//! = [`GnLawRound`], 0d43b4c); see [`super`] for the table.
//!
//! Deviations (0d43b4c): the law round's leader is the edge's curve as a B-spline curve;
//! a line edge's is its NURB, where the fork's copy of an `SmLine` evaluates by the
//! line's own `Evaluate` (a rounding-level difference, not compared). `std::sort` of
//! the solver's stations by t is the stable `sort_by` with `<`'s order (they differ only
//! for equal t). A certificate halves at most [`GN_HALVINGS_PER_SPAN`] spans per first
//! span plus [`GN_HALVING_BUDGET`] and is refused past it (the fork stops only past 4096
//! stations). A traced round's rails and uv curves hold a station's knot twice where they are
//! C1 there ([`c1_at`], #30754), the net's rows the same curves to rounding; the fork's
//! `sm_HermiteKnots` holds every inner one three times, as the net and the seeds still do.
pub(crate) use ::solidcore_geometry5::blend::fillet_section::section::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_section::section::*;
use crate::methods::*;

use super::certificate::{
    arc_rows, gn_certify_span_reusing, law_series, CertifiedLevel, GnLaw, GnVarying, NurbsCurve,
    SpanReuse,
};
use super::definition_box::{definition_enclosable, gn_def_face_of, GnDefs};
use super::form::{
    c1_at, gn_form, gn_form_normalized, hermite_knots, hermite_knots_held, hermite_points_sided,
    without_double,
};
use super::series::{Trunc, VSer};
use super::shared_profile::SharedProfile;
use super::station::{
    feet_on_knots, gn_solve_station_with, knot_line_turns, may_kink, smax, surface_partials, vec3,
    GnStation, Nurbs, StationOptions,
};
use super::tay::{
    acos_clamped, gn_area_sum, gn_half_angle, gn_invert, gn_target, gn_wedge_cos, GnAreaCells,
    Ring, Tay,
};
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionInput, SectionLimit};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::{Counted, Kernel};
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::p1::CanonicalSurfaceData;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::procedural_blend::chamfer::ChamferDefinition;
use crate::surface::procedural_blend::{
    count_area_root, BlendCounts, BlendDefinitionInput, ProceduralBlend,
};
use crate::surface::surface::{Surface, SurfaceKind};
use core::sync::atomic::{AtomicU32, Ordering};
use std::borrow::Cow;
use std::collections::BTreeMap;
use std::sync::Arc;

/// `sm_GnSolveStation(apFace, rLeader, s, seed, adR, adSide, sTr, tol, rStation, pR,
/// n, pSides, NULL, NULL, bBefore)` as `Build` calls it since 3bc54a4: the section's jets
/// of order n and up are the face curves' normal parts (`pR`: a radius law's series,
/// 0d43b4c).
#[allow(clippy::too_many_arguments)]
fn solve_top(
    k: &Kernel,
    faces: [&Surface; 2],
    center: &BSplineCurve,
    s: f64,
    seed: [f64; 4],
    r: [f64; 2],
    side: [f64; 2],
    tr: Trunc,
    tol: f64,
    n: usize,
    sides: Option<[i32; 4]>,
    before: bool,
    law: Option<&GnLaw<'_>>,
) -> Result<GnStation> {
    let series = law_series(law, s, tr.s(), before)?;
    let opts = StationOptions {
        law: series.as_ref(),
        rule: law.and_then(GnLaw::rule),
        top: n,
        sides,
        pin: None,
        before,
    };
    gn_solve_station_with(k, faces, center, s, seed, r, side, tr, tol, opts)
        .0
        .map(|(st, _)| st)
}

/// `EvaluateNormal(uv, TRUE, TRUE, sN)` then `Unitize` (both `SER`).
fn unit_normal(k: &Kernel, s: &Surface, uv: Point2) -> Result<Vec3> {
    s.evaluate_normal(k, uv, Side::Left, Side::Left)?.unitize()
}

/// The faces' NURBS data for the certificate (`Build`'s): every face a NURBS surface (an
/// analytic one by its net), and the faces that are blends by their definitions enclosed
/// over the certificate's boxes (WR-714, c5b6bb7).
///
/// # Errors
///
/// `SM_ERR` for a face that is not a NURBS surface, or a blend by its definition the
/// certificate does not enclose (only a round of one radius, on a round of one radius
/// between NURBS faces, with WR-714); those of [`Nurbs::of`] and of the enclosure.
pub fn certificate_faces<'a>(
    k: &Kernel,
    faces: [&'a Surface; 2],
    order: usize,
    has_law: bool,
) -> Result<([Nurbs; 2], GnDefs<'a>)> {
    let mut nurbs = Vec::new();
    // a face that is a blend by its definition: its definition enclosed over the
    // certificate's boxes (definition_partials_over_box), on the faces under it and its
    // leader, whatever its net (c5b6bb7, WR-714, #2570). A face that keeps an exact round's
    // definition (`Surface::set_exact_round`, #2485) is not one of these: its kind is its
    // net's, and that net is S at bound 0, re-certified as lying on the class's surface
    // derived from its supports (`ExactRound::recertify`), so enclosing its NURBS form
    // encloses its definition
    let mut defs = GnDefs::default();
    for (f, face) in faces.into_iter().enumerate() {
        let Some(bs) = super::station::as_b_spline(k, face)? else {
            // "a face that is not a NURBS surface: its blend of order 2 and up cannot
            // be certified"
            return Err(SolidError::blend(
                OP,
                BlendFailure::SectionUnsupported(SectionLimit::FaceNotNurbs),
            ));
        };
        if matches!(face.kind(), SurfaceKind::ProceduralBlend(_)) {
            // the certificate takes the face's partials to total order 7 in a round of
            // one radius (its fourth s-derivatives' Taylor form, gn_fourth_over), which
            // the definition's feet's series hold (SM_GN_MAXS); a law's touch circle,
            // or a G^n section, takes more: "a face that is a blend by its definition:
            // only a round of one radius is certified on it, and only on a round of one
            // radius between NURBS faces" (WR-714)
            let enclosed = order == 1 && !has_law && definition_enclosable(face);
            if !enclosed {
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::SectionUnsupported(SectionLimit::DefinitionFaceNotOneRadius),
                ));
            }
            if let Some(slot) = defs.faces.get_mut(f) {
                *slot = Some(gn_def_face_of(k, face)?);
            }
        }
        nurbs.push(Nurbs::of(&bs)?);
    }
    let mut it = nurbs.into_iter();
    let (Some(n0), Some(n1)) = (it.next(), it.next()) else {
        return Err(SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "the faces' NURBS data hold fewer than two faces: one is pushed for each \
                      of the two faces",
            },
        ));
    };
    Ok(([n0, n1], defs))
}

/// A blend's station system as `Build` solves it: the faces, the leader, the ball's
/// offsets and sides, the series' truncation, the section's order, whether the equal area
/// thumbweight is resolved at each station, and the radius law.
#[derive(Clone, Copy)]
pub struct StationSystem<'a> {
    /// The faces.
    pub(crate) faces: [&'a Surface; 2],
    /// The leader.
    pub(crate) leader: &'a BSplineCurve,
    /// The offsets.
    pub(crate) r: [f64; 2],
    /// The sides.
    pub(crate) side: [f64; 2],
    /// The truncation.
    pub(crate) tr: Trunc,
    /// n.
    pub(crate) n: usize,
    /// The equal area thumbweight, resolved per station.
    pub(crate) equal_area: bool,
    /// The radius law.
    pub(crate) law: Option<&'a GnLaw<'a>>,
}

impl StationSystem<'_> {
    /// The station at `s` from the feet `seed`, on the pieces after it along s (`sides`:
    /// a face's side where a foot is on one of its knot lines), its equal area thumbweight
    /// resolved.
    pub(crate) fn solve_after(
        &self,
        k: &Kernel,
        s: f64,
        seed: [f64; 4],
        sides: Option<[i32; 4]>,
    ) -> Result<GnStation> {
        let m = self.leader.evaluate_point(s)?;
        let mut st = solve_top(
            k,
            self.faces,
            self.leader,
            s,
            seed,
            self.r,
            self.side,
            self.tr,
            1.0e-9 * smax(1.0, m.length()),
            self.n,
            sides,
            false,
            self.law,
        )?;
        if self.equal_area {
            gn_station_thumbweight(k, self.n, self.r[0] * self.r[1], &mut st)?;
        }
        Ok(st)
    }

    /// The station's series on the pieces before it, for the span ending there: a Hermite
    /// span interpolates the values and s-derivatives of its own pieces, which the
    /// certificate bounds (3bc54a4).
    pub(crate) fn solve_before(&self, k: &Kernel, st: &mut GnStation) -> Result<()> {
        let on = [0, 1, 2, 3].map(|q| param(st, q, 0, 0));
        let m = self.leader.evaluate_point(st.s)?;
        let mut before = solve_top(
            k,
            self.faces,
            self.leader,
            st.s,
            on,
            self.r,
            self.side,
            self.tr,
            1.0e-9 * smax(1.0, m.length()),
            self.n,
            Some(st.before),
            true,
            self.law,
        )?;
        if self.equal_area {
            gn_station_thumbweight(k, self.n, self.r[0] * self.r[1], &mut before)?;
            st.wdsl = before.wds;
        }
        st.xl = before.x;
        st.fl = before.f;
        st.vl = before.v;
        st.sided = true;
        Ok(())
    }
}

/// "Certify geometry" off ([`Kernel::uncertified`]): a span's error estimated by sampling, in
/// place of [`gn_certify_span_reusing`]'s proof. At a quarter, half and three quarters of the
/// span the station is solved from the definition, and the span's Hermite rows (as the net
/// builds them: the end station's rows on the pieces before it) are compared, as rational
/// sections, with the station's own section at nine points across; the feet's uv Hermite
/// curves are compared on the forms the station solve evaluates the same way. Returns the
/// largest distance times [`SAMPLED_SAFETY`], or infinity where a sample is not solved (the
/// caller then halves the span). `before_memo` keeps each end station's series on the pieces
/// before it, solved once.
///
/// # Errors
///
/// A cancel or an empty fuel tank; every other failure is an infinite estimate.
fn sampled_span_error(
    k: &Kernel,
    sys: &StationSystem<'_>,
    nf: &NetForm,
    a: &GnStation,
    b: &GnStation,
    before_memo: &mut std::collections::HashMap<u64, GnStation>,
) -> Result<f64> {
    let ld = nf.width();
    // the end station with its series on the pieces before it (as `build` solves it)
    let bb = if let Some(st) = before_memo.get(&b.s.to_bits()) {
        *st
    } else {
        let mut st = *b;
        match sys.solve_before(k, &mut st) {
            Ok(()) => {}
            Err(e @ (SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })) => {
                return Err(e)
            }
            Err(_) => return Ok(f64::INFINITY),
        }
        before_memo.insert(b.s.to_bits(), st);
        st
    };
    let (Ok(ra), Ok(rb)) = (nf.station_rows(a), nf.station_rows(&bb)) else {
        return Ok(f64::INFINITY);
    };
    let mut before = bb;
    if bb.sided {
        before.x = bb.xl;
        before.f = bb.fl;
        before.v = bb.vl;
        before.wds = bb.wdsl;
    }
    let Ok(own) = nf.station_rows(&before) else {
        return Ok(f64::INFINITY);
    };
    let mut rb_own = rb.clone();
    rb_own.v = own.v;
    rb_own.w = own.w;
    let (hh, hw) = nf.span(a, &ra, &bb, &rb_own);
    let h = bb.s - a.s;
    // a rational section of homogeneous points and weights at u (de Casteljau)
    let section_at = |pts: &[Vec3], ws: &[f64], u: f64| -> Vec3 {
        let mut c: Vec<(Vec3, f64)> = pts.iter().copied().zip(ws.iter().copied()).collect();
        while c.len() > 1 {
            c = c
                .windows(2)
                .map(|w| match w {
                    [(p, a), (q, b)] => (*p * (1.0 - u) + *q * u, (1.0 - u) * a + u * b),
                    _ => (Vec3::new(f64::NAN, f64::NAN, f64::NAN), f64::NAN),
                })
                .collect();
        }
        c.first()
            .map_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN), |(p, w)| {
                *p * (1.0 / w)
            })
    };
    let mut err = 0.0_f64;
    for t in [0.25, 0.5, 0.75] {
        k.check_cancelled(OP_CERTIFY)?;
        let s = a.s + t * h;
        let mut seed = [0.0_f64; 4];
        for (c, sc) in seed.iter_mut().enumerate() {
            *sc = (1.0 - t) * param(a, c, 0, 0) + t * param(&bb, c, 0, 0);
        }
        let st = match sys.solve_after(k, s, seed, None) {
            Ok(st) => st,
            Err(e @ (SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })) => {
                return Err(e)
            }
            Err(_) => return Ok(f64::INFINITY),
        };
        let Ok(rs) = nf.station_rows(&st) else {
            return Ok(f64::INFINITY);
        };
        // the station's own section: its rows as a span of no length
        let (eh, ew) = nf.span(&st, &rs, &st, &rs);
        // the Hermite rows at t, row by row across (de Casteljau along s)
        let b3 = [
            det::powi(1.0 - t, 3),
            3.0 * t * det::powi(1.0 - t, 2),
            3.0 * t * t * (1.0 - t),
            det::powi(t, 3),
        ];
        let mut hp = Vec::new();
        let mut hwv = Vec::new();
        for j in 0..ld {
            let mut p = Vec3::new(0.0, 0.0, 0.0);
            let mut w = 0.0;
            for (i, bi) in b3.iter().enumerate() {
                p += hh
                    .get(i * ld + j)
                    .copied()
                    .unwrap_or(Vec3::new(f64::NAN, 0.0, 0.0))
                    * *bi;
                w += hw.get(i * ld + j).copied().unwrap_or(f64::NAN) * *bi;
            }
            hp.push(p);
            hwv.push(w);
        }
        let ep: Vec<Vec3> = eh.iter().take(ld).copied().collect();
        let ewv: Vec<f64> = ew.iter().take(ld).copied().collect();
        if ep.len() != ld || ewv.len() != ld {
            return Ok(f64::INFINITY);
        }
        for iu in 0..=8 {
            let u = f64::from(iu) / 8.0;
            let d = (section_at(&hp, &hwv, u) - section_at(&ep, &ewv, u)).length();
            if !d.is_finite() {
                return Ok(f64::INFINITY);
            }
            err = smax(err, d);
        }
        // the feet's uv Hermite curves, on their faces
        for f in 0..2 {
            let mut uv = [0.0_f64; 2];
            for (c, x) in uv.iter_mut().enumerate() {
                let q = 2 * f + c;
                let v0 = param(a, q, 0, 0);
                let v1 = param(&bb, q, 0, 0);
                let d0 = param(a, q, 1, 0) * h;
                let d1 = param_in(&bb, q, 1, 0) * h;
                let h00 = 2.0 * t * t * t - 3.0 * t * t + 1.0;
                let h10 = t * t * t - 2.0 * t * t + t;
                let h01 = -2.0 * t * t * t + 3.0 * t * t;
                let h11 = t * t * t - t * t;
                *x = h00 * v0 + h10 * d0 + h01 * v1 + h11 * d1;
            }
            let Some(face) = sys.faces.get(f) else {
                continue;
            };
            // (on the form the station solve evaluates: a support's NURBS form, a blend's
            // definition)
            let [u, v] = uv;
            let at = Point2::new(u, v);
            let p = if matches!(face.kind(), SurfaceKind::ProceduralBlend(_)) {
                face.evaluate_point(k, at)
            } else {
                match super::station::as_b_spline(k, face) {
                    Ok(Some(bs)) => bs.evaluate_point(at),
                    _ => face.evaluate_point(k, at),
                }
            };
            let Ok(p) = p else {
                continue;
            };
            let d = (p - foot(&st, f, 0, 0)).length();
            if !d.is_finite() {
                return Ok(f64::INFINITY);
            }
            err = smax(err, d);
        }
    }
    Ok(err * SAMPLED_SAFETY)
}

/// Methods of [`GnSectionFsg`] that need more than its own crate has.
pub trait GnSectionFsgInGeometry10: Sized {
    fn create_surface(
        &mut self,
        k: &Kernel,
        approx_tol_3d: f64,
        center_line: &BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        surfaces: [&Surface; 2],
        uvs: [&mut BSplineCurve; 2],
    ) -> Result<Surface>;
    fn create_surface_from_curves(
        &mut self,
        k: &Kernel,
        center_line: &BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        approx_tol_3d: f64,
        faces: GnFaces<'_>,
    ) -> Result<Surface>;
    #[allow(clippy::too_many_arguments)]
    fn build_with_radius(
        &mut self,
        k: &Kernel,
        center: &BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        tol: f64,
        faces: [&Surface; 2],
        uvs: [&mut BSplineCurve; 2],
        replace_rails: bool,
        radius: f64,
    ) -> Result<Surface>;
    #[allow(clippy::too_many_arguments)]
    fn build_given_ball(
        &mut self,
        k: &Kernel,
        center: &mut BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        tol: f64,
        faces: [&Surface; 2],
        uvs: [&mut BSplineCurve; 2],
        radius: f64,
        law: Option<&GnLawRound<'_>>,
    ) -> Result<Option<Surface>>;
    #[allow(clippy::too_many_arguments)]
    fn build_chord(
        &mut self,
        k: &Kernel,
        center: &BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        tol: f64,
        faces: [&Surface; 2],
        uvs: [&mut BSplineCurve; 2],
        offsets: [f64; 2],
        chamfer: ChamferDefinition,
    ) -> Result<Option<Surface>>;
    #[allow(clippy::too_many_arguments)]
    fn build(
        &mut self,
        k: &Kernel,
        center: &BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        tol: f64,
        faces: [&Surface; 2],
        uvs: [&mut BSplineCurve; 2],
        replace_rails: bool,
        radii: [f64; 2],
        feet_check: bool,
        law_round: Option<&GnLawRound<'_>>,
        chamfer: Option<ChamferDefinition>,
    ) -> Result<Option<Built>>;
    #[allow(clippy::too_many_arguments)]
    fn certify(
        &self,
        k: &Kernel,
        faces: [&Surface; 2],
        center: &BSplineCurve,
        stations: Vec<GnStation>,
        r: [f64; 2],
        side: [f64; 2],
        tr: Trunc,
        tol: f64,
        equal_area: bool,
        law: Option<&GnLaw<'_>>,
        net_law: bool,
    ) -> Result<(Vec<GnStation>, f64, usize, [usize; 2])>;
    #[allow(clippy::too_many_arguments)]
    fn contact_order_at(
        &self,
        k: &Kernel,
        faces: [&Surface; 2],
        center: &BSplineCurve,
        s: f64,
        seed: [f64; 4],
        rail_points: [Point3; 2],
        rail: usize,
    ) -> Result<usize>;
}

impl GnSectionFsgInGeometry10 for GnSectionFsg {
    /// `CreateSurface`: the blend surface between the solver's rails. The solver's faces
    /// are its offset surfaces; the section is built on the faces under them (an offset
    /// surface's base, else the surface itself). The rails and their uv curves are rebuilt
    /// on the section's stations from the same exact feet, so that the surface's
    /// boundaries are the rails.
    ///
    /// # Errors
    ///
    /// Those of `Build`.
    fn create_surface(
        &mut self,
        k: &Kernel,
        approx_tol_3d: f64,
        center_line: &BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        surfaces: [&Surface; 2],
        uvs: [&mut BSplineCurve; 2],
    ) -> Result<Surface> {
        let [s1, s2] = surfaces;
        let (f1, f2) = (face_of(s1), face_of(s2));
        let faces = [f1.as_ref(), f2.as_ref()];
        self.build(
            k,
            center_line,
            rails,
            approx_tol_3d,
            faces,
            uvs,
            true,
            [0.0, 0.0],
            false,
            None,
            None,
        )?
        .map(|(s, _)| s)
        .ok_or_else(no_surface_built)
    }

    /// `CreateSurfaceFromCurves`: the blend surface between two rails on the faces'
    /// surfaces, about the centre line. The rails and uv curves are not changed.
    ///
    /// # Errors
    ///
    /// Those of `Build`.
    fn create_surface_from_curves(
        &mut self,
        k: &Kernel,
        center_line: &BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        approx_tol_3d: f64,
        faces: GnFaces<'_>,
    ) -> Result<Surface> {
        let [u1, u2] = faces.uv;
        let mut uv1 = u1.clone();
        let mut uv2 = u2.clone();
        self.build(
            k,
            center_line,
            rails,
            approx_tol_3d,
            faces.surfaces,
            [&mut uv1, &mut uv2],
            false,
            [0.0, 0.0],
            false,
            None,
            None,
        )?
        .map(|(s, _)| s)
        .ok_or_else(no_surface_built)
    }

    /// `Build(..., bReplaceRails, rpFilletSurface, dRadius)` (cc08236): [`Self::build`]
    /// with the ball's radius given (`radius > 0`: the solver's offsets; 0: as the rails
    /// stand off the centre line), on the faces themselves (not offset surfaces). The
    /// order-1 section, the ball's exact circle, is built only here (the fork's circle
    /// generator calls it, cc08236).
    ///
    /// # Errors
    ///
    /// Those of `Build`.
    #[allow(clippy::too_many_arguments)]
    fn build_with_radius(
        &mut self,
        k: &Kernel,
        center: &BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        tol: f64,
        faces: [&Surface; 2],
        uvs: [&mut BSplineCurve; 2],
        replace_rails: bool,
        radius: f64,
    ) -> Result<Surface> {
        self.build(
            k,
            center,
            rails,
            tol,
            faces,
            uvs,
            replace_rails,
            [radius, radius],
            false,
            None,
            None,
        )?
        .map(|(s, _)| s)
        .ok_or_else(no_surface_built)
    }

    /// `Build(..., TRUE, rpFilletSurface, dRadius, &bNotTheFeet)` as the fork's circle
    /// generator calls it (cc08236, 308cc40, c596548): the rails and uv curves replaced,
    /// the ball's radius given; `None` (nothing built, the rails and uv curves unchanged)
    /// where the solver's rails are not that ball's feet on the two faces: a station that
    /// does not solve from them (Newton from within the tolerance of a regular root
    /// converges), or a foot farther than `tol` from its rail (a rail held on a face's
    /// boundary while the ball rolls on its edge).
    ///
    /// # Errors
    ///
    /// Those of `Build`.
    ///
    /// `law` (0d43b4c): a ball whose radius varies, its law and leader (`radius` unused);
    /// the stations are then the solver's own and the leader's and law's knots between,
    /// and the centre line becomes the balls' centres over t with the rails.
    #[allow(clippy::too_many_arguments)]
    fn build_given_ball(
        &mut self,
        k: &Kernel,
        center: &mut BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        tol: f64,
        faces: [&Surface; 2],
        uvs: [&mut BSplineCurve; 2],
        radius: f64,
        law: Option<&GnLawRound<'_>>,
    ) -> Result<Option<Surface>> {
        let built = self.build(
            k,
            center,
            rails,
            tol,
            faces,
            uvs,
            true,
            [radius, radius],
            true,
            law,
            None,
        )?;
        Ok(built.map(|(s, c)| {
            if let Some(c) = c {
                *center = c;
            }
            s
        }))
    }

    /// The chord (order 0, a chamfer; solidcore's, #2486) between the feet of the point at
    /// `offsets` off the two faces, as [`Self::build_given_ball`] builds the ball's circle:
    /// the rails and uv curves replaced by the stations' feet, the surface the chamfer by
    /// its definition, `chamfer` its sizes. `None` (nothing built, the rails and uv curves
    /// unchanged) where the solver's rails are not those feet.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a generator that is not the chord; those of `Build`.
    #[allow(clippy::too_many_arguments)]
    fn build_chord(
        &mut self,
        k: &Kernel,
        center: &BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        tol: f64,
        faces: [&Surface; 2],
        uvs: [&mut BSplineCurve; 2],
        offsets: [f64; 2],
        chamfer: ChamferDefinition,
    ) -> Result<Option<Surface>> {
        if self.order != 0 {
            return Err(SolidError::invalid_input(
                OP,
                "a chamfer is the chord, order 0",
            ));
        }
        let built = self.build(
            k,
            center,
            rails,
            tol,
            faces,
            uvs,
            true,
            offsets,
            true,
            None,
            Some(chamfer),
        )?;
        Ok(built.map(|(s, _)| s))
    }

    /// `Build`: the G^n blend surface between the rails, its stations the knots of the
    /// rails and the centre line. `replace_rails`: the rails and uv curves become the
    /// jets' own order-0 curves (the surface's boundaries). The surface's u is the rails'
    /// parameter, v the section's t, from the first rail (v = 0) to the second (v = 1).
    /// `radius` (cc08236): the ball's radius where the solver gives it (its offsets'), 0
    /// for as the rails stand off the centre line. Order 1, the ball's exact circle
    /// ([`ArcSection::is_exact_circle`]), is the rational quadratic arc between the rails
    /// (cc08236).
    #[allow(clippy::too_many_arguments)]
    fn build(
        &mut self,
        k: &Kernel,
        center: &BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        tol: f64,
        faces: [&Surface; 2],
        uvs: [&mut BSplineCurve; 2],
        replace_rails: bool,
        radii: [f64; 2],
        feet_check: bool,
        law_round: Option<&GnLawRound<'_>>,
        chamfer: Option<ChamferDefinition>,
    ) -> Result<Option<Built>> {
        // a ball whose radius varies (the ball's circle only): its law r(t) and the curve
        // whose planes square to it at t hold the ball's centre (the solver's), t the
        // stations' parameter (0d43b4c)
        if law_round.is_some() && self.order != 1 {
            return Err(SolidError::invalid_input(
                OP,
                "a radius law is for the ball's circle",
            ));
        }
        let leader: &BSplineCurve = law_round.map_or(center, |l| l.leader);
        let n = self.order;
        let exact_circle = n == 1 && self.arcs.is_exact_circle();
        // the chord (#2486): a chamfer, its sizes given
        let chord = n == 0 && chamfer.is_some() && law_round.is_none();
        if !chord && !exact_circle && !Self::is_valid(n, self.thumbweight) {
            return Err(SolidError::invalid_input(
                OP,
                "the order must be 1 (the ball's circle) or 2 to 4 with a thumbweight below 1",
            ));
        }
        let [rail1, rail2] = rails;
        let (c_min, c_max) = interval(center);
        // the stations: the unique knots of the rails and the centre line; with a law, the
        // solver's own stations' t (their feet the seeds) and the leader's and the law's
        // knots between
        let mut ss: Vec<f64> = Vec::new();
        let mut law_seeds: Vec<[f64; 4]> = Vec::new(); // with a law: each station's seed
        let mut law_foot: Vec<bool> = Vec::new(); // and whether it is one of the solver's
        let mut law_cp: Vec<f64> = Vec::new(); // and then its parameter on the rails
        let (mut i_min, mut i_max) = (c_min, c_max);
        if let Some(lr) = law_round {
            // each solver's station: its t, and its feet as the solver's uv curves hold
            // them at its curve parameter (the rails' and uv curves' own, which is not t)
            let mut pts: Vec<(f64, [f64; 5])> = Vec::new();
            for p in lr.points {
                let cp = p.curve_parameter;
                let w0 = uvs[0].evaluate_point(cp)?;
                let w1 = uvs[1].evaluate_point(cp)?;
                let Some(&t) = p.user_doubles.first().filter(|t| t.is_finite()) else {
                    return Err(SolidError::blend(
                        OP,
                        BlendFailure::SectionDegenerate(SectionDegeneracy::NoLength),
                    ));
                };
                pts.push((t, [w0.x, w0.y, w1.x, w1.y, cp]));
            }
            // (std::sort by `<`)
            pts.sort_by(|a, b| a.0.total_cmp(&b.0));
            let (Some(&(t_front, _)), Some(&(t_back, _))) = (pts.first(), pts.last()) else {
                // "the round's stations have no length"
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::SectionDegenerate(SectionDegeneracy::NoLength),
                ));
            };
            let has_length = t_back > t_front;
            if pts.len() < 2 || !has_length {
                // "the round's stations have no length"
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::SectionDegenerate(SectionDegeneracy::NoLength),
                ));
            }
            i_min = t_front;
            i_max = t_back;
            if let Some(r) = lr.range {
                let inside = r.min() >= t_front && r.max() <= t_back && r.max() > r.min();
                if !inside {
                    // "the round's range is not within its stations"
                    return Err(SolidError::blend(
                        OP,
                        BlendFailure::SectionInputInvalid(SectionInput::RangeOutsideStations),
                    ));
                }
                i_min = r.min();
                i_max = r.max();
            }
            let law_scale = smax(1.0, i_max - i_min);
            let mut at: Vec<f64> = if lr.range.is_none() {
                pts.iter().map(|p| p.0).collect()
            } else {
                let mut at = vec![i_min, i_max];
                for p in &pts {
                    if p.0 > i_min && p.0 < i_max {
                        at.push(p.0);
                    }
                }
                at
            };
            for c in [lr.leader, lr.law] {
                for kn in c.knots(None)?.0 {
                    if kn > i_min + 1.0e-9 * law_scale && kn < i_max - 1.0e-9 * law_scale {
                        at.push(kn);
                    }
                }
            }
            at.sort_by(f64::total_cmp);
            for &aj in &at {
                if ss.last().is_some_and(|&b| aj - b <= 1.0e-9 * law_scale) {
                    continue;
                }
                // the seed: the solver's station at t, or between the two about it
                let mut kk = 0;
                while pts.get(kk + 1).is_some_and(|p| p.0 <= aj) {
                    kk += 1;
                }
                let (Some(&(tk, xk)), next) = (pts.get(kk), pts.get(kk + 1)) else {
                    return Err(SolidError::blend(
                        OP,
                        BlendFailure::Defect {
                            why: "the round has no solver's station at the parameter: there \
                                  are at least two, and the search stops on one",
                        },
                    ));
                };
                let mut x = xk;
                let foot = (tk - aj).abs() <= 1.0e-9 * law_scale;
                if let (false, Some(&(tk1, xk1))) = (foot, next) {
                    let w = (aj - tk) / (tk1 - tk);
                    for (xq, (&a, &b)) in x.iter_mut().zip(xk.iter().zip(&xk1)) {
                        *xq = (1.0 - w) * a + w * b;
                    }
                }
                ss.push(aj);
                law_seeds.push([x[0], x[1], x[2], x[3]]);
                law_foot.push(foot);
                law_cp.push(x[4]);
            }
        }
        let scale = smax(1.0, i_max - i_min);
        // the equal area thumbweight is resolved per station, from its own wedge
        let equal_area = self.thumbweight == GN_THUMBWEIGHT_EQUAL_AREA;
        for c in [center, &*rail1, &*rail2] {
            if law_round.is_some() {
                break;
            }
            let (lo, hi) = interval(c);
            if (lo - c_min).abs() > 1.0e-9 * scale || (hi - c_max).abs() > 1.0e-9 * scale {
                // "the rails and the centre line run over different intervals"
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::SectionInputInvalid(SectionInput::IntervalsDiffer),
                ));
            }
            ss.extend(c.knots(None)?.0);
        }
        if law_round.is_none() {
            ss.sort_by(f64::total_cmp);
            let mut unique: Vec<f64> = Vec::new();
            for &s in &ss {
                if unique.last().is_none_or(|&b| s - b > 1.0e-9 * scale) {
                    unique.push(s);
                }
            }
            if let Some(f) = unique.first_mut() {
                *f = c_min;
            }
            if let Some(l) = unique.last_mut() {
                *l = c_max;
            }
            ss = unique;
        }
        if ss.len() < 2 {
            // "the rails have no length"
            return Err(SolidError::blend(
                OP,
                BlendFailure::SectionDegenerate(SectionDegeneracy::NoLength),
            ));
        }
        // (on the curves' own parameter: with a law it is not t, and the first station is the
        // round's start, i_min, at its parameter on the rails; a piece of a law-cornered
        // round starts inside them, where the rails' own start may be past its ball's
        // fading to a point)
        let s_first = match law_cp.first() {
            Some(&cp) if law_round.is_some() => cp,
            _ => c_min,
        };

        // the offsets and the sides, at the first station: the centre line there is the
        // ball's centre
        let mut r = [0.0_f64; 2];
        let mut side = [0.0_f64; 2];
        {
            let m = center.evaluate_point(s_first)?;
            let law_r = match law_round {
                Some(l) => l.law.evaluate_point(i_min)?.x,
                None => 0.0,
            };
            let rl: [&BSplineCurve; 2] = [&*rail1, &*rail2];
            let rows = r
                .iter_mut()
                .zip(side.iter_mut())
                .zip(rl)
                .zip(uvs.iter())
                .zip(faces)
                .zip(radii);
            for (((((rf, sf), rail), uv), face), radius) in rows {
                let rho = rail.evaluate_point(s_first)?;
                let w = uv.evaluate_point(s_first)?;
                let nrm = unit_normal(k, face, Point2::new(w.x, w.y))?;
                let off = m - rho;
                // the ball's radius where the solver gives it (its offsets'), else as the
                // rails stand off
                *rf = if law_round.is_some() {
                    law_r
                } else if radius > 0.0 {
                    radius
                } else {
                    off.length()
                };
                *sf = if off.dot(nrm) >= 0.0 { 1.0 } else { -1.0 };
                let has_radius = *rf > tol;
                if !has_radius {
                    // "the ball has no radius at the rails' start"
                    return Err(SolidError::blend(
                        OP,
                        BlendFailure::SectionDegenerate(SectionDegeneracy::BallHasNoRadius),
                    ));
                }
            }
        }

        // a ball of one radius on supports of one height profile closes on the profiles'
        // parameters, so that its stations solve up to where its rails meet (with offsets
        // read from the rails' standoff the two can differ, and then the heights do not agree)
        let shared = if n == 1 && law_round.is_none() && r[0] == r[1] {
            let mut feet = Vec::new();
            for &s in &ss {
                let (w0, w1) = (uvs[0].evaluate_point(s)?, uvs[1].evaluate_point(s)?);
                feet.push([w0.x, w0.y, w1.x, w1.y]);
            }
            SharedProfile::of(k, faces, side, &feet, tol)?
        } else {
            None
        };
        let gn_law = section_law(law_round.map(|l| l.law), chamfer, shared)?;
        let gn_law = gn_law.as_ref();

        // every station's feet and their series: values and s-derivatives (sigma order
        // 1), jets to order n (the ball's circle takes the rails and the centre only;
        // with a law the centre to one order more, for the touch circle's m')
        let tr = Trunc::new(
            if law_round.is_some() { 2 } else { 1 },
            if n >= 2 { n } else { 0 },
        )?;
        let mut stations: Vec<GnStation> = Vec::new();
        for (j, &s) in ss.iter().enumerate() {
            k.check_cancelled(OP_BUILD)?;
            let seed = if law_round.is_some() {
                law_seeds.get(j).copied().ok_or_else(|| {
                    SolidError::blend(
                        OP,
                        BlendFailure::Defect {
                            why: "a station has no seed: with a law, each station's seed is \
                                  pushed with the station",
                        },
                    )
                })?
            } else {
                let w0 = uvs[0].evaluate_point(s)?;
                let w1 = uvs[1].evaluate_point(s)?;
                [w0.x, w0.y, w1.x, w1.y]
            };
            // a constant ball: the station's centre on the centre line at the same offsets
            let m = leader.evaluate_point(s)?;
            let solve_tol = 1.0e-9 * smax(1.0, m.length());
            // with a ball of a given radius or law (feet_check), a station that does not
            // solve from the solver's rails (Newton from within the tolerance of a regular
            // root converges) says the rails are not that ball's feet there (c596548)
            let series = law_series(gn_law, s, tr.s(), false)?;
            let opts = StationOptions {
                law: series.as_ref(),
                rule: gn_law.and_then(GnLaw::rule),
                top: n,
                sides: None,
                pin: None,
                before: false,
            };
            let solved =
                gn_solve_station_with(k, faces, leader, s, seed, r, side, tr, solve_tol, opts);
            let st = match solved.0 {
                Ok((st, _)) => st,
                // a cancel (#2136) is not a refused ball: it ends the operation
                Err(e @ (SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })) => {
                    return Err(e)
                }
                Err(_) if feet_check => return Ok(None),
                Err(e) => return Err(e),
            };
            for (f, &rf) in r.iter().enumerate() {
                let rho = foot(&st, f, 0, 0);
                // the ball's circle of a given radius: the solver's rails are this ball's
                // feet on the two faces, or the round is not their ball's (a rail held on
                // a face's boundary, the ball rolling on its edge), which the caller
                // builds otherwise (308cc40)
                if feet_check {
                    // with a law, the solver's stations' feet are (0d43b4c)
                    if law_round.is_some() && !law_foot.get(j).copied().unwrap_or(false) {
                        continue;
                    }
                    let at = if law_round.is_some() {
                        law_cp.get(j).copied().unwrap_or(f64::NAN)
                    } else {
                        s
                    };
                    let rail: &BSplineCurve = if f == 0 { rail1 } else { rail2 };
                    if rail.evaluate_point(at)?.distance(rho) > tol {
                        return Ok(None);
                    }
                    continue;
                }
                if (m.distance(rho) - rf).abs() > smax(tol, 1.0e-6 * rf) {
                    return Err(SolidError::invalid_input(
                        OP,
                        "a section of order 2 and up is built for a ball of one radius only",
                    ));
                }
            }
            stations.push(st);
        }

        // the certificate
        let (mut stations, bound, spans, [certifications, halvings]) = self.certify(
            k,
            faces,
            leader,
            stations,
            r,
            side,
            tr,
            tol,
            equal_area,
            gn_law,
            law_round.is_some(),
        )?;
        self.certified_bound = bound;
        self.certified_spans = spans;
        self.certifications = certifications;
        self.halvings = halvings;
        let ss: Vec<f64> = stations.iter().map(|st| st.s).collect();

        // each station's series on the pieces before it, for the span ending there: a
        // Hermite span interpolates the values and s-derivatives of its own pieces, which
        // the certificate bounds (3bc54a4)
        let system = StationSystem {
            faces,
            leader,
            r,
            side,
            tr,
            n,
            equal_area,
            law: gn_law,
        };
        for st in stations.iter_mut().skip(1) {
            k.check_cancelled(OP_BUILD)?;
            system.solve_before(k, st)?;
        }
        // a blend that closes on itself has one station at its seam, solved at the leader's
        // start on the pieces after it and at its end on the pieces before it. A span
        // ending at a station takes the station's values, so the end takes the start's:
        // where a support's normal differs across a knot line at the seam, the two solves
        // differ by that jump, and the net's end rows would stand apart by it
        if let [first, .., last] = stations.as_mut_slice() {
            let at = |st: &GnStation, q: usize| st.v.a.get(q).map_or(f64::NAN, |c| c.at(0, 0));
            let m0 = Vec3::new(at(first, 0), at(first, 1), at(first, 2));
            let m1 = Vec3::new(at(last, 0), at(last, 1), at(last, 2));
            // (the station solve's tolerance: within it two stations are one point)
            let same = 1.0e-9 * smax(1.0, m0.length());
            let closes = m0.distance(m1) <= same
                && (0..2).all(|f| foot(first, f, 0, 0).distance(foot(last, f, 0, 0)) <= same);
            if closes {
                for (lf, ff) in last.f.iter_mut().zip(&first.f) {
                    for (lq, fq) in lf.a.iter_mut().zip(&ff.a) {
                        for kk in 0..=n {
                            lq.set(0, kk, fq.at(0, kk));
                        }
                    }
                }
                for (lq, fq) in last.v.a.iter_mut().zip(&first.v.a) {
                    lq.set(0, 0, fq.at(0, 0));
                }
            }
        }

        let ld = section_width(n); // the section's control points across

        // the jets' Hermite curves along s, all on the stations' knots
        let (u_knots, u_mult) = hermite_knots(&ss);
        let mut jets: [Vec<Vec<Vec3>>; 2] = [Vec::new(), Vec::new()];
        for (f, jf) in jets.iter_mut().enumerate() {
            for kk in 0..=n {
                let v: Vec<Vec3> = stations.iter().map(|st| foot(st, f, 0, kk)).collect();
                let d: Vec<Vec3> = stations.iter().map(|st| foot(st, f, 1, kk)).collect();
                let d_in: Vec<Vec3> = stations.iter().map(|st| foot_in(st, f, 1, kk)).collect();
                jf.push(hermite_points_sided(&ss, &v, &d, &d_in));
            }
        }
        let jet = |f: usize, kk: usize, i: usize| -> Vec3 {
            jets.get(f)
                .and_then(|j| j.get(kk))
                .and_then(|j| j.get(i))
                .copied()
                .unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN))
        };
        let lnu = jets[0].first().map_or(0, Vec::len);

        // the homogeneous control points W P and weights W, [i along s][j across], span by
        // span (a span's first row is the one before's last)
        let net_form = NetForm {
            n,
            thumbweight: self.thumbweight,
            equal_area,
            law: law_round.is_some(),
        };
        let mut rows = Vec::new();
        for st in &stations {
            k.check_cancelled(OP_BUILD)?;
            rows.push(net_form.station_rows(st)?);
        }
        let mut spans: Vec<(Vec<Vec3>, Vec<f64>)> = Vec::new();
        let ends = stations.iter().zip(&rows);
        for ((a, ra), (b, rb)) in ends.clone().zip(ends.skip(1)) {
            k.check_cancelled(OP_BUILD)?;
            spans.push(net_form.span(a, ra, b, rb));
        }
        // the feet's uv curves, the definition's seeds (below): the Hermite interpolants of
        // the stations' feet
        let uv_rows: Vec<Vec<Vec3>> = (0..2)
            .map(|f| {
                let at = |o: usize, p: &dyn Fn(&GnStation, usize, usize, usize) -> f64| {
                    stations
                        .iter()
                        .map(|st| Vec3::new(p(st, 2 * f, o, 0), p(st, 2 * f + 1, o, 0), 0.0))
                        .collect::<Vec<Vec3>>()
                };
                hermite_points_sided(&ss, &at(0, &param), &at(1, &param), &at(1, &param_in))
            })
            .collect();
        // the stations where the rails and the uv curves are all C1: there each holds the
        // knot twice, a row fewer for the same curve, the net's row to rounding (#30754); the
        // net and its certificate keep the stations' rows
        let mut double = vec![true; ss.len()];
        for cps in jets.iter().filter_map(|j| j.first()).chain(&uv_rows) {
            let row = |i: usize| cps.get(i).map(|p| [p.x, p.y, p.z, 1.0]);
            for (j, dj) in double.iter_mut().enumerate() {
                *dj = *dj && c1_at(&ss, j, &row);
            }
        }
        let (held_knots, held_mult) = hermite_knots_held(&ss, &double);
        let surface = net_of_spans(&ss, &spans, ld)?;
        // each span's own Hermite rows, which its certificate bounds against the
        // definition: at the station ending it, the values of the pieces before the
        // station, where the net's row there holds the values of the pieces after it. The
        // two differ where a support's normal differs across a knot line under a foot (by
        // about the ball's radius times that angle), and at the seam of a blend that
        // closes on itself; they are the same rows everywhere else
        let mut own_spans: Vec<(Vec<Vec3>, Vec<f64>)> = Vec::new();
        let ending = stations.iter().zip(&rows).skip(1);
        for ((a, ra), (b, rb)) in stations.iter().zip(&rows).zip(ending) {
            k.check_cancelled(OP_BUILD)?;
            let mut before = *b;
            if b.sided {
                before.x = b.xl;
                before.f = b.fl;
                before.v = b.vl;
                before.wds = b.wdsl;
            }
            let own = net_form.station_rows(&before)?;
            let mut rb_own = rb.clone();
            rb_own.v = own.v;
            rb_own.w = own.w;
            own_spans.push(net_form.span(a, ra, b, &rb_own));
        }

        // the feet's uv curves (`uv_rows`): the definition's seeds (4a10ed8), on the net's
        // knots; the rails and uv curves become them with `replace_rails`, on the held ones
        let mut seeds: Vec<BSplineCurve> = Vec::new();
        for (f, (rail, uv)) in [rail1, rail2].into_iter().zip(uvs).enumerate() {
            let uv_full = uv_rows.get(f).map_or(&[][..], Vec::as_slice);
            let uv_cps = without_double(uv_full, 1, &double);
            let dim = uv.dim;
            let seed_data = CanonicalData {
                dim,
                degree: 3,
                control_points: uv_full,
                form: BSplineCurveForm::Unspecified,
                knot_multiplicities: &u_mult,
                knots: &u_knots,
                knot_type: KnotType::Unspecified,
                weights: None,
                trim: None,
            };
            let uv_data = CanonicalData {
                control_points: &uv_cps,
                knot_multiplicities: &held_mult,
                knots: &held_knots,
                ..seed_data
            };
            // (apUV[f]->Copy, then SetCanonical on the copy)
            let mut seed = uv.clone();
            seed.set_canonical(&seed_data)?;
            seeds.push(seed);
            if replace_rails {
                let rail_cps: Vec<Point3> = (0..lnu).map(|i| jet(f, 0, i)).collect();
                let rail_cps = without_double(&rail_cps, 1, &double);
                rail.set_canonical(&CanonicalData {
                    dim: 3,
                    degree: 3,
                    control_points: &rail_cps,
                    form: BSplineCurveForm::Unspecified,
                    knot_multiplicities: &held_mult,
                    knots: &held_knots,
                    knot_type: KnotType::Unspecified,
                    weights: None,
                    trim: None,
                })?;
                uv.set_canonical(&uv_data)?;
            }
        }
        // with a law the rails now run over t: the centre line too, the balls' centres at
        // the stations (0d43b4c)
        let mut new_center: Option<BSplineCurve> = None;
        if replace_rails && law_round.is_some() {
            let mut v = Vec::new();
            let mut d = Vec::new();
            let mut d_in = Vec::new();
            for st in &stations {
                let vin = if st.sided { &st.vl } else { &st.v };
                let [x, y, z] = &st.v.a;
                let [xi, yi, zi] = &vin.a;
                v.push(Vec3::new(x.at(0, 0), y.at(0, 0), z.at(0, 0)));
                d.push(Vec3::new(x.at(1, 0), y.at(1, 0), z.at(1, 0)));
                d_in.push(Vec3::new(xi.at(1, 0), yi.at(1, 0), zi.at(1, 0)));
            }
            let cps = hermite_points_sided(&ss, &v, &d, &d_in);
            let mut c = center.clone();
            c.set_canonical(&CanonicalData {
                dim: 3,
                degree: 3,
                control_points: &cps,
                form: BSplineCurveForm::Unspecified,
                knot_multiplicities: &u_mult,
                knots: &u_knots,
                knot_type: KnotType::Unspecified,
                weights: None,
                trim: None,
            })?;
            new_center = Some(c);
        }
        // the blend by its definition on this net (4a10ed8): the faces, the ball's offsets
        // and sides, the section, the centre line as the leader the stations were solved
        // in, the seeds, the certified bound
        let (Some(seed0), Some(seed1)) = (seeds.first(), seeds.get(1)) else {
            return Err(SolidError::blend(
                OP,
                BlendFailure::Defect {
                    why: "the definition has fewer than two seeds: one is built for each of \
                          the two rails",
                },
            ));
        };
        // its bound: the certificate's, of the Hermite rows; how far the net stored (its
        // control points divided out of the rows and its weights scaled, each rounded) is
        // from them; and three floors, how far rows computed again may be (#2388)
        // (measured to each span's own rows: the certificate's bound is from those)
        let rounding = super::recertify::stored_net_distance(&surface, &own_spans, ld)?
            + 3.0 * super::recertify::precision_floor(k, faces, n as u32, &surface)?;
        let input = BlendDefinitionInput {
            supports: faces,
            sides: side,
            offsets: match chamfer {
                Some(c) => c.signed_lengths(r)?,
                None => r,
            },
            law: law_round.map(|l| l.law),
            order: n as u32,
            thumbweight: self.thumbweight,
            leader,
            seeds: [seed0, seed1],
            bound: self.certified_bound + rounding,
            chamfer,
        };
        let mut blend = ProceduralBlend::create(k, &surface, &input, |order, w| {
            Self::is_valid(order as usize, w)
        })?;
        // its bound sampled, not proved ("Certify geometry" off): marked so a reader proves it.
        // A chamfer held at every station is proved either way (T-7073): its stations are
        // solved from the feet's normals, which sampling the rails does not check
        if k.uncertified()
            && chamfer
                .and_then(ChamferDefinition::station_setbacks)
                .is_none()
        {
            blend.mark_uncertified();
        }
        Ok(Some((Surface::from(blend), new_center)))
    }

    /// The certificate block of `Build`: a station wherever a foot crosses a knot line of
    /// its face, then each span's bound (`sm_GnCertifySpan`) at most a tenth of the
    /// tolerance, a span over it halved (a station solved at its middle) until none is.
    /// Returns the stations, the largest bound, the number of spans, and the span
    /// certifications made and spans halved. A round of halvings that would pass the budget
    /// ([`GN_HALVINGS_PER_SPAN`] per first span plus `self.halving_budget`,
    /// [`GN_HALVING_BUDGET`]), or a certificate past
    /// [`GN_MAX_STATIONS`], is refused: [`BlendFailure::NotCertified`].
    #[allow(clippy::too_many_arguments)]
    fn certify(
        &self,
        k: &Kernel,
        faces: [&Surface; 2],
        center: &BSplineCurve,
        mut stations: Vec<GnStation>,
        r: [f64; 2],
        side: [f64; 2],
        tr: Trunc,
        tol: f64,
        equal_area: bool,
        law: Option<&GnLaw<'_>>,
        net_law: bool,
    ) -> Result<(Vec<GnStation>, f64, usize, [usize; 2])> {
        // "Certify geometry" off: each span is decided by its sampled error, not proved
        // "Certify geometry" off does not skip the proof of a chamfer held at every station
        // (T-7073): sampled, its section can stand off its feet's setbacks unseen
        let uncertified = k.uncertified() && !matches!(law, Some(GnLaw::EqualSetback(_)));
        let sampled_sys = StationSystem {
            faces,
            leader: center,
            r,
            side,
            tr,
            n: self.order,
            equal_area,
            law,
        };
        let sampled_form = NetForm {
            n: self.order,
            thumbweight: self.thumbweight,
            equal_area,
            law: net_law,
        };
        let mut sampled_before: std::collections::HashMap<u64, GnStation> =
            std::collections::HashMap::new();
        let ([n0, n1], mut defs) = certificate_faces(k, faces, self.order, law.is_some())?;
        let any_defs = defs.faces.iter().any(Option::is_some);
        let face_n = [&n0, &n1];
        let leader = NurbsCurve::of(center)?;
        let target = 0.1 * tol;
        let solve_tol = |s: f64| -> Result<f64> {
            let m = center.evaluate_point(s)?;
            Ok(1.0e-9 * smax(1.0, m.length()))
        };
        // a station wherever a foot crosses a knot line of its face: the face is only as
        // smooth there as the knot allows, and a span's enclosures are taken on one side
        for (f, nf) in face_n.iter().enumerate() {
            let turns = faces.get(f).copied().is_some_and(may_kink);
            for c in 0..2 {
                let inner = inner_knots(nf, c);
                let mut next: Vec<GnStation> = Vec::new();
                for pair in stations.windows(2) {
                    k.check_cancelled(OP_CERTIFY)?;
                    let [a, b] = pair else { continue };
                    next.push(*a);
                    for &dk in &inner {
                        let q = 2 * f + c;
                        let xa = param(a, q, 0, 0);
                        let xb = param(b, q, 0, 0);
                        if !crosses_knot(xa, xb, dk) {
                            continue;
                        }

                        // Only a crossing station needs the interval turn test.
                        // (on the line's spans the feet's other parameter is in at either station)
                        let other = q ^ 1;
                        let turns_at = |station| {
                            k.work_counters.add_blend_knot_line_check();
                            knot_line_turns(nf, c, dk, param(station, other, 0, 0))
                        };
                        let kinks = turns && (turns_at(a) || turns_at(b));
                        // the parameter where that foot is on the knot line: the secant,
                        // kept in its bracket. Every trial station is solved on the piece
                        // the foot moves into (xb's side of the line), carried back past the
                        // line: the face is only as smooth across the line as its knot
                        // allows, so a solve that takes the piece each iterate's value is
                        // in has no fixed point once the trial is within the jump of the
                        // face's normal of the line (each piece's foot lies on the other's
                        // side), while the one piece's foot is smooth in s through it. It
                        // is that piece's foot the station keeps, the value the feet's uv
                        // curves (the definition's seeds, the rails' trims) take there: on
                        // the line to the secant's 1e-12 (1 + |k|), so that they cross it
                        // at the station and not inside a span beside it, the kink's step
                        // from it. (A curve on the face merges a crossing with its knots
                        // within 1e-12 of the face's domain size: a face whose domain lies
                        // far from 0 next to its size could still split a few 1e-12 off)
                        let after = if xb > xa { 1 } else { -1 };
                        let mut ai_after = [0_i32; 4];
                        let mut ai_before = [0_i32; 4];
                        if let (Some(x), Some(y)) = (ai_after.get_mut(q), ai_before.get_mut(q)) {
                            *x = after;
                            *y = -after;
                        }
                        if !kinks {
                            // a line the face does not turn across here (a kind smooth by
                            // type, [`may_kink`]; a knot under its degree's multiplicity,
                            // or a net G1 across it, [`knot_line_turns`]): the pieces'
                            // feet are one, and the crossing is placed as before
                            let (mut s0, mut s1, mut x0, mut x1) = (a.s, b.s, xa - dk, xb - dk);
                            let mut at: Option<GnStation> = None;
                            for _ in 0..60 {
                                k.check_cancelled(OP_CERTIFY)?;
                                let mut ds = s0 - x0 * (s1 - s0) / (x1 - x0);
                                let inside = ds > s0 && ds < s1;
                                if !inside {
                                    ds = 0.5 * (s0 + s1);
                                }
                                let t = (ds - a.s) / (b.s - a.s);
                                let mut seed = [0.0_f64; 4];
                                for (q2, sq) in seed.iter_mut().enumerate() {
                                    *sq = (1.0 - t) * param(a, q2, 0, 0) + t * param(b, q2, 0, 0);
                                }
                                // (the seed names the piece: kept on xa's side of the line)
                                if let Some(sq) = seed.get_mut(q) {
                                    *sq = if after > 0 {
                                        smin(*sq, dk)
                                    } else {
                                        smax(*sq, dk)
                                    };
                                }
                                let tol_ds = solve_tol(ds)?;
                                let st = solve_top(
                                    k,
                                    faces,
                                    center,
                                    ds,
                                    seed,
                                    r,
                                    side,
                                    tr,
                                    tol_ds,
                                    self.order,
                                    Some(ai_before),
                                    false,
                                    law,
                                )?;
                                let x = param(&st, q, 0, 0) - dk;
                                at = Some(st);
                                if x.abs() <= 1.0e-12 * (1.0 + dk.abs()) {
                                    break;
                                }
                                if (x < 0.0) == (x0 < 0.0) {
                                    s0 = ds;
                                    x0 = x;
                                } else {
                                    s1 = ds;
                                    x1 = x;
                                }
                            }
                            if let Some(st) = at {
                                // on the knot line the face's derivatives of order n + 1
                                // differ on its two sides, and with them the jets'
                                // s-derivatives: the station is solved on the piece after it
                                // (the foot moves on to xb's side) and on the piece before,
                                // for the span ending there (3bc54a4)
                                let on = [0, 1, 2, 3].map(|q2| param(&st, q2, 0, 0));
                                let tol_on = solve_tol(st.s)?;
                                let mut st = solve_top(
                                    k,
                                    faces,
                                    center,
                                    st.s,
                                    on,
                                    r,
                                    side,
                                    tr,
                                    tol_on,
                                    self.order,
                                    Some(ai_after),
                                    false,
                                    law,
                                )?;
                                st.before = ai_before;
                                next.push(st);
                            }
                            continue;
                        }
                        // (the bracket's start on that piece too: at a.s its foot is
                        // still on xa's side unless the piece crosses the line before a,
                        // a kink's step before it, which leaves no bracket. A station an
                        // earlier coordinate's pass placed keeps the pieces it was solved
                        // on, the ones after its own line)
                        let mut start = [0, 1, 2, 3].map(|q2| param(a, q2, 0, 0));
                        let mut from_sides = a.before.map(|x| -x);
                        if let (Some(sq), Some(fq)) = (start.get_mut(q), from_sides.get_mut(q)) {
                            *sq = dk;
                            *fq = after;
                        }
                        let from = solve_top(
                            k,
                            faces,
                            center,
                            a.s,
                            start,
                            r,
                            side,
                            tr,
                            solve_tol(a.s)?,
                            self.order,
                            Some(from_sides),
                            false,
                            law,
                        )?;
                        let xa_after = param(&from, q, 0, 0) - dk;
                        if (xa_after < 0.0) != (xa < dk) {
                            return Err(SolidError::blend(
                                OP_CERTIFY,
                                BlendFailure::Defect {
                                    why: "a foot's piece after a knot line crosses it before \
                                          the station before the crossing: no bracket to place \
                                          the crossing station in",
                                },
                            ));
                        }
                        let (mut s0, mut s1, mut x0, mut x1) = (a.s, b.s, xa_after, xb - dk);
                        let mut at: Option<GnStation> = None;
                        let mut placed = false;
                        for _ in 0..60 {
                            k.check_cancelled(OP_CERTIFY)?;
                            let mut ds = s0 - x0 * (s1 - s0) / (x1 - x0);
                            let inside = ds > s0 && ds < s1;
                            if !inside {
                                ds = 0.5 * (s0 + s1);
                            }
                            let t = (ds - a.s) / (b.s - a.s);
                            let mut seed = [0.0_f64; 4];
                            for (q2, sq) in seed.iter_mut().enumerate() {
                                *sq = (1.0 - t) * param(a, q2, 0, 0) + t * param(b, q2, 0, 0);
                            }
                            // (the seed names the piece: kept on xb's side of the line)
                            if let Some(sq) = seed.get_mut(q) {
                                *sq = if after > 0 {
                                    smax(*sq, dk)
                                } else {
                                    smin(*sq, dk)
                                };
                            }
                            let tol_ds = solve_tol(ds)?;
                            let st = solve_top(
                                k,
                                faces,
                                center,
                                ds,
                                seed,
                                r,
                                side,
                                tr,
                                tol_ds,
                                self.order,
                                Some(ai_after),
                                false,
                                law,
                            )?;
                            let x = param(&st, q, 0, 0) - dk;
                            at = Some(st);
                            if x.abs() <= 1.0e-12 * (1.0 + dk.abs()) {
                                placed = true;
                                break;
                            }
                            if (x < 0.0) == (x0 < 0.0) {
                                s0 = ds;
                                x0 = x;
                            } else {
                                s1 = ds;
                                x1 = x;
                            }
                        }
                        if !placed {
                            return Err(SolidError::blend(
                                OP_CERTIFY,
                                BlendFailure::Defect {
                                    why: "the secant placing a station where a foot crosses a \
                                          knot line did not reach the line in its 60 rounds",
                                },
                            ));
                        }
                        if let Some(mut st) = at {
                            // on the knot line the face's derivatives of order n + 1
                            // differ on its two sides, and with them the jets'
                            // s-derivatives: the station is the piece after's (the foot
                            // moves on to xb's side), and the span ending there takes the
                            // piece before's (`solve_before`, 3bc54a4)
                            st.before = ai_before;
                            next.push(st);
                        }
                    }
                }
                if let Some(last) = stations.last() {
                    next.push(*last);
                }
                next.sort_by(|a, b| a.s.total_cmp(&b.s));
                stations = next;
            }
        }
        // a station given on a knot line of a face (the solver's station where the trace
        // met the face's edge: the old boundary of a face's extension, which is only G1
        // there), which no pair of stations straddles, takes its sides as a crossing station
        // does, and as the definition evaluates it (`sm_FeetOnKnots`): the pieces its feet
        // move into as s grows for the span after it, solved again where they are not the
        // pieces a solve without sides took, and the pieces they come from for the span
        // ending there. Without them both spans took one side's series, and the net left the
        // definition by the jump in the face's partials across the line (2e-3 along a
        // twisted wall's side round)
        let partials = tr.s() + tr.e() + 1;
        for st in &mut stations {
            k.check_cancelled(OP_CERTIFY)?;
            if st.before.iter().any(|&q| q != 0) {
                continue;
            }
            let on = [0, 1, 2, 3].map(|q| param(st, q, 0, 0));
            let dir = [0, 1, 2, 3].map(|q| param(st, q, 1, 0));
            let (after, other) = feet_on_knots(k, faces, on, dir, false, partials)?;
            if after.iter().all(|&q| q == 0) {
                continue;
            }
            let (before, _) = feet_on_knots(k, faces, on, dir, true, partials)?;
            if other {
                let tol_on = solve_tol(st.s)?;
                *st = solve_top(
                    k,
                    faces,
                    center,
                    st.s,
                    on,
                    r,
                    side,
                    tr,
                    tol_on,
                    self.order,
                    Some(after),
                    false,
                    law,
                )?;
            }
            st.before = before;
        }
        // the equal area thumbweight at every station, and I's enclosures on a grid over
        // their range (a little wider: the stations put in later lie between these)
        let n = self.order;
        let rr = r[0] * r[1];
        if equal_area {
            for st in &mut stations {
                gn_station_thumbweight(k, n, rr, st)?;
            }
        }
        let mut vary = varying(n, r, &stations, equal_area);
        // a span's certificate worked out ahead ([`SpanAhead`]): without definitions to
        // enclose (whose faces keep what they solved, as the pieces worked out ahead)
        let ahead_on = !uncertified && !any_defs;
        let certify_ahead = |wk: &Kernel, a: &GnStation, b: &GnStation, item: &AheadItem<'_>| {
            let before = wk.blend_counts.get();
            let mut copy = equal_area.then(|| item.vary.clone());
            let mut reuse = SpanReuse {
                inherit: item.inherit,
                start: item.start,
                over_is_halved: true,
                ..SpanReuse::default()
            };
            let bound = gn_certify_span_reusing(
                wk,
                face_n,
                &leader,
                faces,
                center,
                a,
                b,
                r,
                side,
                n,
                target,
                copy.as_mut(),
                law,
                None,
                &mut reuse,
            );
            SpanAhead {
                start: item.start,
                bound,
                first: reuse.first,
                kept: reuse.kept,
                vary: copy,
                counts: counts_since(before, wk.blend_counts.get()),
            }
        };
        let mut bounds = vec![-1.0_f64; stations.len().saturating_sub(1)];
        // a span's finest proved level, kept while it is over the target: its halves start
        // from its pieces (not the fork's, which certifies each half afresh)
        let mut levels: Vec<Option<Arc<CertifiedLevel>>> = vec![None; bounds.len()];
        // the span certifications made, and the spans halved (against the budget)
        let (mut certifications, mut halvings) = (0_usize, 0_usize);
        let budget = bounds
            .len()
            .saturating_mul(GN_HALVINGS_PER_SPAN)
            .saturating_add(self.halving_budget);
        // for each span: its parent's bound (none for a span not halved from another) and how
        // many halvings in a row, itself included once certified, left a bound no better than
        // half the parent's
        let mut parents: Vec<Option<f64>> = vec![None; bounds.len()];
        let mut stalled: Vec<u32> = vec![0; bounds.len()];
        // the halving rounds taken so far
        let mut rounds = 0_u32;
        loop {
            let mut all = true;
            // a span's first level tried, where it inherits none (not the fork's, which
            // tries every level from 0): one coarser than the span before first proved
            let mut hint = 0_u32;
            // this round's spans to certify, with the levels they inherit, and their
            // certificates worked out ahead, beside each other
            let todo: Vec<(usize, Option<Arc<CertifiedLevel>>)> = if ahead_on {
                bounds
                    .iter()
                    .zip(&levels)
                    .enumerate()
                    .filter(|&(_, (&bj, _))| bj < 0.0)
                    .map(|(j, (_, lj))| (j, lj.clone()))
                    .collect()
            } else {
                Vec::new()
            };
            let mut ahead: BTreeMap<usize, Vec<(SpanAhead, Counted)>> = BTreeMap::new();
            let mut ahead_here = ahead_on;
            // "Certify geometry" off: this round's sampled errors worked out ahead, beside
            // each other ([`sampled_errors_ahead`])
            let mut sampled_ahead = if uncertified {
                sampled_errors_ahead(
                    k,
                    &sampled_sys,
                    &sampled_form,
                    &stations,
                    &bounds,
                    &sampled_before,
                )
            } else {
                BTreeMap::new()
            };
            for (j, (bj, lj)) in bounds.iter_mut().zip(levels.iter_mut()).enumerate() {
                k.check_cancelled(OP_CERTIFY)?;
                if *bj < 0.0 {
                    certifications += 1;
                    let (Some(a), Some(b)) = (stations.get(j), stations.get(j + 1)) else {
                        return Err(SolidError::blend(
                            OP,
                            BlendFailure::Defect {
                                why: "a span to certify has no station at an end: there is one \
                                      bound for each two stations",
                            },
                        ));
                    };
                    if uncertified {
                        *bj = match sampled_ahead.remove(&j) {
                            Some(made) => {
                                k.work_counters.add_counted(&made.counted);
                                add_counts(k, &made.counts);
                                sampled_before.extend(made.before);
                                made.error?
                            }
                            None => sampled_span_error(
                                k,
                                &sampled_sys,
                                &sampled_form,
                                a,
                                b,
                                &mut sampled_before,
                            )?,
                        };
                        *lj = None;
                        if let (Some(&parent), Some(count)) = (parents.get(j), stalled.get_mut(j)) {
                            let stalled_here = match parent {
                                Some(p) if p.is_finite() && bj.is_finite() => *bj > 0.5 * p,
                                _ => false,
                            };
                            *count = if stalled_here { *count + 1 } else { 0 };
                            if *bj > target && *count >= MAX_STALLED_HALVINGS {
                                return Err(SolidError::NotConverged {
                                    operation: OP_CERTIFY,
                                    iterations: rounds,
                                });
                            }
                        }
                        if *bj > target {
                            all = false;
                        }
                        continue;
                    }
                    // a bound over the target is only ever halved below, never read
                    let mut reuse = SpanReuse {
                        inherit: lj.as_deref(),
                        start: hint,
                        over_is_halved: true,
                        ..SpanReuse::default()
                    };
                    let reads = reuse.reads_start(a.s, b.s);
                    if ahead_here && !has_ahead(&ahead, j, hint, reads) {
                        ahead_here = work_ahead(
                            k,
                            &mut ahead,
                            j,
                            hint,
                            &todo,
                            &stations,
                            &vary,
                            &certify_ahead,
                        );
                    }
                    // the span's certificate worked out ahead where it is this call's (the
                    // same start, or one the span does not read), else made here
                    let made = take_ahead(&mut ahead, j, hint, reads);
                    let first = if let Some((made, counted)) = made {
                        k.work_counters.add_counted(&counted);
                        if let Some(copy) = made.vary {
                            vary.absorb(&copy);
                        }
                        *bj = made.bound?;
                        reuse.kept = made.kept;
                        made.first
                    } else {
                        *bj = gn_certify_span_reusing(
                            k,
                            face_n,
                            &leader,
                            faces,
                            center,
                            a,
                            b,
                            r,
                            side,
                            self.order,
                            target,
                            if equal_area { Some(&mut vary) } else { None },
                            law,
                            if any_defs { Some(&mut defs) } else { None },
                            &mut reuse,
                        )?;
                        reuse.first
                    };
                    // the next span's first level: one coarser than this one's first proved
                    hint = start_after(first);
                    if let (Some(&parent), Some(count)) = (parents.get(j), stalled.get_mut(j)) {
                        // only a halving between proved (finite) bounds counts: an unproved span
                        // is left to the cap on the stations, since how many halvings its proof
                        // takes is not bounded by the bound's order
                        let stalled_here = match parent {
                            Some(p) if p.is_finite() && bj.is_finite() => *bj > 0.5 * p,
                            _ => false,
                        };
                        *count = if stalled_here { *count + 1 } else { 0 };
                        if *bj > target && *count >= MAX_STALLED_HALVINGS {
                            // the halving did not converge: a typed failure, the rounds it took
                            return Err(SolidError::NotConverged {
                                operation: OP_CERTIFY,
                                iterations: rounds,
                            });
                        }
                    }
                    let within = *bj <= target;
                    *lj = if within {
                        None
                    } else {
                        reuse.kept.map(Arc::new)
                    };
                }
                let within = *bj <= target;
                if !within {
                    all = false;
                }
            }
            if all {
                break;
            }
            // the spans this round halves (a bound that is no number is over the target)
            let over = bounds
                .iter()
                .filter(|&&bj| {
                    !matches!(
                        bj.partial_cmp(&target),
                        Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal)
                    )
                })
                .count();
            // the certificate's work budget, or the fork's stop: refused, not certified
            // ("the blend could not be certified within its tolerance")
            if halvings + over > budget || stations.len() > GN_MAX_STATIONS {
                return Err(SolidError::blend(
                    OP_CERTIFY,
                    BlendFailure::NotCertified {
                        halvings,
                        stations: stations.len(),
                    },
                ));
            }
            halvings += over;
            let mut next: Vec<GnStation> = Vec::new();
            let mut next_bounds: Vec<f64> = Vec::new();
            let mut next_levels: Vec<Option<Arc<CertifiedLevel>>> = Vec::new();
            let mut next_parents: Vec<Option<f64>> = Vec::new();
            let mut next_stalled: Vec<u32> = Vec::new();
            for (((pair, &bj), lj), &uj) in
                stations.windows(2).zip(&bounds).zip(&levels).zip(&stalled)
            {
                k.check_cancelled(OP_CERTIFY)?;
                let [a, b] = pair else { continue };
                next.push(*a);
                if bj <= target {
                    next_bounds.push(bj);
                    next_levels.push(None);
                    next_parents.push(None);
                    next_stalled.push(0);
                    continue;
                }
                let mid = 0.5 * (a.s + b.s);
                let inside = mid > a.s && mid < b.s;
                if !inside {
                    return Err(SolidError::blend(
                        OP,
                        BlendFailure::SectionDegenerate(SectionDegeneracy::SpanCannotSplit),
                    ));
                }
                let mut seed = [0.0_f64; 4];
                for (c, sc) in seed.iter_mut().enumerate() {
                    *sc = 0.5 * (param(a, c, 0, 0) + param(b, c, 0, 0));
                }
                let tol_mid = solve_tol(mid)?;
                let mut st = solve_top(
                    k, faces, center, mid, seed, r, side, tr, tol_mid, n, None, false, law,
                )?;
                if equal_area {
                    gn_station_thumbweight(k, n, rr, &mut st)?;
                }
                next.push(st);
                next_bounds.push(-1.0);
                next_bounds.push(-1.0);
                next_levels.push(lj.clone());
                next_levels.push(lj.clone());
                next_parents.push(Some(bj));
                next_parents.push(Some(bj));
                next_stalled.push(uj);
                next_stalled.push(uj);
            }
            if let Some(last) = stations.last() {
                next.push(*last);
            }
            stations = next;
            bounds = next_bounds;
            levels = next_levels;
            parents = next_parents;
            stalled = next_stalled;
            rounds = rounds.saturating_add(1);
        }
        let mut bound = 0.0_f64;
        for &b in &bounds {
            bound = smax(bound, b);
        }
        // (the fork's SM_ERR_MESSAGE report of the spans and the bound is not logged)
        let spans = bounds.len();
        Ok((stations, bound, spans, [certifications, halvings]))
    }

    /// `ContactOrderAt`: the order of contact k of this section with face `rail` (0 or 1)
    /// at the station of the centre line's parameter `s`: the power at which the section
    /// stands off the face, `c s^k`. The coefficient of `t^(n+1)` in the standoff along the
    /// face's normal `N_i` is `[(T_o(0) - rho_i) - c_i,n+1 (-1/(1 - w))^(n+1)] . N_i`:
    /// `k = n + 1` where it is not zero, `n + 2` where it is (two planes).
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` for a rail past 1 or an invalid generator; those of the
    /// station solve and the evaluations.
    #[allow(clippy::too_many_arguments)]
    fn contact_order_at(
        &self,
        k: &Kernel,
        faces: [&Surface; 2],
        center: &BSplineCurve,
        s: f64,
        seed: [f64; 4],
        rail_points: [Point3; 2],
        rail: usize,
    ) -> Result<usize> {
        if rail > 1 || !Self::is_valid(self.order, self.thumbweight) {
            return Err(SolidError::invalid_input(OP, "ContactOrderAt"));
        }
        let n = self.order;
        let m = center.evaluate_point(s)?;
        let mut r = [0.0_f64; 2];
        let mut side = [0.0_f64; 2];
        let [u0, v0, u1, v1] = seed;
        let rows = r
            .iter_mut()
            .zip(side.iter_mut())
            .zip(faces)
            .zip(rail_points)
            .zip([[u0, v0], [u1, v1]]);
        for ((((rf, sf), face), rho), [u, v]) in rows {
            let nrm = unit_normal(k, face, Point2::new(u, v))?;
            let off = m - rho;
            *rf = off.length();
            *sf = if off.dot(nrm) >= 0.0 { 1.0 } else { -1.0 };
        }
        let tr = Trunc::new(0, n + 1)?;
        let opts = StationOptions {
            law: None,
            rule: None,
            top: n,
            sides: None,
            pin: None,
            before: false,
        };
        let (at, curves) = gn_solve_station_with(
            k,
            faces,
            center,
            s,
            seed,
            r,
            side,
            tr,
            1.0e-9 * smax(1.0, m.length()),
            opts,
        )
        .0?;
        // the thumbweight of the station's own wedge: the ball's radii to its contacts from V
        let v = Vec3::new(at.v.a[0].at(0, 0), at.v.a[1].at(0, 0), at.v.a[2].at(0, 0));
        let w = self.thumbweight_at(
            k,
            (foot(&at, 0, 0, 0) - v).dot(foot(&at, 1, 0, 0) - v) / (r[0] * r[1]),
        )?;
        let (i, o) = (rail, 1 - rail);
        let mut t_o = Vec3::new(0.0, 0.0, 0.0);
        for kk in 0..=n {
            t_o += foot(&at, o, 0, kk) * if kk % 2 == 0 { 1.0 } else { -1.0 };
        }
        let p = surface_partials(
            k,
            if i == 0 { faces[0] } else { faces[1] },
            Point2::new(param(&at, 2 * i, 0, 0), param(&at, 2 * i + 1, 0, 0)),
            1,
        )?;
        let ni = vec3(p.at(1, 0)).cross(vec3(p.at(0, 1))).unitize()?;
        let scale = det::powf(-1.0 / (1.0 - w), (n + 1) as f64);
        // the jet's n-th coefficient leaves out the face curve's tangent part tau_n: the
        // section is off the curve by -tau_n (u - 1)^n in the tangent plane at the rail,
        // which the face's normal, turning by N_1 (u - 1) along the curve, sees at order
        // n + 1 (3bc54a4)
        let at_vs =
            |v: &VSer<f64>, e: usize| Vec3::new(v.a[0].at(0, e), v.a[1].at(0, e), v.a[2].at(0, e));
        let ci = if i == 0 { &curves.c[0] } else { &curves.c[1] };
        let nci = if i == 0 { &curves.n[0] } else { &curves.n[1] };
        let cn = at_vs(ci, n);
        let tau = cn - ni * cn.dot(ni);
        let n1 = at_vs(nci, 1);
        let coef = ((t_o - foot(&at, i, 0, 0)) - foot(&at, i, 0, n + 1) * scale).dot(ni)
            - tau.dot(n1) * scale;
        let size = foot(&at, 0, 0, 0).distance(foot(&at, 1, 0, 0));
        Ok(if coef.abs() > 1.0e-9 * smax(1.0, size) {
            n + 1
        } else {
            n + 2
        })
    }
}

/// "Certify geometry" off: the sampled errors ([`sampled_span_error`]) of a round's spans
/// still to decide (`bounds` below 0), worked out ahead on threads beside each other
/// ([`crate::beside::work_beside`]), by span. Not upstream. A span's error reads only its
/// two stations, the station system (whose memos cannot change a result) and the memo of
/// end stations solved before, which a worker is given its span's entry of: so each is the
/// error the walk would make, bit for bit, and the walk takes them in span order, adding
/// the work of exactly those it takes. Empty where the spans are not shared (fewer than
/// two, or the helper declines): the walk then works them out itself.
fn sampled_errors_ahead(
    k: &Kernel,
    sys: &StationSystem<'_>,
    nf: &NetForm,
    stations: &[GnStation],
    bounds: &[f64],
    memo: &std::collections::HashMap<u64, GnStation>,
) -> BTreeMap<usize, SampledAhead> {
    let todo: Vec<usize> = bounds
        .iter()
        .enumerate()
        .filter(|&(_, &bj)| bj < 0.0)
        .map(|(j, _)| j)
        .collect();
    if todo.len() < 2 {
        return BTreeMap::new();
    }
    let worked = crate::beside::work_beside(k, todo.len(), |wk, x| {
        let start = wk.blend_counts.get();
        let mut before = std::collections::HashMap::new();
        let ends = todo
            .get(x)
            .and_then(|&j| Some((stations.get(j)?, stations.get(j + 1)?)));
        let error = match ends {
            Some((a, b)) => {
                let key = b.s.to_bits();
                if let Some(&st) = memo.get(&key) {
                    before.insert(key, st);
                }
                sampled_span_error(wk, sys, nf, a, b, &mut before)
            }
            None => Err(SolidError::invalid_input(
                OP_CERTIFY,
                "a span sampled ahead past the round's",
            )),
        };
        (error, before, counts_since(start, wk.blend_counts.get()))
    });
    let Some(worked) = worked else {
        return BTreeMap::new();
    };
    todo.into_iter()
        .zip(worked)
        .map(|(j, ((error, before, counts), counted))| {
            (
                j,
                SampledAhead {
                    error,
                    before,
                    counted,
                    counts,
                },
            )
        })
        .collect()
}
