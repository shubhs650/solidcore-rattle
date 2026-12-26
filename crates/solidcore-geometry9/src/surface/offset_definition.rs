// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The definition a certified offset sheet keeps: `S + d n` of its base, the bound its net is
//! certified within, and how the net's parameters reach the base's.
//!
//! | Rust                         | Role                                              |
//! |------------------------------|---------------------------------------------------|
//! | [`OffsetDefinition`]         | the offset sheet's definition: base, distance, bound, map |
//! | [`certified_sheet_surface`]  | the surface of a certified sheet, its definition kept |
//! | [`OffsetDefinition::evaluate_definition_partials`] | `S + d n` and its partials |
//! | [`OffsetDefinition::to_record`], [`OffsetDefinition::from_record`], [`OffsetDefinition::recertify`] | the record, and the net certified again on read |
//!
//! **The definition.** A certified sheet `G` (`offset::construction::sheets`) is a bicubic
//! B-spline within `bound` of `O(u, v) = S(u, v) + d n(u, v)` at the same parameters, `n`
//! the base's NURB normal `S_u x S_v / |S_u x S_v|` (Elber & Cohen 1991; the certificate
//! is the sheet's own). The net keeps `S`, `d` and `bound` as its definition
//! (`docs/definitions-and-certificates.md` §4.1): [`crate::surface::surface::p2::Surface::certified_bound`]
//! answers the bound, and [`OffsetDefinition::evaluate_definition`] the definition's point
//! at the net's parameters.
//!
//! **Parameters.** The base is kept as it was built and read through a map of the net's
//! parameters (an affine map per direction and a swap). Reparametrising the base itself
//! instead would flip its normal on every reversal and swap (`S_u x S_v` changes sign), so
//! `d` would have to change sign with it; the map keeps the base, its normal and `d` as
//! certified, and the net and the definition at the same parameters.
//!
//! **Evaluation.** The definition's partials are those of `O = S + d n` from the base's one
//! order higher, by Leibniz's rule on `N = S_u x S_v` and `L = |N|` (`n L = N`, `L^2 = N.N`;
//! the rational derivatives of Piegl & Tiller §4.5 with `L` for the weight), carried to the
//! net's parameters by the map.
//!
//! **Records.** A sheet's record keeps the base as stored, `d`, the bound and the map
//! ([`OffsetDefinition::to_record`]); read back, the net is certified against the definition
//! again before the face is an operand ([`OffsetDefinition::recertify`]), and a net not
//! within the bound refuses the face (`docs/definitions-and-certificates.md` §7 invariant 8).
//! The net is certified over its own domain, mapped to the base's parameters, and only where
//! each of its patches lies within one patch of the base; any other net is refused, never
//! certified by a guess.
//!
//! **Motions.** The definition follows a rigid motion and a uniform positive scale `f` of its
//! net: the base moves with it, `d` and the bound scale by `f`, and the bound takes in how
//! far the placement is from a rotation and the rounding of moving the base (the net's own
//! rounding is added by the surface that moves it, as a sweep's). A scale that is not
//! uniform leaves no offset of the moved base, and the net moves without its definition.
//! A placement is proper (its Z is `X x Y`), so a motion keeps the normal's sense.
//!
//! Deviations: no recursion; the base's own nesting is bounded by the surface's geometry
//! nesting check.
pub(crate) use ::solidcore_geometry4::surface::offset_definition::*;
pub(crate) use ::solidcore_geometry6::surface::offset_definition::*;
pub(crate) use ::solidcore_geometry8::surface::offset_definition::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::recertify::transform_rounding;
use crate::blend::fillet_section::station::as_b_spline;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::MAX_DERIVATIVE;
use crate::nurbs::srf_basic::Surface as Nurb;
use crate::offset::construction::sheets::{offset_net_bound, offset_net_bound_unrounded, AxisMap};
use crate::surface::procedural_blend::convert::{surface_of, surface_record};
use crate::surface::procedural_blend::record::{OffsetDefinitionRecord, ParameterMapRecord};
use crate::surface::procedural_blend::{Proof, UNCERTIFIED_CEILING};
use crate::surface::procedural_sweep::ProceduralSweep;
use crate::surface::surface::p2::{Surface, SurfaceKind};

/// Methods of [`OffsetDefinition`] that need more than its own crate has.
pub trait OffsetDefinitionInGeometry9: Sized {
    fn prove_in_place(&mut self, k: &Kernel, net: &BSplineSurface) -> Result<Proof>;
    fn evaluate_definition(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
    fn evaluate_definition_partials(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn partials_on(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        base_flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn to_record(&self, k: &Kernel) -> Result<OffsetDefinitionRecord>;
    fn recertify(&self, k: &Kernel, net: &BSplineSurface) -> Result<f64>;
    fn take_proof_of_old_bound(
        &mut self,
        k: &Kernel,
        net: &BSplineSurface,
        proved: f64,
    ) -> Result<bool>;
    fn closed_chamfer_support(
        &self,
        k: &Kernel,
        surface: &Surface,
        setback: f64,
        tolerance: f64,
    ) -> Result<Option<Surface>>;
}

impl OffsetDefinitionInGeometry9 for OffsetDefinition {
    /// Proves the net `net` of a definition built with "Certify geometry" off
    /// ([`OffsetDefinition::recertify`], whatever the kernel's setting): within its stated
    /// bound ([`Proof::Proved`]), the mark then cleared; failing that within
    /// [`UNCERTIFIED_CEILING`] times it, the bound then the one proved and the mark cleared
    /// ([`Proof::Rebounded`]); or neither ([`Proof::NotProved`]: bound and mark kept), as a
    /// blend built with it off is proved. Nothing is refused: the caller decides.
    ///
    /// # Errors
    ///
    /// A cancel and an empty fuel tank; every other failure of the proof is
    /// [`Proof::NotProved`].
    fn prove_in_place(&mut self, k: &Kernel, net: &BSplineSurface) -> Result<Proof> {
        let proved = match self.recertify(k, net) {
            Ok(b) => b,
            Err(e) if e.is_cancelled() || e.is_out_of_fuel() => return Err(e),
            Err(_) => return Ok(Proof::NotProved),
        };
        if proved <= self.bound {
            self.uncertified = false;
            return Ok(Proof::Proved(proved));
        }
        if proved <= UNCERTIFIED_CEILING * self.bound
            || self.take_proof_of_old_bound(k, net, proved)?
        {
            self.bound = proved;
            self.uncertified = false;
            return Ok(Proof::Rebounded(proved));
        }
        Ok(Proof::NotProved)
    }

    /// The definition's point at the net's `uv`: `S + d n` at the base's parameters the map
    /// gives ([`OffsetDefinition::evaluate_definition_partials`]).
    ///
    /// # Errors
    ///
    /// Those of [`OffsetDefinition::evaluate_definition_partials`].
    fn evaluate_definition(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        self.evaluate_definition_partials(k, uv, 0, 0)?
            .first()
            .and_then(|row| row.first())
            .copied()
            .ok_or_else(|| SolidError::invalid_input(OP, "the definition gave no point"))
    }

    /// The definition's point and partials at the net's `uv`, `D[i][j]` taken `i` times in
    /// the net's u and `j` times in its v, `i <= highest_u_deriv`, `j <= highest_v_deriv`
    /// (each at most [`MAX_PARTIAL_ORDER`]): those of `O = S + d n` at the base's
    /// parameters ([`offset_partials`], from the base's partials one order higher), carried
    /// to the net's by the map (an affine map per direction scales the `i`-th partial by
    /// `b^i`; a swap exchanges the orders).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an order past [`MAX_PARTIAL_ORDER`]; `Degenerate` where the base's
    /// normal vanishes; those of the base's evaluation.
    fn evaluate_definition_partials(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
    ) -> Result<Vec<Vec<Vec3>>> {
        self.partials_on(
            k,
            uv,
            highest_u_deriv,
            highest_v_deriv,
            EvaluateFlags::default(),
        )
    }

    fn partials_on(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        base_flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        if highest_u_deriv > MAX_PARTIAL_ORDER || highest_v_deriv > MAX_PARTIAL_ORDER {
            return Err(SolidError::invalid_input(
                OP,
                "an offset's definition gives partials to order three",
            ));
        }
        let swapped = self.map.swapped;
        let (pu, pv) = if swapped {
            (highest_v_deriv, highest_u_deriv)
        } else {
            (highest_u_deriv, highest_v_deriv)
        };
        // (a rational base's partials do not vanish past its degrees: every order is the
        // base's own, rational, evaluation)
        let base = self
            .base
            .evaluate(k, self.map.base_uv(uv), pu + 1, pv + 1, base_flags)?;
        let o = offset_partials(&base, self.distance, (pu, pv))?;
        let [b0, b1] = self.map.b;
        let power = |x: f64, n: usize| (0..n).fold(1.0, |acc, _| acc * x);
        (0..=highest_u_deriv)
            .map(|i| {
                (0..=highest_v_deriv)
                    .map(|j| {
                        let (p, q) = if swapped { (j, i) } else { (i, j) };
                        o.get(p * (pv + 1) + q)
                            .map(|x| *x * (power(b0, p) * power(b1, q)))
                            .ok_or_else(|| SolidError::invalid_input(OP, "a missing partial"))
                    })
                    .collect()
            })
            .collect()
    }

    /// The definition as its record: the base's NURBS form as stored, the distance, the bound
    /// and the map.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a base without a NURBS form; those of making it and of reading it.
    fn to_record(&self, k: &Kernel) -> Result<OffsetDefinitionRecord> {
        let base = as_b_spline(k, &self.base)?
            .ok_or_else(|| SolidError::invalid_input(OP, "an offset's base has a NURBS form"))?;
        Ok(OffsetDefinitionRecord {
            base: surface_record(&base)?,
            distance: self.distance,
            bound: self.bound,
            map: ParameterMapRecord {
                a: self.map.a,
                b: self.map.b,
                swapped: self.map.swapped,
            },
        })
    }

    /// The distance the net `net` (a net as written or read back) is proved within of this
    /// definition: the bound of `net` over its own domain, whatever piece or basis of the certified
    /// net it is (a face split, knots inserted, the net moved), mapped to the base's parameters, from
    /// `S + d n` by the sheet's own certificate
    /// ([`crate::offset::construction::sheets::offset_net_bound`], Elber & Cohen on every
    /// patch). The caller compares it with the stored bound: a writer stores this value, and a
    /// reader refuses a net proved past the stored bound.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a net or base without a NURBS form; those of the certificate (a rational
    /// net, a net past the base's domain, a cancel).
    fn recertify(&self, k: &Kernel, net: &BSplineSurface) -> Result<f64> {
        crate::profile::profile_scope!(k, "offset::recertify");
        proved_net_bound(k, &self.base, net, &self.map, self.distance)
    }

    /// Whether the stated bound, which the net's proof `proved` ([`OffsetDefinition::recertify`])
    /// passes, is one a record made before #28777 states for these very numbers
    /// ([`offset_net_bound_unrounded`]: the same certificate, its rounding left out). The net is
    /// then the one the definition was written with, and `proved`, the bound with its rounding
    /// in, is taken for it. `false`, the bound kept, for any other net, and where nothing finite
    /// is proved.
    ///
    /// # Errors
    ///
    /// A cancel and an empty fuel tank; every other failure is `false`.
    fn take_proof_of_old_bound(
        &mut self,
        k: &Kernel,
        net: &BSplineSurface,
        proved: f64,
    ) -> Result<bool> {
        if !proved.is_finite() {
            return Ok(false);
        }
        let stated = net_bound_with(
            k,
            &self.base,
            net,
            &self.map,
            self.distance,
            offset_net_bound_unrounded,
        );
        match stated {
            Ok(stated) if stated <= self.bound => {
                self.bound = proved;
                Ok(true)
            }
            Err(e) if e.is_cancelled() || e.is_out_of_fuel() => Err(e),
            _ => Ok(false),
        }
    }

    /// A solver support for a closed chamfer on an offset of an extrusion. Interpolation
    /// controls the offset net's position, but the two normals at its seam can differ:
    /// rolling another offset along them then gives two positions for one rail vertex.
    /// The exact offset of the extrusion translates its section by the same sweep vector.
    /// Interpolate that section with its own one-sided derivatives at every knot and use
    /// the replacement only if the original offset certificate also covers it.
    fn closed_chamfer_support(
        &self,
        k: &Kernel,
        surface: &Surface,
        setback: f64,
        tolerance: f64,
    ) -> Result<Option<Surface>> {
        use crate::nurbs::b_spline_surface::p1::SurfParamType;
        use crate::nurbs::knots::Side;
        use crate::nurbs::math::{CPoint, NOW};
        use crate::surface::surf_of_extrusion::SurfOfExtrusion;

        let (SurfaceKind::BSpline(base), SurfaceKind::BSpline(sheet)) =
            (self.base.kind(), surface.kind())
        else {
            return Ok(None);
        };
        let base_u = base.degree(SurfParamType::V) == 1;
        let along_u = base_u != self.map.swapped;
        let uv = |s, t| {
            if along_u {
                Point2::new(s, t)
            } else {
                Point2::new(t, s)
            }
        };
        let Some(net) = sheet.gw_nurb() else {
            return Ok(None);
        };
        let mut breaks = if along_u {
            net.u_knots()
        } else {
            net.v_knots()
        }
        .to_vec();
        breaks.dedup();
        let ([s0, s1], [t0, t1]) = {
            let dom = sheet.natural_uv_domain();
            let u = [dom.min().x, dom.max().x];
            let v = [dom.min().y, dom.max().y];
            if along_u {
                (u, v)
            } else {
                (v, u)
            }
        };
        let mid = 0.5 * (t0 + t1);
        let normal = |s| {
            surface
                .evaluate_normal(k, uv(s, mid), Side::Left, Side::Left)?
                .unitize()
        };
        let jet = |s, after: bool| -> Result<(Point3, Vec3)> {
            // Evaluate on the piece inside this span, including under a reversed map.
            let [u_scale, v_scale] = self.map.b;
            let forwards = (if base_u { u_scale } else { v_scale }) > 0.0;
            let side = if after == forwards {
                Side::Left
            } else {
                Side::Right
            };
            let mut flags = EvaluateFlags::default();
            if base_u {
                flags.u_side = side;
            } else {
                flags.v_side = side;
            }
            let (du, dv) = (usize::from(along_u), usize::from(!along_u));
            let derivatives = self.partials_on(k, uv(s, t0), du, dv, flags)?;
            let entry = |i: usize, j: usize| {
                derivatives
                    .get(i)
                    .and_then(|r| r.get(j))
                    .copied()
                    .ok_or_else(|| {
                        SolidError::invalid_input(OP, "the offset section gave no derivative")
                    })
            };
            Ok((entry(0, 0)?, entry(du, dv)?))
        };
        // Only select a replacement when the exact extrusion has a smooth closed
        // seam and the fitted wall's different end normals would split its rail.
        let select_seam = || -> Result<Option<Point3>> {
            if SurfOfExtrusion::is_nurb_surface_surf_of_extrusion(k, base, 1.0)?.is_none() {
                return Ok(None);
            }
            // The section builder identifies its first and last station at its solve
            // precision (GnSectionFsg::build), even within the body's zone.
            let station_tol = 1.0e-9 * surface.evaluate_point(k, uv(s0, mid))?.length().max(1.0);
            if normal(s0)?.distance(normal(s1)?) * setback.abs() <= tolerance.min(station_tol) {
                return Ok(None);
            }
            let (first, tangent) = jet(s0, true)?;
            let (last, end_tangent) = jet(s1, false)?;
            // A crease has two true rail ends.
            let closed = first.distance(last) <= 128.0 * f64::EPSILON * (1.0 + first.length())
                && tangent.unitize()?.distance(end_tangent.unitize()?) <= 128.0 * f64::EPSILON;
            Ok(closed.then_some(first))
        };
        let Some(first) = crate::error::ignored(select_seam())?.flatten() else {
            return Ok(None);
        };
        let sweep = self.evaluate_definition(k, uv(s0, t1))? - first;
        let row = |p: Vec3| {
            (0..4)
                .map(|j| {
                    let q = p + sweep * (f64::from(j) / 3.0);
                    CPoint::new(q.x, q.y, q.z, NOW)
                })
                .collect::<Vec<_>>()
        };
        // The sheet certificate already bounded this subdivision. A finer Hermite
        // interpolant may be needed to meet that same bound.
        let initial_stations = breaks.len();
        let not_certified = |stations: usize| {
            SolidError::blend(
                OP,
                crate::error::blend::BlendFailure::NotCertified {
                    halvings: stations.saturating_sub(initial_stations),
                    stations,
                },
            )
        };
        // a sheet built with "Certify geometry" off states a sampled bound: the replacement is
        // held to what the sheet itself proves, as a certified sheet's stated bound is that proof
        let limit = if self.uncertified {
            self.bound.max(self.recertify(k, sheet)?)
        } else {
            self.bound
        };
        let max_spans = crate::offset::construction::sheets::MAX_SPANS;
        while breaks.len() <= max_spans + 1 {
            let mut rows = vec![row(first)];
            let mut knots = vec![s0; 4];
            for pair in breaks.windows(2) {
                k.check_cancelled(OP)?;
                let &[a, b] = pair else { continue };
                let (pa, da) = jet(a, true)?;
                let (pb, db) = jet(b, false)?;
                let h = (b - a) / 3.0;
                rows.extend([row(pa + da * h), row(pb - db * h), row(pb)]);
                knots.extend([b; 3]);
            }
            knots.push(s1);
            let mut g = Nurb::new(rows, 3, 3, knots, vec![t0, t0, t0, t0, t1, t1, t1, t1])?;
            if !along_u {
                g.swap_uv();
            }
            let candidate = BSplineSurface::from_nurb(g, false);
            if self.recertify(k, &candidate)? <= limit {
                let mut support = Surface::from(candidate);
                support.set_offset_definition(self.clone());
                return Ok(Some(support));
            }
            if breaks.len() > max_spans / 2 + 1 {
                break;
            }
            let mut finer = vec![s0];
            for pair in breaks.windows(2) {
                if let &[a, b] = pair {
                    let middle = 0.5 * (a + b);
                    if !(middle > a && middle < b) {
                        return Err(not_certified(breaks.len()));
                    }
                    finer.extend([middle, b]);
                }
            }
            breaks = finer;
        }
        Err(not_certified(breaks.len()))
    }
}

/// The distance `net` is within of the offset by `d` of `base`, under `map`: proved from the
/// stored numbers alone ([`offset_net_bound`]). The writer stores this value and the reader proves
/// it again from the same numbers, so the two are equal.
///
/// # Errors
///
/// `InvalidInput` for a base or a net without a NURBS form, and those of the certificate.
fn proved_net_bound(
    k: &Kernel,
    base: &Surface,
    net: &BSplineSurface,
    map: &OffsetMap,
    d: f64,
) -> Result<f64> {
    net_bound_with(k, base, net, map, d, offset_net_bound)
}

/// [`proved_net_bound`] by the certificate `bound`.
pub fn net_bound_with(
    k: &Kernel,
    base: &Surface,
    net: &BSplineSurface,
    map: &OffsetMap,
    d: f64,
    bound: NetBound,
) -> Result<f64> {
    let no_form = || SolidError::invalid_input(OP, "a net without a NURBS form");
    let base = as_b_spline(k, base)?
        .ok_or_else(|| SolidError::invalid_input(OP, "an offset's base has a NURBS form"))?;
    let s = base.gw_nurb().ok_or_else(no_form)?;
    let (g, oriented) = map.oriented(net.gw_nurb().ok_or_else(no_form)?)?;
    bound(k, s, &g, oriented, d)
}

/// The bound a fresh certified sheet is stored with: the distance its net `net` proves from the
/// offset of `base` by `d`, at the base's own parameters (the identity map).
///
/// # Errors
///
/// Those of [`proved_net_bound`].
pub fn sheet_bound(k: &Kernel, base: &Surface, net: &BSplineSurface, d: f64) -> Result<f64> {
    proved_net_bound(k, base, net, &OffsetMap::default(), d)
}

/// Keeps `bound` as [`sheet_bound`]'s answer for `base`, `net` and `d` in the kernel's
/// certificates, for a builder that took it on every patch of the net while building it (the
/// same value bit for bit): the sheet's record writer and reader then read it instead of proving
/// it ([`crate::geom::certificates::Proof::OffsetNet`]). Keeps nothing where a net has no NURBS
/// form.
pub fn keep_sheet_bound(k: &Kernel, base: &Surface, net: &BSplineSurface, d: f64, bound: f64) {
    let Ok(Some(base)) = as_b_spline(k, base) else {
        return;
    };
    let (Some(s), Some(g)) = (base.gw_nurb(), net.gw_nurb()) else {
        return;
    };
    if let Ok((g, map)) = OffsetMap::default().oriented(g) {
        crate::offset::construction::sheets::keep_offset_net_bound(k, s, &g, map, d, bound);
    }
}
