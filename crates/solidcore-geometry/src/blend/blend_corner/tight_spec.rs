// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::tight_spec` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_exact::class::{BlendQuadric, QuadricKind};
use crate::blend::fillet_exact::rational::FilletGeomParts;
use crate::blend::fillet_section::station::as_b_spline;
use crate::curve::curve::Curve;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::kernel::Kernel;
use crate::math::{det, Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::{BSplineSurfaceForm, CanonicalSurfaceData};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::surface::implicit::{lies_on, AnalyticSupport};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use core::f64::consts::FRAC_1_SQRT_2;

pub const OP_CREATE: &str = "blend::blend_corner::tight_corner::TightCornerSpec::new";

/// Minimum half-turn cosine `cos(theta_0 / 2)` accepted (keeps the sharp-corner control point
/// finite and well-conditioned; corresponds to turn angles up to ~179.988 deg).
pub const MIN_HALF_TURN_COS: f64 = 1.0e-4;

/// Maximum `|n_i . n_F|` tolerated for walls square to the floor plane.
pub const ORTHO_TOL: f64 = 1.0e-6;

/// Minimum `1 - cos(theta_0 / 2)` accepted (excludes parallel walls `theta_0 ~ 0`).
pub const MIN_TURN_DROP: f64 = 1.0e-10;

/// The exact geometric specification of a tight-corner corner patch where a floor round of
/// radius `round_radius` (`R >= r`) crosses a concave vertical cylinder of radius
/// `corner_radius` (`r`) between two planar walls square to the floor plane; a chamfer of
/// distance `R` there (#12127) takes the same spec, its corner the patch's chord surface
/// ([`Self::chord_patch_for_rails`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TightCornerSpec {
    /// Point `O_r` on the vertical concave cylinder's axis, lying in the floor plane `F`.
    pub axis_origin: Point3,
    /// Unit outward normal `n_F` of the floor plane `F` (pointing into air / toward the ball).
    pub base_normal: Vec3,
    /// Unit outward normals `[n_1, n_2]` of the two flanking planar walls (pointing into air /
    /// toward `O_r`), ordered from the start (`u = 0`) to the end (`u = 1`) of the arc edge.
    pub wall_normals: [Vec3; 2],
    /// Radius `r > 0` of the vertical concave cylinder `Cr`.
    pub corner_radius: f64,
    /// Radius `R >= r` of the floor round.
    pub round_radius: f64,
}

pub fn is_finite_point(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

impl TightCornerSpec {

    /// Validates an already-normalized [`TightCornerSpec`] read from a record or definition
    /// without altering its stored floating-point bits (so record round-trip is bit-exact).
    ///
    /// # Errors
    ///
    /// `InvalidInput` if any vector is non-unit, non-orthogonal, or any scalar precondition fails.
    pub fn from_stored(self) -> Result<Self> {
        let [w0, w1] = self.wall_normals;
        if !is_finite_point(self.axis_origin)
            || !is_finite_point(self.base_normal)
            || !is_finite_point(w0)
            || !is_finite_point(w1)
            || !self.corner_radius.is_finite()
            || !self.round_radius.is_finite()
        {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a tight-corner corner's numbers must be finite",
            ));
        }
        if self.corner_radius <= EFF_ZERO || self.round_radius + EFF_ZERO < self.corner_radius {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a tight-corner corner requires 0 < corner_radius <= round_radius",
            ));
        }
        for v in [self.base_normal, w0, w1] {
            if (v.length() - 1.0).abs() > ORTHO_TOL {
                return Err(SolidError::invalid_input(
                    OP_CREATE,
                    "a tight-corner corner's stored normals must be unit vectors",
                ));
            }
        }
        if w0.dot(self.base_normal).abs() > ORTHO_TOL || w1.dot(self.base_normal).abs() > ORTHO_TOL
        {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a tight-corner corner's walls must be perpendicular to the floor plane",
            ));
        }
        let half_cos = 0.5 * (w0 + w1).length();
        if !(half_cos > MIN_HALF_TURN_COS && 1.0 - half_cos > MIN_TURN_DROP) {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a tight-corner corner requires a strict turn angle between 0 and pi",
            ));
        }
        Ok(self)
    }

    /// Half-angle cosine `c_h = cos(theta_0 / 2) = ||n_1 + n_2|| / 2 in (0, 1)`.
    #[must_use]
    pub fn half_turn_cos(&self) -> f64 {
        let [n0, n1] = self.wall_normals;
        0.5 * (n0 + n1).length()
    }

    /// Unit bisector `b = (n_1 + n_2) / ||n_1 + n_2||`, pointing from the virtual sharp corner
    /// into the pocket interior along the floor plane.
    ///
    /// # Errors
    ///
    /// Those of `Vec3::unitize` if the spec was constructed without [`Self::new`].
    pub fn bisector(&self) -> Result<Vec3> {
        let [n0, n1] = self.wall_normals;
        (n0 + n1).unitize()
    }

    /// Virtual sharp corner `V_0 = O_r - (r / c_h) b` in the floor plane `F`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` if `half_turn_cos` is degenerate.
    pub fn sharp_corner(&self) -> Result<Point3> {
        let ch = self.half_turn_cos();
        if ch <= MIN_HALF_TURN_COS {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "degenerate half-turn cosine",
            ));
        }
        let b = self.bisector()?;
        Ok(self.axis_origin - b * (self.corner_radius / ch))
    }

    /// Exact floor apex `P = O_r + ((R - r) / c_h) b` in the floor plane `F`, at distance `R`
    /// from both walls `W1` and `W2`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` if `half_turn_cos` is degenerate.
    pub fn base_apex(&self) -> Result<Point3> {
        let ch = self.half_turn_cos();
        if ch <= MIN_HALF_TURN_COS {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "degenerate half-turn cosine",
            ));
        }
        let b = self.bisector()?;
        Ok(self.axis_origin + b * ((self.round_radius - self.corner_radius) / ch))
    }

    /// Wall-floor tangent contact points `[V_1, V_2] = [O_r - r n_1, O_r - r n_2]` on `F`.
    #[must_use]
    pub fn wall_contacts(&self) -> [Point3; 2] {
        let [n0, n1] = self.wall_normals;
        [
            self.axis_origin - n0 * self.corner_radius,
            self.axis_origin - n1 * self.corner_radius,
        ]
    }

    /// Top wall rail endpoints `[U_1, U_2] = [V_1 + R n_F, V_2 + R n_F]` on `Cr` at height `R`.
    #[must_use]
    pub fn wall_rail_ends(&self) -> [Point3; 2] {
        let [v0, v1] = self.wall_contacts();
        let up = self.base_normal * self.round_radius;
        [v0 + up, v1 + up]
    }

    /// Orthogonal floor contact points `[Q_1, Q_2] = [V_1 + R n_1, V_2 + R n_2]` of the two
    /// flanking `R`-cylinders at stations `V_1` and `V_2`.
    #[must_use]
    pub fn flanking_base_contacts(&self) -> [Point3; 2] {
        let [v0, v1] = self.wall_contacts();
        let [n0, n1] = self.wall_normals;
        [v0 + n0 * self.round_radius, v1 + n1 * self.round_radius]
    }

    /// Unit tangent directions `[t_1, t_2]` along walls `W1` and `W2` in the floor plane,
    /// pointing away from the virtual sharp corner `V_0` toward the interiors of the flanking
    /// edges (`V_i - V_0`).
    ///
    /// # Errors
    ///
    /// Those of [`Self::sharp_corner`] and `Vec3::unitize`.
    pub fn flanking_wall_tangents(&self) -> Result<[Vec3; 2]> {
        let v0 = self.sharp_corner()?;
        let [c0, c1] = self.wall_contacts();
        Ok([(c0 - v0).unitize()?, (c1 - v0).unitize()?])
    }

    /// Overhang distance `(R - r) tan(theta_0 / 2)` by which the floor apex `P` lies inside each
    /// flanking straight edge past its tangent vertex `V_i`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` if `half_turn_cos` is degenerate.
    pub fn base_setback_from_tangent(&self) -> Result<f64> {
        let ch = self.half_turn_cos();
        if ch <= MIN_HALF_TURN_COS {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "degenerate half-turn cosine",
            ));
        }
        let sh = (1.0 - ch * ch).max(0.0).sqrt();
        Ok((self.round_radius - self.corner_radius) * (sh / ch))
    }

    /// Builds the canonical exact `3 x 3` rational biquadratic Bézier surface (`u` from `V_1` to
    /// `V_2`, `v = 0` at top arc `U_1 -> U_2`, `v = 1` at degenerate floor pole `P`).
    ///
    /// # Errors
    ///
    /// Those of [`Self::sharp_corner`], [`Self::base_apex`], and [`BSplineSurface::create_canonical`].
    pub fn patch(&self) -> Result<BSplineSurface> {
        self.patch_for_rails(false)
    }

    /// Builds the exact `3 x 3` rational biquadratic Bézier surface oriented for a fillet solver's
    /// rail order: `u in [0, 1]` runs from `V_1` (`side 0`) to `V_2` (`side 1`); when
    /// `base_is_rail0` is `false`, `v = 0` is the cylinder top arc and `v = 1` is the floor
    /// apex pole `P`; when `base_is_rail0` is `true`, `v = 0` is `P` and `v = 1` is the top arc.
    ///
    /// # Errors
    ///
    /// Those of [`Self::sharp_corner`], [`Self::base_apex`], and [`BSplineSurface::create_canonical`].
    pub fn patch_for_rails(&self, base_is_rail0: bool) -> Result<BSplineSurface> {
        let v_sharp = self.sharp_corner()?;
        let p_apex = self.base_apex()?;
        self.patch_from_points(base_is_rail0, v_sharp, p_apex)
    }

    /// Builds the exact `3 x 3` rational biquadratic Bézier surface from explicit virtual sharp
    /// corner `v_sharp` (`F ∩ W1 ∩ W2`) and floor apex `p_apex` (`F ∩ (W1 + R n1) ∩ (W2 + R n2)`),
    /// derived directly from the actual support faces.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::create_canonical`].
    pub fn patch_from_points(
        &self,
        base_is_rail0: bool,
        v_sharp: Point3,
        p_apex: Point3,
    ) -> Result<BSplineSurface> {
        let ch = self.half_turn_cos();
        let [v0, v1] = self.wall_contacts();
        let up = self.base_normal * self.round_radius;

        let base_row = [v0, v_sharp, v1];
        let top_row = [v0 + up, v_sharp + up, v1 + up];
        let pole_row = [p_apex, p_apex, p_apex];
        let wu = [1.0, ch, 1.0];
        let wv = [1.0, FRAC_1_SQRT_2, 1.0];

        // Control points in u-major order: index = i * 3 + j.
        let mut points = [Point3::default(); 9];
        let mut weights = [0.0_f64; 9];
        let mut idx = 0_usize;
        for (((&top_p, &base_p), &pole_p), &w_u) in
            top_row.iter().zip(&base_row).zip(&pole_row).zip(&wu)
        {
            let cols = if base_is_rail0 {
                [pole_p, base_p, top_p]
            } else {
                [top_p, base_p, pole_p]
            };
            for (&pt, &w_v) in cols.iter().zip(&wv) {
                if let (Some(p_slot), Some(w_slot)) = (points.get_mut(idx), weights.get_mut(idx)) {
                    *p_slot = pt;
                    *w_slot = w_u * w_v;
                }
                idx += 1;
            }
        }
        let knots = [0.0, 1.0];
        BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 2,
            v_degree: 2,
            control_points: &points,
            form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &[3, 3],
            v_multiplicities: &[3, 3],
            u_knots: &knots,
            v_knots: &knots,
            knot_type: KnotType::PiecewiseBezierKnots,
            weights: Some(&weights),
            uv_domain: None,
        })
    }

    /// Exact 2D UV trim curve of the seam along `side` (`0` -> `u = 0`, `1` -> `u = 1`) on
    /// [`Self::patch_for_rails`], parameterized on `[0, 1]` to match [`Self::seam_curve`]
    /// pointwise identically (`S(uv(s)) == C(s)` for all `s in [0, 1]`).
    ///
    /// # Errors
    ///
    /// `InvalidInput` if `side > 1`; those of line segment creation.
    pub fn patch_seam_uv_curve(
        &self,
        side: usize,
        base_is_rail0: bool,
        from_wall_to_floor: bool,
    ) -> Result<BSplineCurve> {
        let u = match side {
            0 => 0.0,
            1 => 1.0,
            _ => {
                return Err(SolidError::invalid_input(
                    OP_CREATE,
                    "tight-corner seam side must be 0 or 1",
                ))
            }
        };
        let (v_wall, v_floor) = if base_is_rail0 {
            (1.0, 0.0)
        } else {
            (0.0, 1.0)
        };
        let (v0, v1) = if from_wall_to_floor {
            (v_wall, v_floor)
        } else {
            (v_floor, v_wall)
        };
        BSplineCurve::create_line_segment(2, Point3::new(u, v0, 0.0), Point3::new(u, v1, 0.0))
    }

    /// The chamfer's seam along `side` (`0` = `V_1`, `1` = `V_2`): the straight segment
    /// `U_i -> P` on `[0, 1]` (from `P` when `from_wall_to_floor` is `false`), the section of
    /// [`Self::chord_patch_for_rails`] at that end and a line of the flanking chamfer's plane.
    /// [`Self::patch_seam_uv_curve`] is its trim on the chord patch, pointwise.
    ///
    /// # Errors
    ///
    /// `InvalidInput` if `side > 1`; those of [`Self::base_apex`] and curve creation.
    pub fn chord_seam_curve(&self, side: usize, from_wall_to_floor: bool) -> Result<BSplineCurve> {
        let [u0, u1] = self.wall_rail_ends();
        let u_pt = match side {
            0 => u0,
            1 => u1,
            _ => {
                return Err(SolidError::invalid_input(
                    OP_CREATE,
                    "tight-corner seam side must be 0 or 1",
                ))
            }
        };
        let p_apex = self.base_apex()?;
        if from_wall_to_floor {
            BSplineCurve::create_line_segment(3, u_pt, p_apex)
        } else {
            BSplineCurve::create_line_segment(3, p_apex, u_pt)
        }
    }

    /// Exact closed-form solid volume directly under this corner patch (bounded laterally by the
    /// vertical planes through `(P, V_1)` and `(P, V_2)` and the cylinder `Cr`):
    /// `(1 / 3) R (r (R - r) tan(theta_0 / 2) + (1 / 2) r^2 theta_0)`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` if `half_turn_cos` is degenerate.
    pub fn patch_volume_delta(&self) -> Result<f64> {
        let ch = self.half_turn_cos();
        if ch <= MIN_HALF_TURN_COS {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "degenerate half-turn cosine",
            ));
        }
        let sh = (1.0 - ch * ch).max(0.0).sqrt();
        let theta_0 = 2.0 * det::acos(ch.clamp(-1.0, 1.0));
        let r = self.corner_radius;
        let big_r = self.round_radius;
        let base_area = r * (big_r - r) * (sh / ch) + 0.5 * r * r * theta_0;
        Ok(big_r * base_area / 3.0)
    }

    /// Exact closed-form total solid volume added in the virtual sharp-corner kite `V_0 Q_1 P Q_2`
    /// (the corner patch plus the two slanted ends of the flanking `R`-cylinders past `Q_1`, `Q_2`):
    /// `(1 / 3) R ((R^2 - r^2) tan(theta_0 / 2) + (1 / 2) r^2 theta_0)`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` if `half_turn_cos` is degenerate.
    pub fn corner_volume_delta(&self) -> Result<f64> {
        let ch = self.half_turn_cos();
        if ch <= MIN_HALF_TURN_COS {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "degenerate half-turn cosine",
            ));
        }
        let sh = (1.0 - ch * ch).max(0.0).sqrt();
        let theta_0 = 2.0 * det::acos(ch.clamp(-1.0, 1.0));
        let r = self.corner_radius;
        let big_r = self.round_radius;
        Ok(big_r * ((big_r * big_r - r * r) * (sh / ch) + 0.5 * r * r * theta_0) / 3.0)
    }
}
