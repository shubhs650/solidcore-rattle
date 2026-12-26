// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curves in volumes: a curve mapped through a (compound) volume, from the volume's
//! parameter space or in-space to its final out-space (the generated curve
//! `SmCrvInVolume`).
//!
//! Upstream: `source/SMLib/src/SmCrvInVolume.cpp`, `source/SMLib/inc/SmCrvInVolume.h`.
//!
//! | Rust                                           | Upstream                                          |
//! |------------------------------------------------|---------------------------------------------------|
//! | [`CrvInVolume`]                                | `SmCrvInVolume`                                   |
//! | [`CrvInVolume::new`]                           | `SmCrvInVolume(SmCurve&, SmBoolean, SmVolume&, ULONG, ULONG, const SmContext*)` |
//! | [`CrvInVolume::copy`], `Clone`                 | copy constructor, `Copy`                          |
//! | `Drop` (implicit)                              | `~SmCrvInVolume`                                  |
//! | [`CrvInVolume::approx_eq`]                     | `operator==`                                      |
//! | [`CrvInVolume::TYPE`], [`CrvInVolume::type_code`], [`CrvInVolume::type_string`], [`CrvInVolume::class_string`] | `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`CrvInVolume::is_kind_of`]                    | `IsKindOf`                                        |
//! | [`CrvInVolume::natural_interval`]              | `GetNaturalInterval`                              |
//! | [`CrvInVolume::owns_curve`], [`CrvInVolume::owns_volume`] | `OwnsCurve`, `OwnsVolume`              |
//! | [`CrvInVolume::is_analytic`], [`CrvInVolume::is_bounded`] | `IsAnalytic`, `IsBounded`              |
//! | [`CrvInVolume::evaluate`]                      | `Evaluate`                                        |
//! | [`CrvInVolume::evaluate_point`]                | `EvaluatePoint`                                   |
//! | [`CrvInVolume::calculate_continuities`]        | `CalculateContinuities`                           |
//! | [`CrvInVolume::knots`], [`CrvInVolume::knots_ref`] | `GetKnots`                                    |
//! | [`CrvInVolume::generate_mults`]    | `GenerateMults`                                   |
//! | [`CrvInVolume::number_natural_knots`]          | `GetNumberNaturalKnots`                           |
//! | [`CrvInVolume::edit_parameterization`]         | `EditParameterization`                            |
//! | [`CrvInVolume::reverse_parameterization`]      | `ReverseParameterization`                         |
//! | [`CrvInVolume::trim`]                          | `Trim`                                            |
//! | [`CrvInVolume::transform`]                     | `Transform`                                       |
//! | [`CrvInVolume::read_from_db`]                  | `ReadFromDB`                                      |
//! | [`CrvInVolume::make_exact_b_spline_if_possible_with`] | `MakeExactBSplineIfPossible`               |
//! | `make_exact_b_spline_out_curve_from_{in,param}_space` (private) | `SmVolume::MakeExactBSplineOutCurveFrom{In,Param}Space` |
//! | `make_exact_b_spline_1st_out_curve` (private)  | `SmVolume`/`SmBSplineVolume`/`SmTransform::MakeExactBSpline1stOutCurve` |
//! | `SetContext` (dropped)                         | `SetContext`                                      |
//!
//! Deviations:
//! - **Nesting.** `new` returns `InvalidInput` when the curve or the volume would nest
//!   deeper than [`MAX_GEOMETRY_NESTING`]
//!   (32; upstream fixtures nest at most 3), which bounds the recursive dispatch,
//!   cloning and dropping of nested geometry (no limit upstream). A database read bounds
//!   the same graph through `DatabaseReader::enter_nested` (32) on both nested readers.
//!   No method replaces the curve or the volume after construction, so every
//!   `CrvInVolume` holds a bounded graph; that is what [`CrvInVolume::copy`] and the
//!   infallible `Clone` rely on.
//! - **Volumes.** The volume is a [`Volume`] (units `surface.volume_p1`, `_p2`);
//!   the queries of the unported volume kinds return [`SolidError::Unported`].
//! - **Curve classification.** `GetKnots` classifies the base curve against the
//!   volume's knot iso-planes with `SmCurveClassification` (units
//!   `intersect.curve_class_p1`, `_p4`, `_p8`); that call returns
//!   [`SolidError::Unported`].
//! - **Ownership.** The base curve and the volume are held by value. Upstream either
//!   shares them with the caller or owns (and maybe copies) them, as the copy and
//!   owner flags say; here the copy flags only set the owner bits (the value moved
//!   in is already this object's copy) and the owner flag is kept as data: it
//!   decides [`CrvInVolume::owns_curve`], [`CrvInVolume::owns_volume`] and whether
//!   `Trim` / `ReverseParameterization` are allowed, as upstream. The copy
//!   constructor - [`CrvInVolume::copy`] and `Clone` alike - follows upstream part by
//!   part: a part this object owns is copied with that part's copy constructor, one it
//!   does not own is an exact copy that keeps its owner (upstream shares it), and the
//!   owner flag is normalized using the recognized ownership predicates, not a bit
//!   mask: noncanonical flags own neither part. The volume is copied field-wise; upstream
//!   copy-constructs the volume whenever it owns either part (also for flag 1, which
//!   owns only the curve) and shares it at flag 0, and the `Copy` knot fix-up of a
//!   B-spline volume is not modelled, as in [`CrvInVolume::copy`]. The break cache is
//!   copied only when `m_bNeedBreaks` is FALSE, as upstream; the operations here leave
//!   the cache empty whenever they invalidate it (`Trim` and `EditParameterization`
//!   clear both arrays when they set the flag), so that branch is not observable
//!   through them. The owner links of the contained objects (`SetOwner(this)`) are recorded
//!   as bits ([`CrvInVolume::owner_links`], read by `AssertValid`: `ReadFromDB` sets
//!   flag 3 without linking); the notifications (`Notify`) are not modelled; `SetContext` and the `SmContext`
//!   arguments (they only choose where upstream allocates) are dropped.
//! - **Equality.** Upstream first compares the curve and volume pointers; held by
//!   value, the parts are always compared by value ([`Volume::approx_eq`]), after the parameter-space flag and the curves, in
//!   upstream's order. `m_bInParamSpace` is a `bool` (upstream any nonzero
//!   `SmBoolean` is true in every test this unit makes).
//! - **Break cache.** `GetKnots` caches the breaks through a `const_cast`: here
//!   [`CrvInVolume::knots`] takes `&mut self` and stores them;
//!   [`CrvInVolume::knots_ref`] (used by the `&self` methods and the [`Curve`]
//!   dispatch) computes the same answer without storing it. A later call therefore
//!   recomputes instead of reading the cache. [`CrvInVolume::set_breaks_cache`]
//!   loads the cache as `ReadFromDB` does.
//! - **Out-params.** Outputs are return values; upstream appends to the caller's
//!   arrays (`GetKnots` on the cached path with an interval) or resizes them in
//!   place (`GenerateMults`), here they start empty. `GenerateMults` reports an
//!   error without the partly filled multiplicities; `GetKnots` ignores its status
//!   as upstream and keeps them.
//! - **Undefined behaviour.** Where upstream reads outside its arrays (`GetKnots`
//!   with an empty knot list or no classification interval, `GenerateMults` with
//!   more knots matched than continuities, `CalculateContinuities` without breaks)
//!   the port returns [`SolidError::InvalidInput`]. `CalculateContinuities` ignores
//!   `GetKnots`' and `EvaluateContinuity`'s statuses upstream (leaving an
//!   uninitialised continuity on failure); the port propagates a failed
//!   evaluation. `Evaluate` leaves derivatives the volume could not provide as the
//!   caller had them; the port returns [`Vec3::UNDEF`] there.
//! - **`ReadFromDB`** always builds a new object (the "fill the curve passed in"
//!   branch and its `IsKindOf` check have no counterpart; `lType`, `lDim` and the
//!   context are unused). A type header whose ASCII extraction was skipped (the
//!   stream had already failed) leaves upstream's variable uninitialised; the port
//!   returns [`SolidError::InvalidInput`]. Counts are bounded by the bytes left
//!   (finding "header-declared sizes").
//! - **Exact B-spline.** `MakeExactBSplineIfPossible` and the volume functions it
//!   needs (`MakeExactBSplineOutCurveFrom{Param,In}Space`, the
//!   `MakeExactBSpline1stOutCurve` of `SmVolume`, `SmBSplineVolume` (both `NULL`) and
//!   `SmTransform`) are in no unit in `units.json`; they are ported here as
//!   [`CrvInVolume::make_exact_b_spline_if_possible_with`], which takes the kernel the
//!   curve copies need (upstream's takes the context). The bend, unbend and twist
//!   overrides are ported beside their volumes
//!   ([`BendVolume::make_exact_b_spline_1st_out_curve`](crate::surface::bend_volume::BendVolume::make_exact_b_spline_1st_out_curve)
//!   and the unbend and twist counterparts). The compounding loops stop with
//!   `InvalidInput` past `MAX_GEOMETRY_NESTING` maps (upstream walks the whole chain);
//!   the result is a [`Curve`] (upstream an `SmBSplineCurve*`, which a twist fills with
//!   a copy of any input kind); a failed `Copy` (upstream then dereferences `NULL`) is
//!   returned as its error.
//! - **Not in this unit.** `EvaluateVolume`,
//!   `CreateMirrorCurve`, `SetBaseCurve`, `SetVolume`, `SetOwnerFlag`, `MakeOwner`,
//!   `GetMemoryUsed`, `WriteToDB`, `Dump`, `AssertValid` and `GetRootCurve` belong
//!   to other units or are out of scope; the base constructor `SmCurve(ULONG)`
//!   (unit `curve.curve_p5`) only sets the dimension, 3.
//! - **Derivative order bound.** `Evaluate` returns [`SolidError::InvalidInput`] when
//!   `num_derivs` exceeds [`crate::curve::MAX_EVAL_DERIVS`] (upstream fills a
//!   caller-supplied array of any length; the port's output `Vec` must not be sized by
//!   an unbounded caller value).
//! - **Break-continuity indexing (`WR-33`).** `GenerateMults` indexes `m_sConts` by the
//!   matched break index `bi`; upstream indexes it by the query knot index `ii`
//!   (`SmCrvInVolume.cpp:968`).
pub(crate) use ::solidcore_geometry4::curve::crv_in_volume::*;
pub(crate) use ::solidcore_geometry5::curve::crv_in_volume::*;
use crate::methods::*;

use crate::curve::curve::p2::at;
use crate::curve::curve::p2::is_kind_of as curve_is_kind_of;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::KnotsWithStatus;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p2::CRV_IN_VOLUME_TYPE;
use crate::error::curve::{CurveEdit, CurveFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, BIG_DOUBLE, BOUNDED_INFINITE_PARAM, EFF_ZERO};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::surface::srf_in_volume::transform_axis2_placement;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry, MAX_GEOMETRY_NESTING};
use crate::surface::volume::p1::{
    lift_first_derivative, lift_second_derivative, lift_third_derivative,
};
use crate::surface::volume::{EvalOptions, Volume, VolumeKind};
use crate::topology::database_io::{DatabaseReader, FileType};

// ---- the curve ----------------------------------------------------------------------

/// A curve mapped through a volume (`SmCrvInVolume`): the base curve lives in the
/// volume's parameter space or in-space and is mapped to the volume's final
/// out-space. Its "knots" are the base curve's knots plus the parameters where the
/// base curve crosses the volume's discontinuity iso-planes, cached once computed.
#[derive(Debug)]
pub struct CrvInVolume {
    /// `m_pCurve`: the base curve.
    pub curve: Curve,
    /// `m_bInParamSpace`: the base curve is in the volume's parameter space (else
    /// in its in-space).
    pub in_param_space: bool,
    /// `m_pVolume`: the mapping volume.
    pub volume: Volume,
    /// `m_bNeedBreaks`: the break cache is not computed.
    pub need_breaks: bool,
    /// `m_sBreaks`: cached breaks (curve knots plus volume crossings).
    pub breaks: Vec<f64>,
    /// `m_sConts`: continuity at each cached break.
    pub conts: Vec<ContinuityType>,
    /// `m_lOwnerFlag`: bit 1 owns the curve, bit 2 owns the volume (only the values
    /// 1 and 3, and 2 and 3, count as owning).
    pub owner_flag: u64,
    /// Which parts upstream links back to this object (`SetOwner(this)`): bit 1 the
    /// curve, bit 2 the volume. The constructors, the copy constructor and `Copy` link
    /// what the owner flag owns; `ReadFromDB` sets flag 3 without linking.
    pub owner_links: u64,
}

/// The copy constructor `SmCrvInVolume::SmCrvInVolume(const SmCrvInVolume&)`
/// (`SmCrvInVolume.cpp:102-159`), not the virtual `Copy` (that is
/// [`CrvInVolume::copy`]): the owner flag is normalized from the recognized ownership
/// predicates, the break cache is kept only when it is current, and the base curve is
/// copied with the copy constructor (which fixes its knots up) when this object owns
/// it, but exactly - keeping the curve and its owner - when upstream would share it
/// instead. The volume is held by value, so it is a field-wise copy either way.
///
/// Infallible, unlike [`CrvInVolume::copy`]: the exact copy of a borrowed curve is
/// [`Curve`]'s `clone_exact_bounded`, which walks the same nesting-bounded graph the
/// derived `Clone` this replaces walked (see the module's nesting deviation).
impl Clone for CrvInVolume {
    fn clone(&self) -> Self {
        let owns_curve = self.owns_curve();
        let owns_volume = self.owns_volume();
        let owner_flag = match (owns_curve, owns_volume) {
            (true, true) => 3,
            (true, false) => 1,
            (false, true) => 2,
            (false, false) => 0,
        };
        // copy knots when appropriate
        let (breaks, conts) = if self.need_breaks {
            (Vec::new(), Vec::new())
        } else {
            (self.breaks.clone(), self.conts.clone())
        };
        Self {
            curve: if owns_curve {
                // an owned curve is copied by its copy constructor
                self.curve.clone()
            } else {
                // a curve shared upstream is an exact copy here
                self.curve.clone_exact_bounded()
            },
            in_param_space: self.in_param_space,
            volume: self.volume.clone(),
            need_breaks: self.need_breaks,
            breaks,
            conts,
            owner_flag,
            owner_links: owner_flag & 3,
        }
    }
}

impl CrvInVolume {
    /// Exact evaluation copy after the caller validates the geometry depth.
    pub(crate) fn clone_exact_bounded(&self) -> Self {
        Self {
            curve: self.curve.clone_exact_bounded(),
            in_param_space: self.in_param_space,
            volume: self.volume.clone(),
            need_breaks: self.need_breaks,
            breaks: self.breaks.clone(),
            conts: self.conts.clone(),
            owner_flag: self.owner_flag,
            owner_links: self.owner_links,
        }
    }

    /// An exact evaluation copy retaining owners, raw flags and cached breaks.
    /// Check the entire volume chain against the shared `MAX_GEOMETRY_NESTING` (32) bound before
    /// the volume's field-wise recursive `Clone`.
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        crate::surface::surface::Surface::check_volume_evaluation_copy_depth(&self.volume, depth)?;
        Ok(Self {
            curve: self.curve.clone_for_evaluation_depth(depth)?,
            in_param_space: self.in_param_space,
            volume: self.volume.clone(),
            need_breaks: self.need_breaks,
            breaks: self.breaks.clone(),
            conts: self.conts.clone(),
            owner_flag: self.owner_flag,
            owner_links: self.owner_links,
        })
    }

    /// `SmCrvInVolume_TYPE`.
    pub const TYPE: i64 = CRV_IN_VOLUME_TYPE;

    /// A curve in `volume` (the constructor). `copy_flag` bit 1 (curve) and bit 2
    /// (volume) ask for copies, which upstream then owns: here they set those owner
    /// bits (the parts are held by value). `owner_flag` is the initial owner flag.
    ///
    /// # Errors
    ///
    /// `InvalidInput` when `curve` or `volume` nests deeper than
    /// [`MAX_GEOMETRY_NESTING`] - 1.
    pub fn new(
        curve: Curve,
        in_param_space: bool,
        volume: Volume,
        copy_flag: u64,
        owner_flag: u64,
    ) -> Result<Self> {
        check_geometry_nesting(NestedGeometry::Curve(&curve), 1, OP)?;
        check_geometry_nesting(NestedGeometry::Volume(&volume), 1, OP)?;
        let mut owner_flag = owner_flag;
        // When Curve is to be copied - copy it
        if copy_flag == 1 || copy_flag == 3 {
            owner_flag |= 1;
        }
        // when Volume is to be copied - copy it
        if copy_flag == 2 || copy_flag == 3 {
            owner_flag |= 2;
        }
        Ok(Self {
            curve,
            in_param_space,
            volume,
            need_breaks: true,
            breaks: Vec::new(),
            conts: Vec::new(),
            owner_flag,
            owner_links: owner_flag & 3,
        })
    }

    /// The copy constructor (`Copy`): copies both parts, keeps the break cache when
    /// it is current, and sets the owner flag to 3, 1, 2 or 0 from what this object
    /// owns. A curve this object does not own is shared upstream, so here it is an
    /// exact copy that keeps its owner (`Curve::clone` would fix its knots up).
    ///
    /// # Errors
    ///
    /// Those of `Curve::clone_for_evaluation` on a curve not owned (geometry
    /// nested too deeply).
    pub fn copy(&self) -> Result<Self> {
        let owns_curve = self.owns_curve();
        let owns_volume = self.owns_volume();
        let owner_flag = if owns_curve && owns_volume {
            3
        } else if owns_curve {
            1
        } else if owns_volume {
            2
        } else {
            0
        };
        let (breaks, conts) = if self.need_breaks {
            (Vec::new(), Vec::new())
        } else {
            (self.breaks.clone(), self.conts.clone())
        };
        let curve = if owns_curve {
            self.curve.clone()
        } else {
            self.curve.clone_for_evaluation()?
        };
        Ok(Self {
            curve,
            in_param_space: self.in_param_space,
            volume: self.volume.clone(),
            need_breaks: self.need_breaks,
            breaks,
            conts,
            owner_flag,
            owner_links: owner_flag & 3,
        })
    }

    /// `CreateMirrorCurve`: a copy of this curve whose volume is mirrored about
    /// `mirror_plane`. The parts are held by value, so the copy never shares (and the
    /// mirror never edits) this curve's volume, which upstream does for a volume the
    /// curve does not own.
    ///
    /// # Errors
    ///
    /// Those of [`Volume::mirror`].
    pub fn create_mirror_curve(&self, mirror_plane: &Axis2Placement) -> Result<Self> {
        // copy this curve
        let mut new_curve = self.copy()?;
        // mirror the the volume
        new_curve.volume.mirror(mirror_plane)?;
        Ok(new_curve)
    }

    // ---- simple access --------------------------------------------------------------

    /// The base curve (`GetCurve`).
    #[must_use]
    pub const fn curve(&self) -> &Curve {
        &self.curve
    }

    /// The mapping volume (`GetVolume`).
    #[must_use]
    pub const fn volume(&self) -> &Volume {
        &self.volume
    }

    /// Whether the base curve is in the volume's parameter space (`GetInParamSpace`).
    #[must_use]
    pub const fn in_param_space(&self) -> bool {
        self.in_param_space
    }

    /// The owner flag (`m_lOwnerFlag`).
    #[must_use]
    pub const fn owner_flag(&self) -> u64 {
        self.owner_flag
    }

    /// Whether the break cache still has to be computed (`m_bNeedBreaks`).
    #[must_use]
    pub const fn need_breaks(&self) -> bool {
        self.need_breaks
    }

    /// The cached breaks (`m_sBreaks`).
    #[must_use]
    pub fn breaks(&self) -> &[f64] {
        &self.breaks
    }

    /// The cached continuities (`m_sConts`).
    #[must_use]
    pub fn conts(&self) -> &[ContinuityType] {
        &self.conts
    }

    /// Loads the break cache, as `ReadFromDB` does: `need_breaks`, the breaks and
    /// their continuities (upstream reads the same count of each; any lengths are
    /// accepted here, [`Self::generate_mults`] checks them).
    pub fn set_breaks_cache(
        &mut self,
        need_breaks: bool,
        breaks: Vec<f64>,
        conts: Vec<ContinuityType>,
    ) {
        self.need_breaks = need_breaks;
        self.breaks = breaks;
        self.conts = conts;
    }

    /// Whether upstream's curve (bit 1) and volume (bit 2) name this object as their
    /// owner (`GetOwner() == this`; see the `owner_links` field).
    #[must_use]
    pub const fn owner_links(&self) -> u64 {
        self.owner_links
    }

    /// `OwnsCurve`: owner flag 1 or 3.
    #[must_use]
    pub const fn owns_curve(&self) -> bool {
        self.owner_flag == 1 || self.owner_flag == 3
    }

    /// `OwnsVolume`: owner flag 2 or 3.
    #[must_use]
    pub const fn owns_volume(&self) -> bool {
        self.owner_flag == 2 || self.owner_flag == 3
    }

    /// `IsAnalytic`: never.
    #[must_use]
    pub const fn is_analytic(&self) -> bool {
        false
    }

    /// `IsBounded`: the base curve's.
    #[must_use]
    pub fn is_bounded(&self) -> bool {
        self.curve.is_bounded()
    }

    /// `GetNaturalInterval`: the base curve's.
    #[must_use]
    pub fn natural_interval(&self) -> Extent1d {
        self.curve.natural_interval()
    }

    /// Image-space dimension (`GetDim`): always 3.
    #[must_use]
    pub const fn dim(&self) -> u64 {
        3
    }

    /// `GetType`.
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `GetTypeString`.
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmCrvInVolume_TYPE"
    }

    /// `GetClassString`.
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmCrvInVolume"
    }

    /// `IsKindOf`: `SmCrvInVolume_TYPE` or a base type.
    #[must_use]
    pub fn is_kind_of(&self, t: i64) -> bool {
        t == Self::TYPE || curve_is_kind_of(t)
    }

    /// `operator==`: same parameter-space flag, equal base curves and equal volumes
    /// (`SmCurve::operator==` holds: same type, dimension 3).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the curve comparison or from comparing an
    /// unported volume kind (reached only when the flags and curves agree).
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }
        // check equivalence of these objects
        Ok(self.in_param_space == other.in_param_space
            && self.curve.approx_eq(k, &other.curve)?
            && self.volume.approx_eq(&other.volume)?)
    }

    // ---- evaluation -----------------------------------------------------------------

    /// The volume's partial derivatives `0..=n` at the base curve point `crv[0]`,
    /// each direction evaluated from `from_left` where the curve tangent `crv[1]`
    /// points forward along it, else from the other side.
    pub fn volume_derivs(
        &self,
        crv: &[Vec3],
        n: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        let p = at(crv, 0);
        let t = at(crv, 1);
        let sides = [
            if t.x > 0.0 { from_left } else { !from_left },
            if t.y > 0.0 { from_left } else { !from_left },
            if t.z > 0.0 { from_left } else { !from_left },
        ];
        let opts = EvalOptions {
            from_left: sides,
            non_zero_tangents,
            ..EvalOptions::default()
        };
        if self.in_param_space {
            // Volume Evaluate - from Param to compounded last OutSpace
            self.volume.evaluate(p, n, &opts)
        } else {
            // Volume map - from InSpace to compounded last OutSpace
            self.volume.map(p, n, &opts)
        }
    }

    // ---- breaks ---------------------------------------------------------------------

    /// The cached breaks inside `interval` (`ContainsValue`, no tolerance) or all of
    /// them, with their multiplicities from [`Self::generate_mults`] (status
    /// ignored, as upstream: none when its state check fails, else partly filled).
    pub fn cached_knots(&self, interval: Option<&Extent1d>) -> (Vec<f64>, Vec<usize>) {
        let knots: Vec<f64> = match interval {
            None => self.breaks.clone(),
            Some(ivl) => self
                .breaks
                .iter()
                .copied()
                .filter(|&b| ivl.contains_value(b, 0.0))
                .collect(),
        };
        // GenerateMults sizes the output only after its state check
        let mut mults = if self.need_breaks || self.breaks.len() != self.conts.len() {
            Vec::new()
        } else {
            vec![0; knots.len()]
        };
        let _ = self.fill_mults(&knots, &mut mults);
        (knots, mults)
    }

    /// The continuity of each break from its multiplicity on a cubic (the ends are
    /// discontinuous).
    pub fn conts_of(mults: &[usize]) -> Vec<ContinuityType> {
        let cnt = mults.len();
        mults
            .iter()
            .enumerate()
            .map(|(ii, &m)| {
                if ii == 0 || ii == cnt - 1 {
                    ContinuityType::Discontinuous
                } else {
                    match m {
                        0 => ContinuityType::CInfinity,
                        1 => ContinuityType::C1C2,
                        2 => ContinuityType::C1,
                        3 => ContinuityType::C0,
                        _ => ContinuityType::Discontinuous,
                    }
                }
            })
            .collect()
    }

    /// Drops the breaks (and multiplicities) outside `interval` (with `tol`) when the
    /// first or last break lies outside it.
    pub fn cull(
        knots: &mut Vec<f64>,
        mults: &mut Vec<usize>,
        interval: Option<&Extent1d>,
        tol: f64,
    ) -> Result<()> {
        let Some(ivl) = interval else {
            return Ok(());
        };
        let short = || SolidError::invalid_input(OP_KNOTS, "no breaks to cull");
        let first = *knots.first().ok_or_else(short)?;
        let last = *knots.last().ok_or_else(short)?;
        if !(first < ivl.min() - tol || last > ivl.max() + tol) {
            return Ok(());
        }
        let min = ivl.min();
        let max = ivl.max();
        let mut jj = 0usize;
        for ii in 0..knots.len() {
            let class_bndry = *knots.get(ii).ok_or_else(short)?;
            if min > class_bndry + tol {
                // below the interval: don't increment jj
            } else if max < class_bndry - tol {
                break;
            } else {
                // when needed - compress output arrays
                if ii != jj {
                    if let Some(k) = knots.get_mut(jj) {
                        *k = class_bndry;
                    }
                    let m = mults.get(ii).copied().unwrap_or(0);
                    if let Some(d) = mults.get_mut(jj) {
                        *d = m;
                    }
                }
                jj += 1;
            }
        }
        knots.truncate(jj);
        mults.truncate(jj);
        Ok(())
    }

    /// Fills `mults` (one per knot, zero-initialised) from the cached continuities,
    /// indexing `self.conts` by the matched break index `bi` (`WR-33`).
    fn fill_mults(&self, knots: &[f64], mults: &mut [usize]) -> Result<()> {
        // check state - cached breaks and conts are current
        if self.need_breaks || self.breaks.len() != self.conts.len() {
            return Err(SolidError::curve(OP_MULTS, CurveFailure::BreaksNotCurrent));
        }

        let mut bi = 0usize;
        for (ii, &param) in knots.iter().enumerate() {
            let mut found = false;

            // find the corresponding break value
            while let Some(&brk) = self.breaks.get(bi) {
                // when break matches current knot
                if is_zero_to_tol(param - brk, EFF_ZERO) {
                    found = true;
                    break;
                } else if brk > param {
                    // given knot value is not a discontinuity
                    if let Some(m) = mults.get_mut(ii) {
                        *m = 0;
                    }
                    break;
                }
                bi += 1;
            }

            // error condition - ran out of breaks to search
            if bi >= self.breaks.len() {
                return Err(SolidError::curve(
                    OP_MULTS,
                    CurveFailure::KnotPastBreaks { knot: param },
                ));
            }

            // when a match was not found move onto the next Knot
            if !found {
                continue;
            }

            // check cache currency (upstream indexes continuities by `ii`; WR-33 uses `bi`)
            let cont = *self.conts.get(bi).ok_or_else(|| {
                SolidError::invalid_input(OP_MULTS, "more knots matched than continuities")
            })?;
            if cont == ContinuityType::Undefined {
                return Err(SolidError::curve(
                    OP_MULTS,
                    CurveFailure::ContinuityUndefined { at: param },
                ));
            }

            // set an effective multiplicity
            let m = match cont {
                ContinuityType::Discontinuous => 3,
                c if c as i32 <= ContinuityType::G1G2G3 as i32 => 2,
                c if c as i32 <= ContinuityType::C1C2G3 as i32 => 1,
                _ => 0,
            };
            if let Some(d) = mults.get_mut(ii) {
                *d = m;
            }
        }
        Ok(())
    }

    /// The effective multiplicities of `knots` (ascending; expected among the cached
    /// breaks) from the cached continuities, as if the curve were a cubic
    /// (`GenerateMults`): 3 for a discontinuity, 2 up to G1-G2-G3, 1 up to
    /// C1-C2-G3, else 0; 0 for a knot that is not a break.
    ///
    /// Indexes `self.conts` by the matched break index (`WR-33`; upstream by the query
    /// knot index).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the cache is not current, a knot lies past the last break or a
    /// continuity is undefined.
    pub fn generate_mults(&self, knots: &[f64]) -> Result<Vec<usize>> {
        let mut mults = vec![0; knots.len()];
        self.fill_mults(knots, &mut mults)?;
        Ok(mults)
    }

    /// `Transform`: compounds the rotate-and-move (after the optional scale) onto
    /// the volume; nothing for the identity.
    ///
    /// # Errors
    ///
    /// Those of [`Volume::transform`], including `InvalidInput` if appending a
    /// volume map would nest deeper than
    /// [`MAX_GEOMETRY_NESTING`].
    pub fn transform(&mut self, rotate_n_move: &Axis2Placement, scale: Option<Vec3>) -> Result<()> {
        self.transform_at_depth(rotate_n_move, scale, 0)
    }

    pub fn transform_at_depth(
        &mut self,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()> {
        let identity_scale = Vec3::new(1.0, 1.0, 1.0);

        // no work - identity transform
        if rotate_n_move.is_identity(EFF_ZERO) && scale.is_none_or(|s| s.approx_eq(identity_scale))
        {
            return Ok(());
        }

        // compound the Transform onto the contained volume
        self.volume
            .transform_at_depth(rotate_n_move, scale, depth + 1)
    }
}
