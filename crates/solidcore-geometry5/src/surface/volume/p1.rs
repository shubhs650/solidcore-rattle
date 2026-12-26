// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The volume base class `SmVolume`: a [`Volume`] (a concrete volume kind plus the
//! compounding next map and the orient map), the compound evaluations built from the
//! kinds' simple maps, and the chain-rule lifts of curve, surface and volume
//! derivatives through a volume.
//!
//! Upstream: `source/SMLib/src/SmVolume.cpp`, `source/SMLib/inc/SmVolume.h`.
//!
//! | Rust                                                   | Upstream                                         |
//! |--------------------------------------------------------|--------------------------------------------------|
//! | [`Volume`], [`VolumeKind`]                             | `SmVolume` and its derived classes               |
//! | [`Volume::new`]                                        | `SmVolume(const SmContext*)`                     |
//! | [`Volume::copy_from`], `Clone`                         | `SmVolume(const SmVolume&, SmBoolean)`           |
//! | [`Volume::copy`]                                       | `Copy` (virtual)                                 |
//! | `Drop` (implicit)                                      | `~SmVolume`                                      |
//! | [`Volume::approx_eq`]                                  | `operator==`                                     |
//! | [`Volume::last_map`], [`Volume::next_map`]             | `GetLastMap`, `m_pNextMap`                       |
//! | [`Volume::orient_map`], [`Volume::inv_orient_map`]     | `GetOrientMap`, `GetInvOrientMap`                |
//! | [`Volume::owner`], [`Volume::set_owner`]               | `m_pOwner`, `SetOwner`                           |
//! | [`Volume::orient_origin`], [`Volume::orient_x_axis`], [`Volume::orient_y_axis`], [`Volume::orient_z_axis`] | `GetOrientOrigin`, `GetOrientXAxis`, `GetOrientYAxis`, `GetOrientZAxis` |
//! | [`Volume::add_next_map`]                               | `AddNextMap`                                     |
//! | [`Volume::refresh_inv_orient_map`]                     | `RefreshInvOrientMap`                            |
//! | [`Volume::make_map_simple`]                            | `MakeMapSimple`                                  |
//! | [`Volume::natural_param_domain`]                       | `GetNaturalParamDomain` (virtual)                |
//! | [`Volume::is_point_in_in_space_domain`]                | `IsPointInInSpaceDomain`                         |
//! | [`Volume::is_line_in_param_domain`]                    | `IsLineInParamDomain`                            |
//! | [`Volume::is_curve_in_param_domain`]                   | `IsCurveInParamDomain`                           |
//! | [`Volume::is_curve_in_in_space_domain`]                | `IsCurveInInSpaceDomain`                         |
//! | [`Volume::evaluate`]                                   | `Evaluate` (virtual)                             |
//! | [`Volume::map`], [`Volume::map_point`]                 | `Map`, `MapPoint`                                |
//! | [`Volume::orient`], [`Volume::orient_point`]           | `Orient`, `OrientPoint`                          |
//! | [`Volume::orient_vector`]                              | `OrientVector`                                   |
//! | [`Volume::orient_directional_derivs`]                  | `OrientDirectionalDerivs`                        |
//! | [`Volume::transform`]                                  | `Transform`                                      |
//! | [`Volume::is_bounded`]                                 | `IsBounded`                                      |
//! | [`notify`]                                             | `Notify`                                         |
//! | [`Volume::evaluate_simple`]                            | `EvaluateSimple` (virtual)                       |
//! | [`Volume::evaluate_point_simple`]                      | `EvaluatePointSimple`                            |
//! | [`Volume::evaluate_1st_derivatives_simple`]            | `Evaluate1stDerivativesSimple`                   |
//! | [`Volume::inv_evaluate_guess_point_simple`]            | `InvEvaluateGuessPointSimple` (virtual)          |
//! | [`Volume::is_bounded_simple`]                          | `IsBoundedSimple` (virtual)                      |
//! | [`Volume::is_point_in_param_domain_simple`]            | `IsPointInParamDomainSimple` (virtual)           |
//! | [`Volume::is_line_in_param_domain_simple`]             | `IsLineInParamDomainSimple` (virtual)            |
//! | [`Volume::is_curve_in_param_domain_simple`]            | `IsCurveInParamDomainSimple` (virtual)           |
//! | [`Volume::trim_param_bounding_box_simple`]             | `TrimParamBoundingBoxSimple` (virtual)           |
//! | [`Volume::transform_simple`]                           | `TransformSimple` (virtual)                      |
//! | [`Volume::mirror`]                                     | `Mirror`                                         |
//! | [`Volume::mirror_simple`]                              | `MirrorSimple` (virtual)                         |
//! | [`Volume::has_discontinuities_simple`]                 | `HasDiscontinuitiesSimple` (virtual)             |
//! | [`Volume::calculate_continuities_simple`]              | `CalculateContinuitiesSimple` (virtual)          |
//! | [`Volume::type_code`], [`Volume::type_string`], [`Volume::class_string`], [`VOLUME_TYPE`] | `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`Volume::is_kind_of`], [`is_kind_of`]                 | `IsKindOf`                                       |
//! | [`Discontinuities3d`]                                  | `SmDiscontinuities3d` (constructor, `Init`, `SetUnaligned`, destructor) |
//! | [`FindPvIntersect`]                                    | `SmFindPVIntersectENFO` (constructor, `Evaluate`) |
//! | [`lift_first_derivative`], [`lift_second_derivative`], [`lift_third_derivative`] | `smvol_Lift*Derivative` (curve forms)  |
//! | [`lift_first_derivative_srf`], [`lift_second_derivative_srf`], [`lift_third_derivative_srf`] | `smvol_Lift*Derivative` (surface forms) |
//! | [`lift_first_derivative_vol`], [`lift_second_derivative_vol`], [`lift_third_derivative_vol`] | `smvol_Lift*Derivative` (volume forms) |
//! | [`concat_evals`]                                       | `smvol_ConcatEvals`                              |
//!
//! Deviations:
//! - **WR-3.** The bounded rectilinear line-domain check requires both endpoints
//!   inside the box, so the whole segment is inside (upstream's `ContainsLineSeg3d`
//!   accepts either end).
//! - **Nesting.** `with_maps` and `add_next_map` return `InvalidInput` when the next-map chain would nest
//!   deeper than [`MAX_GEOMETRY_NESTING`]
//!   (32; upstream fixtures nest at most 3), which bounds the recursive dispatch,
//!   cloning and dropping of nested geometry (no limit upstream).
//! - **Kinds.** The class hierarchy is the [`VolumeKind`] enum: [`VolumeKind::Base`]
//!   is a plain `SmVolume` (upstream's slicing copy in `IsLineInParamDomain` makes
//!   one; the port copies the simple map with its kind instead, so the compounded
//!   check evaluates through it),
//!   [`VolumeKind::Transform`] holds the [`Transform`] matrix of an `SmTransform`,
//!   [`VolumeKind::BSpline`] the [`BSplineVolume`] of an `SmBSplineVolume` (unit
//!   `surface.b_spline_volume`; its `HasDiscontinuitiesSimple`,
//!   `CalculateContinuitiesSimple` and `IsCurveInParamDomainSimple` come from unit
//!   `surface.b_spline_volume_n_lib`).
//!   [`VolumeKind::Twist`] holds the [`TwistVolume`] members (unit
//!   `surface.twist_volume`), [`VolumeKind::Unbend`] the [`UnbendVolume`] members
//!   (unit `surface.unbend_volume`) and [`VolumeKind::Bend`] the [`BendVolume`]
//!   members (unit `surface.bend_volume`); the virtuals here dispatch to their
//!   overrides.
//! - **Ownership.** The next map is held by value (`Box`), the orient maps as
//!   [`Transform`] matrices (upstream keeps them simple: `RefreshInvOrientMap` makes
//!   both simple maps). The owner flags `m_lNextOwnerFlag` / `m_lOrientOwnerFlag`
//!   only choose between sharing and copying, which gives the same geometry, and are
//!   dropped; [`Volume::add_next_map`] keeps the "copy" request (flag 1) because the
//!   virtual `Copy` it runs can fail. Contexts are not modelled: upstream silently
//!   drops a next map it cannot copy for want of a context; here there always is one.
//! - **Out-params** become return values. Evaluation arrays are `(n+1)^3` vectors
//!   laid out `D[u][v][w]`; slots upstream leaves unwritten (the cross derivatives
//!   above order `n` after a chain-rule concatenation) are [`Vec3::UNDEF`], the value
//!   of a fresh `SmVector3d` array. Optional boolean arguments become
//!   [`EvalOptions`].
//! - **Undefined behaviour.** `RefreshInvOrientMap` without an orient map calls
//!   `MakeMapSimple` through a null pointer, `IsCurveInParamDomain` dereferences the
//!   null copy when `Copy` fails, and `Evaluate` / `Map` dereference a missing inverse
//!   orient map: these return [`SolidError::InvalidInput`].
//! - **Statuses.** Where upstream ignores a status (`Orient` with an orient map,
//!   the orient points in `IsLineInParamDomain`, the inverse orient point in
//!   `IsPointInInSpaceDomain`, `InvertSimple` in `RefreshInvOrientMap`, the
//!   recursive `AddNextMap`) the port does too, except that
//!   [`SolidError::Unported`] always propagates.
//! - **Notifications.** [`notify`] only forwards to `SmAObject::Notify`; the
//!   constructors' and destructor's notifications are not sent (volumes keep no
//!   attributes here). `SetContext` and the `SmContext` arguments are dropped.
//! - **`smvol_ConcatEvals`** returns a fresh array; upstream's aliasing of the output
//!   with an input (through a temporary) is not needed.
//! - **WR-45.** The surface and volume `smvol_LiftThirdDerivative` reuse `Dxxz` where
//!   the `Dxzz` term belongs (`rDuuv`, `rDuvv`, `rDuuw`, `rDuww`, `rDvvw`, `rDvww`),
//!   and `rDuww` / `rDvww` use `Fuv`/`Fv` and `Fvv`/`Fv` instead of `Fuw`/`Fw` and
//!   `Fvw`/`Fw`. [`lift_third_derivative_srf`], [`lift_third_derivative_vol`] and
//!   [`concat_evals`] use the exact multivariable chain-rule terms.
pub(crate) use ::solidcore_geom::surface::volume::p1::*;
pub(crate) use ::solidcore_geometry4::surface::volume::p1::*;

use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::a_object;
use crate::geom::attribute::AttributeStore;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::Context;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::vol_directional_derivs;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::matrix::Matrix;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::transform::{Transform, MAX_DERIV as GW_MAX_DERIV};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{max2, EFF_ZERO, EFF_ZERO_SQ};
use crate::surface::b_spline_volume::{BSplineVolume, VolumeParam};
use crate::surface::bend_volume::BendVolume;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::surface::twist_volume::TwistVolume;
use crate::surface::unbend_volume::UnbendVolume;

pub(crate) use crate::geom::assert_array::labels::{
    BEND_VOLUME_TYPE, B_SPLINE_VOLUME_TYPE, TRANSFORM_TYPE, TWIST_VOLUME_TYPE, UNBEND_VOLUME_TYPE,
    VOLUME_TYPE,
};

// ---- kinds --------------------------------------------------------------------------

/// The concrete class of a volume (upstream's derived classes of `SmVolume`).
#[derive(Debug, Clone, PartialEq)]
pub enum VolumeKind {
    /// A plain `SmVolume` (its simple map is undefined: `EvaluateSimple` fails).
    Base,
    /// `SmTransform`: a 4x4 matrix map.
    Transform(Transform),
    /// `SmBSplineVolume`: a trivariate NURBS map.
    BSpline(BSplineVolume),
    /// `SmBendVolume`: the bend members (the bend frame is the orient map).
    Bend(BendVolume),
    /// `SmUnbendVolume`: the unbend members (the unbend frame is the orient map).
    Unbend(UnbendVolume),
    /// `SmTwistVolume`: the twist members (the twist frame is the orient map).
    Twist(TwistVolume),
}

// ---- the volume ---------------------------------------------------------------------

/// A volume (`SmVolume`): a concrete simple map from parameter space to projection
/// space, an optional orient map placing parameter space in in-space (and its
/// inverse), and an optional next map compounding the result into further
/// out-spaces.
#[derive(Debug, Clone)]
pub struct Volume {
    /// The concrete class and its data.
    pub kind: VolumeKind,
    /// `m_pOwner` (not used upstream beyond `SetOwner`).
    pub owner: Option<ObjectRef>,
    /// `m_pNextMap`: `Evaluate(x) = NextMap(ThisMap(x))`.
    pub next_map: Option<Box<Volume>>,
    /// `m_lNextOwnerFlag`: `0` the next map is shared (a copy of this volume keeps
    /// it as is), `1` / `2` it is owned (a copy copies it with its virtual `Copy`).
    pub next_owner_flag: u64,
    /// `m_pOrientMap`: parameter space to in-space (`None` = identity).
    pub orient_map: Option<Transform>,
    /// `m_pInvOrientMap`: in-space back to parameter space.
    pub inv_orient_map: Option<Transform>,
}

impl Volume {
    /// A simple, unoriented volume of `kind` (`SmVolume(const SmContext*)`, the base
    /// part of every derived constructor).
    #[must_use]
    pub const fn new(kind: VolumeKind) -> Self {
        Self {
            kind,
            owner: None,
            next_map: None,
            next_owner_flag: 0,
            orient_map: None,
            inv_orient_map: None,
        }
    }

    /// `kind` oriented by `orient` (the orient map set as `SetOrientMap` does, with
    /// [`Volume::refresh_inv_orient_map`]), without next maps.
    #[must_use]
    pub fn oriented(kind: VolumeKind, orient: Option<Transform>) -> Self {
        let mut v = Self::new(kind);
        if let Some(o) = orient {
            v.orient_map = Some(o);
            // an orient map is present: the refresh cannot fail
            let _ = v.refresh_inv_orient_map();
        }
        v
    }

    /// The copy constructor `SmVolume(const SmVolume&, SmBoolean)` with the derived
    /// part copied as well. With `simple_map_only` the next maps are omitted;
    /// otherwise an owned next map is copied with its virtual `Copy` (when that
    /// fails, as for a plain `SmVolume`, the copy has no next map: upstream ignores
    /// the status) and a shared one is kept.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from copying an unported kind.
    pub fn copy_from(source: &Self, simple_map_only: bool) -> Result<Self> {
        let next_map = match &source.next_map {
            // when asked omit any NextMap making the copy a 'simple' map
            _ if simple_map_only => None,
            // copy an independently owned NextMap keeping the copy a 'compound' map
            Some(next) if source.next_owner_flag >= 1 => ignored(next.copy(false))?.map(Box::new),
            shared => shared.clone(),
        };
        Ok(Self {
            kind: match &source.kind {
                // the derived copy constructor fixes the knot vectors up again
                VolumeKind::BSpline(b) => VolumeKind::BSpline(b.copy()),
                k => k.clone(),
            },
            owner: source.owner,
            next_map,
            next_owner_flag: source.next_owner_flag,
            orient_map: source.orient_map,
            inv_orient_map: source.inv_orient_map,
        })
    }

    /// The virtual `Copy`: the derived class's copy constructor.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a plain `SmVolume` (the base `Copy`);
    /// [`SolidError::Unported`] for the unported kinds.
    pub fn copy(&self, simple_map_only: bool) -> Result<Self> {
        match &self.kind {
            VolumeKind::Base => Err(SolidError::surface(
                "surface::volume::p1::Volume::copy",
                SurfaceFailure::PlainVolume,
            )),
            VolumeKind::Transform(_)
            | VolumeKind::BSpline(_)
            | VolumeKind::Bend(_)
            | VolumeKind::Twist(_)
            | VolumeKind::Unbend(_) => Self::copy_from(self, simple_map_only),
        }
    }

    // ---- simple access --------------------------------------------------------------

    /// The concrete class and its data.
    #[must_use]
    pub const fn kind(&self) -> &VolumeKind {
        &self.kind
    }

    /// The next map of the compound map (`GetNextMap`).
    #[must_use]
    pub fn next_map(&self) -> Option<&Self> {
        self.next_map.as_deref()
    }

    /// The last map of the next-map chain, `None` without a next map
    /// (`GetLastMap`).
    #[must_use]
    pub fn last_map(&self) -> Option<&Self> {
        let mut map = self.next_map.as_deref()?;
        while let Some(next) = map.next_map.as_deref() {
            map = next;
        }
        Some(map)
    }

    /// Mutable [`Volume::last_map`] (a loop over the chain, no recursion).
    pub fn last_map_mut(&mut self) -> Option<&mut Self> {
        let mut map = self.next_map.as_deref_mut()?;
        while map.next_map.is_some() {
            map = map.next_map.as_deref_mut()?;
        }
        Some(map)
    }

    /// The orient map (`GetOrientMap`).
    #[must_use]
    pub const fn orient_map(&self) -> Option<&Transform> {
        self.orient_map.as_ref()
    }

    /// The inverse orient map (`GetInvOrientMap`).
    #[must_use]
    pub const fn inv_orient_map(&self) -> Option<&Transform> {
        self.inv_orient_map.as_ref()
    }

    /// The owner (`m_pOwner`).
    #[must_use]
    pub const fn owner(&self) -> Option<ObjectRef> {
        self.owner
    }

    /// Sets the owner and returns the previous one (`SetOwner`).
    pub const fn set_owner(&mut self, owner: Option<ObjectRef>) -> Option<ObjectRef> {
        let previous = self.owner;
        self.owner = owner;
        previous
    }

    /// The in-space orient origin (`GetOrientOrigin`): the orient map's
    /// displacement, else the origin.
    #[must_use]
    pub fn orient_origin(&self) -> Vec3 {
        self.orient_map
            .as_ref()
            .map_or(Vec3::new(0.0, 0.0, 0.0), Transform::to_disp)
    }

    /// The in-space orient x axis (`GetOrientXAxis`), else `(1, 0, 0)`.
    #[must_use]
    pub fn orient_x_axis(&self) -> Vec3 {
        self.orient_map
            .as_ref()
            .map_or(Vec3::new(1.0, 0.0, 0.0), Transform::to_x_axis)
    }

    /// The in-space orient y axis (`GetOrientYAxis`), else `(0, 1, 0)`.
    #[must_use]
    pub fn orient_y_axis(&self) -> Vec3 {
        self.orient_map
            .as_ref()
            .map_or(Vec3::new(0.0, 1.0, 0.0), Transform::to_y_axis)
    }

    /// The in-space orient z axis (`GetOrientZAxis`), else `(0, 0, 1)`.
    #[must_use]
    pub fn orient_z_axis(&self) -> Vec3 {
        self.orient_map
            .as_ref()
            .map_or(Vec3::new(0.0, 0.0, 1.0), Transform::to_z_axis)
    }

    // ---- type -----------------------------------------------------------------------

    /// The class type code (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        match self.kind {
            VolumeKind::Base => VOLUME_TYPE,
            VolumeKind::Transform(_) => TRANSFORM_TYPE,
            VolumeKind::BSpline(_) => B_SPLINE_VOLUME_TYPE,
            VolumeKind::Bend(_) => BEND_VOLUME_TYPE,
            VolumeKind::Unbend(_) => UNBEND_VOLUME_TYPE,
            VolumeKind::Twist(_) => TWIST_VOLUME_TYPE,
        }
    }

    /// The type code's name (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        match self.kind {
            VolumeKind::Base => "SmVolume_TYPE",
            VolumeKind::Transform(_) => "SmTransform_TYPE",
            VolumeKind::BSpline(_) => "SmBSplineVolume_TYPE",
            VolumeKind::Bend(_) => "SmBendVolume_TYPE",
            VolumeKind::Unbend(_) => "SmUnbendVolume_TYPE",
            VolumeKind::Twist(_) => "SmTwistVolume_TYPE",
        }
    }

    /// The class name (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        match self.kind {
            VolumeKind::Base => "SmVolume",
            VolumeKind::Transform(_) => "SmTransform",
            VolumeKind::BSpline(_) => "SmBSplineVolume",
            VolumeKind::Bend(_) => "SmBendVolume",
            VolumeKind::Unbend(_) => "SmUnbendVolume",
            VolumeKind::Twist(_) => "SmTwistVolume",
        }
    }

    /// True when this volume is a `t` (`IsKindOf`): its own class or a base class.
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        t == self.type_code() || is_kind_of(t)
    }

    // ---- equality -------------------------------------------------------------------

    /// `operator==` (virtual): the base comparison (same class, equal next maps,
    /// equal orient maps) and, for a transform, the matrices within `SM_IS_ZERO`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for the unported kinds' comparisons.
    pub fn approx_eq(&self, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }
        match &self.kind {
            VolumeKind::Base => self.base_eq(other),
            VolumeKind::Transform(t) => {
                // first check the base
                if !self.base_eq(other)? {
                    return Ok(false);
                }
                // check equivalence of these objects
                Ok(match &other.kind {
                    VolumeKind::Transform(o) => t.approx_eq(o),
                    _ => false,
                })
            }
            VolumeKind::BSpline(b) => {
                // first check the base
                if !self.base_eq(other)? {
                    return Ok(false);
                }
                // distinct volumes never share their NURBS records
                Ok(match &other.kind {
                    VolumeKind::BSpline(o) => b.approx_eq(o),
                    _ => false,
                })
            }
            VolumeKind::Twist(t) => {
                // low work - different types are not equal
                let VolumeKind::Twist(o) = &other.kind else {
                    return Ok(false);
                };
                // first check the base, then the members
                Ok(self.base_eq(other)? && t.members_eq(o))
            }
            VolumeKind::Unbend(u) => {
                // low work - different types are not equal
                let VolumeKind::Unbend(o) = &other.kind else {
                    return Ok(false);
                };
                // first check the base, then the members
                Ok(self.base_eq(other)? && u.members_eq(o))
            }
            VolumeKind::Bend(b) => {
                // low work - different types are not equal
                let VolumeKind::Bend(o) = &other.kind else {
                    return Ok(false);
                };
                // first check the base, then the members
                Ok(self.base_eq(other)? && b.members_eq(o))
            }
        }
    }

    /// `SmVolume::operator==`: same class, same next maps and same orient maps.
    fn base_eq(&self, other: &Self) -> Result<bool> {
        // same derived types
        if self.type_code() != other.type_code() {
            return Ok(false);
        }
        // and same next maps
        let same_next = match (&self.next_map, &other.next_map) {
            (None, None) => true,
            (Some(a), Some(b)) => a.approx_eq(b)?,
            _ => false,
        };
        if !same_next {
            return Ok(false);
        }
        // and same orient maps (simple transforms: the base test holds)
        Ok(match (&self.orient_map, &other.orient_map) {
            (None, None) => true,
            (Some(a), Some(b)) => a.approx_eq(b),
            _ => false,
        })
    }

    /// Rebuilds the inverse orient map from the orient map (`RefreshInvOrientMap`);
    /// a singular orient map's inverse is a plain copy (`InvertSimple` fails and is
    /// ignored).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] without an orient map (upstream then calls
    /// `MakeMapSimple` through a null pointer).
    pub fn refresh_inv_orient_map(&mut self) -> Result<()> {
        // clear existing InvOrientMap
        self.inv_orient_map = None;
        let Some(orient) = self.orient_map else {
            return Err(SolidError::invalid_input(
                "surface::volume::p1::Volume::refresh_inv_orient_map",
                "no orient map (upstream dereferences a null pointer)",
            ));
        };
        // Copy m_pOrientMap into m_pInvOrientMap and invert it
        let mut inv = orient;
        let _ = inv.invert_simple();
        self.inv_orient_map = Some(inv);
        // both maps are simple, unoriented transforms already
        Ok(())
    }

    /// Drops the next map and the orient maps (`MakeMapSimple`).
    pub fn make_map_simple(&mut self) {
        self.next_map = None;
        self.orient_map = None;
        self.inv_orient_map = None;
    }

    /// True when this map or any compounded map is bounded (`IsBounded`).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from an unported kind.
    pub fn is_bounded(&self) -> Result<bool> {
        Ok(self.is_bounded_simple()?
            || match &self.next_map {
                Some(next) => next.is_bounded()?,
                None => false,
            })
    }

    // ---- domains --------------------------------------------------------------------

    /// The parameter domain of the simple map (`GetNaturalParamDomain`, virtual).
    /// The base class reports an error and returns the zero box.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for the unported kinds.
    pub fn natural_param_domain(&self) -> Result<Extent3d> {
        match &self.kind {
            VolumeKind::Base => {
                let zero = Vec3::new(0.0, 0.0, 0.0);
                Ok(Extent3d::from_points(zero, zero))
            }
            VolumeKind::Transform(t) => Ok(t.natural_param_domain()),
            VolumeKind::BSpline(b) => Ok(b.natural_param_domain()),
            VolumeKind::Twist(t) => Ok(t.natural_param_domain()),
            VolumeKind::Unbend(u) => Ok(u.natural_param_domain()),
            VolumeKind::Bend(b) => Ok(b.natural_param_domain()),
        }
    }

    /// Whether the in-space point `in_point` maps through the inverse orient map
    /// into the parameter domain (`IsPointInInSpaceDomain`), and that parameter
    /// point. `with_compounding` is unused upstream.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from an unported kind.
    pub fn is_point_in_in_space_domain(
        &self,
        in_point: Point3,
        with_compounding: bool,
    ) -> Result<(bool, Point3)> {
        let _ = with_compounding;
        // everything can map through the OrientMap
        let param_point = match &self.inv_orient_map {
            Some(inv) => ignored(transform_point(inv, in_point))?.unwrap_or(Vec3::UNDEF),
            None => in_point,
        };
        // pass the check along
        let is_in = self.is_point_in_param_domain_simple(param_point)?;
        Ok((is_in, param_point))
    }

    // ---- compound evaluation --------------------------------------------------------

    /// Out-space position and partial derivatives `0..=n` (`n <= 3`) of the
    /// parameter point, `D[u][v][w]` (`Evaluate`, virtual):
    /// `NextMap(Orient(EvaluateSimple(p)))`, chained with the chain rule.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `n > 3`; the simple maps' failures; [`SolidError::Unported`]
    /// from an unported kind.
    pub fn evaluate(&self, param_point: Point3, n: usize, opts: &EvalOptions) -> Result<Vec<Vec3>> {
        match &self.kind {
            VolumeKind::Twist(t) => return t.evaluate(self, param_point, n, opts),
            VolumeKind::Unbend(u) => return u.evaluate(self, param_point, n, opts),
            VolumeKind::Bend(b) => return b.evaluate(self, param_point, n, opts),
            _ => {}
        }
        // check input - number of supported derivatives is exceeded
        if n > MAX_DERIV {
            return Err(SolidError::surface(
                OP_EVAL,
                SurfaceFailure::DerivativeOrderTooHigh { max: MAX_DERIV },
            ));
        }
        let next_map = if opts.with_compounding {
            self.next_map.as_deref()
        } else {
            None
        };

        // Map InSpace point to 1st OutSpace evaluations
        let first = if let Some(orient) = &self.orient_map {
            // Map ParamPoint to ProjSpace
            let simple = self.evaluate_simple(param_point, n, opts)?;
            // Map ProjPoint to 1st OutSpace
            let oriented = orient.evaluate_simple(at(&simple, 0, OP_EVAL)?, n)?;
            // concatenate with the chain rule the individual evaluates
            concat_evals(n, &simple, &oriented)?
        } else {
            // no Orient map, InSpace == ParamSpace and ProjSpace == 1stOutSpace
            self.evaluate_simple(param_point, n, opts)?
        };

        // Map OutSpace Point through concatenated NextMaps
        match next_map {
            Some(next) => {
                let next_derivs = next.map(at(&first, 0, OP_EVAL)?, n, opts)?;
                // compound the evaluations with the chain rule
                concat_evals(n, &first, &next_derivs)
            }
            None => Ok(first),
        }
    }

    /// Out-space position and partial derivatives `0..=n` (`n <= 3`) of the
    /// in-space point (`Map`):
    /// `NextMap(Orient(EvaluateSimple(InvOrient(p))))`, chained with the chain rule.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `n > 3`; the simple maps' failures; [`SolidError::InvalidInput`]
    /// for an orient map without its inverse; [`SolidError::Unported`] from an
    /// unported kind.
    pub fn map(&self, in_point: Point3, n: usize, opts: &EvalOptions) -> Result<Vec<Vec3>> {
        // check input - number of supported derivatives is exceeded
        if n > MAX_DERIV {
            return Err(SolidError::surface(
                OP_MAP,
                SurfaceFailure::DerivativeOrderTooHigh { max: MAX_DERIV },
            ));
        }
        let next_map = if opts.with_compounding {
            self.next_map.as_deref()
        } else {
            None
        };
        // Map InSpace point to 1st OutSpace evaluations
        let first = if let Some(orient) = &self.orient_map {
            let inv = self
                .inv_orient_map
                .as_ref()
                .ok_or(SolidError::invalid_input(
                    OP_MAP,
                    "orient map without its inverse",
                ))?;
            // map crInSpacePoint to ParamSpace
            let inv_oriented = inv.evaluate_simple(in_point, n)?;
            // Map ParamPoint to ProjSpace
            let simple = self.evaluate_simple(at(&inv_oriented, 0, OP_MAP)?, n, opts)?;
            // Map ProjPoint to 1st OutSpace
            let oriented = orient.evaluate_simple(at(&simple, 0, OP_MAP)?, n)?;
            // concatenate with the chain rule the individual evaluates
            let mid1 = concat_evals(n, &inv_oriented, &simple)?;
            concat_evals(n, &mid1, &oriented)?
        } else {
            // no Orient map, InSpace == ParamSpace and ProjSpace == 1stOutSpace
            self.evaluate_simple(in_point, n, opts)?
        };

        // Map OutSpace Point through concatenated NextMaps
        match next_map {
            Some(next) => {
                let next_derivs = next.map(at(&first, 0, OP_MAP)?, n, opts)?;
                // compound the evaluations with the chain rule
                concat_evals(n, &first, &next_derivs)
            }
            None => Ok(first),
        }
    }

    /// The out-space image of the in-space point (`MapPoint`).
    ///
    /// # Errors
    ///
    /// Those of [`Volume::map`].
    pub fn map_point(&self, in_point: Point3, with_compounding: bool) -> Result<Point3> {
        let opts = EvalOptions {
            with_compounding,
            ..EvalOptions::default()
        };
        at(&self.map(in_point, 0, &opts)?, 0, OP_MAP)
    }

    /// In-space position and partial derivatives `0..=n` of the parameter point
    /// (`Orient`): the orient map's simple evaluation, else the identity
    /// (`n <= GW_MAX_DERIV`). Upstream ignores a failure of the orient map, which
    /// leaves the caller's array: [`Vec3::UNDEF`] here.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `n > GW_MAX_DERIV` without an orient map (and
    /// for an array too large to hand back).
    pub fn orient(
        &self,
        param_point: Point3,
        n: usize,
        from_left: [bool; 3],
        non_zero_tangents: bool,
        do_zero_sampling: bool,
    ) -> Result<Vec<Vec3>> {
        // the transform's simple evaluation has no use for these
        let _ = (from_left, non_zero_tangents, do_zero_sampling);
        if let Some(orient) = &self.orient_map {
            // return OrientMap's simple evaluation (status ignored)
            return match orient.evaluate_simple(param_point, n) {
                Ok(d) => Ok(d),
                Err(e) if e.is_unported_or_cancelled() => Err(e),
                Err(_) => {
                    let size = eval_size(n, OP_ORIENT)?;
                    if size > MAX_UNDEF_ARRAY {
                        return Err(SolidError::invalid_input(
                            OP_ORIENT,
                            "derivative order too large",
                        ));
                    }
                    Ok(vec![Vec3::UNDEF; size])
                }
            };
        }
        // without OrientMap, ParamSpace == InSpace, evaluate unity mapping
        if n > GW_MAX_DERIV {
            return Err(SolidError::invalid_input(
                OP_ORIENT,
                "highest derivative exceeds GW_MAX_DERIV",
            ));
        }
        let n1 = n + 1;
        let sv = |u: usize, v: usize, w: usize| (u * n1 + v) * n1 + w;
        // init output array: position, all higher derivatives zero
        let mut d = vec![Vec3::new(0.0, 0.0, 0.0); n1 * n1 * n1];
        if let Some(p) = d.get_mut(0) {
            *p = param_point;
        }
        // 1st derivs are unit axis vectors
        if n >= 1 {
            for (idx, axis) in [
                (sv(1, 0, 0), Vec3::new(1.0, 0.0, 0.0)),
                (sv(0, 1, 0), Vec3::new(0.0, 1.0, 0.0)),
                (sv(0, 0, 1), Vec3::new(0.0, 0.0, 1.0)),
            ] {
                if let Some(slot) = d.get_mut(idx) {
                    *slot = axis;
                }
            }
        }
        Ok(d)
    }

    /// The in-space image of the parameter point (`OrientPoint`).
    ///
    /// # Errors
    ///
    /// The orient map's evaluation failure.
    pub fn orient_point(&self, param_point: Point3) -> Result<Point3> {
        match &self.orient_map {
            // return OrientMap's simple evaluation
            Some(orient) => transform_point(orient, param_point),
            // return Unity mapping
            None => Ok(param_point),
        }
    }

    /// The in-space first directional derivative along `param_dir` (unitized)
    /// (`OrientVector`).
    ///
    /// # Errors
    ///
    /// Those of [`Volume::orient_directional_derivs`].
    pub fn orient_vector(
        &self,
        param_point: Point3,
        param_dir: Vec3,
        from_left: [bool; 3],
    ) -> Result<Vec3> {
        let d = self.orient_directional_derivs(param_point, param_dir, 1, from_left)?;
        at(&d, 1, OP_ORIENT)
    }

    /// In-space position and directional derivatives `1..=n` (`n <= 3`) along
    /// `param_dir` (unitized; a zero direction becomes `(0, 0, 1)`)
    /// (`OrientDirectionalDerivs`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `n > 3`; those of [`Volume::orient`].
    pub fn orient_directional_derivs(
        &self,
        param_point: Point3,
        param_dir: Vec3,
        n: usize,
        from_left: [bool; 3],
    ) -> Result<Vec<Vec3>> {
        // check state
        if n > MAX_DERIV {
            return Err(SolidError::surface(
                "surface::volume::p1::Volume::orient_directional_derivs",
                SurfaceFailure::DerivativeOrderTooHigh { max: MAX_DERIV },
            ));
        }
        // make the evaluation: exact tangent values, zero sampling
        let derivs = self.orient(param_point, n, from_left, false, true)?;
        // pass the call along
        vol_directional_derivs(param_dir, n, &derivs)
    }

    // ---- simple maps ----------------------------------------------------------------

    /// Projection-space position and partial derivatives `0..=n` of the parameter
    /// point, without orientation or compounding (`EvaluateSimple`, virtual).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a plain `SmVolume`; the transform's failure for `n` above
    /// `GW_MAX_DERIV`; [`SolidError::Unported`] for the unported kinds.
    pub fn evaluate_simple(
        &self,
        param_point: Point3,
        n: usize,
        opts: &EvalOptions,
    ) -> Result<Vec<Vec3>> {
        match &self.kind {
            VolumeKind::Base => Err(SolidError::surface(
                "surface::volume::p1::Volume::evaluate_simple",
                SurfaceFailure::PlainVolume,
            )),
            VolumeKind::Transform(t) => t.evaluate_simple(param_point, n),
            VolumeKind::BSpline(b) => b.evaluate_simple(param_point, n, opts),
            VolumeKind::Twist(t) => t.evaluate_simple(param_point, n),
            VolumeKind::Unbend(u) => u.evaluate_simple(param_point, n),
            VolumeKind::Bend(b) => b.evaluate_simple(param_point, n),
        }
    }

    /// The projection-space position of the parameter point
    /// (`EvaluatePointSimple`).
    ///
    /// # Errors
    ///
    /// Those of [`Volume::evaluate_simple`].
    pub fn evaluate_point_simple(&self, param_point: Point3) -> Result<Point3> {
        let d = self.evaluate_simple(param_point, 0, &EvalOptions::default())?;
        at(&d, 0, OP)
    }

    /// Projection-space position and first partials `[P, Du, Dv, Dw]` of the
    /// parameter point (`Evaluate1stDerivativesSimple`).
    ///
    /// # Errors
    ///
    /// Those of [`Volume::evaluate_simple`].
    pub fn evaluate_1st_derivatives_simple(
        &self,
        param_point: Point3,
        from_left: [bool; 3],
        non_zero_tangents: bool,
    ) -> Result<[Vec3; 4]> {
        let opts = EvalOptions {
            from_left,
            non_zero_tangents,
            ..EvalOptions::default()
        };
        // sMat[2][2][2]
        let m = self.evaluate_simple(param_point, 1, &opts)?;
        Ok([
            at(&m, 0, OP)?,
            at(&m, 4, OP)?,
            at(&m, 2, OP)?,
            at(&m, 1, OP)?,
        ])
    }

    /// Parameter-space start points for inverting the projection-space point
    /// (`InvEvaluateGuessPointSimple`, virtual).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a plain `SmVolume` and a singular transform;
    /// [`SolidError::Unported`] for the unported kinds.
    pub fn inv_evaluate_guess_point_simple(&self, proj_point: Point3) -> Result<Vec<Point3>> {
        match &self.kind {
            VolumeKind::Base => Err(SolidError::surface(
                "surface::volume::p1::Volume::inv_evaluate_guess_point_simple",
                SurfaceFailure::PlainVolume,
            )),
            VolumeKind::Transform(t) => t.inv_evaluate_guess_point_simple(proj_point),
            VolumeKind::BSpline(b) => b.inv_evaluate_guess_point_simple(proj_point),
            VolumeKind::Twist(t) => Ok(t.inv_evaluate_guess_point_simple(proj_point)),
            VolumeKind::Unbend(u) => Ok(u.inv_evaluate_guess_point_simple(proj_point)),
            VolumeKind::Bend(b) => match b.inv_evaluate_guess_point_simple(proj_point) {
                (points, true) => Ok(points),
                // the guesses written with SM_ERR are dropped (callers propagate it)
                (_, false) => Err(SolidError::surface(
                    "surface::bend_volume::BendVolume::inv_evaluate_guess_point_simple",
                    SurfaceFailure::PointInBendSingularity,
                )),
            },
        }
    }

    /// Whether the simple map's parameter space is bounded (`IsBoundedSimple`,
    /// virtual; `false` for the base class and transforms).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for the unported kinds.
    pub fn is_bounded_simple(&self) -> Result<bool> {
        match &self.kind {
            VolumeKind::Base => Ok(false),
            VolumeKind::Transform(t) => Ok(t.is_bounded_simple()),
            VolumeKind::BSpline(b) => Ok(b.is_bounded_simple()),
            VolumeKind::Twist(t) => Ok(t.is_bounded_simple()),
            VolumeKind::Unbend(u) => Ok(u.is_bounded_simple()),
            VolumeKind::Bend(b) => Ok(b.is_bounded_simple()),
        }
    }

    /// Whether the parameter point is in the natural domain (always, unbounded)
    /// (`IsPointInParamDomainSimple`, virtual).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for the unported kinds.
    pub fn is_point_in_param_domain_simple(&self, param_point: Point3) -> Result<bool> {
        match &self.kind {
            VolumeKind::Twist(t) => Ok(t.is_point_in_param_domain_simple()),
            VolumeKind::Unbend(u) => Ok(u.is_point_in_param_domain_simple()),
            VolumeKind::Bend(b) => Ok(b.is_point_in_param_domain_simple(param_point)),
            _ => {
                if self.is_bounded_simple()? {
                    return Ok(self
                        .natural_param_domain()?
                        .contains_point(param_point, 0.0));
                }
                Ok(true)
            }
        }
    }

    /// Whether the parameter segment is in the natural domain
    /// (`IsLineInParamDomainSimple`, virtual): always for an unbounded domain; a
    /// bounded rectilinear domain needs both endpoints inside, which for a box (a
    /// convex set) is exactly the whole segment inside (WR-3: upstream's
    /// `ContainsLineSeg3d` accepts either end).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for the unported kinds.
    pub fn is_line_in_param_domain_simple(&self, start: Point3, end: Point3) -> Result<bool> {
        match &self.kind {
            VolumeKind::Twist(t) => Ok(t.is_line_in_param_domain_simple()),
            VolumeKind::Unbend(u) => Ok(u.is_line_in_param_domain_simple(start, end)),
            VolumeKind::Bend(b) => Ok(b.is_line_in_param_domain_simple(start, end)),
            _ => {
                if self.is_bounded_simple()? {
                    let domain = self.natural_param_domain()?;
                    return Ok(domain.contains_point(start, 0.0) && domain.contains_point(end, 0.0));
                }
                Ok(true)
            }
        }
    }

    /// Trims `param_box` to the natural parameter domain into `trim_box`
    /// (`TrimParamBoundingBoxSimple`, virtual): the overlap when the compound map
    /// is bounded (left unchanged when they are disjoint), else a copy.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for the unported kinds.
    pub fn trim_param_bounding_box_simple(
        &self,
        param_box: &Extent3d,
        trim_box: &mut Extent3d,
    ) -> Result<()> {
        match &self.kind {
            VolumeKind::Unbend(u) => {
                *trim_box = u.trim_param_bounding_box_simple(param_box);
                Ok(())
            }
            VolumeKind::Bend(b) => b.trim_param_bounding_box_simple(param_box, trim_box),
            _ => {
                // for bounded Natural Param Domains
                if self.is_bounded()? {
                    let domain = self.natural_param_domain()?;
                    // TrimBox = XSect(ParamBox, NaturalDomainBox), status ignored
                    if let Ok(b) = param_box.intersect(&domain) {
                        *trim_box = b;
                    }
                } else {
                    // Unbounded Natural Param Domain - let TrimBox = ParamBox
                    *trim_box = *param_box;
                }
                Ok(())
            }
        }
    }
}

// ---- inverse point solving ----------------------------------------------------------

/// The Newton-Raphson equations of a projection-space point on a volume
/// (`SmFindPVIntersectENFO`): `F = EvaluateSimple(u, v, w) - P`, Jacobian columns
/// the first partials `Du`, `Dv`, `Dw`.
#[derive(Debug, Clone, Copy)]
pub struct FindPvIntersect<'a> {
    /// `m_crProjSpacePoint`: the target point.
    proj_space_point: Point3,
    /// `m_crVolume`: the volume searched.
    volume: &'a Volume,
    /// `m_dSquaredTolerance`: the squared convergence gap (scaled).
    squared_tolerance: f64,
}

impl<'a> FindPvIntersect<'a> {
    /// The equations for `proj_space_point` on `volume` (the constructor).
    #[must_use]
    pub const fn new(proj_space_point: Point3, volume: &'a Volume, squared_tolerance: f64) -> Self {
        Self {
            proj_space_point,
            volume,
            squared_tolerance,
        }
    }
}

impl EvalNFunctions for FindPvIntersect<'_> {
    /// `Evaluate`: the gap and the Jacobian at `x = [u v w]`; `true` once the gap
    /// is below the tolerance scaled by `1 + max(|P|, |V|)`.
    ///
    /// Errors: `SM_ERR` when a first partial is (nearly) zero; the volume's
    /// evaluation failure; `InvalidInput` for `x` or `f` shorter than 3.
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let short =
            || SolidError::invalid_input(OP_PV, "parameter or function array shorter than 3");
        let (Some(&u), Some(&v), Some(&w)) = (x.first(), x.get(1), x.get(2)) else {
            return Err(short());
        };
        if f.len() < 3 {
            return Err(short());
        }

        // get Volume evaluations
        let param_space_point = Vec3::new(u, v, w);
        let [proj_space_point, du, dv, dw] =
            self.volume
                .evaluate_1st_derivatives_simple(param_space_point, [true; 3], true)?;

        // failure - zero length volume tangents
        if du.length_squared() < EFF_ZERO_SQ
            || dv.length_squared() < EFF_ZERO_SQ
            || dw.length_squared() < EFF_ZERO_SQ
        {
            return Err(SolidError::surface(
                OP_PV,
                SurfaceFailure::ZeroVolumeTangent {
                    length_squared: du
                        .length_squared()
                        .min(dv.length_squared())
                        .min(dw.length_squared()),
                },
            ));
        }

        // get gap vector
        let gap = proj_space_point - self.proj_space_point;
        let gap_length_squared = gap.length_squared();

        if let Some(jac) = jacobian {
            jac.set_at(0, 0, du.x)?;
            jac.set_at(0, 1, dv.x)?;
            jac.set_at(0, 2, dw.x)?;

            jac.set_at(1, 0, du.y)?;
            jac.set_at(1, 1, dv.y)?;
            jac.set_at(1, 2, dw.y)?;

            jac.set_at(2, 0, du.z)?;
            jac.set_at(2, 1, dv.z)?;
            jac.set_at(2, 2, dw.z)?;
        }

        // Compute function values
        for (slot, value) in f.iter_mut().zip([gap.x, gap.y, gap.z]) {
            *slot = value;
        }

        // convergence criteria
        let s_point_max = proj_space_point.max_dimension();
        let cr_point_max = self.proj_space_point.max_dimension();
        let scale = 1.0 + max2(s_point_max, cr_point_max);
        Ok(gap_length_squared < self.squared_tolerance * scale * scale)
    }
}
