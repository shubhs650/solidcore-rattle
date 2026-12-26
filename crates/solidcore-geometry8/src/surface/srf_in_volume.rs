// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Surfaces in volumes: a surface mapped through a (compound) volume, from the
//! volume's parameter space or in-space to its final out-space (the generated
//! surface `SmSrfInVolume`).
//!
//!
//! Upstream: `source/SMLib/src/SmSrfInVolume.cpp`, `source/SMLib/inc/SmSrfInVolume.h`.
//!
//! | Rust                                           | Upstream                                          |
//! |------------------------------------------------|---------------------------------------------------|
//! | [`SrfInVolume`]                                | `SmSrfInVolume`                                   |
//! | [`SrfInVolume::new`]                           | `SmSrfInVolume(SmSurface&, SmBoolean, SmVolume&, ULONG, ULONG, const SmContext*)` |
//! | [`SrfInVolume::copy`], `Clone`                 | copy constructor, `Copy`                          |
//! | `Drop` (implicit)                              | `~SmSrfInVolume`                                  |
//! | [`SrfInVolume::approx_eq`]                     | `operator==`                                      |
//! | [`SrfInVolume::TYPE`], [`SrfInVolume::type_code`], [`SrfInVolume::type_string`], [`SrfInVolume::class_string`] | `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`SrfInVolume::is_kind_of`]                    | `IsKindOf`                                        |
//! | [`SrfInVolume::surface`], [`SrfInVolume::volume`], [`SrfInVolume::in_param_space`] | `GetSurface`, `GetVolume`, `GetInParamSpace` |
//! | [`SrfInVolume::natural_uv_domain`], [`SrfInVolume::step_uv_domain`], [`SrfInVolume::max_analytic_domain`] | `GetNaturalUVDomain`, `GetSTEPUVDomain`, `GetMaxAnalyticDomain` |
//! | [`SrfInVolume::degree`]                        | `GetDegree`                                       |
//! | [`SrfInVolume::convert_uv_from_step_to_nurbs`], [`SrfInVolume::convert_uv_from_nurbs_to_step`] | `ConvertUVFromSTEPToNURBS`, `ConvertUVFromNURBSToSTEP` |
//! | [`SrfInVolume::owns_surface`], [`SrfInVolume::owns_volume`] | `OwnsSurface`, `OwnsVolume`          |
//! | [`SrfInVolume::set_owner_flag`], [`SrfInVolume::make_owner`] | `SetOwnerFlag`, `MakeOwner`         |
//! | [`SrfInVolume::set_base_surface`], [`SrfInVolume::set_volume`] | `SetBaseSurface`, `SetVolume`     |
//! | [`SrfInVolume::knots`]                         | `GetKnots`                                        |
//! | [`SrfInVolume::evaluate`]                      | `Evaluate`                                        |
//! | [`SrfInVolume::evaluate_simple`]               | `EvaluateSimple`                                  |
//! | [`SrfInVolume::evaluate_point`]                | `EvaluatePoint`                                   |
//! | [`SrfInVolume::evaluate_normal`]               | `EvaluateNormal`                                  |
//! | [`SrfInVolume::step_inversion`]                | `STEPInversion`                                   |
//! | [`SrfInVolume::reverse`], [`SrfInVolume::swap_uv`], [`SrfInVolume::trim_with_domain`], [`SrfInVolume::transform`] | `Reverse`, `SwapUV`, `TrimWithDomain`, `Transform` |
//! | [`SrfInVolume::split_at`]                      | `SplitAt`                                         |
//! | [`SrfInVolume::create_mirror_surface`]         | `CreateMirrorSurface`                             |
//! | [`SrfInVolume::make_exact_b_spline_if_possible_with`] | `MakeExactBSplineIfPossible` |
//! | `make_exact_b_spline_out_surface_from_{in,param}_space` (private) | `SmVolume::MakeExactBSplineOutSurfaceFrom{In,Param}Space` |
//! | `make_exact_b_spline_1st_out_surface` (private) | `SmVolume`/`SmBSplineVolume`/`SmTransform::MakeExactBSpline1stOutSurface` |
//! | `transform_axis2_placement` (private) | `SmTransform::LoadAxis2Placement`, `IsUnitOrthonormal` |
//! | [`SrfInVolume::read_from_db`]                  | `ReadFromDB`                                      |
//! | [`SrfInVolume::write_to_db`]                   | `WriteToDB`                                       |
//!
//! Deviations:
//! - **Nesting.** `new`, `set_base_surface` and `set_volume` return `InvalidInput` when the surface or the volume would nest
//!   deeper than [`MAX_GEOMETRY_NESTING`]
//!   (32; upstream fixtures nest at most 3), which bounds the recursive dispatch,
//!   cloning and dropping of nested geometry (no limit upstream).
//! - Compound evaluation copies carry a depth counter checked by `Surface` against the same bound.
//! - **Volumes.** The volume is a [`Volume`] (unit `surface.volume_p1`).
//!   `InvEvaluatePoint`, `InvMapPoint` and `ReadFromDB` are wired to
//!   `surface.volume_p2`. `SmVolume::Mirror` is in no unit in `units.json`: co-ported
//!   here as [`Volume::mirror`] (with `MirrorSimple` of the base class, `SmTransform`
//!   and `SmBSplineVolume`). `MakeExactBSplineOutSurfaceFrom{Param,In}Space` are in no
//!   unit either (not `surface.volume_p2`): they are ported here with the
//!   `MakeExactBSpline1stOutSurface` of `SmVolume`, `SmBSplineVolume` (both `NULL`)
//!   and `SmTransform` (with `LoadAxis2Placement` / `IsUnitOrthonormal`), as
//!   [`SrfInVolume::make_exact_b_spline_if_possible_with`], which takes the kernel the
//!   surface copy and transform need. The bend, unbend and twist overrides (also in
//!   no unit) are ported beside their volumes
//!   ([`BendVolume::make_exact_b_spline_1st_out_surface`](crate::surface::bend_volume::BendVolume::make_exact_b_spline_1st_out_surface) and the unbend and twist
//!   counterparts). (There is no kernel-less variant: upstream's
//!   `MakeExactBSplineIfPossible` takes the context.) The compounding loops stop with
//!   `InvalidInput` past `MAX_GEOMETRY_NESTING` maps (upstream walks the whole chain);
//!   the result is a [`Surface`] (upstream an `SmBSplineSurface*` that may be a
//!   derived kind).
//! - **Ownership.** The base surface and the volume are held by value (the surface
//!   boxed: it is itself a [`Surface`]). Upstream either shares them with the caller
//!   or owns (and maybe copies) them, as the copy and owner flags say; here the copy
//!   flags only set the owner bits (the value moved in is already this object's
//!   copy) and the owner flag is kept as data: it decides
//!   [`SrfInVolume::owns_surface`], [`SrfInVolume::owns_volume`] and whether
//!   `Reverse`, `SwapUV` and `TrimWithDomain` are allowed, as upstream. `Clone` is the
//!   copy constructor: an owned base surface gets the ordinary copy constructor, which
//!   fixes near-coincident knots up, a borrowed one an exact copy (upstream shares it,
//!   so no copy fix-up ever reaches it), the volume is copied in either case (upstream
//!   also copies it for owner flag 1, whose result does not own it) and the owner flag
//!   is recomputed as upstream. The exact copy is infallible and does not re-check the
//!   nesting: the constructors, the setters and the database reader keep the graph
//!   within the bound it relies on. The owner links of the contained objects
//!   (`SetOwner(this)`), the notifications (`Notify`) and the `SmContext` arguments
//!   (they only choose where upstream allocates) are not modelled.
//! - **`Evaluate`.** Out-params become the matrix `D[u][v]` of the requested size.
//!   Upstream's flat arrays are reproduced index for index, including the stride
//!   quirks of the special cases (`bOnlyUpperHalf == FALSE`, unequal orders). The
//!   parameter is clamped into the base surface's domain. Orders above 3 overrun
//!   upstream's fixed arrays: the port returns [`SolidError::InvalidInput`].
//!   Entries upstream leaves unwritten are [`Vec3::UNDEF`] (the default constructor).
//!   `Evaluate(uv, 0, 0, .., bOnlyUpperHalf = FALSE)` also takes the two-derivative
//!   branch and writes `Duv` one slot past the single entry requested (the caller's
//!   array must be at least that long); the port skips that write and returns
//!   success with `D`, as upstream does.
//! - **Not in this unit.** `GetMemoryUsed`, `Draw`, `DrawUV`, `Dump` and `WriteToDB`
//!   are out of scope (no counterpart, as for `SmCrvInVolume`); `AssertValid` is ported
//!   with the other surface checks (`surface::surface::assert_valid`), with the volume
//!   checks it nests into ([`Volume::assert_valid`]).
//! - **`ReadFromDB`** always builds a new object (the "fill the surface passed in"
//!   branch and its `IsKindOf` check have no counterpart; `lType` and the context
//!   are unused). The nested surface read is depth-limited
//!   ([`DatabaseReader::enter_nested`]). A parameter-space flag whose extraction was
//!   skipped (the stream had already failed) leaves upstream's member uninitialised;
//!   the port returns [`SolidError::InvalidInput`].
pub(crate) use ::solidcore_geometry4::surface::srf_in_volume::*;
pub(crate) use ::solidcore_geometry5::surface::srf_in_volume::*;
pub(crate) use ::solidcore_geometry6::surface::srf_in_volume::*;
use crate::methods::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::determinate_4x4;
use crate::geom::object::NotifyOperation;
use crate::geom::tol::is_zero;
use crate::geom::transform::Transform;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{LocationType, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::{
    check_geometry_nesting, is_kind_of as surface_is_kind_of, NestedGeometry, Surface, SurfaceKind,
    B_SPLINE_SURFACE_TYPE, MAX_GEOMETRY_NESTING, SRF_IN_VOLUME_TYPE,
};
use crate::surface::volume::p1::{
    lift_first_derivative_srf, lift_second_derivative_srf, lift_third_derivative_srf,
};
use crate::surface::volume::{EvalOptions, Volume, VolumeKind};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};
use crate::topology::geometry_write::write_surface_at;

/// Methods of [`SrfInVolume`] that need more than its own crate has.
pub trait SrfInVolumeInGeometry8: Sized {
    fn new(
        k: &Kernel,
        surface: Surface,
        in_param_space: bool,
        volume: Volume,
        copy_flag: u64,
        owner_flag: u64,
    ) -> Result<Self>;
    fn copy(&self, k: &Kernel) -> Result<Self>;
    fn make_owner(&mut self, k: &Kernel) -> Result<()>;
    fn create_mirror_surface(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self>;
    fn knots(
        &self,
        param: SurfParamType,
        interval: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)>;
    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_simple(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        u_side: Side,
        v_side: Side,
        only_upper_half: bool,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
    fn evaluate_normal(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Vec3>;
    fn split_at(
        &self,
        k: &Kernel,
        param: f64,
        surf_param: SurfParamType,
    ) -> Result<(Self, Self)>;
}

impl SrfInVolumeInGeometry8 for SrfInVolume {
    /// A surface in `volume` (the constructor). `copy_flag` bit 1 (surface) and
    /// bit 2 (volume) ask for copies (by the virtual `Copy`), which this object then
    /// owns. `owner_flag` is the initial owner flag.
    ///
    /// # Errors
    ///
    /// The failure of copying the surface (upstream ignores the status and keeps the
    /// shared surface; the port propagates it only for [`SolidError::Unported`]),
    /// [`SolidError::Unported`] from copying an unported volume kind; `InvalidInput`
    /// when `surface` or `volume` nests deeper than
    /// [`MAX_GEOMETRY_NESTING`] - 1.
    fn new(
        k: &Kernel,
        surface: Surface,
        in_param_space: bool,
        volume: Volume,
        copy_flag: u64,
        owner_flag: u64,
    ) -> Result<Self> {
        check_geometry_nesting(NestedGeometry::Surface(&surface), 1, OP)?;
        check_geometry_nesting(NestedGeometry::Volume(&volume), 1, OP)?;
        let mut owner_flag = owner_flag;
        let mut surface = surface;
        let mut volume = volume;
        // When Surface is to be copied - copy it
        if copy_flag == 1 || copy_flag == 3 {
            if let Some(copy) = ignored(surface.copy(k))? {
                surface = copy;
            }
            owner_flag |= 1;
        }
        // when Volume is to be copied - copy it
        if copy_flag == 2 || copy_flag == 3 {
            volume = copy_volume(&volume)?;
            owner_flag |= 2;
        }
        Ok(Self {
            surface: Box::new(surface),
            in_param_space,
            volume,
            owner_flag,
        })
    }

    /// The copy constructor (`Copy`): copies both parts and sets the owner flag to
    /// 3, 1, 2 or 0 from what this object owns. A surface this object does not own is
    /// shared upstream, so here it is an exact copy that keeps its owner
    /// (`Surface::clone` would fix its knots up).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from copying an unported volume kind; those of
    /// [`Surface::clone_for_evaluation`] on a surface not owned (geometry nested too
    /// deeply).
    fn copy(&self, k: &Kernel) -> Result<Self> {
        let owns_surface = self.owns_surface();
        let owns_volume = self.owns_volume();
        let owner_flag = if owns_surface && owns_volume {
            3
        } else if owns_surface {
            1
        } else if owns_volume {
            2
        } else {
            0
        };
        // copy Volume when the target owns the Surface or the Volume
        let volume = if owns_surface || owns_volume {
            copy_volume(&self.volume)?
        } else {
            self.volume.clone()
        };
        // copy the Surface when the target owns it
        let surface = if owns_surface {
            ignored(self.surface.copy(k))?.unwrap_or_else(|| (*self.surface).clone())
        } else {
            // shared upstream: the same surface
            self.surface.clone_for_evaluation()?
        };
        Ok(Self {
            surface: Box::new(surface),
            in_param_space: self.in_param_space,
            volume,
            owner_flag,
        })
    }

    /// `MakeOwner`: ensures this surface owns its base surface and volume, copying
    /// any unowned one.
    ///
    /// # Errors
    ///
    /// Those of copying the base surface (`SM_ERR` for a kind without `Copy`) and the
    /// volume ([`SolidError::Unported`] for an unported kind).
    fn make_owner(&mut self, k: &Kernel) -> Result<()> {
        // copy and own unowned surfaces
        if !self.owns_surface() {
            *self.surface = self.surface.copy(k)?;
            self.owner_flag |= 1;
        }
        // copy and own unowned volumes
        if !self.owns_volume() {
            self.volume = self.volume.copy(false)?;
            self.owner_flag |= 2;
        }
        Ok(())
    }

    /// `CreateMirrorSurface`: a copy of this surface whose volume is mirrored about
    /// `mirror_plane`.
    ///
    /// # Errors
    ///
    /// Those of the copy and of [`Volume::mirror`].
    fn create_mirror_surface(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self> {
        // copy this surface
        let mut new_surface = self.copy(k)?;
        // mirror the the volume
        volume_mirror(&mut new_surface.volume, mirror_plane)?;
        Ok(new_surface)
    }

    /// `GetKnots`: the base surface's knots and multiplicities, optionally limited
    /// to `interval`.
    ///
    /// # Errors
    ///
    /// Those of the base surface's query.
    fn knots(
        &self,
        param: SurfParamType,
        interval: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)> {
        self.surface.knots(param, interval)
    }

    /// Position and derivatives at `uv` (`Evaluate`): `D[u][v]` is the derivative `u`
    /// times in `u` and `v` times in `v`, of the base surface evaluated (up to third
    /// derivatives) and lifted through the volume. Clamps `uv` to the base surface's
    /// domain. Unequal orders are supported when one of them is 0, and a full matrix
    /// (`only_upper_half == false`) for orders up to 1.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for an unsupported combination of orders; [`SolidError::InvalidInput`]
    /// for orders above 3 (upstream overruns its arrays); those of the base surface's
    /// evaluation and the volume's [`Volume::evaluate`] / [`Volume::map`].
    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        let EvaluateFlags {
            u_side,
            v_side,
            only_upper_half,
            non_zero_tangents,
        } = flags;
        let u_from_left = u_side == Side::Left;
        let (hu, hv) = (highest_u_deriv, highest_v_deriv);

        // check input
        // bOnlyUpperHalf == FALSE is supported for lHighestUDerv == 1 only
        // lHighestUDeriv != lHighestVDeriv is supported for cases lHighestUDeriv == 0 || lHighestVDeriv == 0.
        let supported = if hu == hv {
            only_upper_half || hu <= 1
        } else {
            hu == 0 || hv == 0
        };
        if !supported {
            return Err(SolidError::surface(
                OP_EVAL,
                SurfaceFailure::DerivativeCombinationUnsupported { u: hu, v: hv },
            ));
        }

        // limit the number of derivatives to 3
        let highest = hu.max(hv);
        if highest > MAX_DERIVS {
            return Err(SolidError::invalid_input(
                OP_EVAL,
                "derivative order above 3",
            ));
        }
        let n_eval = highest;
        let mut n_temp = n_eval;

        // when bOnlyUpperHalf == FALSE && lHighestDeriv == 1, to compute Duv compute all 2nd Derivatives
        if !only_upper_half && hu <= 1 && hu == hv {
            n_temp = 2;
        }

        // For indexing into the surface pt/deriv array and the volume pt/deriv array
        let stride = n_temp + 1;

        // Check for evaluating outside of BaseSurface domain: clamp the UV point
        let domain = self.surface.natural_uv_domain_with_nurb(k)?;
        let s_uv = if domain.contains_point(uv, 0.0) {
            uv
        } else {
            domain.clamp_point(uv)
        };

        // Surface eval
        let srf = self.surface.evaluate(
            k,
            s_uv,
            n_temp,
            n_temp,
            EvaluateFlags {
                u_side,
                v_side,
                only_upper_half: true,
                non_zero_tangents,
            },
        )?;
        let mut srf_derivs = vec![Vec3::UNDEF; stride * stride];
        for (i, row) in srf.iter().take(stride).enumerate() {
            for (j, d) in row.iter().take(stride).enumerate() {
                put(&mut srf_derivs, i * stride + j, *d)?;
            }
        }
        let su = |u: usize, v: usize| at(&srf_derivs, u * stride + v);

        // Volume eval
        //  gwc: something smarter needs to be worked out for the FromLeft values
        let tangent = at(&srf_derivs, n_eval + 1);
        let side = |c: f64| if c > 0.0 { u_from_left } else { !u_from_left };
        let opts = EvalOptions {
            from_left: [side(tangent.x), side(tangent.y), side(tangent.z)],
            non_zero_tangents,
            ..EvalOptions::default()
        };
        let vol = if self.in_param_space {
            self.volume.evaluate(su(0, 0), n_temp, &opts)?
        } else {
            self.volume.map(su(0, 0), n_temp, &opts)?
        };
        let sv = |u: usize, v: usize, w: usize| at(&vol, (u * stride + v) * stride + w);

        // set outputs: out[u * (hv + 1) + v], temp[u * (n + 1) + v]
        let ovs = hv + 1;
        let mut out = vec![Vec3::UNDEF; (hu + 1) * ovs];
        let mut temp = vec![Vec3::UNDEF; (1 + MAX_DERIVS) * (1 + MAX_DERIVS)];
        let vol1 = [sv(1, 0, 0), sv(0, 1, 0), sv(0, 0, 1)];
        let vol2 = [
            sv(2, 0, 0),
            sv(1, 1, 0),
            sv(1, 0, 1),
            sv(0, 2, 0),
            sv(0, 1, 1),
            sv(0, 0, 2),
        ];

        // Position
        put(&mut out, 0, sv(0, 0, 0))?;

        // 1st Derivs
        if n_eval >= 1 {
            // When managing the special cases of UpperHalf == FALSE or
            // lHighestUDeriv != lHighestVDeriv evals use temporary memory
            let [du, dv] = lift_first_derivative_srf([su(1, 0), su(0, 1)], vol1);
            let dest = if hu == hv { &mut out } else { &mut temp };
            put(dest, n_eval + 1, du)?;
            put(dest, 1, dv)?;
            if hu != hv {
                if hu > 0 {
                    put(&mut out, ovs, at(&temp, n_eval + 1))?;
                }
                if hv > 0 {
                    put(&mut out, 1, at(&temp, 1))?;
                }
            }
        }

        // 2nd Derivs
        if n_eval >= 2 || n_temp >= 2 {
            let [duu, duv, dvv] = lift_second_derivative_srf(
                [su(1, 0), su(0, 1)],
                [su(2, 0), su(1, 1), su(0, 2)],
                vol1,
                vol2,
            );
            let direct = n_eval == n_temp && hu == hv;
            let dest = if direct { &mut out } else { &mut temp };
            put(dest, 2 * stride, duu)?;
            put(dest, stride + 1, duv)?;
            put(dest, 2, dvv)?;

            // When managing the special cases move results from temporary memory to
            // output memory
            if n_eval != n_temp {
                // copy the final DUV derivative to the output (for (0, 0) with
                // bOnlyUpperHalf == FALSE the slot lies past the requested matrix:
                // upstream writes into the caller's oversized array, the port skips
                // the copy and still succeeds)
                if let Some(slot) = out.get_mut(ovs + 1) {
                    *slot = at(&temp, stride + 1);
                }
            } else if hu != hv {
                if hu > 1 {
                    put(&mut out, 2 * ovs, at(&temp, 2 * stride))?;
                }
                if hv > 1 {
                    put(&mut out, 2, at(&temp, 2))?;
                }
            }
        }

        // 3rd Derivs
        if n_eval >= 3 {
            let vol3 = [
                sv(3, 0, 0),
                sv(2, 1, 0),
                sv(2, 0, 1),
                sv(1, 2, 0),
                sv(1, 1, 1),
                sv(1, 0, 2),
                sv(0, 3, 0),
                sv(0, 2, 1),
                sv(0, 1, 2),
                sv(0, 0, 3),
            ];
            let [duuu, duuv, duvv, dvvv] = lift_third_derivative_srf(
                [su(1, 0), su(0, 1)],
                [su(2, 0), su(1, 1), su(0, 2)],
                [su(3, 0), su(2, 1), su(1, 2), su(0, 3)],
                vol1,
                vol2,
                vol3,
            );
            // when managing the special case of lHighestUDeriv != lHighestVDeriv is
            // when one or the other is 0.
            let dest = if hu == hv { &mut out } else { &mut temp };
            put(dest, 3 * stride, duuu)?;
            put(dest, 2 * stride + 1, duuv)?;
            put(dest, stride + 2, duvv)?;
            put(dest, 3, dvvv)?;
            if hu != hv {
                if hu > 2 {
                    put(&mut out, 3 * ovs, at(&temp, 3 * stride))?;
                }
                if hv > 2 {
                    put(&mut out, 3, at(&temp, 3))?;
                }
            }
        }

        // upstream fills the derivatives above MAX_DERIVS with zeros: none are asked
        Ok(out.chunks(ovs).map(<[Vec3]>::to_vec).collect())
    }

    /// `EvaluateSimple`: [`Self::evaluate`] without correcting zero-length first
    /// derivatives.
    ///
    /// # Errors
    ///
    /// Those of [`Self::evaluate`].
    fn evaluate_simple(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        u_side: Side,
        v_side: Side,
        only_upper_half: bool,
    ) -> Result<Vec<Vec<Vec3>>> {
        // pass the call along
        self.evaluate(
            k,
            uv,
            highest_u_deriv,
            highest_v_deriv,
            EvaluateFlags {
                u_side,
                v_side,
                only_upper_half,
                non_zero_tangents: false,
            },
        )
    }

    /// The point at `uv` (`EvaluatePoint`).
    ///
    /// # Errors
    ///
    /// Those of [`Self::evaluate`].
    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        // pass the call along
        let d = self.evaluate(
            k,
            uv,
            0,
            0,
            EvaluateFlags {
                only_upper_half: true,
                non_zero_tangents: false,
                ..EvaluateFlags::default()
            },
        )?;
        d.first()
            .and_then(|row| row.first())
            .copied()
            .ok_or_else(|| SolidError::invalid_input(OP, "empty evaluation"))
    }

    /// The unit normal at `uv` (`EvaluateNormal`): `Du x Dv`, unitized.
    ///
    /// # Errors
    ///
    /// Those of [`Self::evaluate`]; [`SolidError::InvalidInput`] for a zero-length
    /// normal (`Unitize`'s status).
    fn evaluate_normal(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Vec3> {
        // evaluate 1st derivs with nonZeroTangents
        let d = self.evaluate(
            k,
            uv,
            1,
            1,
            EvaluateFlags {
                u_side,
                v_side,
                only_upper_half: true,
                non_zero_tangents: true,
            },
        )?;
        let get = |u: usize, v: usize| {
            d.get(u)
                .and_then(|row| row.get(v))
                .copied()
                .ok_or_else(|| SolidError::invalid_input(OP_NORMAL, "short evaluation"))
        };

        // compute the normal = Du cross Dv
        let normal = get(1, 0)?.cross(get(0, 1)?);

        // normalize the output
        normal.unitize()
    }

    /// The two halves of the surface split at `param` in `surf_param`'s direction
    /// (`SplitAt`): each half is a new surface in (a copy of) the same volume.
    ///
    /// # Errors
    ///
    /// Those of the base surface's split.
    fn split_at(
        &self,
        k: &Kernel,
        param: f64,
        surf_param: SurfParamType,
    ) -> Result<(Self, Self)> {
        // split Base Surface
        let (left, right) = self.surface.split_at(k, param, surf_param)?;

        // build left and right split surfaces from the base surface splits
        let left = Self::new(k, left, self.in_param_space, self.volume.clone(), 2, 3)?;
        let right = Self::new(k, right, self.in_param_space, self.volume.clone(), 2, 3)?;
        Ok((left, right))
    }
}
