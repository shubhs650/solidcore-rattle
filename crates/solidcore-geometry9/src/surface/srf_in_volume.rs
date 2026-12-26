// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::srf_in_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::srf_in_volume::*;
pub(crate) use ::solidcore_geometry5::surface::srf_in_volume::*;
pub(crate) use ::solidcore_geometry6::surface::srf_in_volume::*;
pub(crate) use ::solidcore_geometry8::surface::srf_in_volume::*;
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

/// `MakeExactBSpline1stOutSurface(eInputSpace, rInputSurface, rpNewSurface)` of one map
/// (no compounding), from in-space when `in_space` (`SM_VS_IN_SPACE`), else from
/// parameter space: `None` when the map cannot produce an exact B-spline.
///
/// `SmVolume` and `SmBSplineVolume` never can (header bodies); `SmTransform` copies a
/// B-spline-derived surface and transforms it by its placement when the matrix is a
/// right-handed unit orthonormal one (upstream asserts the orient map is NULL for a
/// parameter-space input and uses the same mapping either way); the bend, unbend and
/// twist overrides are [`BendVolume::make_exact_b_spline_1st_out_surface`](crate::surface::bend_volume::BendVolume::make_exact_b_spline_1st_out_surface) and its
/// unbend and twist counterparts.
fn make_exact_b_spline_1st_out_surface(
    k: &Kernel,
    map: &Volume,
    in_space: bool,
    surface: &Surface,
) -> Result<Option<Surface>> {
    match map.kind() {
        VolumeKind::Base | VolumeKind::BSpline(_) => Ok(None),
        VolumeKind::Transform(t) => {
            // for geometry derived from SmBSpline
            if surface.is_kind_of(B_SPLINE_SURFACE_TYPE)? {
                // for Transforms which can be represented by SmAxis2Placement mappings
                if let Some(placement) = transform_axis2_placement(t) {
                    // copy and transform the surface (statuses ignored)
                    let mut new_surface = surface.copy(k)?;
                    ignored(new_surface.transform(k, &placement, None))?;
                    return Ok(Some(new_surface));
                }
            }
            Ok(None)
        }
        VolumeKind::Bend(b) => b.make_exact_b_spline_1st_out_surface(k, map, in_space, surface),
        VolumeKind::Unbend(u) => u.make_exact_b_spline_1st_out_surface(k, map, in_space, surface),
        VolumeKind::Twist(t) => t.make_exact_b_spline_1st_out_surface(k, map, in_space, surface),
    }
}

/// `SmVolume::MakeExactBSplineOutSurfaceFromInSpace`: `surface` projected exactly
/// through every compounded map, or `None` when one cannot.
fn make_exact_b_spline_out_surface_from_in_space(
    k: &Kernel,
    volume: &Volume,
    in_space_surface: &Surface,
) -> Result<Option<Surface>> {
    // init output and locals
    let mut this_map = Some(volume);
    let mut this_in_space: Option<Surface> = None;

    // for every compounding map
    let mut depth = 0;
    while let Some(map) = this_map {
        depth += 1;
        if depth > MAX_GEOMETRY_NESTING {
            return Err(SolidError::invalid_input(
                OP_EXACT,
                "volume chain deeper than MAX_GEOMETRY_NESTING",
            ));
        }
        // see if the current InSpaceSurface can project exactly to the Next OutSpace
        let input = this_in_space.as_ref().unwrap_or(in_space_surface);
        let Some(new_surface) = make_exact_b_spline_1st_out_surface(k, map, true, input)? else {
            // return NULL when an exact projection was not possible
            return Ok(None);
        };

        // set up for the next iteration
        this_in_space = Some(new_surface);
        this_map = map.next_map();
    }
    Ok(this_in_space)
}

/// `SmVolume::MakeExactBSplineOutSurfaceFromParamSpace`: the first map from parameter
/// space, then every compounded map from in-space; `None` when one cannot.
fn make_exact_b_spline_out_surface_from_param_space(
    k: &Kernel,
    volume: &Volume,
    param_space_surface: &Surface,
) -> Result<Option<Surface>> {
    // for 1st volume mapping - Get 1stOutSpace project if possible
    let Some(mut new_surface) =
        make_exact_b_spline_1st_out_surface(k, volume, false, param_space_surface)?
    else {
        // return NULL when an exact projection was not possible
        return Ok(None);
    };

    // for every subsequent compounding map
    let mut this_map = volume.next_map();
    let mut depth = 1;
    while let Some(map) = this_map {
        depth += 1;
        if depth > MAX_GEOMETRY_NESTING {
            return Err(SolidError::invalid_input(
                OP_EXACT,
                "volume chain deeper than MAX_GEOMETRY_NESTING",
            ));
        }
        let Some(next) = make_exact_b_spline_1st_out_surface(k, map, true, &new_surface)? else {
            return Ok(None);
        };
        new_surface = next;
        this_map = map.next_map();
    }
    Ok(Some(new_surface))
}

/// Methods of [`SrfInVolume`] that need more than its own crate has.
pub trait SrfInVolumeInGeometry9: Sized {
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d>;
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2>;
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2>;
    fn set_base_surface(
        &mut self,
        k: &Kernel,
        surface: Surface,
        in_param_space: bool,
        copy_surface: bool,
        owns_surface: bool,
    ) -> Result<()>;
    fn make_exact_b_spline_if_possible_with(&self, k: &Kernel) -> Result<Option<Surface>>;
    fn step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        distance_tolerance: f64,
    ) -> Result<(Point2, LocationType)>;
    fn swap_uv(&mut self, k: &Kernel) -> Result<()>;
    fn trim_with_domain(&mut self, k: &Kernel, trim_domain: &mut Extent2d) -> Result<()>;
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl SrfInVolumeInGeometry9 for SrfInVolume {
    /// `GetMaxAnalyticDomain`: the base surface's.
    ///
    /// # Errors
    ///
    /// Those of the base surface's query.
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d> {
        self.surface.max_analytic_domain(k)
    }

    /// `ConvertUVFromSTEPToNURBS`: the base surface's.
    ///
    /// # Errors
    ///
    /// Those of the base surface's conversion.
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2> {
        self.surface.convert_uv_from_step_to_nurbs(k, step_uv)
    }

    /// `ConvertUVFromNURBSToSTEP`: the base surface's.
    ///
    /// # Errors
    ///
    /// Those of the base surface's conversion.
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2> {
        self.surface.convert_uv_from_nurbs_to_step(k, nurbs_uv)
    }

    /// `SetBaseSurface`: replaces the base surface. With `copy_surface` the surface
    /// is copied (`Copy`, status ignored: a failed copy keeps the surface as is);
    /// `owns_surface` or a copy makes this object own it.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from copying an unported surface kind; `InvalidInput`
    /// when `surface` nests deeper than
    /// [`MAX_GEOMETRY_NESTING`] - 1 (nothing is changed).
    fn set_base_surface(
        &mut self,
        k: &Kernel,
        surface: Surface,
        in_param_space: bool,
        copy_surface: bool,
        owns_surface: bool,
    ) -> Result<()> {
        check_geometry_nesting(NestedGeometry::Surface(&surface), 1, OP)?;
        *self.surface = surface;
        self.in_param_space = in_param_space;
        self.owner_flag &= 2; // clear owns surface bit
        if copy_surface {
            if let Some(copy) = ignored(self.surface.copy(k))? {
                *self.surface = copy;
            }
            self.owner_flag |= 1;
        }
        // when asked - remember to own this BaseSurface
        if owns_surface {
            self.owner_flag |= 1;
        }
        Ok(())
    }

    /// `MakeExactBSplineIfPossible`: the exact B-spline equivalent (upstream an
    /// `SmBSplineSurface` or a derived kind) of the base surface mapped through every
    /// compounded map of the volume to its final out-space; `None` (upstream `NULL`
    /// with `SM_SUCCESS`) when a map cannot produce one.
    ///
    /// # Errors
    ///
    /// Those of the surface copy and kind query; [`SolidError::Unported`] from the
    /// surface and volume services; `InvalidInput` for a volume chain deeper than
    /// `MAX_GEOMETRY_NESTING`.
    fn make_exact_b_spline_if_possible_with(&self, k: &Kernel) -> Result<Option<Surface>> {
        // Ask Volume to make exact BSpline if Possible - handles compounding
        if self.in_param_space {
            make_exact_b_spline_out_surface_from_param_space(k, &self.volume, &self.surface)
        } else {
            make_exact_b_spline_out_surface_from_in_space(k, &self.volume, &self.surface)
        }
    }

    /// The parameter of `point_on_surf` in `anal_domain` and its location
    /// (`STEPInversion`): the point is mapped back through the volume, then through
    /// the base surface.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the volume finds no inverse; the volume inversions' failures
    /// ([`Volume::inv_evaluate_point`], [`Volume::inv_map_point`]); those of the base
    /// surface's inversion.
    fn step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        distance_tolerance: f64,
    ) -> Result<(Point2, LocationType)> {
        // map the point back through the volume
        let inv = if self.in_param_space {
            self.volume
                .inv_evaluate_point(k, point_on_surf, None, None, true)?
        } else {
            self.volume
                .inv_map_point(k, point_on_surf, None, None, true)?
        };
        // upstream quits when the inversion fails; both inversions return `success`
        // true on every `Ok` (as upstream), so only an empty answer can stop here
        let first = inv
            .points
            .first()
            .copied()
            .ok_or_else(|| SolidError::surface(OP_STEP, SurfaceFailure::NoVolumeInverse))?;

        // Project the inverted volume point back through the base surface
        self.surface
            .step_inversion(k, anal_domain, first, distance_tolerance, None)
    }

    /// Swaps the base surface's `u` and `v` directions (`SwapUV`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when this object does not own the surface; those of the base
    /// surface's `SwapUV`.
    fn swap_uv(&mut self, k: &Kernel) -> Result<()> {
        // check input - Can not swap UV on an unowned surface
        self.owned_surface_mut()?.swap_uv(k)
    }

    /// Trims the base surface to `trim_domain` when possible (`TrimWithDomain`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when this object does not own the surface; those of the base
    /// surface's `TrimWithDomain`.
    fn trim_with_domain(&mut self, k: &Kernel, trim_domain: &mut Extent2d) -> Result<()> {
        // check input - Can not trim an unowned surface
        self.require_owned_surface()?;
        self.surface.trim_with_domain(k, trim_domain)
    }

    /// Reads a surface in a volume from `db` (`ReadFromDB`).
    ///
    /// # Errors
    ///
    /// Those of the base surface's reader and of [`Volume::read_from_db`];
    /// [`SolidError::InvalidInput`] for
    /// a header whose extraction was skipped or objects nested too deeply.
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        let ascii = db.file_type() == FileType::Ascii;
        let no_stream = || SolidError::invalid_input(OP_READ, "no input stream");

        // base surface
        if ascii {
            db.go_to_next_line();
        }
        let base_type = db
            .read_type(false)?
            .type_code
            .ok_or_else(|| SolidError::invalid_input(OP_READ, "surface type not read"))?;
        db.enter_nested(OP_READ)?;
        let surface = Surface::read_from_db(k, base_type, db, version);
        db.leave_nested();
        let surface = surface?;

        // bInParamSpace value
        let in_param_space = db
            .in_stream_mut()
            .ok_or_else(no_stream)?
            .extract_int()
            .map(|v| v != 0)
            .ok_or_else(|| SolidError::invalid_input(OP_READ, "parameter space flag not read"))?;
        db.go_to_next_line();

        // volume
        if ascii {
            db.go_to_next_line();
        }
        let volume_type = db
            .read_type(false)?
            .type_code
            .ok_or_else(|| SolidError::invalid_input(OP_READ, "volume type not read"))?;
        let volume = Volume::read_from_db(volume_type, db, version)?;

        // load the object
        Ok(Self {
            surface: Box::new(surface),
            in_param_space,
            volume,
            owner_flag: 3,
        })
    }
}
