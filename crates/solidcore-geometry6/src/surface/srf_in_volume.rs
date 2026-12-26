// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::srf_in_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::srf_in_volume::*;
pub(crate) use ::solidcore_geometry5::surface::srf_in_volume::*;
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

// ---- back-edges ----------------------------------------------------------------------

/// `SmVolume::Mirror` (in no unit in units.json; co-ported as [`Volume::mirror`]).
pub fn volume_mirror(volume: &mut Volume, plane: &Axis2Placement) -> Result<()> {
    volume.mirror(plane)
}

/// `SmSurface::operator==` (the base comparison: the same type; the same-object test
/// is the caller's).
fn base_surface_eq(a: &SrfInVolume, b: &SrfInVolume) -> bool {
    a.type_code() == b.type_code()
}

// ---- the surface --------------------------------------------------------------------

/// A surface mapped through a volume (`SmSrfInVolume`): the base surface lives in
/// the volume's parameter space or in-space and is mapped to the volume's final
/// out-space.
#[derive(Debug)]
pub struct SrfInVolume {
    /// `m_pSurface`: the base surface.
    pub surface: Box<Surface>,
    /// `m_bInParamSpace`: the base surface is in the volume's parameter space (else
    /// in its in-space).
    pub in_param_space: bool,
    /// `m_pVolume`: the mapping volume.
    pub volume: Volume,
    /// `m_lOwnerFlag`: bit 1 owns the surface, bit 2 owns the volume (only the
    /// values 1 and 3, and 2 and 3, count as owning).
    pub owner_flag: u64,
}

/// The copy constructor: an owned base surface gets the ordinary copy constructor, a
/// borrowed one is an exact copy (upstream shares it, so the knot fix-up of a copy never
/// reaches it), the volume is always copied (upstream copies it whenever the original
/// owns either part, also for owner flag 1, whose result does not own that copy), and
/// the owner flag becomes 3, 1, 2 or 0 from what the original owns.
impl Clone for SrfInVolume {
    fn clone(&self) -> Self {
        let owns_surface = self.owns_surface();
        let owns_volume = self.owns_volume();
        Self {
            surface: Box::new(if owns_surface {
                (*self.surface).clone()
            } else {
                // infallible: the constructors, setters and database reader bounded it
                self.surface.clone_exact_bounded()
            }),
            in_param_space: self.in_param_space,
            volume: self.volume.clone(),
            owner_flag: if owns_surface && owns_volume {
                3
            } else if owns_surface {
                1
            } else if owns_volume {
                2
            } else {
                0
            },
        }
    }
}

impl From<SrfInVolume> for Surface {
    fn from(s: SrfInVolume) -> Self {
        Self::new(SurfaceKind::SrfInVolume(Box::new(s)))
    }
}

impl SrfInVolume {
    /// Exact evaluation copy; the caller validates the complete geometry graph first.
    pub(crate) fn clone_exact_bounded(&self) -> Self {
        Self {
            surface: Box::new(self.surface.clone_exact_bounded()),
            in_param_space: self.in_param_space,
            volume: self.volume.clone(),
            owner_flag: self.owner_flag,
        }
    }

    /// The base surface, mutable, for [`Surface::detach_nurb_cells`].
    pub(crate) fn nested_surfaces_mut(&mut self) -> Vec<&mut Surface> {
        vec![self.surface.as_mut()]
    }

    /// An evaluation copy retaining exact basis data, with Surface's `MAX_GEOMETRY_NESTING` bound.
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        Surface::check_volume_evaluation_copy_depth(&self.volume, depth)?;
        Ok(Self {
            surface: Box::new(self.surface.clone_for_evaluation_depth(depth)?),
            in_param_space: self.in_param_space,
            volume: self.volume.clone(),
            owner_flag: self.owner_flag,
        })
    }

    /// `SmSrfInVolume_TYPE`.
    pub const TYPE: i64 = SRF_IN_VOLUME_TYPE;

    // ---- simple access --------------------------------------------------------------

    /// The base surface (`GetSurface`).
    #[must_use]
    pub fn surface(&self) -> &Surface {
        &self.surface
    }

    /// The mapping volume (`GetVolume`).
    #[must_use]
    pub const fn volume(&self) -> &Volume {
        &self.volume
    }

    /// Whether the base surface is in the volume's parameter space
    /// (`GetInParamSpace`).
    #[must_use]
    pub const fn in_param_space(&self) -> bool {
        self.in_param_space
    }

    /// The owner flag (`m_lOwnerFlag`).
    #[must_use]
    pub const fn owner_flag(&self) -> u64 {
        self.owner_flag
    }

    /// `OwnsSurface`: owner flag 1 or 3.
    #[must_use]
    pub const fn owns_surface(&self) -> bool {
        self.owner_flag == 1 || self.owner_flag == 3
    }

    /// `OwnsVolume`: owner flag 2 or 3.
    #[must_use]
    pub const fn owns_volume(&self) -> bool {
        self.owner_flag == 2 || self.owner_flag == 3
    }

    /// `GetType`.
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `GetTypeString`.
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmSrfInVolume_TYPE"
    }

    /// `GetClassString`.
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmSrfInVolume"
    }

    /// `IsKindOf`: `SmSrfInVolume_TYPE` or a base type.
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        t == Self::TYPE || surface_is_kind_of(t)
    }

    /// `GetNaturalUVDomain`: the base surface's.
    #[must_use]
    pub fn natural_uv_domain(&self) -> Extent2d {
        // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
        self.surface.natural_uv_domain_if_built()
    }

    /// `GetSTEPUVDomain`: the base surface's.
    #[must_use]
    pub fn step_uv_domain(&self) -> Extent2d {
        self.surface.step_uv_domain()
    }

    /// `GetDegree`: always 3.
    #[must_use]
    pub const fn degree(&self, _param: SurfParamType) -> usize {
        3
    }

    /// `operator==`: after the base comparison, the same parameter-space flag, equal
    /// base surfaces and equal volumes.
    ///
    /// # Errors
    ///
    /// Those of the base surface's and the volume's `operator==`.
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }

        // first check the base
        if !base_surface_eq(self, other) {
            return Ok(false);
        }

        // check equivalence of these objects
        Ok(self.in_param_space == other.in_param_space
            && self.surface.approx_eq(k, &other.surface)?
            && self.volume.approx_eq(&other.volume)?)
    }

    // ---- owners and parts -----------------------------------------------------------

    /// `SetOwnerFlag`: sets which contained objects this surface owns.
    pub fn set_owner_flag(&mut self, owner_flag: u64) {
        self.owner_flag = owner_flag;
    }

    /// `SetVolume`: replaces the compounding volume, as [`Self::set_base_surface`].
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from copying an unported volume kind; `InvalidInput`
    /// when `volume` nests deeper than
    /// [`MAX_GEOMETRY_NESTING`] - 1 (nothing is changed).
    pub fn set_volume(&mut self, volume: Volume, copy: bool, owns_volume: bool) -> Result<()> {
        check_geometry_nesting(NestedGeometry::Volume(&volume), 1, OP)?;
        self.volume = volume;
        self.owner_flag &= 1; // clear owns volume bit
        if copy {
            self.volume = copy_volume(&self.volume)?;
            self.owner_flag |= 2;
        }
        // when asked - remember to own this Volume
        if owns_volume {
            self.owner_flag |= 2;
        }
        Ok(())
    }

    /// The base surface, for an edit of it this object makes (`SM_ERR` when this
    /// object does not own it). `Surface::swap_uv_notifying` notifies this object
    /// around the base surface's swap, as upstream `SwapUV` does.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when this object does not own the surface.
    pub fn owned_surface_mut(&mut self) -> Result<&mut Surface> {
        self.require_owned_surface()?;
        Ok(&mut self.surface)
    }

    /// `SM_ERR` unless this object owns its base surface.
    pub fn require_owned_surface(&self) -> Result<()> {
        if self.owns_surface() {
            Ok(())
        } else {
            Err(SolidError::surface(OP, SurfaceFailure::BaseSurfaceNotOwned))
        }
    }

    /// Scales (optional) then rotates and moves the surface (`Transform`): the
    /// compounding volume is transformed.
    ///
    /// # Errors
    ///
    /// Those of [`Volume::transform`].
    pub fn transform(&mut self, rotate_n_move: &Axis2Placement, scale: Option<Vec3>) -> Result<()> {
        self.transform_at_depth(rotate_n_move, scale, 0, &mut |_| Ok(()))
    }

    /// [`SrfInVolume::transform`] at geometry depth `depth`, with this surface's
    /// `SM_NO_PRE_EDIT` and `SM_NO_POST_EDIT` notifications sent through `notify`.
    pub fn transform_at_depth(
        &mut self,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
        notify: &mut EditNotify<'_>,
    ) -> Result<()> {
        let identity_scale = Vec3::new(1.0, 1.0, 1.0);

        // no work - identity transform
        if rotate_n_move.is_identity(EFF_ZERO) && scale.is_none_or(|s| s.approx_eq(identity_scale))
        {
            return Ok(());
        }

        notify(NotifyOperation::PreEdit)?;

        // compounding volume transform
        self.volume
            .transform_at_depth(rotate_n_move, scale, depth + 1)?;

        notify(NotifyOperation::PostEdit)
    }

    /// `WriteToDB`, the record [`SrfInVolume::read_from_db`] reads: the base
    /// surface's type header and record, the parameter space flag (as text in either
    /// file type, as upstream writes and reads it), then the volume's type header and
    /// record, as a surface nested `depth` levels deep.
    ///
    /// # Errors
    ///
    /// Those of [`write_surface_at`] for the base surface and of
    /// [`Volume::write_to_db`].
    pub fn write_to_db(&self, db: &mut DatabaseWriter, version: u64, depth: usize) -> Result<()> {
        let ascii = db.file_type() == FileType::Ascii;

        // base surface
        if ascii {
            db.out_str(" SrfInVolume->BaseSurface \n");
        }
        db.write_type(self.surface.type_code(), None);
        write_surface_at(&self.surface, db, version, depth + 1)?;

        // bInParamSpace value
        db.out_i64(i32::from(self.in_param_space).into());
        db.out_str(" InParamSpace: 0=Curve in Volume's ParamSpace, 1=Curve in InSpace\n");

        // compounding volume
        if ascii {
            db.out_str(" SrfInVolume->Volume \n");
        }
        db.write_type(self.volume.type_code(), None);
        self.volume.write_to_db(db, depth + 1)
    }
}
