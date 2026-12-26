// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::volume::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::volume::p1::*;
pub(crate) use ::solidcore_geometry4::surface::volume::p1::*;
pub(crate) use ::solidcore_geometry5::surface::volume::p1::*;
use crate::methods::*;

use crate::curve::crv_in_volume::CrvInVolume;
use crate::curve::curve::p2::Curve;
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
use crate::kernel::Kernel;
use crate::math::{max2, EFF_ZERO, EFF_ZERO_SQ};
use crate::surface::b_spline_volume::{BSplineVolume, VolumeParam};
use crate::surface::bend_volume::BendVolume;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry, MAX_GEOMETRY_NESTING};
use crate::surface::twist_volume::TwistVolume;
use crate::surface::unbend_volume::UnbendVolume;

pub(crate) use crate::geom::assert_array::labels::{
    BEND_VOLUME_TYPE, B_SPLINE_VOLUME_TYPE, TRANSFORM_TYPE, TWIST_VOLUME_TYPE, UNBEND_VOLUME_TYPE,
    VOLUME_TYPE,
};

/// Methods of [`Volume`] that need more than its own crate has.
pub trait VolumeInGeometry6: Sized {
    fn with_maps(
        kind: VolumeKind,
        orient: Option<Transform>,
        next: Option<Self>,
    ) -> Result<Self>;
    fn add_next_map(&mut self, next: Self, owner_flag: u64) -> Result<()>;
    fn transform(&mut self, rotate_n_move: &Axis2Placement, scale: Option<Vec3>) -> Result<()>;
    fn transform_at_depth(
        &mut self,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()>;
    fn mirror(&mut self, out_mirror_plane: &Axis2Placement) -> Result<()>;
    fn mirror_simple(&mut self, plane_pt: Point3, plane_normal: Vec3) -> Result<()>;
    fn transform_simple(
        &mut self,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()>;
    fn transform_simple_at_depth(
        &mut self,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()>;
}

impl VolumeInGeometry6 for Volume {
    /// [`Volume::oriented`] compounded with `next` (which becomes the whole
    /// next-map chain, owned: owner flag 2).
    ///
    /// # Errors
    ///
    /// `InvalidInput` when the volume would hold more than
    /// [`MAX_GEOMETRY_NESTING`] next maps.
    fn with_maps(
        kind: VolumeKind,
        orient: Option<Transform>,
        next: Option<Self>,
    ) -> Result<Self> {
        if let Some(next) = &next {
            check_geometry_nesting(NestedGeometry::Volume(next), 1, OP_WITH_MAPS)?;
        }
        let mut v = Self::oriented(kind, orient);
        if let Some(next) = next {
            v.next_map = Some(Box::new(next));
            v.next_owner_flag = 2;
        }
        Ok(v)
    }

    /// Appends `next` at the end of the next-map chain with owner flag
    /// `owner_flag` (`AddNextMap`): `0` shared, `1` a copy of `next` is stored, `2`
    /// owned. When the copy fails the chain is left without the map. Upstream
    /// ignores the status of the recursion into an existing next map.
    ///
    /// # Errors
    ///
    /// The failed `Copy` of `next` when it is added here; `InvalidInput` (nothing
    /// is added) when the chain would hold more than
    /// [`MAX_GEOMETRY_NESTING`] next maps.
    fn add_next_map(&mut self, next: Self, owner_flag: u64) -> Result<()> {
        // (port) bound the chain: `next` lands below every map already in it
        let mut depth = 1;
        let mut map = self.next_map.as_deref();
        while let Some(m) = map {
            depth += 1;
            map = m.next_map.as_deref();
        }
        check_geometry_nesting(NestedGeometry::Volume(&next), depth, OP_ADD_NEXT_MAP)?;
        // branch on existence of m_pNextMap
        match self.next_map.as_deref_mut() {
            None => {
                // add transformation here!
                self.next_owner_flag = owner_flag;
                if owner_flag == 1 {
                    // when asked - copy the input
                    self.next_map = Some(Box::new(next.copy(false)?));
                } else {
                    self.next_map = Some(Box::new(next));
                }
                Ok(())
            }
            // This volume is already compounded: compound the m_pNextMap Volume
            Some(map) => ignore_status(map.add_next_map(next, owner_flag)),
        }
    }

    /// Applies the out-space rigid motion `rotate_n_move` and then the optional
    /// `scale` to the volume's final out-space image (`Transform`): built into the
    /// last map of the chain (or this map) by its `TransformSimple`. An identity
    /// motion with no (or unit) scale does nothing.
    ///
    /// # Errors
    ///
    /// Those of [`Volume::transform_simple`]. Appending a map is refused when it
    /// would nest deeper than
    /// [`MAX_GEOMETRY_NESTING`]
    /// (including the enclosing curve/surface).
    fn transform(&mut self, rotate_n_move: &Axis2Placement, scale: Option<Vec3>) -> Result<()> {
        self.transform_at_depth(rotate_n_move, scale, 0)
    }

    /// Transform with this volume's depth in the enclosing geometry graph.
    fn transform_at_depth(
        &mut self,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        mut depth: usize,
    ) -> Result<()> {
        let identity_scale = Vec3::new(1.0, 1.0, 1.0);

        // no work - identity transform
        if rotate_n_move.is_identity(EFF_ZERO) && scale.is_none_or(|s| s.approx_eq(identity_scale))
        {
            return Ok(());
        }

        // Build into the terminal map, carrying its actual geometry depth. Only
        // the fallback that appends a map consumes another level.
        let mut last = self;
        loop {
            match last {
                Self {
                    next_map: Some(next),
                    ..
                } => {
                    last = next;
                    depth += 1;
                }
                terminal => {
                    return terminal.transform_simple_at_depth(rotate_n_move, scale, depth);
                }
            }
        }
    }

    /// Mirrors the volume's final out-space image about the XY plane of
    /// `out_mirror_plane` (`Mirror`): built into the last map of the chain (or this
    /// map) by its `MirrorSimple`.
    ///
    /// # Errors
    ///
    /// Those of [`Volume::mirror_simple`].
    fn mirror(&mut self, out_mirror_plane: &Axis2Placement) -> Result<()> {
        let pt = out_mirror_plane.origin();
        let normal = out_mirror_plane.z_axis();
        // save on m_pNextMap linked list length - try to build the Mirror into the
        // last NextMap
        if let Some(last) = self.last_map_mut() {
            return last.mirror_simple(pt, normal);
        }
        // build the Mirror into this map
        self.mirror_simple(pt, normal)
    }

    /// Builds the out-space mirror about the plane through `plane_pt` with normal
    /// `plane_normal` into the simple map (`MirrorSimple`, virtual): a transform
    /// concatenates it; a B-spline volume transforms its control points
    /// ([`BSplineVolume::mirror_simple`]); the base class appends a copy of an
    /// `SmTransform` holding it to the next maps.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a B-spline volume; the error of [`Vec3::unitize`] for a zero
    /// normal.
    fn mirror_simple(&mut self, plane_pt: Point3, plane_normal: Vec3) -> Result<()> {
        match &mut self.kind {
            VolumeKind::Transform(t) => return t.mirror_simple(plane_pt, plane_normal),
            VolumeKind::BSpline(b) => {
                return b.mirror_simple(
                    self.orient_map.as_ref(),
                    self.inv_orient_map.as_ref(),
                    plane_pt,
                    plane_normal,
                );
            }
            _ => {}
        }
        // Create a Mirror SmTransform to compound with current mapping
        let mut transform = Transform::IDENTITY; // identity map with no Orient map
        transform.mirror_simple(plane_pt, plane_normal)?;
        // Add mirror map to end of compound map list (a copy: owner flag 1)
        self.add_next_map(Self::new(VolumeKind::Transform(transform)), 1)
    }

    /// Builds the out-space motion and scale into the simple map
    /// (`TransformSimple`, virtual): a transform concatenates them; the base class
    /// appends a copy of an `SmTransform` holding them to the next maps.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a B-spline volume (its control points cannot be transformed
    /// without `USE_VOLUMES`; [`BSplineVolume::transform_simple`]).
    /// [`SolidError::InvalidInput`] if appending would nest deeper than
    /// [`MAX_GEOMETRY_NESTING`].
    fn transform_simple(
        &mut self,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        self.transform_simple_at_depth(rotate_n_move, scale, 0)
    }

    fn transform_simple_at_depth(
        &mut self,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        mut depth: usize,
    ) -> Result<()> {
        match &mut self.kind {
            VolumeKind::Transform(t) => {
                t.transform_simple(rotate_n_move, scale);
                return Ok(());
            }
            VolumeKind::BSpline(b) => {
                return b.transform_simple(
                    self.orient_map.as_ref(),
                    self.inv_orient_map.as_ref(),
                    rotate_n_move,
                    scale,
                );
            }
            _ => {}
        }
        // Check at the actual growing branch, after the native Transform and
        // BSpline overrides. TransformSimple can also be called on a compounded
        // non-terminal map, whose append still goes at the end of the chain.
        let mut last = &*self;
        while let Some(next) = last.next_map() {
            last = next;
            depth += 1;
        }
        if depth >= MAX_GEOMETRY_NESTING {
            return Err(SolidError::invalid_input(
                "surface::volume::p1::Volume::transform_simple",
                "owned geometry nesting exceeds MAX_GEOMETRY_NESTING",
            ));
        }
        // Create a Transform SmTransform to compound with current mapping
        let mut transform = Transform::IDENTITY;
        transform.transform_simple(rotate_n_move, scale);
        // Add map to end of compound map list (a copy: owner flag 1)
        self.add_next_map(Self::new(VolumeKind::Transform(transform)), 1)
    }
}

/// `SmVolume::Notify`: no volume-specific work (`SM_NO_UNKNOWN` only reports an
/// error upstream); the notification goes on to `SmAObject::Notify`.
///
/// # Errors
///
/// Those of `SmAObject::Notify`.
pub fn notify(
    attributes: &mut AttributeStore,
    context: Option<&mut Context>,
    operation: NotifyOperation,
    this: ObjectRef,
    data1: Option<ObjectRef>,
    data2: Option<ObjectRef>,
    data3: Option<ObjectRef>,
) -> Result<()> {
    // Propagate notification up hierarchy
    a_object::notify(attributes, context, operation, this, data1, data2, data3)
}
