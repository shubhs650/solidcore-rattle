// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p10` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::topology::brep::p10::*;
pub(crate) use ::solidcore_brep3::topology::brep::p10::*;
use crate::methods::*;

use crate::curve::curve::p2::{BSPLINE_CURVE_TYPE, LINE_TYPE};
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::a_object;
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef, Shape};
use crate::geom::solution_array::Solution;
use crate::geom::tol::{are_same, ZONE_TOL_3D};
use crate::heal::face_props::HealerOpType;
use crate::intersect::curve_class::p6::MergeContext;
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::topology_solver::p1::CurveRef;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::Surface;
use crate::topology::brep::p1;
use crate::topology::brep::p4;
use crate::topology::brep::p6;
use crate::topology::brep::p9;
use crate::topology::brep_cache::{make_brep_cache, CacheObject, CacheSource};
use crate::topology::brep_data::{BrepData, TopologyData, NO_OBJECT, UNSURE};
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::shell::{ShellMembers, ShellType};
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::Marks;
use crate::topology::{
    edge, vertex, Brep, BrepId, Edge, EdgeId, EdgeuseId, EdgeuseOwner, Face, FaceId, Faceuse,
    FaceuseId, Loop, LoopId, Loopuse, LoopuseId, LoopuseStart, Region, RegionId, Shell, ShellId,
    Vertex, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

pub fn build_faces(
    k: &mut Kernel,
    b: &mut Brep,
    data: &mut BrepData,
    env: &mut TopologyEnv<'_>,
    built: &mut Built,
    add_analytics: bool,
) -> Result<()> {
    for ii in 0..data.faces.len() {
        let rf = data
            .faces
            .get(ii)
            .cloned()
            .ok_or(SolidError::invalid_input(OP_MAKE, "face index"))?;

        // Allocate new face and faceuses (the shell is set when a face use is put
        // on one)
        let f = new_face(b, env, Face::new(ShellId::from_index(0)))?;
        add_attributes(env, EntityRef::Face(f), &rf.topology.attributes)?;
        set_topology(env, EntityRef::Face(f), &rf.topology);
        let fu1 = new_faceuse(b, env, Faceuse::default())?;
        let fu2 = new_faceuse(b, env, Faceuse::default())?;
        if let Some(slot) = built.face.get_mut(ii) {
            *slot = Some(f);
        }
        let face_ref = (env.key_of)(EntityRef::Face(f));

        // Set Face data
        let si = index(rf.surface, data.surfaces.len(), "surface index")?;
        let surface = face_surface(k, b, data, env, built, si, f, face_ref, add_analytics)?;

        let tol = b.tolerance();
        let rec = b.face_mut(f)?;
        let natural = surface.natural_uv_domain_with_nurb(k)?;
        rec.surface = Some(surface);
        rec.rectangular_trim = rf.rectangular_trim;
        rec.uv_domain = rf.uv_domain;
        // guarantee Face->Surface->UVDomain contains Face->UVDomain (Intersect, whose
        // status is ignored, Init()s the domain when they are disjoint)
        rec.uv_domain = if rec.uv_domain.are_disjoint(&natural, 0.0) {
            Extent2d::new()
        } else {
            rec.uv_domain.intersect(&natural)?
        };
        rec.tolerance = max2(rf.zone_tol_3d, tol);

        // Connect up face and faceuses and set FU fields
        rec.faceuse = Some(fu1); // FU1 is primary faceuse
        b.set_geometry_owner_key(EntityRef::Face(f), Some(face_ref));

        // the surface reads the face's tolerance through GetFace()
        b.sync_face_surface_tolerance(f)?;
        *b.faceuse_mut(fu1)? = Faceuse {
            face: Some(f),
            mate: Some(fu2),
            orientation: OrientType::Same,
            ..Faceuse::default()
        };
        *b.faceuse_mut(fu2)? = Faceuse {
            face: Some(f),
            mate: Some(fu1),
            orientation: OrientType::Opposite,
            ..Faceuse::default()
        };

        // loops
        let mut jj = 0u64;
        while jj < rf.num_loops {
            let li = rf
                .start_loop
                .checked_add(jj)
                .ok_or(SolidError::invalid_input(OP_MAKE, "loop index overflow"))?;
            let li = index(li, data.loops.len(), "loop index")?;
            let rl = data
                .loops
                .get(li)
                .ok_or(SolidError::invalid_input(OP_MAKE, "loop index"))?;
            build_loop(b, env, data, built, rl, li, f, fu1, fu2, jj == 0)?;
            jj += 1;
        }
    }
    Ok(())
}

/// The face's surface: a copy of the data surface (with analytic information when
/// asked) the first time, else a copy of the face surface it was first copied to.
fn face_surface(
    k: &mut Kernel,
    b: &Brep,
    data: &mut BrepData,
    env: &mut TopologyEnv<'_>,
    built: &mut Built,
    si: usize,
    f: FaceId,
    face_ref: ObjectRef,
    add_analytics: bool,
) -> Result<Surface> {
    let src = data
        .surfaces
        .get_mut(si)
        .ok_or(SolidError::invalid_input(OP_MAKE, "surface index"))?;
    if src.object.owner().is_none() {
        let attrs = take_attributes(env, src.key)?;

        // when asked and geometrically possible, copy pFaceSurf as an Analytic
        let mut copy = if add_analytics {
            src.object.copy_and_add_analytics(k)?
        } else {
            src.object.copy(k)?
        };
        let key = env.new_key()?;
        give_attributes(env, key, &attrs)?;
        let copy_ref = ObjectRef {
            type_code: copy.type_code(),
            key,
        };
        let old = copy.set_owner(Some(face_ref));
        notify_owner_change(k, env, copy_ref, face_ref, old)?;
        // points to its copy
        src.object.set_owner(Some(copy_ref));
        if let Some(slot) = built.surface_owner.get_mut(si) {
            *slot = Some(f);
        }
        return Ok(copy);
    }

    // If it has an owner, that owner is the common surface of an old composite face:
    // make a copy of it for this face.
    let owner_face =
        built
            .surface_owner
            .get(si)
            .copied()
            .flatten()
            .ok_or(SolidError::invalid_input(
                OP_MAKE,
                "data surface owned outside this B-rep",
            ))?;
    let owner = b.face(owner_face)?.surface.as_ref().ok_or_else(|| {
        Failure::new(
            OP_MAKE,
            TopologyFailure::Defect {
                why: "the owner face has no surface, though a face is listed as an owner \
                          only once its surface is made",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })?;
    let mut copy = owner.copy(k)?;
    let key = env.new_key()?;
    let copy_ref = ObjectRef {
        type_code: copy.type_code(),
        key,
    };
    let old = copy.set_owner(Some(face_ref));
    notify_owner_change(k, env, copy_ref, face_ref, old)?;
    Ok(copy)
}

pub fn remove_faces(
    k: &mut Kernel,
    b: &mut Brep,
    notify: &mut NotifyEnv<'_>,
    faces: &[FaceId],
) -> Result<()> {
    // SmBrep::RemoveFaces (topology.brep_p5) reads the B-rep's own m_bEditingEnabled
    let editing = b.editing_enabled();
    super::p5::remove_faces_notified(k, b, editing, faces, notify)
}

/// `SmBrep::RemoveAllTopology`: deletes every face, wire edge and shell vertex,
/// notifying through the kernel's callbacks (a caller without `SmTopology` records of
/// its own; see [`remove_all_topology_notified`]).
///
/// # Errors
///
/// `SM_ERR` when editing is not enabled; those of `RemoveFaces`;
/// [`SolidError::Unported`] for the unported face, edge and vertex removals.
pub fn remove_all_topology(k: &mut Kernel, b: &mut Brep) -> Result<()> {
    // check state - m_bEditingEnabled must be on
    if !b.editing_enabled() {
        return Err(SolidError::topology(
            OP_REMOVE,
            TopologyFailure::EditingDisabled,
        ));
    }
    crate::topology::brep::p3::with_kernel_callbacks(k, b, remove_all_topology_notified)
}

/// [`remove_all_topology`] notifying the caller's `env` (the objects' `SmTopology`
/// records and attributes), so merged and deleted objects propagate their flags and
/// user values as upstream's objects do.
///
/// # Errors
///
/// Those of [`remove_all_topology`].
pub fn remove_all_topology_notified(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
) -> Result<()> {
    // check state - m_bEditingEnabled must be on
    if !b.editing_enabled() {
        return Err(SolidError::topology(
            OP_REMOVE,
            TopologyFailure::EditingDisabled,
        ));
    }

    let faces = brep_faces(b)?;
    let editing = b.editing_enabled();
    // increments unlocked mark value
    super::p5::remove_faces_notified(k, b, editing, &faces, env)?;

    for e in brep_wire_edges(b)? {
        // status ignored upstream
        delete_edge(k, b, env, e)?;
    }

    for v in brep_shell_vertices(b)? {
        // status ignored upstream
        delete_vertex(k, b, env, v)?;
    }
    Ok(())
}
