// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p10` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::topology::brep::p10::*;
pub(crate) use ::solidcore_brep3::topology::brep::p10::*;
pub(crate) use ::solidcore_brep4::topology::brep::p10::*;
pub(crate) use ::solidcore_brep6::topology::brep::p10::*;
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
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::curve_class::p6::{MergeContext, MergeIntervalBrep};
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::topology_solver::p1::{CurveRef, TopologySolver};
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::query::face::p2::{CurveOnClassifyBrep, CurveOnClassifyObjects, FaceBrep};
use crate::surface::surface::Surface;
use crate::topology::brep::p1;
use crate::topology::brep::p4;
use crate::topology::brep::p6;
use crate::topology::brep::p9;
use crate::topology::brep_cache::{make_brep_cache, CacheObject, CacheSource};
use crate::topology::brep_data::{BrepData, TopologyData, NO_OBJECT, UNSURE};
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p3::{IntersectObject, IntersectObjects};
use crate::topology::shell::{ShellMembers, ShellType};
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::Marks;
use crate::topology::{
    edge, vertex, Brep, BrepId, Edge, EdgeId, EdgeuseId, EdgeuseOwner, Face, FaceId, Faceuse,
    FaceuseId, Loop, LoopId, Loopuse, LoopuseId, LoopuseStart, Region, RegionId, Shell, ShellId,
    Vertex, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

/// `SmBrep::MakeTopologyFromData`: builds the regions, shells, faces, loops, edges,
/// vertices and their uses described by `data` into `b` (normally a new
/// [`Brep::new_with_infinite_region`]), copying the data's geometry (with analytic
/// replacements when [`MakeTopologyOptions::add_analytics`]), then heals the B-rep
/// when the data's healer version is old (or always).
///
/// The B-rep's zone tolerance is the data's when positive and
/// [`MakeTopologyOptions::force_same_tol`], else the data's clamped to
/// `[1e-8, 1e-4]` times the vertex box size (`1e-5` times it without a positive data
/// tolerance). A data manifold flag of `UNSURE` is set to `FALSE` and recomputed at
/// the end. The kernel context's "doing Boolean" flag is set while the topology is
/// built.
///
/// # Errors
///
/// `SM_ERR` for a shell type above `2`, a loop whose edge uses built nothing;
/// `SM_ERR_NULL_POINTER` for a vertex edge use of a vertex without uses; those of
/// the geometry copies and analytic conversions; [`SolidError::InvalidInput`] for
/// malformed data (see the module notes); [`SolidError::Unported`] for indexed
/// attributes (`sm_AddAttributes`), a manifold flag to recompute
/// (`IsManifoldSolid`) and healing (`HealBrep`).
pub fn make_topology_from_data(
    k: &mut Kernel,
    b: &mut Brep,
    data: &mut BrepData,
    env: &mut TopologyEnv<'_>,
    options: MakeTopologyOptions,
) -> Result<()> {
    // the B-rep's topology owns its geometry under the caller's identities
    // (`TopologyEnv::key_of`)
    b.set_naming(crate::topology::NamingScheme::Caller);
    // tell context Brep->TopologyGraph is under construction
    let previous = k.context.doing_boolean();
    k.context.set_doing_boolean(true);
    let result = make_topology(k, b, data, env, options);
    k.context.set_doing_boolean(previous);
    result
}

fn make_topology(
    k: &mut Kernel,
    b: &mut Brep,
    data: &mut BrepData,
    env: &mut TopologyEnv<'_>,
    options: MakeTopologyOptions,
) -> Result<()> {
    // when compiled without analytics - don't make them (the reference build defines
    // USE_ANALYTICS)
    let add_analytics = options.add_analytics;

    let mut calculate_is_manifold = false;
    if data.manifold == UNSURE {
        calculate_is_manifold = true;
        data.manifold = 0; // default to false until we can calculate it
    }

    // In pBrepData: copy all borrowed curve and surface structures into their own
    // memory
    if data.is_geom_borrowed {
        for c in &mut data.uv_curves {
            c.object = c.object.copy(k)?;
            c.key = env.new_key()?;
        }
        for c in &mut data.curves_3d {
            c.object = c.object.copy(k)?;
            c.key = env.new_key()?;
        }
        for s in &mut data.surfaces {
            s.object = s.object.copy(k)?;
            s.key = env.new_key()?;
        }
        data.is_geom_borrowed = false;
    }

    // attach any Brep attributes referenced by global index to this SmBrep Object
    add_attributes_to(env, b.key(), &data.attributes)?;

    // locals and inits
    let mut shell_map: Vec<u64> = Vec::new();
    b.set_editing_enabled(false);

    zone_tolerance(b, data, options.force_same_tol);

    let mut built = Built {
        shell1: vec![None; data.shells.len()],
        vertex: Vec::new(),
        face: vec![None; data.faces.len()],
        loop_: vec![None; data.loops.len()],
        edge: Vec::new(),
        edgeuse1: vec![None; data.edgeuses.len()],
        edgeuse2: vec![None; data.edgeuses.len()],
        surface_owner: vec![None; data.surfaces.len()],
        curve_owner: vec![None; data.curves_3d.len()],
    };

    build_regions(b, env, data, &mut built, &mut shell_map)?;
    build_vertices(k, b, env, data, &mut built)?;
    build_faces(k, b, data, env, &mut built, add_analytics)?;
    build_edges(k, b, data, env, &mut built, add_analytics)?;
    build_edgeuses(k, b, data, env, &mut built, add_analytics)?;
    if data.manifold == 0 {
        relink_radial_lists(b, data, &built)?;
    }
    fill_shells(b, env, data, &built, &shell_map)?;
    link_loops(b, data, &built)?;
    set_primary_edgeuses(b, data, &built)?;
    check_identities(b, env.key_of)?;

    // Set isManifold after all objects are created and connected to one another
    if calculate_is_manifold {
        // pBrepData->m_bManifold = IsManifoldSolid()
        data.manifold = i32::from(crate::topology::brep::p2::is_manifold_solid(b)?);
    }

    // When requested and needed - find and heal common AssertValid problems
    let heal_this_brep = data.healer_version() < HEALER_VERSION;
    if options.healer_enabled && (heal_this_brep || options.always_heal) {
        heal_made(k, b, env.key_of, options.make_uv_trim_curves)?;
    }
    let _ = options.check_uv_trim_curves; // SM_REF1: not used
    Ok(())
}

/// The healing [`make_topology_from_data`] runs on the B-rep it made from data (all the
/// Assert/Heal sequences, `HealBrep(SM_HO_ALL)`), for a caller that makes the B-rep with the
/// healer off and heals it after, to see what the healer changed (the conversion's record
/// order: entities the healer removes or adds are no longer the data's).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for identities that do not name each object of `b`
/// distinctly under its own type code (as [`make_topology_from_data`] refuses them);
/// those of the healer and of binding the UV trims it makes.
pub fn heal_made(
    k: &mut Kernel,
    b: &mut Brep,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
    make_uv_trim_curves: bool,
) -> Result<()> {
    // the healer resolves geometry owners through these identities
    check_identities(b, key_of)?;
    // Run the Assert/Heal sequences as needed (status ignored upstream)
    p1::heal_brep(
        k,
        b,
        HealerOpType::All,
        None,
        None,
        None,
        make_uv_trim_curves,
    )?;
    // UV trim curves created inside the healer (Make_UVTrimCurves and
    // ClassifyLoops' snapshot write-back) have no caller owner yet; bind them to
    // their edge uses as upstream's SetUVTrimCurve(this) does.
    bind_uv_trim_owners(b, key_of)
}
