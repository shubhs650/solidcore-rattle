// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The B-rep object (`SmBrep`): construction from serialized data, editing and
//! queries, split into the units `topology.brep_p1` .. `topology.brep_p10`.
//!
//! Upstream: `source/SMLib/src/SmBrep.cpp`, `source/SMLib/inc/SmBrep.h`.
//!
//! | Rust      | Upstream                                                        |
//! |-----------|-----------------------------------------------------------------|
//! | [`cutting`] | `SmBrepCutting`, `SmPlaneCutter`, `SmApiCut` (unit `topology.brep_cutting`) |
//! | [`local_operation`] | `LocalOperation`                                     |
//! | [`mirror`]| `Mirror` (unit `topology.brep_mirror`)                          |
//! | [`p1`]    | see the module                                                  |
//! | [`p2`]    | see the module                                                  |
//! | [`p4`]    | `~SmBrep`, `DeleteEdge`, `DeleteVertex`, `StitchFaces`, `ShrinkGeometry` |
//! | [`p5`]    | B-rep editing and transformation operations, part 5             |
//! | [`p6`]    | see the module                                                  |
//! | [`p7`]    | see the module                                                  |
//! | [`planar_section`] | `CreatePlanarSectionCurves` (unit `topology.brep_planar_section`) |
//! | [`primitive_outward`] | (not upstream) a primitive's volume sign from its closed form |
//! | [`p8`]    | making faces from surfaces and from loops of curves              |
//! | [`vertex_fans`] | `SplitVertexByFans`, `JoinVertexFans` (the fork's, `4ecfbab`) |
//! | [`p10`]   | `MakeTopologyFromData`, `ProjectAndTrim`, `RemoveAllTopology`, `TestClosureSplitRegion` (edge version) |
//! | [`is_outward_solid`] | (not upstream) a valid closed solid facing out             |
//!
//! Deviations: the B-rep records are the arenas of [`crate::topology::Brep`].
pub(crate) use ::solidcore_base::topology::brep::*;
pub(crate) use ::solidcore_geom::topology::brep::*;
pub(crate) use ::solidcore_geometry1::topology::brep::*;
pub(crate) use ::solidcore_geometry4::topology::brep::*;
pub(crate) use ::solidcore_geometry6::topology::brep::*;
pub(crate) use ::solidcore_geometry10::topology::brep::*;
pub(crate) use ::solidcore_brep1::topology::brep::*;
pub(crate) use ::solidcore_brep2::topology::brep::*;
pub(crate) use ::solidcore_brep3::topology::brep::*;
pub(crate) use ::solidcore_brep4::topology::brep::*;
pub(crate) use ::solidcore_brep5::topology::brep::*;
pub(crate) use ::solidcore_brep6::topology::brep::*;

pub mod cutting;
pub mod dome;
pub mod enclosing;
pub mod mirror;
pub mod p1;
pub mod p10;
pub(crate) mod p2 {
    pub(crate) use ::solidcore_brep1::topology::brep::p2::*;
    pub(crate) use ::solidcore_brep2::topology::brep::p2::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p2::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p2::*;
}
pub mod p3;
pub(crate) mod p4 {
    pub(crate) use ::solidcore_brep3::topology::brep::p4::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p4::*;
}
pub(crate) mod p5 {
    pub(crate) use ::solidcore_geometry4::topology::brep::p5::*;
    pub(crate) use ::solidcore_brep2::topology::brep::p5::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p5::*;
    pub(crate) use ::solidcore_brep4::topology::brep::p5::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p5::*;
}
pub(crate) mod p6 {
    pub(crate) use ::solidcore_brep2::topology::brep::p6::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p6::*;
    pub(crate) use ::solidcore_brep5::topology::brep::p6::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p6::*;
}
pub mod p7;
pub mod p8;
pub(crate) mod p9 {
    pub(crate) use ::solidcore_brep2::topology::brep::p9::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p9::*;
    pub(crate) use ::solidcore_brep4::topology::brep::p9::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p9::*;
}
pub(crate) mod planar_section {
    pub(crate) use ::solidcore_brep3::topology::brep::planar_section::*;
    pub(crate) use ::solidcore_brep6::topology::brep::planar_section::*;
}
pub mod primitive_outward;
pub mod seam_turn;
pub mod sheet;
pub mod side_extend;
pub mod trim_extend;
pub mod validation;

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::{create_parallel_projection_curves, edges, faces, regions, ParallelProjectionOptions};
pub use p10::make_topology_from_data;
pub(crate) use p10::merge_curves_on_surface_through_surface;
pub(crate) use p10::MakeTopologyOptions;
pub(crate) use p10::TopologyEnv;
pub(crate) use p10::HEALER_VERSION;
pub(crate) use p2::{
    create_missing_uv_trim_curves, is_manifold_solid, is_sheet, shell_vertices, ArenaNotifyState,
};
pub(crate) use p3::{
    api_brep_copy, delete_face, new_brep, orient_trimmed_surfaces, topology_ref,
    with_kernel_callbacks, DeleteFaceOptions,
};
pub(crate) use p4::stitch_faces;
pub(crate) use p5::{
    make_edge_in_face, remove_topological_edges_and_vertices, stitch_and_orient, EdgeInFace,
    StitchAndOrientOptions,
};
pub use p7::copy_faces;
pub use p8::create_face_from_surface;
pub use p8::create_faces_with_curves;
pub use p8::create_planar_face_with_3d_curves;
pub use p8::create_planar_faces_with_3d_curves;
pub(crate) use p8::FaceBuildEnv;
pub(crate) use p9::{make_vertex_loop, orient_sheet_surfaces, OrientSheetNote};

/// Whether `b` is a valid closed solid facing out (not upstream): one closed manifold solid
/// ([`is_manifold_solid`]), passed by the kernel's validity check (its pointer check and
/// `AssertValid`, [`validation::check_brep`] at `Level0`), and its volume proved positive by
/// its certified enclosure ([`crate::mass::enclosure::volume_sign`]; an undecided sign is
/// not).
///
/// The two guard the faceuse orientation together. A body with every face flipped
/// (`FlipFaceOrientation`, which leaves a face invalid) is still manifold and keeps a
/// positive volume (the integrator reads the loops and surfaces, not the uses' orientation):
/// the pointer check is what refuses it. A valid body turned inside out (its loops and
/// surfaces reversed with its uses) has a negative volume.
///
/// A sign the enclosure leaves undecided (its interval still holds 0 when refinement ends:
/// a gap between faces as large as the volume, or the cell budget spent) is "not a solid" on
/// purpose: a solid is what is proved one, so ops' `finish` refuses the body as
/// `NotSolidBecause(VolumeUndecided)`.
/// A body the enclosure cannot read at all is an error, not `false`: a face with no NURBS form
/// (an offset surface, as the offset of a round keeps; a curve-bounded or in-volume surface),
/// a face without trim loops, or weights not proved positive.
///
/// A region the kernel is unsure of is [`crate::SolidError::UnsureRegion`], not "not a solid":
/// the volume's sign would read it as void.
///
/// # Errors
///
/// Those of the manifold test, the validity check and the volume
/// ([`crate::mass::enclosure::volume_sign`]: [`crate::SolidError::Unsupported`] for a body
/// it cannot read); [`crate::SolidError::UnsureRegion`].
pub fn is_outward_solid(
    k: &mut crate::kernel::Kernel,
    b: &mut crate::topology::Brep,
) -> crate::Result<bool> {
    Ok(outward_solid_failure(k, b)?.is_none())
}

/// As [`is_outward_solid`], naming the test the body fails: `None` where it is a valid closed
/// solid facing out, else the first test that fails ([`SolidTest::NotManifold`],
/// [`SolidTest::PointersInvalid`], [`SolidTest::Invalid`], [`SolidTest::VolumeNegative`],
/// [`SolidTest::VolumeUndecided`]). The tests and their order are [`is_outward_solid`]'s.
///
/// # Errors
///
/// As [`is_outward_solid`].
pub fn outward_solid_failure(
    k: &mut crate::kernel::Kernel,
    b: &mut crate::topology::Brep,
) -> crate::Result<Option<SolidTest>> {
    if !is_manifold_solid(b)? {
        return Ok(Some(SolidTest::NotManifold));
    }
    valid_and_outward_failure(k, b)
}

/// The body check of `b` with `AssertValid`'s kink findings allowed: a curve kinked at an
/// interior knot, or a surface G1 or C0 discontinuous across a knot, decided by their reports'
/// typed codes ([`crate::geom::assert_array::labels::KINKS`]). A kink is a legitimate shape for
/// a face or edge: a control-point move kinks a circle's net at its joints (solidcraft#32569),
/// and a net given with a crease has one (solidcraft#32924). Any other `AssertValid` failure, or
/// a failed `AssertValid` with no failing report, is [`KinkedValidity::Invalid`]. The one
/// implementation of the rule, for a solid ([`solid_allowing_kinks_failure`]) and a sheet alike.
///
/// # Errors
///
/// The check's.
pub fn validity_allowing_kinks(
    k: &mut crate::kernel::Kernel,
    b: &mut crate::topology::Brep,
) -> crate::Result<KinkedValidity> {
    let c = validation::check_brep(k, b, validation::CheckLevel::Level0)?;
    // `AssertValid` does not run (`None`) where a pointer report failed
    if !c.pointers.is_passed() || c.assert_valid.is_none() {
        return Ok(KinkedValidity::PointersInvalid);
    }
    let failing: Vec<&crate::geom::assert_array::AssertReport> = c
        .reports
        .reports()
        .iter()
        .filter(|r| !r.ok && !r.is_warning())
        .collect();
    let (kinks, others): (Vec<_>, Vec<_>) = failing.into_iter().partition(|r| r.is_kink());
    let kinks: Vec<Finding> = kinks.into_iter().map(Finding::of).collect();
    if c.assert_valid == Some(true) {
        return Ok(KinkedValidity::Valid(kinks));
    }
    if kinks.is_empty() || !others.is_empty() {
        return Ok(KinkedValidity::Invalid(
            others.into_iter().map(Finding::of).collect(),
        ));
    }
    Ok(KinkedValidity::Valid(kinks))
}

/// As [`outward_solid_failure`], with `AssertValid`'s kink findings allowed
/// ([`validity_allowing_kinks`]). Any other `AssertValid` failure, or a failed `AssertValid`
/// with no failing report, is still [`SolidTest::Invalid`]; the other tests, and their order,
/// are [`outward_solid_failure`]'s.
///
/// # Errors
///
/// As [`outward_solid_failure`].
pub fn solid_allowing_kinks_failure(
    k: &mut crate::kernel::Kernel,
    b: &mut crate::topology::Brep,
) -> crate::Result<Option<SolidTest>> {
    if !is_manifold_solid(b)? {
        return Ok(Some(SolidTest::NotManifold));
    }
    match validity_allowing_kinks(k, b)? {
        KinkedValidity::PointersInvalid => return Ok(Some(SolidTest::PointersInvalid)),
        KinkedValidity::Invalid(_) => return Ok(Some(SolidTest::Invalid)),
        KinkedValidity::Valid(_) => {}
    }
    crate::mass::integrator::properties::no_unsure_region(b)?;
    Ok(match crate::mass::enclosure::volume_sign(k, b)? {
        crate::mass::enclosure::VolumeSign::Positive(_) => None,
        crate::mass::enclosure::VolumeSign::Negative(_) => Some(SolidTest::VolumeNegative),
        crate::mass::enclosure::VolumeSign::Undecided(_) => Some(SolidTest::VolumeUndecided),
    })
}

/// As [`is_outward_solid`], the body allowed to be closed solids touching along edges or at
/// vertices ([`crate::query::api_queries::brep_is_closed_touching_solids`]), as a boolean's
/// result may be.
///
/// # Errors
///
/// As [`is_outward_solid`], and those of the touching-solids test.
pub fn is_outward_touching_solids(
    k: &mut crate::kernel::Kernel,
    b: &mut crate::topology::Brep,
) -> crate::Result<bool> {
    Ok(outward_touching_solids_failure(k, b)?.is_none())
}

/// As [`is_outward_touching_solids`], naming the test the body fails:
/// [`SolidTest::NotClosedSolids`] for its topology test, else as [`outward_solid_failure`].
///
/// # Errors
///
/// As [`is_outward_touching_solids`].
pub fn outward_touching_solids_failure(
    k: &mut crate::kernel::Kernel,
    b: &mut crate::topology::Brep,
) -> crate::Result<Option<SolidTest>> {
    if !is_manifold_solid(b)? && !crate::query::api_queries::brep_is_closed_touching_solids(b)? {
        return Ok(Some(SolidTest::NotClosedSolids));
    }
    valid_and_outward_failure(k, b)
}

/// The validity check, no unsure region, and the volume's sign, for a closed body: the part
/// of [`is_outward_solid`] and [`is_outward_touching_solids`] after their topology tests,
/// which both share. `true` only where the check passes (pointers and `AssertValid`, at
/// `Level0`), no region is unsure, and the volume is proved positive. A caller that holds
/// this proof for a body it has not changed since may take it for the body again under the
/// same kernel settings (solidcore-ops' proof reuse, #14830).
///
/// # Errors
///
/// As [`is_outward_solid`]'s, after its manifold test.
pub fn is_valid_and_outward(
    k: &mut crate::kernel::Kernel,
    b: &mut crate::topology::Brep,
) -> crate::Result<bool> {
    Ok(valid_and_outward_failure(k, b)?.is_none())
}

/// As [`is_valid_and_outward`], naming the test the body fails: [`SolidTest::PointersInvalid`],
/// [`SolidTest::Invalid`], [`SolidTest::VolumeNegative`] or [`SolidTest::VolumeUndecided`], in
/// that order; `None` where every one passes.
///
/// # Errors
///
/// As [`is_valid_and_outward`].
pub fn valid_and_outward_failure(
    k: &mut crate::kernel::Kernel,
    b: &mut crate::topology::Brep,
) -> crate::Result<Option<SolidTest>> {
    if let Some(test) = validity_failure(k, b)? {
        return Ok(Some(test));
    }
    crate::mass::integrator::properties::no_unsure_region(b)?;
    Ok(match crate::mass::enclosure::volume_sign(k, b)? {
        crate::mass::enclosure::VolumeSign::Positive(_) => None,
        crate::mass::enclosure::VolumeSign::Negative(_) => Some(SolidTest::VolumeNegative),
        crate::mass::enclosure::VolumeSign::Undecided(_) => Some(SolidTest::VolumeUndecided),
    })
}

/// The validity check alone, the first tests of [`valid_and_outward_failure`]:
/// [`SolidTest::PointersInvalid`] where the pointer check fails or leaves `AssertValid` unrun,
/// [`SolidTest::Invalid`] where `AssertValid` fails (at `Level0`), `None` where both pass. No
/// volume is computed, so its sign never decides the answer.
///
/// # Errors
///
/// The validity check's.
pub fn validity_failure(
    k: &mut crate::kernel::Kernel,
    b: &mut crate::topology::Brep,
) -> crate::Result<Option<SolidTest>> {
    let c = validation::check_brep(k, b, validation::CheckLevel::Level0)?;
    // `AssertValid` does not run (`None`) where a pointer report failed
    if !c.pointers.is_passed() || c.assert_valid.is_none() {
        return Ok(Some(SolidTest::PointersInvalid));
    }
    Ok((c.assert_valid != Some(true)).then_some(SolidTest::Invalid))
}
