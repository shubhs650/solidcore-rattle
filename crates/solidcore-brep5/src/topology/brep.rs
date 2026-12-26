// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep` has in this crate, besides all that the crates below have under this name.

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

pub mod cavity_shells;
pub mod cutting;
pub mod dome;
pub mod enclosing;
pub mod mirror;
pub mod p1;
pub(crate) mod p10 {
    pub(crate) use ::solidcore_brep2::topology::brep::p10::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p10::*;
    pub(crate) use ::solidcore_brep4::topology::brep::p10::*;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_brep1::topology::brep::p2::*;
    pub(crate) use ::solidcore_brep2::topology::brep::p2::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p2::*;
}
pub(crate) mod p3 {
    pub(crate) use ::solidcore_geometry6::topology::brep::p3::*;
    pub(crate) use ::solidcore_geometry10::topology::brep::p3::*;
    pub(crate) use ::solidcore_brep1::topology::brep::p3::*;
    pub(crate) use ::solidcore_brep2::topology::brep::p3::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p3::*;
    pub(crate) use ::solidcore_brep4::topology::brep::p3::*;
}
pub(crate) mod p5 {
    pub(crate) use ::solidcore_geometry4::topology::brep::p5::*;
    pub(crate) use ::solidcore_brep2::topology::brep::p5::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p5::*;
    pub(crate) use ::solidcore_brep4::topology::brep::p5::*;
}
pub mod p6;
pub mod p7;
pub mod p8;
pub(crate) mod p9 {
    pub(crate) use ::solidcore_brep2::topology::brep::p9::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p9::*;
    pub(crate) use ::solidcore_brep4::topology::brep::p9::*;
}
pub mod seam_turn;
pub mod sheet;
pub mod side_extend;
pub mod trim_extend;
pub mod validation;

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::edges;
pub(crate) use p1::faces;
pub(crate) use p1::regions;
pub(crate) use p1::ParallelProjectionOptions;
pub(crate) use p10::MakeTopologyOptions;
pub(crate) use p10::TopologyEnv;
pub(crate) use p10::HEALER_VERSION;
pub(crate) use p2::{
    create_missing_uv_trim_curves, is_manifold_solid, is_sheet, shell_vertices, ArenaNotifyState,
};
pub(crate) use p3::api_brep_copy;
pub(crate) use p3::delete_face;
pub(crate) use p3::new_brep;
pub(crate) use p3::topology_ref;
pub(crate) use p3::with_kernel_callbacks;
pub(crate) use p3::DeleteFaceOptions;
pub(crate) use p5::EdgeInFace;
pub(crate) use p5::StitchAndOrientOptions;
pub(crate) use p8::FaceBuildEnv;
pub(crate) use p9::{make_vertex_loop, orient_sheet_surfaces, OrientSheetNote};

/// Which test a body fails to be a closed solid facing out ([`outward_solid_failure`] and its
/// siblings), in the order the tests run: the first one that fails is the one named. More tests
/// may be named, so a caller outside the kernel matches it with a wildcard or says it by its
/// `Display`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolidTest {
    /// The body is not one closed manifold solid ([`is_manifold_solid`]).
    NotManifold,
    /// The body is neither one closed manifold solid nor closed solids touching along edges or
    /// at vertices ([`crate::query::api_queries::brep_is_closed_touching_solids`]): the test of
    /// [`is_outward_touching_solids`].
    NotClosedSolids,
    /// The validity check's pointer check failed ([`validation::check_brep`] at `Level0`: its
    /// status, or a report that leaves `AssertValid` unrun): a body with every face flipped
    /// (`FlipFaceOrientation`), or a vertex whose tolerance is 1000 times the body's.
    PointersInvalid,
    /// The pointer check passed but the validity check's `AssertValid` did not: a B-spline
    /// face whose surface has an internal pole, for one.
    Invalid,
    /// A loop's certified area leaves its orientation undecided. No test of the solid check
    /// decides a loop's orientation by its area yet, so none of the checks here returns it;
    /// it is named so a caller's match already covers it when one does.
    LoopOrientationUndecided,
    /// The volume's certified enclosure lies below 0: the body is proved inside out.
    VolumeNegative,
    /// The volume's certified enclosure still holds 0 when refinement ends: its sign is not
    /// proved ([`crate::mass::enclosure::VolumeSign::Undecided`]).
    VolumeUndecided,
}

impl core::fmt::Display for SolidTest {
    /// What the body fails, as a clause: "it is inside out".
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            SolidTest::NotManifold => "it is not one closed manifold solid",
            SolidTest::NotClosedSolids => {
                "it is not closed solids, even ones touching along edges or at vertices"
            }
            SolidTest::PointersInvalid => "its pointer check fails",
            SolidTest::Invalid => "its validity check fails",
            SolidTest::LoopOrientationUndecided => "a loop's orientation is undecided",
            SolidTest::VolumeNegative => "it is inside out",
            SolidTest::VolumeUndecided => "its volume's sign is undecided",
        })
    }
}

/// One `AssertValid` finding by its label's typed code: `(type code, list index, test index)`
/// ([`crate::geom::assert_array::labels`]) and the label's short name, for a refusal to say
/// which check failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Finding {
    /// The label's `(type code, list index, test index)`.
    pub code: (i64, u64, u64),
    /// The label's short name (`m_pName`), `"?"` for a code with no label.
    pub name: &'static str,
}

impl Finding {
    pub fn of(r: &crate::geom::assert_array::AssertReport) -> Self {
        let name = crate::geom::assert_array::labels::label_list(r.reporting_type, r.list_index)
            .get(usize::try_from(r.test_index).unwrap_or(usize::MAX))
            .map_or("?", |l| l.name);
        Finding {
            code: (r.reporting_type, r.list_index, r.test_index),
            name,
        }
    }
}

/// What the body check (`check_brep` at level 0) finds of a body, kinks allowed
/// ([`validity_allowing_kinks`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum KinkedValidity {
    /// The pointer check failed, so `AssertValid` did not run.
    PointersInvalid,
    /// `AssertValid` failed with these findings that are not kinks (empty: it failed with no
    /// failing report).
    Invalid(Vec<Finding>),
    /// Valid but for these kink findings (none where `AssertValid` passed).
    Valid(Vec<Finding>),
}
