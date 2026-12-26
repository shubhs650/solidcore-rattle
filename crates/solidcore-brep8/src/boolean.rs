// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::boolean::*;
pub(crate) use ::solidcore_brep2::boolean::*;
pub(crate) use ::solidcore_brep3::boolean::*;
pub(crate) use ::solidcore_brep4::boolean::*;
pub(crate) use ::solidcore_brep5::boolean::*;
pub(crate) use ::solidcore_brep6::boolean::*;
pub(crate) use ::solidcore_brep7::boolean::*;

pub(crate) mod apart {
    pub(crate) use ::solidcore_brep5::boolean::apart::*;
    pub(crate) use ::solidcore_brep7::boolean::apart::*;
}
pub mod api_brep;
pub mod edge_history;
pub mod merge;
pub(crate) mod operand_tolerances {
    pub(crate) use ::solidcore_brep5::boolean::operand_tolerances::*;
    pub(crate) use ::solidcore_brep7::boolean::operand_tolerances::*;
}
pub(crate) mod topology_intersector {
    pub(crate) use ::solidcore_brep2::boolean::topology_intersector::*;
    pub(crate) use ::solidcore_brep3::boolean::topology_intersector::*;
    pub(crate) use ::solidcore_brep4::boolean::topology_intersector::*;
    pub(crate) use ::solidcore_brep5::boolean::topology_intersector::*;
    pub(crate) use ::solidcore_brep6::boolean::topology_intersector::*;
    pub(crate) use ::solidcore_brep7::boolean::topology_intersector::*;
    pub(crate) mod coincident_strip {
        pub(crate) use ::solidcore_brep4::boolean::topology_intersector::coincident_strip::*;
        pub(crate) use ::solidcore_brep5::boolean::topology_intersector::coincident_strip::*;
        pub(crate) use ::solidcore_brep7::boolean::topology_intersector::coincident_strip::*;
    }
    pub(crate) mod curved_strip {
        pub(crate) use ::solidcore_brep5::boolean::topology_intersector::curved_strip::*;
        pub(crate) use ::solidcore_brep7::boolean::topology_intersector::curved_strip::*;
    }
    pub(crate) mod duplicate_edge_run {
        pub(crate) use ::solidcore_brep5::boolean::topology_intersector::duplicate_edge_run::*;
        pub(crate) use ::solidcore_brep7::boolean::topology_intersector::duplicate_edge_run::*;
    }
    pub(crate) mod edge_along_face {
        pub(crate) use ::solidcore_brep5::boolean::topology_intersector::edge_along_face::*;
        pub(crate) use ::solidcore_brep7::boolean::topology_intersector::edge_along_face::*;
    }
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_brep2::boolean::topology_intersector::p1::*;
        pub(crate) use ::solidcore_brep3::boolean::topology_intersector::p1::*;
        pub(crate) use ::solidcore_brep4::boolean::topology_intersector::p1::*;
        pub(crate) use ::solidcore_brep6::boolean::topology_intersector::p1::*;
        pub(crate) use ::solidcore_brep7::boolean::topology_intersector::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_brep3::boolean::topology_intersector::p2::*;
        pub(crate) use ::solidcore_brep4::boolean::topology_intersector::p2::*;
        pub(crate) use ::solidcore_brep5::boolean::topology_intersector::p2::*;
        pub(crate) use ::solidcore_brep6::boolean::topology_intersector::p2::*;
        pub(crate) use ::solidcore_brep7::boolean::topology_intersector::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_brep3::boolean::topology_intersector::p3::*;
        pub(crate) use ::solidcore_brep6::boolean::topology_intersector::p3::*;
        pub(crate) use ::solidcore_brep7::boolean::topology_intersector::p3::*;
    }
    pub(crate) mod seam_straddle {
        pub(crate) use ::solidcore_brep5::boolean::topology_intersector::seam_straddle::*;
        pub(crate) use ::solidcore_brep7::boolean::topology_intersector::seam_straddle::*;
    }
}
