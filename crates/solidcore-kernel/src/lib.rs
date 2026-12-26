// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! # solidcore
//!
//! A boundary-representation (B-rep) solid modeling kernel in safe Rust: a port of
//! NVIDIA's SMLib (`source/SMLib` and `source/SM_API` of
//! <https://github.com/NVIDIA-Omniverse/usd-brep>, commit `c9c5979`, Apache-2.0).
//!
//! Solids are exact: topology (shells, faces, loops, edges, vertices) is bound to
//! analytic and NURBS geometry. Every ported unit is checked side by side against the
//! upstream C++ through `solidcore-ffi`: identical topology and values within `1e-9`
//! relative.
//!
//! ## Design
//!
//! - **No global state.** All tolerances, the deterministic RNG and caches live in a
//!   [`Kernel`] value that is passed to operations (upstream's `SmContext`).
//! - **Arena topology.** A [`Brep`] owns flat arenas of records addressed by typed ids
//!   ([`FaceId`], [`EdgeId`], ...), never pointers.
//! - **Errors are values.** Every fallible operation returns [`Result`] with a
//!   [`SolidError`] naming the operation and entity involved; library code never panics
//!   on input-derived data.
//! - **Deterministic and portable.** No clock, no address-dependent ordering, no
//!   `unsafe`; builds for `wasm32-unknown-unknown`.
//!
//! ## Public paths
//!
//! Consumer entry points are explicitly re-exported from their named modules, for
//! example [`topology::brep::faces`], [`topology::face::uv_domain`] and
//! [`blend::fillet_law::FilletLaw`]. These paths are the supported API and
//! remain available when implementation partitions change. Numbered `p1`, `p2`,
//! etc. modules remain public for compatibility; prefer the named-module exports
//! for new code. A stable path does not imply that every algorithm branch is
//! implemented; operations retain their documented errors and limitations.
//!
//! ## Modules
//!
//! Foundation: [`math`], [`error`], [`kernel`], [`limits`], [`topology`], [`geom`]. Algorithm layers (filled
//! in as units are ported, see the port's unit plan): [`nurbs`], [`curve`],
//! [`surface`], [`intersect`], [`boolean`], [`blend`], [`offset`], [`heal`], [`mass`],
//! [`query`], [`sweep`], [`primitive`]; [`dogbone`], the reliefs a router cuts into inside corners.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_base::*;
pub use ::solidcore_geom::*;
pub use ::solidcore_geometry1::*;
pub use ::solidcore_geometry2::*;
pub use ::solidcore_geometry3::*;
pub use ::solidcore_geometry4::*;
pub use ::solidcore_geometry5::*;
pub use ::solidcore_geometry6::*;
pub use ::solidcore_geometry7::*;
pub use ::solidcore_geometry8::*;
pub use ::solidcore_geometry9::*;
pub use ::solidcore_geometry10::*;
pub use ::solidcore_intersect::*;
pub use ::solidcore_brep1::*;
pub use ::solidcore_brep2::*;
pub use ::solidcore_brep3::*;
pub use ::solidcore_brep4::*;
pub use ::solidcore_brep5::*;
pub use ::solidcore_brep6::*;
pub use ::solidcore_brep7::*;
pub use ::solidcore_brep8::*;

#[cfg(any(test, feature = "test-support"))]
pub mod error;
#[cfg(not(any(test, feature = "test-support")))]
pub mod error {
    pub use ::solidcore_base::error::*;
    pub mod blend {
        pub use ::solidcore_base::error::blend::*;
        pub use no_room::FitKind;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod kernel;
#[cfg(not(any(test, feature = "test-support")))]
pub mod kernel {
    pub use ::solidcore_base::kernel::*;
    pub use ::solidcore_geometry4::kernel::*;
    pub use ::solidcore_geometry6::kernel::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod limits;
#[cfg(any(test, feature = "test-support"))]
pub mod math;
#[cfg(not(any(test, feature = "test-support")))]
pub mod math {
    pub use ::solidcore_base::math::*;
    pub use ::solidcore_geom::math::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod topology;
#[cfg(not(any(test, feature = "test-support")))]
pub mod topology {
    pub use ::solidcore_base::topology::*;
    pub use ::solidcore_geom::topology::*;
    pub use ::solidcore_geometry1::topology::*;
    pub use ::solidcore_geometry3::topology::*;
    pub use ::solidcore_geometry4::topology::*;
    pub use ::solidcore_geometry5::topology::*;
    pub use ::solidcore_geometry6::topology::*;
    pub use ::solidcore_geometry7::topology::*;
    pub use ::solidcore_geometry8::topology::*;
    pub use ::solidcore_geometry10::topology::*;
    pub use ::solidcore_brep1::topology::*;
    pub use ::solidcore_brep2::topology::*;
    pub use ::solidcore_brep3::topology::*;
    pub use ::solidcore_brep4::topology::*;
    pub use ::solidcore_brep5::topology::*;
    pub use ::solidcore_brep6::topology::*;
    pub use ::solidcore_brep7::topology::*;
    pub use ::solidcore_brep8::topology::*;
    pub mod api_files {
        pub use ::solidcore_brep5::topology::api_files::*;
        pub use ::solidcore_brep7::topology::api_files::*;
    }
    pub mod api_projection {
        pub use ::solidcore_brep4::topology::api_projection::*;
        pub use ::solidcore_brep7::topology::api_projection::*;
    }
    pub mod brep {
        pub use ::solidcore_base::topology::brep::*;
        pub use ::solidcore_geom::topology::brep::*;
        pub use ::solidcore_geometry1::topology::brep::*;
        pub use ::solidcore_geometry4::topology::brep::*;
        pub use ::solidcore_geometry6::topology::brep::*;
        pub use ::solidcore_geometry10::topology::brep::*;
        pub use ::solidcore_brep1::topology::brep::*;
        pub use ::solidcore_brep2::topology::brep::*;
        pub use ::solidcore_brep3::topology::brep::*;
        pub use ::solidcore_brep4::topology::brep::*;
        pub use ::solidcore_brep5::topology::brep::*;
        pub use ::solidcore_brep6::topology::brep::*;
        pub use ::solidcore_brep7::topology::brep::*;
        pub use ::solidcore_brep8::topology::brep::*;
        pub mod cutting {
            pub use ::solidcore_brep5::topology::brep::cutting::*;
            pub use ::solidcore_brep6::topology::brep::cutting::*;
            pub use ::solidcore_brep7::topology::brep::cutting::*;
        }
        pub mod dome {
            pub use ::solidcore_base::topology::brep::dome::*;
            pub use ::solidcore_brep5::topology::brep::dome::*;
            pub use ::solidcore_brep7::topology::brep::dome::*;
            pub use crate::error::dome::DomeRefusal;
            pub use crate::error::dome::DomeShape;
        }
        pub mod enclosing {
            pub use ::solidcore_brep5::topology::brep::enclosing::*;
            pub use ::solidcore_brep7::topology::brep::enclosing::*;
        }
        pub mod mirror {
            pub use ::solidcore_brep5::topology::brep::mirror::*;
            pub use ::solidcore_brep7::topology::brep::mirror::*;
        }
        pub mod p1 {
            pub use ::solidcore_geometry4::topology::brep::p1::*;
            pub use ::solidcore_geometry6::topology::brep::p1::*;
            pub use ::solidcore_brep1::topology::brep::p1::*;
            pub use ::solidcore_brep2::topology::brep::p1::*;
            pub use ::solidcore_brep3::topology::brep::p1::*;
            pub use ::solidcore_brep5::topology::brep::p1::*;
            pub use ::solidcore_brep6::topology::brep::p1::*;
            pub use ::solidcore_brep7::topology::brep::p1::*;
        }
        pub mod p10 {
            pub use ::solidcore_brep2::topology::brep::p10::*;
            pub use ::solidcore_brep3::topology::brep::p10::*;
            pub use ::solidcore_brep4::topology::brep::p10::*;
            pub use ::solidcore_brep6::topology::brep::p10::*;
            pub use ::solidcore_brep7::topology::brep::p10::*;
        }
        pub mod p2 {
            pub use ::solidcore_brep1::topology::brep::p2::*;
            pub use ::solidcore_brep2::topology::brep::p2::*;
            pub use ::solidcore_brep3::topology::brep::p2::*;
            pub use ::solidcore_brep6::topology::brep::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry6::topology::brep::p3::*;
            pub use ::solidcore_geometry10::topology::brep::p3::*;
            pub use ::solidcore_brep1::topology::brep::p3::*;
            pub use ::solidcore_brep2::topology::brep::p3::*;
            pub use ::solidcore_brep3::topology::brep::p3::*;
            pub use ::solidcore_brep4::topology::brep::p3::*;
            pub use ::solidcore_brep6::topology::brep::p3::*;
            pub use ::solidcore_brep7::topology::brep::p3::*;
        }
        pub mod p4 {
            pub use ::solidcore_brep3::topology::brep::p4::*;
            pub use ::solidcore_brep6::topology::brep::p4::*;
        }
        pub mod p5 {
            pub use ::solidcore_geometry4::topology::brep::p5::*;
            pub use ::solidcore_brep2::topology::brep::p5::*;
            pub use ::solidcore_brep3::topology::brep::p5::*;
            pub use ::solidcore_brep4::topology::brep::p5::*;
            pub use ::solidcore_brep6::topology::brep::p5::*;
        }
        pub mod p6 {
            pub use ::solidcore_brep2::topology::brep::p6::*;
            pub use ::solidcore_brep3::topology::brep::p6::*;
            pub use ::solidcore_brep5::topology::brep::p6::*;
            pub use ::solidcore_brep6::topology::brep::p6::*;
        }
        pub mod p7 {
            pub use ::solidcore_brep3::topology::brep::p7::*;
            pub use ::solidcore_brep5::topology::brep::p7::*;
            pub use ::solidcore_brep6::topology::brep::p7::*;
            pub use ::solidcore_brep7::topology::brep::p7::*;
        }
        pub mod p8 {
            pub use ::solidcore_brep4::topology::brep::p8::*;
            pub use ::solidcore_brep5::topology::brep::p8::*;
            pub use ::solidcore_brep7::topology::brep::p8::*;
        }
        pub mod p9 {
            pub use ::solidcore_brep2::topology::brep::p9::*;
            pub use ::solidcore_brep3::topology::brep::p9::*;
            pub use ::solidcore_brep4::topology::brep::p9::*;
            pub use ::solidcore_brep6::topology::brep::p9::*;
        }
        pub mod planar_section {
            pub use ::solidcore_brep3::topology::brep::planar_section::*;
            pub use ::solidcore_brep6::topology::brep::planar_section::*;
        }
        pub mod primitive_outward {
            pub use ::solidcore_brep4::topology::brep::primitive_outward::*;
            pub use ::solidcore_brep7::topology::brep::primitive_outward::*;
        }
        pub mod seam_turn {
            pub use ::solidcore_brep5::topology::brep::seam_turn::*;
            pub use ::solidcore_brep7::topology::brep::seam_turn::*;
        }
        pub mod sheet {
            pub use ::solidcore_brep5::topology::brep::sheet::*;
            pub use ::solidcore_brep7::topology::brep::sheet::*;
        }
        pub mod side_extend {
            pub use ::solidcore_brep5::topology::brep::side_extend::*;
            pub use ::solidcore_brep7::topology::brep::side_extend::*;
        }
        pub mod trim_extend {
            pub use ::solidcore_brep4::topology::brep::trim_extend::*;
            pub use ::solidcore_brep5::topology::brep::trim_extend::*;
            pub use ::solidcore_brep6::topology::brep::trim_extend::*;
            pub use ::solidcore_brep7::topology::brep::trim_extend::*;
            pub use ::solidcore_brep8::topology::brep::trim_extend::*;
            pub mod curved {
                pub use ::solidcore_brep5::topology::brep::trim_extend::curved::*;
                pub use ::solidcore_brep7::topology::brep::trim_extend::curved::*;
            }
        }
        pub mod validation {
            pub use ::solidcore_geom::topology::brep::validation::*;
            pub use ::solidcore_geometry1::topology::brep::validation::*;
            pub use ::solidcore_brep1::topology::brep::validation::*;
            pub use ::solidcore_brep2::topology::brep::validation::*;
            pub use ::solidcore_brep3::topology::brep::validation::*;
            pub use ::solidcore_brep4::topology::brep::validation::*;
            pub use ::solidcore_brep5::topology::brep::validation::*;
            pub use ::solidcore_brep6::topology::brep::validation::*;
            pub use ::solidcore_brep7::topology::brep::validation::*;
            pub mod assert_valid {
                pub use ::solidcore_geom::topology::brep::validation::assert_valid::*;
                pub use ::solidcore_brep1::topology::brep::validation::assert_valid::*;
                pub use ::solidcore_brep2::topology::brep::validation::assert_valid::*;
                pub use ::solidcore_brep3::topology::brep::validation::assert_valid::*;
                pub use ::solidcore_brep4::topology::brep::validation::assert_valid::*;
                pub use ::solidcore_brep6::topology::brep::validation::assert_valid::*;
                pub use ::solidcore_brep7::topology::brep::validation::assert_valid::*;
                pub mod brep {
                    pub use ::solidcore_brep3::topology::brep::validation::assert_valid::brep::*;
                    pub use ::solidcore_brep4::topology::brep::validation::assert_valid::brep::*;
                    pub use ::solidcore_brep7::topology::brep::validation::assert_valid::brep::*;
                }
                pub mod edge {
                    pub use ::solidcore_brep2::topology::brep::validation::assert_valid::edge::*;
                    pub use ::solidcore_brep3::topology::brep::validation::assert_valid::edge::*;
                }
                pub mod face {
                    pub use ::solidcore_brep4::topology::brep::validation::assert_valid::face::*;
                    pub use ::solidcore_brep6::topology::brep::validation::assert_valid::face::*;
                }
                pub mod seams {
                    pub use ::solidcore_brep2::topology::brep::validation::assert_valid::seams::*;
                    pub use ::solidcore_brep3::topology::brep::validation::assert_valid::seams::*;
                    pub use ::solidcore_brep6::topology::brep::validation::assert_valid::seams::*;
                }
            }
            pub mod pointers {
                pub use ::solidcore_brep1::topology::brep::validation::pointers::*;
                pub use ::solidcore_brep2::topology::brep::validation::pointers::*;
            }
            pub mod soundness {
                pub use ::solidcore_brep5::topology::brep::validation::soundness::*;
                pub use ::solidcore_brep7::topology::brep::validation::soundness::*;
            }
            pub mod spatial {
                pub use ::solidcore_geometry1::topology::brep::validation::spatial::*;
                pub use ::solidcore_brep1::topology::brep::validation::spatial::*;
            }
            pub mod wide_vertices {
                pub use ::solidcore_brep3::topology::brep::validation::wide_vertices::*;
                pub use ::solidcore_brep4::topology::brep::validation::wide_vertices::*;
            }
        }
    }
    pub mod brep_cache {
        pub use ::solidcore_geometry3::topology::brep_cache::*;
        pub use ::solidcore_brep2::topology::brep_cache::*;
    }
    pub mod brep_constructor {
        pub use ::solidcore_geometry5::topology::brep_constructor::*;
        pub use ::solidcore_geometry10::topology::brep_constructor::*;
        pub use ::solidcore_brep4::topology::brep_constructor::*;
        pub use ::solidcore_brep6::topology::brep_constructor::*;
    }
    pub mod brep_data {
        pub use ::solidcore_base::topology::brep_data::*;
        pub use ::solidcore_brep2::topology::brep_data::*;
        pub use ::solidcore_brep4::topology::brep_data::*;
    }
    pub mod edge {
        pub use ::solidcore_base::topology::edge::*;
        pub use ::solidcore_geometry3::topology::edge::*;
        pub use ::solidcore_geometry4::topology::edge::*;
        pub use ::solidcore_geometry6::topology::edge::*;
        pub use ::solidcore_brep1::topology::edge::*;
        pub use ::solidcore_brep2::topology::edge::*;
    }
    pub mod edgeuse {
        pub use ::solidcore_geometry4::topology::edgeuse::*;
        pub use ::solidcore_geometry6::topology::edgeuse::*;
        pub use ::solidcore_geometry7::topology::edgeuse::*;
        pub use ::solidcore_geometry8::topology::edgeuse::*;
        pub use ::solidcore_brep1::topology::edgeuse::*;
        pub use ::solidcore_brep2::topology::edgeuse::*;
        pub mod p1 {
            pub use ::solidcore_geometry4::topology::edgeuse::p1::*;
            pub use ::solidcore_geometry6::topology::edgeuse::p1::*;
            pub use ::solidcore_geometry8::topology::edgeuse::p1::*;
            pub use ::solidcore_brep1::topology::edgeuse::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry4::topology::edgeuse::p2::*;
            pub use ::solidcore_geometry6::topology::edgeuse::p2::*;
            pub use ::solidcore_geometry8::topology::edgeuse::p2::*;
            pub use ::solidcore_brep1::topology::edgeuse::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry4::topology::edgeuse::p3::*;
            pub use ::solidcore_geometry6::topology::edgeuse::p3::*;
            pub use ::solidcore_geometry7::topology::edgeuse::p3::*;
            pub use ::solidcore_geometry8::topology::edgeuse::p3::*;
            pub use ::solidcore_brep1::topology::edgeuse::p3::*;
            pub use ::solidcore_brep2::topology::edgeuse::p3::*;
        }
    }
    pub mod face {
        pub use ::solidcore_base::topology::face::*;
        pub use ::solidcore_geometry1::topology::face::*;
        pub use ::solidcore_geometry3::topology::face::*;
        pub use ::solidcore_geometry4::topology::face::*;
        pub use ::solidcore_geometry6::topology::face::*;
        pub use ::solidcore_geometry7::topology::face::*;
        pub use ::solidcore_geometry8::topology::face::*;
        pub use ::solidcore_brep1::topology::face::*;
        pub use ::solidcore_brep2::topology::face::*;
        pub use ::solidcore_brep3::topology::face::*;
        pub use ::solidcore_brep5::topology::face::*;
        pub use ::solidcore_brep6::topology::face::*;
        pub use ::solidcore_brep8::topology::face::*;
        pub mod curve_on {
            pub use ::solidcore_brep5::topology::face::curve_on::*;
            pub use ::solidcore_brep8::topology::face::curve_on::*;
        }
        pub mod p1 {
            pub use ::solidcore_geometry1::topology::face::p1::*;
            pub use ::solidcore_brep1::topology::face::p1::*;
            pub use ::solidcore_brep2::topology::face::p1::*;
            pub use ::solidcore_brep3::topology::face::p1::*;
            pub use ::solidcore_brep6::topology::face::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_base::topology::face::p2::*;
            pub use ::solidcore_geometry3::topology::face::p2::*;
            pub use ::solidcore_geometry4::topology::face::p2::*;
            pub use ::solidcore_geometry6::topology::face::p2::*;
            pub use ::solidcore_geometry8::topology::face::p2::*;
            pub use ::solidcore_brep1::topology::face::p2::*;
            pub use ::solidcore_brep2::topology::face::p2::*;
            pub use ::solidcore_brep3::topology::face::p2::*;
            pub use ::solidcore_brep6::topology::face::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry1::topology::face::p3::*;
            pub use ::solidcore_geometry4::topology::face::p3::*;
            pub use ::solidcore_geometry6::topology::face::p3::*;
            pub use ::solidcore_geometry7::topology::face::p3::*;
            pub use ::solidcore_geometry8::topology::face::p3::*;
            pub use ::solidcore_brep1::topology::face::p3::*;
            pub use ::solidcore_brep3::topology::face::p3::*;
            pub use ::solidcore_brep6::topology::face::p3::*;
        }
        pub mod p4 {
            pub use ::solidcore_geometry4::topology::face::p4::*;
            pub use ::solidcore_geometry6::topology::face::p4::*;
            pub use ::solidcore_brep1::topology::face::p4::*;
            pub use ::solidcore_brep3::topology::face::p4::*;
            pub use ::solidcore_brep5::topology::face::p4::*;
            pub use ::solidcore_brep6::topology::face::p4::*;
        }
    }
    pub mod geometry_write {
        pub use ::solidcore_geometry4::topology::geometry_write::*;
        pub use ::solidcore_geometry5::topology::geometry_write::*;
        pub use ::solidcore_geometry6::topology::geometry_write::*;
        pub use ::solidcore_brep1::topology::geometry_write::*;
    }
    pub mod integrity {
        pub use ::solidcore_geometry6::topology::integrity::*;
        pub use ::solidcore_brep1::topology::integrity::*;
    }
    pub mod loopuse {
        pub use ::solidcore_geometry4::topology::loopuse::*;
        pub use ::solidcore_geometry6::topology::loopuse::*;
        pub use ::solidcore_geometry7::topology::loopuse::*;
        pub use ::solidcore_geometry8::topology::loopuse::*;
        pub use ::solidcore_brep1::topology::loopuse::*;
    }
    pub mod part_file {
        pub use ::solidcore_brep3::topology::part_file::*;
        pub use ::solidcore_brep7::topology::part_file::*;
    }
    pub mod proto_topology {
        pub use ::solidcore_geometry1::topology::proto_topology::*;
        pub use ::solidcore_brep1::topology::proto_topology::*;
        pub use ::solidcore_brep3::topology::proto_topology::*;
        pub use ::solidcore_brep4::topology::proto_topology::*;
        pub use ::solidcore_brep5::topology::proto_topology::*;
        pub use ::solidcore_brep6::topology::proto_topology::*;
        pub mod p1 {
            pub use ::solidcore_geometry1::topology::proto_topology::p1::*;
            pub use ::solidcore_brep1::topology::proto_topology::p1::*;
            pub use ::solidcore_brep3::topology::proto_topology::p1::*;
            pub use ::solidcore_brep4::topology::proto_topology::p1::*;
            pub use ::solidcore_brep5::topology::proto_topology::p1::*;
            pub use ::solidcore_brep6::topology::proto_topology::p1::*;
            pub mod api_transform {
                pub use ::solidcore_brep4::topology::proto_topology::p1::api_transform::*;
                pub use ::solidcore_brep5::topology::proto_topology::p1::api_transform::*;
            }
            pub mod owning_topology {
                pub use ::solidcore_geometry1::topology::proto_topology::p1::owning_topology::*;
                pub use ::solidcore_brep1::topology::proto_topology::p1::owning_topology::*;
            }
            pub mod proto {
                pub use ::solidcore_brep3::topology::proto_topology::p1::proto::*;
                pub use ::solidcore_brep4::topology::proto_topology::p1::proto::*;
                pub use ::solidcore_brep5::topology::proto_topology::p1::proto::*;
                pub use ::solidcore_brep6::topology::proto_topology::p1::proto::*;
            }
            pub use proto::EdgeDefId;
            pub use proto::ProtoEdgeId;
            pub use proto::ProtoFaceId;
            pub use proto::ProtoVertexId;
            pub use proto::VertexDefId;
        }
        pub mod p2 {
            pub use ::solidcore_brep3::topology::proto_topology::p2::*;
            pub use ::solidcore_brep4::topology::proto_topology::p2::*;
            pub use ::solidcore_brep5::topology::proto_topology::p2::*;
            pub use ::solidcore_brep6::topology::proto_topology::p2::*;
            pub mod imprint_ends {
                pub use ::solidcore_brep4::topology::proto_topology::p2::imprint_ends::*;
                pub use ::solidcore_brep6::topology::proto_topology::p2::imprint_ends::*;
            }
        }
        pub mod p3 {
            pub use ::solidcore_brep4::topology::proto_topology::p3::*;
            pub use ::solidcore_brep5::topology::proto_topology::p3::*;
            pub use ::solidcore_brep6::topology::proto_topology::p3::*;
        }
        pub use p1::EdgeDefId;
        pub use p1::ProtoEdgeId;
        pub use p1::ProtoFaceId;
        pub use p1::ProtoVertexId;
        pub use p1::VertexDefId;
    }
    pub mod shell {
        pub use ::solidcore_base::topology::shell::*;
        pub use ::solidcore_geometry4::topology::shell::*;
        pub use ::solidcore_geometry6::topology::shell::*;
        pub use ::solidcore_brep1::topology::shell::*;
        pub use ::solidcore_brep2::topology::shell::*;
        pub use ::solidcore_brep3::topology::shell::*;
        pub use ::solidcore_brep5::topology::shell::*;
        pub use ::solidcore_brep6::topology::shell::*;
    }
    pub mod topology {
        pub use ::solidcore_geometry1::topology::topology::*;
        pub use ::solidcore_brep1::topology::topology::*;
    }
    pub mod topology_traverser {
        pub use ::solidcore_geometry7::topology::topology_traverser::*;
        pub use ::solidcore_brep1::topology::topology_traverser::*;
        pub use ::solidcore_brep2::topology::topology_traverser::*;
        pub use ::solidcore_brep3::topology::topology_traverser::*;
        pub use ::solidcore_brep6::topology::topology_traverser::*;
    }
    pub mod trimming_tools {
        pub use ::solidcore_brep1::topology::trimming_tools::*;
        pub use ::solidcore_brep2::topology::trimming_tools::*;
        pub use ::solidcore_brep6::topology::trimming_tools::*;
        pub use ::solidcore_brep7::topology::trimming_tools::*;
    }
    pub mod vertex {
        pub use ::solidcore_geometry3::topology::vertex::*;
        pub use ::solidcore_geometry4::topology::vertex::*;
        pub use ::solidcore_geometry6::topology::vertex::*;
        pub use ::solidcore_geometry8::topology::vertex::*;
        pub use ::solidcore_brep1::topology::vertex::*;
        pub use ::solidcore_brep2::topology::vertex::*;
    }
    pub mod vertexuse {
        pub use ::solidcore_geometry4::topology::vertexuse::*;
        pub use ::solidcore_geometry6::topology::vertexuse::*;
        pub use ::solidcore_geometry8::topology::vertexuse::*;
        pub use ::solidcore_brep1::topology::vertexuse::*;
    }
}

#[cfg(any(test, feature = "test-support"))]
pub mod attempts;
#[cfg(any(test, feature = "test-support"))]
pub mod beside;
#[cfg(not(any(test, feature = "test-support")))]
pub mod beside {
    pub use ::solidcore_base::beside::*;
    pub use ::solidcore_geometry6::beside::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod blend;
#[cfg(not(any(test, feature = "test-support")))]
pub mod blend {
    pub use ::solidcore_base::blend::*;
    pub use ::solidcore_geom::blend::*;
    pub use ::solidcore_geometry1::blend::*;
    pub use ::solidcore_geometry2::blend::*;
    pub use ::solidcore_geometry3::blend::*;
    pub use ::solidcore_geometry4::blend::*;
    pub use ::solidcore_geometry5::blend::*;
    pub use ::solidcore_geometry6::blend::*;
    pub use ::solidcore_geometry7::blend::*;
    pub use ::solidcore_geometry8::blend::*;
    pub use ::solidcore_geometry9::blend::*;
    pub use ::solidcore_geometry10::blend::*;
    pub use ::solidcore_brep1::blend::*;
    pub use ::solidcore_brep2::blend::*;
    pub use ::solidcore_brep3::blend::*;
    pub use ::solidcore_brep4::blend::*;
    pub use ::solidcore_brep5::blend::*;
    pub use ::solidcore_brep6::blend::*;
    pub use ::solidcore_brep7::blend::*;
    pub use ::solidcore_brep8::blend::*;
    pub mod blend_corner {
        pub use ::solidcore_geometry1::blend::blend_corner::*;
        pub use ::solidcore_geometry2::blend::blend_corner::*;
        pub use ::solidcore_geometry3::blend::blend_corner::*;
        pub use ::solidcore_geometry5::blend::blend_corner::*;
        pub use ::solidcore_geometry7::blend::blend_corner::*;
        pub use ::solidcore_geometry10::blend::blend_corner::*;
        pub use ::solidcore_brep1::blend::blend_corner::*;
        pub mod mixed {
            pub use ::solidcore_geometry1::blend::blend_corner::mixed::*;
            pub use ::solidcore_geometry2::blend::blend_corner::mixed::*;
            pub use ::solidcore_geometry3::blend::blend_corner::mixed::*;
            pub mod algebra {
                pub use ::solidcore_geometry1::blend::blend_corner::mixed::algebra::*;
                pub use ::solidcore_geometry2::blend::blend_corner::mixed::algebra::*;
                pub use ::solidcore_geometry3::blend::blend_corner::mixed::algebra::*;
            }
        }
        pub mod on_face {
            pub use ::solidcore_geometry5::blend::blend_corner::on_face::*;
            pub use ::solidcore_geometry7::blend::blend_corner::on_face::*;
            pub use ::solidcore_geometry10::blend::blend_corner::on_face::*;
        }
        pub mod tight_spec {
            pub use ::solidcore_geometry3::blend::blend_corner::tight_spec::*;
            pub use ::solidcore_brep1::blend::blend_corner::tight_spec::*;
        }
    }
    pub mod blend_setback {
        pub use ::solidcore_geometry4::blend::blend_setback::*;
        pub use ::solidcore_geometry5::blend::blend_setback::*;
        pub use ::solidcore_geometry6::blend::blend_setback::*;
        pub use ::solidcore_geometry10::blend::blend_setback::*;
        pub mod qp {
            pub use ::solidcore_geometry4::blend::blend_setback::qp::*;
            pub use ::solidcore_geometry5::blend::blend_setback::qp::*;
        }
        pub mod scale {
            pub use ::solidcore_geometry4::blend::blend_setback::scale::*;
            pub use ::solidcore_geometry10::blend::blend_setback::scale::*;
        }
    }
    pub mod definition_check {
        pub use ::solidcore_geometry1::blend::definition_check::*;
        pub use ::solidcore_brep4::blend::definition_check::*;
    }
    pub mod fillet_classification {
        pub use ::solidcore_brep5::blend::fillet_classification::*;
        pub use ::solidcore_brep7::blend::fillet_classification::*;
    }
    pub mod fillet_cliff_overflow {
        pub use ::solidcore_brep4::blend::fillet_cliff_overflow::*;
        pub use ::solidcore_brep5::blend::fillet_cliff_overflow::*;
        pub use ::solidcore_brep6::blend::fillet_cliff_overflow::*;
        pub use ::solidcore_brep7::blend::fillet_cliff_overflow::*;
    }
    pub mod fillet_exact {
        pub use ::solidcore_base::blend::fillet_exact::*;
        pub use ::solidcore_geometry3::blend::fillet_exact::*;
        pub use ::solidcore_geometry6::blend::fillet_exact::*;
        pub use ::solidcore_geometry9::blend::fillet_exact::*;
        pub use ::solidcore_geometry10::blend::fillet_exact::*;
        pub mod class {
            pub use ::solidcore_base::blend::fillet_exact::class::*;
            pub use ::solidcore_geometry3::blend::fillet_exact::class::*;
            pub use ::solidcore_geometry6::blend::fillet_exact::class::*;
            pub use ::solidcore_geometry9::blend::fillet_exact::class::*;
        }
    }
    pub mod fillet_law {
        pub use ::solidcore_geometry3::blend::fillet_law::*;
        pub use ::solidcore_geometry5::blend::fillet_law::*;
        pub use ::solidcore_geometry7::blend::fillet_law::*;
        pub use ::solidcore_geometry9::blend::fillet_law::*;
        pub use ::solidcore_geometry10::blend::fillet_law::*;
        pub mod arc_length {
            pub use ::solidcore_geometry5::blend::fillet_law::arc_length::*;
            pub use ::solidcore_geometry7::blend::fillet_law::arc_length::*;
            pub use ::solidcore_geometry10::blend::fillet_law::arc_length::*;
        }
        pub mod radii {
            pub use ::solidcore_geometry3::blend::fillet_law::radii::*;
            pub use ::solidcore_geometry5::blend::fillet_law::radii::*;
            pub use ::solidcore_geometry7::blend::fillet_law::radii::*;
            pub use ::solidcore_geometry9::blend::fillet_law::radii::*;
        }
    }
    pub mod fillet_overflow {
        pub use ::solidcore_brep5::blend::fillet_overflow::*;
        pub use ::solidcore_brep7::blend::fillet_overflow::*;
        pub use ::solidcore_brep8::blend::fillet_overflow::*;
    }
    pub mod fillet_section {
        pub use ::solidcore_base::blend::fillet_section::*;
        pub use ::solidcore_geom::blend::fillet_section::*;
        pub use ::solidcore_geometry1::blend::fillet_section::*;
        pub use ::solidcore_geometry2::blend::fillet_section::*;
        pub use ::solidcore_geometry3::blend::fillet_section::*;
        pub use ::solidcore_geometry4::blend::fillet_section::*;
        pub use ::solidcore_geometry5::blend::fillet_section::*;
        pub use ::solidcore_geometry6::blend::fillet_section::*;
        pub use ::solidcore_geometry7::blend::fillet_section::*;
        pub use ::solidcore_geometry8::blend::fillet_section::*;
        pub use ::solidcore_geometry9::blend::fillet_section::*;
        pub use ::solidcore_geometry10::blend::fillet_section::*;
        pub mod certificate {
            pub use ::solidcore_geom::blend::fillet_section::certificate::*;
            pub use ::solidcore_geometry2::blend::fillet_section::certificate::*;
            pub use ::solidcore_geometry3::blend::fillet_section::certificate::*;
            pub use ::solidcore_geometry4::blend::fillet_section::certificate::*;
            pub use ::solidcore_geometry6::blend::fillet_section::certificate::*;
            pub use ::solidcore_geometry7::blend::fillet_section::certificate::*;
            pub use ::solidcore_geometry8::blend::fillet_section::certificate::*;
            pub use ::solidcore_geometry9::blend::fillet_section::certificate::*;
            pub use ::solidcore_geometry10::blend::fillet_section::certificate::*;
        }
        pub mod definition {
            pub use ::solidcore_geometry4::blend::fillet_section::definition::*;
            pub use ::solidcore_geometry8::blend::fillet_section::definition::*;
        }
        pub mod definition_box {
            pub use ::solidcore_geometry4::blend::fillet_section::definition_box::*;
            pub use ::solidcore_geometry5::blend::fillet_section::definition_box::*;
            pub use ::solidcore_geometry6::blend::fillet_section::definition_box::*;
            pub use ::solidcore_geometry7::blend::fillet_section::definition_box::*;
            pub use ::solidcore_geometry8::blend::fillet_section::definition_box::*;
            pub use ::solidcore_geometry9::blend::fillet_section::definition_box::*;
            pub use ::solidcore_geometry10::blend::fillet_section::definition_box::*;
            pub mod rows {
                pub use ::solidcore_geometry5::blend::fillet_section::definition_box::rows::*;
                pub use ::solidcore_geometry7::blend::fillet_section::definition_box::rows::*;
                pub use ::solidcore_geometry10::blend::fillet_section::definition_box::rows::*;
            }
        }
        pub mod feet_tm {
            pub use ::solidcore_geometry4::blend::fillet_section::feet_tm::*;
            pub use ::solidcore_geometry5::blend::fillet_section::feet_tm::*;
            pub use ::solidcore_geometry9::blend::fillet_section::feet_tm::*;
        }
        pub mod recertify {
            pub use ::solidcore_geometry3::blend::fillet_section::recertify::*;
            pub use ::solidcore_geometry5::blend::fillet_section::recertify::*;
            pub use ::solidcore_geometry7::blend::fillet_section::recertify::*;
            pub use ::solidcore_geometry10::blend::fillet_section::recertify::*;
        }
        pub mod section {
            pub use ::solidcore_geometry5::blend::fillet_section::section::*;
            pub use ::solidcore_geometry7::blend::fillet_section::section::*;
            pub use ::solidcore_geometry10::blend::fillet_section::section::*;
        }
        pub mod setback_station {
            pub use ::solidcore_geometry5::blend::fillet_section::setback_station::*;
            pub use ::solidcore_geometry10::blend::fillet_section::setback_station::*;
        }
        pub mod shared_profile {
            pub use ::solidcore_geometry2::blend::fillet_section::shared_profile::*;
            pub use ::solidcore_geometry8::blend::fillet_section::shared_profile::*;
        }
        pub mod smooth_interior_plan {
            pub use ::solidcore_geometry5::blend::fillet_section::smooth_interior_plan::*;
            pub use ::solidcore_geometry10::blend::fillet_section::smooth_interior_plan::*;
        }
        pub mod station {
            pub use ::solidcore_geom::blend::fillet_section::station::*;
            pub use ::solidcore_geometry2::blend::fillet_section::station::*;
            pub use ::solidcore_geometry3::blend::fillet_section::station::*;
            pub use ::solidcore_geometry6::blend::fillet_section::station::*;
            pub use ::solidcore_geometry8::blend::fillet_section::station::*;
            pub use ::solidcore_geometry9::blend::fillet_section::station::*;
        }
        pub mod tay {
            pub use ::solidcore_geom::blend::fillet_section::tay::*;
            pub use ::solidcore_geometry2::blend::fillet_section::tay::*;
            pub use ::solidcore_geometry6::blend::fillet_section::tay::*;
        }
        pub mod taylor_model {
            pub use ::solidcore_geometry1::blend::fillet_section::taylor_model::*;
            pub use ::solidcore_geometry2::blend::fillet_section::taylor_model::*;
        }
        pub mod wall_plane {
            pub use ::solidcore_geometry5::blend::fillet_section::wall_plane::*;
            pub use ::solidcore_geometry7::blend::fillet_section::wall_plane::*;
            pub use ::solidcore_geometry10::blend::fillet_section::wall_plane::*;
        }
    }
    pub mod foot_blend {
        pub use ::solidcore_geometry1::blend::foot_blend::*;
        pub use ::solidcore_geometry4::blend::foot_blend::*;
        pub use ::solidcore_geometry6::blend::foot_blend::*;
        pub use ::solidcore_brep2::blend::foot_blend::*;
        pub use ::solidcore_brep3::blend::foot_blend::*;
        pub use ::solidcore_brep4::blend::foot_blend::*;
        pub use ::solidcore_brep6::blend::foot_blend::*;
        pub mod bead_end {
            pub use ::solidcore_geometry1::blend::foot_blend::bead_end::*;
            pub use ::solidcore_brep3::blend::foot_blend::bead_end::*;
            pub use ::solidcore_brep4::blend::foot_blend::bead_end::*;
        }
    }
    pub mod hcr {
        pub use ::solidcore_brep4::blend::hcr::*;
        pub use ::solidcore_brep6::blend::hcr::*;
    }
    pub mod ids {
        pub use ::solidcore_base::blend::ids::*;
        pub use ::solidcore_brep1::blend::ids::*;
    }
    pub mod round_room {
        pub use ::solidcore_base::blend::round_room::*;
        pub use ::solidcore_geometry1::blend::round_room::*;
        pub use ::solidcore_brep2::blend::round_room::*;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod boolean;
#[cfg(not(any(test, feature = "test-support")))]
pub mod boolean {
    pub use ::solidcore_brep1::boolean::*;
    pub use ::solidcore_brep2::boolean::*;
    pub use ::solidcore_brep3::boolean::*;
    pub use ::solidcore_brep4::boolean::*;
    pub use ::solidcore_brep5::boolean::*;
    pub use ::solidcore_brep6::boolean::*;
    pub use ::solidcore_brep7::boolean::*;
    pub use ::solidcore_brep8::boolean::*;
    pub mod apart {
        pub use ::solidcore_brep5::boolean::apart::*;
        pub use ::solidcore_brep7::boolean::apart::*;
    }
    pub mod api_brep {
        pub use ::solidcore_brep5::boolean::api_brep::*;
        pub use ::solidcore_brep6::boolean::api_brep::*;
        pub use ::solidcore_brep7::boolean::api_brep::*;
        pub use ::solidcore_brep8::boolean::api_brep::*;
    }
    pub mod edge_history {
        pub use ::solidcore_brep5::boolean::edge_history::*;
        pub use ::solidcore_brep8::boolean::edge_history::*;
    }
    pub mod merge {
        pub use ::solidcore_brep3::boolean::merge::*;
        pub use ::solidcore_brep4::boolean::merge::*;
        pub use ::solidcore_brep5::boolean::merge::*;
        pub use ::solidcore_brep6::boolean::merge::*;
        pub use ::solidcore_brep7::boolean::merge::*;
        pub use ::solidcore_brep8::boolean::merge::*;
        pub mod p1 {
            pub use ::solidcore_brep4::boolean::merge::p1::*;
            pub use ::solidcore_brep5::boolean::merge::p1::*;
            pub use ::solidcore_brep6::boolean::merge::p1::*;
            pub use ::solidcore_brep7::boolean::merge::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_brep4::boolean::merge::p2::*;
            pub use ::solidcore_brep5::boolean::merge::p2::*;
            pub use ::solidcore_brep7::boolean::merge::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_brep5::boolean::merge::p3::*;
            pub use ::solidcore_brep7::boolean::merge::p3::*;
            pub use ::solidcore_brep8::boolean::merge::p3::*;
        }
        pub mod p4 {
            pub use ::solidcore_brep3::boolean::merge::p4::*;
            pub use ::solidcore_brep4::boolean::merge::p4::*;
            pub use ::solidcore_brep5::boolean::merge::p4::*;
            pub use ::solidcore_brep6::boolean::merge::p4::*;
            pub use ::solidcore_brep7::boolean::merge::p4::*;
            pub mod arena_pair {
                pub use ::solidcore_brep3::boolean::merge::p4::arena_pair::*;
                pub use ::solidcore_brep5::boolean::merge::p4::arena_pair::*;
                pub use ::solidcore_brep6::boolean::merge::p4::arena_pair::*;
            }
            pub mod kernel_adapter {
                pub use ::solidcore_brep3::boolean::merge::p4::kernel_adapter::*;
                pub use ::solidcore_brep4::boolean::merge::p4::kernel_adapter::*;
                pub use ::solidcore_brep5::boolean::merge::p4::kernel_adapter::*;
                pub use ::solidcore_brep7::boolean::merge::p4::kernel_adapter::*;
            }
        }
        pub mod p5 {
            pub use ::solidcore_brep5::boolean::merge::p5::*;
            pub use ::solidcore_brep7::boolean::merge::p5::*;
        }
    }
    pub mod operand_tolerances {
        pub use ::solidcore_brep5::boolean::operand_tolerances::*;
        pub use ::solidcore_brep7::boolean::operand_tolerances::*;
    }
    pub mod topology_intersector {
        pub use ::solidcore_brep2::boolean::topology_intersector::*;
        pub use ::solidcore_brep3::boolean::topology_intersector::*;
        pub use ::solidcore_brep4::boolean::topology_intersector::*;
        pub use ::solidcore_brep5::boolean::topology_intersector::*;
        pub use ::solidcore_brep6::boolean::topology_intersector::*;
        pub use ::solidcore_brep7::boolean::topology_intersector::*;
        pub mod coincident_strip {
            pub use ::solidcore_brep4::boolean::topology_intersector::coincident_strip::*;
            pub use ::solidcore_brep5::boolean::topology_intersector::coincident_strip::*;
            pub use ::solidcore_brep7::boolean::topology_intersector::coincident_strip::*;
        }
        pub mod curved_strip {
            pub use ::solidcore_brep5::boolean::topology_intersector::curved_strip::*;
            pub use ::solidcore_brep7::boolean::topology_intersector::curved_strip::*;
        }
        pub mod duplicate_edge_run {
            pub use ::solidcore_brep5::boolean::topology_intersector::duplicate_edge_run::*;
            pub use ::solidcore_brep7::boolean::topology_intersector::duplicate_edge_run::*;
        }
        pub mod edge_along_face {
            pub use ::solidcore_brep5::boolean::topology_intersector::edge_along_face::*;
            pub use ::solidcore_brep7::boolean::topology_intersector::edge_along_face::*;
        }
        pub mod p1 {
            pub use ::solidcore_brep2::boolean::topology_intersector::p1::*;
            pub use ::solidcore_brep3::boolean::topology_intersector::p1::*;
            pub use ::solidcore_brep4::boolean::topology_intersector::p1::*;
            pub use ::solidcore_brep6::boolean::topology_intersector::p1::*;
            pub use ::solidcore_brep7::boolean::topology_intersector::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_brep3::boolean::topology_intersector::p2::*;
            pub use ::solidcore_brep4::boolean::topology_intersector::p2::*;
            pub use ::solidcore_brep5::boolean::topology_intersector::p2::*;
            pub use ::solidcore_brep6::boolean::topology_intersector::p2::*;
            pub use ::solidcore_brep7::boolean::topology_intersector::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_brep3::boolean::topology_intersector::p3::*;
            pub use ::solidcore_brep6::boolean::topology_intersector::p3::*;
            pub use ::solidcore_brep7::boolean::topology_intersector::p3::*;
        }
        pub mod seam_straddle {
            pub use ::solidcore_brep5::boolean::topology_intersector::seam_straddle::*;
            pub use ::solidcore_brep7::boolean::topology_intersector::seam_straddle::*;
        }
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod curve;
#[cfg(not(any(test, feature = "test-support")))]
pub mod curve {
    pub use ::solidcore_base::curve::*;
    pub use ::solidcore_geom::curve::*;
    pub use ::solidcore_geometry1::curve::*;
    pub use ::solidcore_geometry2::curve::*;
    pub use ::solidcore_geometry3::curve::*;
    pub use ::solidcore_geometry4::curve::*;
    pub use ::solidcore_geometry5::curve::*;
    pub use ::solidcore_geometry6::curve::*;
    pub use ::solidcore_geometry7::curve::*;
    pub use ::solidcore_geometry8::curve::*;
    pub use ::solidcore_geometry9::curve::*;
    pub use ::solidcore_geometry10::curve::*;
    pub mod arc {
        pub use ::solidcore_geometry4::curve::arc::*;
        pub use ::solidcore_geometry9::curve::arc::*;
        pub use ::solidcore_geometry10::curve::arc::*;
    }
    pub mod arc_length_enclosure {
        pub use ::solidcore_geometry5::curve::arc_length_enclosure::*;
        pub use ::solidcore_geometry9::curve::arc_length_enclosure::*;
    }
    pub mod blend {
        pub use ::solidcore_geometry5::curve::blend::*;
        pub use ::solidcore_geometry7::curve::blend::*;
        pub use ::solidcore_geometry10::curve::blend::*;
    }
    pub mod composite_curve {
        pub use ::solidcore_geometry4::curve::composite_curve::*;
        pub use ::solidcore_geometry6::curve::composite_curve::*;
        pub use ::solidcore_geometry8::curve::composite_curve::*;
        pub use ::solidcore_geometry9::curve::composite_curve::*;
        pub mod p1 {
            pub use ::solidcore_geometry4::curve::composite_curve::p1::*;
            pub use ::solidcore_geometry6::curve::composite_curve::p1::*;
            pub use ::solidcore_geometry8::curve::composite_curve::p1::*;
            pub use ::solidcore_geometry9::curve::composite_curve::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry4::curve::composite_curve::p2::*;
            pub use ::solidcore_geometry6::curve::composite_curve::p2::*;
            pub use ::solidcore_geometry8::curve::composite_curve::p2::*;
            pub use ::solidcore_geometry9::curve::composite_curve::p2::*;
        }
    }
    pub mod contact {
        pub use ::solidcore_geometry4::curve::contact::*;
        pub use ::solidcore_geometry6::curve::contact::*;
    }
    pub mod crv_in_volume {
        pub use ::solidcore_geometry4::curve::crv_in_volume::*;
        pub use ::solidcore_geometry5::curve::crv_in_volume::*;
        pub use ::solidcore_geometry6::curve::crv_in_volume::*;
        pub use ::solidcore_geometry8::curve::crv_in_volume::*;
        pub use ::solidcore_geometry9::curve::crv_in_volume::*;
    }
    pub mod crv_on_surf {
        pub use ::solidcore_geometry4::curve::crv_on_surf::*;
        pub use ::solidcore_geometry6::curve::crv_on_surf::*;
        pub use ::solidcore_geometry8::curve::crv_on_surf::*;
        pub use ::solidcore_geometry9::curve::crv_on_surf::*;
    }
    pub mod curve {
        pub use ::solidcore_geom::curve::curve::*;
        pub use ::solidcore_geometry1::curve::curve::*;
        pub use ::solidcore_geometry2::curve::curve::*;
        pub use ::solidcore_geometry3::curve::curve::*;
        pub use ::solidcore_geometry4::curve::curve::*;
        pub use ::solidcore_geometry5::curve::curve::*;
        pub use ::solidcore_geometry6::curve::curve::*;
        pub use ::solidcore_geometry7::curve::curve::*;
        pub use ::solidcore_geometry8::curve::curve::*;
        pub use ::solidcore_geometry9::curve::curve::*;
        pub mod p1 {
            pub use ::solidcore_geometry4::curve::curve::p1::*;
            pub use ::solidcore_geometry6::curve::curve::p1::*;
            pub use ::solidcore_geometry8::curve::curve::p1::*;
            pub use ::solidcore_geometry9::curve::curve::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry1::curve::curve::p2::*;
            pub use ::solidcore_geometry2::curve::curve::p2::*;
            pub use ::solidcore_geometry3::curve::curve::p2::*;
            pub use ::solidcore_geometry4::curve::curve::p2::*;
            pub use ::solidcore_geometry6::curve::curve::p2::*;
            pub use ::solidcore_geometry8::curve::curve::p2::*;
            pub use ::solidcore_geometry9::curve::curve::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry4::curve::curve::p3::*;
            pub use ::solidcore_geometry6::curve::curve::p3::*;
            pub use ::solidcore_geometry8::curve::curve::p3::*;
            pub use ::solidcore_geometry9::curve::curve::p3::*;
        }
        pub mod p4 {
            pub use ::solidcore_geometry4::curve::curve::p4::*;
            pub use ::solidcore_geometry6::curve::curve::p4::*;
            pub use ::solidcore_geometry8::curve::curve::p4::*;
            pub use ::solidcore_geometry9::curve::curve::p4::*;
        }
        pub mod p5 {
            pub use ::solidcore_geom::curve::curve::p5::*;
            pub use ::solidcore_geometry3::curve::curve::p5::*;
            pub use ::solidcore_geometry4::curve::curve::p5::*;
            pub use ::solidcore_geometry5::curve::curve::p5::*;
            pub use ::solidcore_geometry6::curve::curve::p5::*;
            pub use ::solidcore_geometry8::curve::curve::p5::*;
            pub use ::solidcore_geometry9::curve::curve::p5::*;
        }
        pub mod p6 {
            pub use ::solidcore_geometry4::curve::curve::p6::*;
            pub use ::solidcore_geometry6::curve::curve::p6::*;
            pub use ::solidcore_geometry8::curve::curve::p6::*;
            pub use ::solidcore_geometry9::curve::curve::p6::*;
        }
        pub mod p7 {
            pub use ::solidcore_geometry4::curve::curve::p7::*;
            pub use ::solidcore_geometry8::curve::curve::p7::*;
        }
        pub mod p8 {
            pub use ::solidcore_geometry4::curve::curve::p8::*;
            pub use ::solidcore_geometry5::curve::curve::p8::*;
            pub use ::solidcore_geometry6::curve::curve::p8::*;
            pub use ::solidcore_geometry8::curve::curve::p8::*;
            pub use ::solidcore_geometry9::curve::curve::p8::*;
        }
        pub mod p9 {
            pub use ::solidcore_geometry4::curve::curve::p9::*;
            pub use ::solidcore_geometry6::curve::curve::p9::*;
            pub use ::solidcore_geometry8::curve::curve::p9::*;
            pub use ::solidcore_geometry9::curve::curve::p9::*;
        }
        pub mod projected_pair {
            pub use ::solidcore_geometry4::curve::curve::projected_pair::*;
            pub use ::solidcore_geometry5::curve::curve::projected_pair::*;
            pub use ::solidcore_geometry6::curve::curve::projected_pair::*;
            pub use ::solidcore_geometry7::curve::curve::projected_pair::*;
            pub use ::solidcore_geometry8::curve::curve::projected_pair::*;
        }
        pub mod projected_pair_all {
            pub use ::solidcore_geometry4::curve::curve::projected_pair_all::*;
            pub use ::solidcore_geometry5::curve::curve::projected_pair_all::*;
            pub use ::solidcore_geometry6::curve::curve::projected_pair_all::*;
            pub use ::solidcore_geometry7::curve::curve::projected_pair_all::*;
            pub use ::solidcore_geometry8::curve::curve::projected_pair_all::*;
        }
        pub mod projected_pair_ellipse {
            pub use ::solidcore_geometry4::curve::curve::projected_pair_ellipse::*;
            pub use ::solidcore_geometry5::curve::curve::projected_pair_ellipse::*;
            pub use ::solidcore_geometry6::curve::curve::projected_pair_ellipse::*;
            pub use ::solidcore_geometry7::curve::curve::projected_pair_ellipse::*;
            pub use ::solidcore_geometry8::curve::curve::projected_pair_ellipse::*;
        }
        pub mod projected_pair_monotone {
            pub use ::solidcore_geometry4::curve::curve::projected_pair_monotone::*;
            pub use ::solidcore_geometry5::curve::curve::projected_pair_monotone::*;
            pub use ::solidcore_geometry6::curve::curve::projected_pair_monotone::*;
            pub use ::solidcore_geometry7::curve::curve::projected_pair_monotone::*;
            pub use ::solidcore_geometry8::curve::curve::projected_pair_monotone::*;
        }
        pub mod turning {
            pub use ::solidcore_geometry4::curve::curve::turning::*;
            pub use ::solidcore_geometry6::curve::curve::turning::*;
            pub use ::solidcore_geometry8::curve::curve::turning::*;
            pub use ::solidcore_geometry9::curve::curve::turning::*;
        }
    }
    pub mod curve_cache {
        pub use ::solidcore_geom::curve::curve_cache::*;
        pub use ::solidcore_geometry4::curve::curve_cache::*;
        pub use ::solidcore_geometry6::curve::curve_cache::*;
        pub use ::solidcore_geometry8::curve::curve_cache::*;
    }
    pub mod ellipse {
        pub use ::solidcore_geometry4::curve::ellipse::*;
        pub use ::solidcore_geometry6::curve::ellipse::*;
        pub use ::solidcore_geometry8::curve::ellipse::*;
        pub use ::solidcore_geometry9::curve::ellipse::*;
        pub mod p1 {
            pub use ::solidcore_geometry4::curve::ellipse::p1::*;
            pub use ::solidcore_geometry6::curve::ellipse::p1::*;
            pub use ::solidcore_geometry8::curve::ellipse::p1::*;
            pub use ::solidcore_geometry9::curve::ellipse::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry4::curve::ellipse::p2::*;
            pub use ::solidcore_geometry6::curve::ellipse::p2::*;
            pub use ::solidcore_geometry8::curve::ellipse::p2::*;
            pub use ::solidcore_geometry9::curve::ellipse::p2::*;
        }
    }
    pub mod fit_projection {
        pub use ::solidcore_base::curve::fit_projection::*;
        pub use ::solidcore_geometry4::curve::fit_projection::*;
        pub use ::solidcore_geometry10::curve::fit_projection::*;
    }
    pub mod from_parameters {
        pub use ::solidcore_geometry5::curve::from_parameters::*;
        pub use ::solidcore_geometry6::curve::from_parameters::*;
        pub use ::solidcore_geometry7::curve::from_parameters::*;
        pub use ::solidcore_geometry10::curve::from_parameters::*;
    }
    pub mod geodesic_offset {
        pub use ::solidcore_geometry5::curve::geodesic_offset::*;
        pub use ::solidcore_geometry7::curve::geodesic_offset::*;
        pub use ::solidcore_geometry9::curve::geodesic_offset::*;
        pub use ::solidcore_geometry10::curve::geodesic_offset::*;
    }
    pub mod hermite_curve {
        pub use ::solidcore_geometry1::curve::hermite_curve::*;
        pub use ::solidcore_geometry9::curve::hermite_curve::*;
    }
    pub mod hyperbola {
        pub use ::solidcore_geometry3::curve::hyperbola::*;
        pub use ::solidcore_geometry6::curve::hyperbola::*;
        pub use ::solidcore_geometry9::curve::hyperbola::*;
    }
    pub mod iso_curve {
        pub use ::solidcore_geometry4::curve::iso_curve::*;
        pub use ::solidcore_geometry6::curve::iso_curve::*;
        pub use ::solidcore_geometry8::curve::iso_curve::*;
        pub use ::solidcore_geometry9::curve::iso_curve::*;
    }
    pub mod length_bound {
        pub use ::solidcore_geometry2::curve::length_bound::*;
        pub use ::solidcore_geometry4::curve::length_bound::*;
        pub use ::solidcore_geometry7::curve::length_bound::*;
        pub use ::solidcore_geometry9::curve::length_bound::*;
    }
    pub mod line {
        pub use ::solidcore_geometry3::curve::line::*;
        pub use ::solidcore_geometry6::curve::line::*;
        pub use ::solidcore_geometry8::curve::line::*;
        pub use ::solidcore_geometry9::curve::line::*;
    }
    pub mod native_affine {
        pub use ::solidcore_geometry4::curve::native_affine::*;
        pub use ::solidcore_geometry6::curve::native_affine::*;
    }
    pub mod offset_curve {
        pub use ::solidcore_geometry4::curve::offset_curve::*;
        pub use ::solidcore_geometry6::curve::offset_curve::*;
        pub use ::solidcore_geometry8::curve::offset_curve::*;
        pub use ::solidcore_geometry9::curve::offset_curve::*;
    }
    pub mod parabola {
        pub use ::solidcore_geometry3::curve::parabola::*;
        pub use ::solidcore_geometry9::curve::parabola::*;
    }
    pub mod path {
        pub use ::solidcore_geometry5::curve::path::*;
        pub use ::solidcore_geometry7::curve::path::*;
        pub use ::solidcore_geometry9::curve::path::*;
        pub use ::solidcore_geometry10::curve::path::*;
    }
    pub mod projected_curve {
        pub use ::solidcore_geometry4::curve::projected_curve::*;
        pub use ::solidcore_geometry6::curve::projected_curve::*;
        pub use ::solidcore_geometry8::curve::projected_curve::*;
        pub use ::solidcore_geometry9::curve::projected_curve::*;
    }
    pub mod proximity {
        pub use ::solidcore_geometry4::curve::proximity::*;
        pub use ::solidcore_geometry5::curve::proximity::*;
        pub use ::solidcore_geometry6::curve::proximity::*;
        pub use ::solidcore_geometry7::curve::proximity::*;
        pub use ::solidcore_geometry8::curve::proximity::*;
        pub use ::solidcore_geometry9::curve::proximity::*;
    }
    pub mod step_edge {
        pub use ::solidcore_geometry5::curve::step_edge::*;
        pub use ::solidcore_geometry7::curve::step_edge::*;
        pub use ::solidcore_geometry10::curve::step_edge::*;
    }
    pub mod tangent_field {
        pub use ::solidcore_geometry4::curve::tangent_field::*;
        pub use ::solidcore_geometry6::curve::tangent_field::*;
        pub use ::solidcore_geometry8::curve::tangent_field::*;
        pub use ::solidcore_geometry9::curve::tangent_field::*;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod eval;
#[cfg(not(any(test, feature = "test-support")))]
pub mod eval {
    pub use ::solidcore_base::eval::*;
    pub use ::solidcore_geom::eval::*;
    pub use ::solidcore_geometry1::eval::*;
    pub use ::solidcore_geometry2::eval::*;
    pub use ::solidcore_geometry3::eval::*;
    pub use ::solidcore_geometry4::eval::*;
    pub use ::solidcore_geometry5::eval::*;
    pub use ::solidcore_geometry7::eval::*;
    pub use ::solidcore_geometry10::eval::*;
    pub mod agreement {
        pub use ::solidcore_geometry5::eval::agreement::*;
        pub use ::solidcore_geometry7::eval::agreement::*;
    }
    pub mod constraint {
        pub use ::solidcore_base::eval::constraint::*;
        pub use ::solidcore_geometry2::eval::constraint::*;
    }
    pub mod form {
        pub use ::solidcore_base::eval::form::*;
        pub use ::solidcore_geometry3::eval::form::*;
    }
    pub mod form_guide_curves {
        pub use ::solidcore_geometry1::eval::form_guide_curves::*;
        pub use ::solidcore_geometry2::eval::form_guide_curves::*;
        pub use ::solidcore_geometry3::eval::form_guide_curves::*;
    }
    pub mod forms_view_queries {
        pub use ::solidcore_base::eval::forms_view_queries::*;
        pub use ::solidcore_geometry1::eval::forms_view_queries::*;
        pub use ::solidcore_geometry2::eval::forms_view_queries::*;
        pub use ::solidcore_geometry3::eval::forms_view_queries::*;
        pub use ::solidcore_geometry5::eval::forms_view_queries::*;
        pub mod native_face {
            pub use ::solidcore_geometry2::eval::forms_view_queries::native_face::*;
            pub use ::solidcore_geometry3::eval::forms_view_queries::native_face::*;
            pub use ::solidcore_geometry5::eval::forms_view_queries::native_face::*;
        }
    }
    pub mod geometry {
        pub use ::solidcore_geom::eval::geometry::*;
        pub use ::solidcore_geometry1::eval::geometry::*;
    }
    pub mod label {
        pub use ::solidcore_geometry3::eval::label::*;
        pub use ::solidcore_geometry4::eval::label::*;
    }
    pub mod normal_section {
        pub use ::solidcore_geometry2::eval::normal_section::*;
        pub use ::solidcore_geometry4::eval::normal_section::*;
    }
    pub mod outline {
        pub use ::solidcore_geometry2::eval::outline::*;
        pub use ::solidcore_geometry10::eval::outline::*;
    }
    pub mod pcurve {
        pub use ::solidcore_base::eval::pcurve::*;
        pub use ::solidcore_geom::eval::pcurve::*;
        pub use ::solidcore_geometry3::eval::pcurve::*;
        pub use ::solidcore_geometry7::eval::pcurve::*;
    }
    pub mod query {
        pub use ::solidcore_geometry3::eval::query::*;
        pub use ::solidcore_geometry4::eval::query::*;
    }
    pub mod ray_spline {
        pub use ::solidcore_base::eval::ray_spline::*;
        pub use ::solidcore_geometry1::eval::ray_spline::*;
    }
    pub mod ray_tensor {
        pub use ::solidcore_base::eval::ray_tensor::*;
        pub use ::solidcore_geom::eval::ray_tensor::*;
        pub use ::solidcore_geometry1::eval::ray_tensor::*;
    }
    pub mod spline {
        pub use ::solidcore_base::eval::spline::*;
        pub use ::solidcore_geometry1::eval::spline::*;
    }
    pub mod vec {
        pub use ::solidcore_geom::eval::vec::*;
        pub use ::solidcore_geometry1::eval::vec::*;
    }
    pub use spline::MAX_EVAL_KNOTS;
    pub use spline::MAX_EVAL_POINTS;
    pub use spline::MAX_SPLINE_DEGREE;
}
#[cfg(any(test, feature = "test-support"))]
pub mod geom;
#[cfg(not(any(test, feature = "test-support")))]
pub mod geom {
    pub use ::solidcore_base::geom::*;
    pub use ::solidcore_geom::geom::*;
    pub use ::solidcore_geometry1::geom::*;
    pub use ::solidcore_geometry2::geom::*;
    pub use ::solidcore_geometry3::geom::*;
    pub use ::solidcore_geometry4::geom::*;
    pub use ::solidcore_geometry5::geom::*;
    pub use ::solidcore_geometry6::geom::*;
    pub use ::solidcore_geometry7::geom::*;
    pub use ::solidcore_geometry8::geom::*;
    pub use ::solidcore_geometry9::geom::*;
    pub use ::solidcore_geometry10::geom::*;
    pub use ::solidcore_brep1::geom::*;
    pub use ::solidcore_brep2::geom::*;
    pub use ::solidcore_brep5::geom::*;
    pub use ::solidcore_brep6::geom::*;
    pub mod a_object {
        pub use ::solidcore_geom::geom::a_object::*;
        pub use ::solidcore_geometry4::geom::a_object::*;
        pub use ::solidcore_geometry6::geom::a_object::*;
        pub use ::solidcore_brep1::geom::a_object::*;
    }
    pub mod attribute {
        pub use ::solidcore_geom::geom::attribute::*;
        pub use ::solidcore_geometry6::geom::attribute::*;
    }
    pub mod certificates {
        pub use ::solidcore_geom::geom::certificates::*;
        pub use ::solidcore_geometry6::geom::certificates::*;
    }
    pub mod certified {
        pub use ::solidcore_base::geom::certified::*;
        pub use ::solidcore_geom::geom::certified::*;
    }
    pub mod check_memo {
        pub use ::solidcore_geom::geom::check_memo::*;
        pub use ::solidcore_geometry6::geom::check_memo::*;
        pub use ::solidcore_geometry7::geom::check_memo::*;
    }
    pub mod content {
        pub use ::solidcore_geom::geom::content::*;
        pub use ::solidcore_geometry1::geom::content::*;
    }
    pub mod context {
        pub use ::solidcore_base::geom::context::*;
        pub use ::solidcore_geom::geom::context::*;
        pub use ::solidcore_geometry6::geom::context::*;
        pub use ::solidcore_geometry7::geom::context::*;
    }
    pub mod datum {
        pub use ::solidcore_base::geom::datum::*;
        pub use ::solidcore_geom::geom::datum::*;
        pub use ::solidcore_geometry4::geom::datum::*;
        pub use ::solidcore_geometry5::geom::datum::*;
        pub use ::solidcore_geometry7::geom::datum::*;
        pub use ::solidcore_geometry10::geom::datum::*;
        pub mod curve {
            pub use ::solidcore_geom::geom::datum::curve::*;
            pub use ::solidcore_geometry5::geom::datum::curve::*;
            pub use ::solidcore_geometry10::geom::datum::curve::*;
        }
        pub mod surface {
            pub use ::solidcore_geom::geom::datum::surface::*;
            pub use ::solidcore_geometry4::geom::datum::surface::*;
        }
    }
    pub mod form_fill {
        pub use ::solidcore_base::geom::form_fill::*;
        pub use ::solidcore_geom::geom::form_fill::*;
        pub use ::solidcore_geometry3::geom::form_fill::*;
        pub use ::solidcore_geometry5::geom::form_fill::*;
        pub use ::solidcore_geometry10::geom::form_fill::*;
        pub mod basis {
            pub use ::solidcore_base::geom::form_fill::basis::*;
            pub use ::solidcore_geom::geom::form_fill::basis::*;
        }
        pub mod linkage {
            pub use ::solidcore_base::geom::form_fill::linkage::*;
            pub use ::solidcore_geom::geom::form_fill::linkage::*;
            pub use ::solidcore_geometry5::geom::form_fill::linkage::*;
        }
        pub mod quad_cap {
            pub use ::solidcore_geom::geom::form_fill::quad_cap::*;
            pub use ::solidcore_geometry10::geom::form_fill::quad_cap::*;
        }
        pub mod regularity {
            pub use ::solidcore_geom::geom::form_fill::regularity::*;
            pub use ::solidcore_geometry3::geom::form_fill::regularity::*;
        }
    }
    pub mod geom_utility {
        pub use ::solidcore_base::geom::geom_utility::*;
        pub use ::solidcore_geom::geom::geom_utility::*;
        pub mod p2 {
            pub use ::solidcore_base::geom::geom_utility::p2::*;
            pub use ::solidcore_geom::geom::geom_utility::p2::*;
        }
    }
    pub mod global_solver {
        pub use ::solidcore_geom::geom::global_solver::*;
        pub use ::solidcore_geometry6::geom::global_solver::*;
        pub use ::solidcore_geometry8::geom::global_solver::*;
    }
    pub mod grid {
        pub use ::solidcore_geom::geom::grid::*;
        pub use ::solidcore_geometry10::geom::grid::*;
    }
    pub mod hash_table {
        pub use ::solidcore_geom::geom::hash_table::*;
        pub use ::solidcore_geometry7::geom::hash_table::*;
    }
    pub mod krawczyk {
        pub use ::solidcore_geom::geom::krawczyk::*;
        pub use ::solidcore_geometry1::geom::krawczyk::*;
        pub use ::solidcore_geometry2::geom::krawczyk::*;
    }
    pub mod object {
        pub use ::solidcore_geom::geom::object::*;
        pub use ::solidcore_geometry4::geom::object::*;
        pub use ::solidcore_geometry6::geom::object::*;
        pub use ::solidcore_geometry10::geom::object::*;
        pub use ::solidcore_brep5::geom::object::*;
    }
    pub mod ordered_solve {
        pub use ::solidcore_base::geom::ordered_solve::*;
        pub use ::solidcore_geom::geom::ordered_solve::*;
    }
    pub mod spline_interpolation {
        pub use ::solidcore_base::geom::spline_interpolation::*;
        pub use ::solidcore_geom::geom::spline_interpolation::*;
    }
    pub mod spline_space {
        pub use ::solidcore_base::geom::spline_space::*;
        pub use ::solidcore_geom::geom::spline_space::*;
    }
    pub mod tol {
        pub use ::solidcore_base::geom::tol::*;
        pub use ::solidcore_geom::geom::tol::*;
        pub use ::solidcore_geometry6::geom::tol::*;
        pub use ::solidcore_geometry8::geom::tol::*;
        pub use ::solidcore_geometry9::geom::tol::*;
        pub use ::solidcore_geometry10::geom::tol::*;
        pub use ::solidcore_brep2::geom::tol::*;
    }
    pub mod tools {
        pub use ::solidcore_brep2::geom::tools::*;
        pub use ::solidcore_brep6::geom::tools::*;
    }
    pub mod transform {
        pub use ::solidcore_geom::geom::transform::*;
        pub use ::solidcore_geometry4::geom::transform::*;
        pub use ::solidcore_geometry5::geom::transform::*;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod heal;
#[cfg(not(any(test, feature = "test-support")))]
pub mod heal {
    pub use ::solidcore_base::heal::*;
    pub use ::solidcore_geometry1::heal::*;
    pub use ::solidcore_geometry4::heal::*;
    pub use ::solidcore_geometry6::heal::*;
    pub use ::solidcore_geometry7::heal::*;
    pub use ::solidcore_geometry8::heal::*;
    pub use ::solidcore_brep1::heal::*;
    pub use ::solidcore_brep2::heal::*;
    pub use ::solidcore_brep3::heal::*;
    pub use ::solidcore_brep4::heal::*;
    pub use ::solidcore_brep5::heal::*;
    pub use ::solidcore_brep6::heal::*;
    pub use ::solidcore_brep7::heal::*;
    pub mod bad_gaps {
        pub use ::solidcore_brep5::heal::bad_gaps::*;
        pub use ::solidcore_brep7::heal::bad_gaps::*;
    }
    pub mod coincident_edges {
        pub use ::solidcore_brep5::heal::coincident_edges::*;
        pub use ::solidcore_brep7::heal::coincident_edges::*;
    }
    pub mod face_props {
        pub use ::solidcore_base::heal::face_props::*;
        pub use ::solidcore_brep1::heal::face_props::*;
        pub use ::solidcore_brep3::heal::face_props::*;
        pub use ::solidcore_brep6::heal::face_props::*;
    }
    pub mod gap {
        pub use ::solidcore_geometry1::heal::gap::*;
        pub use ::solidcore_geometry4::heal::gap::*;
        pub use ::solidcore_geometry6::heal::gap::*;
        pub use ::solidcore_geometry7::heal::gap::*;
        pub use ::solidcore_geometry8::heal::gap::*;
        pub use ::solidcore_brep1::heal::gap::*;
    }
    pub mod heal_data {
        pub use ::solidcore_brep4::heal::heal_data::*;
        pub use ::solidcore_brep5::heal::heal_data::*;
        pub use ::solidcore_brep6::heal::heal_data::*;
        pub use ::solidcore_brep7::heal::heal_data::*;
        pub mod p1 {
            pub use ::solidcore_brep5::heal::heal_data::p1::*;
            pub use ::solidcore_brep6::heal::heal_data::p1::*;
            pub use ::solidcore_brep7::heal::heal_data::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_brep4::heal::heal_data::p2::*;
            pub use ::solidcore_brep5::heal::heal_data::p2::*;
            pub use ::solidcore_brep6::heal::heal_data::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_brep5::heal::heal_data::p3::*;
            pub use ::solidcore_brep6::heal::heal_data::p3::*;
        }
    }
    pub mod partial_coincidence {
        pub use ::solidcore_brep5::heal::partial_coincidence::*;
        pub use ::solidcore_brep7::heal::partial_coincidence::*;
    }
    pub mod periodic_seams {
        pub use ::solidcore_brep4::heal::periodic_seams::*;
        pub use ::solidcore_brep7::heal::periodic_seams::*;
    }
    pub mod stitch {
        pub use ::solidcore_brep1::heal::stitch::*;
        pub use ::solidcore_brep2::heal::stitch::*;
        pub use ::solidcore_brep3::heal::stitch::*;
        pub use ::solidcore_brep4::heal::stitch::*;
        pub use ::solidcore_brep5::heal::stitch::*;
        pub use ::solidcore_brep6::heal::stitch::*;
        pub use ::solidcore_brep7::heal::stitch::*;
        pub mod p1 {
            pub use ::solidcore_brep2::heal::stitch::p1::*;
            pub use ::solidcore_brep3::heal::stitch::p1::*;
            pub use ::solidcore_brep4::heal::stitch::p1::*;
            pub use ::solidcore_brep5::heal::stitch::p1::*;
            pub use ::solidcore_brep6::heal::stitch::p1::*;
            pub use ::solidcore_brep7::heal::stitch::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_brep4::heal::stitch::p2::*;
            pub use ::solidcore_brep5::heal::stitch::p2::*;
            pub use ::solidcore_brep6::heal::stitch::p2::*;
        }
    }
    pub mod tolerance_defects {
        pub use ::solidcore_brep3::heal::tolerance_defects::*;
        pub use ::solidcore_brep6::heal::tolerance_defects::*;
        pub use ::solidcore_brep7::heal::tolerance_defects::*;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod intersect;
#[cfg(not(any(test, feature = "test-support")))]
pub mod intersect {
    pub use ::solidcore_base::intersect::*;
    pub use ::solidcore_geometry3::intersect::*;
    pub use ::solidcore_geometry4::intersect::*;
    pub use ::solidcore_geometry5::intersect::*;
    pub use ::solidcore_geometry6::intersect::*;
    pub use ::solidcore_geometry7::intersect::*;
    pub use ::solidcore_geometry8::intersect::*;
    pub use ::solidcore_geometry9::intersect::*;
    pub use ::solidcore_geometry10::intersect::*;
    pub use ::solidcore_intersect::intersect::*;
    pub use ::solidcore_brep1::intersect::*;
    pub use ::solidcore_brep2::intersect::*;
    pub use ::solidcore_brep3::intersect::*;
    pub use ::solidcore_brep4::intersect::*;
    pub use ::solidcore_brep6::intersect::*;
    pub use ::solidcore_brep7::intersect::*;
    pub use ::solidcore_brep8::intersect::*;
    pub mod api_intersectors {
        pub use ::solidcore_geometry5::intersect::api_intersectors::*;
        pub use ::solidcore_geometry10::intersect::api_intersectors::*;
        pub use ::solidcore_brep4::intersect::api_intersectors::*;
        pub use ::solidcore_brep7::intersect::api_intersectors::*;
    }
    pub mod curve_class {
        pub use ::solidcore_geometry3::intersect::curve_class::*;
        pub use ::solidcore_geometry4::intersect::curve_class::*;
        pub use ::solidcore_geometry5::intersect::curve_class::*;
        pub use ::solidcore_geometry6::intersect::curve_class::*;
        pub use ::solidcore_geometry7::intersect::curve_class::*;
        pub use ::solidcore_geometry8::intersect::curve_class::*;
        pub use ::solidcore_geometry9::intersect::curve_class::*;
        pub use ::solidcore_brep1::intersect::curve_class::*;
        pub use ::solidcore_brep2::intersect::curve_class::*;
        pub use ::solidcore_brep3::intersect::curve_class::*;
        pub use ::solidcore_brep6::intersect::curve_class::*;
        pub mod p1 {
            pub use ::solidcore_geometry4::intersect::curve_class::p1::*;
            pub use ::solidcore_geometry6::intersect::curve_class::p1::*;
            pub use ::solidcore_geometry7::intersect::curve_class::p1::*;
            pub use ::solidcore_geometry8::intersect::curve_class::p1::*;
            pub use ::solidcore_brep1::intersect::curve_class::p1::*;
            pub use ::solidcore_brep2::intersect::curve_class::p1::*;
            pub use ::solidcore_brep6::intersect::curve_class::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry4::intersect::curve_class::p2::*;
            pub use ::solidcore_geometry6::intersect::curve_class::p2::*;
            pub use ::solidcore_geometry8::intersect::curve_class::p2::*;
            pub use ::solidcore_geometry9::intersect::curve_class::p2::*;
            pub use ::solidcore_brep3::intersect::curve_class::p2::*;
            pub use ::solidcore_brep6::intersect::curve_class::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry4::intersect::curve_class::p3::*;
            pub use ::solidcore_geometry6::intersect::curve_class::p3::*;
            pub use ::solidcore_geometry7::intersect::curve_class::p3::*;
            pub use ::solidcore_geometry8::intersect::curve_class::p3::*;
            pub use ::solidcore_geometry9::intersect::curve_class::p3::*;
            pub use ::solidcore_brep1::intersect::curve_class::p3::*;
            pub use ::solidcore_brep6::intersect::curve_class::p3::*;
        }
        pub mod p4 {
            pub use ::solidcore_geometry5::intersect::curve_class::p4::*;
            pub use ::solidcore_geometry6::intersect::curve_class::p4::*;
            pub use ::solidcore_geometry7::intersect::curve_class::p4::*;
            pub use ::solidcore_geometry8::intersect::curve_class::p4::*;
            pub use ::solidcore_brep2::intersect::curve_class::p4::*;
            pub use ::solidcore_brep3::intersect::curve_class::p4::*;
            pub use ::solidcore_brep6::intersect::curve_class::p4::*;
        }
        pub mod p5 {
            pub use ::solidcore_geometry4::intersect::curve_class::p5::*;
            pub use ::solidcore_geometry6::intersect::curve_class::p5::*;
            pub use ::solidcore_geometry8::intersect::curve_class::p5::*;
            pub use ::solidcore_brep1::intersect::curve_class::p5::*;
            pub use ::solidcore_brep2::intersect::curve_class::p5::*;
            pub use ::solidcore_brep6::intersect::curve_class::p5::*;
        }
        pub mod p6 {
            pub use ::solidcore_geometry4::intersect::curve_class::p6::*;
            pub use ::solidcore_geometry6::intersect::curve_class::p6::*;
            pub use ::solidcore_geometry8::intersect::curve_class::p6::*;
            pub use ::solidcore_geometry9::intersect::curve_class::p6::*;
            pub use ::solidcore_brep2::intersect::curve_class::p6::*;
            pub use ::solidcore_brep6::intersect::curve_class::p6::*;
        }
        pub mod p7 {
            pub use ::solidcore_geometry4::intersect::curve_class::p7::*;
            pub use ::solidcore_geometry5::intersect::curve_class::p7::*;
            pub use ::solidcore_geometry6::intersect::curve_class::p7::*;
            pub use ::solidcore_geometry7::intersect::curve_class::p7::*;
            pub use ::solidcore_geometry8::intersect::curve_class::p7::*;
            pub use ::solidcore_geometry9::intersect::curve_class::p7::*;
            pub use ::solidcore_brep1::intersect::curve_class::p7::*;
            pub use ::solidcore_brep3::intersect::curve_class::p7::*;
            pub use ::solidcore_brep6::intersect::curve_class::p7::*;
        }
        pub mod p8 {
            pub use ::solidcore_geometry3::intersect::curve_class::p8::*;
            pub use ::solidcore_geometry4::intersect::curve_class::p8::*;
            pub use ::solidcore_geometry6::intersect::curve_class::p8::*;
            pub use ::solidcore_geometry8::intersect::curve_class::p8::*;
            pub use ::solidcore_geometry9::intersect::curve_class::p8::*;
        }
        pub mod p9 {
            pub use ::solidcore_geometry8::intersect::curve_class::p9::*;
            pub use ::solidcore_brep1::intersect::curve_class::p9::*;
            pub use ::solidcore_brep6::intersect::curve_class::p9::*;
        }
    }
    pub mod point_class {
        pub use ::solidcore_base::intersect::point_class::*;
        pub use ::solidcore_geometry3::intersect::point_class::*;
        pub use ::solidcore_geometry4::intersect::point_class::*;
        pub use ::solidcore_geometry5::intersect::point_class::*;
        pub use ::solidcore_geometry6::intersect::point_class::*;
        pub use ::solidcore_geometry8::intersect::point_class::*;
        pub use ::solidcore_brep2::intersect::point_class::*;
        pub use ::solidcore_brep3::intersect::point_class::*;
        pub use ::solidcore_brep6::intersect::point_class::*;
    }
    pub mod surface_drop_curve {
        pub use ::solidcore_geometry4::intersect::surface_drop_curve::*;
        pub use ::solidcore_geometry6::intersect::surface_drop_curve::*;
        pub use ::solidcore_geometry7::intersect::surface_drop_curve::*;
        pub use ::solidcore_geometry8::intersect::surface_drop_curve::*;
        pub use ::solidcore_geometry9::intersect::surface_drop_curve::*;
        pub use ::solidcore_intersect::intersect::surface_drop_curve::*;
    }
    pub mod surface_drop_lib {
        pub use ::solidcore_base::intersect::surface_drop_lib::*;
        pub use ::solidcore_geometry3::intersect::surface_drop_lib::*;
        pub use ::solidcore_geometry4::intersect::surface_drop_lib::*;
        pub use ::solidcore_geometry5::intersect::surface_drop_lib::*;
        pub use ::solidcore_geometry6::intersect::surface_drop_lib::*;
        pub use ::solidcore_geometry7::intersect::surface_drop_lib::*;
        pub use ::solidcore_geometry8::intersect::surface_drop_lib::*;
        pub use ::solidcore_geometry9::intersect::surface_drop_lib::*;
        pub use ::solidcore_intersect::intersect::surface_drop_lib::*;
        pub mod boundary_moves {
            pub use ::solidcore_geometry4::intersect::surface_drop_lib::boundary_moves::*;
            pub use ::solidcore_geometry5::intersect::surface_drop_lib::boundary_moves::*;
            pub use ::solidcore_geometry6::intersect::surface_drop_lib::boundary_moves::*;
            pub use ::solidcore_geometry8::intersect::surface_drop_lib::boundary_moves::*;
        }
        pub mod clamped_sliver {
            pub use ::solidcore_geometry4::intersect::surface_drop_lib::clamped_sliver::*;
            pub use ::solidcore_geometry5::intersect::surface_drop_lib::clamped_sliver::*;
            pub use ::solidcore_geometry6::intersect::surface_drop_lib::clamped_sliver::*;
            pub use ::solidcore_geometry8::intersect::surface_drop_lib::clamped_sliver::*;
        }
        pub mod cylinder_section {
            pub use ::solidcore_geometry3::intersect::surface_drop_lib::cylinder_section::*;
            pub use ::solidcore_geometry6::intersect::surface_drop_lib::cylinder_section::*;
            pub use ::solidcore_geometry8::intersect::surface_drop_lib::cylinder_section::*;
        }
        pub mod knot_lines {
            pub use ::solidcore_geometry4::intersect::surface_drop_lib::knot_lines::*;
            pub use ::solidcore_geometry6::intersect::surface_drop_lib::knot_lines::*;
            pub use ::solidcore_geometry8::intersect::surface_drop_lib::knot_lines::*;
            pub use ::solidcore_geometry9::intersect::surface_drop_lib::knot_lines::*;
            pub use ::solidcore_intersect::intersect::surface_drop_lib::knot_lines::*;
        }
        pub mod p1 {
            pub use ::solidcore_base::intersect::surface_drop_lib::p1::*;
            pub use ::solidcore_geometry4::intersect::surface_drop_lib::p1::*;
            pub use ::solidcore_geometry5::intersect::surface_drop_lib::p1::*;
            pub use ::solidcore_geometry6::intersect::surface_drop_lib::p1::*;
            pub use ::solidcore_geometry8::intersect::surface_drop_lib::p1::*;
            pub use ::solidcore_intersect::intersect::surface_drop_lib::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_base::intersect::surface_drop_lib::p2::*;
            pub use ::solidcore_geometry4::intersect::surface_drop_lib::p2::*;
            pub use ::solidcore_geometry6::intersect::surface_drop_lib::p2::*;
            pub use ::solidcore_geometry8::intersect::surface_drop_lib::p2::*;
            pub use ::solidcore_intersect::intersect::surface_drop_lib::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_base::intersect::surface_drop_lib::p3::*;
            pub use ::solidcore_geometry4::intersect::surface_drop_lib::p3::*;
            pub use ::solidcore_geometry5::intersect::surface_drop_lib::p3::*;
            pub use ::solidcore_geometry6::intersect::surface_drop_lib::p3::*;
            pub use ::solidcore_geometry7::intersect::surface_drop_lib::p3::*;
            pub use ::solidcore_geometry8::intersect::surface_drop_lib::p3::*;
            pub use ::solidcore_intersect::intersect::surface_drop_lib::p3::*;
        }
    }
    pub mod surface_intersector {
        pub use ::solidcore_base::intersect::surface_intersector::*;
        pub use ::solidcore_geometry4::intersect::surface_intersector::*;
        pub use ::solidcore_geometry5::intersect::surface_intersector::*;
        pub use ::solidcore_geometry6::intersect::surface_intersector::*;
        pub use ::solidcore_geometry7::intersect::surface_intersector::*;
        pub use ::solidcore_geometry9::intersect::surface_intersector::*;
        pub use ::solidcore_intersect::intersect::surface_intersector::*;
        pub mod p1 {
            pub use ::solidcore_geometry4::intersect::surface_intersector::p1::*;
            pub use ::solidcore_geometry6::intersect::surface_intersector::p1::*;
            pub use ::solidcore_intersect::intersect::surface_intersector::p1::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry9::intersect::surface_intersector::p3::*;
            pub use ::solidcore_intersect::intersect::surface_intersector::p3::*;
        }
        pub mod sphere_span {
            pub use ::solidcore_base::intersect::surface_intersector::sphere_span::*;
            pub use ::solidcore_geometry5::intersect::surface_intersector::sphere_span::*;
            pub use ::solidcore_geometry7::intersect::surface_intersector::sphere_span::*;
            pub use ::solidcore_intersect::intersect::surface_intersector::sphere_span::*;
        }
    }
    pub mod surface_silhouette {
        pub use ::solidcore_geometry4::intersect::surface_silhouette::*;
        pub use ::solidcore_geometry8::intersect::surface_silhouette::*;
        pub use ::solidcore_geometry9::intersect::surface_silhouette::*;
        pub use ::solidcore_intersect::intersect::surface_silhouette::*;
    }
    pub mod surface_tracer {
        pub use ::solidcore_geometry4::intersect::surface_tracer::*;
        pub use ::solidcore_geometry6::intersect::surface_tracer::*;
        pub use ::solidcore_geometry8::intersect::surface_tracer::*;
        pub use ::solidcore_intersect::intersect::surface_tracer::*;
    }
    pub mod topology_solver {
        pub use ::solidcore_brep1::intersect::topology_solver::*;
        pub use ::solidcore_brep2::intersect::topology_solver::*;
        pub use ::solidcore_brep3::intersect::topology_solver::*;
        pub use ::solidcore_brep6::intersect::topology_solver::*;
        pub mod p1 {
            pub use ::solidcore_brep2::intersect::topology_solver::p1::*;
            pub use ::solidcore_brep3::intersect::topology_solver::p1::*;
            pub use ::solidcore_brep6::intersect::topology_solver::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_brep1::intersect::topology_solver::p2::*;
            pub use ::solidcore_brep2::intersect::topology_solver::p2::*;
            pub use ::solidcore_brep3::intersect::topology_solver::p2::*;
            pub use ::solidcore_brep6::intersect::topology_solver::p2::*;
        }
        pub mod projected_bound {
            pub use ::solidcore_brep1::intersect::topology_solver::projected_bound::*;
            pub use ::solidcore_brep3::intersect::topology_solver::projected_bound::*;
        }
    }
    pub mod trace_refit {
        pub use ::solidcore_geometry4::intersect::trace_refit::*;
        pub use ::solidcore_geometry5::intersect::trace_refit::*;
        pub use ::solidcore_geometry6::intersect::trace_refit::*;
        pub use ::solidcore_geometry8::intersect::trace_refit::*;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod mass;
#[cfg(not(any(test, feature = "test-support")))]
pub mod mass {
    pub use ::solidcore_geometry2::mass::*;
    pub use ::solidcore_geometry3::mass::*;
    pub use ::solidcore_geometry6::mass::*;
    pub use ::solidcore_brep1::mass::*;
    pub use ::solidcore_brep2::mass::*;
    pub use ::solidcore_brep3::mass::*;
    pub use ::solidcore_brep4::mass::*;
    pub use ::solidcore_brep7::mass::*;
    pub mod enclosure {
        pub use ::solidcore_geometry3::mass::enclosure::*;
        pub use ::solidcore_brep3::mass::enclosure::*;
    }
    pub mod integrator {
        pub use ::solidcore_geometry2::mass::integrator::*;
        pub use ::solidcore_geometry6::mass::integrator::*;
        pub use ::solidcore_brep1::mass::integrator::*;
        pub use ::solidcore_brep2::mass::integrator::*;
        pub use ::solidcore_brep3::mass::integrator::*;
        pub use ::solidcore_brep4::mass::integrator::*;
        pub use ::solidcore_brep7::mass::integrator::*;
        pub mod properties {
            pub use ::solidcore_brep1::mass::integrator::properties::*;
            pub use ::solidcore_brep3::mass::integrator::properties::*;
            pub use ::solidcore_brep4::mass::integrator::properties::*;
            pub use ::solidcore_brep7::mass::integrator::properties::*;
        }
    }
    pub mod loop_area {
        pub use ::solidcore_geometry2::mass::loop_area::*;
        pub use ::solidcore_geometry6::mass::loop_area::*;
        pub use ::solidcore_brep1::mass::loop_area::*;
    }
    pub mod loop_moments {
        pub use ::solidcore_geometry3::mass::loop_moments::*;
        pub use ::solidcore_geometry6::mass::loop_moments::*;
        pub use ::solidcore_brep2::mass::loop_moments::*;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod nurbs;
#[cfg(not(any(test, feature = "test-support")))]
pub mod nurbs {
    pub use ::solidcore_base::nurbs::*;
    pub use ::solidcore_geom::nurbs::*;
    pub use ::solidcore_geometry1::nurbs::*;
    pub use ::solidcore_geometry2::nurbs::*;
    pub use ::solidcore_geometry3::nurbs::*;
    pub use ::solidcore_geometry4::nurbs::*;
    pub use ::solidcore_geometry5::nurbs::*;
    pub use ::solidcore_geometry6::nurbs::*;
    pub use ::solidcore_geometry7::nurbs::*;
    pub use ::solidcore_geometry8::nurbs::*;
    pub use ::solidcore_geometry9::nurbs::*;
    pub use ::solidcore_geometry10::nurbs::*;
    pub use ::solidcore_brep2::nurbs::*;
    pub mod b_spline_curve {
        pub use ::solidcore_geometry2::nurbs::b_spline_curve::*;
        pub use ::solidcore_geometry3::nurbs::b_spline_curve::*;
        pub use ::solidcore_geometry4::nurbs::b_spline_curve::*;
        pub use ::solidcore_geometry6::nurbs::b_spline_curve::*;
        pub use ::solidcore_geometry8::nurbs::b_spline_curve::*;
        pub use ::solidcore_geometry9::nurbs::b_spline_curve::*;
        pub mod p1 {
            pub use ::solidcore_geometry3::nurbs::b_spline_curve::p1::*;
            pub use ::solidcore_geometry6::nurbs::b_spline_curve::p1::*;
            pub use ::solidcore_geometry8::nurbs::b_spline_curve::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry3::nurbs::b_spline_curve::p2::*;
            pub use ::solidcore_geometry6::nurbs::b_spline_curve::p2::*;
            pub use ::solidcore_geometry8::nurbs::b_spline_curve::p2::*;
            pub use ::solidcore_geometry9::nurbs::b_spline_curve::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry2::nurbs::b_spline_curve::p3::*;
            pub use ::solidcore_geometry3::nurbs::b_spline_curve::p3::*;
            pub use ::solidcore_geometry4::nurbs::b_spline_curve::p3::*;
            pub use ::solidcore_geometry6::nurbs::b_spline_curve::p3::*;
            pub use ::solidcore_geometry8::nurbs::b_spline_curve::p3::*;
            pub use ::solidcore_geometry9::nurbs::b_spline_curve::p3::*;
        }
        pub mod trim_image {
            pub use ::solidcore_geometry3::nurbs::b_spline_curve::trim_image::*;
            pub use ::solidcore_geometry6::nurbs::b_spline_curve::trim_image::*;
            pub use ::solidcore_geometry8::nurbs::b_spline_curve::trim_image::*;
        }
    }
    pub mod b_spline_curve_n_lib {
        pub use ::solidcore_geom::nurbs::b_spline_curve_n_lib::*;
        pub use ::solidcore_geometry3::nurbs::b_spline_curve_n_lib::*;
        pub use ::solidcore_geometry4::nurbs::b_spline_curve_n_lib::*;
        pub use ::solidcore_geometry6::nurbs::b_spline_curve_n_lib::*;
        pub use ::solidcore_geometry9::nurbs::b_spline_curve_n_lib::*;
    }
    pub mod b_spline_surface {
        pub use ::solidcore_base::nurbs::b_spline_surface::*;
        pub use ::solidcore_geometry3::nurbs::b_spline_surface::*;
        pub use ::solidcore_geometry4::nurbs::b_spline_surface::*;
        pub use ::solidcore_geometry5::nurbs::b_spline_surface::*;
        pub use ::solidcore_geometry6::nurbs::b_spline_surface::*;
        pub use ::solidcore_geometry8::nurbs::b_spline_surface::*;
        pub use ::solidcore_geometry9::nurbs::b_spline_surface::*;
        pub mod p1 {
            pub use ::solidcore_base::nurbs::b_spline_surface::p1::*;
            pub use ::solidcore_geometry3::nurbs::b_spline_surface::p1::*;
            pub use ::solidcore_geometry8::nurbs::b_spline_surface::p1::*;
            pub use ::solidcore_geometry9::nurbs::b_spline_surface::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry3::nurbs::b_spline_surface::p2::*;
            pub use ::solidcore_geometry4::nurbs::b_spline_surface::p2::*;
            pub use ::solidcore_geometry5::nurbs::b_spline_surface::p2::*;
            pub use ::solidcore_geometry6::nurbs::b_spline_surface::p2::*;
            pub use ::solidcore_geometry8::nurbs::b_spline_surface::p2::*;
            pub use ::solidcore_geometry9::nurbs::b_spline_surface::p2::*;
        }
    }
    pub mod b_spline_surface_n_lib {
        pub use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::*;
        pub use ::solidcore_geometry4::nurbs::b_spline_surface_n_lib::*;
        pub use ::solidcore_geometry6::nurbs::b_spline_surface_n_lib::*;
        pub use ::solidcore_geometry9::nurbs::b_spline_surface_n_lib::*;
        pub use ::solidcore_geometry10::nurbs::b_spline_surface_n_lib::*;
        pub use ::solidcore_brep2::nurbs::b_spline_surface_n_lib::*;
        pub mod p1 {
            pub use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p1::*;
            pub use ::solidcore_geometry10::nurbs::b_spline_surface_n_lib::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p2::*;
            pub use ::solidcore_geometry4::nurbs::b_spline_surface_n_lib::p2::*;
            pub use ::solidcore_geometry6::nurbs::b_spline_surface_n_lib::p2::*;
            pub use ::solidcore_geometry9::nurbs::b_spline_surface_n_lib::p2::*;
            pub use ::solidcore_geometry10::nurbs::b_spline_surface_n_lib::p2::*;
            pub use ::solidcore_brep2::nurbs::b_spline_surface_n_lib::p2::*;
        }
    }
    pub mod certificate {
        pub use ::solidcore_geometry4::nurbs::certificate::*;
        pub use ::solidcore_geometry7::nurbs::certificate::*;
        pub use ::solidcore_geometry10::nurbs::certificate::*;
    }
    pub mod crv_fit {
        pub use ::solidcore_geometry1::nurbs::crv_fit::*;
        pub use ::solidcore_geometry2::nurbs::crv_fit::*;
        pub use ::solidcore_geometry3::nurbs::crv_fit::*;
    }
    pub mod curve_enclosure {
        pub use ::solidcore_geom::nurbs::curve_enclosure::*;
        pub use ::solidcore_geometry2::nurbs::curve_enclosure::*;
        pub use ::solidcore_geometry3::nurbs::curve_enclosure::*;
    }
    pub mod gordon {
        pub use ::solidcore_geometry3::nurbs::gordon::*;
        pub use ::solidcore_geometry4::nurbs::gordon::*;
        pub use ::solidcore_geometry6::nurbs::gordon::*;
        pub use ::solidcore_geometry10::nurbs::gordon::*;
    }
    pub mod math {
        pub use ::solidcore_base::nurbs::math::*;
        pub use ::solidcore_geometry1::nurbs::math::*;
    }
    pub mod network {
        pub use ::solidcore_geometry3::nurbs::network::*;
        pub use ::solidcore_geometry5::nurbs::network::*;
        pub use ::solidcore_geometry7::nurbs::network::*;
        pub use ::solidcore_geometry10::nurbs::network::*;
        pub mod sources {
            pub use ::solidcore_geometry5::nurbs::network::sources::*;
            pub use ::solidcore_geometry7::nurbs::network::sources::*;
            pub use ::solidcore_geometry10::nurbs::network::sources::*;
        }
    }
    pub mod srf_adv {
        pub use ::solidcore_geometry1::nurbs::srf_adv::*;
        pub use ::solidcore_geometry2::nurbs::srf_adv::*;
    }
    pub mod srf_deviation {
        pub use ::solidcore_geometry2::nurbs::srf_deviation::*;
        pub use ::solidcore_geometry7::nurbs::srf_deviation::*;
    }
    pub mod srf_offset {
        pub use ::solidcore_geometry1::nurbs::srf_offset::*;
        pub use ::solidcore_geometry2::nurbs::srf_offset::*;
    }
    pub mod srf_rebuild {
        pub use ::solidcore_geometry2::nurbs::srf_rebuild::*;
        pub use ::solidcore_geometry6::nurbs::srf_rebuild::*;
    }
    pub mod srf_tool {
        pub use ::solidcore_geometry1::nurbs::srf_tool::*;
        pub use ::solidcore_geometry2::nurbs::srf_tool::*;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod offset;
#[cfg(not(any(test, feature = "test-support")))]
pub mod offset {
    pub use ::solidcore_geometry1::offset::*;
    pub use ::solidcore_geometry2::offset::*;
    pub use ::solidcore_geometry3::offset::*;
    pub use ::solidcore_geometry4::offset::*;
    pub use ::solidcore_geometry5::offset::*;
    pub use ::solidcore_geometry6::offset::*;
    pub use ::solidcore_geometry7::offset::*;
    pub use ::solidcore_geometry8::offset::*;
    pub use ::solidcore_geometry9::offset::*;
    pub use ::solidcore_geometry10::offset::*;
    pub mod construction {
        pub use ::solidcore_geometry1::offset::construction::*;
        pub use ::solidcore_geometry2::offset::construction::*;
        pub use ::solidcore_geometry3::offset::construction::*;
        pub use ::solidcore_geometry5::offset::construction::*;
        pub use ::solidcore_geometry6::offset::construction::*;
        pub use ::solidcore_geometry7::offset::construction::*;
        pub mod sheets {
            pub use ::solidcore_geometry2::offset::construction::sheets::*;
            pub use ::solidcore_geometry3::offset::construction::sheets::*;
            pub use ::solidcore_geometry5::offset::construction::sheets::*;
            pub use ::solidcore_geometry6::offset::construction::sheets::*;
            pub use ::solidcore_geometry7::offset::construction::sheets::*;
            pub mod revolution {
                pub use ::solidcore_geometry2::offset::construction::sheets::revolution::*;
                pub use ::solidcore_geometry5::offset::construction::sheets::revolution::*;
                pub use ::solidcore_geometry7::offset::construction::sheets::revolution::*;
            }
        }
    }
    pub mod draft {
        pub use ::solidcore_geometry4::offset::draft::*;
        pub use ::solidcore_geometry6::offset::draft::*;
        pub use ::solidcore_geometry8::offset::draft::*;
        pub use ::solidcore_geometry9::offset::draft::*;
        pub use ::solidcore_geometry10::offset::draft::*;
        pub mod definition {
            pub use ::solidcore_geometry4::offset::draft::definition::*;
            pub use ::solidcore_geometry6::offset::draft::definition::*;
            pub use ::solidcore_geometry8::offset::draft::definition::*;
            pub use ::solidcore_geometry9::offset::draft::definition::*;
            pub use ::solidcore_geometry10::offset::draft::definition::*;
        }
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod primitive;
#[cfg(not(any(test, feature = "test-support")))]
pub mod primitive {
    pub use ::solidcore_base::primitive::*;
    pub use ::solidcore_geometry5::primitive::*;
    pub use ::solidcore_geometry10::primitive::*;
    pub use ::solidcore_brep2::primitive::*;
    pub use ::solidcore_brep3::primitive::*;
    pub use ::solidcore_brep4::primitive::*;
    pub use ::solidcore_brep5::primitive::*;
    pub use ::solidcore_brep7::primitive::*;
    pub use ::solidcore_brep8::primitive::*;
    pub mod api_curves {
        pub use ::solidcore_base::primitive::api_curves::*;
        pub use ::solidcore_geometry5::primitive::api_curves::*;
        pub use ::solidcore_geometry10::primitive::api_curves::*;
    }
    pub mod api_trim_ops {
        pub use ::solidcore_brep5::primitive::api_trim_ops::*;
        pub use ::solidcore_brep8::primitive::api_trim_ops::*;
    }
    pub mod primitive_creation {
        pub use ::solidcore_brep2::primitive::primitive_creation::*;
        pub use ::solidcore_brep3::primitive::primitive_creation::*;
        pub use ::solidcore_brep4::primitive::primitive_creation::*;
        pub use ::solidcore_brep5::primitive::primitive_creation::*;
        pub use ::solidcore_brep7::primitive::primitive_creation::*;
        pub use ::solidcore_brep8::primitive::primitive_creation::*;
        pub mod model {
            pub use ::solidcore_brep4::primitive::primitive_creation::model::*;
            pub use ::solidcore_brep5::primitive::primitive_creation::model::*;
            pub use ::solidcore_brep8::primitive::primitive_creation::model::*;
        }
        pub mod p1 {
            pub use ::solidcore_brep4::primitive::primitive_creation::p1::*;
            pub use ::solidcore_brep5::primitive::primitive_creation::p1::*;
            pub use ::solidcore_brep8::primitive::primitive_creation::p1::*;
            pub mod boolean {
                pub use ::solidcore_brep5::primitive::primitive_creation::p1::boolean::*;
                pub use ::solidcore_brep8::primitive::primitive_creation::p1::boolean::*;
            }
            pub mod offset_profile {
                pub use ::solidcore_brep5::primitive::primitive_creation::p1::offset_profile::*;
                pub use ::solidcore_brep8::primitive::primitive_creation::p1::offset_profile::*;
            }
            pub mod primitives {
                pub use ::solidcore_brep5::primitive::primitive_creation::p1::primitives::*;
                pub use ::solidcore_brep8::primitive::primitive_creation::p1::primitives::*;
            }
        }
        pub mod p2 {
            pub use ::solidcore_brep4::primitive::primitive_creation::p2::*;
            pub use ::solidcore_brep5::primitive::primitive_creation::p2::*;
            pub use ::solidcore_brep7::primitive::primitive_creation::p2::*;
            pub use ::solidcore_brep8::primitive::primitive_creation::p2::*;
            pub mod taper_walls {
                pub use ::solidcore_brep5::primitive::primitive_creation::p2::taper_walls::*;
                pub use ::solidcore_brep7::primitive::primitive_creation::p2::taper_walls::*;
            }
        }
        pub mod p3 {
            pub use ::solidcore_brep2::primitive::primitive_creation::p3::*;
            pub use ::solidcore_brep3::primitive::primitive_creation::p3::*;
            pub use ::solidcore_brep4::primitive::primitive_creation::p3::*;
            pub use ::solidcore_brep5::primitive::primitive_creation::p3::*;
            pub use ::solidcore_brep7::primitive::primitive_creation::p3::*;
            pub use ::solidcore_brep8::primitive::primitive_creation::p3::*;
            pub mod access {
                pub use ::solidcore_brep5::primitive::primitive_creation::p3::access::*;
                pub use ::solidcore_brep7::primitive::primitive_creation::p3::access::*;
            }
            pub mod construct {
                pub use ::solidcore_brep5::primitive::primitive_creation::p3::construct::*;
                pub use ::solidcore_brep8::primitive::primitive_creation::p3::construct::*;
            }
        }
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod prism;
#[cfg(not(any(test, feature = "test-support")))]
pub mod prism {
    pub use ::solidcore_base::prism::*;
    pub use ::solidcore_geometry2::prism::*;
    pub use ::solidcore_geometry3::prism::*;
    pub use ::solidcore_geometry4::prism::*;
    pub use ::solidcore_geometry5::prism::*;
    pub use ::solidcore_geometry6::prism::*;
    pub use ::solidcore_geometry7::prism::*;
    pub use ::solidcore_geometry9::prism::*;
    pub use ::solidcore_geometry10::prism::*;
    pub use ::solidcore_brep2::prism::*;
    pub use ::solidcore_brep5::prism::*;
    pub use ::solidcore_brep7::prism::*;
    pub use ::solidcore_brep8::prism::*;
    pub mod measure {
        pub use ::solidcore_brep5::prism::measure::*;
        pub use ::solidcore_brep7::prism::measure::*;
    }
    pub mod profile {
        pub use ::solidcore_base::prism::profile::*;
        pub use ::solidcore_geometry2::prism::profile::*;
        pub use ::solidcore_geometry3::prism::profile::*;
        pub use ::solidcore_geometry4::prism::profile::*;
        pub use ::solidcore_geometry5::prism::profile::*;
        pub use ::solidcore_geometry6::prism::profile::*;
        pub use ::solidcore_geometry7::prism::profile::*;
        pub use ::solidcore_geometry9::prism::profile::*;
        pub use ::solidcore_geometry10::prism::profile::*;
        pub mod line_family {
            pub use ::solidcore_geometry2::prism::profile::line_family::*;
            pub use ::solidcore_geometry3::prism::profile::line_family::*;
            pub use ::solidcore_geometry4::prism::profile::line_family::*;
            pub use ::solidcore_geometry5::prism::profile::line_family::*;
            pub use ::solidcore_geometry7::prism::profile::line_family::*;
            pub use ::solidcore_geometry9::prism::profile::line_family::*;
            pub use ::solidcore_geometry10::prism::profile::line_family::*;
            pub mod clip {
                pub use ::solidcore_geometry5::prism::profile::line_family::clip::*;
                pub use ::solidcore_geometry7::prism::profile::line_family::clip::*;
                pub use ::solidcore_geometry9::prism::profile::line_family::clip::*;
                pub use ::solidcore_geometry10::prism::profile::line_family::clip::*;
            }
        }
    }
    pub mod read {
        pub use ::solidcore_geometry4::prism::read::*;
        pub use ::solidcore_geometry5::prism::read::*;
        pub use ::solidcore_geometry6::prism::read::*;
        pub use ::solidcore_geometry10::prism::read::*;
        pub use ::solidcore_brep8::prism::read::*;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod profile;
#[cfg(not(any(test, feature = "test-support")))]
pub mod profile {
    pub use ::solidcore_base::profile::*;
    pub use crate::profile_count;
    pub use crate::profile_scope;
}
#[cfg(any(test, feature = "test-support"))]
pub mod query;
#[cfg(not(any(test, feature = "test-support")))]
pub mod query {
    pub use ::solidcore_geom::query::*;
    pub use ::solidcore_geometry1::query::*;
    pub use ::solidcore_geometry3::query::*;
    pub use ::solidcore_geometry4::query::*;
    pub use ::solidcore_geometry5::query::*;
    pub use ::solidcore_geometry6::query::*;
    pub use ::solidcore_geometry7::query::*;
    pub use ::solidcore_geometry8::query::*;
    pub use ::solidcore_geometry9::query::*;
    pub use ::solidcore_brep1::query::*;
    pub use ::solidcore_brep2::query::*;
    pub use ::solidcore_brep3::query::*;
    pub use ::solidcore_brep4::query::*;
    pub use ::solidcore_brep5::query::*;
    pub use ::solidcore_brep6::query::*;
    pub use ::solidcore_brep7::query::*;
    pub use ::solidcore_brep8::query::*;
    pub mod api_queries {
        pub use ::solidcore_geometry3::query::api_queries::*;
        pub use ::solidcore_geometry8::query::api_queries::*;
        pub use ::solidcore_brep1::query::api_queries::*;
        pub use ::solidcore_brep3::query::api_queries::*;
        pub use ::solidcore_brep4::query::api_queries::*;
        pub use ::solidcore_brep5::query::api_queries::*;
        pub use ::solidcore_brep6::query::api_queries::*;
    }
    pub mod brep {
        pub use ::solidcore_geom::query::brep::*;
        pub use ::solidcore_geometry4::query::brep::*;
        pub use ::solidcore_geometry6::query::brep::*;
        pub use ::solidcore_brep1::query::brep::*;
        pub use ::solidcore_brep2::query::brep::*;
        pub use ::solidcore_brep3::query::brep::*;
        pub use ::solidcore_brep5::query::brep::*;
        pub use ::solidcore_brep6::query::brep::*;
        pub mod ray {
            pub use ::solidcore_geometry4::query::brep::ray::*;
            pub use ::solidcore_geometry6::query::brep::ray::*;
            pub use ::solidcore_brep1::query::brep::ray::*;
            pub use ::solidcore_brep2::query::brep::ray::*;
            pub use ::solidcore_brep6::query::brep::ray::*;
            pub mod live {
                pub use ::solidcore_brep2::query::brep::ray::live::*;
                pub use ::solidcore_brep6::query::brep::ray::live::*;
            }
        }
    }
    pub mod contact {
        pub use ::solidcore_brep2::query::contact::*;
        pub use ::solidcore_brep5::query::contact::*;
        pub use ::solidcore_brep7::query::contact::*;
    }
    pub mod curve_surface_gap {
        pub use ::solidcore_geometry4::query::curve_surface_gap::*;
        pub use ::solidcore_geometry5::query::curve_surface_gap::*;
        pub use ::solidcore_geometry6::query::curve_surface_gap::*;
        pub use ::solidcore_geometry7::query::curve_surface_gap::*;
        pub use ::solidcore_geometry8::query::curve_surface_gap::*;
        pub use ::solidcore_brep1::query::curve_surface_gap::*;
        pub use ::solidcore_brep2::query::curve_surface_gap::*;
        pub mod cone_residual {
            pub use ::solidcore_geometry5::query::curve_surface_gap::cone_residual::*;
            pub use ::solidcore_geometry7::query::curve_surface_gap::cone_residual::*;
        }
        pub mod polynomial_pieces {
            pub use ::solidcore_geometry4::query::curve_surface_gap::polynomial_pieces::*;
            pub use ::solidcore_geometry8::query::curve_surface_gap::polynomial_pieces::*;
        }
    }
    pub mod distance_bound {
        pub use ::solidcore_geometry4::query::distance_bound::*;
        pub use ::solidcore_geometry5::query::distance_bound::*;
        pub use ::solidcore_geometry8::query::distance_bound::*;
        pub use ::solidcore_geometry9::query::distance_bound::*;
        pub use ::solidcore_brep2::query::distance_bound::*;
    }
    pub mod edge {
        pub use ::solidcore_geometry4::query::edge::*;
        pub use ::solidcore_geometry6::query::edge::*;
        pub use ::solidcore_geometry8::query::edge::*;
        pub use ::solidcore_brep1::query::edge::*;
        pub use ::solidcore_brep2::query::edge::*;
    }
    pub mod edge_contacts {
        pub use ::solidcore_brep5::query::edge_contacts::*;
        pub use ::solidcore_brep7::query::edge_contacts::*;
    }
    pub mod face {
        pub use ::solidcore_geometry3::query::face::*;
        pub use ::solidcore_geometry4::query::face::*;
        pub use ::solidcore_geometry6::query::face::*;
        pub use ::solidcore_geometry8::query::face::*;
        pub use ::solidcore_brep1::query::face::*;
        pub use ::solidcore_brep2::query::face::*;
        pub use ::solidcore_brep3::query::face::*;
        pub use ::solidcore_brep5::query::face::*;
        pub use ::solidcore_brep6::query::face::*;
        pub mod bounds_memo {
            pub use ::solidcore_geometry4::query::face::bounds_memo::*;
            pub use ::solidcore_geometry6::query::face::bounds_memo::*;
            pub use ::solidcore_brep1::query::face::bounds_memo::*;
        }
        pub mod p1 {
            pub use ::solidcore_geometry4::query::face::p1::*;
            pub use ::solidcore_geometry6::query::face::p1::*;
            pub use ::solidcore_geometry8::query::face::p1::*;
            pub use ::solidcore_brep2::query::face::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry3::query::face::p2::*;
            pub use ::solidcore_geometry4::query::face::p2::*;
            pub use ::solidcore_geometry6::query::face::p2::*;
            pub use ::solidcore_geometry8::query::face::p2::*;
            pub use ::solidcore_brep1::query::face::p2::*;
            pub use ::solidcore_brep3::query::face::p2::*;
            pub use ::solidcore_brep5::query::face::p2::*;
            pub use ::solidcore_brep6::query::face::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry4::query::face::p3::*;
            pub use ::solidcore_geometry6::query::face::p3::*;
            pub use ::solidcore_geometry8::query::face::p3::*;
            pub use ::solidcore_brep2::query::face::p3::*;
            pub use ::solidcore_brep6::query::face::p3::*;
        }
        pub mod p4 {
            pub use ::solidcore_brep1::query::face::p4::*;
            pub use ::solidcore_brep3::query::face::p4::*;
            pub use ::solidcore_brep6::query::face::p4::*;
        }
    }
    pub mod face_surface {
        pub use ::solidcore_brep4::query::face_surface::*;
        pub use ::solidcore_brep7::query::face_surface::*;
    }
    pub mod r#loop {
        pub use ::solidcore_geometry4::query::r#loop::*;
        pub use ::solidcore_geometry5::query::r#loop::*;
        pub use ::solidcore_geometry6::query::r#loop::*;
        pub use ::solidcore_geometry8::query::r#loop::*;
        pub use ::solidcore_brep1::query::r#loop::*;
    }
    pub mod planar_disjoint {
        pub use ::solidcore_brep5::query::planar_disjoint::*;
        pub use ::solidcore_brep7::query::planar_disjoint::*;
    }
    pub mod poly {
        pub use ::solidcore_geometry1::query::poly::*;
        pub use ::solidcore_brep1::query::poly::*;
    }
    pub mod pull_side {
        pub use ::solidcore_brep5::query::pull_side::*;
        pub use ::solidcore_brep7::query::pull_side::*;
    }
    pub mod self_intersection {
        pub use ::solidcore_brep3::query::self_intersection::*;
        pub use ::solidcore_brep4::query::self_intersection::*;
        pub use ::solidcore_brep6::query::self_intersection::*;
    }
    pub mod tangent_edge {
        pub use ::solidcore_geometry1::query::tangent_edge::*;
        pub use ::solidcore_brep1::query::tangent_edge::*;
    }
    pub mod tool_reach {
        pub use ::solidcore_brep5::query::tool_reach::*;
        pub use ::solidcore_brep8::query::tool_reach::*;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod surface;
#[cfg(not(any(test, feature = "test-support")))]
pub mod surface {
    pub use ::solidcore_base::surface::*;
    pub use ::solidcore_geom::surface::*;
    pub use ::solidcore_geometry1::surface::*;
    pub use ::solidcore_geometry2::surface::*;
    pub use ::solidcore_geometry3::surface::*;
    pub use ::solidcore_geometry4::surface::*;
    pub use ::solidcore_geometry5::surface::*;
    pub use ::solidcore_geometry6::surface::*;
    pub use ::solidcore_geometry7::surface::*;
    pub use ::solidcore_geometry8::surface::*;
    pub use ::solidcore_geometry9::surface::*;
    pub use ::solidcore_geometry10::surface::*;
    pub use ::solidcore_intersect::surface::*;
    pub use ::solidcore_brep1::surface::*;
    pub use ::solidcore_brep2::surface::*;
    pub use ::solidcore_brep3::surface::*;
    pub use ::solidcore_brep4::surface::*;
    pub use ::solidcore_brep5::surface::*;
    pub use ::solidcore_brep6::surface::*;
    pub use ::solidcore_brep7::surface::*;
    pub mod b_spline_volume {
        pub use ::solidcore_geometry4::surface::b_spline_volume::*;
        pub use ::solidcore_geometry5::surface::b_spline_volume::*;
        pub use ::solidcore_geometry6::surface::b_spline_volume::*;
    }
    pub mod b_spline_volume_n_lib {
        pub use ::solidcore_geometry4::surface::b_spline_volume_n_lib::*;
        pub use ::solidcore_geometry8::surface::b_spline_volume_n_lib::*;
        pub use ::solidcore_geometry9::surface::b_spline_volume_n_lib::*;
    }
    pub mod ball_patch {
        pub use ::solidcore_geometry4::surface::ball_patch::*;
        pub use ::solidcore_geometry5::surface::ball_patch::*;
        pub use ::solidcore_geometry8::surface::ball_patch::*;
        pub use ::solidcore_geometry9::surface::ball_patch::*;
    }
    pub mod bend_volume {
        pub use ::solidcore_geom::surface::bend_volume::*;
        pub use ::solidcore_geometry4::surface::bend_volume::*;
        pub use ::solidcore_geometry5::surface::bend_volume::*;
        pub use ::solidcore_geometry9::surface::bend_volume::*;
    }
    pub mod bspline_coincide {
        pub use ::solidcore_geometry1::surface::bspline_coincide::*;
        pub use ::solidcore_geometry2::surface::bspline_coincide::*;
        pub use ::solidcore_geometry4::surface::bspline_coincide::*;
        pub use ::solidcore_geometry6::surface::bspline_coincide::*;
        pub mod extrusion {
            pub use ::solidcore_geometry4::surface::bspline_coincide::extrusion::*;
            pub use ::solidcore_geometry6::surface::bspline_coincide::extrusion::*;
        }
    }
    pub mod cone {
        pub use ::solidcore_geometry4::surface::cone::*;
        pub use ::solidcore_geometry5::surface::cone::*;
        pub use ::solidcore_geometry6::surface::cone::*;
        pub use ::solidcore_geometry7::surface::cone::*;
        pub use ::solidcore_geometry8::surface::cone::*;
        pub use ::solidcore_geometry9::surface::cone::*;
        pub use ::solidcore_geometry10::surface::cone::*;
        pub mod continued {
            pub use ::solidcore_geometry5::surface::cone::continued::*;
            pub use ::solidcore_geometry10::surface::cone::continued::*;
        }
        pub mod p1 {
            pub use ::solidcore_geometry4::surface::cone::p1::*;
            pub use ::solidcore_geometry6::surface::cone::p1::*;
            pub use ::solidcore_geometry8::surface::cone::p1::*;
            pub use ::solidcore_geometry9::surface::cone::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry5::surface::cone::p2::*;
            pub use ::solidcore_geometry6::surface::cone::p2::*;
            pub use ::solidcore_geometry7::surface::cone::p2::*;
            pub use ::solidcore_geometry8::surface::cone::p2::*;
            pub use ::solidcore_geometry9::surface::cone::p2::*;
            pub use ::solidcore_geometry10::surface::cone::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry4::surface::cone::p3::*;
            pub use ::solidcore_geometry5::surface::cone::p3::*;
            pub use ::solidcore_geometry6::surface::cone::p3::*;
            pub use ::solidcore_geometry7::surface::cone::p3::*;
            pub use ::solidcore_geometry9::surface::cone::p3::*;
            pub use ::solidcore_geometry10::surface::cone::p3::*;
        }
        pub mod ray {
            pub use ::solidcore_geometry5::surface::cone::ray::*;
            pub use ::solidcore_geometry9::surface::cone::ray::*;
        }
    }
    pub mod continued {
        pub use ::solidcore_geometry5::surface::continued::*;
        pub use ::solidcore_geometry10::surface::continued::*;
    }
    pub mod curve_bounded_surface {
        pub use ::solidcore_geometry4::surface::curve_bounded_surface::*;
        pub use ::solidcore_geometry6::surface::curve_bounded_surface::*;
        pub use ::solidcore_geometry8::surface::curve_bounded_surface::*;
        pub use ::solidcore_geometry9::surface::curve_bounded_surface::*;
    }
    pub mod distance_bound {
        pub use ::solidcore_geometry4::surface::distance_bound::*;
        pub use ::solidcore_geometry5::surface::distance_bound::*;
        pub use ::solidcore_geometry8::surface::distance_bound::*;
        pub use ::solidcore_geometry9::surface::distance_bound::*;
    }
    pub mod extend {
        pub use ::solidcore_base::surface::extend::*;
        pub use ::solidcore_geometry3::surface::extend::*;
        pub use ::solidcore_geometry4::surface::extend::*;
        pub use ::solidcore_geometry5::surface::extend::*;
        pub use ::solidcore_geometry6::surface::extend::*;
        pub use ::solidcore_geometry7::surface::extend::*;
        pub use ::solidcore_geometry8::surface::extend::*;
        pub use ::solidcore_geometry9::surface::extend::*;
        pub use ::solidcore_geometry10::surface::extend::*;
        pub mod analytic {
            pub use ::solidcore_geometry5::surface::extend::analytic::*;
            pub use ::solidcore_geometry7::surface::extend::analytic::*;
            pub use ::solidcore_geometry10::surface::extend::analytic::*;
        }
        pub mod ball {
            pub use ::solidcore_geometry5::surface::extend::ball::*;
            pub use ::solidcore_geometry10::surface::extend::ball::*;
        }
        pub mod blend {
            pub use ::solidcore_geometry5::surface::extend::blend::*;
            pub use ::solidcore_geometry7::surface::extend::blend::*;
            pub use ::solidcore_geometry10::surface::extend::blend::*;
        }
        pub mod measure {
            pub use ::solidcore_geometry3::surface::extend::measure::*;
            pub use ::solidcore_geometry4::surface::extend::measure::*;
        }
        pub mod sides {
            pub use ::solidcore_geometry5::surface::extend::sides::*;
            pub use ::solidcore_geometry7::surface::extend::sides::*;
            pub use ::solidcore_geometry10::surface::extend::sides::*;
        }
    }
    pub mod face_pair {
        pub use ::solidcore_geometry3::surface::face_pair::*;
        pub use ::solidcore_geometry4::surface::face_pair::*;
        pub use ::solidcore_geometry6::surface::face_pair::*;
    }
    pub mod face_pair_cylinder {
        pub use ::solidcore_geometry3::surface::face_pair_cylinder::*;
        pub use ::solidcore_geometry7::surface::face_pair_cylinder::*;
    }
    pub mod face_surface {
        pub use ::solidcore_geometry5::surface::face_surface::*;
        pub use ::solidcore_geometry7::surface::face_surface::*;
        pub use ::solidcore_geometry10::surface::face_surface::*;
    }
    pub mod from_parameters {
        pub use ::solidcore_geometry5::surface::from_parameters::*;
        pub use ::solidcore_geometry7::surface::from_parameters::*;
        pub use ::solidcore_geometry10::surface::from_parameters::*;
    }
    pub mod implicit {
        pub use ::solidcore_geometry2::surface::implicit::*;
        pub use ::solidcore_geometry3::surface::implicit::*;
        pub use ::solidcore_geometry6::surface::implicit::*;
        pub use ::solidcore_geometry8::surface::implicit::*;
        pub use ::solidcore_geometry9::surface::implicit::*;
        pub use ::solidcore_geometry10::surface::implicit::*;
    }
    pub mod mid_joint {
        pub use ::solidcore_geometry5::surface::mid_joint::*;
        pub use ::solidcore_geometry7::surface::mid_joint::*;
    }
    pub mod normal_cone {
        pub use ::solidcore_geometry5::surface::normal_cone::*;
        pub use ::solidcore_geometry7::surface::normal_cone::*;
        pub use ::solidcore_geometry10::surface::normal_cone::*;
        use crate::methods::*;
    }
    pub mod offset_definition {
        pub use ::solidcore_geometry4::surface::offset_definition::*;
        pub use ::solidcore_geometry6::surface::offset_definition::*;
        pub use ::solidcore_geometry8::surface::offset_definition::*;
        pub use ::solidcore_geometry9::surface::offset_definition::*;
    }
    pub mod offset_surface {
        pub use ::solidcore_geometry4::surface::offset_surface::*;
        pub use ::solidcore_geometry6::surface::offset_surface::*;
        pub use ::solidcore_geometry8::surface::offset_surface::*;
        pub use ::solidcore_geometry9::surface::offset_surface::*;
        pub use ::solidcore_geometry10::surface::offset_surface::*;
        pub use ::solidcore_brep5::surface::offset_surface::*;
    }
    pub mod offset_wall {
        pub use ::solidcore_geometry5::surface::offset_wall::*;
        pub use ::solidcore_geometry7::surface::offset_wall::*;
        pub use ::solidcore_geometry10::surface::offset_wall::*;
    }
    pub mod plane {
        pub use ::solidcore_geometry4::surface::plane::*;
        pub use ::solidcore_geometry5::surface::plane::*;
        pub use ::solidcore_geometry6::surface::plane::*;
        pub use ::solidcore_geometry7::surface::plane::*;
        pub use ::solidcore_geometry8::surface::plane::*;
        pub use ::solidcore_geometry9::surface::plane::*;
        pub use ::solidcore_geometry10::surface::plane::*;
        pub use ::solidcore_intersect::surface::plane::*;
        pub mod p1 {
            pub use ::solidcore_geometry4::surface::plane::p1::*;
            pub use ::solidcore_geometry5::surface::plane::p1::*;
            pub use ::solidcore_geometry6::surface::plane::p1::*;
            pub use ::solidcore_geometry8::surface::plane::p1::*;
            pub use ::solidcore_geometry9::surface::plane::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry4::surface::plane::p2::*;
            pub use ::solidcore_geometry5::surface::plane::p2::*;
            pub use ::solidcore_geometry6::surface::plane::p2::*;
            pub use ::solidcore_geometry8::surface::plane::p2::*;
            pub use ::solidcore_geometry9::surface::plane::p2::*;
            pub use ::solidcore_intersect::surface::plane::p2::*;
        }
        pub mod spline_section {
            pub use ::solidcore_geometry5::surface::plane::spline_section::*;
            pub use ::solidcore_geometry7::surface::plane::spline_section::*;
            pub use ::solidcore_geometry10::surface::plane::spline_section::*;
        }
    }
    pub mod procedural_blend {
        pub use ::solidcore_base::surface::procedural_blend::*;
        pub use ::solidcore_geometry1::surface::procedural_blend::*;
        pub use ::solidcore_geometry2::surface::procedural_blend::*;
        pub use ::solidcore_geometry4::surface::procedural_blend::*;
        pub use ::solidcore_geometry5::surface::procedural_blend::*;
        pub use ::solidcore_geometry6::surface::procedural_blend::*;
        pub use ::solidcore_geometry7::surface::procedural_blend::*;
        pub use ::solidcore_geometry8::surface::procedural_blend::*;
        pub use ::solidcore_geometry9::surface::procedural_blend::*;
        pub use ::solidcore_geometry10::surface::procedural_blend::*;
        pub use ::solidcore_brep1::surface::procedural_blend::*;
        pub use ::solidcore_brep4::surface::procedural_blend::*;
        pub use ::solidcore_brep6::surface::procedural_blend::*;
        pub use ::solidcore_brep7::surface::procedural_blend::*;
        pub mod bead {
            pub use ::solidcore_base::surface::procedural_blend::bead::*;
            pub use ::solidcore_geometry2::surface::procedural_blend::bead::*;
        }
        pub mod convert {
            pub use ::solidcore_geometry5::surface::procedural_blend::convert::*;
            pub use ::solidcore_geometry7::surface::procedural_blend::convert::*;
            pub use ::solidcore_geometry10::surface::procedural_blend::convert::*;
            pub use ::solidcore_brep6::surface::procedural_blend::convert::*;
        }
        pub mod corner {
            pub use ::solidcore_geometry4::surface::procedural_blend::corner::*;
            pub use ::solidcore_geometry6::surface::procedural_blend::corner::*;
            pub use ::solidcore_geometry8::surface::procedural_blend::corner::*;
            pub use ::solidcore_geometry9::surface::procedural_blend::corner::*;
            pub use ::solidcore_geometry10::surface::procedural_blend::corner::*;
            pub use ::solidcore_brep1::surface::procedural_blend::corner::*;
        }
        pub mod exact {
            pub use ::solidcore_geometry4::surface::procedural_blend::exact::*;
            pub use ::solidcore_geometry6::surface::procedural_blend::exact::*;
            pub use ::solidcore_geometry8::surface::procedural_blend::exact::*;
            pub use ::solidcore_geometry9::surface::procedural_blend::exact::*;
        }
        pub mod offset {
            pub use ::solidcore_geometry5::surface::procedural_blend::offset::*;
            pub use ::solidcore_geometry7::surface::procedural_blend::offset::*;
            pub use ::solidcore_geometry10::surface::procedural_blend::offset::*;
            pub use ::solidcore_brep7::surface::procedural_blend::offset::*;
        }
    }
    pub mod procedural_sweep {
        pub use ::solidcore_geometry1::surface::procedural_sweep::*;
        pub use ::solidcore_geometry3::surface::procedural_sweep::*;
        pub use ::solidcore_geometry4::surface::procedural_sweep::*;
        pub use ::solidcore_geometry5::surface::procedural_sweep::*;
        pub use ::solidcore_geometry6::surface::procedural_sweep::*;
        pub use ::solidcore_geometry7::surface::procedural_sweep::*;
        pub use ::solidcore_geometry10::surface::procedural_sweep::*;
        pub mod cylinder_section {
            pub use ::solidcore_geometry5::surface::procedural_sweep::cylinder_section::*;
            pub use ::solidcore_geometry7::surface::procedural_sweep::cylinder_section::*;
            pub use ::solidcore_geometry10::surface::procedural_sweep::cylinder_section::*;
        }
        pub mod meridian_separator {
            pub use ::solidcore_geometry5::surface::procedural_sweep::meridian_separator::*;
            pub use ::solidcore_geometry7::surface::procedural_sweep::meridian_separator::*;
        }
        pub mod record {
            pub use ::solidcore_geometry5::surface::procedural_sweep::record::*;
            pub use ::solidcore_geometry10::surface::procedural_sweep::record::*;
        }
        pub mod refined_net {
            pub use ::solidcore_geometry3::surface::procedural_sweep::refined_net::*;
            pub use ::solidcore_geometry4::surface::procedural_sweep::refined_net::*;
            pub use ::solidcore_geometry6::surface::procedural_sweep::refined_net::*;
        }
        pub mod section_order {
            pub use ::solidcore_geometry1::surface::procedural_sweep::section_order::*;
            pub use ::solidcore_geometry5::surface::procedural_sweep::section_order::*;
            pub use ::solidcore_geometry7::surface::procedural_sweep::section_order::*;
        }
    }
    pub mod reach {
        pub use ::solidcore_geometry5::surface::reach::*;
        pub use ::solidcore_geometry7::surface::reach::*;
        pub use ::solidcore_geometry10::surface::reach::*;
    }
    pub mod recognise {
        pub use ::solidcore_geometry5::surface::recognise::*;
        pub use ::solidcore_geometry7::surface::recognise::*;
        pub use ::solidcore_geometry9::surface::recognise::*;
        pub use ::solidcore_geometry10::surface::recognise::*;
    }
    pub mod relief_field {
        pub use ::solidcore_geometry4::surface::relief_field::*;
        pub use ::solidcore_geometry7::surface::relief_field::*;
    }
    pub mod side {
        pub use ::solidcore_geometry3::surface::side::*;
        pub use ::solidcore_geometry4::surface::side::*;
        pub use ::solidcore_geometry6::surface::side::*;
        pub use ::solidcore_geometry9::surface::side::*;
    }
    pub mod sphere {
        pub use ::solidcore_geometry4::surface::sphere::*;
        pub use ::solidcore_geometry6::surface::sphere::*;
        pub use ::solidcore_geometry8::surface::sphere::*;
        pub use ::solidcore_geometry9::surface::sphere::*;
        pub use ::solidcore_intersect::surface::sphere::*;
    }
    pub mod spline_seam {
        pub use ::solidcore_geometry4::surface::spline_seam::*;
        pub use ::solidcore_geometry10::surface::spline_seam::*;
    }
    pub mod srf_in_volume {
        pub use ::solidcore_geometry4::surface::srf_in_volume::*;
        pub use ::solidcore_geometry5::surface::srf_in_volume::*;
        pub use ::solidcore_geometry6::surface::srf_in_volume::*;
        pub use ::solidcore_geometry8::surface::srf_in_volume::*;
        pub use ::solidcore_geometry9::surface::srf_in_volume::*;
        pub use ::solidcore_geometry10::surface::srf_in_volume::*;
    }
    pub mod step_window {
        pub use ::solidcore_geometry5::surface::step_window::*;
        pub use ::solidcore_geometry7::surface::step_window::*;
        pub use ::solidcore_geometry8::surface::step_window::*;
        pub use ::solidcore_geometry9::surface::step_window::*;
        pub use ::solidcore_geometry10::surface::step_window::*;
    }
    pub mod surf_of_extrusion {
        pub use ::solidcore_geometry4::surface::surf_of_extrusion::*;
        pub use ::solidcore_geometry5::surface::surf_of_extrusion::*;
        pub use ::solidcore_geometry6::surface::surf_of_extrusion::*;
        pub use ::solidcore_geometry7::surface::surf_of_extrusion::*;
        pub use ::solidcore_geometry8::surface::surf_of_extrusion::*;
        pub use ::solidcore_geometry9::surface::surf_of_extrusion::*;
        pub use ::solidcore_geometry10::surface::surf_of_extrusion::*;
        pub use ::solidcore_intersect::surface::surf_of_extrusion::*;
        pub mod p1 {
            pub use ::solidcore_geometry4::surface::surf_of_extrusion::p1::*;
            pub use ::solidcore_geometry6::surface::surf_of_extrusion::p1::*;
            pub use ::solidcore_geometry8::surface::surf_of_extrusion::p1::*;
            pub use ::solidcore_geometry9::surface::surf_of_extrusion::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry4::surface::surf_of_extrusion::p2::*;
            pub use ::solidcore_geometry6::surface::surf_of_extrusion::p2::*;
            pub use ::solidcore_geometry9::surface::surf_of_extrusion::p2::*;
            pub use ::solidcore_geometry10::surface::surf_of_extrusion::p2::*;
            pub use ::solidcore_intersect::surface::surf_of_extrusion::p2::*;
        }
        pub mod plane_patch {
            pub use ::solidcore_geometry5::surface::surf_of_extrusion::plane_patch::*;
            pub use ::solidcore_geometry7::surface::surf_of_extrusion::plane_patch::*;
            pub use ::solidcore_geometry10::surface::surf_of_extrusion::plane_patch::*;
        }
    }
    pub mod surf_of_revolution {
        pub use ::solidcore_geometry4::surface::surf_of_revolution::*;
        pub use ::solidcore_geometry5::surface::surf_of_revolution::*;
        pub use ::solidcore_geometry6::surface::surf_of_revolution::*;
        pub use ::solidcore_geometry7::surface::surf_of_revolution::*;
        pub use ::solidcore_geometry8::surface::surf_of_revolution::*;
        pub use ::solidcore_geometry9::surface::surf_of_revolution::*;
        pub use ::solidcore_geometry10::surface::surf_of_revolution::*;
        pub use ::solidcore_intersect::surface::surf_of_revolution::*;
        pub mod p1 {
            pub use ::solidcore_geometry4::surface::surf_of_revolution::p1::*;
            pub use ::solidcore_geometry6::surface::surf_of_revolution::p1::*;
            pub use ::solidcore_geometry8::surface::surf_of_revolution::p1::*;
            pub use ::solidcore_geometry9::surface::surf_of_revolution::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry5::surface::surf_of_revolution::p2::*;
            pub use ::solidcore_geometry6::surface::surf_of_revolution::p2::*;
            pub use ::solidcore_geometry9::surface::surf_of_revolution::p2::*;
            pub use ::solidcore_geometry10::surface::surf_of_revolution::p2::*;
            pub use ::solidcore_intersect::surface::surf_of_revolution::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry4::surface::surf_of_revolution::p3::*;
            pub use ::solidcore_geometry6::surface::surf_of_revolution::p3::*;
            pub use ::solidcore_geometry7::surface::surf_of_revolution::p3::*;
            pub use ::solidcore_geometry8::surface::surf_of_revolution::p3::*;
            pub use ::solidcore_geometry9::surface::surf_of_revolution::p3::*;
        }
    }
    pub mod surface {
        pub use ::solidcore_base::surface::surface::*;
        pub use ::solidcore_geom::surface::surface::*;
        pub use ::solidcore_geometry2::surface::surface::*;
        pub use ::solidcore_geometry3::surface::surface::*;
        pub use ::solidcore_geometry4::surface::surface::*;
        pub use ::solidcore_geometry5::surface::surface::*;
        pub use ::solidcore_geometry6::surface::surface::*;
        pub use ::solidcore_geometry7::surface::surface::*;
        pub use ::solidcore_geometry8::surface::surface::*;
        pub use ::solidcore_geometry9::surface::surface::*;
        pub use ::solidcore_geometry10::surface::surface::*;
        pub use ::solidcore_intersect::surface::surface::*;
        pub use ::solidcore_brep2::surface::surface::*;
        pub use ::solidcore_brep3::surface::surface::*;
        pub use ::solidcore_brep4::surface::surface::*;
        pub use ::solidcore_brep7::surface::surface::*;
        pub mod approximate {
            pub use ::solidcore_geometry3::surface::surface::approximate::*;
            pub use ::solidcore_geometry5::surface::surface::approximate::*;
            pub use ::solidcore_geometry6::surface::surface::approximate::*;
            pub use ::solidcore_geometry9::surface::surface::approximate::*;
        }
        pub mod assert_valid {
            pub use ::solidcore_geometry2::surface::surface::assert_valid::*;
            pub use ::solidcore_geometry5::surface::surface::assert_valid::*;
            pub use ::solidcore_geometry7::surface::surface::assert_valid::*;
            pub use ::solidcore_geometry10::surface::surface::assert_valid::*;
            pub use ::solidcore_intersect::surface::surface::assert_valid::*;
            pub use ::solidcore_brep2::surface::surface::assert_valid::*;
            pub mod wrapped {
                pub use ::solidcore_geometry2::surface::surface::assert_valid::wrapped::*;
                pub use ::solidcore_intersect::surface::surface::assert_valid::wrapped::*;
                pub use ::solidcore_brep2::surface::surface::assert_valid::wrapped::*;
            }
        }
        pub mod certified_line {
            pub use ::solidcore_base::surface::surface::certified_line::*;
            pub use ::solidcore_geometry2::surface::surface::certified_line::*;
            pub use ::solidcore_geometry6::surface::surface::certified_line::*;
            pub use ::solidcore_geometry8::surface::surface::certified_line::*;
        }
        pub mod exact_pieces {
            pub use ::solidcore_geometry4::surface::surface::exact_pieces::*;
            pub use ::solidcore_geometry5::surface::surface::exact_pieces::*;
            pub use ::solidcore_geometry6::surface::surface::exact_pieces::*;
            pub use ::solidcore_geometry7::surface::surface::exact_pieces::*;
            pub use ::solidcore_geometry8::surface::surface::exact_pieces::*;
            pub use ::solidcore_geometry9::surface::surface::exact_pieces::*;
            pub use ::solidcore_geometry10::surface::surface::exact_pieces::*;
        }
        pub mod fold_certificate {
            pub use ::solidcore_geometry4::surface::surface::fold_certificate::*;
            pub use ::solidcore_geometry5::surface::surface::fold_certificate::*;
            pub use ::solidcore_geometry6::surface::surface::fold_certificate::*;
            pub use ::solidcore_geometry7::surface::surface::fold_certificate::*;
            pub mod analytic {
                pub use ::solidcore_geometry5::surface::surface::fold_certificate::analytic::*;
                pub use ::solidcore_geometry7::surface::surface::fold_certificate::analytic::*;
            }
        }
        pub mod p1 {
            pub use ::solidcore_geom::surface::surface::p1::*;
            pub use ::solidcore_geometry4::surface::surface::p1::*;
            pub use ::solidcore_geometry6::surface::surface::p1::*;
            pub use ::solidcore_geometry7::surface::surface::p1::*;
            pub use ::solidcore_geometry8::surface::surface::p1::*;
            pub use ::solidcore_geometry9::surface::surface::p1::*;
            pub use ::solidcore_geometry10::surface::surface::p1::*;
            pub use ::solidcore_brep7::surface::surface::p1::*;
        }
        pub mod p10 {
            pub use ::solidcore_geometry4::surface::surface::p10::*;
            pub use ::solidcore_geometry6::surface::surface::p10::*;
            pub use ::solidcore_geometry8::surface::surface::p10::*;
        }
        pub mod p11 {
            pub use ::solidcore_geometry4::surface::surface::p11::*;
            pub use ::solidcore_geometry6::surface::surface::p11::*;
            pub use ::solidcore_geometry9::surface::surface::p11::*;
        }
        pub mod p2 {
            pub use ::solidcore_base::surface::surface::p2::*;
            pub use ::solidcore_geometry3::surface::surface::p2::*;
            pub use ::solidcore_geometry4::surface::surface::p2::*;
            pub use ::solidcore_geometry6::surface::surface::p2::*;
            pub use ::solidcore_geometry8::surface::surface::p2::*;
            pub use ::solidcore_geometry9::surface::surface::p2::*;
            pub use ::solidcore_geometry10::surface::surface::p2::*;
            pub use ::solidcore_intersect::surface::surface::p2::*;
            pub use ::solidcore_brep3::surface::surface::p2::*;
            pub use ::solidcore_brep4::surface::surface::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry4::surface::surface::p3::*;
            pub use ::solidcore_geometry6::surface::surface::p3::*;
            pub use ::solidcore_geometry7::surface::surface::p3::*;
            pub use ::solidcore_geometry8::surface::surface::p3::*;
            pub use ::solidcore_geometry9::surface::surface::p3::*;
            pub use ::solidcore_geometry10::surface::surface::p3::*;
        }
        pub mod p4 {
            pub use ::solidcore_geometry4::surface::surface::p4::*;
            pub use ::solidcore_geometry6::surface::surface::p4::*;
            pub use ::solidcore_geometry8::surface::surface::p4::*;
            pub use ::solidcore_geometry9::surface::surface::p4::*;
        }
        pub mod p5 {
            pub use ::solidcore_geometry4::surface::surface::p5::*;
            pub use ::solidcore_geometry6::surface::surface::p5::*;
            pub use ::solidcore_geometry7::surface::surface::p5::*;
            pub use ::solidcore_geometry8::surface::surface::p5::*;
            pub use ::solidcore_geometry9::surface::surface::p5::*;
            pub use ::solidcore_geometry10::surface::surface::p5::*;
        }
        pub mod p6 {
            pub use ::solidcore_geometry4::surface::surface::p6::*;
            pub use ::solidcore_geometry5::surface::surface::p6::*;
            pub use ::solidcore_geometry6::surface::surface::p6::*;
            pub use ::solidcore_geometry7::surface::surface::p6::*;
            pub use ::solidcore_geometry8::surface::surface::p6::*;
            pub use ::solidcore_geometry9::surface::surface::p6::*;
        }
        pub mod p7 {
            pub use ::solidcore_geometry4::surface::surface::p7::*;
            pub use ::solidcore_geometry6::surface::surface::p7::*;
            pub use ::solidcore_geometry8::surface::surface::p7::*;
            pub use ::solidcore_geometry9::surface::surface::p7::*;
            pub use ::solidcore_intersect::surface::surface::p7::*;
        }
        pub mod p8 {
            pub use ::solidcore_geometry4::surface::surface::p8::*;
            pub use ::solidcore_geometry5::surface::surface::p8::*;
            pub use ::solidcore_geometry6::surface::surface::p8::*;
            pub use ::solidcore_geometry8::surface::surface::p8::*;
            pub use ::solidcore_geometry9::surface::surface::p8::*;
        }
        pub mod p9 {
            pub use ::solidcore_geometry4::surface::surface::p9::*;
            pub use ::solidcore_geometry6::surface::surface::p9::*;
            pub use ::solidcore_geometry7::surface::surface::p9::*;
            pub use ::solidcore_geometry8::surface::surface::p9::*;
            pub use ::solidcore_geometry9::surface::surface::p9::*;
        }
        pub mod trim_row_gap {
            pub use ::solidcore_geometry4::surface::surface::trim_row_gap::*;
            pub use ::solidcore_geometry6::surface::surface::trim_row_gap::*;
        }
    }
    pub mod surface_cache {
        pub use ::solidcore_geometry4::surface::surface_cache::*;
        pub use ::solidcore_geometry5::surface::surface_cache::*;
        pub use ::solidcore_geometry6::surface::surface_cache::*;
        pub use ::solidcore_geometry8::surface::surface_cache::*;
        pub use ::solidcore_geometry9::surface::surface_cache::*;
        pub use ::solidcore_geometry10::surface::surface_cache::*;
        pub mod face_context {
            pub use ::solidcore_geometry6::surface::surface_cache::face_context::*;
            pub use ::solidcore_geometry10::surface::surface_cache::face_context::*;
        }
        pub mod p1 {
            pub use ::solidcore_geometry4::surface::surface_cache::p1::*;
            pub use ::solidcore_geometry5::surface::surface_cache::p1::*;
            pub use ::solidcore_geometry6::surface::surface_cache::p1::*;
            pub use ::solidcore_geometry8::surface::surface_cache::p1::*;
            pub use ::solidcore_geometry9::surface::surface_cache::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry4::surface::surface_cache::p2::*;
            pub use ::solidcore_geometry6::surface::surface_cache::p2::*;
            pub use ::solidcore_geometry8::surface::surface_cache::p2::*;
            pub use ::solidcore_geometry9::surface::surface_cache::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry4::surface::surface_cache::p3::*;
            pub use ::solidcore_geometry6::surface::surface_cache::p3::*;
            pub use ::solidcore_geometry8::surface::surface_cache::p3::*;
            pub use ::solidcore_geometry9::surface::surface_cache::p3::*;
        }
    }
    pub mod surface_point_solve {
        pub use ::solidcore_geometry2::surface::surface_point_solve::*;
        pub use ::solidcore_geometry4::surface::surface_point_solve::*;
        pub use ::solidcore_geometry6::surface::surface_point_solve::*;
        pub use ::solidcore_geometry7::surface::surface_point_solve::*;
        pub use ::solidcore_geometry8::surface::surface_point_solve::*;
        pub use ::solidcore_geometry9::surface::surface_point_solve::*;
        pub mod p1 {
            pub use ::solidcore_geometry2::surface::surface_point_solve::p1::*;
            pub use ::solidcore_geometry4::surface::surface_point_solve::p1::*;
            pub use ::solidcore_geometry6::surface::surface_point_solve::p1::*;
            pub use ::solidcore_geometry7::surface::surface_point_solve::p1::*;
            pub use ::solidcore_geometry8::surface::surface_point_solve::p1::*;
            pub use ::solidcore_geometry9::surface::surface_point_solve::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry4::surface::surface_point_solve::p2::*;
            pub use ::solidcore_geometry6::surface::surface_point_solve::p2::*;
            pub use ::solidcore_geometry7::surface::surface_point_solve::p2::*;
            pub use ::solidcore_geometry8::surface::surface_point_solve::p2::*;
            pub use ::solidcore_geometry9::surface::surface_point_solve::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_geometry4::surface::surface_point_solve::p3::*;
            pub use ::solidcore_geometry8::surface::surface_point_solve::p3::*;
            pub use ::solidcore_geometry9::surface::surface_point_solve::p3::*;
        }
    }
    pub mod torus {
        pub use ::solidcore_geometry4::surface::torus::*;
        pub use ::solidcore_geometry6::surface::torus::*;
        pub use ::solidcore_geometry8::surface::torus::*;
        pub use ::solidcore_geometry9::surface::torus::*;
    }
    pub mod trim_srf_cache {
        pub use ::solidcore_geometry4::surface::trim_srf_cache::*;
        pub use ::solidcore_geometry6::surface::trim_srf_cache::*;
        pub use ::solidcore_geometry8::surface::trim_srf_cache::*;
        pub use ::solidcore_geometry9::surface::trim_srf_cache::*;
    }
    pub mod twist_volume {
        pub use ::solidcore_geom::surface::twist_volume::*;
        pub use ::solidcore_geometry4::surface::twist_volume::*;
        pub use ::solidcore_geometry5::surface::twist_volume::*;
        pub use ::solidcore_geometry9::surface::twist_volume::*;
    }
    pub mod unbend_volume {
        pub use ::solidcore_geom::surface::unbend_volume::*;
        pub use ::solidcore_geometry4::surface::unbend_volume::*;
        pub use ::solidcore_geometry5::surface::unbend_volume::*;
        pub use ::solidcore_geometry9::surface::unbend_volume::*;
    }
    pub mod volume {
        pub use ::solidcore_geom::surface::volume::*;
        pub use ::solidcore_geometry4::surface::volume::*;
        pub use ::solidcore_geometry5::surface::volume::*;
        pub use ::solidcore_geometry6::surface::volume::*;
        pub use ::solidcore_geometry8::surface::volume::*;
        pub use ::solidcore_geometry9::surface::volume::*;
        pub mod p1 {
            pub use ::solidcore_geom::surface::volume::p1::*;
            pub use ::solidcore_geometry4::surface::volume::p1::*;
            pub use ::solidcore_geometry5::surface::volume::p1::*;
            pub use ::solidcore_geometry6::surface::volume::p1::*;
            pub use ::solidcore_geometry8::surface::volume::p1::*;
            pub use ::solidcore_geometry9::surface::volume::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_geometry4::surface::volume::p2::*;
            pub use ::solidcore_geometry5::surface::volume::p2::*;
            pub use ::solidcore_geometry8::surface::volume::p2::*;
            pub use ::solidcore_geometry9::surface::volume::p2::*;
        }
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod sweep;
#[cfg(not(any(test, feature = "test-support")))]
pub mod sweep {
    pub use ::solidcore_geometry4::sweep::*;
    pub use ::solidcore_geometry5::sweep::*;
    pub use ::solidcore_geometry6::sweep::*;
    pub use ::solidcore_geometry7::sweep::*;
    pub use ::solidcore_geometry10::sweep::*;
    pub use ::solidcore_brep2::sweep::*;
    pub use ::solidcore_brep3::sweep::*;
    pub use ::solidcore_brep4::sweep::*;
    pub use ::solidcore_brep5::sweep::*;
    pub use ::solidcore_brep7::sweep::*;
    pub mod rotational_sweep_geometry {
        pub use ::solidcore_brep3::sweep::rotational_sweep_geometry::*;
        pub use ::solidcore_brep4::sweep::rotational_sweep_geometry::*;
    }
    pub mod section_blend {
        pub use ::solidcore_geometry4::sweep::section_blend::*;
        pub use ::solidcore_geometry5::sweep::section_blend::*;
        pub use ::solidcore_geometry6::sweep::section_blend::*;
        pub use ::solidcore_geometry7::sweep::section_blend::*;
        pub use ::solidcore_geometry10::sweep::section_blend::*;
    }
    pub mod topology_sweep {
        pub use ::solidcore_brep4::sweep::topology_sweep::*;
        pub use ::solidcore_brep5::sweep::topology_sweep::*;
        pub use ::solidcore_brep7::sweep::topology_sweep::*;
        pub mod access {
            pub use ::solidcore_brep4::sweep::topology_sweep::access::*;
            pub use ::solidcore_brep7::sweep::topology_sweep::access::*;
        }
        pub mod engine {
            pub use ::solidcore_brep5::sweep::topology_sweep::engine::*;
            pub use ::solidcore_brep7::sweep::topology_sweep::engine::*;
        }
        pub mod store {
            pub use ::solidcore_brep5::sweep::topology_sweep::store::*;
            pub use ::solidcore_brep7::sweep::topology_sweep::store::*;
            pub mod classification {
                pub use ::solidcore_brep5::sweep::topology_sweep::store::classification::*;
                pub use ::solidcore_brep7::sweep::topology_sweep::store::classification::*;
            }
            pub mod merge {
                pub use ::solidcore_brep5::sweep::topology_sweep::store::merge::*;
                pub use ::solidcore_brep7::sweep::topology_sweep::store::merge::*;
            }
        }
    }
}

pub use beside::{count_apart, work_out_beside, works_alone, Beside};
pub use error::EntityRef;
pub use error::Result;
pub use error::SolidError;
pub use heal::face_props::Tri;
pub use kernel::Caches;
pub use kernel::CancelToken;
pub use kernel::Kernel;
pub use kernel::KernelOptions;
pub use kernel::Rng;
pub use kernel::Tolerances;
pub use math::Point2;
pub use math::Point3;
pub use math::Transform;
pub use math::Vec2;
pub use math::Vec3;
pub use topology::Brep;
pub use topology::BrepId;
pub use topology::EdgeId;
pub use topology::FaceId;
pub use topology::LoopId;
pub use topology::ShellId;
pub use topology::VertexId;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_base::methods::*;
    pub use ::solidcore_geom::methods::*;
    pub use ::solidcore_geometry1::methods::*;
    pub use ::solidcore_geometry2::methods::*;
    pub use ::solidcore_geometry3::methods::*;
    pub use ::solidcore_geometry4::methods::*;
    pub use ::solidcore_geometry5::methods::*;
    pub use ::solidcore_geometry6::methods::*;
    pub use ::solidcore_geometry7::methods::*;
    pub use ::solidcore_geometry8::methods::*;
    pub use ::solidcore_geometry9::methods::*;
    pub use ::solidcore_geometry10::methods::*;
    pub use ::solidcore_intersect::methods::*;
    pub use ::solidcore_brep1::methods::*;
    pub use ::solidcore_brep2::methods::*;
    pub use ::solidcore_brep3::methods::*;
    pub use ::solidcore_brep4::methods::*;
    pub use ::solidcore_brep5::methods::*;
    pub use ::solidcore_brep6::methods::*;
    pub use ::solidcore_brep7::methods::*;
    pub use ::solidcore_brep8::methods::*;
}
