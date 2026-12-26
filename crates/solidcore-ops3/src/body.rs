// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `body` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops1::body::*;
pub(crate) use ::solidcore_ops2::body::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Mutex, MutexGuard, PoisonError, TryLockError};

use solidcore::kernel::Kernel;

use solidcore::geom::attribute::{AttributeStore, ObjectKey};
use solidcore::geom::certified::Verdict;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::object::ObjectRef;
use solidcore::mass::integrator::properties::{brep_volume, no_unsure_region, PropertyAttributes};
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::primitive::api_primitives as primitives;
use solidcore::query::api_queries::brep_is_closed_touching_solids;
use solidcore::query::brep::KeptFaceCaches;
use solidcore::topology::brep::mirror::transform_matrix;
use solidcore::topology::brep::p2::{create_missing_uv_trim_curves, is_manifold_solid};
use solidcore::topology::brep::p3::{brep_copy, brep_copy_mapped};
use solidcore::topology::brep::primitive_outward::{is_outward_primitive, Template};
use solidcore::topology::brep::sheet::turn_over_sheet;
use solidcore::topology::brep::validation::{check_brep, BrepCheck, CheckLevel};
use solidcore::topology::brep::{is_outward_solid, valid_and_outward_failure, SolidTest};
use solidcore::topology::brep_cache::{make_brep_cache, BrepCache, CacheObject, CacheSource};
use solidcore::topology::edgeuse::p1 as edgeuse_p1;
use solidcore::topology::face::p2 as face_p2;
use solidcore::topology::face::p4::upward_loopuses;
use solidcore::topology::{loopuse, vertexuse};
use solidcore::topology::{FaceId, NamingScheme};
use solidcore::{Brep, EntityRef, SolidError, Vec3};

/// The faces a record's open shells use backward, which a body built from its data turns over
/// ([`Body::turn_over_listed`]).
pub(crate) use solidcore_convert::brep::backward_sheet_faces;
use solidcore_convert::brep::{
    to_kernel_unchecked, to_record, turn_to_record_side, Order, Unsupported,
};
use solidcore_record::brep::Brep as Record;

use crate::error::status;
use crate::session::{measure_body, read_body, read_held, run, with_body, with_body_proof};
use crate::split::copies_of;
use crate::{Error, Result};

/// A standalone wire body built from one connected chain of `curves`, open or closed (#30918).
///
/// Consecutive curves must meet end-to-start within the B-rep tolerance; if the last curve's
/// end meets the first curve's start within that tolerance (including a single closed curve),
/// the wire closes on its starting vertex.
///
/// # Errors
/// [`Error::Argument`] for an empty or invalid curve list; [`Error::Refused`] when a curve is
/// shorter than the B-rep tolerance or the curves do not form a connected chain.
pub fn make_wire(curves: &[crate::sweep::Curve]) -> Result<Body> {
    if curves.is_empty() {
        return Err(Error::Argument);
    }
    run("create_wire", |k| {
        let parsed = match crate::sweep::kernel_curves(k, curves) {
            Ok(c) => c,
            Err(e) => return Ok(Err(e)),
        };
        Ok(primitives::create_wire(k, &parsed)
            .map(Body::new)
            .map_err(status))
    })?
}
