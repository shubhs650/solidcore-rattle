// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `trim` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::{BTreeMap, HashSet};

use solidcore::blend::feature_executive::{EndCap, FeatureExecutive, RebuildBrepType};
use solidcore::blend::fillet_removal::ring::bands_left_without_area;
use solidcore::boolean::api_brep::boolean_with_curves;
use solidcore::boolean::operand_tolerances::matched_tolerances;
use solidcore::curve::curve::Curve as KCurve;
use solidcore::geom::a_object::BooleanOperation;
use solidcore::geom::tol::are_same_to_tol;
use solidcore::kernel::Kernel;
use solidcore::query::api_queries::face_internal_point;
use solidcore::topology::brep::p1 as brep_p1;
use solidcore::topology::brep::p10::merge_curves_on_surface;
use solidcore::topology::brep::p2::{is_manifold_solid, is_sheets};
use solidcore::topology::brep::p3::{
    brep_copy, brep_copy_mapped, edit_brep, with_kernel_callbacks,
};
use solidcore::topology::brep::p5::remove_faces_notified;
use solidcore::topology::edgeuse::p1::edge_is_lamina;
use solidcore::topology::face::p4 as face_p4;
use solidcore::topology::proto_topology::p1::CopyBrepMap;
use solidcore::topology::{edge, vertex, Brep, EdgeId, FaceId, NamingScheme, VertexId};
use solidcore::{EntityRef, SolidError};

use crate::body::{finish, finish_proved, Body, Expect};
use crate::error::status;
use crate::history::{self, History, Made};
use crate::order::{self, Order};
use crate::session::{read_body, run_on, run_taking, with_body};
use crate::split::{copies_of, curve_ref, MAX_FACES};
use crate::sweep::{dropped_on, kernel_curves, tolerance_ok, Curve};
use crate::{Error, Result};

/// The faces of a copy that are `ids` (a body's own faces), through the copy's map; `None`
/// when one has no copy.
pub fn face_copies(map: &CopyBrepMap<EntityRef>, ids: &[FaceId]) -> Option<Vec<FaceId>> {
    copies_of(map, ids, EntityRef::Face, |e| match e {
        EntityRef::Face(f) => Some(f),
        _ => None,
    })
}

/// A copy of `body` without record faces `faces` (indices into `order`, distinct), and without
/// the edges and vertices only they used: what is left of a solid is a sheet. `body` is
/// unchanged.
///
/// # Errors
/// - [`Error::Argument`]: no face, more than [`MAX_FACES`], a face twice or past the record's
///   list or not the body's;
/// - [`Error::Empty`]: every face taken out;
/// - the kernel's errors.
pub fn remove_faces(body: &Body, order: &Order, faces: &[usize]) -> Result<Body> {
    validate_face_indices(order, faces)?;
    let picked = faces
        .iter()
        .map(|&i| order::face(order, i))
        .collect::<Result<Vec<_>>>()?;
    let left = run_on("remove_faces", &[("brep", body)], |k| {
        // the record's faces are the body's own: looked up in it, then mapped to their copies
        let (mut a, picked) = {
            let g = body.lock();
            if picked.iter().any(|f| !g.face_list().contains(f)) {
                return Ok(Err(Error::Argument));
            }
            let (a, map) = brep_copy_mapped(k, &g)?;
            let Some(picked) = face_copies(&map, &picked) else {
                return Ok(Err(Error::Argument));
            };
            (a, picked)
        };
        // an edit of the body, notified through the kernel's callbacks with its own attributes
        let removed = edit_brep(k, &mut a, |k, b, scope| {
            let editing = b.editing_enabled();
            remove_faces_notified(k, b, editing, &picked, scope.env)
        });
        if let Err(e) = removed {
            return Ok(Err(status(e)));
        }
        finish(k, a, Expect::FACES)
    })??;
    Ok(Body::new(left))
}

pub fn validate_face_indices(order: &Order, faces: &[usize]) -> Result<()> {
    if faces.is_empty() || faces.len() > MAX_FACES {
        return Err(Error::Argument);
    }
    let mut seen = HashSet::new();
    if faces
        .iter()
        .any(|&i| i >= order.faces.len() || !seen.insert(i))
    {
        return Err(Error::Argument);
    }
    Ok(())
}
