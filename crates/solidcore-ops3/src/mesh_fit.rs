// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Convert Mesh's rebuild at the record boundary: a source triangle mesh fitted by the kernel
//! ([`solidcore::mesh_reconstruction`]) and its solid written as a record, and a damaged source
//! mesh repaired toward a closed one ([`crate::faceted_exchange::repair`]). This module converts
//! positions on the way in and the solid on the way out; the fitting and certification are the
//! kernel's.
pub(crate) use ::solidcore_ops1::mesh_fit::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::mesh_reconstruction::{
    reconstruct_with_diagnostics, ReconstructionError, MAX_TRIANGLES,
};
pub(crate) use solidcore::mesh_reconstruction::{ReconstructionKind, FACE_ORDER_VERSION};
use solidcore::SolidError;
use solidcore_convert::vec3;
use solidcore_record::{brep::Brep, Vec3};

use crate::body::Body;
pub(crate) use crate::faceted_exchange::repair::RepairReport;
use crate::faceted_exchange::repair::{self, RepairError};
use crate::session::run;
use crate::{Error, Result};

/// A converted source mesh at the record boundary.
#[derive(Clone, Debug)]
pub struct MeshReconstruction {
    /// The reconstructed solid as a geometry record.
    pub body: Brep,
    /// The representation certified by the kernel.
    pub kind: ReconstructionKind,
}

/// Convert a source triangle mesh within the length tolerance, retaining its facets when
/// analytic reconstruction is inapplicable. Source normals and display settings are unused.
///
/// # Errors
/// Malformed source meshes, invalid tolerances and failures during construction or record export.
pub fn reconstruct_mesh(
    positions: &[Vec3],
    triangles: &[[u32; 3]],
    tolerance: f64,
) -> Result<MeshReconstruction> {
    if triangles.len() > MAX_TRIANGLES {
        return Err(Error::Mesh(
            format!(
                "the mesh has {} triangles, more than the {MAX_TRIANGLES} conversion can take; reduce the mesh to {MAX_TRIANGLES} triangles or fewer before converting",
                triangles.len()
            )
            .into(),
        ));
    }
    let max_vertices = MAX_TRIANGLES * 3;
    if positions.len() > max_vertices {
        return Err(Error::Mesh(
            format!(
                "the mesh has {} vertices, more than the {max_vertices} conversion can take",
                positions.len()
            )
            .into(),
        ));
    }
    let native = positions.iter().copied().map(vec3).collect::<Vec<_>>();
    let body = run("reconstruct mesh", |k| {
        match reconstruct_with_diagnostics(k, &native, triangles, tolerance) {
            Err(ReconstructionError::FacetedValidity { check, detail }) => {
                let reason = detail.map_or_else(
                    || check.into(),
                    |detail| format!("{check}: {detail}").into(),
                );
                Ok(Err(Error::Mesh(reason)))
            }
            Err(ReconstructionError::Kernel(SolidError::InvalidInput {
                operation: "reconstruct mesh",
                reason,
            })) => Ok(Err(Error::Mesh(reason.into()))),
            Err(ReconstructionError::Kernel(error)) => Err(error),
            Ok(body) => Ok(Ok(body)),
        }
    })??;
    let kind = body.kind;
    let (body, _) = Body::new(body.body).to_record()?;
    Ok(MeshReconstruction { body, kind })
}

/// A source mesh repaired toward the closed boundary of a solid, with what was done to it.
#[derive(Clone, Debug)]
pub struct MeshRepair {
    /// The repaired mesh's corners (mm).
    pub positions: Vec<Vec3>,
    /// Its triangles over them.
    pub triangles: Vec<[u32; 3]>,
    /// What the repair did, and the edges it left open or crowded.
    pub report: RepairReport,
}

/// Repair a damaged source mesh (holes, flipped, doubled and stray facets, corners a hair apart,
/// edges of more than two facets, slivers, folds) keeping its shape (no triangle uses a corner
/// more than 10 µm from where its own was), under the current cooperative
/// cancellation context and `stop`, the stop of the work it runs under (Cancel in an app):
/// [`repair::repair`]. A mesh it cannot close comes back as far as it got;
/// its report counts what is still open.
///
/// # Errors
/// A malformed or too large mesh, and cancellation.
pub fn repair_mesh(
    positions: &[Vec3],
    triangles: &[[u32; 3]],
    stop: &dyn Fn() -> bool,
) -> Result<MeshRepair> {
    let points: Vec<[f64; 3]> = positions.iter().map(|p| [p.x, p.y, p.z]).collect();
    let stopped = || crate::cancel::is_cancelled() || stop();
    let repaired = repair::repair(&points, triangles, &stopped).map_err(|error| match error {
        RepairError::Cancelled => Error::Cancelled,
        RepairError::Limit => Error::Mesh(limit_refusal(triangles.len()).into()),
        invalid @ RepairError::Invalid => Error::Mesh(invalid.to_string().into()),
    })?;
    let (points, triangles) = repaired.mesh.into_parts();
    Ok(MeshRepair {
        positions: points
            .into_iter()
            .map(|[x, y, z]| Vec3::new(x, y, z))
            .collect(),
        triangles,
        report: repaired.report,
    })
}

/// What the repair's [`RepairError::Limit`] means for a mesh of `triangles` (#36058): more
/// triangles than [`repair::MOST_TRIANGLES`], with the size conversion takes after it (counted on
/// the repaired mesh, which gains triangles where holes are filled, so the source must stay under
/// it with room to spare: "fewer than", not "or fewer", #36110 review); under that
/// size, more work than the repair allows in one of the stages that share its work limit
/// (splitting edges where corners meet them part way, pairing the triangles of edges that more
/// than two share, filling holes, turning each closed shell by the shells it lies inside), more
/// points than a facet's index can number (2^32: indices 0 to `u32::MAX`, the points the repair
/// adds included), or,
/// at any size, memory it could not reserve (each failed reservation also ends in `Limit`). The
/// repair does not say which stopped it, so under that size the words name the work's four
/// stages, the point limit and the memory. The repair's own words say none of this.
fn limit_refusal(triangles: usize) -> String {
    if triangles > repair::MOST_TRIANGLES {
        format!(
            "the mesh has {triangles} triangles, more than the {} the repair can take; reduce the mesh to fewer than {MAX_TRIANGLES} triangles before converting: conversion takes at most {MAX_TRIANGLES} after the repair, which adds triangles where it fills holes",
            repair::MOST_TRIANGLES
        )
    } else {
        format!(
            "the mesh, of {triangles} triangles, needs more repair work than the repair's limit allows, more points than the repair can number ({}), or more memory than the repair could get: the work is to split edges where corners meet them part way, to sort out edges that more than two triangles share, to fill holes, or to turn each closed shell by the shells it lies inside; fix those in the program that made the mesh, or free some memory, before converting again",
            u64::from(u32::MAX) + 1
        )
    }
}
