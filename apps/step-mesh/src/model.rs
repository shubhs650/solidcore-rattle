// SPDX-License-Identifier: Apache-2.0
//! The bodies of a STEP file.

use solidcore_ops::pcurve::KernelTrims;
use solidcore_ops::step_assembly::placed_bodies;
use solidcore_record::brep::Brep;
use solidcore_record::step::product;
use solidcore_step::{p21, topology};

use crate::vector::distance;
use crate::{Result, failed};

/// The relative accuracy that volumes and areas are integrated to.
const ACCURACY: f64 = 1e-8;

/// A STEP file's bodies.
#[derive(Clone, Debug)]
pub struct Model {
    /// The bodies, in the order of their entities.
    pub parts: Vec<Part>,
    /// The bodies that could not be read.
    pub failures: Vec<Failure>,
}

/// A body that could not be read, and why.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Failure {
    /// Its STEP entity.
    pub item: u64,
    pub why: String,
}

/// One body, in the coordinates of its own part.
#[derive(Clone, Debug)]
pub struct Part {
    /// Its STEP entity (`MANIFOLD_SOLID_BREP`…).
    pub item: u64,
    /// Its name, or its product's when it has none.
    pub name: String,
    /// The exact geometry and topology.
    pub record: Brep,
    /// The STEP entity of each of the record's faces.
    pub face_items: Vec<u64>,
    /// The body has open shells only, and so encloses nothing.
    pub is_sheet: bool,
    /// What the reader repaired or noticed.
    pub notes: Vec<String>,
    /// Where the file's assembly puts the body, once for each occurrence: 4×4 matrices for row vectors, the
    /// translation in the last row. Empty when no product holds the body.
    pub placements: Vec<[[f64; 4]; 4]>,
}

/// What the kernel measures of a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Measures {
    /// In mm³; 0 for a sheet.
    pub volume: f64,
    /// In mm².
    pub area: f64,
    /// The diagonal of the box around the body, in mm.
    pub extent: f64,
}

/// Reads the text of a STEP file. A body that can't be read is listed, and doesn't stop the others.
///
/// # Errors
/// The text isn't an exchange structure, or its assembly is broken.
pub fn read_step(text: &str) -> Result<Model> {
    let exchange = p21::parse(text).map_err(failed)?;
    let read = topology::read_solids_with(&exchange, &KernelTrims);
    let products = product::read(&exchange).map_err(failed)?;
    let placed = placed_bodies(&products).map_err(failed)?;
    let parts = read.solids.into_iter().map(|solid| Part {
        item: solid.item,
        placements: placed.iter().filter(|it| it.entity == solid.item).map(|it| it.transform).collect(),
        name: solid.name,
        record: solid.brep,
        face_items: solid.face_origin,
        is_sheet: solid.sheet,
        notes: solid.notes,
    });
    Ok(Model {
        parts: parts.collect(),
        failures: read.failures.into_iter().map(|it| Failure { item: it.item, why: it.message }).collect(),
    })
}

impl Part {
    /// Measures the exact body, not its mesh.
    ///
    /// # Errors
    /// The kernel doesn't take the body, or can't integrate over it.
    pub fn measures(&self) -> Result<Measures> {
        let (body, _) = solidcore_ops::Body::from_record(&self.record, false).map_err(failed)?;
        let volume = if self.is_sheet { 0.0 } else { body.mass_properties(ACCURACY).map_err(failed)?.volume };
        let area = body.area(ACCURACY).map_err(failed)?;
        let (low, high) = body.bounds().map_err(failed)?;
        Ok(Measures { volume, area, extent: distance(low, high) })
    }
}
