// SPDX-License-Identifier: Apache-2.0
//! Writes recorded bodies as STEP, reads them back, measures and meshes them, and prints what each step gives.
//! tools/parity/exports compiles this over both versions of solidcore.
//!
//!     exports CASES.json      an object of B-rep records

use serde_json::Value;
use solidcore_record::brep::Brep;
use solidcore_step::write::product::{ExportBody, Header, bodies};
use step_mesh::{MeshOptions, export, mesh, read_step};

fn hash(text: &str) -> String {
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    for byte in text.as_bytes() {
        hash = (hash ^ u64::from(*byte)).wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{} bytes {hash:016x}", text.len())
}

fn one(record: &Value) -> Result<(), String> {
    let record: Brep = serde_json::from_value(record.clone()).map_err(|error| format!("record: {error}"))?;
    let body =
        ExportBody { name: "body".to_owned(), record: &record, color: None, faces: Vec::new(), layer: String::new(), material: None };
    let text = bodies(vec![body], &Header::default()).map_err(|error| format!("not written: {error}"))?;
    println!("  STEP {}", hash(&text));
    let model = read_step(&text).map_err(|error| format!("not read: {error}"))?;
    for failure in &model.failures {
        println!("  not read: #{} {}", failure.item, failure.why);
    }
    for part in &model.parts {
        println!("  read: {} faces, sheet {}, {:?}, {}", part.record.faces.len(), part.is_sheet, part.notes, hash(&export::record_json(&part.record).unwrap_or_default()));
        let measures = match part.measures() {
            Ok(measures) => measures,
            Err(error) => {
                println!("  not measured: {error}");
                continue;
            }
        };
        println!("  measured: {measures:?}");
        match mesh(&part.record, measures.extent, &MeshOptions::default()) {
            Ok(mesh) => println!(
                "  mesh: {} triangles, closed {}, folded {}, volume {:?}, least angle {:?}, {}",
                mesh.triangles.len(), mesh.is_closed(), mesh.folded(), mesh.volume(), mesh.least_angle(), hash(&export::mesh_json(part, &mesh))
            ),
            Err(error) => println!("  not meshed: {error}"),
        }
    }
    Ok(())
}

fn main() {
    let file = std::env::args().nth(1).expect("a file of records");
    let all: Value = serde_json::from_str(&std::fs::read_to_string(file).expect("the file can be read")).expect("it is JSON");
    for (name, record) in all.as_object().expect("it is an object") {
        println!("{name}");
        if let Err(why) = one(record) {
            println!("  {why}");
        }
    }
}
