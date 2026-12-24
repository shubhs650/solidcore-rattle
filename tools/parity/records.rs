// SPDX-License-Identifier: Apache-2.0
//! Reads record files, writes them again and prints what each step gives. `tools/parity/records` compiles
//! this text with rustc and the pinned crates, and with Rattle and the ported ones.
//!
//!     write FOLDER OUT NAME...    from the JSON records of FOLDER to native files in OUT
//!     read IN NAME...             the native files that either version wrote

use serde_json::{Value, json};
use solidcore_record::brep::Brep;
use solidcore_record::native::{self, Saved};
use std::path::Path;

/// Damaged copies of each file that are read.
const DAMAGED: usize = 24;

fn hash(bytes: &[u8]) -> String {
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    for byte in bytes {
        hash = (hash ^ u64::from(*byte)).wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{} bytes {hash:016x}", bytes.len())
}

/// Metadata that uses every part of the format whose size follows from the record.
fn metadata(record: &Brep) -> Value {
    let faces: Vec<Value> = (0..record.faces.len()).map(|at| json!({ "face": at, "color": [0.25, 0.1, 1.0], "opacity": 0.3 })).collect();
    let corners: Vec<[f64; 3]> = record.vertices.iter().map(|it| it.point).collect();
    json!({
        "version": 1,
        "color": [0.1, 0.7, 0.3],
        "paint": { "opacity": 0.9, "faces": faces },
        "boundaries": [corners],
        "face_sources": vec![Value::Null; record.faces.len()],
        "history": null,
        "preserve_boundaries": record.faces.len() % 2 == 0,
    })
}

fn saved(record: &Value) -> Result<Saved, String> {
    let solid: Brep = serde_json::from_value(record.clone()).map_err(|error| format!("record: {error}"))?;
    let value = json!({
        "metadata": metadata(&solid),
        "runtime": { "size": solid.tolerance * 1e7, "coarse_missing": [0.1, solid.faces.len()] },
        "solid": record,
    });
    serde_json::from_value(value).map_err(|error| format!("saved: {error}"))
}

/// The file read and written again, which has to give the same bytes.
fn again(bytes: &[u8]) -> String {
    match native::decode(bytes) {
        Err(error) => format!("refused: {error}"),
        Ok(saved) => match native::encode(&saved) {
            Err(error) => format!("read, not written: {error}"),
            Ok(new) if new == bytes => format!("the same, {}", hash(&new)),
            Ok(new) => format!("different, {}", hash(&new)),
        },
    }
}

fn write(folder: &Path, out: &Path, name: &str) {
    let text = std::fs::read_to_string(folder.join(name)).unwrap();
    let all: Value = serde_json::from_str(&text).unwrap();
    println!("{name}: JSON {}", hash(serde_json::to_string(&all).unwrap().as_bytes()));
    for (key, record) in all.as_object().unwrap() {
        let saved = match saved(record) {
            Err(error) => {
                println!("{name} {key}: {error}");
                continue;
            }
            Ok(saved) => saved,
        };
        let text = serde_json::to_string(&saved.solid).unwrap();
        let back: Brep = serde_json::from_str(&text).unwrap();
        println!(
            "{name} {key}: JSON {}, {}, {}",
            hash(text.as_bytes()),
            if back == saved.solid { "reads back equal" } else { "reads back different" },
            hash(serde_json::to_string_pretty(&back).unwrap().as_bytes()),
        );
        println!("{name} {key}: validate {:?}", saved.solid.validate());
        let bytes = match native::encode(&saved) {
            Err(error) => {
                println!("{name} {key}: native {error}");
                continue;
            }
            Ok(bytes) => bytes,
        };
        println!("{name} {key}: native {}, read again {}", hash(&bytes), again(&bytes));
        // Damage that is spread over the first part of the file, where its structure is.
        if bytes.len() < 60_000 {
            for number in 0..DAMAGED {
                let at = (number * number * 7919 + number * 104_729) % bytes.len();
                let mut bad = bytes.clone();
                match number % 3 {
                    0 => bad.truncate(at),
                    1 => bad[at] ^= 1 << (number % 8),
                    _ => bad[at] = 0xff,
                }
                println!("{name} {key}: damaged {number} {}", again(&bad));
            }
        }
        std::fs::write(out.join(format!("{name}.{key}")), bytes).unwrap();
    }
}

fn main() {
    let words: Vec<String> = std::env::args().skip(1).collect();
    match words[0].as_str() {
        "write" => {
            for name in &words[3..] {
                write(Path::new(&words[1]), Path::new(&words[2]), name);
            }
        }
        _ => {
            for name in &words[2..] {
                println!("{name}: {}", again(&std::fs::read(Path::new(&words[1]).join(name)).unwrap()));
            }
        }
    }
}
