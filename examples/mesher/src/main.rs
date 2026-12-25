// SPDX-License-Identifier: Apache-2.0
use std::process::ExitCode;

fn main() -> ExitCode {
    let Some(path) = std::env::args().nth(1) else {
        eprintln!("usage: mesher FILE.step");
        return ExitCode::from(2);
    };
    let parts = match std::fs::read_to_string(&path) {
        Ok(step) => mesher::largest_triangles(&step, 40.0),
        Err(error) => {
            eprintln!("{path}: {error}");
            return ExitCode::FAILURE;
        }
    };
    match parts {
        Ok(parts) => {
            for (number, faces) in parts.iter().enumerate() {
                for (face, area) in faces.iter().enumerate() {
                    println!("part {number}, face {face}: {area:.1} mm²");
                }
            }
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("{path}: {error}");
            ExitCode::FAILURE
        }
    }
}
