// SPDX-License-Identifier: Apache-2.0
//! Rattle has no build scripts. The tool runs a crate's script once, and puts what it wrote where the
//! crate includes it.

use crate::Outcome;
use std::path::Path;
use std::process::Command;

fn run(command: &mut Command) -> Outcome<()> {
    let output = command.output().map_err(|error| format!("{command:?}: {error}"))?;
    if output.status.success() {
        return Ok(());
    }
    Err(format!("{command:?}: {}\n{}", output.status, String::from_utf8_lossy(&output.stderr)))
}

/// Compiles and runs the script of the package in `folder`, which writes to `out`. A script can use only
/// the standard library.
fn run_script(folder: &Path, out: &Path) -> Outcome<()> {
    std::fs::create_dir_all(out).map_err(|error| format!("{}: {error}", out.display()))?;
    let program = out.join("build-script");
    run(Command::new("rustc").args(["--edition", "2024", "-o"]).arg(&program).arg(folder.join("build.rs")))?;
    run(Command::new(&program).current_dir(folder).env("CARGO_MANIFEST_DIR", folder).env("OUT_DIR", out))
}

const START: &str = "include!(concat!(env!(\"OUT_DIR\"), \"/";
const END: &str = "\"));\n";

/// Puts the script's output in place of `include!(concat!(env!("OUT_DIR"), "/NAME"));`.
pub fn expand(folder: &Path, text: String) -> Outcome<String> {
    if !text.contains("OUT_DIR") || !folder.join("build.rs").exists() {
        return Ok(text);
    }
    let out = std::env::temp_dir().join(format!("port-script-{}", std::process::id()));
    let result = run_script(folder, &out).and_then(|()| {
        let mut new = String::new();
        let mut rest = text.as_str();
        while let Some((before, after)) = rest.split_once(START) {
            let (name, after) = after.split_once(END).ok_or("an include! of OUT_DIR has no rule")?;
            let path = out.join(name);
            new.push_str(before);
            new.push_str(&std::fs::read_to_string(&path).map_err(|error| format!("{}: {error}", path.display()))?);
            rest = after;
        }
        new.push_str(rest);
        Ok(new)
    });
    let _ = std::fs::remove_dir_all(&out);
    result
}
