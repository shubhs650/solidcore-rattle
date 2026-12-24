// SPDX-License-Identifier: Apache-2.0
//! `port`: takes the pinned solidcore source and writes the Rattle tree.
//!
//! ```text
//! port generate [--source DIR] [--root DIR] [CRATE]...   rewrite crates/ (default: every crate in crates.txt)
//! port check    [--source DIR] [--root DIR]              fail unless crates/ is what generate writes
//! port parity   [--source DIR] CRATE                     the parts of tools/parity's program, as JSON
//! port test-view ROOT|MODULE FROM TO ...                a crate's files with its tests as plain functions
//! port survey   [--source DIR] [CRATE]...                what the rules refuse in crates that aren't ported yet
//! port audit    [--source DIR]                           the tables of docs/AUDIT.md
//! ```
//!
//! Every change is one of the rules in docs/PORTING-RULES.md, or a patch in patches/CRATE/, which is
//! applied after the rules. So nothing in crates/ is edited by hand.

mod audit;
mod build_script;
mod doc_tests;
mod edit;
mod error_rule;
mod layout;
mod manifest;
mod parity;
mod rewrite;
mod serde_rule;
mod sort_rule;
mod test_view;

use std::path::PathBuf;
use std::process::ExitCode;

pub type Outcome<T> = Result<T, String>;

struct Options {
    command: String,
    source: PathBuf,
    root: PathBuf,
    crates: Vec<String>,
}

fn options() -> Outcome<Options> {
    let mut words = std::env::args().skip(1);
    let command = words.next().unwrap_or_default();
    let home = std::env::var("HOME").unwrap_or_default();
    let store = std::env::var("SOLIDCORE_RATTLE_STORE")
        .unwrap_or_else(|_| format!("{home}/.cache/solidcore-rattle"));
    let mut options = Options {
        command,
        source: PathBuf::from(store).join("solidcore"),
        root: PathBuf::from("."),
        crates: Vec::new(),
    };
    while let Some(word) = words.next() {
        match word.as_str() {
            "--source" => options.source = words.next().ok_or("--source needs a folder")?.into(),
            "--root" => options.root = words.next().ok_or("--root needs a folder")?.into(),
            other if other.starts_with('-') => return Err(format!("unknown option {other}")),
            other => options.crates.push(other.to_owned()),
        }
    }
    Ok(options)
}

fn run() -> Outcome<()> {
    let options = options()?;
    let listed = || layout::lines(&options.root.join("tools/port/crates.txt"));
    match options.command.as_str() {
        "generate" => {
            let listed = listed()?;
            let chosen = if options.crates.is_empty() { &listed } else { &options.crates };
            layout::generate(&options.source, &options.root, &options.root, &listed, chosen)
        }
        "check" => {
            let listed = listed()?;
            let fresh = std::env::temp_dir().join(format!("port-check-{}", std::process::id()));
            let result =
                layout::generate(&options.source, &options.root, &fresh, &listed, &listed)
                    .and_then(|()| layout::compare(&fresh, &options.root));
            let _ = std::fs::remove_dir_all(&fresh);
            result
        }
        "parity" => {
            for name in &options.crates {
                println!("{}", parity::parts(&options.source, name)?);
            }
            Ok(())
        }
        "test-view" => {
            for file in options.crates.chunks(3) {
                let [kind, from, to] = file else { return Err("test-view takes ROOT|MODULE FROM TO".to_owned()) };
                test_view::write(from.as_ref(), to.as_ref(), kind == "ROOT")?;
            }
            Ok(())
        }
        "survey" => layout::survey(&options.source, &options.crates),
        "audit" => audit::audit(&options.source),
        _ => Err("usage: port generate|check|parity|test-view|survey|audit [--source DIR] [--root DIR] [CRATE]...".to_owned()),
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("error: {message}");
            ExitCode::FAILURE
        }
    }
}
