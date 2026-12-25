// SPDX-License-Identifier: Apache-2.0
//! `port`: takes the pinned solidcore source and writes the Rattle tree.
//!
//! ```text
//! port generate [--source DIR] [--root DIR] [CRATE]...   rewrite crates/ (default: every crate in crates.txt)
//!      [--whole] [--out DIR]                             with the kernel as one crate; in another folder
//! port check    [--source DIR] [--root DIR]              fail unless all of crates/ is what generate writes
//! port parity   [--source DIR] CRATE                     the parts of tools/parity's program, as JSON
//! port test-view ROOT|MODULE FROM TO ...                a crate's files with its tests as plain functions
//! port units FOLDER...                                   the parts of a crate that the cut moves, for tools/cut
//! port survey   [--source DIR] [CRATE]...                what the rules refuse in crates that aren't ported yet
//! port audit    [--source DIR]                           the tables of docs/AUDIT.md
//! ```
//!
//! Every change is one of the rules in docs/PORTING-RULES.md, or a patch in patches/CRATE/, which is
//! applied after the rules. So nothing in crates/ is edited by hand.

mod audit;
mod bound_rule;
mod build_script;
mod contracts;
mod cut;
mod cut_units;
mod doc_tests;
mod edit;
mod error_rule;
mod layout;
mod manifest;
mod methods_rule;
mod parity;
mod path_rule;
mod rewrite;
mod serde_rule;
mod same_rule;
mod sort_rule;
mod test_view;
mod value_rule;

use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicUsize, Ordering};

pub type Outcome<T> = Result<T, String>;

struct Options {
    command: String,
    source: PathBuf,
    root: PathBuf,
    out: Option<PathBuf>,
    is_whole: bool,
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
        out: None,
        is_whole: false,
        crates: Vec::new(),
    };
    while let Some(word) = words.next() {
        match word.as_str() {
            "--source" => options.source = words.next().ok_or("--source needs a folder")?.into(),
            "--root" => options.root = words.next().ok_or("--root needs a folder")?.into(),
            "--out" => options.out = Some(words.next().ok_or("--out needs a folder")?.into()),
            "--whole" => options.is_whole = true,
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
            let wanted = layout::Wanted { listed: &listed, chosen, is_whole: options.is_whole };
            layout::generate(&options.source, &options.root, options.out.as_ref().unwrap_or(&options.root), &wanted)
        }
        "check" => {
            if !options.crates.is_empty() {
                return Err("check takes no crate, since it always compares all of them".to_owned());
            }
            let listed = listed()?;
            let fresh = std::env::temp_dir().join(format!("port-check-{}", std::process::id()));
            let wanted = layout::Wanted { listed: &listed, chosen: &listed, is_whole: false };
            let result =
                layout::generate(&options.source, &options.root, &fresh, &wanted)
                    .and_then(|()| layout::compare(&fresh, &options.root));
            let _ = std::fs::remove_dir_all(&fresh);
            result.and_then(|()| contracts::compare_handwritten(&options.root.join("apps")))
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
        "units" => {
            for folder in &options.crates {
                layout::units(folder.as_ref())?;
            }
            Ok(())
        }
        "survey" => layout::survey(&options.source, &options.crates),
        "audit" => audit::audit(&options.source),
        _ => Err("usage: port generate|check|parity|test-view|units|survey|audit [--source DIR] [--root DIR] [CRATE]...".to_owned()),
    }
}

/// `work` on each item, on as many threads as the machine offers. The answers are in the items' order.
pub fn in_parallel<T: Sync, R: Send>(items: &[T], work: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let next = AtomicUsize::new(0);
    let threads = std::thread::available_parallelism().map_or(1, usize::from);
    let mut done: Vec<(usize, R)> = std::thread::scope(|scope| {
        let take = || {
            let mut done = Vec::new();
            loop {
                let at = next.fetch_add(1, Ordering::Relaxed);
                let Some(item) = items.get(at) else { return done };
                done.push((at, work(item)));
            }
        };
        let workers: Vec<_> = (0..threads).map(|_| scope.spawn(take)).collect();
        workers.into_iter().flat_map(|worker| worker.join().expect("a worker panicked")).collect()
    });
    done.sort_by_key(|(at, _)| *at);
    done.into_iter().map(|(_, result)| result).collect()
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
