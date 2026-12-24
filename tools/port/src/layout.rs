// SPDX-License-Identifier: Apache-2.0
//! Writes the ported crates' folders and the files that describe the build.
//!
//! `graph.json` is what `tools/rk` builds from. The `Cargo.toml`s let `rustc` compile the same
//! files, and the `BUILD.bazel`s are for proved builds.

use crate::manifest::{self, Package, Target, crate_name};
use crate::rewrite::{self, NOTICE};
use crate::{Outcome, audit, doc_tests};
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;
use std::path::{Path, PathBuf};
use std::process::Command;

/// The crates that the port brings along, with their edition, the crates that they use and their
/// own test programs, `tests/NAME.rs`.
///
/// `caught`, `flate2`, `serde` and `serde_json` are this project's own; `libm` is reduced from the crate of that name.
const SUPPORT: &[(&str, &str, &[&str], &[&str])] = &[
    ("caught", "2024", &[], &[]),
    ("flate2", "2024", &[], &["gzip"]),
    ("libm", "2021", &[], &[]),
    ("robust", "2021", &[], &[]),
    ("serde", "2024", &[], &[]),
    ("serde_json", "2024", &["serde"], &["json"]),
    ("spade", "2021", &["libm", "robust"], &[]),
];

/// Crates that the rules leave without a use.
const DROPPED: &[&str] = &["thiserror"];

fn read(path: &Path) -> Outcome<String> {
    std::fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))
}

/// The lines of a list, without its comments.
pub fn lines(path: &Path) -> Outcome<Vec<String>> {
    Ok(read(path)?
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .map(str::to_owned)
        .collect())
}

fn write(path: &Path, text: impl AsRef<[u8]>) -> Outcome<()> {
    if let Some(folder) = path.parent() {
        std::fs::create_dir_all(folder).map_err(|error| format!("{}: {error}", folder.display()))?;
    }
    std::fs::write(path, text).map_err(|error| format!("{}: {error}", path.display()))
}

/// Every file below a folder, sorted, as paths inside it.
fn files_below(folder: &Path) -> Outcome<Vec<PathBuf>> {
    fn visit(folder: &Path, inside: &Path, found: &mut Vec<PathBuf>) -> std::io::Result<()> {
        for entry in std::fs::read_dir(folder.join(inside))? {
            let entry = entry?;
            let path = inside.join(entry.file_name());
            if entry.file_type()?.is_dir() {
                visit(folder, &path, found)?;
            } else {
                found.push(path);
            }
        }
        Ok(())
    }
    let mut found = Vec::new();
    visit(folder, Path::new(""), &mut found)
        .map_err(|error| format!("{}: {error}", folder.display()))?;
    found.sort();
    Ok(found)
}

/// One crate of the port, with what the build files say about it.
struct Ported<'p> {
    package: &'p Package,
    deps: Vec<String>,
    dev_deps: Vec<String>,
    has_doc_tests: bool,
}

/// The dependencies that the port keeps, as folder names.
fn dependencies(package: &Package, listed: &[String]) -> Outcome<(Vec<String>, Vec<String>)> {
    let mut deps = BTreeSet::new();
    let mut dev_deps = BTreeSet::new();
    for dep in &package.deps {
        if DROPPED.contains(&dep.name.as_str()) {
            continue;
        }
        let is_known = listed.contains(&dep.name) || SUPPORT.iter().any(|it| it.0 == dep.name);
        if !is_known {
            return Err(format!("{} uses {}, which isn't ported", package.name, dep.name));
        }
        if dep.is_dev { &mut dev_deps } else { &mut deps }.insert(dep.name.clone());
    }
    dev_deps.retain(|name| !deps.contains(name));
    Ok((deps.into_iter().collect(), dev_deps.into_iter().collect()))
}

pub fn generate(
    source: &Path,
    root: &Path,
    out: &Path,
    listed: &[String],
    chosen: &[String],
) -> Outcome<()> {
    let packages = manifest::packages(source)?;
    let mut ported = Vec::new();
    for name in listed {
        let package = packages.get(name).ok_or(format!("the source has no crate {name}"))?;
        let (deps, dev_deps) = dependencies(package, listed)?;
        ported.push(Ported { package, deps, dev_deps, has_doc_tests: false });
    }
    for name in chosen {
        let it = ported
            .iter_mut()
            .find(|it| it.package.name == *name)
            .ok_or(format!("{name} isn't in tools/port/crates.txt"))?;
        crate_folder(it, root, out)?;
    }
    for it in &mut ported {
        let folder = out.join("crates").join(&it.package.name);
        it.has_doc_tests = folder.join(DOC_TESTS).exists();
        // A crate that wasn't written this time says itself whether it needs this one.
        let needs_caught = read(&folder.join("Cargo.toml")).is_ok_and(|text| text.contains("\ncaught = "));
        if needs_caught && !it.dev_deps.iter().any(|dep| dep == "caught") {
            it.dev_deps.push("caught".to_owned());
        }
    }
    for file in lines(&root.join("tools/port/data.txt"))? {
        let from = source.join(&file);
        // A line can name a folder, for all that is in it.
        let inside = if from.is_dir() { files_below(&from)? } else { vec![PathBuf::new()] };
        // Pictures are for people: no test reads one.
        let inside = inside.into_iter().filter(|path| path.extension().is_none_or(|it| it != "jpg"));
        for path in inside {
            let one = |root: &Path| if path.as_os_str().is_empty() { root.join(&file) } else { root.join(&file).join(&path) };
            let bytes = std::fs::read(one(source)).map_err(|error| format!("{}: {error}", one(source).display()))?;
            write(&one(out), bytes)?;
        }
    }
    write(&out.join("graph.json"), graph(&ported)?)?;
    write(&out.join("Cargo.toml"), workspace(&ported))
}

/// Applies the rules to every file of some crates, or of all, and prints what they refuse.
pub fn survey(source: &Path, chosen: &[String]) -> Outcome<()> {
    let (mut files, mut refused) = (0, 0);
    for (name, package) in manifest::packages(source)? {
        if !chosen.is_empty() && !chosen.contains(&name) {
            continue;
        }
        for file in files_below(&package.folder)? {
            if file.extension().is_none_or(|extension| extension != "rs") {
                continue;
            }
            files += 1;
            if let Err(error) = rewrite::rewrite(&read(&package.folder.join(&file))?) {
                refused += 1;
                println!("{name}/{}: {error}", file.display());
            }
        }
    }
    println!("{files} files, {refused} refused");
    Ok(())
}

const DOC_TESTS: &str = "tests/doc_tests.rs";

fn crate_folder(it: &mut Ported, root: &Path, out: &Path) -> Outcome<()> {
    let name = &it.package.name;
    let folder = out.join("crates").join(name);
    if folder.exists() {
        std::fs::remove_dir_all(&folder).map_err(|error| error.to_string())?;
    }

    let test_files = audit::test_files(it.package)?;
    let mut doc = Vec::new();
    for file in files_below(&it.package.folder)? {
        let shown = file.to_string_lossy().into_owned();
        let is_left_out = ["Cargo.toml", "clippy.toml"].contains(&shown.as_str())
            || shown.starts_with("benches/")
            || shown.starts_with("examples/");
        if is_left_out {
            continue;
        }
        let from = it.package.folder.join(&file);
        if file.extension().is_none_or(|extension| extension != "rs") {
            let bytes = std::fs::read(&from).map_err(|error| format!("{}: {error}", from.display()))?;
            write(&folder.join(&file), bytes)?;
            continue;
        }
        let text = read(&from)?;
        let new = rewrite::rewrite(&text)
            .and_then(|text| rewrite::catches(&text, test_files.contains(&file)))
            .and_then(|text| rewrite::includes(&text, &mut |path| include(&it.package.folder, &folder, &file, path)))
            .map_err(|error| format!("{name}/{shown}: {error}"))?;
        if new.contains("::caught::") && !it.dev_deps.iter().any(|dep| dep == "caught") {
            it.dev_deps.push("caught".to_owned());
        }
        write(&folder.join(&file), new)?;
        if let Some(inside) = shown.strip_prefix("src/") {
            let module = inside.trim_end_matches(".rs").trim_end_matches("/mod").replace('/', "::");
            doc.extend(doc_tests::tests(&text, &module));
        }
    }
    if !doc.is_empty() {
        let text = format!(
            "{NOTICE}//! The examples in the crate's documentation, which Rattle doesn't run by itself.\n\n{}",
            doc.join("\n")
        );
        write(&folder.join(DOC_TESTS), text)?;
    }
    write(&folder.join("Cargo.toml"), cargo_manifest(it))?;
    write(&folder.join("BUILD.bazel"), bazel_file(it))?;
    apply_patches(&root.join("patches").join(name), out)
}

/// The folder that holds the root of the crate that compiles a file, in which Rattle wants what
/// it includes: `src`, `tests`, or `tests/NAME` for a test program with a folder of its own.
fn root_folder(package: &Path, file: &Path) -> PathBuf {
    let parts: Vec<_> = file.components().collect();
    let first = PathBuf::from_iter(parts.first());
    match parts.get(1) {
        Some(name) if parts.len() > 2 && package.join(&first).join(name).join("main.rs").exists() => first.join(name),
        _ => first,
    }
}

/// Where a file finds what it includes. A file from outside its crate's root folder is copied into it.
fn include(package: &Path, folder: &Path, file: &Path, path: &[Option<String>]) -> Outcome<String> {
    let beside = file.parent().unwrap_or(Path::new(""));
    let mut wanted = if path.first() == Some(&None) { package.to_path_buf() } else { package.join(beside) };
    let words: String = path.iter().flatten().map(String::as_str).collect();
    wanted.push(words.trim_start_matches('/'));
    let from = wanted.canonicalize().map_err(|error| format!("{}: {error}", wanted.display()))?;
    let package = package.canonicalize().map_err(|error| error.to_string())?;
    let root = root_folder(&package, file);
    let depth = beside.components().count() - root.components().count();
    if let Ok(inside) = from.strip_prefix(package.join(&root)) {
        return Ok(format!("{}{}", "../".repeat(depth), inside.display()));
    }
    // The name of its folder keeps two files of one name apart.
    let name = |path: Option<&std::ffi::OsStr>| path.unwrap_or_default().to_string_lossy().into_owned();
    let place = format!("included/{}/{}", name(from.parent().and_then(Path::file_name)), name(from.file_name()));
    let bytes = std::fs::read(&from).map_err(|error| format!("{}: {error}", from.display()))?;
    let to = folder.join(&root).join(&place);
    if std::fs::read(&to).is_ok_and(|old| old != bytes) {
        return Err(format!("two files would be {}", to.display()));
    }
    write(&to, bytes)?;
    Ok(format!("{}{place}", "../".repeat(depth)))
}

fn apply_patches(patches: &Path, out: &Path) -> Outcome<()> {
    if !patches.exists() {
        return Ok(());
    }
    for patch in files_below(patches)? {
        let path = std::path::absolute(patches.join(&patch)).map_err(|error| error.to_string())?;
        let output = Command::new("patch")
            .args(["--batch", "--forward", "--fuzz=0", "--no-backup-if-mismatch", "-p1", "-i"])
            .arg(&path)
            .current_dir(out)
            .output()
            .map_err(|error| format!("patch: {error}"))?;
        if !output.status.success() {
            return Err(format!(
                "{} doesn't apply:\n{}",
                path.display(),
                String::from_utf8_lossy(&output.stdout)
            ));
        }
    }
    Ok(())
}

fn cargo_manifest(it: &Ported) -> String {
    let package = it.package;
    let mut text = format!(
        "# Written by tools/port. It lets rustc compile the ported files, to compare with Rattle.\n[package]\nname = {:?}\nversion = \"0.0.0\"\nedition = {:?}\nlicense = \"Apache-2.0\"\npublish = false\ndescription = {:?}\n",
        package.name, package.edition, package.description
    );
    if !package.features.is_empty() {
        text.push_str("\n[features]\n");
        for feature in &package.features {
            let _ = writeln!(text, "{feature} = []");
        }
    }
    for (title, deps) in [("dependencies", &it.deps), ("dev-dependencies", &it.dev_deps)] {
        if !deps.is_empty() {
            let _ = writeln!(text, "\n[{title}]");
            for dep in deps {
                let _ = writeln!(text, "{dep} = {{ workspace = true }}");
            }
        }
    }
    text
}

fn workspace(ported: &[Ported]) -> String {
    let mut text = String::from(
        "# Written by tools/port. Rattle doesn't read it: it lets rustc compile the same files.\n[workspace]\nresolver = \"3\"\nmembers = [\n",
    );
    for (name, ..) in SUPPORT {
        let _ = writeln!(text, "    \"support/{name}\",");
    }
    for it in ported {
        let _ = writeln!(text, "    \"crates/{}\",", it.package.name);
    }
    text.push_str("]\nexclude = [\"tools\"]\n\n[workspace.dependencies]\n");
    for (name, ..) in SUPPORT {
        let _ = writeln!(text, "{name} = {{ path = \"support/{name}\" }}");
    }
    for it in ported {
        let name = &it.package.name;
        let _ = writeln!(text, "{name} = {{ path = \"crates/{name}\" }}");
    }
    text
}

fn label(name: &str) -> String {
    let folder = if SUPPORT.iter().any(|it| it.0 == name) { "support" } else { "crates" };
    format!("//{folder}/{name}:{}", crate_name(name))
}

fn bazel_file(it: &Ported) -> String {
    let package = it.package;
    let list = |names: &[String]| {
        names.iter().map(|name| format!("        {:?},\n", label(name))).collect::<String>()
    };
    let mut text = String::from(
        "# Written by tools/port.\nload(\"@rattle//bazel:rules.bzl\", \"rattle_library\")\n",
    );
    if let Some(library) = package.library() {
        let _ = write!(
            text,
            "\nrattle_library(\n    name = {:?},\n    crate_edition = {:?},\n    root = {:?},\n",
            crate_name(&package.name),
            package.edition,
            library.path,
        );
        let _ = write!(text, "    deps = [\n{}        \"@rattle//library/std\",\n    ],\n", list(&it.deps));
        if !it.dev_deps.is_empty() {
            let _ = write!(text, "    test_deps = [\n{}    ],\n", list(&it.dev_deps));
        }
        text.push_str(")\n");
    }
    text
}

fn graph(ported: &[Ported]) -> Outcome<String> {
    let mut crates: BTreeMap<String, Value> = BTreeMap::new();
    for (name, edition, deps, tests) in SUPPORT {
        let tests: BTreeMap<&str, String> =
            tests.iter().map(|test| (*test, format!("tests/{test}.rs"))).collect();
        crates.insert(
            crate_name(name),
            json!({
                "folder": format!("support/{name}"),
                "root": "src/lib.rs",
                "edition": edition,
                "deps": deps,
                "dev_deps": [],
                "tests": tests,
                "binaries": {},
            }),
        );
    }
    for it in ported {
        let package = it.package;
        let named = |names: &[String]| names.iter().map(|name| crate_name(name)).collect::<Vec<_>>();
        let of_kind = |kind: &str| -> BTreeMap<String, String> {
            let is_kind = |target: &&Target| target.kind == kind;
            package
                .targets
                .iter()
                .filter(is_kind)
                .map(|target| (crate_name(&target.name), target.path.clone()))
                .collect()
        };
        let mut tests = of_kind("test");
        if it.has_doc_tests {
            tests.insert("doc_tests".to_owned(), DOC_TESTS.to_owned());
        }
        crates.insert(
            crate_name(&package.name),
            json!({
                "folder": format!("crates/{}", package.name),
                "root": package.library().map(|library| library.path.clone()),
                "edition": package.edition,
                "deps": named(&it.deps),
                "dev_deps": named(&it.dev_deps),
                "tests": tests,
                "binaries": of_kind("bin"),
            }),
        );
    }
    let mut text =
        serde_json::to_string_pretty(&json!({ "crates": crates })).map_err(|e| e.to_string())?;
    text.push('\n');
    Ok(text)
}

/// Fails, and names the files, unless two trees hold the same port.
pub fn compare(fresh: &Path, root: &Path) -> Outcome<()> {
    let mut different = Vec::new();
    for file in ["graph.json", "Cargo.toml"] {
        if read(&fresh.join(file))? != read(&root.join(file))? {
            different.push(file.to_owned());
        }
    }
    let new = files_below(&fresh.join("crates"))?;
    let old = files_below(&root.join("crates"))?;
    let all: BTreeSet<&PathBuf> = new.iter().chain(&old).collect();
    for file in all {
        let read = |root: &Path| std::fs::read(root.join("crates").join(file)).ok();
        if read(fresh) != read(root) {
            different.push(format!("crates/{}", file.display()));
        }
    }
    if different.is_empty() {
        Ok(())
    } else {
        Err(format!("these differ from what the port writes:\n  {}", different.join("\n  ")))
    }
}
