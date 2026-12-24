// SPDX-License-Identifier: Apache-2.0
//! Writes the ported crates' folders and the files that describe the build.
//!
//! `graph.json` is what `tools/rk` builds from. The `Cargo.toml`s let `rustc` compile the same
//! files, and the `BUILD.bazel`s are for proved builds.

use crate::manifest::{self, Dependency, Package, Target, crate_name};
use crate::rewrite::{self, Included, NOTICE};
use crate::{Outcome, audit, build_script, cut, cut_units, doc_tests, in_parallel, methods_rule, path_rule, sort_rule};
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;
use std::path::{Path, PathBuf};
use std::process::Command;

/// The crates that the port brings along, with their edition, the crates that they use and their
/// own test programs, `tests/NAME.rs`.
///
/// `caught`, `flate2`, `process`, `rayon`, `serde`, `serde_json` and `unstable` are this project's own; `libm` is reduced from
/// the crate of that name.
const SUPPORT: &[(&str, &str, &[&str], &[&str])] = &[
    ("caught", "2024", &[], &[]),
    ("flate2", "2024", &[], &["gzip"]),
    ("libm", "2021", &[], &[]),
    ("process", "2024", &[], &[]),
    ("rayon", "2024", &[], &["pool"]),
    ("robust", "2021", &[], &[]),
    ("serde", "2024", &[], &[]),
    ("serde_json", "2024", &["serde"], &["json"]),
    ("spade", "2021", &["libm", "robust"], &[]),
    ("unstable", "2024", &[], &["orders"]),
];

/// This project's programs: hand-written crates in `apps/`, each a library with a program of its own name, and the
/// crates that they use. The port doesn't touch them. It lists them, so that both compilers build them.
const APPS: &[(&str, &[&str])] = &[(
    "step-mesh",
    &["serde_json", "solidcore", "solidcore-convert", "solidcore-ops", "solidcore-record", "solidcore-step", "solidcore-tess"],
)];

/// Those that only the rules name.
const RULES_OWN: &[&str] = &["caught", "process", "unstable"];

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
    if std::fs::read(path).is_ok_and(|old| old == text.as_ref()) {
        return Ok(());
    }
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
    /// Features that the tests of the crates above ask for. They add helpers and change no result.
    test_features: BTreeSet<String>,
}

impl Ported<'_> {
    /// Adds the support crates that the rules' own calls need, by name, and whether only tests need them.
    fn needs(&mut self, crates: &BTreeSet<(&'static str, bool)>) {
        for (name, only_tests) in crates {
            let is_known = self.deps.iter().any(|dep| dep == name);
            if *only_tests && !is_known && !self.dev_deps.iter().any(|dep| dep == name) {
                self.dev_deps.push((*name).to_owned());
            }
            if !only_tests && !is_known {
                self.dev_deps.retain(|dep| dep != name);
                self.deps.push((*name).to_owned());
            }
        }
    }
}

fn is_lower(it: &Ported) -> bool {
    lower_crates().contains(&it.package.name.as_str())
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

/// How the kernel is cut into crates, unless `tools/port/cut.txt` doesn't exist or the kernel is asked for whole.
fn cut_plan(root: &Path, is_whole: bool) -> Outcome<Option<cut::Plan>> {
    let file = root.join("tools/port/cut.txt");
    if is_whole || !file.exists() { Ok(None) } else { cut::Plan::read(&read(&file)?).map(Some) }
}

const KERNEL: &str = "solidcore-kernel";

/// The crates that the cut makes from the kernel, without the kernel's own name.
fn lower_crates() -> &'static [&'static str] {
    &cut::CRATES[..cut::CRATES.len() - 1]
}

/// Adds the packages that the cut makes from the kernel's, each of which uses those before it.
fn cut_packages(packages: &mut BTreeMap<String, Package>) -> Outcome<()> {
    let kernel = packages.get_mut(KERNEL).ok_or("the source has no solidcore-kernel")?;
    let dependency = |name: &str, is_dev, features| Dependency { name: name.to_owned(), is_dev, features };
    let (edition, features) = (kernel.edition.clone(), kernel.features.clone());
    for name in lower_crates() {
        kernel.deps.push(dependency(name, false, Vec::new()));
        kernel.deps.push(dependency(name, true, vec![cut::TESTS_FEATURE.to_owned()]));
    }
    for (number, name) in lower_crates().iter().enumerate() {
        let package = Package {
            name: (*name).to_owned(),
            description: cut::ABOUT[number].to_owned(),
            edition: edition.clone(),
            folder: PathBuf::new(),
            targets: vec![Target { name: crate_name(name), kind: "lib".to_owned(), path: "src/lib.rs".to_owned() }],
            deps: lower_crates()[..number].iter().map(|name| dependency(name, false, Vec::new())).collect(),
            features: features.clone(),
        };
        packages.insert((*name).to_owned(), package);
    }
    Ok(())
}

/// Writes the crates of the cut beside the kernel, whose folder keeps the tests and what is re-exported.
fn cut_folders(plan: cut::Plan, kernel: &Ported, lower: &mut [&mut Ported], folder: &Path) -> Outcome<()> {
    let mut sources = BTreeMap::new();
    for file in files_below(&folder.join("src"))? {
        let shown = format!("src/{}", file.display());
        if shown.ends_with(".rs") && !shown.starts_with("src/included/") {
            sources.insert(shown.clone(), read(&folder.join(shown))?);
        }
    }
    let beside = folder.parent().ok_or("a crate's folder has a parent")?;
    for (name, files) in cut::CRATES.iter().zip(cut::cut(plan, &sources)?) {
        let folder = beside.join(name);
        for (file, text) in &files {
            write(&folder.join(file), text)?;
        }
        let Some(it) = lower.iter_mut().find(|it| it.package.name == *name) else {
            // Files that the kernel no longer has are gone from its folder too.
            for file in sources.keys().filter(|file| !files.contains_key(*file)) {
                std::fs::remove_file(folder.join(file)).map_err(|error| format!("{file}: {error}"))?;
            }
            continue;
        };
        let names = |dep: &&String| files.values().any(|text| text.contains(&format!("{}::", crate_name(dep))));
        let used = kernel.deps.iter().filter(|dep| !lower_crates().contains(&dep.as_str())).filter(names);
        it.deps.extend(used.cloned());
        write(&folder.join("Cargo.toml"), cargo_manifest(it))?;
        write(&folder.join("BUILD.bazel"), bazel_file(it))?;
    }
    Ok(())
}

/// What to write: every crate of `listed`, or only the `chosen` ones.
pub struct Wanted<'w> {
    pub listed: &'w [String],
    pub chosen: &'w [String],
    /// The kernel as one crate, as tools/cut and its patch need it.
    pub is_whole: bool,
}

pub fn generate(source: &Path, root: &Path, out: &Path, wanted: &Wanted) -> Outcome<()> {
    let mut packages = manifest::packages(source)?;
    let mut plan = cut_plan(root, wanted.is_whole)?;
    let mut listed = wanted.listed.to_vec();
    let mut chosen = wanted.chosen.to_vec();
    if plan.is_some() {
        cut_packages(&mut packages)?;
        let at = listed.iter().position(|name| name == KERNEL).ok_or("crates.txt has no solidcore-kernel")?;
        listed.splice(at..at, lower_crates().iter().map(|name| (*name).to_owned()));
        if chosen.iter().any(|name| lower_crates().contains(&name.as_str())) {
            chosen.push(KERNEL.to_owned());
        }
    }
    let (listed, chosen) = (&listed, &chosen);
    let mut test_features: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for name in listed {
        for dep in packages.get(name).iter().flat_map(|it| &it.deps).filter(|dep| listed.contains(&dep.name)) {
            if !dep.features.is_empty() && !dep.is_dev {
                return Err(format!("{name} asks for features of {}, which has no rule", dep.name));
            }
            test_features.entry(dep.name.clone()).or_default().extend(dep.features.iter().cloned());
        }
    }
    let mut ported = Vec::new();
    for name in listed {
        let package = packages.get(name).ok_or(format!("the source has no crate {name}"))?;
        let (deps, dev_deps) = dependencies(package, listed)?;
        let test_features = test_features.remove(name).unwrap_or_default();
        ported.push(Ported { package, deps, dev_deps, has_doc_tests: false, test_features });
    }
    if let Some(kernel) = ported.iter().position(|it| it.package.name == KERNEL) {
        // The kernel's features are those of the crates below it.
        let features = ported[kernel].test_features.clone();
        ported.iter_mut().filter(|it| is_lower(it)).for_each(|it| it.test_features.extend(features.iter().cloned()));
    }
    if let Some(name) = chosen.iter().find(|name| !listed.contains(name)) {
        return Err(format!("{name} isn't in tools/port/crates.txt"));
    }
    std::thread::scope(|scope| {
        let is_cut = plan.is_some();
        let (mut lower, others): (Vec<_>, Vec<_>) = ported.iter_mut().partition(|it| is_lower(it));
        let wanted = others.into_iter().filter(|it| chosen.contains(&it.package.name));
        let mut crates = Vec::new();
        for it in wanted {
            let cut = if it.package.name == KERNEL { plan.take().map(|plan| (plan, std::mem::take(&mut lower))) } else { None };
            crates.push(scope.spawn(move || crate_folder(it, cut, is_cut, root, out)));
        }
        crates.into_iter().try_for_each(|one| one.join().expect("a crate's thread panicked"))
    })?;
    for it in &mut ported {
        let folder = out.join("crates").join(&it.package.name);
        it.has_doc_tests = folder.join(DOC_TESTS).exists();
        // A crate that wasn't written this time says itself whether it needs this one.
        let manifest = read(&folder.join("Cargo.toml")).unwrap_or_default();
        let (code, tests) = manifest.split_once("[dev-dependencies]").unwrap_or((&manifest, ""));
        if is_lower(it) {
            let (_, deps) = code.split_once("[dependencies]\n").unwrap_or_default();
            it.deps = deps.lines().filter_map(|line| Some(line.split_once(" = ")?.0.to_owned())).collect();
        }
        let named = |only_tests: bool| {
            let part = if only_tests { tests } else { code };
            RULES_OWN.iter().filter(move |name| part.contains(&format!("\n{name} = "))).map(move |name| (*name, only_tests))
        };
        it.needs(&named(false).chain(named(true)).collect());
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
            let text = build_script::expand(&package.folder, read(&package.folder.join(&file))?)?;
            if let Err(error) = rewrite::rewrite(&text) {
                refused += 1;
                println!("{name}/{}: {error}", file.display());
            }
        }
    }
    println!("{files} files, {refused} refused");
    Ok(())
}

/// Prints the parts of every module of the crate in `folder`, for tools/cut/plan.
pub fn units(folder: &Path) -> Outcome<()> {
    for file in files_below(&folder.join("src"))? {
        let shown = format!("src/{}", file.display());
        if shown.ends_with(".rs") {
            let text = read(&folder.join(&shown))?;
            let parsed = syn::parse_file(&text).map_err(|error| format!("{shown}: {error}"))?;
            let found = cut_units::units(&text, &parsed.items).map_err(|error| format!("{shown}: {error}"))?;
            cut_units::print(&text, &found, &cut_units::module_of(&shown), &shown);
        }
    }
    Ok(())
}

const DOC_TESTS: &str = "tests/doc_tests.rs";

/// What tools/port's lists say of single places.
struct Lists {
    not_const: Vec<String>,
    unstable: Vec<String>,
    /// The kernel's methods that the cut makes a trait's, by type and name.
    moved: Vec<(String, String)>,
}

#[derive(Default)]
struct Written {
    /// The support crates that it names, and whether only tests compile it.
    needs: BTreeSet<(&'static str, bool)>,
    doc_tests: Vec<String>,
}

/// Writes one file of a package, by the rules if it is a Rust file.
fn one_file(package: &Package, folder: &Path, file: &Path, is_test: bool, lists: &Lists) -> Outcome<Written> {
    let name = &package.name;
    let shown = file.to_string_lossy();
    let is_left_out = ["Cargo.toml", "clippy.toml", "build.rs"].contains(&shown.as_ref())
        || shown.starts_with("benches/")
        || shown.starts_with("examples/");
    if is_left_out {
        return Ok(Written::default());
    }
    let from = package.folder.join(file);
    if file.extension().is_none_or(|extension| extension != "rs") {
        let bytes = std::fs::read(&from).map_err(|error| format!("{}: {error}", from.display()))?;
        write(&folder.join(file), bytes)?;
        return Ok(Written::default());
    }
    // Two files have CRLF line ends, which rustc reads as LF.
    let text = build_script::expand(&package.folder, read(&from)?.replace("\r\n", "\n"))?;
    let uses_kernel = package.deps.iter().any(|dep| dep.name == "solidcore-kernel" && !dep.is_dev);
    let kernel = match name.as_str() {
        "solidcore-kernel" => "crate",
        _ if uses_kernel => "::solidcore_kernel",
        _ => "::solidcore",
    };
    let about = |list: &[String]| -> Vec<String> {
        let start = format!("{name}/{shown} ");
        list.iter().filter_map(|line| line.strip_prefix(&start)).map(str::to_owned).collect()
    };
    let has = |name: &str| package.name == name || package.deps.iter().any(|dep| dep.name == name);
    // The kernel's own modules import these traits as the plan says.
    let traits = match (name == KERNEL && shown.starts_with("src/"), has(KERNEL), has("solidcore")) {
        (false, true, _) => Some("::solidcore_kernel"),
        (false, false, true) => Some("::solidcore"),
        _ => None,
    };
    let with_methods = |text: String| match traits {
        Some(kernel) => methods_rule::methods(text, &lists.moved, kernel),
        None => Ok(text),
    };
    let mut shared = String::new();
    let new = rewrite::rewrite(&text)
        .and_then(|text| rewrite::drop_const(text, &about(&lists.not_const)))
        .and_then(|text| if is_test { Ok(text) } else { sort_rule::unstable_sorts(text, &about(&lists.unstable)) })
        .and_then(|text| rewrite::catches(&text, is_test))
        .and_then(|text| rewrite::includes(&text, &mut |path, kind| match kind {
            Included::Text => include(&package.folder, folder, file, path),
            Included::Bytes => read_place(&package.folder, folder, path, file),
            Included::Code => read(&wanted(&package.folder, file, path)?),
        }))
        .and_then(|text| rewrite::attribute_handlers(text, kernel))
        .and_then(with_methods)
        .and_then(rewrite::processes)
        .and_then(|text| path_rule::paths(text, &package.folder, file, &mut |from| shared_file(from, folder, file, &with_methods, &mut shared)))
        .map_err(|error| format!("{name}/{shown}: {error}"))?;
    let in_tests = is_test || !shown.starts_with("src/");
    let needs = RULES_OWN
        .iter()
        .filter(|name| [&new, &shared].iter().any(|text| text.contains(&format!("::{name}::"))))
        // In a file of the crate itself, only its tests catch panics.
        .map(|name| (*name, in_tests || *name == "caught"))
        .collect();
    write(&folder.join(path_rule::moved(&shown)), new)?;
    let doc_tests = Vec::new();
    let Some(inside) = shown.strip_prefix("src/") else { return Ok(Written { needs, doc_tests }) };
    let module = inside.trim_end_matches(".rs").trim_end_matches("/mod").replace('/', "::");
    Ok(Written { needs, doc_tests: doc_tests::tests(&text, &module) })
}

/// Writes a crate, and with it those that a cut makes from it.
fn crate_folder(it: &mut Ported, cut: Option<(cut::Plan, Vec<&mut Ported>)>, is_cut: bool, root: &Path, out: &Path) -> Outcome<()> {
    let name = &it.package.name;
    let fresh = out.join(".rk/generate").join(name);
    let folder = fresh.join("crates").join(name);
    if fresh.exists() {
        std::fs::remove_dir_all(&fresh).map_err(|error| error.to_string())?;
    }

    let test_files = audit::test_files(it.package)?;
    let lists = Lists {
        not_const: lines(&root.join("tools/port/not-const.txt"))?,
        unstable: lines(&root.join("tools/port/unstable.txt"))?,
        moved: if is_cut { methods_rule::moved(&read(&root.join("tools/port/cut.txt"))?) } else { Vec::new() },
    };
    let files = files_below(&it.package.folder)?;
    let package = it.package;
    let one = |file: &PathBuf| one_file(package, &folder, file, test_files.contains(file), &lists);
    let mut doc = Vec::new();
    for written in in_parallel(&files, one) {
        let written = written?;
        doc.extend(written.doc_tests);
        it.needs(&written.needs);
    }
    it.has_doc_tests = !doc.is_empty();
    if it.has_doc_tests {
        let text = format!(
            "{NOTICE}//! The examples in the crate's documentation, which Rattle doesn't run by itself.\n\n{}",
            doc.join("\n")
        );
        write(&folder.join(DOC_TESTS), text)?;
    }
    write(&folder.join("Cargo.toml"), cargo_manifest(it))?;
    write(&folder.join("BUILD.bazel"), bazel_file(it))?;
    let patch = |name: &str| root.join("patches").join(format!("{name}.patch"));
    let mut names = vec![name.as_str()];
    if name == KERNEL {
        apply_patch(&patch("solidcore-kernel-whole"), &fresh)?;
    }
    if let Some((plan, mut lower)) = cut {
        cut_folders(plan, it, &mut lower, &folder)?;
        names.extend(lower_crates());
    }
    for name in names {
        // The kernel's own patch is for what the cut leaves in it.
        if is_cut || name != KERNEL {
            apply_patch(&patch(name), &fresh)?;
        }
        replace(&out.join("crates").join(name), &fresh.join("crates").join(name))?;
    }
    std::fs::remove_dir_all(&fresh).map_err(|error| error.to_string())
}

/// Makes a folder hold what `fresh` holds, and touches only the files that differ: a build or a test that
/// runs meanwhile finds the others in their places.
fn replace(folder: &Path, fresh: &Path) -> Outcome<()> {
    let new = files_below(fresh)?;
    for file in &new {
        let (from, to) = (fresh.join(file), folder.join(file));
        let bytes = std::fs::read(&from).map_err(|error| format!("{}: {error}", from.display()))?;
        if std::fs::read(&to).is_ok_and(|old| old == bytes) {
            continue;
        }
        std::fs::create_dir_all(to.parent().unwrap_or(folder)).map_err(|error| error.to_string())?;
        std::fs::rename(&from, &to).map_err(|error| format!("{}: {error}", to.display()))?;
    }
    let kept: BTreeSet<_> = new.into_iter().collect();
    for file in files_below(folder)?.into_iter().filter(|file| !kept.contains(file)) {
        std::fs::remove_file(folder.join(&file)).map_err(|error| format!("{}: {error}", file.display()))?;
    }
    Ok(())
}

/// The file that an `include_str!` or an `include_bytes!` names.
fn wanted(package: &Path, file: &Path, path: &[Option<String>]) -> Outcome<PathBuf> {
    let beside = file.parent().unwrap_or(Path::new(""));
    let mut wanted = if path.first() == Some(&None) { package.to_path_buf() } else { package.join(beside) };
    let words: String = path.iter().flatten().map(String::as_str).collect();
    wanted.push(words.trim_start_matches('/'));
    wanted.canonicalize().map_err(|error| format!("{}: {error}", wanted.display()))
}

/// Copies a file from outside a crate into `root`, a folder of the crate, and gives its place there.
fn copy_in(from: &Path, folder: &Path, root: &Path) -> Outcome<String> {
    // The name of its folder keeps two files of one name apart.
    let name = |path: Option<&std::ffi::OsStr>| path.unwrap_or_default().to_string_lossy().into_owned();
    let place = format!("included/{}/{}", name(from.parent().and_then(Path::file_name)), name(from.file_name()));
    let bytes = std::fs::read(from).map_err(|error| format!("{}: {error}", from.display()))?;
    let to = folder.join(root).join(&place);
    if std::fs::read(&to).is_ok_and(|old| old != bytes) {
        return Err(format!("two files would be {}", to.display()));
    }
    // Another thread may be copying the same file, so it appears there whole.
    let whole = to.with_extension(format!("{:?}", std::thread::current().id()));
    write(&whole, bytes)?;
    std::fs::rename(&whole, &to).map_err(|error| format!("{}: {error}", to.display()))?;
    Ok(place)
}

/// Copies a Rust file of another package that a file of this one compiles, gives its place here, and adds
/// its new text to `shared`.
fn shared_file(
    from: &Path,
    folder: &Path,
    user: &Path,
    rule: &dyn Fn(String) -> Outcome<String>,
    shared: &mut String,
) -> Outcome<PathBuf> {
    let name = |path: Option<&Path>| path.and_then(Path::file_name).unwrap_or_default().to_owned();
    let root = PathBuf::from_iter(user.components().next());
    let place = root.join("included").join(name(from.parent())).join(name(Some(from)));
    let text = rewrite::rewrite(&read(from)?)
        .and_then(|text| rewrite::catches(&text, true))
        .and_then(rule)
        .map_err(|error| format!("{}: {error}", from.display()))?;
    let code = || text.lines().filter(|line| !line.trim_start().starts_with("//"));
    if code().any(|line| ["#[path", "include_str!", "include_bytes!"].iter().any(|word| line.contains(word))) {
        return Err(format!("{} names files itself, which has no rule", from.display()));
    }
    shared.push_str(&text);
    let to = folder.join(&place);
    let whole = to.with_extension(format!("{:?}", std::thread::current().id()));
    write(&whole, text)?;
    std::fs::rename(&whole, &to).map_err(|error| format!("{}: {error}", to.display()))?;
    Ok(place)
}

/// Where a crate finds a file that it reads when it runs, inside its folder.
fn read_place(package: &Path, folder: &Path, path: &[Option<String>], file: &Path) -> Outcome<String> {
    let from = wanted(package, file, path)?;
    let package = package.canonicalize().map_err(|error| error.to_string())?;
    if let Ok(inside) = from.strip_prefix(&package) {
        return Ok(inside.display().to_string());
    }
    Ok(format!("tests/{}", copy_in(&from, folder, Path::new("tests"))?))
}

/// Where a file finds what it includes. A file from outside its crate's root folder is copied into it.
fn include(package: &Path, folder: &Path, file: &Path, path: &[Option<String>]) -> Outcome<String> {
    let beside = file.parent().unwrap_or(Path::new(""));
    let from = wanted(package, file, path)?;
    let package = package.canonicalize().map_err(|error| error.to_string())?;
    // Rattle wants it in the folder of the crate's root: `src` or `tests`.
    let root = PathBuf::from_iter(beside.components().next());
    let depth = path_rule::moved(&file.to_string_lossy()).matches('/').count() - 1;
    if let Ok(inside) = from.strip_prefix(&package).map(|inside| path_rule::moved(&inside.to_string_lossy())) {
        if let Ok(inside) = Path::new(&inside).strip_prefix(&root) {
            return Ok(format!("{}{}", "../".repeat(depth), inside.display()));
        }
    }
    let place = copy_in(&from, folder, &root)?;
    Ok(format!("{}{place}", "../".repeat(depth)))
}

/// Applies a crate's changes that no rule makes, if it has any (tools/port/new-patch.sh).
fn apply_patch(patch: &Path, out: &Path) -> Outcome<()> {
    if !patch.exists() {
        return Ok(());
    }
    let path = std::path::absolute(patch).map_err(|error| error.to_string())?;
    let output = Command::new("patch")
        .args(["--batch", "--forward", "--fuzz=0", "--no-backup-if-mismatch", "-p1", "-i"])
        .arg(&path)
        .current_dir(out)
        .output()
        .map_err(|error| format!("patch: {error}"))?;
    if output.status.success() {
        return Ok(());
    }
    Err(format!("{} doesn't apply:\n{}", path.display(), String::from_utf8_lossy(&output.stdout)))
}

fn cargo_manifest(it: &Ported) -> String {
    let package = it.package;
    let mut text = format!(
        "# Written by tools/port. It lets rustc compile the ported files, to compare with Rattle.\n[package]\nname = {:?}\nversion = \"0.0.0\"\nedition = {:?}\nlicense = \"Apache-2.0\"\npublish = false\nautotests = false\ndescription = {:?}\n",
        package.name, package.edition, package.description
    );
    if !package.features.is_empty() {
        text.push_str("\n[features]\n");
        for feature in &package.features {
            // The crates that the cut makes share the kernel's features.
            let lower: Vec<_> = it.deps.iter().filter(|name| lower_crates().contains(&name.as_str())).collect();
            let given: Vec<_> = lower.iter().map(|name| format!("\"{name}/{feature}\"")).collect();
            let _ = writeln!(text, "{feature} = [{}]", given.join(", "));
        }
    }
    // A crate can be used by the code, and by the tests with more features.
    let is_support = |name: &str| SUPPORT.iter().any(|it| it.0 == name);
    let asks = |dep: &&manifest::Dependency| dep.is_dev && !dep.features.is_empty() && !is_support(&dep.name);
    let features: BTreeMap<&String, &Vec<String>> =
        package.deps.iter().filter(asks).map(|dep| (&dep.name, &dep.features)).collect();
    let dev_deps: BTreeSet<&String> = it.dev_deps.iter().chain(features.keys().copied()).collect();
    for (title, deps) in [("dependencies", it.deps.iter().collect()), ("dev-dependencies", dev_deps)] {
        if !deps.is_empty() {
            let _ = writeln!(text, "\n[{title}]");
        }
        for dep in deps {
            let asked = features.get(dep).filter(|_| title == "dev-dependencies");
            let asked = asked.map_or(String::new(), |features| format!(", features = {features:?}"));
            let _ = writeln!(text, "{dep} = {{ workspace = true{asked} }}");
        }
    }
    let programs = package.targets.iter().filter(|target| target.kind == "test");
    let programs = programs.map(|target| (target.name.as_str(), path_rule::moved(&target.path)));
    for (name, path) in programs.chain(it.has_doc_tests.then(|| ("doc_tests", DOC_TESTS.to_owned()))) {
        let _ = write!(text, "\n[[test]]\nname = {name:?}\npath = {path:?}\n");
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
    for (name, _) in apps(ported) {
        let _ = writeln!(text, "    \"apps/{name}\",");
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

/// The programs whose crates are all there: a scratch tree may hold only some of the crates.
fn apps(ported: &[Ported]) -> impl Iterator<Item = &'static (&'static str, &'static [&'static str])> {
    let is_there = |name: &str| SUPPORT.iter().any(|it| it.0 == name) || ported.iter().any(|it| it.package.name == name);
    APPS.iter().filter(move |(_, deps)| deps.iter().all(|dep| is_there(dep)))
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
                .map(|target| (crate_name(&target.name), path_rule::moved(&target.path)))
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
                "test_features": it.test_features,
                "tests": tests,
                "binaries": of_kind("bin"),
            }),
        );
    }
    for (name, deps) in apps(ported) {
        crates.insert(
            crate_name(name),
            json!({
                "folder": format!("apps/{name}"),
                "root": "src/lib.rs",
                "edition": "2024",
                "deps": deps.iter().map(|dep| crate_name(dep)).collect::<Vec<_>>(),
                "dev_deps": [],
                "tests": {},
                "binaries": { crate_name(name): "src/main.rs" },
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
