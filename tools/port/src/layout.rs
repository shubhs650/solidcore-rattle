// SPDX-License-Identifier: Apache-2.0
//! Writes the ported crates' folders and the files that describe the build.
//!
//! `graph.json` is what `tools/rk` builds from. The `Cargo.toml`s let `rustc` compile the same
//! files, and the `BUILD.bazel`s are for proved builds.

use crate::manifest::{self, Dependency, Package, Target, crate_name};
use crate::rewrite::{self, Included, NOTICE};
use crate::contracts::{self, Contracts};
use crate::{Outcome, audit, bound_rule, build_script, cut, cut_units, doc_tests, in_parallel, methods_rule, path_rule, same_rule, sort_rule, value_rule};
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

/// The results, or all of the failures, each on its own line: a new commit of upstream has many.
fn all_of<T>(results: impl IntoIterator<Item = Outcome<T>>) -> Outcome<Vec<T>> {
    let (mut good, mut failures) = (Vec::new(), Vec::new());
    for result in results {
        match result {
            Ok(it) => good.push(it),
            Err(failure) => failures.push(failure),
        }
    }
    if failures.is_empty() { Ok(good) } else { Err(failures.join("\n")) }
}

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
    /// The file that Rattle starts from, which isn't rustc's if it has contracts.
    root: Option<String>,
    deps: Vec<String>,
    dev_deps: Vec<String>,
    /// The crates that its contracts and proofs name. rustc isn't told of those that the code doesn't use.
    proof_deps: Vec<String>,
    /// The crates below that a cut makes, if this is one of them or the whole.
    cut: Vec<String>,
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
    // The cut makes it, so the source has no folder for it.
    it.package.folder.as_os_str().is_empty()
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

/// A crate of solidcore's that the port cuts into several.
struct Cut {
    /// Its name, which the last crate of the plan keeps.
    whole: String,
    plan: cut::Plan,
}

impl Cut {
    /// The crates that the cut makes, without the one that keeps the name.
    fn lower(&self) -> &[cut::Made] {
        &self.plan.crates[..self.plan.crates.len() - 1]
    }

    fn names(&self) -> Vec<String> {
        self.lower().iter().map(|it| it.name.clone()).collect()
    }
}

/// The cuts that `tools/port/cuts` describes, but for crates that are asked for whole.
fn cuts(root: &Path, wanted: &Wanted) -> Outcome<Vec<Cut>> {
    let folder = root.join("tools/port/cuts");
    let mut found = Vec::new();
    for file in if folder.exists() { files_below(&folder)? } else { Vec::new() } {
        let whole = file.file_stem().unwrap_or_default().to_string_lossy().into_owned();
        if !(wanted.is_whole && wanted.chosen.contains(&whole)) {
            found.push(Cut { plan: cut::Plan::read(&read(&folder.join(file))?)?, whole });
        }
    }
    Ok(found)
}

/// Adds the packages that a cut makes from one, each of which uses those before it.
fn cut_packages(cut: &Cut, packages: &mut BTreeMap<String, Package>) -> Outcome<()> {
    let whole = packages.get_mut(&cut.whole).ok_or(format!("the source has no {}", cut.whole))?;
    let dependency = |name: &str, is_dev, features| Dependency { name: name.to_owned(), is_dev, features };
    // What a lower crate keeps for tests alone needs the feature, also where the source has none.
    whole.features.entry(cut::TESTS_FEATURE.to_owned()).or_default();
    let (edition, features) = (whole.edition.clone(), whole.features.clone());
    for cut::Made { name, .. } in cut.lower() {
        whole.deps.push(dependency(name, false, Vec::new()));
        whole.deps.push(dependency(name, true, vec![cut::TESTS_FEATURE.to_owned()]));
    }
    for (number, cut::Made { name, about }) in cut.lower().iter().enumerate() {
        let package = Package {
            name: name.clone(),
            description: about.clone(),
            edition: edition.clone(),
            folder: PathBuf::new(),
            targets: vec![Target { name: crate_name(name), kind: "lib".to_owned(), path: "src/lib.rs".to_owned() }],
            deps: cut.lower()[..number].iter().map(|it| dependency(&it.name, false, Vec::new())).collect(),
            features: features.clone(),
        };
        packages.insert(name.clone(), package);
    }
    Ok(())
}

/// Writes the crates of a cut beside the whole, whose folder keeps the tests and what is re-exported.
fn cut_folders(plan: cut::Plan, whole: &Ported, lower: &mut [&mut Ported], folder: &Path) -> Outcome<()> {
    let mut sources = BTreeMap::new();
    for file in files_below(&folder.join("src"))? {
        let shown = format!("src/{}", file.display());
        if shown.ends_with(".rs") && !shown.starts_with("src/included/") {
            sources.insert(shown.clone(), read(&folder.join(shown))?);
        }
    }
    let beside = folder.parent().ok_or("a crate's folder has a parent")?;
    let names: Vec<String> = plan.crates.iter().map(|it| it.name.clone()).collect();
    for (name, files) in names.iter().zip(cut::cut(plan, &sources)?) {
        let folder = beside.join(name);
        for (file, text) in &files {
            write(&folder.join(file), text)?;
        }
        let Some(it) = lower.iter_mut().find(|it| it.package.name == *name) else {
            // Files that the whole no longer has are gone from its folder too.
            for file in sources.keys().filter(|file| !files.contains_key(*file)) {
                std::fs::remove_file(folder.join(file)).map_err(|error| format!("{file}: {error}"))?;
            }
            continue;
        };
        let is_named = |dep: &&String| {
            let own = crate_name(dep);
            files.values().any(|text| text.contains(&format!("{own}::")) || text.contains(&format!("use {own} as ")))
        };
        let used = whole.deps.iter().filter(|dep| !names.contains(dep)).filter(is_named);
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
    /// The chosen crates aren't cut, as tools/cut and the patches before a cut need them.
    pub is_whole: bool,
}

pub fn generate(source: &Path, root: &Path, out: &Path, wanted: &Wanted) -> Outcome<()> {
    let mut packages = manifest::packages(source)?;
    let cuts = cuts(root, wanted)?;
    let mut listed = wanted.listed.to_vec();
    let mut chosen = wanted.chosen.to_vec();
    for cut in &cuts {
        cut_packages(cut, &mut packages)?;
        let at = listed.iter().position(|name| *name == cut.whole).ok_or(format!("crates.txt has no {}", cut.whole))?;
        listed.splice(at..at, cut.names());
        if chosen.iter().any(|name| cut.names().contains(name)) {
            chosen.push(cut.whole.clone());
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
        let contracts = contracts(root, name)?;
        let own_root = package.library().map(|library| match contracts {
            Some(it) if it.files().any(|file| *file == library.path) => with_contracts(&library.path),
            _ => library.path.clone(),
        });
        let cut = cuts.iter().find(|cut| cut.whole == *name || cut.names().contains(name)).map_or(Vec::new(), Cut::names);
        let named = crates_in_proofs(root, name)?;
        let proof_deps = listed.iter().filter(|it| *it != name && named.contains(&crate_name(it))).cloned().collect();
        ported.push(Ported { package, root: own_root, deps, dev_deps, proof_deps, cut, has_doc_tests: false, test_features });
    }
    for cut in &cuts {
        // The features of the whole are those of the crates below it.
        let whole = ported.iter().find(|it| it.package.name == cut.whole);
        let features = whole.map(|it| it.test_features.clone()).unwrap_or_default();
        ported.iter_mut().filter(|it| cut.names().contains(&it.package.name)).for_each(|it| it.test_features.extend(features.iter().cloned()));
    }
    if let Some(name) = chosen.iter().find(|name| !listed.contains(name)) {
        return Err(format!("{name} isn't in tools/port/crates.txt"));
    }
    let moved: Vec<Moved> = cuts.iter().map(|cut| (cut.whole.clone(), cut.plan.moved())).collect();
    let moved = &moved[..];
    std::thread::scope(|scope| {
        let (mut lower, others): (Vec<_>, Vec<_>) = ported.iter_mut().partition(|it| is_lower(it));
        let mut cuts = cuts;
        let wanted = others.into_iter().filter(|it| chosen.contains(&it.package.name));
        let mut crates = Vec::new();
        for it in wanted {
            let cut = cuts.iter().position(|cut| cut.whole == it.package.name).map(|at| {
                let cut = cuts.swap_remove(at);
                let (own, rest) = std::mem::take(&mut lower).into_iter().partition(|it| cut.names().contains(&it.package.name));
                lower = rest;
                (cut.plan, own)
            });
            crates.push(scope.spawn(move || crate_folder(it, cut, moved, root, out)));
        }
        all_of(crates.into_iter().map(|one| one.join().expect("a crate's thread panicked")))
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
    if !wanted.is_whole {
        remove_others(&out.join("crates"), listed)?;
    }
    write(&out.join("graph.json"), graph(&ported)?)?;
    write(&out.join("Cargo.toml"), workspace(&ported))
}

/// Removes the crates that an older list or cut made, and this one doesn't.
fn remove_others(crates: &Path, listed: &[String]) -> Outcome<()> {
    for entry in std::fs::read_dir(crates).map_err(|error| error.to_string())? {
        let folder = entry.map_err(|error| error.to_string())?.path();
        let is_listed = folder.file_name().is_some_and(|name| listed.iter().any(|it| name == it.as_str()));
        let is_generated = read(&folder.join("Cargo.toml")).is_ok_and(|text| text.starts_with(MANIFEST_NOTICE));
        if !is_listed && is_generated {
            std::fs::remove_dir_all(&folder).map_err(|error| format!("{}: {error}", folder.display()))?;
        }
    }
    Ok(())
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

/// The contracts that `contracts/CRATE` adds.
fn contracts(root: &Path, name: &str) -> Outcome<Option<Contracts>> {
    let list = root.join("contracts").join(name).join("clauses.txt");
    if list.exists() { Contracts::read(&lines(&list)?).map(Some) } else { Ok(None) }
}

/// The crates that the statements and proofs in `contracts/CRATE` take something from.
fn crates_in_proofs(root: &Path, name: &str) -> Outcome<BTreeSet<String>> {
    let folder = root.join("contracts").join(name);
    let mut found = BTreeSet::new();
    if !folder.exists() {
        return Ok(found);
    }
    for file in files_below(&folder)? {
        if file.extension().is_some_and(|it| it == "antt") {
            for used in read(&folder.join(file))?.split("Rattle.").skip(1) {
                let end = used.find(|it: char| it != '_' && !it.is_alphanumeric()).unwrap_or(used.len());
                found.insert(used[..end].to_owned());
            }
        }
    }
    Ok(found)
}

/// The name of the file that has a ported file's contracts.
fn with_contracts(file: &str) -> String {
    format!("{}.rt", file.trim_end_matches(".rs"))
}

/// Writes the files with contracts into a crate's folder, with their definitions and proofs.
fn add_contracts(root: &Path, name: &str, folder: &Path) -> Outcome<()> {
    let Some(contracts) = contracts(root, name)? else { return Ok(()) };
    let place = |file: &str, error: String| format!("{name}/{file}: {error}");
    for file in contracts.files() {
        let text = contracts.with_clauses(file, &read(&folder.join(file))?).map_err(|error| place(file, error))?;
        write(&folder.join(with_contracts(file)), text)?;
    }
    for file in contracts.files().filter(|file| *file != "src/lib.rs") {
        let source = folder.join(file);
        let (above, own) = file.rsplit_once('/').ok_or(place(file, "no folder".to_owned()))?;
        let module = own.trim_end_matches(".rs");
        // rustc looks for the modules of a file that a path names beside it, and not in a folder of the module's name.
        // `contracts.files()` has a file before those below it, so none of them has moved yet.
        let below = |name: &str| {
            let is_file = folder.join(above).join(module).join(format!("{name}.rs")).exists();
            Some(if is_file { format!("{module}/{name}.rs") } else { format!("{module}/{name}/mod.rs") })
        };
        if let Some(led) = contracts::lead_all_rustc(&read(&source)?, below).map_err(|error| place(file, error))? {
            write(&source, led)?;
        }
        let (parent, lead) = if above == "src" {
            ("src/lib.rs".to_owned(), contracts::for_rustc(own))
        } else if folder.join(format!("{above}/mod.rs")).exists() {
            (format!("{above}/mod.rs"), contracts::for_rustc(own))
        } else {
            let last = above.rsplit('/').next().unwrap_or(above);
            (format!("{above}.rs"), format!("{last}/{}", contracts::for_rustc(own)))
        };
        // A parent with contracts of its own may have moved already.
        let parent = [folder.join(&parent), folder.join(contracts::for_rustc(&parent))]
            .into_iter()
            .find(|it| it.exists())
            .ok_or(place(file, "no file names the module".to_owned()))?;
        let led = contracts::lead_rustc(&read(&parent)?, module, &lead).map_err(|error| place(file, error))?;
        write(&parent, led)?;
        std::fs::rename(&source, folder.join(contracts::for_rustc(file))).map_err(|error| place(file, error.to_string()))?;
    }
    let own = root.join("contracts").join(name);
    for file in files_below(&own)?.into_iter().filter(|file| file.extension().is_some_and(|it| it == "antt")) {
        write(&folder.join(&file), read(&own.join(&file))?)?;
    }
    Ok(())
}

const DOC_TESTS: &str = "tests/doc_tests.rs";

/// The folder of the examples that must not compile. Cargo takes no file in a folder below `tests` for a test.
const REFUSED: &str = "tests/refused";

/// How the Cargo.toml of each generated crate starts.
const MANIFEST_NOTICE: &str = "# Written by tools/port. It lets rustc compile the ported files, to compare with Rattle.";

/// What tools/port's lists say of single places.
struct Lists {
    not_const: Vec<String>,
    unstable: Vec<String>,
    moved: Vec<Moved>,
}

#[derive(Default)]
struct Written {
    /// The support crates that it names, and whether only tests compile it.
    needs: BTreeSet<(&'static str, bool)>,
    doc_tests: Vec<doc_tests::Example>,
}

/// A crate that is cut, and those of its methods that a trait has now, by type and name.
type Moved = (String, Vec<(String, String)>);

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
    // How the file reaches the traits of each cut. The modules of a crate that is cut import its own as the plan says.
    let mut traits: BTreeMap<String, Vec<(String, String)>> = BTreeMap::new();
    for (whole, moved) in &lists.moved {
        let from = match (name == whole && shown.starts_with("src/"), has(whole), has("solidcore")) {
            (false, true, _) => crate_name(whole),
            (false, false, true) => "solidcore".to_owned(),
            _ => continue,
        };
        traits.entry(from).or_default().extend(moved.iter().cloned());
    }
    let with_methods = |text: String| {
        traits.iter().try_fold(text, |text, (from, moved)| methods_rule::methods(text, moved, &format!("::{from}")))
    };
    let mut shared = String::new();
    let new = rewrite::rewrite(&text)
        .and_then(|text| rewrite::drop_const(text, &about(&lists.not_const)))
        .and_then(|text| if is_test { Ok(text) } else { sort_rule::unstable_sorts(text, &about(&lists.unstable)) })
        .and_then(value_rule::atomics)
        // The harness is never proved, and compares pointers too.
        .and_then(|text| if name == "goldens" { Ok(text) } else { same_rule::addresses(text) })
        .and_then(bound_rule::lifetimes)
        .and_then(bound_rule::lasting)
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
fn crate_folder(it: &mut Ported, cut: Option<(cut::Plan, Vec<&mut Ported>)>, moved: &[Moved], root: &Path, out: &Path) -> Outcome<()> {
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
        moved: moved.to_vec(),
    };
    let files = files_below(&it.package.folder)?;
    let package = it.package;
    let one = |file: &PathBuf| one_file(package, &folder, file, test_files.contains(file), &lists);
    let mut doc = Vec::new();
    for written in all_of(in_parallel(&files, one))? {
        doc.extend(written.doc_tests);
        it.needs(&written.needs);
    }
    let (refused, doc): (Vec<_>, Vec<_>) = doc.into_iter().partition(|example| example.is_refused);
    for example in refused {
        let text = format!("{NOTICE}//! An example in the crate's documentation that must not compile.\n\n{}", example.text);
        write(&folder.join(REFUSED).join(format!("{}.rs", example.name)), text)?;
    }
    it.has_doc_tests = !doc.is_empty();
    if it.has_doc_tests {
        let doc: Vec<_> = doc.into_iter().map(|example| example.text).collect();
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
    // A crate that is cut has a patch for before that, and what is left of it can have one of its own.
    let is_whole = cut.is_none() && root.join("tools/port/cuts").join(format!("{name}.txt")).exists();
    apply_patch(&patch(&format!("{name}-whole")), &fresh)?;
    if let Some((plan, mut lower)) = cut {
        cut_folders(plan, it, &mut lower, &folder)?;
        names.extend(lower.iter().map(|it| it.package.name.as_str()));
    }
    all_of(names.into_iter().map(|name| {
        if !is_whole {
            apply_patch(&patch(name), &fresh)?;
        }
        add_contracts(root, name, &fresh.join("crates").join(name))?;
        replace(&out.join("crates").join(name), &fresh.join("crates").join(name))
    }))?;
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
        "{MANIFEST_NOTICE}\n[package]\nname = {:?}\nversion = \"0.0.0\"\nedition = {:?}\nlicense = \"Apache-2.0\"\npublish = false\nautotests = false\ndescription = {:?}\n",
        package.name, package.edition, package.description
    );
    if !package.features.is_empty() {
        text.push_str("\n[features]\n");
        for (feature, turned_on) in &package.features {
            // The crates that a cut makes share the features of the whole, and what these turn on in others.
            let lower = it.deps.iter().filter(|name| it.cut.contains(name)).map(|name| format!("{name}/{feature}"));
            let is_used = |given: &&String| given.split_once('/').is_none_or(|(dep, _)| it.deps.iter().any(|name| name == dep));
            let given = lower.chain(turned_on.iter().filter(is_used).cloned());
            let given: Vec<_> = given.map(|it| format!("{it:?}")).collect();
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
    if let Some(library) = &it.root {
        let _ = write!(
            text,
            "\nrattle_library(\n    name = {:?},\n    const_eval = True,\n    sliced = True,\n    crate_edition = {:?},\n    crate_env = {{\n        \"CARGO_MANIFEST_DIR\": \"crates/{}\",\n        \"CARGO_PKG_NAME\": {:?},\n        \"CARGO_PKG_VERSION\": \"0.0.0\",\n    }},\n    root = {:?},\n",
            crate_name(&package.name),
            package.edition,
            package.name,
            package.name,
            library,
        );
        let further = it.proof_deps.iter().filter(|name| !it.deps.contains(name));
        let deps: Vec<_> = it.deps.iter().chain(further).cloned().collect();
        let _ = write!(text, "    deps = [\n{}        \"@rattle//library/std\",\n    ],\n", list(&deps));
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
                "root": it.root,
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
