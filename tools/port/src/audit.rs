// SPDX-License-Identifier: Apache-2.0
//! `port audit`: counts in the source what docs/AUDIT.md reports.
//!
//! It counts tokens as the compiler reads them, so nothing in a comment or a text is taken for
//! code, and it tells a crate's tests (files that only its tests compile, and `#[cfg(test)]`
//! modules) from the rest.

use crate::manifest::{self, Package};
use crate::{Outcome, in_parallel};
use proc_macro2::{TokenStream, TokenTree};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::str::FromStr;

/// What is counted: a name, and the tokens that show it. `$group` stands for any one group.
const CONSTRUCTS: &[(&str, &[&str])] = &[
    ("`#[serde(…)]`", &["#[serde"]),
    ("`thiserror`'s `#[error]`", &["#[error"]),
    ("`libm::`", &["libm ::"]),
    ("`spade::`", &["spade ::"]),
    ("`rayon`", &["rayon ::"]),
    ("`flate2` and `miniz_oxide`", &["flate2 ::", "miniz_oxide ::"]),
    ("`catch_unwind`", &["catch_unwind ("]),
    ("`resume_unwind`", &["resume_unwind ("]),
    ("`set_hook`, `take_hook`", &["set_hook (", "take_hook ("]),
    ("`thread_local!`", &["thread_local !"]),
    ("`OnceLock::new`", &["OnceLock :: new"]),
    ("`LazyLock::new`", &["LazyLock :: new"]),
    ("`thread::scope`", &["thread :: scope"]),
    ("`thread::spawn`, `thread::Builder`", &["thread :: spawn", "thread :: Builder"]),
    ("`dyn`", &["dyn"]),
    ("`macro_rules!`", &["macro_rules !"]),
    ("`HashMap`", &["HashMap"]),
    ("`HashSet`", &["HashSet"]),
    ("`BTreeMap`", &["BTreeMap"]),
    ("`BTreeSet`", &["BTreeSet"]),
    ("`sort_unstable`", &["sort_unstable"]),
    ("`sort_unstable_by`, `…_by_key`", &["sort_unstable_by", "sort_unstable_by_key"]),
    ("`select_nth_unstable…`", &["select_nth_unstable", "select_nth_unstable_by", "select_nth_unstable_by_key"]),
    ("`size_of`", &["size_of"]),
    ("`include_str!`", &["include_str !"]),
    ("`include_bytes!`", &["include_bytes !"]),
    ("`env!`, `option_env!`", &["env !", "option_env !"]),
    ("`Command`", &["Command ::"]),
    ("`const N: usize` parameters", &["< const", ", const"]),
    ("`unsafe`", &["unsafe"]),
    ("`async`", &["async"]),
    ("`#[test]`", &["#[test"]),
    ("`#[ignore]`", &["#[ignore"]),
    ("`#[should_panic]`", &["#[should_panic"]),
];

const DERIVES: &[&str] =
    &["Serialize", "Deserialize", "Error", "Debug", "Clone", "Copy", "PartialEq", "Eq", "PartialOrd", "Ord", "Hash", "Default"];

#[derive(Default)]
struct Counts {
    lines: usize,
    found: BTreeMap<String, usize>,
}

impl Counts {
    fn add(&mut self, name: &str, count: usize) {
        *self.found.entry(name.to_owned()).or_default() += count;
    }
    fn get(&self, name: &str) -> usize {
        self.found.get(name).copied().unwrap_or(0)
    }
    fn join(&mut self, other: &Counts) {
        self.lines += other.lines;
        for (name, count) in &other.found {
            self.add(name, *count);
        }
    }
}

/// The tokens in one row. An attribute becomes `#[name`, and the lines that hold a token are kept.
#[derive(Default)]
struct Flat {
    words: Vec<String>,
    lines: BTreeSet<usize>,
}

/// A file that a `mod name;` in this one compiles, and whether only the tests do.
type Child = (String, Option<String>, bool);

struct Reader {
    code: Flat,
    tests: Flat,
    children: Vec<Child>,
}

fn is_punct(token: Option<&TokenTree>, mark: char) -> bool {
    matches!(token, Some(TokenTree::Punct(punct)) if punct.as_char() == mark)
}

fn ident(token: Option<&TokenTree>) -> Option<String> {
    match token {
        Some(TokenTree::Ident(ident)) => Some(ident.to_string().trim_start_matches("r#").to_owned()),
        _ => None,
    }
}

impl Reader {
    fn flat(&mut self, in_tests: bool) -> &mut Flat {
        if in_tests { &mut self.tests } else { &mut self.code }
    }

    fn word(&mut self, in_tests: bool, text: String, token: &TokenTree) {
        let (start, end) = (token.span().start().line, token.span().end().line);
        let flat = self.flat(in_tests);
        flat.words.push(text);
        flat.lines.extend(start..=end);
    }

    fn read(&mut self, stream: TokenStream, in_tests: bool, modules: &[String]) {
        let tokens: Vec<TokenTree> = stream.into_iter().collect();
        let mut at = 0;
        // Of the attributes before the item that comes next.
        let mut only_tests = false;
        let mut path = None;
        while at < tokens.len() {
            let token = &tokens[at];
            if is_punct(Some(token), '#') {
                let inner = usize::from(is_punct(tokens.get(at + 1), '!'));
                if let Some(TokenTree::Group(group)) = tokens.get(at + 1 + inner) {
                    let text = group.stream().to_string().replace(' ', "");
                    let parts: Vec<TokenTree> = group.stream().into_iter().collect();
                    let name = ident(parts.first()).unwrap_or_default();
                    // A doc comment is an attribute to the lexer and no code to a reader.
                    if name != "doc" {
                        only_tests |= inner == 0 && text == "cfg(test)";
                        if name == "path" {
                            path = text.split('"').nth(1).map(str::to_owned);
                        }
                        let in_tests = in_tests || only_tests;
                        self.word(in_tests, format!("#[{name}"), token);
                        for part in parts.into_iter().skip(1) {
                            self.read(part.clone().into(), in_tests, modules);
                        }
                        let end = tokens[at + 1 + inner].clone();
                        let line = end.span().end().line;
                        self.flat(in_tests).lines.insert(line);
                    }
                    at += 2 + inner;
                    continue;
                }
            }
            let is_module = ident(Some(token)).is_some_and(|word| word == "mod");
            if is_module && let Some(name) = ident(tokens.get(at + 1)) {
                let in_tests = in_tests || only_tests;
                self.word(in_tests, "mod".into(), token);
                self.word(in_tests, name.clone(), &tokens[at + 1]);
                match tokens.get(at + 2) {
                    Some(TokenTree::Group(group)) => {
                        let mut inside = modules.to_vec();
                        inside.push(name);
                        self.flat(in_tests).lines.insert(group.span_open().start().line);
                        self.flat(in_tests).lines.insert(group.span_close().end().line);
                        self.read(group.stream(), in_tests, &inside);
                    }
                    _ => {
                        let mut full = modules.to_vec();
                        full.push(name);
                        self.children.push((full.join("/"), path.take(), in_tests));
                    }
                }
                (only_tests, path) = (false, None);
                at += 3;
                continue;
            }
            match token {
                TokenTree::Group(group) => {
                    let in_tests = in_tests || only_tests;
                    let open = match group.delimiter() {
                        proc_macro2::Delimiter::Parenthesis => "(",
                        proc_macro2::Delimiter::Brace => "{",
                        proc_macro2::Delimiter::Bracket => "[",
                        proc_macro2::Delimiter::None => "",
                    };
                    let flat = self.flat(in_tests);
                    flat.words.push(open.into());
                    flat.lines.insert(group.span_open().start().line);
                    flat.lines.insert(group.span_close().end().line);
                    self.read(group.stream(), in_tests, modules);
                    if open == "{" {
                        (only_tests, path) = (false, None);
                    }
                }
                TokenTree::Punct(punct) if punct.as_char() == ':' && is_punct(tokens.get(at + 1), ':') => {
                    self.word(in_tests || only_tests, "::".into(), token);
                    at += 1;
                }
                _ => {
                    self.word(in_tests || only_tests, token.to_string(), token);
                    if is_punct(Some(token), ';') {
                        (only_tests, path) = (false, None);
                    }
                }
            }
            at += 1;
        }
    }
}

fn count(flat: &Flat) -> Counts {
    let mut counts = Counts { lines: flat.lines.len(), ..Counts::default() };
    for (name, shapes) in CONSTRUCTS {
        let mut total = 0;
        for shape in *shapes {
            let shape: Vec<&str> = shape.split(' ').collect();
            total += flat.words.windows(shape.len()).filter(|words| words.iter().eq(shape.iter())).count();
        }
        counts.add(name, total);
    }
    let mut at = 0;
    while at < flat.words.len() {
        if flat.words[at] == "#[derive" {
            at += 1;
            while at < flat.words.len() && !flat.words[at].starts_with("#[") {
                let word = flat.words[at].as_str();
                if DERIVES.contains(&word) {
                    counts.add(&format!("derive({word})"), 1);
                } else if !matches!(word, "(" | "," | "::" | "serde" | "thiserror" | "std" | "fmt" | "cmp" | "hash") {
                    break;
                }
                at += 1;
            }
        } else {
            at += 1;
        }
    }
    counts
}

/// The counts of a file and of all that it compiles.
fn walk(
    path: &Path,
    folder: &Path,
    in_tests: bool,
    seen: &mut BTreeMap<PathBuf, bool>,
    code: &mut Counts,
    tests: &mut Counts,
) -> Outcome<()> {
    if seen.contains_key(path) {
        return Ok(());
    }
    seen.insert(path.to_path_buf(), in_tests);
    let text = std::fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))?;
    let stream = TokenStream::from_str(&text).map_err(|error| format!("{}: {error}", path.display()))?;
    let mut reader = Reader { code: Flat::default(), tests: Flat::default(), children: Vec::new() };
    reader.read(stream, in_tests, &[]);
    // A line that both hold, such as the brace that ends a test module, is counted once.
    let both: Vec<usize> = reader.tests.lines.intersection(&reader.code.lines).copied().collect();
    for line in both {
        reader.code.lines.remove(&line);
    }
    code.join(&count(&reader.code));
    tests.join(&count(&reader.tests));
    for (child, inside, child_in_tests) in child_files(path, folder, reader.children)? {
        walk(&child, &inside, child_in_tests, seen, code, tests)?;
    }
    Ok(())
}

/// The file of each module that a file names, the folder of that one's own modules, and whether only the
/// tests compile it.
fn child_files(path: &Path, folder: &Path, children: Vec<Child>) -> Outcome<Vec<(PathBuf, PathBuf, bool)>> {
    let mut files = Vec::new();
    for (name, given, in_tests) in children {
        let beside = path.parent().unwrap_or(folder);
        // A file that `#[path]` names looks for its own modules beside it, as a `mod.rs` does.
        let is_given = given.is_some();
        let candidates = match given {
            Some(given) => vec![beside.join(&given), folder.join(&given)],
            None => vec![folder.join(format!("{name}.rs")), folder.join(&name).join("mod.rs")],
        };
        let Some(child) = candidates.into_iter().find(|child| child.is_file()) else {
            return Err(format!("{}: no file for `mod {name}`", path.display()));
        };
        let inside = if is_given || child.ends_with("mod.rs") {
            child.parent().unwrap_or(folder).to_path_buf()
        } else {
            child.with_extension("")
        };
        files.push((child, inside, in_tests));
    }
    Ok(files)
}

/// The modules without a body that a file names.
fn children(path: &Path) -> Outcome<Vec<Child>> {
    let text = std::fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))?;
    let stream = TokenStream::from_str(&text).map_err(|error| format!("{}: {error}", path.display()))?;
    let mut reader = Reader { code: Flat::default(), tests: Flat::default(), children: Vec::new() };
    reader.read(stream, false, &[]);
    Ok(reader.children)
}

/// The `.rs` files in a folder, those of `bin/` left out, which Cargo writes.
fn sources(folder: &Path, found: &mut Vec<PathBuf>) -> Outcome<()> {
    for entry in std::fs::read_dir(folder).map_err(|error| format!("{}: {error}", folder.display()))? {
        let path = entry.map_err(|error| error.to_string())?.path();
        if path.is_dir() {
            sources(&path, found)?;
        } else if path.extension().is_some_and(|end| end == "rs") {
            found.push(path);
        }
    }
    Ok(())
}

/// The files, inside a crate's folder, that only its tests compile.
pub fn test_files(package: &Package) -> Outcome<BTreeSet<PathBuf>> {
    let mut files = Vec::new();
    sources(&package.folder, &mut files)?;
    // Reading is most of the work, so it is done on all cores and before the walk.
    let read = in_parallel(&files, |path| children(path));
    let mut known: BTreeMap<PathBuf, Outcome<Vec<Child>>> = files.into_iter().zip(read).collect();
    let mut seen = BTreeMap::new();
    let mut open = Vec::new();
    for target in package.targets.iter().rev() {
        let path = package.folder.join(&target.path);
        let folder = path.parent().unwrap_or(&package.folder).to_path_buf();
        open.push((path, folder, matches!(target.kind.as_str(), "test" | "bench" | "example")));
    }
    while let Some((path, folder, in_tests)) = open.pop() {
        if seen.contains_key(&path) {
            continue;
        }
        let children = known.remove(&path).unwrap_or_else(|| children(&path))?;
        let children = child_files(&path, &folder, children)?;
        open.extend(children.into_iter().rev().map(|(path, folder, only)| (path, folder, in_tests || only)));
        seen.insert(path, in_tests);
    }
    let inside = |path: &Path| Some(path.canonicalize().ok()?.strip_prefix(package.folder.canonicalize().ok()?).ok()?.to_path_buf());
    Ok(seen.iter().filter(|(_, in_tests)| **in_tests).filter_map(|(path, _)| inside(path)).collect())
}

fn crate_counts(package: &Package) -> Outcome<(Counts, Counts)> {
    let (mut code, mut tests) = (Counts::default(), Counts::default());
    let mut seen = BTreeMap::new();
    for target in &package.targets {
        let path = package.folder.join(&target.path);
        let in_tests = matches!(target.kind.as_str(), "test" | "bench" | "example");
        let folder = path.parent().unwrap_or(&package.folder).to_path_buf();
        walk(&path, &folder, in_tests, &mut seen, &mut code, &mut tests)?;
    }
    // The build script of `goldens` writes a `mod` for each of these.
    let units = package.folder.join("src/units");
    if package.name == "goldens" {
        let mut files: Vec<PathBuf> = std::fs::read_dir(&units)
            .map_err(|error| format!("{}: {error}", units.display()))?
            .filter_map(|entry| Some(entry.ok()?.path()))
            .filter(|path| path.extension().is_some_and(|end| end == "rs"))
            .collect();
        files.sort();
        for path in files {
            walk(&path, &units, false, &mut seen, &mut code, &mut tests)?;
        }
    }
    let mut all = Vec::new();
    sources(&package.folder, &mut all)?;
    let seen: BTreeSet<PathBuf> = seen.keys().filter_map(|path| path.canonicalize().ok()).collect();
    for path in all.iter().filter(|path| path.canonicalize().is_ok_and(|path| !seen.contains(&path))) {
        eprintln!("nothing compiles {}", path.display());
    }
    Ok((code, tests))
}

fn thousands(number: usize) -> String {
    let digits = number.to_string();
    let mut text = String::new();
    for (i, digit) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i) % 3 == 0 {
            text.push(',');
        }
        text.push(digit);
    }
    text
}

pub fn audit(source: &Path) -> Outcome<()> {
    let packages = manifest::packages(source)?;
    let mut rows = BTreeMap::new();
    for (name, package) in &packages {
        rows.insert(name.clone(), crate_counts(package)?);
    }
    println!("## Crates\n");
    println!("Lines hold at least one token, so blank lines and comments are left out.\n");
    println!("| Crate | Lines | Lines of tests | `#[test]` | Depends on |\n|---|--:|--:|--:|---|");
    let mut total = (0, 0, 0);
    for (name, (code, tests)) in &rows {
        let deps: Vec<&str> =
            packages[name].deps.iter().filter(|dep| !dep.is_dev).map(|dep| dep.name.as_str()).collect();
        let marked = code.get("`#[test]`") + tests.get("`#[test]`");
        println!("| `{name}` | {} | {} | {} | {} |", thousands(code.lines), thousands(tests.lines), thousands(marked), deps.join(", "));
        if name != "goldens" {
            total = (total.0 + code.lines, total.1 + tests.lines, total.2 + marked);
        }
    }
    println!("| **All but `goldens`** | **{}** | **{}** | **{}** | |", thousands(total.0), thousands(total.1), thousands(total.2));
    let sum = |chosen: &dyn Fn(&str) -> bool| {
        let (mut code, mut tests) = (Counts::default(), Counts::default());
        for (_, row) in rows.iter().filter(|(name, _)| chosen(name)) {
            code.join(&row.0);
            tests.join(&row.1);
        }
        (code, tests)
    };
    let (code, tests) = sum(&|name| name != "goldens");
    let (golden_code, golden_tests) = sum(&|name| name == "goldens");
    println!("\n## Constructs\n");
    println!("| Construct | Code | Tests | `goldens` | Crates whose code has it |\n|---|--:|--:|--:|---|");
    let derives: Vec<String> = DERIVES.iter().map(|name| format!("derive({name})")).collect();
    for name in CONSTRUCTS.iter().map(|(name, _)| *name).chain(derives.iter().map(String::as_str)) {
        let mut holders: Vec<(usize, &str)> = rows
            .iter()
            .filter(|(holder, row)| *holder != "goldens" && row.0.get(name) > 0)
            .map(|(holder, row)| (row.0.get(name), holder.as_str()))
            .collect();
        holders.sort_by(|a, b| b.cmp(a));
        let more = holders.len().saturating_sub(5);
        let mut shown: Vec<String> = holders.iter().take(5).map(|(count, holder)| format!("{holder} {count}")).collect();
        if more > 0 {
            shown.push(format!("{more} more"));
        }
        let label = if name.starts_with('`') { name.to_owned() } else { format!("`{name}`") };
        println!(
            "| {label} | {} | {} | {} | {} |",
            thousands(code.get(name)),
            thousands(tests.get(name)),
            thousands(golden_code.get(name) + golden_tests.get(name)),
            shown.join(", ")
        );
    }
    Ok(())
}
