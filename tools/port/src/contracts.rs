// SPDX-License-Identifier: Apache-2.0
//! Adds this project's contracts to ported functions.
//!
//! A `.rs` file can't hold a contract. So a file that `contracts/CRATE/clauses.txt` names is written twice: as a `.rt` file
//! in the Rust dialect with the clauses, for Rattle, and as it was, for rustc. The crate also gets the `specs/` and
//! `proofs/` of `contracts/CRATE`.
//!
//! Rattle takes two files for one module as an error, so rustc's is `NAME.rustc.rs`, and the `mod` above names it on a
//! condition that only rustc meets. A crate's root needs neither: each build names its own.
//!
//! In `clauses.txt`, a line that ends in `.rs` names a file, and each line below it is `FUNCTION: CLAUSE`. A function of an
//! impl is `TYPE::NAME`, or `TRAIT for TYPE::NAME`, and one inside another function is `OUTER::NAME`. `TRAIT for TYPE: ghost
//! NAME = { .. };` gives the trait's contract its meaning for that type. A line `use PATH;` is added above the file's items.
//!
//! `TRAIT: ghost NAME: { TYPE };` gives a trait a word for its contracts, and `TRAIT::NAME: CLAUSE` a clause to one of its
//! methods. An impl that a macro writes has its meaning of the word in `specs/Impls.antt`.
//!
//! A parameter that is a pattern, like `[x, y, z]: Box3`, becomes `parameter_1`, and the body takes it apart: a clause needs its name.
//!
//! A `.rt` file sees little of `core`, so there `core::PATH` is `std::PATH`.
//!
//! What only WebAssembly has is left out of the `.rt` file, where the one condition is `cfg(test)`. The file for rustc keeps it.

use crate::Outcome;
use crate::edit::{Edits, range_of, text_of};
use proc_macro2::{LexError, Spacing, TokenStream, TokenTree};
use quote::ToTokens;
use std::collections::BTreeMap;
use std::ops::Range;
use std::path::Path;
use syn::spanned::Spanned;
use syn::visit::Visit;
use syn::{ImplItem, Item, Stmt, TraitItem};

/// Rattle fixes that no `target_feature` holds, and rustc has this one on each x86-64 target.
const ONLY_RUSTC: &str = "target_feature = \"sse2\"";

/// The clauses of each file, by function, in the order of the list. Its `use` lines have no function's name.
pub struct Contracts(BTreeMap<String, Vec<(String, String)>>);

impl Contracts {
    pub fn read(lines: &[String]) -> Outcome<Contracts> {
        let mut files: BTreeMap<String, Vec<(String, String)>> = BTreeMap::new();
        let mut current = None;
        for line in lines {
            if line.ends_with(".rs") {
                current = Some(files.entry(line.clone()).or_default());
                continue;
            }
            let file = current.as_mut().ok_or(format!("no file is named above {line}"))?;
            if line.starts_with("use ") {
                file.push((String::new(), line.clone()));
                continue;
            }
            // `::` belongs to the function's name.
            let (function, clause) = line.split_once(": ").ok_or(format!("no `FUNCTION: CLAUSE`: {line}"))?;
            file.push((function.to_owned(), clause.trim().to_owned()));
        }
        Ok(Contracts(files))
    }

    pub fn files(&self) -> impl Iterator<Item = &String> {
        self.0.keys()
    }

    /// The `.rt` file for one of the files.
    pub fn with_clauses(&self, file: &str, source: &str) -> Outcome<String> {
        let mut clauses: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
        for (function, clause) in self.0.get(file).into_iter().flatten() {
            clauses.entry(function).or_default().push(clause);
        }
        let parsed = syn::parse_file(source).map_err(|error| error.to_string())?;
        let mut edits = Edits::new();
        let left_out = only_wasm(&parsed);
        for name in names_of_core(source.parse().map_err(|error: LexError| error.to_string())?) {
            if !left_out.iter().any(|range| range.contains(&name.start)) {
                edits.replace(name, "std".to_owned());
            }
        }
        for range in left_out {
            // The blank line below it goes too.
            let below = &source[range.end..];
            let blank = below.starts_with("\n\n") && source[..range.start].ends_with("\n\n");
            edits.remove_line(source, range.start..range.end + usize::from(blank));
        }
        if let (Some(uses), Some(first)) = (clauses.remove(""), parsed.items.first()) {
            edits.insert(first.span().byte_range().start, format!("{}\n\n", uses.join("\n")));
        }
        let mut ghosts = Vec::new();
        let mut add = |name: &str, signature: &syn::Signature, block: &syn::Block| {
            let Some(clauses) = clauses.remove(name) else { return };
            let inside = block.brace_token.span.open().byte_range().end;
            for (number, pattern) in patterns(signature) {
                edits.replace(range_of(pattern), format!("parameter_{number}"));
                edits.insert(inside, format!("\n    let {} = parameter_{number};", text_of(source, pattern)));
            }
            let brace = block.brace_token.span.open().byte_range().start;
            let end = source[..brace].trim_end().len();
            // The line of the closing brace starts as the function's does.
            let close = block.brace_token.span.close().byte_range().start;
            let line = &source[source[..close].rfind('\n').map_or(0, |at| at + 1)..];
            let indent = &line[..line.len() - line.trim_start_matches(' ').len()];
            let lines: String = clauses.iter().map(|clause| format!("\n{indent}    {clause}")).collect();
            edits.replace(end..brace, format!("{lines}\n{indent}"));
        };
        // Those of a trait's method that has no body stand before its semicolon.
        let mut bare = Vec::new();
        for item in &parsed.items {
            match item {
                Item::Trait(it) => {
                    ghosts.extend(it.items.first().map(|first| (it.ident.to_string(), first.span().byte_range().start)));
                    for inner in &it.items {
                        if let TraitItem::Fn(function) = inner {
                            let name = format!("{}::{}", it.ident, function.sig.ident);
                            match (&function.default, function.semi_token) {
                                (Some(block), _) => add(&name, &function.sig, block),
                                (None, Some(end)) => bare.push((name, end.span.byte_range().start)),
                                (None, None) => {}
                            }
                        }
                    }
                }
                Item::Fn(it) => {
                    add(&it.sig.ident.to_string(), &it.sig, &it.block);
                    for statement in &it.block.stmts {
                        if let Stmt::Item(Item::Fn(inner)) = statement {
                            add(&format!("{}::{}", it.sig.ident, inner.sig.ident), &inner.sig, &inner.block);
                        }
                    }
                }
                Item::Impl(it) => {
                    let of = it.trait_.as_ref().map_or(String::new(), |(_, path, _)| format!("{} for ", text_of(source, path)));
                    let of = format!("{of}{}", text_of(source, &it.self_ty));
                    ghosts.extend(it.items.first().map(|first| (of.clone(), first.span().byte_range().start)));
                    for inner in &it.items {
                        if let ImplItem::Fn(function) = inner {
                            add(&format!("{of}::{}", function.sig.ident), &function.sig, &function.block);
                        }
                    }
                }
                _ => {}
            }
        }
        for (name, end) in bare {
            for clause in clauses.remove(name.as_str()).into_iter().flatten() {
                edits.insert(end, format!("\n        {clause}"));
            }
        }
        for (name, start) in ghosts {
            for line in clauses.remove(name.as_str()).into_iter().flatten() {
                edits.insert(start, format!("{line}\n    "));
            }
        }
        if let Some(name) = clauses.keys().next() {
            return Err(format!("contracts name {name}, which {file} doesn't have"));
        }
        // Below the notice, which is the first line.
        let start = source.find('\n').map_or(source.len(), |at| at + 1);
        edits.insert(start, "#![dialect(Rust)]\n".to_owned());
        edits.apply(source)
    }
}

/// Each `core` that starts a path.
fn names_of_core(tokens: TokenStream) -> Vec<Range<usize>> {
    let (mut found, mut is_in_path) = (Vec::new(), false);
    let mut tokens = tokens.into_iter().peekable();
    while let Some(token) = tokens.next() {
        let is_colon = |token: &TokenTree| matches!(token, TokenTree::Punct(sign) if sign.as_char() == ':' && sign.spacing() == Spacing::Joint);
        match &token {
            TokenTree::Group(group) => found.extend(names_of_core(group.stream())),
            TokenTree::Ident(name) if !is_in_path && *name == "core" && tokens.peek().is_some_and(is_colon) => {
                found.push(name.span().byte_range());
            }
            _ => {}
        }
        // The first sign of `::` is joined to the second. A single `:` ends no path before it.
        is_in_path = is_colon(&token) || is_in_path && matches!(&token, TokenTree::Punct(sign) if sign.as_char() == ':');
    }
    found
}

/// The parameters that are taken apart where they stand, counted from 1. Rattle wants a name for each one beside a clause.
fn patterns(signature: &syn::Signature) -> impl Iterator<Item = (usize, &syn::Pat)> {
    (1..).zip(&signature.inputs).filter_map(|(number, input)| match input {
        syn::FnArg::Typed(input) if !matches!(&*input.pat, syn::Pat::Ident(_) | syn::Pat::Wild(_)) => Some((number, &*input.pat)),
        _ => None,
    })
}

/// The items and statements that only a build for WebAssembly has. A `.rt` file refuses their condition.
fn only_wasm(file: &syn::File) -> Vec<Range<usize>> {
    struct Found(Vec<Range<usize>>);
    impl<'a> Visit<'a> for Found {
        fn visit_item(&mut self, item: &'a Item) {
            if is_only_wasm(item) {
                self.0.push(range_of(item));
            } else {
                syn::visit::visit_item(self, item);
            }
        }

        fn visit_stmt(&mut self, statement: &'a Stmt) {
            if !matches!(statement, Stmt::Item(_)) && is_only_wasm(statement) {
                self.0.push(range_of(statement));
            } else {
                syn::visit::visit_stmt(self, statement);
            }
        }
    }
    let mut found = Found(Vec::new());
    found.visit_file(file);
    found.0
}

/// Whether one of the attributes that it starts with is `#[cfg(target_arch = "wasm32")]`.
fn is_only_wasm(node: &impl ToTokens) -> bool {
    let mut tokens = node.to_token_stream().into_iter();
    while let (Some(TokenTree::Punct(sign)), Some(TokenTree::Group(attribute))) = (tokens.next(), tokens.next()) {
        if sign.as_char() != '#' {
            return false;
        }
        let text: String = attribute.stream().to_string().split_whitespace().collect();
        if text == "cfg(target_arch=\"wasm32\")" {
            return true;
        }
    }
    false
}

/// Checks the files below a folder that people write twice: `NAME.rustc.rs` has to be `NAME.rt` without its clauses, each of
/// which has a line of its own.
pub fn compare_handwritten(folder: &Path) -> Outcome<()> {
    let read = |path: &Path| std::fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()));
    for entry in std::fs::read_dir(folder).map_err(|error| format!("{}: {error}", folder.display()))? {
        let path = entry.map_err(|error| error.to_string())?.path();
        if path.is_dir() {
            compare_handwritten(&path)?;
        } else if let Some(name) = path.to_str().and_then(|path| path.strip_suffix(".rustc.rs"))
            && without_clauses(&read(format!("{name}.rt").as_ref())?) != read(&path)?
        {
            return Err(format!("{} is not {name}.rt without its clauses", path.display()));
        }
    }
    Ok(())
}

fn without_clauses(source: &str) -> String {
    let mut lines: Vec<String> = Vec::new();
    let mut is_below_clause = false;
    for line in source.lines().filter(|line| *line != "#![dialect(Rust)]") {
        let is_clause = ["ensures ", "requires "].iter().any(|word| line.trim_start().starts_with(word));
        match lines.last_mut() {
            _ if is_clause => {}
            Some(last) if is_below_clause && line.trim() == "{" => last.push_str(" {"),
            _ => lines.push(line.to_owned()),
        }
        is_below_clause = is_clause;
    }
    lines.join("\n") + "\n"
}

/// The file that rustc reads in place of one with contracts.
pub fn for_rustc(file: &str) -> String {
    format!("{}.rustc.rs", file.trim_end_matches(".rs"))
}

/// Has a file's `mod NAME;` lead rustc to `path`, which starts from the file's own folder.
pub fn lead_rustc(source: &str, name: &str, path: &str) -> Outcome<String> {
    lead_all_rustc(source, |module| (module == name).then(|| path.to_owned())).and_then(|led| led.ok_or(format!("no `mod {name};`")))
}

/// The same for each `mod NAME;` that has a path; nothing if there is none.
pub fn lead_all_rustc(source: &str, path: impl Fn(&str) -> Option<String>) -> Outcome<Option<String>> {
    let parsed = syn::parse_file(source).map_err(|error| error.to_string())?;
    let mut edits = Edits::new();
    let mut found = false;
    for item in &parsed.items {
        let Item::Mod(it) = item else { continue };
        let Some(path) = path(&it.ident.to_string()).filter(|_| it.content.is_none()) else { continue };
        let lead = format!("#[cfg_attr({ONLY_RUSTC}, path = {path:?})]");
        match it.attrs.iter().find(|attribute| attribute.path().is_ident("cfg_attr") && text_of(source, *attribute).contains(ONLY_RUSTC)) {
            Some(old) => edits.replace(range_of(old), lead),
            None => edits.insert(it.span().byte_range().start, format!("{lead}\n")),
        }
        found = true;
    }
    if found { edits.apply(source).map(Some) } else { Ok(None) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_traits_clauses_stand_in_the_trait() {
        let lines = [
            "src/ids.rs",
            "Id: ghost number: { Self → ℕ };",
            "Id::index: ensures { result ≡ number self }",
            "Id for Face: ghost number = { λ id. id.field-0 };",
            "first: ensures { result ≡ 0 }",
        ];
        let source = "// notice\npub trait Id {\n    fn index(self) -> usize;\n}\n\nimpl Id for Face {\n    fn index(self) -> usize {\n        \
                      self.0\n    }\n}\n\nfn first() -> usize {\n    0\n}\n";
        let with = "// notice\n#![dialect(Rust)]\npub trait Id {\n    ghost number: { Self → ℕ };\n    fn index(self) -> usize\n        \
                    ensures { result ≡ number self };\n}\n\nimpl Id for Face {\n    ghost number = { λ id. id.field-0 };\n    \
                    fn index(self) -> usize {\n        self.0\n    }\n}\n\nfn first() -> usize\n    ensures { result ≡ 0 }\n{\n    0\n}\n";
        let contracts = Contracts::read(&lines.map(str::to_owned)).unwrap();
        assert_eq!(contracts.with_clauses("src/ids.rs", source).unwrap(), with);
        assert!(contracts.with_clauses("src/ids.rs", "// notice\nfn first() {}\n").is_err());
    }

    #[test]
    fn a_file_written_by_hand_loses_only_its_clauses() {
        let with = "// licence\n#![dialect(Rust)]\nfn two() -> u32\n    ensures { result ≡ 2 }\n{\n    2\n}\n\nfn f() {\n    {\n    }\n}\n";
        assert_eq!(without_clauses(with), "// licence\nfn two() -> u32 {\n    2\n}\n\nfn f() {\n    {\n    }\n}\n");
    }

    #[test]
    fn a_pattern_beside_a_clause_becomes_a_name() {
        let contracts = Contracts::read(&["src/a.rs", "dot: ensures { IsDot parameter_1 b result }"].map(str::to_owned)).unwrap();
        let source = "// notice\npub fn dot([x, y]: Two, b: Two) -> f64 {\n    x * b[0] + y * b[1]\n}\nfn sum([x, y]: Two) -> f64 {\n    x + y\n}\n";
        let with = "// notice\n#![dialect(Rust)]\npub fn dot(parameter_1: Two, b: Two) -> f64\n    ensures { IsDot parameter_1 b result }\n{\n    \
                    let [x, y] = parameter_1;\n    x * b[0] + y * b[1]\n}\nfn sum([x, y]: Two) -> f64 {\n    x + y\n}\n";
        assert_eq!(contracts.with_clauses("src/a.rs", source).unwrap(), with);
    }

    #[test]
    fn modules_below_a_file_that_a_path_names_have_paths_too() {
        let source = "// notice\nmod a {\n    fn f() {}\n}\nmod b;\n/// Said of c.\npub mod c;\n";
        let below = |name: &str| Some(format!("brep/{name}.rs"));
        let led = lead_all_rustc(source, below).unwrap().unwrap();
        assert!(led.contains("#[cfg_attr(target_feature = \"sse2\", path = \"brep/b.rs\")]\nmod b;"));
        assert!(led.contains("path = \"brep/c.rs\")]"));
        assert!(!led.contains("brep/a.rs"));
        // A file whose own contracts move it later changes the path that is there.
        let moved = lead_rustc(&led, "b", "brep/b.rustc.rs").unwrap();
        assert!(moved.contains("path = \"brep/b.rustc.rs\"") && !moved.contains("brep/b.rs"));
        assert_eq!(moved.matches("cfg_attr").count(), 2);
        assert_eq!(lead_all_rustc("mod a {}\n", below).unwrap(), None);
        assert!(lead_rustc(source, "d", "d.rustc.rs").is_err());
    }

    #[test]
    fn core_is_named_std_where_a_path_starts_with_it() {
        let contracts = Contracts::read(&["src/a.rs".to_owned()]).unwrap();
        let source = "// notice\nuse core::fmt;\nfn f(core: my::core::Of) -> ::core::ops::Range<usize> { core.g(\"core::fmt\") }\n";
        let with = "// notice\n#![dialect(Rust)]\nuse std::fmt;\nfn f(core: my::core::Of) -> ::core::ops::Range<usize> { core.g(\"core::fmt\") }\n";
        assert_eq!(contracts.with_clauses("src/a.rs", source).unwrap(), with);
    }
}
