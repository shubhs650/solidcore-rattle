// SPDX-License-Identifier: Apache-2.0
//! The parts of a module that the cut into crates moves, each with a name of its own.

use crate::Outcome;
use crate::edit::{range_of, text_of};
use std::collections::BTreeMap;
use std::ops::Range;
use syn::{ImplItem, Item, UseTree};

/// One name that a `use` brings in.
pub struct Leaf {
    /// The path as it is written, with `as NAME` if it has another name here; `…::*` for all names.
    pub path: String,
    pub range: Range<usize>,
}

pub enum Kind {
    /// The names, and the attributes and visibility before `use`.
    Use(Vec<Leaf>),
    /// `mod NAME;`
    File(String),
    /// `mod NAME { … }`: its parts, and where they are.
    Inline(String, Vec<Unit>, Range<usize>),
    /// `impl TYPE { … }`: its parts, and where they are.
    Inherent(Vec<Unit>, Range<usize>),
    /// `macro_rules! NAME { … }`
    Rules(String),
    Other,
}

pub struct Unit {
    /// What names it within its module, such as `fn area`, `impl Curve::length` or `impl Debug for Curve`. A second one of
    /// the same name, for another `cfg`, has `#2` at its end.
    pub key: String,
    /// With its attributes and documentation.
    pub range: Range<usize>,
    /// Where its visibility is, or would be.
    pub visibility: Range<usize>,
    pub kind: Kind,
}

/// The names of a tree whose statement, or whose part of a group, starts at `start`.
fn leaves(tree: &UseTree, before: &str, start: usize, out: &mut Vec<Leaf>) {
    let mut leaf = |path: String, end: usize| out.push(Leaf { path, range: start..end });
    match tree {
        UseTree::Path(path) => leaves(&path.tree, &format!("{before}{}::", path.ident), start, out),
        UseTree::Name(name) => leaf(format!("{before}{}", name.ident), range_of(name).end),
        UseTree::Rename(name) => leaf(format!("{before}{} as {}", name.ident, name.rename), range_of(name).end),
        UseTree::Glob(star) => leaf(format!("{before}*"), range_of(star).end),
        UseTree::Group(group) => group.items.iter().for_each(|it| leaves(it, before, range_of(it).start, out)),
    }
}

/// One space between any two words, so that the layout of the source doesn't matter.
fn plain(text: &str) -> String {
    text.split_whitespace().collect::<Vec<_>>().join(" ")
}

fn whole(attrs: &[syn::Attribute], node: &impl quote::ToTokens) -> Range<usize> {
    let mut range = range_of(node);
    for attr in attrs {
        range.start = range.start.min(range_of(attr).start);
    }
    range
}

/// Where the visibility stands; an empty range before the item's first word if it has none.
fn visibility(vis: &syn::Visibility, attrs: &[syn::Attribute], node: &impl quote::ToTokens) -> Range<usize> {
    let written = range_of(vis);
    if !written.is_empty() {
        return written;
    }
    let before = attrs.iter().filter(|it| matches!(it.style, syn::AttrStyle::Outer));
    let after = before.map(|it| range_of(it).end).max().unwrap_or(0);
    let start = node
        .to_token_stream()
        .into_iter()
        .map(|it| it.span().byte_range().start)
        .filter(|start| *start >= after)
        .min()
        .unwrap_or(after);
    start..start
}

pub struct Names(BTreeMap<String, usize>);

impl Names {
    fn give(&mut self, key: String) -> String {
        let count = self.0.entry(key.clone()).or_default();
        *count += 1;
        if *count == 1 { key } else { format!("{key}#{count}") }
    }
}

fn inside(brace: &syn::token::Brace) -> Range<usize> {
    brace.span.open().byte_range().end..brace.span.close().byte_range().start
}

pub fn units(source: &str, items: &[Item]) -> Outcome<Vec<Unit>> {
    let mut names = Names(BTreeMap::new());
    let mut out = Vec::new();
    let none = || syn::Visibility::Inherited;
    for item in items {
        let (key, attrs, vis, kind) = match item {
            Item::Const(it) => (format!("const {}", it.ident), &it.attrs, it.vis.clone(), Kind::Other),
            Item::Enum(it) => (format!("enum {}", it.ident), &it.attrs, it.vis.clone(), Kind::Other),
            Item::Fn(it) => (format!("fn {}", it.sig.ident), &it.attrs, it.vis.clone(), Kind::Other),
            Item::Static(it) => (format!("static {}", it.ident), &it.attrs, it.vis.clone(), Kind::Other),
            Item::Struct(it) => (format!("struct {}", it.ident), &it.attrs, it.vis.clone(), Kind::Other),
            Item::Trait(it) => (format!("trait {}", it.ident), &it.attrs, it.vis.clone(), Kind::Other),
            Item::Type(it) => (format!("type {}", it.ident), &it.attrs, it.vis.clone(), Kind::Other),
            Item::Use(it) => {
                let mut found = Vec::new();
                let start = if it.leading_colon.is_some() { "::" } else { "" };
                leaves(&it.tree, start, whole(&it.attrs, it).start, &mut found);
                ("use".to_owned(), &it.attrs, it.vis.clone(), Kind::Use(found))
            }
            Item::Mod(it) => {
                let name = it.ident.to_string();
                let kind = match &it.content {
                    Some((brace, items)) => Kind::Inline(name.clone(), units(source, items)?, inside(brace)),
                    None => Kind::File(name.clone()),
                };
                (format!("mod {name}"), &it.attrs, it.vis.clone(), kind)
            }
            Item::Macro(it) => match &it.ident {
                Some(name) => (format!("macro_rules {name}"), &it.attrs, none(), Kind::Rules(name.to_string())),
                None => (format!("{}!", plain(text_of(source, &it.mac.path))), &it.attrs, none(), Kind::Other),
            },
            Item::Impl(it) => {
                let ty = plain(text_of(source, &it.self_ty));
                if let Some((_, path, _)) = &it.trait_ {
                    (format!("impl {} for {ty}", plain(text_of(source, path))), &it.attrs, none(), Kind::Other)
                } else {
                    let mut parts = Vec::new();
                    for part in &it.items {
                        let (name, attrs, vis) = match part {
                            ImplItem::Const(it) => (it.ident.to_string(), &it.attrs, it.vis.clone()),
                            ImplItem::Fn(it) => (it.sig.ident.to_string(), &it.attrs, it.vis.clone()),
                            _ => return Err(format!("impl {ty} has a part that the cut has no rule for")),
                        };
                        parts.push(Unit {
                            key: names.give(format!("impl {ty}::{name}")),
                            range: whole(attrs, part),
                            visibility: visibility(&vis, attrs, part),
                            kind: Kind::Other,
                        });
                    }
                    (format!("impl {ty}"), &it.attrs, none(), Kind::Inherent(parts, inside(&it.brace_token)))
                }
            }
            other => return Err(format!("the cut has no rule for `{}`", plain(text_of(source, other)))),
        };
        out.push(Unit {
            key: names.give(key),
            range: whole(attrs, item),
            visibility: visibility(&vis, attrs, item),
            kind,
        });
    }
    Ok(out)
}

/// Prints each part of a file with its place: module, key, start and end. A `use` has a line for each name.
pub fn print(source: &str, units: &[Unit], module: &str, file: &str) {
    for unit in units {
        let line = |key: &str, range: &Range<usize>| println!("{module}\t{key}\t{file}\t{}\t{}", range.start, range.end);
        match &unit.kind {
            Kind::Use(leaves) => leaves.iter().for_each(|leaf| line(&format!("use {}", leaf.path), &leaf.range)),
            Kind::Inline(name, parts, _) => {
                line(&unit.key, &(unit.range.start..unit.range.start + 1));
                print(source, parts, &if module.is_empty() { name.clone() } else { format!("{module}::{name}") }, file);
            }
            Kind::Inherent(parts, _) => {
                line(&unit.key, &unit.range);
                parts.iter().for_each(|part| line(&part.key, &part.range));
            }
            _ => line(&unit.key, &unit.range),
        }
    }
}

/// The module that a file under `src/` is.
pub fn module_of(file: &str) -> String {
    let inside = file.trim_start_matches("src/").trim_end_matches(".rs");
    if inside == "lib" { String::new() } else { inside.trim_end_matches("/mod").replace('/', "::") }
}
