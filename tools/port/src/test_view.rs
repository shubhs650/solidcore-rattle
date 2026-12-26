// SPDX-License-Identifier: Apache-2.0
//! `port test-view`: a copy of a crate in which its tests are ordinary functions.
//!
//! `rattle build` compiles a program quickly, and keeps running between edits, but takes no tests.
//! In the copy, `cfg(test)` holds, the attributes of tests are gone, and each module has an `rk_tests`
//! that lists its tests, so that a plain program can run them. Lines keep their numbers.
//! `tools/rk quick` is what uses it.

use crate::Outcome;
use crate::edit::{Edits, range_of};
use proc_macro2::{TokenStream, TokenTree};
use std::fmt::Write;
use std::path::Path;
use std::str::FromStr;
use syn::{Attribute, Item, Meta};

/// What the root of each copy holds besides its list.
const ROOT: &str = "
pub type RkTest = (&'static str, &'static str, fn());
pub trait RkOutcome { fn check(self); }
impl RkOutcome for () { fn check(self) {} }
impl<E: ::std::fmt::Debug> RkOutcome for ::std::result::Result<(), E> {
    fn check(self) { if let ::std::result::Result::Err(error) = self { ::std::panic!(\"the test returned {error:?}\") } }
}
";

struct View {
    edits: Edits,
    listed: usize,
}

/// Writes the copy of one file.
pub fn write(from: &Path, to: &Path, is_root: bool) -> Outcome<()> {
    let source = std::fs::read_to_string(from).map_err(|error| format!("{}: {error}", from.display()))?;
    let (text, missing) = view(&source, is_root, from).map_err(|error| format!("{}: {error}", from.display()))?;
    if missing > 0 {
        eprintln!("note: macros write {missing} tests in {}, which only `tools/rk test` runs", from.display());
    }
    if let Some(folder) = to.parent() {
        std::fs::create_dir_all(folder).map_err(|error| error.to_string())?;
    }
    std::fs::write(to, text).map_err(|error| format!("{}: {error}", to.display()))
}

/// The copy's text, and how many tests it doesn't list.
fn view(source: &str, is_root: bool, path: &Path) -> Outcome<(String, usize)> {
    let file = syn::parse_file(source).map_err(|error| format!("line {}: {error}", error.span().start().line))?;
    let tokens = TokenStream::from_str(source).map_err(|error| error.to_string())?;
    let mut view = View { edits: Edits::new(), listed: 0 };
    let mut written = 0;
    view.conditions(tokens, &mut written);
    let list = view.module(&file.items, &|module| conditions_within(module, path, is_root))?;
    let root = if is_root { ROOT } else { "" };
    let visible = if is_root { "pub" } else { "pub(crate)" };
    view.edits.insert(source.len(), format!("\n{root}{}", listing(visible, &list)));
    Ok((view.edits.apply(source)?, written - view.listed))
}

fn listing(visible: &str, list: &str) -> String {
    format!("#[allow(dead_code)] {visible} fn rk_tests(all: &mut ::std::vec::Vec<crate::RkTest>) {{ let _ = &all; {list} }}\n")
}

fn is(attr: &Attribute, name: &str) -> bool {
    attr.path().is_ident(name)
}

/// The conditions that the file of `module` begins with: where one doesn't hold, there is no such module. `path` names it.
fn conditions_within(module: &syn::ItemMod, path: &Path, is_root: bool) -> String {
    let Some(folder) = path.parent().filter(|_| module.content.is_none()) else { return String::new() };
    let named = module.attrs.iter().find_map(|attr| match &attr.meta {
        Meta::NameValue(it) if is(attr, "path") => Some(folder.join(literal(&it.value))),
        _ => None,
    });
    let own = if is_root || path.ends_with("mod.rs") { folder.to_owned() } else { path.with_extension("") };
    let name = module.ident.to_string();
    let places = named.map_or_else(|| vec![own.join(format!("{name}.rs")), own.join(&name).join("mod.rs")], |at| vec![at]);
    let source = places.iter().find_map(|at| std::fs::read_to_string(at).ok());
    source.and_then(|text| syn::parse_file(&text).ok()).map_or_else(String::new, |file| conditions_of(&file.attrs))
}

/// The text of a condition that an item has too, in which `test` holds.
fn conditions_of(attrs: &[Attribute]) -> String {
    let mut text = String::new();
    for attr in attrs.iter().filter(|attr| is(attr, "cfg")) {
        if let Meta::List(list) = &attr.meta {
            let _ = write!(text, "#[cfg({})] ", with_test(list.tokens.clone()));
        }
    }
    text
}

fn with_test(tokens: TokenStream) -> TokenStream {
    tokens
        .into_iter()
        .flat_map(|token| match token {
            TokenTree::Ident(ident) if ident == "test" => quote::quote!(all()),
            TokenTree::Group(group) => {
                let mut new = proc_macro2::Group::new(group.delimiter(), with_test(group.stream()));
                new.set_span(group.span());
                TokenTree::Group(new).into()
            }
            other => other.into(),
        })
        .collect()
}

impl View {
    /// Makes `test` hold in each `cfg`, in macros too, and counts the tests.
    fn conditions(&mut self, tokens: TokenStream, written: &mut usize) {
        let tokens: Vec<TokenTree> = tokens.into_iter().collect();
        for (at, token) in tokens.iter().enumerate() {
            let TokenTree::Group(group) = token else { continue };
            let before = |back: usize| at.checked_sub(back).map(|at| tokens[at].to_string()).unwrap_or_default();
            let inside: Vec<TokenTree> = group.stream().into_iter().collect();
            let first = inside.first().map(ToString::to_string).unwrap_or_default();
            let is_attribute = before(1) == "#" || (before(1) == "!" && before(2) == "#");
            if is_attribute && first == "test" && inside.len() == 1 {
                *written += 1;
            }
            let is_condition = (is_attribute && (first == "cfg" || first == "cfg_attr"))
                || (before(1) == "!" && before(2) == "cfg");
            if is_condition {
                self.hold(group.stream());
            } else {
                self.conditions(group.stream(), written);
            }
        }
    }

    fn hold(&mut self, tokens: TokenStream) {
        for token in tokens {
            match token {
                TokenTree::Ident(ident) if ident == "test" => {
                    self.edits.replace(ident.span().byte_range(), "all()".to_owned());
                }
                TokenTree::Group(group) => self.hold(group.stream()),
                _ => {}
            }
        }
    }

    /// Takes the attributes off a module's tests, and gives the statements that list them.
    /// `within` gives the conditions that the file of a module begins with.
    fn module(&mut self, items: &[Item], within: &dyn Fn(&syn::ItemMod) -> String) -> Outcome<String> {
        let mut list = String::new();
        for item in items {
            match item {
                Item::Fn(function) if function.attrs.iter().any(|attr| is(attr, "test")) => {
                    let mut how = String::new();
                    for attr in &function.attrs {
                        if is(attr, "should_panic") {
                            how = format!("panics {}", expected(attr)?);
                        } else if is(attr, "ignore") {
                            how = "ignored".to_owned();
                        } else if !is(attr, "test") {
                            continue;
                        }
                        self.blank(attr);
                    }
                    let name = function.sig.ident.to_string();
                    let shown = name.trim_start_matches("r#");
                    let _ = write!(
                        list,
                        "{}all.push((::std::concat!(::std::module_path!(), \"::{shown}\"), {how:?}, || crate::RkOutcome::check({name}()))); ",
                        conditions_of(&function.attrs)
                    );
                    self.listed += 1;
                }
                Item::Mod(module) => {
                    if let Some((brace, items)) = &module.content {
                        let inner = self.module(items, &|_| String::new())?;
                        let end = brace.span.close().byte_range().start;
                        self.edits.insert(end, format!(" {}", listing("pub(crate)", &inner).trim_end()));
                    }
                    let conditions = conditions_of(&module.attrs) + &within(module);
                    let _ = write!(list, "{conditions}let _ = {}::rk_tests(all); ", module.ident);
                }
                _ => {}
            }
        }
        Ok(list)
    }

    /// Removes an attribute and keeps its line breaks.
    fn blank(&mut self, attr: &Attribute) {
        let range = range_of(attr);
        let (start, end) = (attr.pound_token.span.start().line, attr.bracket_token.span.close().end().line);
        self.edits.replace(range, "\n".repeat(end - start));
    }
}

fn expected(attr: &Attribute) -> Outcome<String> {
    let mut text = String::new();
    match &attr.meta {
        Meta::NameValue(it) => text = literal(&it.value),
        Meta::List(_) => attr
            .parse_nested_meta(|meta| {
                text = literal(&meta.value()?.parse::<syn::Expr>()?);
                Ok(())
            })
            .map_err(|error| error.to_string())?,
        Meta::Path(_) => {}
    }
    Ok(text)
}

fn literal(value: &syn::Expr) -> String {
    match value {
        syn::Expr::Lit(syn::ExprLit { lit: syn::Lit::Str(text), .. }) => text.value(),
        _ => String::new(),
    }
}
