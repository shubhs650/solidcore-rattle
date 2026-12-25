// SPDX-License-Identifier: Apache-2.0
//! Applies the rules to one file.

use crate::edit::{Edits, indentation, line_start, range_of, text_of};
use crate::{Outcome, error_rule, serde_rule};
use proc_macro2::{TokenStream, TokenTree};
use syn::visit::Visit;
use syn::{Attribute, Data, DeriveInput};

/// The first line of every file that the tool writes.
pub const NOTICE: &str =
    "// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.\n";

/// The derives that Rattle lacks.
struct Wanted {
    serialize: bool,
    deserialize: bool,
    error: bool,
}

struct Rewriter<'s> {
    source: &'s str,
    edits: Edits,
    /// The first refusal, which stops the port.
    failure: Option<String>,
}

pub fn rewrite(source: &str) -> Outcome<String> {
    let file = syn::parse_file(source)
        .map_err(|error| format!("line {}: {error}", error.span().start().line))?;
    let mut rewriter = Rewriter { source, edits: Edits::new(), failure: None };
    rewriter.visit_file(&file);
    if let Some(failure) = rewriter.failure {
        return Err(failure);
    }
    let text = rewriter.edits.apply(source)?;
    Ok(format!("{NOTICE}{}", serde_rule::drop_unused_imports(&text)?))
}

/// The path that an `include_str!` names, if its argument is one text, or a `concat!` of texts and of
/// the crate's folder. `None` stands for the crate's folder.
fn included_path(tokens: TokenStream) -> Option<Vec<Option<String>>> {
    let tokens: Vec<TokenTree> = tokens.into_iter().collect();
    match tokens.as_slice() {
        [TokenTree::Literal(_)] => {
            let text: syn::LitStr = syn::parse2(tokens.into_iter().collect()).ok()?;
            Some(vec![Some(text.value())])
        }
        [TokenTree::Ident(name), TokenTree::Punct(_), TokenTree::Group(group)] if name == "env" => {
            (group.stream().to_string() == "\"CARGO_MANIFEST_DIR\"").then(|| vec![None])
        }
        [TokenTree::Ident(name), TokenTree::Punct(_), TokenTree::Group(group)] if name == "concat" => {
            let parts: Vec<TokenTree> = group.stream().into_iter().collect();
            let mut path = Vec::new();
            for part in parts.split(|token| matches!(token, TokenTree::Punct(it) if it.as_char() == ',')) {
                if !part.is_empty() {
                    path.extend(included_path(part.iter().cloned().collect())?);
                }
            }
            Some(path)
        }
        _ => None,
    }
}

/// Names support/process where a text names the parts of `std::process` that Rattle lacks.
pub fn processes(source: String) -> Outcome<String> {
    const LACKING: &[&str] = &["Child", "ChildStdin", "ChildStdout", "Command", "ExitStatus", "Stdio"];

    struct Uses<'s> {
        source: &'s str,
        edits: Edits,
    }
    impl Uses<'_> {
        fn path(&mut self, path: &syn::Path) {
            let names: Vec<String> = path.segments.iter().map(|it| it.ident.to_string()).collect();
            let names: Vec<&str> = names.iter().map(String::as_str).collect();
            if let ["std", "process", name, ..] = names.as_slice()
                && LACKING.contains(name)
            {
                let start = range_of(&path.segments[0]).start;
                self.edits.replace(start..range_of(&path.segments[1]).end, "::process".to_owned());
            }
        }
    }
    impl Visit<'_> for Uses<'_> {
        fn visit_path(&mut self, path: &syn::Path) {
            syn::visit::visit_path(self, path);
            self.path(path);
        }
        fn visit_item_use(&mut self, item: &syn::ItemUse) {
            let text = text_of(self.source, &item.tree);
            if text == "std::os::unix::process::ExitStatusExt" {
                self.edits.replace(range_of(&item.tree), "::process::ExitStatusExt".to_owned());
            }
            let Some(names) = text.strip_prefix("std::process::") else { return };
            let names = names.trim_start_matches('{').trim_end_matches('}').split(',').map(str::trim);
            let (lacking, kept): (Vec<&str>, Vec<&str>) =
                names.filter(|name| !name.is_empty()).partition(|name| LACKING.contains(name));
            if lacking.is_empty() {
                return;
            }
            let mut new = format!("use ::process::{{{}}};", lacking.join(", "));
            if !kept.is_empty() {
                new += &format!("\nuse std::process::{{{}}};", kept.join(", "));
            }
            self.edits.replace(range_of(&item.use_token).start..range_of(item).end, new);
        }
    }
    if !source.contains("process::") {
        return Ok(source);
    }
    let file = syn::parse_file(&source).map_err(|error| error.to_string())?;
    let mut uses = Uses { source: &source, edits: Edits::new() };
    uses.visit_file(&file);
    uses.edits.apply(&source)
}

/// What becomes of a file that a text includes.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Included {
    /// Rattle reads it when it compiles the crate: the answer is its path as seen from the file.
    Text,
    /// The program reads it when it runs: the answer is its path inside the crate's folder.
    Bytes,
    /// It is code: the answer is that code.
    Code,
}

type Place<'p> = &'p mut dyn FnMut(&[Option<String>], Included) -> Outcome<String>;

/// Rewrites the paths of a text's `include_str!`s, puts the code of its `include!`s in their places, and turns
/// its `include_bytes!`s, which Rattle lacks, into reads of the file. A constant can't be such a read, so it
/// becomes a function.
pub fn includes(source: &str, place: Place<'_>) -> Outcome<String> {
    struct Search<'p> {
        edits: Edits,
        place: Place<'p>,
        /// The constants that became functions.
        functions: Vec<String>,
    }
    impl Search<'_> {
        fn search(&mut self, tokens: TokenStream) -> Outcome<()> {
            let tokens: Vec<TokenTree> = tokens.into_iter().collect();
            let is = |at: usize, text: &str| tokens.get(at).is_some_and(|token| token.to_string() == text);
            for (at, token) in tokens.iter().enumerate() {
                let TokenTree::Group(group) = token else { continue };
                let name = if at >= 2 && is(at - 1, "!") { tokens[at - 2].to_string() } else { String::new() };
                let kind = match name.as_str() {
                    "include" => Included::Code,
                    "include_str" => Included::Text,
                    "include_bytes" => Included::Bytes,
                    _ => {
                        self.search(group.stream())?;
                        continue;
                    }
                };
                let path =
                    included_path(group.stream()).ok_or_else(|| format!("{name}!({}) has no rule", group.stream()))?;
                let new = (self.place)(&path, kind)?;
                let whole = tokens[at - 2].span().byte_range().start..group.span_close().byte_range().end;
                match kind {
                    Included::Text => {
                        let (open, close) = (group.span_open().byte_range(), group.span_close().byte_range());
                        self.edits.replace(open.end..close.start, format!("{new:?}"));
                    }
                    Included::Code => {
                        let end = if is(at + 1, ";") { tokens[at + 1].span().byte_range().end } else { whole.end };
                        self.edits.replace(whole.start..end, new);
                    }
                    Included::Bytes => {
                        let path = format!("/{new}");
                        let read = format!(
                            "{{ static FILE: ::std::sync::OnceLock<Vec<u8>> = ::std::sync::OnceLock::new(); FILE.get_or_init(|| ::std::fs::read(concat!(env!(\"CARGO_MANIFEST_DIR\"), {path:?})).unwrap()).as_slice() }}"
                        );
                        // `const NAME: &[u8] = include_bytes!(..);`
                        if at >= 8 && is(at - 8, "const") && is(at - 6, ":") && is(at - 3, "=") && is(at + 1, ";") {
                            let start = tokens[at - 8].span().byte_range().start;
                            let name = tokens[at - 7].to_string();
                            let end = tokens[at + 1].span().byte_range().end;
                            let text = format!("#[allow(non_snake_case)]\nfn {name}() -> &'static [u8] {read}");
                            self.edits.replace(start..end, text);
                            self.functions.push(name);
                        } else {
                            self.edits.replace(whole, read);
                        }
                    }
                }
            }
            Ok(())
        }

        fn call_functions(&mut self, tokens: TokenStream) {
            let mut before = String::new();
            for token in tokens {
                match &token {
                    TokenTree::Group(group) => self.call_functions(group.stream()),
                    TokenTree::Ident(name) if before != "const" && self.functions.iter().any(|it| name == it) => {
                        self.edits.insert(name.span().byte_range().end, "()".to_owned());
                    }
                    _ => {}
                }
                before = token.to_string();
            }
        }
    }
    if !["include!", "include_str!", "include_bytes!"].iter().any(|name| source.contains(name)) {
        return Ok(source.to_owned());
    }
    let tokens: TokenStream = source.parse().map_err(|error: proc_macro2::LexError| error.to_string())?;
    let mut search = Search { edits: Edits::new(), place, functions: Vec::new() };
    search.search(tokens.clone())?;
    if !search.functions.is_empty() {
        search.call_functions(tokens);
    }
    search.edits.apply(source)
}

/// Writes an impl of `AttributeHandlersBase` beside each `impl AttributeHandlers for`. In Rust one impl gives every
/// such type that trait. Rattle refuses it, since `AttributeHandlers` is what its bound asks for and has
/// it as its supertrait. `kernel` is the path of the crate that has the traits.
pub fn attribute_handlers(source: String, kernel: &str) -> Outcome<String> {
    struct Impls<'s> {
        source: &'s str,
        traits: String,
        edits: Edits,
    }
    impl Visit<'_> for Impls<'_> {
        fn visit_item_impl(&mut self, item: &syn::ItemImpl) {
            syn::visit::visit_item_impl(self, item);
            let Some(of) = item.trait_.as_ref().and_then(|(_, path, _)| path.segments.last()) else { return };
            let start = range_of(&item.impl_token).start;
            if of.ident == "AttributeHandlersBase" {
                self.edits.remove_line(self.source, start..range_of(item).end);
            }
            if of.ident != "AttributeHandlers" {
                return;
            }
            let ty = text_of(self.source, &*item.self_ty);
            let params: Vec<&str> = item.generics.params.iter().map(|it| text_of(self.source, it)).collect();
            let params = if params.is_empty() { String::new() } else { format!("<{}>", params.join(", ")) };
            let bounds = item.generics.where_clause.as_ref().map_or("", |it| text_of(self.source, it));
            let traits = &self.traits;
            let text = format!(
                "impl{params} {traits}::AttributeHandlersBase for {ty} {bounds}{{
    fn clone_box(&self) -> Box<dyn {traits}::AttributeHandlers> {{
        Box::new(self.clone())
    }}
    fn as_any(&self) -> &dyn ::std::any::Any {{
        self
    }}
    fn eq_dyn(&self, other: &dyn {traits}::AttributeHandlers) -> bool {{
        other.as_any().downcast_ref::<Self>().is_some_and(|other| other == self)
    }}
}}
"
            );
            let indent = indentation(self.source, start);
            self.edits.insert(line_start(self.source, start), text.lines().map(|line| format!("{indent}{line}\n")).collect());
        }
    }
    if !source.contains("AttributeHandlers for ") && !source.contains("AttributeHandlersBase for ") {
        return Ok(source);
    }
    let file = syn::parse_file(&source).map_err(|error| error.to_string())?;
    let mut impls = Impls { source: &source, traits: format!("{kernel}::geom::attribute"), edits: Edits::new() };
    impls.visit_file(&file);
    impls.edits.apply(&source)
}

/// Takes the `const` from the functions of these names.
pub fn drop_const(source: String, names: &[String]) -> Outcome<String> {
    let mut text = source;
    for name in names {
        let (old, new) = (format!("const fn {name}("), format!("fn {name}("));
        if !text.contains(&old) {
            return Err(format!("tools/port/not-const.txt names {name}, but there is no such const fn"));
        }
        text = text.replace(&old, &new);
    }
    Ok(text)
}

/// Sends the `catch_unwind`s of test code to `support/caught`. The code of a library keeps `std`'s.
pub fn catches(source: &str, is_test_file: bool) -> Outcome<String> {
    fn search(tokens: TokenStream, in_tests: bool, edits: &mut Edits) {
        let tokens: Vec<TokenTree> = tokens.into_iter().collect();
        let text = |at: Option<usize>| at.and_then(|at| tokens.get(at)).map(ToString::to_string).unwrap_or_default();
        // Whether the item that is being read has `#[cfg(test)]` or `#[test]`.
        let mut only_tests = false;
        for (at, token) in tokens.iter().enumerate() {
            match token {
                TokenTree::Group(group) => {
                    let inside = group.stream().to_string().replace(' ', "");
                    if at > 0 && text(at.checked_sub(1)) == "#" {
                        only_tests |= inside == "cfg(test)" || inside == "test";
                        continue;
                    }
                    search(group.stream(), in_tests || only_tests, edits);
                    if group.delimiter() == proc_macro2::Delimiter::Brace {
                        only_tests = false;
                    }
                }
                TokenTree::Punct(punct) if punct.as_char() == ';' => only_tests = false,
                TokenTree::Ident(ident) if ident == "catch_unwind" && (in_tests || only_tests) => {
                    if !matches!(tokens.get(at + 1), Some(TokenTree::Group(_))) {
                        continue;
                    }
                    let mut start = at;
                    while start >= 3 && text(Some(start - 1)) == ":" && text(Some(start - 2)) == ":" {
                        start -= 3;
                    }
                    let range = tokens[start].span().byte_range().start..ident.span().byte_range().end;
                    edits.replace(range, "::caught::catch_unwind".to_owned());
                }
                _ => {}
            }
        }
    }
    if !source.contains("catch_unwind") {
        return Ok(source.to_owned());
    }
    let tokens: TokenStream = source.parse().map_err(|error: proc_macro2::LexError| error.to_string())?;
    let mut edits = Edits::new();
    search(tokens, is_test_file, &mut edits);
    edits.apply(source)
}

impl Rewriter<'_> {
    fn item(&mut self, attrs: &[Attribute], item: &dyn quote::ToTokens) {
        match self.expand(attrs, item) {
            Ok(()) => {}
            Err(message) => {
                self.failure.get_or_insert(message);
            }
        }
    }

    fn expand(&mut self, attrs: &[Attribute], item: &dyn quote::ToTokens) -> Outcome<()> {
        let tokens = item.to_token_stream();
        let wanted = self.take_derives(attrs)?;
        if !(wanted.serialize || wanted.deserialize || wanted.error) {
            return Ok(());
        }
        let input: DeriveInput = syn::parse2(tokens).map_err(|error| error.to_string())?;
        self.drop_helpers(&input, &wanted);

        let mut impls = Vec::new();
        if wanted.serialize || wanted.deserialize {
            let shape = serde_rule::Container::read(self.source, &input)
                .map_err(|error| format!("{}: {error}", input.ident))?;
            if wanted.serialize {
                impls.push(shape.serialize()?);
            }
            if wanted.deserialize {
                impls.push(shape.deserialize()?);
            }
        }
        if wanted.error {
            impls.extend(error_rule::impls(self.source, &input)?);
        }

        let range = range_of(&input);
        let indent = indentation(self.source, range.start).to_owned();
        let mut text = String::new();
        for block in impls {
            text.push('\n');
            for line in block.lines() {
                text.push('\n');
                if !line.is_empty() {
                    text.push_str(&indent);
                    text.push_str(line);
                }
            }
        }
        self.edits.insert(range.end, text);
        Ok(())
    }

    /// Takes the derives that Rattle lacks out of an item's `#[derive(..)]`s.
    fn take_derives(&mut self, attrs: &[Attribute]) -> Outcome<Wanted> {
        let mut wanted = Wanted { serialize: false, deserialize: false, error: false };
        for attr in attrs.iter().filter(|attr| attr.path().is_ident("derive")) {
            let mut kept = Vec::new();
            let mut found = false;
            attr.parse_nested_meta(|meta| {
                let path = &meta.path;
                let last = path.segments.last().map(|last| last.ident.to_string());
                let is_thiserror = path.segments.len() == 2
                    && path.segments.first().is_some_and(|first| first.ident == "thiserror");
                match last.as_deref() {
                    Some("Serialize") => wanted.serialize = true,
                    Some("Deserialize") => wanted.deserialize = true,
                    // Nothing else in the standard library derives an `Error`.
                    Some("Error") if is_thiserror || path.segments.len() == 1 => wanted.error = true,
                    _ => {
                        kept.push(crate::edit::text_of(self.source, path).to_owned());
                        return Ok(());
                    }
                }
                found = true;
                Ok(())
            })
            .map_err(|error| error.to_string())?;
            if !found {
                continue;
            }
            let range = range_of(attr);
            if kept.is_empty() {
                self.edits.remove_line(self.source, range);
            } else {
                self.edits.replace(range, format!("#[derive({})]", kept.join(", ")));
            }
        }
        Ok(wanted)
    }

    /// Removes the attributes that only those derives read.
    fn drop_helpers(&mut self, input: &DeriveInput, wanted: &Wanted) {
        let mut attrs: Vec<&Attribute> = input.attrs.iter().collect();
        let mut fields = Vec::new();
        match &input.data {
            Data::Struct(data) => fields.extend(&data.fields),
            Data::Enum(data) => {
                for variant in &data.variants {
                    attrs.extend(&variant.attrs);
                    fields.extend(&variant.fields);
                }
            }
            Data::Union(_) => {}
        }
        for field in fields {
            attrs.extend(&field.attrs);
        }
        for attr in attrs {
            let path = attr.path();
            let is_serde = path.is_ident("serde") && (wanted.serialize || wanted.deserialize);
            let is_error = wanted.error
                && ["error", "from", "source"].iter().any(|name| path.is_ident(name));
            if is_serde || is_error {
                self.edits.remove_line(self.source, range_of(attr));
            }
        }
    }
}

impl<'ast> Visit<'ast> for Rewriter<'_> {
    fn visit_item_struct(&mut self, item: &'ast syn::ItemStruct) {
        self.item(&item.attrs, item);
        syn::visit::visit_item_struct(self, item);
    }

    fn visit_item_enum(&mut self, item: &'ast syn::ItemEnum) {
        self.item(&item.attrs, item);
        syn::visit::visit_item_enum(self, item);
    }

    /// Joins an `impl Serialize` that is written by hand to `support/serde`, whose values write themselves to a sink.
    fn visit_item_impl(&mut self, item: &'ast syn::ItemImpl) {
        syn::visit::visit_item_impl(self, item);
        let is_serialize = item.trait_.as_ref().and_then(|(_, path, _)| path.segments.last()).is_some_and(|it| it.ident == "Serialize");
        let Some(first) = item.items.first().filter(|_| is_serialize) else { return };
        let start = range_of(first).start;
        let indent = indentation(self.source, start);
        self.edits.insert(
            line_start(self.source, start),
            format!(
                "{indent}fn to_sink(&self, __sink: &mut dyn ::serde::ser::Sink) -> ::serde::ser::Written {{
{indent}    ::serde::Serialize::serialize(self, ::serde::ser::To(__sink))
{indent}}}

"
            ),
        );
    }
}
