// SPDX-License-Identifier: Apache-2.0
//! Applies the rules to one file.

use crate::edit::{Edits, indentation, range_of};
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

/// Rewrites the paths of a text's `include_str!`s. `place` gives the new path for the parts of one.
pub fn includes(source: &str, place: &mut dyn FnMut(&[Option<String>]) -> Outcome<String>) -> Outcome<String> {
    fn search(
        tokens: TokenStream,
        edits: &mut Edits,
        place: &mut dyn FnMut(&[Option<String>]) -> Outcome<String>,
    ) -> Outcome<()> {
        let tokens: Vec<TokenTree> = tokens.into_iter().collect();
        for (at, token) in tokens.iter().enumerate() {
            let TokenTree::Group(group) = token else { continue };
            let is_include = at >= 2
                && matches!(&tokens[at - 1], TokenTree::Punct(it) if it.as_char() == '!')
                && matches!(&tokens[at - 2], TokenTree::Ident(it) if it == "include_str");
            if !is_include {
                search(group.stream(), edits, place)?;
                continue;
            }
            let path = included_path(group.stream())
                .ok_or_else(|| format!("include_str!({}) has no rule", group.stream()))?;
            let (open, close) = (group.span_open().byte_range(), group.span_close().byte_range());
            edits.replace(open.end..close.start, format!("{:?}", place(&path)?));
        }
        Ok(())
    }
    if !source.contains("include_str!") {
        return Ok(source.to_owned());
    }
    let tokens: TokenStream = source.parse().map_err(|error: proc_macro2::LexError| error.to_string())?;
    let mut edits = Edits::new();
    search(tokens, &mut edits, place)?;
    edits.apply(source)
}

/// Sends the `catch_unwind`s of test code to `support/caught`. The code of a library keeps `std`'s.
pub fn catches(source: &str, is_test_file: bool) -> Outcome<String> {
    fn search(tokens: TokenStream, in_tests: bool, edits: &mut Edits) {
        let tokens: Vec<TokenTree> = tokens.into_iter().collect();
        let text = |at: Option<usize>| at.and_then(|at| tokens.get(at)).map(ToString::to_string).unwrap_or_default();
        // Whether the item that is being read has `#[cfg(test)]`.
        let mut only_tests = false;
        for (at, token) in tokens.iter().enumerate() {
            match token {
                TokenTree::Group(group) => {
                    let inside = group.stream().to_string().replace(' ', "");
                    if at > 0 && text(at.checked_sub(1)) == "#" {
                        only_tests |= inside == "cfg(test)";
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
}
