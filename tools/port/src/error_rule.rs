// SPDX-License-Identifier: Apache-2.0
//! Writes out what `#[derive(thiserror::Error)]` stands for: `Display`, `Error` and `From`.

use crate::Outcome;
use crate::edit::text_of;
use proc_macro2::{TokenStream, TokenTree};
use std::fmt::Write;
use syn::parse::{ParseStream, Parser};
use syn::{Attribute, Data, DeriveInput, Fields, GenericParam, LitStr};

/// One struct, or one variant of an enum.
struct Case<'a> {
    /// The path that a pattern starts with.
    path: String,
    message: Message,
    fields: &'a Fields,
}

enum Message {
    /// The error is its only field's.
    Transparent,
    Format { text: String, arguments: Vec<String> },
}

impl Message {
    fn names(&self, name: &str) -> bool {
        match self {
            Message::Transparent => true,
            Message::Format { text, arguments } => {
                mentioned(text).iter().any(|it| it == name) || arguments.iter().any(|argument| mentions(argument, name))
            }
        }
    }
}

fn has(attrs: &[Attribute], name: &str) -> bool {
    attrs.iter().any(|attr| attr.path().is_ident(name))
}

/// What a pattern calls a field.
fn binding(position: usize, field: &syn::Field) -> String {
    field.ident.as_ref().map_or_else(|| format!("__{position}"), ToString::to_string)
}

impl Case<'_> {
    fn pattern(&self, is_bound: impl Fn(&str) -> bool) -> String {
        match self.fields {
            Fields::Unit => self.path.clone(),
            Fields::Unnamed(fields) => {
                let names: Vec<String> = (0..fields.unnamed.len())
                    .map(|i| format!("__{i}"))
                    .map(|name| if is_bound(&name) { name } else { "_".to_owned() })
                    .collect();
                if names.iter().all(|name| name == "_") {
                    format!("{}(..)", self.path)
                } else {
                    format!("{}({})", self.path, names.join(", "))
                }
            }
            Fields::Named(fields) => {
                let names: Vec<String> = fields
                    .named
                    .iter()
                    .enumerate()
                    .map(|(i, field)| binding(i, field))
                    .filter(|name| is_bound(name))
                    .collect();
                if names.is_empty() {
                    format!("{} {{ .. }}", self.path)
                } else if names.len() == fields.named.len() {
                    format!("{} {{ {} }}", self.path, names.join(", "))
                } else {
                    format!("{} {{ {}, .. }}", self.path, names.join(", "))
                }
            }
        }
    }

    /// The types of the fields that the message shows.
    fn shown(&self, source: &str) -> Vec<String> {
        let fields = self.fields.iter().enumerate();
        fields
            .filter(|(i, field)| self.message.names(&binding(*i, field)))
            .map(|(_, field)| text_of(source, &field.ty).to_owned())
            .collect()
    }

    /// The field that holds the error's cause.
    fn source(&self) -> Option<String> {
        self.fields.iter().enumerate().find_map(|(i, field)| {
            let is_source = has(&field.attrs, "source")
                || has(&field.attrs, "from")
                || field.ident.as_ref().is_some_and(|ident| ident == "source");
            is_source.then(|| binding(i, field))
        })
    }
}

/// `{0}` as `{__0}`, since a tuple's fields are bound by these names.
fn name_positions(text: &str) -> String {
    let mut named = String::new();
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        named.push(c);
        if c != '{' {
            continue;
        }
        match chars.peek() {
            Some('{') => named.extend(chars.next()),
            Some('0'..='9') => named.push_str("__"),
            _ => {}
        }
    }
    named
}

/// The names that the text's placeholders mention.
fn mentioned(text: &str) -> Vec<String> {
    let mut names = Vec::new();
    let mut rest = text.replace("{{", "");
    while let Some(start) = rest.find('{') {
        let inside = rest[start + 1..].to_owned();
        let end = inside.find('}').unwrap_or(inside.len());
        let name = inside[..end].split(':').next().unwrap_or_default();
        names.push(name.to_owned());
        rest = inside[end..].to_owned();
    }
    names
}

/// An argument, with thiserror's `.field` written as the name that is bound to it.
fn argument(tokens: TokenStream) -> String {
    let mut text = TokenStream::new();
    let mut is_after_value = false;
    let mut tokens = tokens.into_iter().peekable();
    while let Some(token) = tokens.next() {
        match token {
            TokenTree::Punct(punct) if punct.as_char() == '.' && !is_after_value => {
                match tokens.next() {
                    Some(TokenTree::Literal(position)) => {
                        let ident = quote::format_ident!("__{}", position.to_string());
                        text.extend([TokenTree::Ident(ident)]);
                    }
                    Some(other) => text.extend([other]),
                    None => {}
                }
                is_after_value = true;
            }
            TokenTree::Group(group) => {
                // An argument list or a block can hold the shorthand too.
                let inner: TokenStream = argument(group.stream()).parse().unwrap_or_default();
                text.extend([TokenTree::Group(proc_macro2::Group::new(group.delimiter(), inner))]);
                is_after_value = true;
            }
            TokenTree::Punct(punct) => {
                text.extend([TokenTree::Punct(punct)]);
                is_after_value = false;
            }
            TokenTree::Ident(ident) => {
                is_after_value = !["if", "else", "match", "in", "return"].iter().any(|it| ident == it);
                text.extend([TokenTree::Ident(ident)]);
            }
            literal @ TokenTree::Literal(_) => {
                text.extend([literal]);
                is_after_value = true;
            }
        }
    }
    text.to_string()
}

fn message(attrs: &[Attribute]) -> Outcome<Option<Message>> {
    let Some(attr) = attrs.iter().find(|attr| attr.path().is_ident("error")) else {
        return Ok(None);
    };
    let list = attr.meta.require_list().map_err(|error| error.to_string())?;
    if list.tokens.to_string() == "transparent" {
        return Ok(Some(Message::Transparent));
    }
    let parser = |input: ParseStream| -> syn::Result<(LitStr, Vec<TokenStream>)> {
        let text: LitStr = input.parse()?;
        let mut arguments = Vec::new();
        let mut current = TokenStream::new();
        while !input.is_empty() {
            let token: TokenTree = input.parse()?;
            if matches!(&token, TokenTree::Punct(punct) if punct.as_char() == ',') {
                if !current.is_empty() {
                    arguments.push(std::mem::take(&mut current));
                }
            } else {
                current.extend([token]);
            }
        }
        if !current.is_empty() {
            arguments.push(current);
        }
        Ok((text, arguments))
    };
    let (text, arguments) =
        parser.parse2(list.tokens.clone()).map_err(|error| error.to_string())?;
    Ok(Some(Message::Format {
        text: name_positions(&text.value()),
        arguments: arguments.into_iter().map(argument).collect(),
    }))
}

pub fn impls(source: &str, input: &DeriveInput) -> Outcome<Vec<String>> {
    let name = input.ident.to_string();
    let generics = &input.generics;
    if generics.where_clause.is_some() || generics.params.iter().any(|it| !matches!(it, GenericParam::Type(_))) {
        return Err(format!("{name}: thiserror's derive has a rule only for plain type parameters"));
    }
    let mut cases = Vec::new();
    match &input.data {
        Data::Struct(data) => cases.push(Case {
            path: name.clone(),
            message: message(&input.attrs)?.ok_or(format!("{name} has no #[error(..)]"))?,
            fields: &data.fields,
        }),
        Data::Enum(data) => {
            for variant in &data.variants {
                let path = format!("{name}::{}", variant.ident);
                let message =
                    message(&variant.attrs)?.ok_or(format!("{path} has no #[error(..)]"))?;
                cases.push(Case { path, message, fields: &variant.fields });
            }
        }
        Data::Union(_) => return Err("thiserror has no unions".to_owned()),
    }
    if generics.params.is_empty() {
        return Ok(vec![display(&name, &cases), error(&name, &cases)]
            .into_iter()
            .chain(froms(source, &name, &cases))
            .collect());
    }
    // As thiserror does it: a field that a message shows must have `Display`, and an error has `Debug`
    // and `Display` itself.
    if cases.iter().any(|case| case.source().is_some() || matches!(case.message, Message::Transparent)) {
        return Err(format!("{name}: a generic error with a source has no rule"));
    }
    let shown: Vec<String> = cases.iter().flat_map(|case| case.shown(source)).collect();
    let header = |bound: &str| {
        let written: Vec<&str> = generics.params.iter().map(|it| text_of(source, it)).collect();
        let names: Vec<String> = generics.type_params().map(|it| it.ident.to_string()).collect();
        (format!("impl<{}> ", written.join(", ")), format!("{name}<{}> where {bound} ", names.join(", ")))
    };
    let with_generics = |text: String, bound: &str| {
        let (start, end) = header(bound);
        text.replacen("impl ", &start, 1).replacen(&format!("for {name} "), &format!("for {end}"), 1)
    };
    let bound = shown.iter().map(|ty| format!("{ty}: ::std::fmt::Display")).collect::<Vec<_>>().join(", ");
    Ok(vec![
        with_generics(display(&name, &cases), &bound),
        with_generics(error(&name, &cases), "Self: ::std::fmt::Debug + ::std::fmt::Display"),
    ])
}

fn display(name: &str, cases: &[Case<'_>]) -> String {
    let mut text = format!(
        "impl ::std::fmt::Display for {name} {{\n    fn fmt(&self, __f: &mut ::std::fmt::Formatter<'_>) -> ::std::fmt::Result {{\n        match self {{\n"
    );
    for case in cases {
        match &case.message {
            Message::Transparent => {
                let field = case.fields.iter().next().map(|field| binding(0, field)).unwrap_or_default();
                let _ = writeln!(
                    text,
                    "            {} => ::std::fmt::Display::fmt({field}, __f),",
                    case.pattern(|_| true)
                );
            }
            Message::Format { text: format, arguments } => {
                let mut call = format!("{format:?}");
                for argument in arguments {
                    let _ = write!(call, ", {argument}");
                }
                let is_plain = arguments.is_empty() && !format.contains(['{', '}']);
                let write = if is_plain {
                    format!("__f.write_str({call})")
                } else {
                    format!("write!(__f, {call})")
                };
                let _ = writeln!(text, "            {} => {write},", case.pattern(|name| case.message.names(name)));
            }
        }
    }
    text.push_str("        }\n    }\n}\n");
    text
}

fn mentions(tokens: &str, name: &str) -> bool {
    fn search(tokens: TokenStream, name: &str) -> bool {
        tokens.into_iter().any(|token| match token {
            TokenTree::Ident(ident) => ident == name,
            TokenTree::Group(group) => search(group.stream(), name),
            _ => false,
        })
    }
    tokens.parse().is_ok_and(|tokens| search(tokens, name))
}

fn error(name: &str, cases: &[Case<'_>]) -> String {
    let has_source = cases
        .iter()
        .any(|case| matches!(case.message, Message::Transparent) || case.source().is_some());
    if !has_source {
        return format!("impl ::std::error::Error for {name} {{}}\n");
    }
    let mut text = format!(
        "impl ::std::error::Error for {name} {{\n    fn source(&self) -> Option<&(dyn ::std::error::Error + 'static)> {{\n        match self {{\n"
    );
    for case in cases {
        let (pattern, value) = match (&case.message, case.source()) {
            (Message::Transparent, _) => {
                let field = case.fields.iter().next().map(|field| binding(0, field)).unwrap_or_default();
                (case.pattern(|_| true), format!("::std::error::Error::source({field})"))
            }
            (_, Some(source)) => (case.pattern(|name| name == source), format!("Some({source})")),
            (_, None) => (case.pattern(|_| false), "None".to_owned()),
        };
        let _ = writeln!(text, "            {pattern} => {value},");
    }
    text.push_str("        }\n    }\n}\n");
    text
}

fn froms(source: &str, name: &str, cases: &[Case<'_>]) -> Vec<String> {
    let mut impls = Vec::new();
    for case in cases {
        for field in case.fields.iter().filter(|field| has(&field.attrs, "from")) {
            let ty = text_of(source, &field.ty);
            let value = match &field.ident {
                Some(ident) => format!("{} {{ {ident}: __source }}", case.path),
                None => format!("{}(__source)", case.path),
            };
            impls.push(format!(
                "impl ::std::convert::From<{ty}> for {name} {{\n    fn from(__source: {ty}) -> {name} {{\n        {value}\n    }}\n}}\n"
            ));
        }
    }
    impls
}
