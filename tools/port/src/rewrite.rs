// SPDX-License-Identifier: Apache-2.0
//! Applies the rules to one file.

use crate::edit::{Edits, indentation, range_of};
use crate::{Outcome, error_rule, serde_rule};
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
