// SPDX-License-Identifier: Apache-2.0
//! Sends the unstable sorts whose order can be seen to `support/unstable`.
//!
//! `tools/port/unstable.txt` says of every call in a crate's code whether equal elements, or the two sides of
//! a selection, can show the order that Rust's library leaves them in. A call that it doesn't know stops
//! the port, so that somebody looks at it.

use crate::Outcome;
use crate::edit::{Edits, range_of, text_of};
use syn::visit::Visit;
use syn::{Expr, ExprMethodCall, ItemFn, ItemMod};

/// Each method, and the function that stands for it.
const METHODS: &[(&str, &str)] = &[
    ("sort_unstable_by", "sort_by"),
    ("sort_unstable_by_key", "sort_by_key"),
    ("select_nth_unstable_by", "select_nth_by"),
];

struct Calls<'s> {
    source: &'s str,
    /// The file's lines in the list, each for the next call.
    verdicts: std::slice::Iter<'s, String>,
    edits: Edits,
    failure: Option<String>,
}

pub fn is_test(attrs: &[syn::Attribute]) -> bool {
    attrs.iter().any(|attr| {
        attr.path().is_ident("test")
            || attr.path().is_ident("cfg") && attr.parse_args::<syn::Path>().is_ok_and(|path| path.is_ident("test"))
    })
}

impl Visit<'_> for Calls<'_> {
    fn visit_item_mod(&mut self, item: &ItemMod) {
        if !is_test(&item.attrs) {
            syn::visit::visit_item_mod(self, item);
        }
    }

    fn visit_item_fn(&mut self, item: &ItemFn) {
        if !is_test(&item.attrs) {
            syn::visit::visit_item_fn(self, item);
        }
    }

    fn visit_expr_method_call(&mut self, call: &ExprMethodCall) {
        syn::visit::visit_expr_method_call(self, call);
        let Some((_, function)) = METHODS.iter().find(|(name, _)| call.method == name) else { return };
        // Numbers that compare equal by this are the same number.
        let first = call.args.first().map(|it| text_of(self.source, it));
        if first == Some("f64::total_cmp") {
            return;
        }
        let line = call.method.span().start().line;
        let Some(verdict) = self.verdicts.next() else {
            self.failure.get_or_insert(format!("line {line}: tools/port/unstable.txt doesn't know this {}", call.method));
            return;
        };
        let kind = match verdict.split_whitespace().next() {
            Some("any") => return,
            Some(kind @ ("Word" | "Pair" | "Record" | "Block" | "Large")) => kind,
            _ => {
                self.failure.get_or_insert(format!("tools/port/unstable.txt: {verdict:?} is no verdict"));
                return;
            }
        };
        let receiver = range_of(&*call.receiver);
        let slice = if matches!(&*call.receiver, Expr::Path(_)) { "&mut " } else { "&mut (" };
        let end = if slice == "&mut " { "[..]" } else { ")[..]" };
        self.edits.insert(receiver.start, format!("::unstable::{function}({slice}"));
        // From the end of the receiver up to the arguments: `.sort_unstable_by(`.
        let open = call.paren_token.span.open().byte_range().end;
        self.edits.replace(receiver.end..open, format!("{end}, ::unstable::Kind::{kind}, "));
    }
}

pub fn unstable_sorts(source: String, verdicts: &[String]) -> Outcome<String> {
    if !METHODS.iter().any(|(name, _)| source.contains(name)) && verdicts.is_empty() {
        return Ok(source);
    }
    let file = syn::parse_file(&source).map_err(|error| error.to_string())?;
    let mut calls = Calls { source: &source, verdicts: verdicts.iter(), edits: Edits::new(), failure: None };
    calls.visit_file(&file);
    if calls.verdicts.next().is_some() {
        calls.failure.get_or_insert("tools/port/unstable.txt has more lines for this file than it has calls".to_owned());
    }
    if let Some(failure) = calls.failure {
        return Err(failure);
    }
    calls.edits.apply(&source)
}
