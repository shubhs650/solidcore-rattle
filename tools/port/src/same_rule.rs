// SPDX-License-Identifier: Apache-2.0
//! Compares two references by address through `ptr::from_ref`, which core proves: where a reference turns into a raw
//! pointer by itself, the prover asks for a proof by hand.

use crate::Outcome;
use crate::edit::{Edits, range_of, text_of};
use syn::visit::Visit;
use syn::{Expr, ExprCall};

struct Calls<'s> {
    source: &'s str,
    edits: Edits,
}

impl Visit<'_> for Calls<'_> {
    fn visit_expr_call(&mut self, call: &ExprCall) {
        syn::visit::visit_expr_call(self, call);
        let Expr::Path(function) = &*call.func else { return };
        let names: Vec<String> = function.path.segments.iter().map(|segment| segment.ident.to_string()).collect();
        if !matches!(names.as_slice(), [.., module, name] if module == "ptr" && name == "eq") {
            return;
        }
        for argument in &call.args {
            let text = text_of(self.source, argument);
            if text.contains("as_ptr(") || text.contains("from_ref(") {
                continue; // a pointer already
            }
            let range = range_of(argument);
            let start = match text.strip_prefix("&raw const ") {
                Some(place) => range.end - place.len(),
                None => range.start,
            };
            let borrow = if start == range.start { "" } else { "&" };
            self.edits.replace(range.start..start, format!("core::ptr::from_ref({borrow}"));
            self.edits.insert(range.end, ")".to_owned());
        }
    }
}

pub fn addresses(source: String) -> Outcome<String> {
    if !source.contains("ptr::eq(") {
        return Ok(source);
    }
    let parsed = syn::parse_file(&source).map_err(|error| error.to_string())?;
    let mut calls = Calls { source: &source, edits: Edits::new() };
    calls.visit_file(&parsed);
    calls.edits.apply(&source)
}

#[cfg(test)]
mod tests {
    use super::addresses;

    #[test]
    fn references_are_compared_through_from_ref() {
        let before = "fn f() -> bool { std::ptr::eq(*a, &raw const b.c) && ptr::eq(x.as_ptr(), y.as_ptr()) }";
        let after = "fn f() -> bool { std::ptr::eq(core::ptr::from_ref(*a), core::ptr::from_ref(&b.c)) && ptr::eq(x.as_ptr(), y.as_ptr()) }";
        assert_eq!(addresses(before.to_owned()).as_deref(), Ok(after));
    }
}
