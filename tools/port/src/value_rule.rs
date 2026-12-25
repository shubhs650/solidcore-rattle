// SPDX-License-Identifier: Apache-2.0
//! Writes a closure where an atomic's `new` is passed as a function: a proof can't take the function itself.

use crate::Outcome;
use crate::edit::{Edits, range_of, text_of};
use syn::visit::Visit;
use syn::{Expr, ExprCall, ExprPath};

struct Values<'s> {
    source: &'s str,
    edits: Edits,
}

impl Visit<'_> for Values<'_> {
    fn visit_expr_call(&mut self, call: &ExprCall) {
        // `AtomicU64::new(0)` names the function in order to call it.
        if !matches!(&*call.func, Expr::Path(_)) {
            self.visit_expr(&call.func);
        }
        for argument in &call.args {
            self.visit_expr(argument);
        }
    }

    fn visit_expr_path(&mut self, path: &ExprPath) {
        let names: Vec<String> = path.path.segments.iter().map(|segment| segment.ident.to_string()).collect();
        if let [.., owner, function] = names.as_slice() && owner.starts_with("Atomic") && function == "new" {
            let text = text_of(self.source, path);
            self.edits.replace(range_of(path), format!("|value| {text}(value)"));
        }
    }
}

pub fn atomics(source: String) -> Outcome<String> {
    if !source.contains("Atomic") {
        return Ok(source);
    }
    let parsed = syn::parse_file(&source).map_err(|error| error.to_string())?;
    let mut values = Values { source: &source, edits: Edits::new() };
    values.visit_file(&parsed);
    values.edits.apply(&source)
}
