// SPDX-License-Identifier: Apache-2.0
//! Brings the traits into scope that a cut makes of methods (see `cut.rs`), wherever a crate above calls one of them.

use crate::Outcome;
use crate::edit::{Edits, range_of};
use std::ops::Range;
use syn::Item;

fn is_part(it: char) -> bool {
    it.is_alphanumeric() || it == '_'
}

/// Whether the text calls the method as `x.NAME(…)` or as `TYPE::NAME`.
fn calls(text: &str, ty: &str, method: &str) -> bool {
    text.match_indices(method).any(|(at, _)| {
        let (before, after) = (&text[..at], &text[at + method.len()..]);
        if after.starts_with(is_part) {
            return false;
        }
        let is_type = |before: &str| {
            // `TYPE<…>::NAME` has its arguments between.
            let before = if before.ends_with('>') { before.rfind("::<").map_or(before, |at| &before[..at]) } else { before };
            before.ends_with(ty) && !before[..before.len() - ty.len()].ends_with(is_part)
        };
        before.trim_end().ends_with('.') || before.strip_suffix("::").is_some_and(is_type)
    })
}

/// Adds the import to a module, unless none of its own code needs it, and looks into the modules in it.
fn module(source: &str, items: &[Item], region: Range<usize>, start: usize, about: &dyn Fn(&str) -> bool, line: &str, edits: &mut Edits) {
    let mut own = String::new();
    let mut at = region.start;
    for item in items {
        let Item::Mod(it) = item else { continue };
        let Some((brace, inside)) = &it.content else { continue };
        own.push_str(&source[at..range_of(item).start]);
        at = range_of(item).end;
        let region = brace.span.open().byte_range().end..brace.span.close().byte_range().start;
        let inner = it.attrs.iter().filter(|it| matches!(it.style, syn::AttrStyle::Inner(_)));
        let start = inner.map(|it| range_of(it).end).max().unwrap_or(region.start);
        module(source, inside, region, start, about, line, edits);
    }
    own.push_str(&source[at..region.end]);
    if about(&own) {
        edits.insert(start, line.to_owned());
    }
}

/// `moved` has the methods, each with its type, and `kernel` is how the file names the crate that has the traits.
pub fn methods(source: String, moved: &[(String, String)], kernel: &str) -> Outcome<String> {
    let about = |text: &str| moved.iter().any(|(ty, method)| calls(text, ty, method));
    if !about(&source) {
        return Ok(source);
    }
    let file = syn::parse_file(&source).map_err(|error| error.to_string())?;
    let line = format!("\n#[allow(unused_imports)]\nuse {kernel}::methods::*;\n");
    let mut edits = Edits::new();
    let docs = file.attrs.iter().map(|it| range_of(it).end).max();
    let first = file.items.first().map_or(source.len(), |it| range_of(it).start);
    let start = docs.unwrap_or_else(|| source[..first].find("\n\n").map_or(0, |at| at + 1));
    module(&source, &file.items, 0..source.len(), start, &about, &line, &mut edits);
    edits.apply(&source)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_module_that_calls_one_gets_the_import() {
        let moved = [("Brep", "check"), ("Tree", "new")].map(|(ty, method)| (ty.to_owned(), method.to_owned()));
        let text = "//! Docs.\n\nfn a() { b.recheck(); b.check_all(); }\nmod x {\n    //! More.\n    fn f(b: &Brep) { b.check(); }\n    mod y { fn f() { Tree::new(); } }\n}\n";
        let new = methods(text.to_owned(), &moved, "::k").unwrap();
        assert_eq!(new.matches("use ::k::methods::*;").count(), 2, "{new}");
        assert!(new.starts_with("//! Docs.\n\nfn a()"));
        assert!(new.contains("//! More.\n#[allow(unused_imports)]\nuse ::k::methods::*;"), "{new}");
        assert_eq!(methods("fn f() { OtherTree::new() }".to_owned(), &moved, "::k").unwrap(), "fn f() { OtherTree::new() }");
    }
}
