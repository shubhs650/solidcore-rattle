// SPDX-License-Identifier: Apache-2.0
//! Files that a crate compiles from other folders. Rattle takes only files in the folder of the crate's root.
//!
//! So a test program `tests/NAME/main.rs`, whose modules are files beside its folder, becomes
//! `tests/NAME_main.rs`, and a file of another package, or of `examples/`, is copied to `included/` in the root's folder.

use crate::Outcome;
use crate::edit::{Edits, line_start, range_of};
use std::path::{Component, Path, PathBuf};
use syn::visit::Visit;

/// Where a test program's root goes.
pub fn moved(file: &str) -> String {
    let parts: Vec<&str> = file.split('/').collect();
    match parts.as_slice() {
        ["tests", name, "main.rs"] => format!("tests/{name}_main.rs"),
        _ => file.to_owned(),
    }
}

/// A path without its `..` parts.
fn plain(path: &Path) -> PathBuf {
    let mut plain = PathBuf::new();
    for part in path.components() {
        match part {
            Component::ParentDir => {
                plain.pop();
            }
            Component::CurDir => {}
            part => plain.push(part),
        }
    }
    plain
}

/// Rewrites the `mod` items of a file whose modules' files are elsewhere in the port. `copy` takes a file
/// from outside the root's folder, by its path in the source, and gives its new place in the crate.
pub fn paths(
    source: String,
    package: &Path,
    file: &Path,
    copy: &mut dyn FnMut(&Path) -> Outcome<PathBuf>,
) -> Outcome<String> {
    /// The modules in files of their own, each with the folder that its path starts from.
    struct Modules<'a> {
        folder: PathBuf,
        items: Vec<(PathBuf, &'a syn::ItemMod)>,
    }
    impl<'a> Visit<'a> for Modules<'a> {
        fn visit_item_mod(&mut self, item: &'a syn::ItemMod) {
            if item.content.is_none() {
                self.items.push((self.folder.clone(), item));
                return;
            }
            let outside = self.folder.clone();
            self.folder.push(item.ident.to_string());
            syn::visit::visit_item_mod(self, item);
            self.folder = outside;
        }
    }
    let is_moved = moved(&file.to_string_lossy()) != file.to_string_lossy();
    if !is_moved && !source.contains("#[path") {
        return Ok(source);
    }
    let parsed = syn::parse_file(&source).map_err(|error| error.to_string())?;
    let mut modules = Modules { folder: file.parent().unwrap_or(Path::new("")).to_path_buf(), items: Vec::new() };
    modules.visit_file(&parsed);
    let mut edits = Edits::new();
    for (beside, item) in modules.items {
        let attribute = item.attrs.iter().find_map(|attribute| {
            let syn::Meta::NameValue(it) = &attribute.meta else { return None };
            let syn::Expr::Lit(syn::ExprLit { lit: syn::Lit::Str(text), .. }) = &it.value else { return None };
            it.path.is_ident("path").then(|| (range_of(text), text.value()))
        });
        let new = match &attribute {
            Some((_, path)) => {
                let from = plain(&package.join(&beside).join(path));
                match from.strip_prefix(package) {
                    Ok(inside) if inside.components().next() == file.components().next() => inside.to_path_buf(),
                    _ => copy(&from)?,
                }
            }
            None if !is_moved => continue,
            None => {
                let name = item.ident.to_string();
                let folder = beside.join(&name).join("mod.rs");
                if package.join(&folder).exists() { folder } else { beside.join(format!("{name}.rs")) }
            }
        };
        // Only the root of a test program moves, and that one has no modules inside others.
        let from_folder = if is_moved { PathBuf::from("tests") } else { beside };
        let shown = match new.strip_prefix(&from_folder) {
            Ok(inside) => inside.display().to_string(),
            Err(_) => {
                let up = "../".repeat(from_folder.components().count() - 1);
                let root: PathBuf = new.components().skip(1).collect();
                format!("{up}{}", root.display())
            }
        };
        match attribute {
            Some((range, _)) => edits.replace(range, format!("{shown:?}")),
            None => {
                let start = item.attrs.first().map_or(range_of(item), range_of).start;
                edits.insert(line_start(&source, start), format!("#[path = {shown:?}]\n"));
            }
        }
    }
    edits.apply(&source)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_program_in_a_folder_keeps_its_modules() {
        let source = "#[path = \"../blend.rs\"]\nmod blend;\nmod own;\n";
        let new = paths(source.into(), Path::new("/p"), Path::new("tests/ops/main.rs"), &mut |_| Err("none".into()));
        assert_eq!(new.unwrap(), "#[path = \"blend.rs\"]\nmod blend;\n#[path = \"ops/own.rs\"]\nmod own;\n");
    }

    #[test]
    fn a_path_in_a_module_starts_from_the_modules_folder() {
        let source = "pub mod units {\n    #[path = \"/p/src/units/a.rs\"]\n    mod a;\n}\n";
        let new = paths(source.into(), Path::new("/p"), Path::new("src/lib.rs"), &mut |_| Err("none".into()));
        assert_eq!(new.unwrap(), "pub mod units {\n    #[path = \"a.rs\"]\n    mod a;\n}\n");
    }

    #[test]
    fn a_file_of_another_package_is_copied() {
        let source = "#[path = \"../../other/tests/support/fixes.rs\"]\nmod fixes;\n";
        let mut taken = Vec::new();
        let new = paths(source.into(), Path::new("/c/p"), Path::new("tests/x.rs"), &mut |from| {
            taken.push(from.to_path_buf());
            Ok("tests/included/support/fixes.rs".into())
        });
        assert_eq!(new.unwrap(), "#[path = \"included/support/fixes.rs\"]\nmod fixes;\n");
        assert_eq!(taken, [Path::new("/c/other/tests/support/fixes.rs")]);
    }
}
