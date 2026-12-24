// SPDX-License-Identifier: Apache-2.0
//! Writes the parts of a program that calls a crate's public functions with random arguments.
//!
//! `tools/parity` puts the parts together, once against the pinned crate and once against the port,
//! and compares what the two print. A part is written from a signature alone, so some don't compile;
//! `tools/parity` leaves those out and counts them, and no part is trusted before rustc took it.

use crate::Outcome;
use crate::manifest::{self, crate_name};
use quote::ToTokens;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::path::Path;
use syn::visit_mut::VisitMut;
use syn::{FnArg, GenericParam, Item, ReturnType, Type, Visibility};

/// What stands in for a generic parameter, by its bound.
const STAND_INS: &[(&str, &str)] = &[("Num", "f64"), ("Into < [f64 ; 3] >", "[f64; 3]"), ("Copy", "u32"), ("", "u32")];

struct Module {
    /// The path that other crates reach it by, if they do.
    path: String,
    /// The path inside the crate, as `crate::a::b`.
    own: String,
    items: Vec<Item>,
}

struct Parts {
    krate: String,
    parts: Vec<Value>,
}

/// The parts for one crate, as JSON: a list of `{kind, name, module, text}`.
pub fn parts(source: &Path, name: &str) -> Outcome<String> {
    let packages = manifest::packages(source)?;
    let package = packages.get(name).ok_or(format!("the source has no crate {name}"))?;
    let library = package.library().ok_or(format!("{name} has no library"))?;
    let krate = crate_name(name);
    let mut modules = Vec::new();
    let root = package.folder.join(&library.path);
    let folder = root.parent().unwrap_or(Path::new("")).to_path_buf();
    read_module(&root, &folder, &krate, "crate", &mut modules)?;

    let mut parts = Parts { krate, parts: Vec::new() };
    for (position, module) in modules.iter().enumerate() {
        parts.module(position, module);
    }
    serde_json::to_string(&parts.parts).map_err(|error| error.to_string())
}

fn read_module(
    file: &Path,
    folder: &Path,
    path: &str,
    own: &str,
    modules: &mut Vec<Module>,
) -> Outcome<()> {
    let text = std::fs::read_to_string(file).map_err(|e| format!("{}: {e}", file.display()))?;
    let parsed = syn::parse_file(&text).map_err(|e| format!("{}: {e}", file.display()))?;
    read_items(parsed.items, folder, path, own, modules)
}

fn read_items(
    items: Vec<Item>,
    folder: &Path,
    path: &str,
    own: &str,
    modules: &mut Vec<Module>,
) -> Outcome<()> {
    for item in &items {
        let Item::Mod(module) = item else { continue };
        if is_for_tests(&module.attrs) {
            continue;
        }
        let name = module.ident.to_string();
        // What a private module holds may be public by a `pub use` beside it.
        let is_shown = items.iter().any(|item| match item {
            Item::Use(it) if is_public(&it.vis) => match &it.tree {
                syn::UseTree::Path(path) => {
                    path.ident == name
                        || matches!(&*path.tree, syn::UseTree::Path(inner) if inner.ident == name)
                }
                _ => false,
            },
            _ => false,
        });
        let path = if is_public(&module.vis) {
            format!("{path}::{name}")
        } else if is_shown {
            path.to_owned()
        } else {
            continue;
        };
        let own = format!("{own}::{name}");
        let inside = folder.join(&name);
        if let Some((_, items)) = &module.content {
            read_items(items.clone(), &inside, &path, &own, modules)?;
            continue;
        }
        let file = folder.join(format!("{name}.rs"));
        let file = if file.exists() { file } else { inside.join("mod.rs") };
        if file.exists() {
            read_module(&file, &inside, &path, &own, modules)?;
        }
    }
    modules.push(Module { path: path.to_owned(), own: own.to_owned(), items });
    Ok(())
}

fn is_for_tests(attrs: &[syn::Attribute]) -> bool {
    attrs.iter().any(|attr| {
        attr.path().is_ident("cfg") && attr.meta.to_token_stream().to_string().contains("test")
    })
}

fn is_public(vis: &Visibility) -> bool {
    matches!(vis, Visibility::Public(_))
}

/// Writes every lifetime as `'static`, and `Self` as the type that it stands for.
struct Owned<'t> {
    own: Option<&'t Type>,
    generics: &'t BTreeMap<String, String>,
}

impl VisitMut for Owned<'_> {
    fn visit_lifetime_mut(&mut self, lifetime: &mut syn::Lifetime) {
        *lifetime = syn::Lifetime::new("'static", lifetime.span());
    }

    fn visit_type_reference_mut(&mut self, it: &mut syn::TypeReference) {
        it.lifetime = Some(syn::Lifetime::new("'static", proc_macro2::Span::call_site()));
        it.mutability = None;
        syn::visit_mut::visit_type_reference_mut(self, it);
    }

    fn visit_type_mut(&mut self, ty: &mut Type) {
        if let Type::Path(path) = &*ty
            && let Some(ident) = path.path.get_ident()
        {
            if ident == "Self"
                && let Some(own) = self.own
            {
                *ty = own.clone();
                return;
            }
            if let Some(stand_in) = self.generics.get(&ident.to_string())
                && let Ok(new) = syn::parse_str(stand_in)
            {
                *ty = new;
                return;
            }
        }
        syn::visit_mut::visit_type_mut(self, ty);
    }
}

fn owned(ty: &Type, own: Option<&Type>, generics: &BTreeMap<String, String>) -> Type {
    let mut ty = ty.clone();
    Owned { own, generics }.visit_type_mut(&mut ty);
    ty
}

/// What stands in for each generic type.
fn stand_ins(generics: &syn::Generics) -> BTreeMap<String, String> {
    let mut found = BTreeMap::new();
    for param in &generics.params {
        let GenericParam::Type(param) = param else { continue };
        let bounds = param.bounds.to_token_stream().to_string();
        for (bound, stand_in) in STAND_INS {
            if bounds.contains(bound) {
                found.insert(param.ident.to_string(), (*stand_in).to_owned());
                break;
            }
        }
    }
    found
}

/// The associated type or the argument of a bound like `IntoIterator<Item = T>`, as text.
fn bound_of<'b>(
    bounds: impl IntoIterator<Item = &'b syn::TypeParamBound>,
    names: &[&str],
) -> Option<&'b syn::PathSegment> {
    bounds.into_iter().find_map(|bound| {
        let syn::TypeParamBound::Trait(bound) = bound else { return None };
        let last = bound.path.segments.last()?;
        names.iter().any(|name| last.ident == name).then_some(last)
    })
}

fn item_type(segment: &syn::PathSegment) -> Option<&Type> {
    let syn::PathArguments::AngleBracketed(arguments) = &segment.arguments else { return None };
    arguments.args.iter().find_map(|argument| match argument {
        syn::GenericArgument::AssocType(it) if it.ident == "Item" => Some(&it.ty),
        _ => None,
    })
}

struct Call<'c> {
    own: Option<&'c Type>,
    generics: BTreeMap<String, String>,
    before: Vec<String>,
    after: Vec<String>,
}

impl Call<'_> {
    fn text(&self, ty: &Type) -> String {
        owned(ty, self.own, &self.generics).to_token_stream().to_string()
    }

    /// Makes one argument, and gives the expression that passes it.
    fn argument(&mut self, position: usize, ty: &Type) -> String {
        let name = format!("a{position}");
        match ty {
            Type::Reference(it) if it.mutability.is_some() => {
                if let Some(closure) = self.closure(&name, &it.elem) {
                    return format!("&mut {closure}");
                }
                let ty = match &*it.elem {
                    Type::Slice(slice) => format!("Vec<{}>", self.text(&slice.elem)),
                    other => self.text(other),
                };
                self.before.push(format!("let mut {name}: {ty} = Vary::vary(r)?;"));
                self.after.push(format!("show(&{name})"));
                format!("&mut {name}")
            }
            Type::Reference(it) => {
                if let Some(closure) = self.closure(&name, &it.elem) {
                    return format!("&{closure}");
                }
                self.before.push(format!("let {name}: {} = Vary::vary(r)?;", self.text(ty)));
                name
            }
            other => {
                if let Some(closure) = self.closure(&name, other) {
                    return closure;
                }
                if let Type::ImplTrait(it) = other
                    && let Some(item) =
                        bound_of(&it.bounds, &["IntoIterator", "Iterator", "ExactSizeIterator", "DoubleEndedIterator"])
                            .and_then(item_type)
                {
                    let item = self.text(item);
                    self.before.push(format!("let {name}: Vec<{item}> = Vary::vary(r)?;"));
                    return format!("{name}.into_iter()");
                }
                let ty = match other {
                    Type::ImplTrait(it) => {
                        let bounds = it.bounds.to_token_stream().to_string();
                        let of_bound = STAND_INS.iter().find(|(bound, _)| bounds.contains(bound));
                        of_bound.map_or_else(|| self.text(ty), |(_, stand_in)| (*stand_in).to_owned())
                    }
                    _ => self.text(ty),
                };
                self.before.push(format!("let {name}: {ty} = Vary::vary(r)?;"));
                name
            }
        }
    }

    /// For a function as an argument: one that always gives the same value.
    fn closure(&mut self, name: &str, ty: &Type) -> Option<String> {
        let bounds = match ty {
            Type::ImplTrait(it) => &it.bounds,
            Type::TraitObject(it) => &it.bounds,
            Type::Paren(it) => return self.closure(name, &it.elem),
            _ => return None,
        };
        let segment = bound_of(bounds, &["Fn", "FnMut", "FnOnce"])?;
        let syn::PathArguments::Parenthesized(signature) = &segment.arguments else { return None };
        let given = vec!["_"; signature.inputs.len()].join(", ");
        Some(match &signature.output {
            ReturnType::Default => format!("|{given}| ()"),
            ReturnType::Type(_, output) => {
                let output = self.text(output);
                self.before.push(format!("let {name}: {output} = Vary::vary(r)?;"));
                format!("|{given}| {name}.clone()")
            }
        })
    }
}

impl Parts {
    fn add(&mut self, kind: &str, name: String, module: usize, text: String) {
        let text = text.replace("crate ::", &format!("{} ::", self.krate));
        self.parts.push(json!({ "kind": kind, "name": name, "module": module, "text": text }));
    }

    fn module(&mut self, position: usize, module: &Module) {
        self.add("glob", module.path.clone(), position, format!("use {}::*;", module.path));
        for item in &module.items {
            match item {
                Item::Use(it) => self.imports(position, module, &it.tree, String::new()),
                Item::Fn(it) if is_public(&it.vis) && !is_for_tests(&it.attrs) => {
                    let path = format!("{}::{}", module.path, it.sig.ident);
                    self.function(position, &path, &path, &it.sig, None, &BTreeMap::new());
                }
                Item::Struct(it) if is_public(&it.vis) => self.structure(position, module, it),
                Item::Enum(it) if is_public(&it.vis) => self.enumeration(position, module, it),
                Item::Impl(it) if !is_for_tests(&it.attrs) => self.methods(position, module, it),
                _ => {}
            }
        }
    }

    /// The module's own imports, one by one, since what isn't public can't be imported.
    fn imports(&mut self, position: usize, module: &Module, tree: &syn::UseTree, before: String) {
        match tree {
            syn::UseTree::Path(it) => {
                let before = if before.is_empty() {
                    match it.ident.to_string().as_str() {
                        "crate" => self.krate.clone(),
                        "self" => module.own.replacen("crate", &self.krate, 1),
                        "super" => {
                            let own = module.own.replacen("crate", &self.krate, 1);
                            own.rsplit_once("::").map_or(own.clone(), |(above, _)| above.to_owned())
                        }
                        other => other.to_owned(),
                    }
                } else if it.ident == "super" {
                    before.rsplit_once("::").map_or(before.clone(), |(above, _)| above.to_owned())
                } else {
                    format!("{before}::{}", it.ident)
                };
                self.imports(position, module, &it.tree, before);
            }
            syn::UseTree::Group(it) => {
                for tree in &it.items {
                    self.imports(position, module, tree, before.clone());
                }
            }
            other => {
                let name = other.to_token_stream().to_string();
                let path = if before.is_empty() { name } else { format!("{before}::{name}") };
                let text = path.strip_suffix("::self").map_or(format!("use {path};"), |it| format!("use {it};"));
                self.add("use", path, position, text);
            }
        }
    }

    fn function(
        &mut self,
        position: usize,
        name: &str,
        path: &str,
        signature: &syn::Signature,
        own: Option<&Type>,
        outer: &BTreeMap<String, String>,
    ) {
        let mut generics = stand_ins(&signature.generics);
        generics.extend(outer.clone());
        let mut call = Call { own, generics, before: Vec::new(), after: Vec::new() };
        let mut arguments = Vec::new();
        for (i, input) in signature.inputs.iter().enumerate() {
            let ty = match input {
                FnArg::Receiver(it) => &it.ty,
                FnArg::Typed(it) => &it.ty,
            };
            arguments.push(call.argument(i, ty));
        }
        if arguments.is_empty() {
            return;
        }
        let arguments = arguments.join(", ");
        let is_iterator = matches!(&signature.output, ReturnType::Type(_, ty) if matches!(&**ty, Type::ImplTrait(_)));
        let result = if is_iterator {
            format!("{path}({arguments}).take(1000).collect::<Vec<_>>()")
        } else {
            format!("{path}({arguments})")
        };
        let mut shown = vec!["show(&out)".to_owned()];
        shown.extend(call.after);
        let text = format!(
            "pub fn NAME(r: &mut Random) -> Option<String> {{\n    {}\n    let out = {result};\n    Some([{}].join(\" ; \"))\n}}",
            call.before.join("\n    "),
            shown.join(", ")
        );
        self.add("call", name.to_owned(), position, text);
    }

    fn methods(&mut self, position: usize, module: &Module, it: &syn::ItemImpl) {
        let generics = stand_ins(&it.generics);
        let own = owned(&it.self_ty, None, &generics);
        let own_text = own.to_token_stream().to_string();
        let shown = it.self_ty.to_token_stream().to_string().replace(' ', "");
        let of_trait = match &it.trait_ {
            // What the standard library's traits do shows in the other functions.
            Some((_, path, _)) if path.segments.len() == 1 && path.segments[0].arguments.is_empty() => {
                Some(path.to_token_stream().to_string())
            }
            Some(_) => return,
            None => None,
        };
        let is_std = |name: &str| {
            ["Default", "Clone", "Copy", "Debug", "Drop", "Iterator", "Hash", "Ord", "PartialOrd", "PartialEq", "Eq", "Neg"]
                .contains(&name)
        };
        if of_trait.as_deref().is_some_and(is_std) {
            return;
        }
        let mut makers = Vec::new();
        for item in &it.items {
            let syn::ImplItem::Fn(function) = item else { continue };
            if of_trait.is_none() && !is_public(&function.vis) || is_for_tests(&function.attrs) {
                continue;
            }
            let ident = &function.sig.ident;
            let path = match &of_trait {
                Some(of) => format!("<{own_text} as {of}>::{ident}"),
                None => format!("<{own_text}>::{ident}"),
            };
            let name = format!("{}::{shown}::{ident}", module.path);
            self.function(position, &name, &path, &function.sig, Some(&own), &generics);

            let has_self = matches!(function.sig.inputs.first(), Some(FnArg::Receiver(_)));
            if of_trait.is_none() && !has_self {
                makers.extend(maker(&path, &function.sig, &own, &generics));
            }
        }
        // For a type whose fields are private, whichever of these compile take its literal's place.
        for (i, maker) in makers.iter().enumerate() {
            let text = format!(
                "impl Vary for {own_text} {{\n    fn vary(r: &mut Random) -> Option<Self> {{\n        for _ in 0..20 {{\n            if let Some(it) = (|| {{ {maker} }})() {{ return Some(it); }}\n        }}\n        None\n    }}\n}}"
            );
            self.add("maker", format!("{}::{shown}#{i}", module.path), position, text);
        }
    }

    fn structure(&mut self, position: usize, module: &Module, it: &syn::ItemStruct) {
        let generics = stand_ins(&it.generics);
        let ty = own_type(&it.ident, &it.generics, &generics);
        // A type with private fields is made by its functions instead.
        let value = if it.fields.iter().all(|field| is_public(&field.vis)) {
            format!("Some({})", literal(&it.ident.to_string(), &it.fields, &generics))
        } else {
            String::new()
        };
        self.vary(position, module, (&it.ident.to_string(), &it.attrs), &ty, &value);
    }

    fn enumeration(&mut self, position: usize, module: &Module, it: &syn::ItemEnum) {
        let generics = stand_ins(&it.generics);
        let ty = own_type(&it.ident, &it.generics, &generics);
        let arms: Vec<String> = it
            .variants
            .iter()
            .enumerate()
            .map(|(i, variant)| {
                let path = format!("{}::{}", it.ident, variant.ident);
                format!("{i} => {},", literal(&path, &variant.fields, &generics))
            })
            .collect();
        let body = format!(
            "Some(match r.below({}) {{ {} _ => return None }})",
            it.variants.len(),
            arms.join(" ")
        );
        self.vary(position, module, (&it.ident.to_string(), &it.attrs), &ty, &body);
    }

    fn vary(
        &mut self,
        position: usize,
        module: &Module,
        (name, attrs): (&str, &[syn::Attribute]),
        ty: &str,
        body: &str,
    ) {
        let text = format!(
            "impl Vary for {ty} {{\n    fn vary(r: &mut Random) -> Option<Self> {{\n        {body}\n    }}\n}}"
        );
        if !body.is_empty() {
            self.add("type", format!("{}::{name}", module.path), position, text);
        }
        if !attrs.iter().any(|attr| {
            attr.path().is_ident("derive") && attr.meta.to_token_stream().to_string().contains("Serialize")
        }) {
            return;
        }
        // Its written form, both ways.
        let text = format!(
            "pub fn NAME(r: &mut Random) -> Option<String> {{\n    let it: {ty} = Vary::vary(r)?;\n    let text = serde_json::to_string(&it).unwrap_or_default();\n    let back = |text: &str| match serde_json::from_str::<{ty}>(text) {{\n        Ok(it) => show(&it),\n        Err(error) => plain(&error.to_string()),\n    }};\n    let bent = r.bend(&text);\n    Some(format!(\"{{text}} ; {{}} ; {{bent}} ; {{}}\", back(&text), back(&bent)))\n}}"
        );
        self.add("call", format!("{}::{name} (JSON)", module.path), position, text);
    }
}

fn own_type(ident: &syn::Ident, generics: &syn::Generics, stand_ins: &BTreeMap<String, String>) -> String {
    let arguments: Vec<String> = generics
        .params
        .iter()
        .map(|param| match param {
            GenericParam::Lifetime(_) => "'static".to_owned(),
            GenericParam::Type(it) => stand_ins.get(&it.ident.to_string()).cloned().unwrap_or_default(),
            GenericParam::Const(_) => "3".to_owned(),
        })
        .collect();
    if arguments.is_empty() { ident.to_string() } else { format!("{ident}<{}>", arguments.join(", ")) }
}

/// A struct or variant with random fields.
fn literal(path: &str, fields: &syn::Fields, generics: &BTreeMap<String, String>) -> String {
    let value = |field: &syn::Field| {
        let ty = owned(&field.ty, None, generics).to_token_stream().to_string();
        format!("<{ty} as Vary>::vary(r)?")
    };
    match fields {
        syn::Fields::Unit => path.to_owned(),
        syn::Fields::Unnamed(fields) => {
            let values: Vec<String> = fields.unnamed.iter().map(value).collect();
            format!("{path}({})", values.join(", "))
        }
        syn::Fields::Named(fields) => {
            let values: Vec<String> = fields
                .named
                .iter()
                .map(|field| {
                    let name = field.ident.as_ref().map(ToString::to_string).unwrap_or_default();
                    format!("{name}: {}", value(field))
                })
                .collect();
            format!("{path} {{ {} }}", values.join(", "))
        }
    }
}

/// An expression that makes an `Option` of the type by one of its functions, if this may be one.
fn maker(
    path: &str,
    signature: &syn::Signature,
    own: &Type,
    generics: &BTreeMap<String, String>,
) -> Option<String> {
    let ReturnType::Type(_, output) = &signature.output else { return None };
    let output = owned(output, Some(own), generics).to_token_stream().to_string();
    let own_text = own.to_token_stream().to_string();
    let end = if output == own_text {
        ""
    } else if output.starts_with("Option") && output.contains(&own_text) {
        "?"
    } else if output.starts_with("Result") && output.contains(&own_text) {
        ".ok()?"
    } else {
        return None;
    };
    let mut call = Call {
        own: Some(own),
        generics: generics.clone(),
        before: Vec::new(),
        after: Vec::new(),
    };
    call.generics.extend(stand_ins(&signature.generics));
    let mut arguments = Vec::new();
    for (i, input) in signature.inputs.iter().enumerate() {
        let FnArg::Typed(input) = input else { return None };
        arguments.push(call.argument(i, &input.ty));
    }
    Some(format!("{} Some({path}({}){end})", call.before.join(" "), arguments.join(", ")))
}
