// SPDX-License-Identifier: Apache-2.0
//! Writes the bound that a named lifetime gives a type whose closures borrow from it: `&'a impl T` is `&'a (impl T + 'a)`.
//! rustc infers it, but the proof of a closure that names the parameter knows only what is written. A function without
//! such a closure stays as it is: whoever calls one with this bound needs it too.
//!
//! And writes that a type parameter borrows nothing where that is known of all types it stands for: `O: ClassObject` is
//! `O: ClassObject + 'static`. A trait that gets its methods from a cut hides its parameters' lifetimes from the proofs.

use crate::Outcome;
use crate::edit::{Edits, range_of};
use proc_macro2::{TokenStream, TokenTree};
use quote::ToTokens;
use std::collections::BTreeSet;
use syn::visit::Visit;
use syn::punctuated::Punctuated;
use syn::{Block, ExprClosure, FnArg, GenericParam, Ident, ImplItemFn, ItemFn, Pat, PredicateType, Signature, Token, Type, TypeParam, TypeParamBound};

/// The traits whose types borrow nothing: handles, which are numbers. The second is one of the first, too.
const LASTING: [&str; 2] = ["ClassObject", "LoopObject"];

/// The names in the closures of a function's body.
#[derive(Default)]
struct InClosures(BTreeSet<Ident>);

impl InClosures {
    fn add(&mut self, tokens: TokenStream) {
        for token in tokens {
            match token {
                TokenTree::Ident(name) => drop(self.0.insert(name)),
                TokenTree::Group(group) => self.add(group.stream()),
                _ => {}
            }
        }
    }
}

impl Visit<'_> for InClosures {
    fn visit_expr_closure(&mut self, closure: &ExprClosure) {
        self.add(closure.body.to_token_stream());
    }
}

struct Functions {
    edits: Edits,
}

impl Functions {
    fn function(&mut self, signature: &Signature, block: &Block) {
        let mut names = InClosures::default();
        names.visit_block(block);
        let mut done = BTreeSet::new();
        for input in &signature.inputs {
            let FnArg::Typed(input) = input else { continue };
            let (Pat::Ident(name), Type::Reference(reference)) = (&*input.pat, &*input.ty) else { continue };
            let Some(lifetime) = reference.lifetime.as_ref().filter(|it| it.ident != "_") else { continue };
            if !names.0.contains(&name.ident) {
                continue;
            }
            let has_one = |mut bounds: syn::punctuated::Iter<TypeParamBound>| bounds.any(|it| matches!(it, TypeParamBound::Lifetime(_)));
            match &*reference.elem {
                Type::ImplTrait(unnamed) if !has_one(unnamed.bounds.iter()) => {
                    let range = range_of(unnamed);
                    self.edits.insert(range.start, "(".to_owned());
                    self.edits.insert(range.end, format!(" + {lifetime})"));
                }
                Type::Path(path) => {
                    let named = signature.generics.params.iter().find_map(|param| match param {
                        GenericParam::Type(it) if path.path.is_ident(&it.ident) && !has_one(it.bounds.iter()) => Some(it),
                        _ => None,
                    });
                    if let Some(it) = named.filter(|it| done.insert(it.ident.clone())) {
                        let sign = if it.bounds.is_empty() { ":" } else { " +" };
                        self.edits.insert(range_of(it).end, format!("{sign} {lifetime}"));
                    }
                }
                _ => {}
            }
        }
    }
}

impl Visit<'_> for Functions {
    fn visit_item_fn(&mut self, function: &ItemFn) {
        self.function(&function.sig, &function.block);
        syn::visit::visit_item_fn(self, function);
    }

    fn visit_impl_item_fn(&mut self, method: &ImplItemFn) {
        self.function(&method.sig, &method.block);
        syn::visit::visit_impl_item_fn(self, method);
    }
}

pub fn lifetimes(source: String) -> Outcome<String> {
    if !source.contains("|") {
        return Ok(source);
    }
    let parsed = syn::parse_file(&source).map_err(|error| error.to_string())?;
    let mut functions = Functions { edits: Edits::new() };
    functions.visit_file(&parsed);
    functions.edits.apply(&source)
}

struct Parameters {
    edits: Edits,
}

impl Parameters {
    fn bounds(&mut self, bounds: &Punctuated<TypeParamBound, Token![+]>) {
        let is_lasting = |bound: &TypeParamBound| match bound {
            TypeParamBound::Trait(it) => it.path.segments.last().is_some_and(|it| LASTING.iter().any(|name| it.ident == name)),
            _ => false,
        };
        let has_one = bounds.iter().any(|it| matches!(it, TypeParamBound::Lifetime(_)));
        if let Some(last) = bounds.last().filter(|_| !has_one && bounds.iter().any(is_lasting)) {
            self.edits.insert(range_of(last).end, " + 'static".to_owned());
        }
    }
}

impl Visit<'_> for Parameters {
    fn visit_type_param(&mut self, param: &TypeParam) {
        self.bounds(&param.bounds);
    }

    fn visit_predicate_type(&mut self, predicate: &PredicateType) {
        self.bounds(&predicate.bounds);
    }
}

pub fn lasting(source: String) -> Outcome<String> {
    if !LASTING.iter().any(|name| source.contains(name)) {
        return Ok(source);
    }
    let parsed = syn::parse_file(&source).map_err(|error| error.to_string())?;
    let mut parameters = Parameters { edits: Edits::new() };
    parameters.visit_file(&parsed);
    parameters.edits.apply(&source)
}

#[cfg(test)]
mod tests {
    use super::{lasting, lifetimes};

    #[test]
    fn a_handle_is_said_to_borrow_nothing() {
        let before = "impl<'a, O: ClassObject, R: Copy> T<O> for S<'a, O> { fn f<P: a::ClassObject + Ord>(p: P, q: &impl ClassObject) where O: LoopObject {} }";
        let after = "impl<'a, O: ClassObject + 'static, R: Copy> T<O> for S<'a, O> { fn f<P: a::ClassObject + Ord + 'static>(p: P, q: &impl ClassObject) where O: LoopObject + 'static {} }";
        assert_eq!(lasting(before.to_owned()).as_deref(), Ok(after));
        for same in [after, "trait ClassObject: Copy {} struct S<O>(O);"] {
            assert_eq!(lasting(same.to_owned()).as_deref(), Ok(same));
        }
    }

    #[test]
    fn a_type_that_a_closure_borrows_from_gets_the_bound_of_its_reference() {
        let before = "fn f<'a, G: T<u8>, H>(x: &'a mut impl T<u8>, g: &'a G, h: &'a H, i: &'a G) { let c = |n: u8| (x.at(n), g, [h]); }";
        let after = "fn f<'a, G: T<u8> + 'a, H: 'a>(x: &'a mut (impl T<u8> + 'a), g: &'a G, h: &'a H, i: &'a G) { let c = |n: u8| (x.at(n), g, [h]); }";
        assert_eq!(lifetimes(before.to_owned()).as_deref(), Ok(after));
        for same in [
            "fn f<'a>(x: &'a impl T<u8>, y: &impl T<u8>) -> &'a u8 { let c = |n: u8| y.at(n); x.at(0) }",
            "fn f<'a>(x: &'a (impl T<u8> + 'a)) { let c = |n: u8| x.at(n); }",
        ] {
            assert_eq!(lifetimes(same.to_owned()).as_deref(), Ok(same));
        }
    }
}
