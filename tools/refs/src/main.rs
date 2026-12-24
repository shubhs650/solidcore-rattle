// SPDX-License-Identifier: Apache-2.0
//! Lists what each item of a crate refers to, as rustc resolves it: names, methods and fields.
//!
//! It is a rustc of its own: `RUSTC_WORKSPACE_WRAPPER=refs cargo check -p CRATE` writes `$REFS_OUT/CRATE.refs` for every
//! crate of the workspace that is checked, and `CRATE-tests.refs` where `--tests` is given. Each line has fields that tabs separate:
//!
//!     item  NUMBER  KIND  FILE  START  END  PARENT  VISIBILITY  PATH    a definition; the places are bytes in the file
//!     impl  NUMBER  TRAIT  TYPE...                                     what an impl is of: the crate's own types that it names
//!     ref   FROM  TO                                                   the item uses this one of the same crate
//!     field FROM  TYPE  NAME                                           it reads, writes or names this field
//!     out   FROM  FILE  START                                          it uses this item of another crate of the workspace
//!
//! An item within a function, and a closure, count as part of the function. So does what a macro of the
//! crate makes: its place is that of the macro's call.
#![feature(rustc_private)]

extern crate rustc_driver;
extern crate rustc_hir;
extern crate rustc_interface;
extern crate rustc_middle;
extern crate rustc_span;

use rustc_driver::Compilation;
use rustc_hir::def::{DefKind, Res};
use rustc_hir::def_id::{DefId, LocalDefId};
use rustc_hir::intravisit::{self, Visitor};
use rustc_hir::{self as hir, HirId};
use rustc_middle::hir::nested_filter;
use rustc_middle::ty::{self, TyCtxt};
use rustc_span::Span;
use std::collections::BTreeSet;
use std::fmt::Write as _;

struct Refs<'tcx> {
    tcx: TyCtxt<'tcx>,
    owner: LocalDefId,
    refs: BTreeSet<(u32, u32)>,
    fields: BTreeSet<(u32, u32, String)>,
    outside: BTreeSet<(u32, String, u32)>,
    tables: Option<&'tcx ty::TypeckResults<'tcx>>,
}

/// The item that stands in a module or an impl and has this definition in it.
fn unit(tcx: TyCtxt<'_>, mut id: DefId) -> DefId {
    loop {
        let Some(parent) = tcx.opt_parent(id) else { return id };
        let kind = tcx.def_kind(id);
        let in_place = matches!(tcx.def_kind(parent), DefKind::Mod | DefKind::Impl { .. });
        if in_place && !matches!(kind, DefKind::TyParam | DefKind::ConstParam | DefKind::LifetimeParam) {
            // What stands in an impl or module within a function belongs to the function.
            let mut above = parent;
            let mut outer = None;
            while let Some(next) = tcx.opt_parent(above) {
                if matches!(tcx.def_kind(above), DefKind::Fn | DefKind::AssocFn | DefKind::Const { .. } | DefKind::Static { .. } | DefKind::AssocConst { .. }) {
                    outer = Some(above);
                }
                above = next;
            }
            match outer {
                Some(outer) => id = outer,
                None => return id,
            }
        } else {
            id = parent;
        }
    }
}

impl<'tcx> Refs<'tcx> {
    fn add(&mut self, to: DefId) {
        if matches!(self.tcx.def_kind(to), DefKind::TyParam | DefKind::ConstParam | DefKind::LifetimeParam) {
            return;
        }
        let to = unit(self.tcx, to);
        let from = unit(self.tcx, self.owner.to_def_id()).index.as_u32();
        if to.is_local() {
            if to.index.as_u32() != from {
                self.refs.insert((from, to.index.as_u32()));
            }
        } else if !matches!(self.tcx.crate_name(to.krate).as_str(), "std" | "core" | "alloc") {
            let map = self.tcx.sess.source_map();
            let start = map.lookup_byte_offset(self.tcx.def_span(to).source_callsite().lo());
            let file = start.sf.name.prefer_local_unconditionally().to_string();
            self.outside.insert((from, file, start.pos.0));
        }
    }

    fn field(&mut self, ty: ty::Ty<'tcx>, name: &str) {
        if let Some(adt) = ty.peel_refs().ty_adt_def()
            && adt.did().is_local()
        {
            let from = unit(self.tcx, self.owner.to_def_id()).index.as_u32();
            self.fields.insert((from, unit(self.tcx, adt.did()).index.as_u32(), name.to_owned()));
        }
    }

    fn within(&mut self, owner: LocalDefId, walk: impl FnOnce(&mut Self)) {
        // An item within a function has types of its own.
        let before = (std::mem::replace(&mut self.owner, owner), self.tables.take());
        walk(self);
        (self.owner, self.tables) = before;
    }
}

impl<'tcx> Visitor<'tcx> for Refs<'tcx> {
    type NestedFilter = nested_filter::All;

    fn maybe_tcx(&mut self) -> TyCtxt<'tcx> {
        self.tcx
    }

    fn visit_nested_body(&mut self, id: hir::BodyId) {
        let before = self.tables.replace(self.tcx.typeck_body(id));
        let body = self.tcx.hir_body(id);
        self.visit_body(body);
        self.tables = before;
    }

    fn visit_item(&mut self, item: &'tcx hir::Item<'tcx>) {
        self.within(item.owner_id.def_id, |it| intravisit::walk_item(it, item));
    }

    fn visit_impl_item(&mut self, item: &'tcx hir::ImplItem<'tcx>) {
        self.within(item.owner_id.def_id, |it| intravisit::walk_impl_item(it, item));
    }

    fn visit_trait_item(&mut self, item: &'tcx hir::TraitItem<'tcx>) {
        self.within(item.owner_id.def_id, |it| intravisit::walk_trait_item(it, item));
    }

    fn visit_path(&mut self, path: &hir::Path<'tcx>, _: HirId) {
        if let Res::Def(_, id) = path.res {
            self.add(id);
        }
        intravisit::walk_path(self, path);
    }

    fn visit_qpath(&mut self, path: &'tcx hir::QPath<'tcx>, id: HirId, span: Span) {
        if let hir::QPath::TypeRelative(..) = path
            && let Some(tables) = self.tables
            && let Some(to) = tables.type_dependent_def_id(id)
        {
            self.add(to);
        }
        intravisit::walk_qpath(self, path, id);
        let _ = span;
    }

    fn visit_expr(&mut self, expr: &'tcx hir::Expr<'tcx>) {
        if let Some(tables) = self.tables {
            match expr.kind {
                hir::ExprKind::MethodCall(..) => {
                    if let Some(to) = tables.type_dependent_def_id(expr.hir_id) {
                        self.add(to);
                    }
                }
                hir::ExprKind::Field(base, name) => {
                    // each step of a chain of `Deref`s could have the field
                    let mut types = vec![tables.expr_ty(base)];
                    types.extend(tables.expr_adjustments(base).iter().map(|it| it.target));
                    for ty in types {
                        self.field(ty, name.as_str());
                    }
                }
                hir::ExprKind::Struct(_, fields, rest) => {
                    let ty = tables.expr_ty(expr);
                    for field in fields {
                        self.field(ty, field.ident.as_str());
                    }
                    // `..base` moves the others
                    if matches!(rest, hir::StructTailExpr::Base(_))
                        && let Some(adt) = ty.ty_adt_def()
                    {
                        for field in adt.all_fields() {
                            self.field(ty, field.name.as_str());
                        }
                    }
                }
                hir::ExprKind::Path(_) => {
                    // a tuple struct's constructor needs its fields to be visible
                    if let ty::FnDef(id, _) = tables.expr_ty(expr).kind()
                        && matches!(self.tcx.def_kind(*id), DefKind::Ctor(..))
                        && let ty::Adt(adt, _) = self.tcx.fn_sig(*id).skip_binder().skip_binder().output().kind()
                        && adt.is_struct()
                    {
                        for field in adt.all_fields() {
                            self.field(self.tcx.type_of(adt.did()).skip_binder(), field.name.as_str());
                        }
                    }
                }
                _ => {}
            }
        }
        intravisit::walk_expr(self, expr);
    }

    fn visit_pat(&mut self, pat: &'tcx hir::Pat<'tcx>) {
        if let Some(tables) = self.tables {
            let ty = tables.pat_ty(pat);
            match pat.kind {
                hir::PatKind::Struct(_, fields, _) => {
                    for field in fields {
                        self.field(ty, field.ident.as_str());
                    }
                }
                hir::PatKind::TupleStruct(_, parts, _) => {
                    for number in 0..parts.len() {
                        self.field(ty, &number.to_string());
                    }
                }
                _ => {}
            }
        }
        intravisit::walk_pat(self, pat);
    }
}

/// The crate's own types that a type names.
fn own_types(ty: ty::Ty<'_>) -> Vec<DefId> {
    ty.walk()
        .filter_map(|it| it.as_type())
        .filter_map(|it| match it.kind() {
            ty::Adt(adt, _) => Some(adt.did()),
            ty::Dynamic(..) => None,
            _ => None,
        })
        .filter(|it| it.is_local())
        .collect()
}

struct Writes;

impl rustc_driver::Callbacks for Writes {
    fn after_analysis<'tcx>(&mut self, _: &rustc_interface::interface::Compiler, tcx: TyCtxt<'tcx>) -> Compilation {
        let Ok(folder) = std::env::var("REFS_OUT") else { return Compilation::Continue };
        let mut out = String::new();
        let map = tcx.sess.source_map();
        let mut refs = Refs {
            tcx,
            owner: rustc_hir::def_id::CRATE_DEF_ID,
            refs: BTreeSet::new(),
            fields: BTreeSet::new(),
            outside: BTreeSet::new(),
            tables: None,
        };
        tcx.hir_walk_toplevel_module(&mut refs);
        for id in tcx.hir_crate_items(()).definitions() {
            let def = id.to_def_id();
            if unit(tcx, def) != def {
                continue;
            }
            let Some(parent) = tcx.opt_parent(def) else { continue };
            let kind = match tcx.def_kind(def) {
                DefKind::Use => "use".to_owned(),
                DefKind::Impl { of_trait: true } => "trait-impl".to_owned(),
                DefKind::Impl { .. } => "impl".to_owned(),
                other => format!("{other:?}").split([' ', '(', '{']).next().unwrap_or_default().to_lowercase(),
            };
            let span = tcx.hir_span_with_body(tcx.local_def_id_to_hir_id(id));
            let made = span.from_expansion();
            let span = span.source_callsite();
            let (start, end) = (map.lookup_byte_offset(span.lo()), map.lookup_byte_offset(span.hi()));
            let visibility = match tcx.visibility(def) {
                ty::Visibility::Public => "pub".to_owned(),
                ty::Visibility::Restricted(it) => format!("in {}", tcx.def_path_str(it)),
            };
            let file = start.sf.name.prefer_local_unconditionally().to_string();
            let _ = writeln!(
                out,
                "item\t{}\t{kind}{}\t{file}\t{}\t{}\t{}\t{visibility}\t{}",
                id.local_def_index.as_u32(),
                if made { "!" } else { "" },
                start.pos.0,
                end.pos.0,
                parent.index.as_u32(),
                tcx.def_path_str(def),
            );
            if let DefKind::Impl { of_trait } = tcx.def_kind(def) {
                let own = if of_trait {
                    let header = tcx.impl_trait_ref(def).skip_binder();
                    let name = if header.def_id.is_local() { header.def_id.index.as_u32().to_string() } else { "-".to_owned() };
                    let types = header.args.iter().filter_map(|it| it.as_type()).flat_map(own_types).collect::<Vec<_>>();
                    (name, types)
                } else {
                    ("-".to_owned(), own_types(tcx.type_of(def).skip_binder()).into_iter().take(1).collect())
                };
                let types: Vec<String> = own.1.iter().map(|it| it.index.as_u32().to_string()).collect();
                let _ = writeln!(out, "impl\t{}\t{}\t{}", id.local_def_index.as_u32(), own.0, types.join("\t"));
            }
        }
        for (from, to) in &refs.refs {
            let _ = writeln!(out, "ref\t{from}\t{to}");
        }
        for (from, ty, name) in &refs.fields {
            let _ = writeln!(out, "field\t{from}\t{ty}\t{name}");
        }
        for (from, file, start) in &refs.outside {
            let _ = writeln!(out, "out\t{from}\t{file}\t{start}");
        }
        let tests = if tcx.sess.opts.test { "-tests" } else { "" };
        let path = format!("{folder}/{}{tests}.refs", tcx.crate_name(rustc_hir::def_id::LOCAL_CRATE));
        if let Err(error) = std::fs::write(&path, out) {
            eprintln!("refs: {path}: {error}");
            std::process::exit(1);
        }
        Compilation::Continue
    }
}

fn main() {
    // Cargo gives the real compiler's path as the first argument.
    let mut words: Vec<String> = std::env::args().skip(1).collect();
    if words.first().is_none_or(|it| !it.ends_with("rustc")) {
        words.insert(0, "rustc".to_owned());
    }
    rustc_driver::run_compiler(&words, &mut Writes);
}
