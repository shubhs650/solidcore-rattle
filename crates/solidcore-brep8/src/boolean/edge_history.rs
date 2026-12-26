// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::edge_history` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::boolean::edge_history::*;
use std::collections::BTreeMap;

use crate::error::{EntityRef, Result};
use crate::geom::attribute::ObjectKey;
use crate::geom::context::{Context, NotifyCallback, ProofWork};
use crate::geom::object::{BoundaryEdit, NotifyOperation as N, ObjectRef};
use crate::kernel::Kernel;
use crate::primitive::primitive_creation::Boolean2d;
use crate::topology::brep::p2::copy_source_ref;
use crate::topology::loopuse::notify_ref;
use crate::topology::{edge, Brep, EdgeId};

use super::api_brep::{boolean_2d_observed, Boolean2dOutcome};

pub fn run(
    k: &mut Kernel,
    a: Brep,
    b: Brep,
    op: Boolean2d,
    first: &EdgeSources,
    second: &EdgeSources,
    history: &mut BoundaryHistory,
) -> Result<(Boolean2dOutcome, EdgeSources)> {
    // If extraction ever fails, leave a permanently disabled sentinel. A fresh
    // arena must never reinterpret intermediate handles or reset the allowance.
    let mut collector = Collector {
        sources: BTreeMap::new(),
        history: core::mem::replace(history, BoundaryHistory::untracked()),
        deferred: BTreeMap::new(),
        births: BTreeMap::new(),
        pending: Vec::new(),
        incomplete: false,
    };
    for (body, sources, key) in [
        (&a, first, notify_ref as fn(EntityRef) -> ObjectRef),
        (&b, second, copy_source_ref as fn(EntityRef) -> ObjectRef),
    ] {
        // edges(body, None) copies exactly this list; metadata needs no copy.
        for &edge in body.edge_list() {
            if !collector.history.charge(1)
                || !collector.history.charge_tree(sources.len(), 1)
                || !collector.history.charge_tree(collector.sources.len(), 1)
            {
                break;
            }
            let value = sources
                .get(&edge)
                .cloned()
                .flatten()
                .filter(|id| collector.history.owns(id));
            collector
                .sources
                .insert(key(EntityRef::Edge(edge)).key, value);
        }
    }
    let mut context = Context::default();
    context.set_proof_work(collector.history.proof_work());
    context.set_user_notify_callback(Some(Box::new(collector)));
    let result = boolean_2d_observed(k, a, b, op, Some(&mut context));
    let mut sources = EdgeSources::new();
    if let Some(observed) = context
        .user_notify_callback_mut()
        .and_then(|c| c.as_any_mut())
        .and_then(|c| c.downcast_mut::<Collector>())
    {
        let complete = !observed.incomplete
            && observed.history.charge(observed.pending.len())
            && !observed.pending.iter().any(Option::is_some)
            && !observed.history.is_exhausted();
        if let Ok(Boolean2dOutcome::Result(body)) = &result {
            for &edge in body.edge_list() {
                if !observed.history.charge(1)
                    || (complete && !observed.history.charge_tree(observed.sources.len(), 1))
                    || !observed.history.charge_tree(sources.len(), 1)
                {
                    break;
                }
                let value = if complete {
                    observed
                        .sources
                        .get(&notify_ref(EntityRef::Edge(edge)).key)
                        .cloned()
                        .flatten()
                } else {
                    None
                };
                sources.insert(edge, value);
            }
        }
        if result.is_err() {
            if let Some(work) = observed.history.proof_work() {
                work.disable();
            }
        }
        *history = core::mem::replace(&mut observed.history, BoundaryHistory::untracked());
    } else if let Some(work) = context.proof_work() {
        work.disable();
    }
    Ok((result?, sources))
}
