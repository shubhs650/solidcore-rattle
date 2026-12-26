// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The provenance hook: data an application attaches to faces and edges, which the kernel's
//! operations carry through their edits as SMLib's `SmAObject::Notify` does. A face or edge cut
//! in two hands it to both pieces, two merged into one hand theirs to the result, a copy carries
//! it, and where a boolean finds one operand's entity lying on the other's the survivor gets it.
//!
//! What the data is and how it joins is the application's ([`Provenance`]); ops only stores it on
//! the kernel's attribute store and calls the application's rule at each event. An application's
//! construction history is built on it: it attaches its data to an operand's faces and edges by
//! record index ([`Body::attach`]), runs its operations, and reads what each face and edge of the
//! result carries ([`Body::carried`]).
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::geom::attribute::{
    ids, ApplicationValue, Attribute, AttributeHandlers, AttributeValue, AttributeView, Behavior,
    ObjectKey, Placement,
};
use solidcore::{Brep, EntityRef};
use crate::order::{self, Order};

/// An application's provenance data and its rules for the kernel's edits. Each rule returns what
/// the entity it names carries afterwards: `Some` replaces what it carried (`None` there before
/// means it carried none), `None` leaves it as it was.
// Rattle sees that a type is `Any` in this bound, and not in `'static` alone.
pub trait Provenance: Clone + PartialEq + std::fmt::Debug + Send + Sync + std::any::Any {
    /// The attribute id this data is stored under, above the kernel's own (`ids::USER_1`
    /// and up); one id per kind of data an application attaches.
    const ID: u64;

    /// `self` was on an entity cut in two; `child` is one piece and what it carries now.
    fn split(&self, child: Option<&Self>) -> Option<Self>;

    /// `self` was on one of two entities merged into one; `result` is what the survivor carries
    /// now (the survivor may be the other entity, or this one).
    fn merge(&self, result: Option<&Self>) -> Option<Self>;

    /// `self` was on an entity found lying on another, which survives; `onto` is what that one
    /// carries now.
    fn coincident(&self, onto: Option<&Self>) -> Option<Self>;
}

/// The lowest [`Provenance::ID`] an application may take.
pub const FIRST_ID: u64 = ids::USER_1;

/// `P::ID` is an application's, checked when the code using `P` is compiled.
pub struct ApplicationId<P>(std::marker::PhantomData<P>);

impl<P: Provenance> ApplicationId<P> {
    // A constant in the Rust version. Rattle has none that depend on a generic parameter, so here it is
    // checked when the code runs.
    const fn ok() {
        assert!(
            P::ID >= FIRST_ID,
            "a provenance ID below ids::USER_1 is the kernel's"
        );
    }
}

/// The attribute id `P`'s data is stored under, [`Provenance::ID`], checked when the code using
/// it is compiled: an ID below [`FIRST_ID`] is the kernel's and does not build.
///
/// ```
/// # use solidcore_ops::provenance::{id, Provenance, FIRST_ID};
/// # #[derive(Clone, PartialEq, Debug)]
/// # struct Mine;
/// # impl Provenance for Mine {
/// #     const ID: u64 = FIRST_ID;
/// #     fn split(&self, _: Option<&Self>) -> Option<Self> { None }
/// #     fn merge(&self, _: Option<&Self>) -> Option<Self> { None }
/// #     fn coincident(&self, _: Option<&Self>) -> Option<Self> { None }
/// # }
/// assert_eq!(id::<Mine>(), FIRST_ID);
/// ```
///
/// ```compile_fail,E0080
/// # use solidcore_ops::provenance::{id, Provenance, FIRST_ID};
/// # #[derive(Clone, PartialEq, Debug)]
/// # struct Kernels;
/// # impl Provenance for Kernels {
/// #     const ID: u64 = FIRST_ID - 1;
/// #     fn split(&self, _: Option<&Self>) -> Option<Self> { None }
/// #     fn merge(&self, _: Option<&Self>) -> Option<Self> { None }
/// #     fn coincident(&self, _: Option<&Self>) -> Option<Self> { None }
/// # }
/// let _ = id::<Kernels>();
/// ```
#[must_use]
pub const fn id<P: Provenance>() -> u64 {
    ApplicationId::<P>::ok();
    P::ID
}

/// Which provenance type took each ID: one type per ID, so one kind of data never reads as
/// another.
static TAKEN: std::sync::Mutex<Vec<(u64, std::any::TypeId)>> = std::sync::Mutex::new(Vec::new());

/// `P` takes its ID, or has it already.
///
/// # Errors
/// [`Error::Argument`](crate::Error::Argument) when another type took `P::ID` first.
pub fn take<P: Provenance>() -> crate::Result<()> {
    let id = id::<P>();
    let me = std::any::TypeId::of::<P>();
    let mut taken = TAKEN
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    match taken.iter().find(|(i, _)| *i == id) {
        Some((_, t)) if *t == me => Ok(()),
        Some(_) => Err(crate::Error::Argument),
        None => {
            taken.push((id, me));
            Ok(())
        }
    }
}

/// The data as the kernel's application attribute, its handlers the application's rules.
///
/// Upstream's is generic in the data. This one boxes it, because Rattle's proofs follow a
/// downcast only to a type without parameters.
#[derive(Debug)]
pub struct Carried(Box<dyn Data>);

impl Carried {
    pub fn new<P: Provenance>(data: P) -> Self {
        Self(Box::new(data))
    }

    /// The data, if it is a `P`.
    pub fn data<P: Provenance>(&self) -> Option<&P> {
        self.0.as_any().downcast_ref::<P>()
    }
}

impl Clone for Carried {
    fn clone(&self) -> Self {
        Self(self.0.clone_box())
    }
}

impl PartialEq for Carried {
    fn eq(&self, other: &Self) -> bool {
        self.0.eq_dyn(other.0.as_ref())
    }
}

/// What [`Carried`] asks of its data: a [`Provenance`] with its type out of sight.
trait Data: std::fmt::Debug + Send + Sync {
    fn clone_box(&self) -> Box<dyn Data>;
    fn as_any(&self) -> &dyn std::any::Any;
    fn eq_dyn(&self, other: &dyn Data) -> bool;
    /// [`AttributeHandlers::split`]
    fn placed_by_split(
        &self,
        view: &AttributeView<'_>,
        split: ObjectKey,
        a: ObjectKey,
        b: ObjectKey,
    ) -> Vec<Placement>;
    /// [`AttributeHandlers::merge`]
    fn placed_by_merge(
        &self,
        view: &AttributeView<'_>,
        a: ObjectKey,
        b: ObjectKey,
        result: ObjectKey,
    ) -> Vec<Placement>;
    /// [`AttributeHandlers::coincident`]
    fn placed_by_coincidence(&self, view: &AttributeView<'_>, to: ObjectKey) -> Vec<Placement>;
}

fn on<P: Provenance>(
    view: &AttributeView<'_>,
    x: ObjectKey,
) -> Option<(solidcore::geom::attribute::AttributeHandle, P)> {
    let (h, a) = view.find_attribute(x, P::ID)?;
    a.application_value::<Carried>()?
        .data::<P>()
        .map(|p| (h, p.clone()))
}

/// What `x` carries afterwards, as placements: `new` replacing what it carries.
fn place<P: Provenance>(view: &AttributeView<'_>, x: ObjectKey, new: Option<P>) -> Vec<Placement> {
    let Some(new) = new else { return Vec::new() };
    if let Some((handle, _)) = view.find_attribute(x, P::ID) {
        return vec![Placement::Edit {
            handle,
            value: AttributeValue::Application(ApplicationValue::new(Carried::new(new))),
        }];
    }
    vec![Placement::Add {
        on: x,
        attribute: Attribute::application(P::ID, Behavior::Copy, Carried::new(new)),
    }]
}

impl<P: Provenance> Data for P {
    fn clone_box(&self) -> Box<dyn Data> {
        Box::new(self.clone())
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn eq_dyn(&self, other: &dyn Data) -> bool {
        other.as_any().downcast_ref::<P>().is_some_and(|other| self == other)
    }

    fn placed_by_split(
        &self,
        view: &AttributeView<'_>,
        split: ObjectKey,
        a: ObjectKey,
        b: ObjectKey,
    ) -> Vec<Placement> {
        let mut out = Vec::new();
        for x in [a, b] {
            if x != split {
                let now = on::<P>(view, x).map(|(_, p)| p);
                out.extend(place(view, x, self.split(now.as_ref())));
            }
        }
        out
    }

    /// The store runs one merge per attribute id over both sources (`MergeInBrep`'s
    /// `Merge(data1, data2, data1)`, `geom::a_object`), so `self` is only the first source's
    /// value: each source other than the survivor is read from the view and joined onto what
    /// the survivor carries, by the application's rule (as SolidCraft's history `Tag`
    /// unites both sources' origins).
    fn placed_by_merge(
        &self,
        view: &AttributeView<'_>,
        a: ObjectKey,
        b: ObjectKey,
        result: ObjectKey,
    ) -> Vec<Placement> {
        let mut now = on::<P>(view, result).map(|(_, p)| p);
        let mut changed = false;
        for x in [a, b] {
            if x == result {
                continue;
            }
            let Some((_, from)) = on::<P>(view, x) else {
                continue;
            };
            if let Some(joined) = from.merge(now.as_ref()) {
                now = Some(joined);
                changed = true;
            }
        }
        if changed {
            place(view, result, now)
        } else {
            Vec::new()
        }
    }

    fn placed_by_coincidence(&self, view: &AttributeView<'_>, to: ObjectKey) -> Vec<Placement> {
        let now = on::<P>(view, to).map(|(_, p)| p);
        place(view, to, self.coincident(now.as_ref()))
    }
}

impl ::solidcore::geom::attribute::AttributeHandlersBase for Carried {
    fn clone_box(&self) -> Box<dyn ::solidcore::geom::attribute::AttributeHandlers> {
        Box::new(self.clone())
    }
    fn as_any(&self) -> &dyn ::std::any::Any {
        self
    }
    fn eq_dyn(&self, other: &dyn ::solidcore::geom::attribute::AttributeHandlers) -> bool {
        other.as_any().downcast_ref::<Self>().is_some_and(|other| other == self)
    }
}

impl AttributeHandlers for Carried {
    fn split(
        &self,
        view: &AttributeView<'_>,
        split: ObjectKey,
        a: ObjectKey,
        b: ObjectKey,
    ) -> solidcore::Result<Vec<Placement>> {
        Ok(self.0.placed_by_split(view, split, a, b))
    }

    fn merge(
        &self,
        view: &AttributeView<'_>,
        a: ObjectKey,
        b: ObjectKey,
        result: ObjectKey,
    ) -> solidcore::Result<Vec<Placement>> {
        Ok(self.0.placed_by_merge(view, a, b, result))
    }

    fn coincident(
        &self,
        view: &AttributeView<'_>,
        _from: ObjectKey,
        to: ObjectKey,
    ) -> solidcore::Result<Vec<Placement>> {
        Ok(self.0.placed_by_coincidence(view, to))
    }
}

/// Attaches `data` to `e` (a face or an edge), replacing what of its kind `e` carried. `P` takes
/// its ID first ([`take`]): an ID below [`FIRST_ID`] does not compile, one another type took is
/// refused.
///
/// # Errors
/// [`Error::Argument`](crate::Error::Argument) for an ID another type took; the kernel's, for an
/// entity not in `b`.
#[allow(dead_code)] // ops' own callers go through `Body::attach`
pub fn attach<P: Provenance>(b: &mut Brep, e: EntityRef, data: P) -> crate::Result<()> {
    take::<P>()?;
    put(b, e, data)
}

/// [`attach`] once `P` has its ID.
fn put<P: Provenance>(b: &mut Brep, e: EntityRef, data: P) -> crate::Result<()> {
    let old = b
        .entity_attributes(e)
        .into_iter()
        .find(|(_, a)| a.attribute_id() == P::ID)
        .map(|(h, _)| h);
    if let Some(h) = old {
        b.remove_attribute(e, h).map_err(crate::error::status)?;
    }
    b.add_attribute(
        e,
        Attribute::application(P::ID, Behavior::Copy, Carried::new(data)),
    )
    .map_err(crate::error::status)?;
    Ok(())
}

/// What of kind `P` `e` carries.
#[must_use]
pub fn read<P: Provenance>(b: &Brep, e: EntityRef) -> Option<P> {
    let (_, a) = b
        .entity_attributes(e)
        .into_iter()
        .find(|(_, a)| a.attribute_id() == P::ID)?;
    a.application_value::<Carried>()?.data::<P>().cloned()
}

/// A face or an edge of a body, by its index in an [`Order`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Carrier {
    /// Record face `i`.
    Face(usize),
    /// Record edge `i`.
    Edge(usize),
}

/// What of one kind of provenance each face and edge of a body carries, in an [`Order`]'s
/// lists ([`Body::carried`]): `None` for one that carries none.
#[derive(Clone, Debug, PartialEq)]
pub struct CarriedBy<P> {
    /// Per record face.
    pub faces: Vec<Option<P>>,
    /// Per record edge.
    pub edges: Vec<Option<P>>,
}
