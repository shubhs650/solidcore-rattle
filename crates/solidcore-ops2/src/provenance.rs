// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `provenance` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops1::provenance::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::geom::attribute::{
    ids, ApplicationValue, Attribute, AttributeHandlers, AttributeValue, AttributeView, Behavior,
    ObjectKey, Placement,
};
use solidcore::{Brep, EntityRef};

use crate::body::Body;
use crate::order::{self, Order};

impl Body {
    /// Attaches each of `data` to its face or edge (through `order`), replacing what of kind `P`
    /// it carried; the kernel's edits of the body carry it on from then by `P`'s rules. `P` takes
    /// its ID first: an ID below [`FIRST_ID`] does not compile, one another type took is refused.
    /// The body is edited in place, with no copy kept: on an error, the entities before the one
    /// refused carry their data.
    ///
    /// # Errors
    /// [`Error::Argument`](crate::Error::Argument) for an ID another type took or an index past
    /// the order's faces or edges; [`Error::Internal`](crate::Error::Internal) for a body a panic
    /// left unfinished; the kernel's, for an entity the body does not have.
    pub fn attach<P: Provenance>(
        &self,
        order: &Order,
        data: Vec<(Carrier, P)>,
    ) -> crate::Result<()> {
        take::<P>()?;
        let mut at = Vec::with_capacity(data.len());
        for (c, p) in data {
            let e = match c {
                Carrier::Face(i) => EntityRef::Face(order::face(order, i)?),
                Carrier::Edge(i) => EntityRef::Edge(order::edge(order, i)?),
            };
            at.push((e, p));
        }
        if self.is_poisoned() {
            return Err(crate::Error::Internal(
                "provenance::attach: the body was left unfinished by an earlier panic".to_owned(),
            ));
        }
        let mut b = self.lock();
        b.replace_attributes(
            P::ID,
            at.into_iter()
                .map(|(e, p)| (e, Attribute::application(P::ID, Behavior::Copy, Carried::new(p)))),
        )
        .map_err(crate::error::status)?;
        Ok(())
    }

    /// What of kind `P` each face and edge of `order` carries (`None` for none, or data of
    /// another type under `P`'s ID). The body is only read.
    ///
    /// # Errors
    /// [`Error::Internal`](crate::Error::Internal) for a body a panic left unfinished.
    pub fn carried<P: Provenance>(&self, order: &Order) -> crate::Result<CarriedBy<P>> {
        if self.is_poisoned() {
            return Err(crate::Error::Internal(
                "provenance::carried: the body was left unfinished by an earlier panic".to_owned(),
            ));
        }
        let b = self.lock();
        Ok(CarriedBy {
            faces: order
                .faces
                .iter()
                .map(|&f| read::<P>(&b, EntityRef::Face(f)))
                .collect(),
            edges: order
                .edges
                .iter()
                .map(|&e| read::<P>(&b, EntityRef::Edge(e)))
                .collect(),
        })
    }
}
