// SPDX-License-Identifier: Apache-2.0
//! The serialisation layer of the solidcore port: the part of serde's API that solidcore uses,
//! with the same wire format, in ordinary code that both `rustc` and Rattle compile.
//!
//! - [`ser`] keeps serde's `Serialize` and `Serializer` as they are, so a hand-written format
//!   (the record's binary form) carries over unchanged. Its trait signatures and the tagged
//!   serializer in `private` follow serde 1.0.230 (MIT OR Apache-2.0, David Tolnay and Erick
//!   Tryzelaar).
//! - [`de`] is new. Every value is read from a [`de::Content`] tree, so an impl is one plain,
//!   non-generic function, and there is no visitor.
//!
//! There is no derive macro, because Rattle has none: `tools/port` writes the impls that serde's
//! derives would, as code that a person can read and edit.

pub mod de;
pub mod ser;

#[doc(hidden)]
#[path = "private.rs"]
pub mod __private;

pub use de::{Deserialize, Deserializer};
pub use ser::{Serialize, Serializer};
