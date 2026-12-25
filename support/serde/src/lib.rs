// SPDX-License-Identifier: Apache-2.0
//! The serialisation layer of the solidcore port: the part of serde's API that solidcore uses,
//! with the same wire format, in ordinary code that both `rustc` and Rattle compile.
//!
//! - [`ser`]: a value writes itself to a `&mut dyn` [`ser::Sink`], and a format is one `Sink`.
//! - [`de`]: a value is read from a [`de::Content`] tree, so there is no visitor.
//!
//! In both, an impl is one plain function that isn't generic over the format, which is what Rattle can prove. A few functions
//! written by hand over serde's `Serializer` and `Deserializer` still work.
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
