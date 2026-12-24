// SPDX-License-Identifier: Apache-2.0
// Added by the port to Rattle: see docs/PORTING-RULES.md.
//! `&T` and `&mut T` as one parameter. Rattle's references don't have `Deref` as a trait yet.

/// A reference to a `Target`.
pub(crate) trait Reference {
    /// What it points to.
    type Target;

    /// What it points to.
    fn target(&self) -> &Self::Target;
}

/// A reference that its target can be changed through.
pub(crate) trait ReferenceMut: Reference {
    /// What it points to.
    fn target_mut(&mut self) -> &mut Self::Target;
}

impl<T> Reference for &T {
    type Target = T;

    fn target(&self) -> &T {
        self
    }
}

impl<T> Reference for &mut T {
    type Target = T;

    fn target(&self) -> &T {
        self
    }
}

impl<T> ReferenceMut for &mut T {
    fn target_mut(&mut self) -> &mut T {
        self
    }
}
