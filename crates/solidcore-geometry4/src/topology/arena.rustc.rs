// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The store of a B-rep's entities. It has a file of its own for its contracts: a file with modules below it can't hold any.

use crate::error::{Result, SolidError};
use crate::topology::ids::ArenaId;
use core::marker::PhantomData;

/// A dense store of `T` addressed by typed id `I`. Items are appended; an item can
/// be removed (upstream's `delete` of a topology object, unit `topology.brep_p4`),
/// which empties its slot for good: ids are never reused, so the ids of the other
/// items do not change, and iteration skips the empty slots.
#[derive(Debug, Clone, PartialEq)]
pub struct Arena<I, T> {
    items: Vec<Option<T>>,
    live: usize,
    _id: PhantomData<fn() -> I>,
}

impl<I, T> Default for Arena<I, T> {
    fn default() -> Self {
        Self {
            items: Vec::new(),
            live: 0,
            _id: PhantomData,
        }
    }
}

impl<I: ArenaId, T> Arena<I, T> {
    /// Appends an item and returns its id.
    ///
    /// Fails with [`SolidError::InvalidInput`] if the arena already holds `u32::MAX`
    /// slots or cannot grow (allocation failure).
    pub fn insert(&mut self, item: T) -> Result<I> {
        let index = u32::try_from(self.items.len()).map_err(|_| SolidError::InvalidInput {
            operation: "topology::Arena::insert",
            reason: "arena is full",
        })?;
        self.items
            .try_reserve(1)
            .map_err(|_| SolidError::InvalidInput {
                operation: "topology::Arena::insert",
                reason: "arena cannot grow",
            })?;
        self.items.push(Some(item));
        self.live = self.live.saturating_add(1);
        Ok(I::from_index(index))
    }

    /// Removes the item with id `id` (upstream `delete`) and returns it; `None` if the
    /// id is out of range or already removed. The slot stays empty.
    pub fn remove(&mut self, id: I) -> Option<T> {
        let item = self.items.get_mut(id.index() as usize)?.take()?;
        self.live = self.live.saturating_sub(1);
        Some(item)
    }

    /// The item with id `id`, or `None` if the id is out of range or removed.
    #[must_use]
    pub fn get(&self, id: I) -> Option<&T> {
        self.items.get(id.index() as usize)?.as_ref()
    }

    /// Mutable access to the item with id `id`.
    #[must_use]
    pub fn get_mut(&mut self, id: I) -> Option<&mut T> {
        self.items.get_mut(id.index() as usize)?.as_mut()
    }

    /// Number of items (removed ones not counted).
    #[must_use]
    pub fn len(&self) -> usize {
        self.live
    }

    /// Number of slots, removed items included: the index the next item takes.
    #[must_use]
    pub fn slot_count(&self) -> usize {
        self.items.len()
    }

    /// True when the arena holds no item.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.live == 0
    }

    /// Iterates `(id, item)` in insertion order, skipping removed items.
    pub fn iter(&self) -> impl ExactSizeIterator<Item = (I, &T)> + DoubleEndedIterator + '_ {
        ArenaIter {
            inner: self.items.iter().enumerate(),
            remaining: self.live,
            _id: PhantomData,
        }
    }

    /// Iterates ids in insertion order, skipping removed items.
    pub fn ids(&self) -> impl ExactSizeIterator<Item = I> + DoubleEndedIterator + '_ {
        self.iter().map(|(id, _)| id)
    }
}

/// The iterator behind [`Arena::iter`]: `(id, item)` in insertion order, skipping
/// removed items.
#[derive(Debug, Clone)]
pub struct ArenaIter<'a, I, T> {
    inner: core::iter::Enumerate<core::slice::Iter<'a, Option<T>>>,
    remaining: usize,
    _id: PhantomData<fn() -> I>,
}

impl<'a, I: ArenaId, T> Iterator for ArenaIter<'a, I, T> {
    type Item = (I, &'a T);

    fn next(&mut self) -> Option<Self::Item> {
        // Arena length never exceeds u32::MAX (checked in `insert`), so the cast is
        // lossless.
        for (i, slot) in self.inner.by_ref() {
            if let Some(t) = slot {
                self.remaining = self.remaining.saturating_sub(1);
                return Some((I::from_index(i as u32), t));
            }
        }
        None
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        (self.remaining, Some(self.remaining))
    }
}

impl<I: ArenaId, T> DoubleEndedIterator for ArenaIter<'_, I, T> {
    fn next_back(&mut self) -> Option<Self::Item> {
        while let Some((i, slot)) = self.inner.next_back() {
            if let Some(t) = slot {
                self.remaining = self.remaining.saturating_sub(1);
                return Some((I::from_index(i as u32), t));
            }
        }
        None
    }
}

impl<I: ArenaId, T> ExactSizeIterator for ArenaIter<'_, I, T> {}
