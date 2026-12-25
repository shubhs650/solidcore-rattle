// SPDX-License-Identifier: Apache-2.0
//! A JSON object, sorted by its keys.

use crate::value::Value;
use serde::Serialize;
use serde::ser::{Sink, Written, entry};
use std::collections::{BTreeMap, btree_map};
use std::fmt;

/// A JSON object. Its parameters are always `String` and [`Value`].
#[derive(Clone, PartialEq)]
pub struct Map<K: Ord, V> {
    entries: BTreeMap<K, V>,
}

impl Map<String, Value> {
    pub fn new() -> Map<String, Value> {
        Map { entries: BTreeMap::new() }
    }

    pub fn with_capacity(_: usize) -> Map<String, Value> {
        Map::new()
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }

    pub fn get(&self, key: &str) -> Option<&Value> {
        self.entries.get(key)
    }

    pub fn get_mut(&mut self, key: &str) -> Option<&mut Value> {
        self.entries.get_mut(key)
    }

    pub fn contains_key(&self, key: &str) -> bool {
        self.entries.contains_key(key)
    }

    pub fn insert(&mut self, key: String, value: Value) -> Option<Value> {
        self.entries.insert(key, value)
    }

    pub fn remove(&mut self, key: &str) -> Option<Value> {
        self.entries.remove(key)
    }

    pub fn entry<S: Into<String>>(&mut self, key: S) -> btree_map::Entry<'_, String, Value> {
        self.entries.entry(key.into())
    }

    pub fn iter(&self) -> btree_map::Iter<'_, String, Value> {
        self.entries.iter()
    }

    pub fn iter_mut(&mut self) -> btree_map::IterMut<'_, String, Value> {
        self.entries.iter_mut()
    }

    pub fn keys(&self) -> btree_map::Keys<'_, String, Value> {
        self.entries.keys()
    }

    pub fn values(&self) -> btree_map::Values<'_, String, Value> {
        self.entries.values()
    }

    pub fn values_mut(&mut self) -> btree_map::ValuesMut<'_, String, Value> {
        self.entries.values_mut()
    }

    pub fn retain<F: FnMut(&String, &mut Value) -> bool>(&mut self, keep: F) {
        self.entries.retain(keep);
    }
}

impl Default for Map<String, Value> {
    fn default() -> Map<String, Value> {
        Map::new()
    }
}

impl Eq for Map<String, Value> {}

impl std::hash::Hash for Map<String, Value> {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.entries.len().hash(state);
        for (key, value) in &self.entries {
            key.hash(state);
            value.hash(state);
        }
    }
}

impl fmt::Debug for Map<String, Value> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_map().entries(self.entries.iter()).finish()
    }
}

impl std::ops::Index<&str> for Map<String, Value> {
    type Output = Value;

    fn index(&self, key: &str) -> &Value {
        match self.entries.get(key) {
            Some(value) => value,
            None => panic!("no entry found for key"),
        }
    }
}

impl std::ops::IndexMut<&str> for Map<String, Value> {
    fn index_mut(&mut self, key: &str) -> &mut Value {
        match self.entries.get_mut(key) {
            Some(value) => value,
            None => panic!("no entry found for key"),
        }
    }
}

impl IntoIterator for Map<String, Value> {
    type Item = (String, Value);
    type IntoIter = btree_map::IntoIter<String, Value>;

    fn into_iter(self) -> btree_map::IntoIter<String, Value> {
        self.entries.into_iter()
    }
}

impl<'a> IntoIterator for &'a Map<String, Value> {
    type Item = (&'a String, &'a Value);
    type IntoIter = btree_map::Iter<'a, String, Value>;

    fn into_iter(self) -> btree_map::Iter<'a, String, Value> {
        self.entries.iter()
    }
}

impl<'a> IntoIterator for &'a mut Map<String, Value> {
    type Item = (&'a String, &'a mut Value);
    type IntoIter = btree_map::IterMut<'a, String, Value>;

    fn into_iter(self) -> btree_map::IterMut<'a, String, Value> {
        self.entries.iter_mut()
    }
}

impl FromIterator<(String, Value)> for Map<String, Value> {
    fn from_iter<I: IntoIterator<Item = (String, Value)>>(entries: I) -> Map<String, Value> {
        let mut map = Map::new();
        for (key, value) in entries {
            map.insert(key, value);
        }
        map
    }
}

impl Extend<(String, Value)> for Map<String, Value> {
    fn extend<I: IntoIterator<Item = (String, Value)>>(&mut self, entries: I) {
        for (key, value) in entries {
            self.insert(key, value);
        }
    }
}

impl Serialize for Map<String, Value> {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        sink.open_object()?;
        for (key, value) in self.entries.iter() {
            entry(sink, key, value)?;
        }
        sink.close_object()
    }
}
