// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Reading an SMLib part file (`.smp`, ASCII or binary): the stand-alone curves and
//! surfaces, the Boolean tree nodes and every B-rep of a part, with the attributes
//! they share, as `SmBrepData::ReadPartFromFile` does.
//!
//! Upstream: `source/SMLib/src/SmBrepData.cpp`, `source/SMLib/inc/SmBrepData.h`,
//! `source/SMLib/src/SmAttribute.cpp`.
//!
//! | Rust                         | Upstream                                         |
//! |------------------------------|--------------------------------------------------|
//! | [`read_part_from_file`]      | `SmBrepData::ReadPartFromFile`                   |
//! | [`read_part_from_db`]        | `SmBrepData::ReadPartFromDB`                     |
//! | [`read_attribute_from_db`]   | `SmBrepData::ReadAttributeFromDB`                |
//! | [`create_attribute`]         | `SmAttribute::CreateAttribute`                   |
//! | [`Part`]                     | the `r3DCurves`, `rSurfaces`, `rBooleanTreeNodes` and `rBreps` out-params |
//! | [`PartEnv`]                  | the attribute heap and the new objects' addresses |
//!
//! Deviations:
//! - **Out-params -> return value.** The part is returned as a [`Part`]. On an error
//!   nothing is returned; upstream leaves what it read so far in the caller's arrays.
//! - **Files.** [`read_part_from_file`] takes the file's bytes (no filesystem on
//!   wasm32); a file that cannot be opened is the caller's error.
//! - **Identities.** Upstream objects are known by address. [`PartEnv::key_of`] names
//!   the topology objects of each B-rep (by B-rep index) and [`PartEnv::next_key`]
//!   hands out the keys of the geometry read and of the B-reps' geometry copies, which
//!   share one [`AttributeStore`] as upstream objects share the heap; the caller keeps
//!   the two key ranges apart.
//! - **ASCII lines.** `fin.getline(sBuff, MAXSIZE)` is [`InputStream::getline`] with
//!   `MAXSIZE` 256. `SSCANF(sBuff, "<text>%ld<text>", &x)` is `scan_long`, glibc's
//!   rules for the part before the conversion (white space in the format matches any
//!   white space, other characters must match) and for `%ld` (skips white space, an
//!   optional sign, decimal digits, clamped to the `long` range on overflow); the text
//!   after the conversion cannot change the value. A failed conversion stores nothing:
//!   the counts keep their initial `0`. The `%ld` read into a `ULONG` count wraps a
//!   negative value, as upstream. The `[Curve #%ld]`, `[Surface #%ld]` and
//!   `[Brep #%ld]` indices are never used and are not scanned. The uninitialised
//!   locals `lNodeValue` and `lTotalAttributes` are `0` when nothing is stored.
//! - **Kept UV trims (not upstream).** Each B-rep's kept UV trim curves are held to
//!   their edges by a proved bound after it is built (`p2::cover_kept_uv_trim_curves`, as
//!   a B-rep file's read; tangency-labs/solidcraft#18195).
//! - **Cavities (not upstream).** Each B-rep's inside-out cavities are then turned round
//!   (`cavity_shells::orient_cavity_shells`, as a B-rep file's read).
//! - **Counts (not upstream; upstream trusts them).** A header-declared count is
//!   [`SolidError::InvalidInput`] when it is above its sanity cap
//!   ([`MAX_PART_ITEMS`] curves, surfaces, tree nodes or attributes,
//!   [`MAX_PART_BREPS`] B-reps, [`MAX_ATTRIBUTE_VALUES`] values of one attribute) or
//!   when the remaining input cannot hold the smallest record of that kind
//!   ([`DatabaseReader::ensure_available`] with the per-kind minimum sizes below).
//!   Items are appended as they are read, never preallocated. Every loop over
//!   such a count fails closed: before each item after the first the stream must be
//!   good, and each item must consume input, else [`SolidError::InvalidInput`]
//!   (upstream would go on reading nothing for the rest of the count).
//! - **Attribute table.** The placeholder table `sAttributes` is
//!   [`AttributeSink::all`]; an index first seen past its end leaves `NULL` slots
//!   below it. `MakeTopologyFromData` gets the table with each `NULL` slot standing
//!   for an unused placeholder (no record refers to it: every index read made its
//!   own); the placeholder is deleted at the end. The table is kept in step with the
//!   slots as B-reps are read (new slots appended; a `NULL` slot a later B-rep fills is
//!   updated from that B-rep's records), not rebuilt per B-rep. The attribute section reaching a
//!   `NULL` slot (upstream dereferences it) or an index past the table (upstream reads
//!   past the array) is [`SolidError::InvalidInput`].
//! - **`CreateAttribute`.** The kernel registers no attribute callbacks, so none is
//!   tried. A colour attribute with fewer than 3 doubles or a tag attribute with fewer
//!   than 8 longs (upstream reads its uninitialised stack buffer) and a behaviour
//!   outside `SmAttributeBehaviorType` (upstream casts it) are
//!   [`SolidError::InvalidInput`].
//! - **Recursion.** None here; nested curves are bounded by [`read_curve_from_db`].

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeHandle, AttributeStore, Behavior, TagData};
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::surface::surface::Surface;
use crate::topology::brep::p10::MakeTopologyOptions;
use crate::topology::brep::p10::TopologyEnv;
use crate::topology::brep_data::read_curve_from_db;
use crate::topology::brep_data::AttributeSink;
use crate::topology::brep_data::BrepData;
use crate::topology::brep_data::Keyed;
use crate::topology::brep_data::TopologyData;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};
use crate::topology::Brep;

pub const OP_PART: &str = "topology::part_file::read_part_from_db";
const OP_ATTRIBUTE: &str = "topology::part_file::read_attribute_from_db";
const OP_CREATE: &str = "topology::part_file::create_attribute";

/// Sanity cap on the stand-alone curves, surfaces, Boolean tree nodes and attributes a
/// part may declare (not upstream; upstream fixtures hold a few dozen).
pub const MAX_PART_ITEMS: u64 = 1_000_000;
/// Sanity cap on the B-reps a part may declare (not upstream; fixtures hold at most 51).
pub const MAX_PART_BREPS: u64 = 100_000;
/// Sanity cap on the longs, doubles or characters of one attribute (not upstream).
pub const MAX_ATTRIBUTE_VALUES: u64 = 1_000_000;

/// Smallest stand-alone curve or surface record: ASCII, the two separator lines and the
/// `Object Type <n>` header (at least 16 bytes); binary, the type and dimension longs
/// (a surface: the type long and the B-spline indices).
pub const MIN_GEOMETRY_BYTES: usize = 16;
/// Smallest B-rep record: ASCII, the separator lines, `//Brep Starts` and the section
/// count lines; binary, the colour (or attribute count), tolerance, flags and the
/// twelve section counts (at least 128 bytes either way).
pub const MIN_BREP_BYTES: usize = 128;
/// Smallest attribute record: ASCII, two separator lines and the five-number header
/// line (12 bytes); binary, five longs (40).
const MIN_ATTRIBUTE_BYTES_ASCII: usize = 12;
const MIN_ATTRIBUTE_BYTES_BINARY: usize = 40;

/// `MAXSIZE` of `SmBrepData.cpp`: the `getline` buffer size.
pub const MAXSIZE: usize = 256;

/// What a part file holds (upstream's out-params).
#[derive(Debug)]
pub struct Part {
    /// `r3DCurves`: the stand-alone curves, with their attribute keys.
    pub curves: Vec<Keyed<Curve>>,
    /// `rSurfaces`: the stand-alone surfaces, with their attribute keys.
    pub surfaces: Vec<Keyed<Surface>>,
    /// `rBooleanTreeNodes`: the Boolean tree nodes (see `SmMerge::BooleanTreeNodes`).
    pub boolean_tree_nodes: Vec<i64>,
    /// `rBreps`: the B-rep models.
    pub breps: Vec<Brep>,
}

/// The objects' identities and attributes of a part read (upstream: the heap and
/// the objects' addresses).
pub struct PartEnv<'a> {
    /// Owner of every attribute read and of every object's attribute list.
    pub attributes: &'a mut AttributeStore,
    /// The identity of each topology entity of the B-rep with the given index (in
    /// file order).
    pub key_of: &'a dyn Fn(usize, EntityRef) -> ObjectRef,
    /// The `SmTopology` records of the topology objects built, by identity.
    pub records: &'a mut crate::topology::topology::NotifyRecords,
    /// The next free identity for a geometry object (read or copied); incremented per
    /// object.
    pub next_key: u64,
}

/// `*rDB.GetInStreamPtr()` (upstream dereferences `NULL` without a stream).
fn stream(db: &mut DatabaseReader) -> Result<&mut InputStream> {
    db.in_stream_mut()
        .ok_or_else(|| SolidError::topology(OP_PART, TopologyFailure::NoInputStream))
}

/// `fin.getline(sBuff, MAXSIZE)`.
pub fn line(db: &mut DatabaseReader) -> Result<Vec<u8>> {
    Ok(stream(db)?.getline(MAXSIZE))
}

/// `std::isspace` in the "C" locale.
fn is_space(c: u8) -> bool {
    c == b' ' || (b'\t'..=b'\r').contains(&c)
}

fn skip_space(s: &[u8]) -> &[u8] {
    let n = s.iter().take_while(|&&c| is_space(c)).count();
    s.get(n..).unwrap_or_default()
}

/// `sscanf(line, "<prefix>%ld...", &x)`: the converted value, or `None` when `line`
/// does not match `prefix` or holds no number where the conversion starts (nothing
/// is stored).
pub fn scan_long(line: &[u8], prefix: &[u8]) -> Option<i64> {
    let mut rest = line;
    for &f in prefix {
        if is_space(f) {
            rest = skip_space(rest);
        } else {
            let (&c, tail) = rest.split_first()?;
            if c != f {
                return None;
            }
            rest = tail;
        }
    }
    // %ld
    rest = skip_space(rest);
    let (negative, digits) = match rest.split_first() {
        Some((b'-', tail)) => (true, tail),
        Some((b'+', tail)) => (false, tail),
        _ => (false, rest),
    };
    let n = digits.iter().take_while(|c| c.is_ascii_digit()).count();
    if n == 0 {
        return None;
    }
    // strtol: LONG_MIN / LONG_MAX on overflow
    let clamped = if negative { i64::MIN } else { i64::MAX };
    let mut value: i64 = 0;
    for &c in digits.get(..n)? {
        let d = i64::from(c - b'0');
        let next = if negative {
            value.checked_mul(10).and_then(|v| v.checked_sub(d))
        } else {
            value.checked_mul(10).and_then(|v| v.checked_add(d))
        };
        match next {
            Some(v) => value = v,
            None => return Some(clamped),
        }
    }
    Some(value)
}

/// A header-declared count as a loop bound: rejected above `cap` or when the remaining
/// input cannot hold `min_bytes` per item.
pub fn checked_count(
    db: &DatabaseReader,
    count: u64,
    cap: u64,
    min_bytes: usize,
    op: &'static str,
) -> Result<usize> {
    let too_big = SolidError::InvalidInput {
        operation: op,
        reason: "header-declared size exceeds the remaining input",
    };
    if count > cap {
        return Err(too_big);
    }
    let n = usize::try_from(count).map_err(|_| too_big)?;
    db.ensure_available(n, min_bytes, op)?;
    Ok(n)
}

/// The read position (`0` without a stream).
pub fn position(db: &DatabaseReader) -> usize {
    db.in_stream().map_or(0, InputStream::position)
}

/// Fail-closed check of item `i` of a counted loop, before it is read: from the second
/// item on, the stream must still be good (not upstream).
pub fn before_item(db: &DatabaseReader, i: usize, op: &'static str) -> Result<()> {
    if i > 0 && !db.in_stream().is_some_and(InputStream::good) {
        return Err(SolidError::invalid_input(
            op,
            "stream ended before the counted items",
        ));
    }
    Ok(())
}

/// Fail-closed check after an item of a counted loop: it must have consumed input
/// (not upstream).
pub fn after_item(db: &DatabaseReader, start: usize, op: &'static str) -> Result<()> {
    if position(db) == start {
        return Err(SolidError::invalid_input(
            op,
            "counted item consumed no input",
        ));
    }
    Ok(())
}

/// The placeholder table as `MakeTopologyFromData` takes it, kept in step with the
/// slots: each `NULL` slot is `unused` (made once, referenced by no record).
#[derive(Debug, Default)]
pub struct PlaceholderTable {
    pub handles: Vec<AttributeHandle>,
    pub unused: Option<AttributeHandle>,
}

impl PlaceholderTable {
    /// The handle standing for a `NULL` slot.
    fn unused(&mut self, store: &mut AttributeStore) -> Result<AttributeHandle> {
        if let Some(h) = self.unused {
            return Ok(h);
        }
        let h = store.insert(Attribute::new(ids::UNKNOWN, Behavior::StandaloneReference))?;
        self.unused = Some(h);
        Ok(h)
    }

    /// Brings the table up to date after B-rep `data` was read into `all`: appends the
    /// new slots, and updates the `NULL` slots the B-rep's records filled (a slot is
    /// filled only when an index naming it is read, so those records list it).
    pub fn update(
        &mut self,
        store: &mut AttributeStore,
        all: &[Option<AttributeHandle>],
        data: &BrepData,
    ) -> Result<()> {
        // slots filled below the old end: only indices this B-rep's records name
        let old_len = self.handles.len();
        if self.unused.is_some() {
            for &i in record_indices(data) {
                let Ok(i) = usize::try_from(i) else {
                    continue;
                };
                if i >= old_len {
                    continue;
                }
                if let (Some(slot), Some(Some(h))) = (self.handles.get_mut(i), all.get(i)) {
                    *slot = *h;
                }
            }
        }
        // new slots
        for slot in all.iter().skip(old_len) {
            let h = match slot {
                Some(h) => *h,
                None => self.unused(store)?,
            };
            self.handles.push(h);
        }
        Ok(())
    }
}

/// The attribute indices of one record.
fn topo(t: &TopologyData) -> core::slice::Iter<'_, u64> {
    t.attributes.iter()
}

/// Every attribute index the records of `data` list (the B-rep's own included).
fn record_indices(data: &BrepData) -> impl Iterator<Item = &u64> {
    data.attributes
        .iter()
        .chain(data.regions.iter().flat_map(|r| topo(&r.topology)))
        .chain(data.shells.iter().flat_map(|s| topo(&s.topology)))
        .chain(data.faceuses.iter().flat_map(|f| topo(&f.topology)))
        .chain(data.faces.iter().flat_map(|f| topo(&f.topology)))
        .chain(data.loops.iter().flat_map(|l| {
            topo(&l.topology)
                .chain(l.lu_upper_attributes.iter())
                .chain(l.lu_lower_attributes.iter())
        }))
        .chain(
            data.edgeuses
                .iter()
                .flat_map(|e| topo(&e.topology).chain(e.mate_attributes.iter())),
        )
        .chain(data.edges.iter().flat_map(|e| topo(&e.topology)))
        .chain(data.vertices.iter().flat_map(|v| topo(&v.topology)))
}

/// `delete` of each placeholder still alive.
pub fn delete_placeholders(
    store: &mut AttributeStore,
    handles: impl IntoIterator<Item = AttributeHandle>,
) -> Result<()> {
    for h in handles {
        if store.is_live(h) {
            store.destroy(h)?;
        }
    }
    Ok(())
}

/// The attribute section of [`read_part_from_db`]: the attribute count, then each
/// attribute, which replaces the placeholder of the same index on every object using
/// it (an attribute without users is dropped).
pub fn replace_attributes(
    db: &mut DatabaseReader,
    store: &mut AttributeStore,
    all: &[Option<AttributeHandle>],
) -> Result<()> {
    let ascii = db.file_type() == FileType::Ascii;

    // read total attribute count (uninitialised upstream when nothing is stored)
    let mut total: u64 = 0;
    if ascii {
        line(db)?;
        if let Some(v) = scan_long(&line(db)?, b"") {
            total = v as u64;
        }
    } else {
        total = db.read_ulong()?;
    }

    // read each attribute (bounded as the other counted sections)
    let min_bytes = if ascii {
        MIN_ATTRIBUTE_BYTES_ASCII
    } else {
        MIN_ATTRIBUTE_BYTES_BINARY
    };
    let total = checked_count(db, total, MAX_PART_ITEMS, min_bytes, OP_PART)?;
    for j in 0..total {
        before_item(db, j, OP_PART)?;
        let start = position(db);
        if ascii {
            // clear ascii white space
            line(db)?;
            line(db)?;
        }

        // read the attribute
        let attribute = read_attribute_from_db(db)?;
        after_item(db, start, OP_PART)?;

        // Replace and update attribute in sAttributes array
        let slot = all.get(j).ok_or(SolidError::InvalidInput {
            operation: OP_PART,
            reason: "attribute index past the attribute table",
        })?;
        let temp = slot.ok_or(SolidError::InvalidInput {
            operation: OP_PART,
            reason: "attribute table slot is NULL",
        })?;

        // get every object using this attribute
        let users = store.users(temp)?;

        // User may have been deleted by heal sequence in MakeTopologyFromData
        if users.is_empty() {
            continue; // delete pAttribute
        }
        let new = store.insert(attribute)?;
        // for every attribute user: substitute attribute
        for user in users {
            store.remove_attribute(user, temp, false)?;
            store.add_attribute(user, new)?;
        }
    }
    Ok(())
}

/// `SmBrepData::ReadAttributeFromDB`: reads one attribute (id, behaviour and its
/// longs, doubles and characters) and makes it with [`create_attribute`].
///
/// # Errors
///
/// A short binary stream, a missing stream, a count exceeding the remaining input;
/// those of [`create_attribute`].
pub fn read_attribute_from_db(db: &mut DatabaseReader) -> Result<Attribute> {
    // uninitialised upstream when nothing is stored
    let mut id: u64 = 0;
    let mut behavior: i64 = 0;
    let mut num_long: u64 = 0;
    let mut num_double: u64 = 0;
    let mut num_char: u64 = 0;
    let mut longs = Vec::new();
    let mut doubles = Vec::new();
    let mut chars = Vec::new();

    if db.file_type() == FileType::Ascii {
        let s = stream(db)?;
        if let Some(v) = s.extract_ulong() {
            id = v;
        }
        if let Some(v) = s.extract_long() {
            behavior = v;
        }
        if let Some(v) = s.extract_ulong() {
            num_long = v;
        }
        if let Some(v) = s.extract_ulong() {
            num_double = v;
        }
        if let Some(v) = s.extract_ulong() {
            num_char = v;
        }
        db.go_to_next_line();

        // read the longs ("<n> " each: at least two bytes)
        let n = checked_count(db, num_long, MAX_ATTRIBUTE_VALUES, 2, OP_ATTRIBUTE)?;
        for i in 0..n {
            before_item(db, i, OP_ATTRIBUTE)?;
            let start = position(db);
            longs.push(stream(db)?.extract_long().unwrap_or(0));
            after_item(db, start, OP_ATTRIBUTE)?;
        }
        if num_long > 0 {
            db.go_to_next_line();
        }
        // read the doubles
        let n = checked_count(db, num_double, MAX_ATTRIBUTE_VALUES, 2, OP_ATTRIBUTE)?;
        for i in 0..n {
            before_item(db, i, OP_ATTRIBUTE)?;
            let start = position(db);
            doubles.push(stream(db)?.extract_double().unwrap_or(0.0));
            after_item(db, start, OP_ATTRIBUTE)?;
        }
        if num_double > 0 {
            db.go_to_next_line();
        }
        // read the characters
        let n = checked_count(db, num_char, MAX_ATTRIBUTE_VALUES, 1, OP_ATTRIBUTE)?;
        for i in 0..n {
            before_item(db, i, OP_ATTRIBUTE)?;
            let start = position(db);
            chars.push(stream(db)?.get().unwrap_or(b'0'));
            after_item(db, start, OP_ATTRIBUTE)?;
        }
        if num_char > 0 {
            db.go_to_next_line();
        }
    } else {
        id = db.read_ulong()?;
        behavior = db.read_long()?;
        num_long = db.read_ulong()?;
        num_double = db.read_ulong()?;
        num_char = db.read_ulong()?;

        if num_long > 0 {
            let n = checked_count(db, num_long, MAX_ATTRIBUTE_VALUES, 8, OP_ATTRIBUTE)?;
            longs = db.read_longs(n)?.into_iter().map(|v| v as i64).collect();
        }
        if num_double > 0 {
            let n = checked_count(db, num_double, MAX_ATTRIBUTE_VALUES, 8, OP_ATTRIBUTE)?;
            doubles = db.read_doubles(n)?;
        }
        if num_char > 0 {
            let n = checked_count(db, num_char, MAX_ATTRIBUTE_VALUES, 1, OP_ATTRIBUTE)?;
            chars = db.read_characters(n)?;
        }
    }

    create_attribute(id, behavior, &longs, &doubles, &chars)
}

/// `SmAttribute::CreateAttribute`: a colour id ([`ids::COLOR`]) makes a vector
/// attribute from the first three doubles, a tag id ([`ids::TAG`]) a tag attribute
/// from the first eight longs, any other id a generic attribute holding the values.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a colour with fewer than 3 doubles, a tag with
/// fewer than 8 longs or a behaviour that is not an `SmAttributeBehaviorType` value.
pub fn create_attribute(
    attribute_id: u64,
    behavior: i64,
    longs: &[i64],
    doubles: &[f64],
    chars: &[u8],
) -> Result<Attribute> {
    let behavior = i32::try_from(behavior)
        .map_err(|_| SolidError::invalid_input(OP_CREATE, "behaviour out of range"))
        .and_then(Behavior::from_code)?;
    match attribute_id {
        ids::COLOR => match doubles {
            [x, y, z, ..] => Ok(Attribute::vector3d(
                attribute_id,
                Vec3::new(*x, *y, *z),
                behavior,
            )),
            _ => Err(SolidError::invalid_input(
                OP_CREATE,
                "colour attribute without 3 doubles",
            )),
        },
        ids::TAG => match longs {
            [a, b, c, d, e, f, g, h, ..] => {
                let tag = TagData {
                    primary_id: *a,
                    primary_ordinal: *b,
                    secondary_id_type: *c,
                    secondary_id: *d,
                    secondary_ordinal: *e,
                    third_id_type: *f,
                    third_id: *g,
                    third_ordinal: *h,
                };
                Ok(Attribute::tag(attribute_id, tag, behavior))
            }
            _ => Err(SolidError::invalid_input(
                OP_CREATE,
                "tag attribute without 8 longs",
            )),
        },
        // Just create a generic attribute
        _ => Ok(Attribute::generic(
            attribute_id,
            behavior,
            longs,
            doubles,
            chars,
        )),
    }
}
