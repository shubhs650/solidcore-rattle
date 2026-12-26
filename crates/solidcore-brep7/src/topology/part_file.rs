// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::part_file` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::topology::part_file::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeHandle, AttributeStore, Behavior, TagData};
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::surface::surface::Surface;
use crate::topology::brep::p10::{make_topology_from_data, MakeTopologyOptions, TopologyEnv};
use crate::topology::brep_data::{
    read_curve_from_db, read_surface_from_db, AttributeSink, BrepData, Keyed, TopologyData,
};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};
use crate::topology::Brep;

/// `SmBrepData::ReadPartFromFile`: reads a part from the contents of a database file
/// of `file_type` (see [`read_part_from_db`]).
///
/// # Errors
///
/// Those of [`read_part_from_db`].
pub fn read_part_from_file(
    k: &mut Kernel,
    data: Vec<u8>,
    file_type: FileType,
    env: &mut PartEnv<'_>,
) -> Result<Part> {
    // create databaseIO for operation
    let mut db = DatabaseReader::new();
    db.open_for_read(data, file_type);

    // pass the call along
    read_part_from_db(k, &mut db, env)
}

/// `SmBrepData::ReadPartFromDB`: reads the part summary (curve, surface, tree node and
/// B-rep counts; the curve count carries the database version and the surface count
/// the healer version, each as millions), then the stand-alone curves (dimension 3)
/// and surfaces, the Boolean tree nodes and the B-reps, each read with attributes and
/// built by `MakeTopologyFromData(pBrepData, sAttributes, FALSE)` (not upstream: each
/// B-rep's kept UV trim curves are then held to their edges by a proved bound, as a B-rep
/// file's read holds them, `p2::cover_kept_uv_trim_curves`). For a version
/// above 30 the attributes follow; each replaces its placeholder on every object
/// using it, and the placeholders are deleted.
///
/// # Errors
///
/// Those of [`read_curve_from_db`], [`read_surface_from_db`],
/// [`BrepData::read_from_db`], [`make_topology_from_data`] and
/// [`read_attribute_from_db`]; a short binary stream, a missing stream, a count
/// exceeding the remaining input; [`SolidError::InvalidInput`] for an attribute
/// index past the placeholder table or on a `NULL` slot; those of the cover of each
/// B-rep's kept UV trim curves.
pub fn read_part_from_db(
    k: &mut Kernel,
    db: &mut DatabaseReader,
    env: &mut PartEnv<'_>,
) -> Result<Part> {
    let ascii = db.file_type() == FileType::Ascii;
    let mut version: u64 = 30;
    let mut healer_version: u64 = 0;

    // SmTArray<SmAttribute*> sAttributes;
    let mut all: Vec<Option<AttributeHandle>> = Vec::new();

    db.begin_reading();

    let mut total_curves: u64 = 0;
    let mut total_surfaces: u64 = 0;
    let mut total_breps: u64 = 0;
    let mut total_tree_nodes: u64 = 0;

    // read counts for stand-alone curves
    if ascii {
        line(db)?; // //[Output Summary]
        if let Some(v) = scan_long(&line(db)?, b"//   (1) ") {
            total_curves = v as u64;
        }
    } else {
        total_curves = db.read_ulong()?;
    }

    // extract version number embedded within the curve count
    if total_curves > 1_000_000 {
        version = total_curves / 1_000_000;
        total_curves %= 1_000_000;
        db.set_version(version);
    }
    // else: WARN "Database being read has no lDBVersionNumber"

    // read counts for stand-alone surfaces
    if ascii {
        if let Some(v) = scan_long(&line(db)?, b"//   (2) ") {
            total_surfaces = v as u64;
        }
    } else {
        // version >= 40: ignore(sizeof(long long) - sizeof(long)) skips nothing on LP64
        total_surfaces = db.read_ulong()?;
    }

    // extract Healer version number embedded within the Surface count
    if total_surfaces > 1_000_000 {
        healer_version = total_surfaces / 1_000_000;
        total_surfaces %= 1_000_000;
    }
    // else: WARN "Database being read has no lHealerVersion"

    // read counts for stand-alone boolean trees, and brep Models
    if ascii {
        if let Some(v) = scan_long(&line(db)?, b"//   (3) ") {
            total_tree_nodes = v as u64;
        }
        if let Some(v) = scan_long(&line(db)?, b"//   (4) ") {
            total_breps = v as u64;
        }
    } else {
        total_tree_nodes = db.read_ulong()?;
        total_breps = db.read_ulong()?;
    }

    // stand-alone curves - no approximations
    let geometry_bytes = MIN_GEOMETRY_BYTES;
    let n = checked_count(db, total_curves, MAX_PART_ITEMS, geometry_bytes, OP_PART)?;
    let mut curves = Vec::new();
    for i in 0..n {
        before_item(db, i, OP_PART)?;
        let start = position(db);
        if ascii {
            line(db)?;
            line(db)?; // [Curve #i]
        }
        let mut attrs = AttributeSink::new(&mut *env.attributes, &mut all, env.next_key);
        let c = read_curve_from_db(k, 3, version, &mut attrs, db, true)?;
        env.next_key = attrs.next_key();
        curves.push(c);
        after_item(db, start, OP_PART)?;
    }

    // stand-alone surfaces - no approximations
    let n = checked_count(db, total_surfaces, MAX_PART_ITEMS, geometry_bytes, OP_PART)?;
    let mut surfaces = Vec::new();
    for j in 0..n {
        before_item(db, j, OP_PART)?;
        let start = position(db);
        if ascii {
            line(db)?;
            line(db)?; // [Surface #j]
        }
        let mut attrs = AttributeSink::new(&mut *env.attributes, &mut all, env.next_key);
        let s = read_surface_from_db(k, version, &mut attrs, db, true)?;
        env.next_key = attrs.next_key();
        surfaces.push(s);
        after_item(db, start, OP_PART)?;
    }

    // boolean trees
    let node_bytes = if ascii { 1 } else { 8 };
    let n = checked_count(db, total_tree_nodes, MAX_PART_ITEMS, node_bytes, OP_PART)?;
    if ascii {
        // Read Line With title
        line(db)?;
        line(db)?;
    }
    let mut boolean_tree_nodes = Vec::new();
    for m in 0..n {
        before_item(db, m, OP_PART)?;
        let start = position(db);
        let node = if ascii {
            scan_long(&line(db)?, b"").unwrap_or(0)
        } else {
            db.read_long()?
        };
        boolean_tree_nodes.push(node);
        after_item(db, start, OP_PART)?;
    }

    // ASCII white space
    if ascii {
        line(db)?;
        line(db)?;
    }

    // Brep Models
    let n = checked_count(db, total_breps, MAX_PART_BREPS, MIN_BREP_BYTES, OP_PART)?;
    let mut breps = Vec::new();
    let mut table = PlaceholderTable::default();
    for i in 0..n {
        before_item(db, i, OP_PART)?;
        let start = position(db);
        if ascii {
            line(db)?;
            line(db)?;
            line(db)?; // [Brep #k]
        }

        // allocate an empty and initialized SmBrep object
        let mut b = Brep::new_with_infinite_region()?;

        // read the BrepData
        let mut attrs = AttributeSink::new(&mut *env.attributes, &mut all, env.next_key);
        let mut data = BrepData::read_from_db(k, version, &mut attrs, db, true)?;
        env.next_key = attrs.next_key();

        // Set pBrepData Healer Version
        data.set_healer_version(healer_version);

        // Build Brep Model from BrepData
        //   FALSE: do not force creation of uv trim curves.
        table.update(env.attributes, &all, &data)?;
        let key_of = env.key_of;
        let key = move |e: EntityRef| key_of(i, e);
        let mut topology_env = TopologyEnv {
            all_attributes: &table.handles,
            attributes: &mut *env.attributes,
            key_of: &key,
            records: &mut *env.records,
            next_key: env.next_key,
        };
        let options = MakeTopologyOptions {
            make_uv_trim_curves: false,
            ..MakeTopologyOptions::default()
        };
        make_topology_from_data(k, &mut b, &mut data, &mut topology_env, options)?;
        env.next_key = topology_env.next_key;
        // not upstream: every UV trim curve the part keeps is held to its edge by a proved
        // bound, as a B-rep file's read holds it after its end check
        // (`p2::cover_kept_uv_trim_curves`)
        crate::topology::brep::p2::cover_kept_uv_trim_curves(k, &mut b, false)?;
        // not upstream: a cavity whose shell the part turns inside out is read as a cavity
        // (`cavity_shells::orient_cavity_shells`, as a B-rep file's read)
        crate::topology::brep::cavity_shells::orient_cavity_shells(k, &mut b)?;
        breps.push(b);
        after_item(db, start, OP_PART)?;
    }

    // Now read in attributes - the placeholders collected in the table are replaced
    // by the real attributes, which are in the same order in the file.
    if version > 30 {
        let replaced = replace_attributes(db, env.attributes, &all);
        // SmObjsDelete<SmAttribute *> sCleanAttributes(&sAttributes)
        let cleaned = delete_placeholders(env.attributes, all.iter().flatten().copied());
        replaced?;
        cleaned?;
    }
    if let Some(h) = table.unused {
        delete_placeholders(env.attributes, [h])?;
    }

    db.end_reading();

    Ok(Part {
        curves,
        surfaces,
        boolean_tree_nodes,
        breps,
    })
}
