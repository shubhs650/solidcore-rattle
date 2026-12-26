// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep_data` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::brep_data::*;
pub(crate) use ::solidcore_brep2::topology::brep_data::*;
use crate::methods::*;

use crate::curve::composite_curve::CompositeCurve;
use crate::curve::curve::p2::{BSPLINE_CURVE_TYPE, COMPOSITE_CURVE_TYPE};
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::surface::p2::{B_SPLINE_SURFACE_TYPE, OFFSET_SURFACE_TYPE};
use crate::surface::surface::Surface;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// `UNSURE`: the "not set" value of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE as UNSURE;

/// Methods of [`BrepData`] that need more than its own crate has.
pub trait BrepDataInBrep4: Sized {
    fn read_from_db(
        k: &Kernel,
        version: u64,
        attrs: &mut AttributeSink<'_>,
        db: &mut DatabaseReader,
        persist_attribs: bool,
    ) -> Result<Self>;
    fn read_from_file(k: &Kernel, data: Vec<u8>, file_type: FileType) -> Result<Self>;
}

impl BrepDataInBrep4 for BrepData {
    /// `SmBrepData::ReadFromDB`: reads a B-rep written with database version `version`
    /// (attributes only when `version > 30` and `persist_attribs`): the properties
    /// (color or attribute indices, zone tolerance for `version <= 43`, manifold
    /// flag, the obsolete composites flag, region count and start), then the region,
    /// shell, composite face, faceuse, face, loop, composite edge, edge use, edge and
    /// vertex sections, the UV curves (dimension 2), the 3D curves (dimension 3) and the
    /// surfaces. ASCII streams have comment lines between the sections, which are
    /// skipped. The new object is built with `SmBrepData(TRUE, SM_DS_SMLIB)`.
    ///
    /// # Errors
    ///
    /// Those of [`read_curve_from_db`] and [`read_surface_from_db`]; a short binary
    /// stream, a missing stream, a count exceeding the remaining input.
    fn read_from_db(
        k: &Kernel,
        version: u64,
        attrs: &mut AttributeSink<'_>,
        db: &mut DatabaseReader,
        persist_attribs: bool,
    ) -> Result<Self> {
        // uninitialised upstream (see the module docs)
        let mut count: u64;
        let mut index: u64 = 0;

        // allocate new BrepData object
        let mut bd = Self::new(1, DataSourceType::SmLib);
        let ascii = is_ascii(db);

        // read Brep properties: color, tol, bManifold, bmakeComposites, numRegions,
        // StartRegion
        if ascii {
            next_line(db); // Brep Starts
            if version > 30 && persist_attribs {
                bd.attributes = attrs.read_indices(db)?;
            } else {
                let s = stream(db)?;
                ext_double(s, &mut bd.color.x);
                ext_double(s, &mut bd.color.y);
                ext_double(s, &mut bd.color.z);
                next_line(db);
            }
            // tolerance: version > 43 is the NewTol model (compiled out)
            if version <= 43 {
                ext_double(stream(db)?, &mut bd.zone_tol_3d);
            }
            next_line(db);
            // manifold flag
            ext_int(stream(db)?, &mut bd.manifold);
            next_line(db);
            // obsolete makeComposites flag
            let mut make_composites: i32 = 0;
            ext_int(stream(db)?, &mut make_composites);
            next_line(db);
            next_line(db); // blank line
            next_line(db); // Region Data
            ext_ulong(stream(db)?, &mut bd.num_regions);
            next_line(db);
            ext_ulong(stream(db)?, &mut bd.start_region);
            next_line(db);
            next_line(db); // column comment
        } else {
            if version > 30 && persist_attribs {
                bd.attributes = attrs.read_indices(db)?;
            } else {
                let c = db.read_doubles(3)?;
                bd.color = Vec3::new(
                    c.first().copied().unwrap_or(0.0),
                    c.get(1).copied().unwrap_or(0.0),
                    c.get(2).copied().unwrap_or(0.0),
                );
            }
            if version <= 43 {
                bd.zone_tol_3d = db.read_double()?;
            }
            bd.manifold = db.read_boolean()?;
            let _make_composites = db.read_boolean()?;
            bd.num_regions = db.read_ulong()?;
            bd.start_region = db.read_ulong()?;
        }

        // Region Data
        let n = checked_count(db, bd.num_regions, OP_READ)?;
        for _ in 0..n {
            ensure_more(db.in_stream(), OP_READ)?;
            let mut r = RegionData::zeroed();
            r.read_from_db(version, attrs, db, persist_attribs)?;
            bd.regions.push(r);
        }

        // Shells
        if ascii {
            next_line(db); // blank line
            next_line(db); // Shell Data
            count = ext_ulong_init(stream(db)?, OP_READ)?; // lCount's first extraction
            next_line(db);
            next_line(db); // faceuse shell columns
            next_line(db); // wire edge shell columns
            next_line(db); // vertex shell columns
        } else {
            count = db.read_ulong()?;
        }
        let n = checked_count(db, count, OP_READ)?;
        for _ in 0..n {
            ensure_more(db.in_stream(), OP_READ)?;
            let mut r = ShellData::zeroed();
            r.read_from_db(version, attrs, db, persist_attribs)?;
            bd.shells.push(r);
        }

        // Composite Faces
        bd.cfaces = read_composite_list(db, &mut count, &mut index, false)?;

        // Faceuse Data
        if ascii {
            next_line(db); // blank line
            next_line(db); // Faceuse Data
            ext_ulong(stream(db)?, &mut count);
            next_line(db);
            next_line(db); // columns
        } else {
            count = db.read_ulong()?;
        }
        let n = checked_count(db, count, OP_READ)?;
        for _ in 0..n {
            ensure_more(db.in_stream(), OP_READ)?;
            let mut r = FaceuseData::zeroed();
            r.read_from_db(version, attrs, db, persist_attribs)?;
            bd.faceuses.push(r);
        }

        // Face Data
        if ascii {
            next_line(db); // blank line
            next_line(db); // Face Data
            ext_ulong(stream(db)?, &mut count);
            next_line(db);
            next_line(db); // columns
            next_line(db); // domain columns
        } else {
            count = db.read_ulong()?;
        }
        let n = checked_count(db, count, OP_READ)?;
        for _ in 0..n {
            ensure_more(db.in_stream(), OP_READ)?;
            let mut r = FaceData::zeroed();
            r.read_from_db(version, attrs, db, persist_attribs)?;
            bd.faces.push(r);
        }

        // Loop Data
        if ascii {
            next_line(db); // blank line
            next_line(db); // Loop Data
            ext_ulong(stream(db)?, &mut count);
            next_line(db);
            next_line(db); // edge use loop columns
            next_line(db); // vertex loop columns
        } else {
            count = db.read_ulong()?;
        }
        let n = checked_count(db, count, OP_READ)?;
        for _ in 0..n {
            ensure_more(db.in_stream(), OP_READ)?;
            let mut r = LoopData::zeroed();
            r.read_from_db(version, attrs, db, persist_attribs)?;
            bd.loops.push(r);
        }

        // Composite Edges
        bd.cedges = read_composite_list(db, &mut count, &mut index, true)?;

        // Edgeuse Data
        if ascii {
            next_line(db); // blank line
            next_line(db); // Edgeuse Data
            ext_ulong(stream(db)?, &mut count);
            next_line(db);
            for _ in 0..4 {
                next_line(db); // columns of the four edge use types
            }
        } else {
            count = db.read_ulong()?;
        }
        let n = checked_count(db, count, OP_READ)?;
        for _ in 0..n {
            ensure_more(db.in_stream(), OP_READ)?;
            let mut r = EuData::zeroed();
            r.read_from_db(version, attrs, db, persist_attribs)?;
            bd.edgeuses.push(r);
        }

        // Edge Data
        if ascii {
            next_line(db); // blank line
            next_line(db); // Edge Data
            ext_ulong(stream(db)?, &mut count);
            next_line(db);
            next_line(db); // columns
        } else {
            count = db.read_ulong()?;
        }
        let n = checked_count(db, count, OP_READ)?;
        for _ in 0..n {
            ensure_more(db.in_stream(), OP_READ)?;
            let mut r = EdgeData::zeroed();
            r.read_from_db(version, attrs, db, persist_attribs)?;
            bd.edges.push(r);
        }

        // Vertex Data
        if ascii {
            next_line(db); // blank line
            next_line(db); // Vertex Data
            ext_ulong(stream(db)?, &mut count);
            next_line(db);
            next_line(db); // columns
        } else {
            count = db.read_ulong()?;
        }
        let n = checked_count(db, count, OP_READ)?;
        for _ in 0..n {
            ensure_more(db.in_stream(), OP_READ)?;
            let mut r = VertexData::zeroed();
            r.read_from_db(version, attrs, db, persist_attribs)?;
            bd.vertices.push(r);
        }

        // UV-Curve Data
        if ascii {
            next_line(db); // blank line
            next_line(db); // UV-Curve Data
            ext_ulong(stream(db)?, &mut count);
            next_line(db);
        } else {
            count = db.read_ulong()?;
        }
        let n = checked_count(db, count, OP_READ)?;
        for _ in 0..n {
            ensure_more(db.in_stream(), OP_READ)?;
            if ascii {
                ext_ulong(stream(db)?, &mut index);
                next_line(db);
            }
            let c = read_curve_from_db(k, 2, version, attrs, db, persist_attribs)?;
            bd.uv_curves.push(c);
        }

        // 3D-Curve Data
        if ascii {
            next_line(db);
            next_line(db); // 3D-Curve Data
            ext_ulong(stream(db)?, &mut count);
            next_line(db);
        } else {
            count = db.read_ulong()?;
        }
        let n = checked_count(db, count, OP_READ)?;
        for _ in 0..n {
            ensure_more(db.in_stream(), OP_READ)?;
            if ascii {
                ext_ulong(stream(db)?, &mut index);
                next_line(db);
            }
            let c = read_curve_from_db(k, 3, version, attrs, db, persist_attribs)?;
            bd.curves_3d.push(c);
        }

        // Surface Data
        if ascii {
            next_line(db);
            next_line(db); // Surface Data
            ext_ulong(stream(db)?, &mut count);
            next_line(db);
        } else {
            count = db.read_ulong()?;
        }
        let n = checked_count(db, count, OP_READ)?;
        for _ in 0..n {
            ensure_more(db.in_stream(), OP_READ)?;
            if ascii {
                ext_ulong(stream(db)?, &mut index);
                next_line(db);
            }
            let s = read_surface_from_db(k, version, attrs, db, persist_attribs)?;
            bd.surfaces.push(s);
        }

        Ok(bd)
    }

    /// `SmBrepData::ReadFromFile`: reads one B-rep from the contents of a database file
    /// of `file_type`, without attributes. The version comes from the header
    /// (`Version <n>` in ASCII, `'V'` and a long in binary; a file not starting with
    /// `V`, after at most one leading newline, is version 30), and from version 42 on
    /// the healer version (`Healer Version <n>` / `'H'` and a long) follows; it is
    /// stored in the result.
    ///
    /// # Errors
    ///
    /// Those of [`Self::read_from_db`]; a short header.
    fn read_from_file(k: &Kernel, data: Vec<u8>, file_type: FileType) -> Result<Self> {
        let mut db = DatabaseReader::new();
        db.open_for_read(data, file_type);

        // virtual preRead for derived classes - base class does nothing
        db.begin_reading();

        let ascii = file_type == FileType::Ascii;
        let first = {
            let s = stream(&mut db)?;
            // (char)rFileIn.get(): EOF becomes (char)-1
            let mut c = s.get().unwrap_or(0xFF);
            if c == 10 {
                c = s.get().unwrap_or(0xFF);
            }
            s.unget(); // peek was not working in VS10
            c
        };

        // lDBVersionNumber is uninitialised upstream (see the module docs)
        let version: u64;
        let mut healer_version: u64 = 0;
        if first != b'V' {
            version = 30;
        } else if ascii {
            let s = stream(&mut db)?;
            let _ = s.extract_word_limited(HEADER_WORD); // "Version"
            version = ext_ulong_init(s, OP_READ)?;
            next_line(&mut db);
        } else {
            let _header = db.read_char()?; // 'V'
                                           // status ignored upstream; a short read is an error here
            version = db.read_ulong()?;
            // version >= 40: ignore(sizeof(long long) - sizeof(long)) skips nothing on
            // LP64
        }

        db.set_version(version);

        // SM_CURRENT_DATABASE_VERSION 42 added the healer version to the files.
        if version > 41 {
            if ascii {
                let s = stream(&mut db)?;
                let _ = s.extract_word_limited(HEADER_WORD); // "Healer"
                let _ = s.extract_word_limited(HEADER_WORD); // "Version"
                ext_ulong(s, &mut healer_version);
                next_line(&mut db);
            } else {
                let _header = db.read_char()?; // 'H'
                healer_version = db.read_ulong()?;
            }
        }

        // pass the call along, without attributes
        let mut store = AttributeStore::new();
        let mut all = Vec::new();
        let mut attrs = AttributeSink::new(&mut store, &mut all, 0);
        let mut bd = Self::read_from_db(k, version, &mut attrs, &mut db, false)?;
        bd.set_healer_version(healer_version);

        // virtual postRead for derived classes - base class does nothing
        db.end_reading();
        Ok(bd)
    }
}

/// `SmBrepData::ReadSurfaceFromDB`: reads one surface. The type header comes first;
/// for `version > 32` the surface is read by [`Surface::read_from_db`]; up to version
/// 32 only B-spline surfaces and offset surfaces (radius, then a B-spline base)
/// exist. With `version > 30` and `persist_attribs` the surface's attribute indices
/// follow and each indexed attribute present in the table is added to the surface.
///
/// # Errors
///
/// `SM_ERR` for another type up to version 32; those of
/// [`OffsetSurface::new`] for an offset surface; [`SolidError::InvalidInput`] for an attribute index past the table (upstream reads
/// past the array), an ASCII type header that could not be read, or an exhausted
/// [`AttributeSink`] key domain; `SM_ERR` for a procedural blend whose net is not proved
/// within its bound of its definition again (not upstream: the read surface is an
/// operand, [`crate::surface::procedural_blend::ProceduralBlend::recertify`]); those of
/// the surface readers.
pub fn read_surface_from_db(
    k: &Kernel,
    version: u64,
    attrs: &mut AttributeSink<'_>,
    db: &mut DatabaseReader,
    persist_attribs: bool,
) -> Result<Keyed<Surface>> {
    let key = attrs.new_key()?;

    // read surface type
    let ty = db
        .read_type(false)?
        .type_code
        .ok_or(SolidError::InvalidInput {
            operation: OP_SURFACE,
            reason: "surface type header could not be read",
        })?;

    // branch on database version number
    let surface = if version > 32 {
        Surface::read_from_db(k, ty, db, version)?
    } else {
        match ty {
            B_SPLINE_SURFACE_TYPE => Surface::from(BSplineSurface::read_from_db(db, version)?),
            OFFSET_SURFACE_TYPE => {
                // read offsetRadius
                let mut offset_radius = 0.0;
                if is_ascii(db) {
                    ext_double(stream(db)?, &mut offset_radius);
                    next_line(db);
                } else {
                    offset_radius = db.read_double()?;
                }
                // read the base surface
                let base = BSplineSurface::read_from_db(db, version)?;
                Surface::from(OffsetSurface::new(
                    k,
                    offset_radius,
                    Surface::from(base),
                    true,
                    SS_UNKNOWN,
                )?)
            }
            _ => {
                return Err(SolidError::topology(
                    OP_SURFACE,
                    TopologyFailure::RecordTypeUnknown { type_code: ty },
                ))
            }
        }
    };

    // not upstream (§7 invariant 8): a blend by its definition read from a record is an
    // operand only once its net is proved within its bound of its definition again; a
    // record whose net is not is refused (a cancel, or a spent certificate budget, passes
    // through as it is)
    if let Some(blend) = surface.procedural_blend() {
        blend.recertify(k).map_err(|e| {
            if e.is_cancelled() || e.is_not_certified() {
                return e;
            }
            Failure::new(OP_SURFACE, TopologyFailure::BlendRecordNotProved)
                .caused_by(e)
                .into_error()
        })?;
    }

    // for current versions - read attributes
    if version > 30 && persist_attribs {
        let indices = attrs.read_indices(db)?;
        for i in indices {
            let slot = usize::try_from(i)
                .ok()
                .and_then(|i| attrs.all.get(i))
                .ok_or(SolidError::InvalidInput {
                    operation: OP_SURFACE,
                    reason: "attribute index past the attribute table",
                })?;
            if let Some(h) = *slot {
                attrs.store.add_attribute(key, h)?;
            }
        }
    }

    Ok(Keyed {
        key,
        object: surface,
    })
}
