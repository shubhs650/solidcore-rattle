// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p7` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::topology::brep::p7::*;
pub(crate) use ::solidcore_brep5::topology::brep::p7::*;
pub(crate) use ::solidcore_brep6::topology::brep::p7::*;
use crate::methods::*;

use crate::boolean::merge::p1::{MergeState, VertexCopy};
use crate::boolean::merge::p2::{make_faceuse_with, MergeContext, MergeOperand, TopologyCopy};
use crate::boolean::topology_intersector::p1::{Relations, TopologyIntersector};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::attribute::ObjectKey;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::zone_tol3d;
use crate::geom::tools::{
    find_coincident_edge, find_first_vertex_within_tol_to_pnt, CoincidentEdgeQuery, VertexMatch,
};
use crate::intersect::curve_class::p1::{CurveClassification, CurveInterval};
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::curve_class::p6::{MergeContext as ClassMergeContext, MergeIntervalBrep};
use crate::intersect::point_class::{ClassGeometry, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO, EFF_ZERO_DEG, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::InValueType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p2 as qf2;
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::brep::cavity_shells;
use crate::topology::brep::p1;
use crate::topology::brep::p10::{self, MakeTopologyOptions, TopologyEnv};
use crate::topology::brep::p2;
use crate::topology::brep::p4;
use crate::topology::brep::p6;
use crate::topology::brep_data::BrepData;
use crate::topology::database_io::FileType;
use crate::topology::edge as ed;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3::{IntersectObject, IntersectObjects};
use crate::topology::topology_traverser::{self as tt, Marks};
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, RegionId, ShellId, VertexId, VertexuseId,
};

/// `MakeTopologyFromData(pBrepData, sAttributes, bMakeUVTrimCurves, bAddAnalytics,
/// bForceSameTol)` (unit `topology.brep_p10`) with the defaults `bCheckUVCurves =
/// FALSE`, `bAlwaysHeal = FALSE`, `bHealerIsEnabled = TRUE`. `ReadFromFile` passes an
/// empty local `sAttributes`, so the records' attribute indices refer to nothing.
fn make_topology_from_data(
    k: &mut Kernel,
    b: &mut Brep,
    data: &mut BrepData,
    env: &mut TopologyEnv<'_>,
    make_uv_trim_curves: bool,
    add_analytics: bool,
    force_same_tol: bool,
) -> Result<()> {
    // SmTArray<SmAttribute*> sAttributes; (empty)
    let saved = std::mem::take(&mut env.all_attributes);
    let r = p10::make_topology_from_data(
        k,
        b,
        data,
        env,
        MakeTopologyOptions {
            make_uv_trim_curves,
            add_analytics,
            force_same_tol,
            check_uv_trim_curves: false,
            always_heal: false,
            healer_enabled: true,
        },
    );
    env.all_attributes = saved;
    r
}

/// `SmMerge sMerge(ctx, pDestinationBrep, this, pDestinationBrep->GetTolerance(), 20 deg)`,
/// then per face the `GetBrep() == this` check (`SM_ERR`) and its
/// `MakeFaceuse(pFace->GetUpwardFaceuse(), .., NULL, &sNewFaceList)` with the context's
/// `DoingBoolean` set (`SmTemporaryChangeValue`). Ordinary `MakeFaceuse` errors are
/// ignored (`SE`) unless the caller requires a checked transfer.
/// The copy notifications name source and destination entities through the one identity
/// space of `env` (`this_face` for the new faces): entities whose arena ids coincide share
/// an identity.
fn merge_copy_faces(
    mut context: MergeContext<'_>,
    src: &mut Brep,
    dest: &mut Brep,
    faces: &[FaceId],
    relations: &mut Relations,
    copy: &mut TopologyCopy<'_>,
    mut copies: Option<&mut FaceCopyReport>,
) -> Result<Vec<FaceId>> {
    let mut new_faces = Vec::new();
    let on_failure = copies.as_ref().and_then(|r| r.on_failure);
    for &f in faces {
        if !face_in_brep(src, f)? {
            return Err(SolidError::topology(OP, TopologyFailure::NotInBrep));
        }
        let faceuse = fp2::upward_faceuse(src, f)?
            .ok_or(SolidError::invalid_input(OP, "face without face use"))?;
        let doing_boolean = context.kernel().context.doing_boolean();
        context.kernel_mut().context.set_doing_boolean(true);
        let mut list = Vec::new();
        let made = make_faceuse_with(
            context.reborrow(),
            dest,
            src,
            faceuse,
            None,
            relations,
            copy,
            Some(&mut list),
        );
        context
            .kernel_mut()
            .context
            .set_doing_boolean(doing_boolean);
        match (made, on_failure) {
            (Err(cause), Some(report))
                if !cause.is_unported_or_cancelled()
                    && !matches!(cause, SolidError::PreparationRequired { .. }) =>
            {
                return Err(report(f, cause));
            }
            (status, _) => ignore_status(status)?,
        }
        if let Some(copies) = copies.as_deref_mut() {
            copies.pairs.extend(list.iter().map(|&made| (f, made)));
        }
        new_faces.extend(list);
    }
    Ok(new_faces)
}

// ---- ReadFromFile ---------------------------------------------------------------------------

/// `ReadFromFile`: reads one B-rep from the contents of a database file of `file_type`
/// into `b` (a B-rep as `SmBrep()` makes it: see
/// [`Brep::new_with_infinite_region`]), then checks and fixes its UV trim curves, or
/// rebuilds them with `rebuild_uv_trim_curves`. `env` names the new topology objects and
/// receives their records and the attributes of the geometry copies (its
/// `all_attributes` is not used: upstream passes an empty array). Not upstream: a cavity
/// whose shell the file turns inside out is then turned round
/// ([`cavity_shells::orient_cavity_shells`]).
///
/// # Errors
///
/// Those of [`BrepData::read_from_file`],
/// [`p10::make_topology_from_data`] and [`cavity_shells::orient_cavity_shells`];
/// [`SolidError::Unported`]
/// (`sm_CheckAndFixUVTrimCurves`, `RebuildUVTrimCurves`, and the callees of
/// `MakeTopologyFromData`).
pub fn read_from_file(
    k: &mut Kernel,
    b: &mut Brep,
    data: Vec<u8>,
    file_type: FileType,
    rebuild_uv_trim_curves_flag: bool,
    env: &mut TopologyEnv<'_>,
) -> Result<()> {
    let brep_data = BrepData::read_from_file(k, data, file_type)?;
    read_from_data(k, b, brep_data, rebuild_uv_trim_curves_flag, env)
}

/// [`read_from_file`] after its file is read into `brep_data`: the topology made from it,
/// then the UV trim curves checked and fixed, or rebuilt with `rebuild_uv_trim_curves_flag`,
/// then its inside-out cavities turned round ([`cavity_shells::orient_cavity_shells`]).
///
/// # Errors
///
/// As [`read_from_file`], less those of [`BrepData::read_from_file`].
pub fn read_from_data(
    k: &mut Kernel,
    b: &mut Brep,
    mut brep_data: BrepData,
    rebuild_uv_trim_curves_flag: bool,
    env: &mut TopologyEnv<'_>,
) -> Result<()> {
    // MakeTopologyFromData(pBrepData, sAttributes, FALSE, TRUE, TRUE)
    make_topology_from_data(k, b, &mut brep_data, env, false, true, true)?;
    drop(brep_data);

    // check the UV trim curves unless they are rebuilt (statuses ignored upstream;
    // passed on here, WR-658)
    if !rebuild_uv_trim_curves_flag {
        check_and_fix_uv_trim_curves(k, b)?;
    }
    if rebuild_uv_trim_curves_flag {
        rebuild_uv_trim_curves(k, b)?;
    }
    // not upstream: a cavity whose shell the record turns inside out is read as a cavity
    cavity_shells::orient_cavity_shells(k, b)
}

// ---- UnStitch -------------------------------------------------------------------------------

/// `UnStitch(pOptFaces)`: breaks `faces` (every face when `None`) out of the stitched
/// B-rep into separate faces: each copied on its own into a new B-rep of `b`'s tolerance
/// (`CopyFaces` with the merge, its default: copied one at a time, so they come out
/// separate), the faces removed from `b`, and the copies copied back. The faces'
/// identities change (the copies are new faces). The objects' attributes travel with
/// the copies as `CopyFaces` gives them (`SM_NO_COPY`), as upstream's live on the
/// objects.
///
/// The fork's version (tangency-labs/smlib, its law corners): upstream's is `void` and
/// ignores each step's status; the fork's returns the first failure. Not the fork's: the
/// merge passes over a face it fails to make and still reports every face copied. Each
/// requested face must therefore have exactly one distinct surviving copy, identified by
/// the merge's source/output pairs, on both transfers. Counts alone cannot detect a
/// skipped face hidden by another face splitting into two. Any failure restores `b`
/// through [`Brep::with_rollback`], including a failure after the originals are removed.
///
/// # Errors
///
/// `SM_ERR` where a requested face is skipped, produces multiple copies, or shares a
/// copy with another source; those of the B-rep snapshot and construction, `SetTolerance`,
/// `CopyFaces` and `RemoveFaces`. The body is restored on every error.
pub fn unstitch(k: &mut Kernel, b: &mut Brep, faces: Option<&[FaceId]>) -> Result<()> {
    unstitch_with(k, b, faces, copy_faces_carrying)
}

/// `CopyFaces(crFaces, pDest)` with its defaults (the merge) between two B-reps' own
/// attribute stores (`p2::CopyNotifyState`), `SM_ERR` where a face is not copied (the
/// fork's `SER`). Each returned pair identifies the source of a new destination face.
pub fn copy_faces_carrying(
    k: &mut Kernel,
    src: &mut Brep,
    faces: &[FaceId],
    dest: &mut Brep,
) -> Result<FaceCopies> {
    copy_faces_carrying_with(k, src, faces, dest, None)
}

/// Like [`copy_faces_carrying`], but a failed `MakeFaceuse` reports its source face
/// and original error. Errors that [`ignored`] propagates pass through unchanged.
/// The destination may already contain boundary topology from the failed face.
pub fn copy_faces_carrying_checked(
    k: &mut Kernel,
    src: &mut Brep,
    faces: &[FaceId],
    dest: &mut Brep,
    on_failure: FaceCopyError,
) -> Result<FaceCopies> {
    copy_faces_carrying_with(k, src, faces, dest, Some(on_failure))
}

fn copy_faces_carrying_with(
    k: &mut Kernel,
    src: &mut Brep,
    faces: &[FaceId],
    dest: &mut Brep,
    on_failure: Option<FaceCopyError>,
) -> Result<FaceCopies> {
    let mut state = p2::CopyNotifyState::with_attributes_of(src, dest)?;
    let face_ref = |f: FaceId| crate::topology::loopuse::notify_ref(EntityRef::Face(f));
    let mut copies = FaceCopyReport {
        pairs: Vec::new(),
        on_failure,
    };
    let copied = copy_faces_from_with(
        k,
        src,
        faces,
        dest,
        true,
        false,
        &p2::copy_source_ref,
        &face_ref,
        &mut state.env(None),
        Some(&mut copies),
    );
    let restored = state.restore_attributes(src, dest);
    let (_, all) = copied?;
    restored?;
    if all {
        Ok(copies.pairs)
    } else {
        Err(SolidError::topology(
            OP_UNSTITCH,
            TopologyFailure::FacesNotCopiedOnce,
        ))
    }
}

// ---- CopyFaces ------------------------------------------------------------------------------

/// `CopyFaces`: copies `faces` of `src` into `dest`: with `use_merge` through the merge
/// (keeping the topology between copied faces), else face by face from copies of their
/// curves and surface (a face that cannot be copied makes the result `SM_ERR` but the
/// others are still copied). The destination's tolerance grows to the source's (it is
/// never lowered). Returns the
/// new faces of `dest`, and whether every face was copied.
///
/// (not upstream: upstream's objects are their own identities.) `env.key_of` names both
/// B-reps here, so a copy and a source object of one arena id would share a key; the
/// source is named apart for the copy as [`copy_faces_from`] describes. A caller whose
/// source objects carry attributes names them apart itself ([`copy_faces_from`]).
///
/// # Errors
///
/// `SM_ERR` for a face of another B-rep; [`SolidError::Unported`] (see the module docs);
/// `InvalidInput` as [`copy_faces_from`].
pub fn copy_faces(
    k: &mut Kernel,
    src: &mut Brep,
    faces: &[FaceId],
    dest: &mut Brep,
    use_merge: bool,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<(Vec<FaceId>, bool)> {
    let source_key = env.key_of;
    copy_faces_from(k, src, faces, dest, use_merge, source_key, this_face, env)
}

/// [`copy_faces`] with the source objects notified under `source_key` instead of the
/// environment's identities ([`ed::NotifyEnv::key_of`], which name the destination's):
/// a copy between two B-reps whose attributes travel with the notifications
/// (`crate::topology::brep::p2::CopyNotifyState`, `source_key` its
/// `copy_source_ref`), as upstream's `SM_NO_COPY` gives each new object its source's.
///
/// (not upstream: upstream's objects are their own identities.) Namings that coincide
/// on `src`'s objects (`source_key` and `env.key_of` / `this_face` alike, as
/// [`copy_faces`] has them) would make a copy and a source object of one arena id share
/// a key, and `SM_NO_COPY` would cross their attribute lists both ways (#1869 review).
/// `src` is then named in a private domain for the copy (as `api_brep_copy` does, #1884),
/// with the caller's records and attribute lists of it lent there and taken back after.
/// Where a source object's list is on a key that naming gives the copies too, the call
/// is refused: the source and its copies cannot keep their own lists apart in one store.
/// `this_face` owns each new face's surface: [`super::validation::check_brep`] resolves
/// owners by `dest`'s naming scheme, so a key outside it (a caller's own domain on a
/// [`crate::topology::NamingScheme::Notify`] B-rep) reads as no owner (Test #35).
///
/// # Errors
///
/// As [`copy_faces`]; `InvalidInput` (before anything changes) for coinciding namings
/// where a source object's attribute list is on a key the copies' naming gives out, or
/// when no private domain is left for `src`'s names.
#[allow(clippy::too_many_arguments)] // copy_faces's arguments and the source identities
pub fn copy_faces_from(
    k: &mut Kernel,
    src: &mut Brep,
    faces: &[FaceId],
    dest: &mut Brep,
    use_merge: bool,
    source_key: &dyn Fn(EntityRef) -> ObjectRef,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<(Vec<FaceId>, bool)> {
    copy_faces_from_with(
        k, src, faces, dest, use_merge, true, source_key, this_face, env, None,
    )
}

/// [`copy_faces_from`] between two B-reps' own attribute stores
/// (`crate::topology::brep::p2::CopyNotifyState`): the same copy without `MakeFaceuse`'s
/// surface-attribute copy. (not upstream: upstream's surfaces are objects of their own.)
/// In such a store a surface goes by its owner face's name, which there names the
/// destination face of the same arena id, so that copy would give each new face the
/// attributes of a destination face; the source's surfaces have no lists of their own,
/// and the faces' own attributes reach the copies through `SM_NO_COPY`.
///
/// # Errors
///
/// As [`copy_faces_from`].
#[allow(clippy::too_many_arguments)] // copy_faces_from's arguments
pub fn copy_faces_between_stores(
    k: &mut Kernel,
    src: &mut Brep,
    faces: &[FaceId],
    dest: &mut Brep,
    use_merge: bool,
    source_key: &dyn Fn(EntityRef) -> ObjectRef,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<(Vec<FaceId>, bool)> {
    copy_faces_from_with(
        k, src, faces, dest, use_merge, false, source_key, this_face, env, None,
    )
}

/// [`copy_faces_from`], with `MakeFaceuse`'s surface-attribute copy as `surface_attributes`.
#[allow(clippy::too_many_arguments)] // copy_faces_from's arguments and the switch
fn copy_faces_from_with(
    k: &mut Kernel,
    src: &mut Brep,
    faces: &[FaceId],
    dest: &mut Brep,
    use_merge: bool,
    surface_attributes: bool,
    source_key: &dyn Fn(EntityRef) -> ObjectRef,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyEnv<'_>,
    copies: Option<&mut FaceCopyReport>,
) -> Result<(Vec<FaceId>, bool)> {
    // (not upstream) the copies' names (`env.key_of`, `this_face` for faces) against
    // the source's: where they coincide on the source's objects, a copy would take the
    // key of the source object of its arena id.
    let dest_key_of = env.key_of;
    let dest_name = |e: EntityRef| match e {
        EntityRef::Face(f) => this_face(f),
        other => dest_key_of(other),
    };
    let live = p2::live_entities(src);
    let shift = super::p3::private_source_shift(&live, source_key, &dest_name)?;
    let Some(shift) = shift else {
        return copy_faces_named(
            k,
            src,
            faces,
            dest,
            use_merge,
            surface_attributes,
            source_key,
            this_face,
            env,
            copies,
        );
    };
    // a source object's list on a key the copies' naming also gives out would be a
    // copy's list too
    let dest_keys: std::collections::BTreeSet<ObjectKey> =
        live.iter().map(|&e| dest_name(e).key).collect();
    let listed: Vec<EntityRef> = live
        .iter()
        .copied()
        .filter(|&e| !env.attributes.attributes(source_key(e).key).is_empty())
        .collect();
    if listed
        .iter()
        .any(|&e| dest_keys.contains(&source_key(e).key))
    {
        return Err(SolidError::invalid_input(
            OP,
            "the source and its copies are named alike where the source has attributes",
        ));
    }
    let shifted = |e: EntityRef| {
        let r = source_key(e);
        ObjectRef {
            type_code: r.type_code,
            key: ObjectKey(r.key.0 + shift),
        }
    };
    // the caller's records and lists of the source, lent to its private names for the
    // copy and taken back after
    for &e in &live {
        if let Some(&r) = env.records.get(&source_key(e).key) {
            env.records.insert(shifted(e).key, r);
        }
    }
    let mut lent = Vec::new();
    for &e in &listed {
        let key = shifted(e).key;
        for h in env.attributes.attributes(source_key(e).key) {
            env.attributes.add_attribute(key, h)?;
            lent.push((key, h));
        }
    }
    let copied = copy_faces_named(
        k,
        src,
        faces,
        dest,
        use_merge,
        surface_attributes,
        &shifted,
        this_face,
        env,
        copies,
    );
    for (key, h) in lent {
        env.attributes.remove_attribute(key, h, true)?;
    }
    for &e in &live {
        env.records.remove(&shifted(e).key);
    }
    copied
}

/// [`copy_faces_from`] once the source's names (`source_key`) are apart from the copies'.
#[allow(clippy::too_many_arguments)] // copy_faces_from's arguments
fn copy_faces_named(
    k: &mut Kernel,
    src: &mut Brep,
    faces: &[FaceId],
    dest: &mut Brep,
    use_merge: bool,
    surface_attributes: bool,
    source_key: &dyn Fn(EntityRef) -> ObjectRef,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyEnv<'_>,
    copies: Option<&mut FaceCopyReport>,
) -> Result<(Vec<FaceId>, bool)> {
    // pDestinationBrep->SetTolerance(GetTolerance()) = (tol, TRUE, TRUE): grow only
    brep_set_tolerance(k, dest, src.tolerance(), true, true)?;
    let mut new_faces = Vec::new();
    let mut all_ok = true;
    // (upstream reads the destination's infinite region before both branches; an
    // inline field read, NULL when unset)
    let inf = dest.infinite_region();

    if use_merge {
        // The merge object is made before the face loop.
        let _merge = MergeState::<TopologyIntersector<MergeOperand>>::with_breps(
            k,
            (&*dest, MergeOperand::Primary),
            Some((&*src, MergeOperand::Other)),
            dest.tolerance(),
            20.0 * PI / 180.0,
            None,
        )?;
        let destination_key = env.key_of;
        let mut copy = TopologyCopy {
            vertices: VertexCopy {
                records: env.records,
                attributes: env.attributes,
                source_key: &|v| source_key(EntityRef::Vertex(v)),
                destination_key,
            },
            edge_source_key: &|e| source_key(EntityRef::Edge(e)),
            edge_destination_key: &|e| destination_key(EntityRef::Edge(e)),
            face_source_key: &|f| source_key(EntityRef::Face(f)),
            surface_attributes,
            face_destination_key: this_face,
        };
        let context = match env.context.as_deref_mut() {
            Some(context) => MergeContext::Lent(k, context),
            None => MergeContext::Split(k, None),
        };
        let checked = copies.as_ref().is_some_and(|r| r.on_failure.is_some());
        let made = merge_copy_faces(
            context,
            src,
            dest,
            faces,
            &mut Relations::default(),
            &mut copy,
            copies,
        );
        let made = if checked {
            made?
        } else {
            ignored(made)?.unwrap_or_default()
        };
        return Ok((made, all_ok));
    }

    for &f in faces {
        if !face_in_brep(src, f)? {
            return Err(SolidError::topology(OP, TopologyFailure::NotInBrep));
        }
        let Some(curves) = ignored(fp2::create_curves_from_face(
            k,
            src,
            f,
            OrientType::Same,
            true,
            true,
        ))?
        else {
            all_ok = false;
            continue;
        };
        // Not upstream (#22584): the copy keeps the face's edges, and the B-rep's check
        // holds each edge and its vertices within half the edge's tolerance of the face
        // (`SmBrep::UpdateAndValidateTolerances`), so an analytic surface in place of the
        // face's B-spline must give its points within half the tightest of those
        // tolerances. A drafted wall that a plane nearly fits otherwise becomes a plane
        // that misses the wall's corner by more than that, though within the zone
        // tolerance.
        let mut within = f64::INFINITY;
        for e in crate::topology::face::p4::edges(src, f, None, false, None)? {
            within = within.min(0.5 * ed::tolerance(src, e)?);
        }
        let s1 = fp2::surface(src, f)?.ok_or_else(|| null("face without surface"))?;
        // (status ignored upstream, which then dereferences the null copy; fork 60a8a51
        // passes it on)
        let s2 = s1.copy_and_add_analytics_within(k, within)?;
        let dom = s2.natural_uv_domain_with_nurb(k)?;
        let input = FaceCurvesInput {
            loops: curves
                .curve_loops
                .iter()
                .map(|&n| usize::try_from(n).map_err(|_| null("loop count")))
                .collect::<Result<Vec<_>>>()?,
            curves_3d: curves.curves_3d.map(|v| v.into_iter().map(Some).collect()),
            uv_curves: curves.uv_curves,
            orientations: curves.curve_orients,
            loop_points: Vec::new(),
        };
        // Not upstream (WR-722): the copy keeps the face's own trims (`pbOptCrvOnSurf`),
        // not projected again later
        let keep = input.uv_curves.is_some().then_some(true);
        match make_face_with_curves(
            k,
            dest,
            inf,
            input,
            s2,
            &dom,
            OrientType::Same,
            keep,
            this_face,
            env,
        ) {
            Ok(made) => {
                if let Some(nf) = made.face {
                    new_faces.push(nf);
                }
                // SmFace::Notify(SM_NO_COPY, pNewFace, pDestinationBrep, this), through
                // the caller's records and attributes (the B-reps have no identity
                // here). Both faces are SmTopology objects upstream, the new one with
                // the default record its constructor gives it, so a face the caller
                // has no record for gets one (#1628: a fresh empty map failed as soon
                // as the new face's identity differed from the source face's).
                let this = source_key(EntityRef::Face(f));
                let new_face = made.face.map(this_face);
                env.records.or_default(this.key);
                if let Some(nf) = new_face {
                    env.records.or_default(nf.key);
                }
                // (the source face notifies under its own identities)
                let mut src_env = ed::NotifyEnv {
                    records: &mut *env.records,
                    attributes: &mut *env.attributes,
                    context: env.context.as_deref_mut(),
                    key_of: source_key,
                };
                crate::topology::face::p3::notify(
                    src,
                    f,
                    &mut src_env,
                    None,
                    NotifyOperation::Copy,
                    [new_face, None, None],
                )?;
            }
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => all_ok = false,
        }
    }
    Ok((new_faces, all_ok))
}

/// `CopyFaces` with a caller-retained merge's relationships and distinct source
/// identities. It uses the same face-copy loop as [`copy_faces`]; mate records are
/// retained even when a later face fails. Ordinary `MakeFaceuse` errors are ignored,
/// as in C++; dependency and invalid-input errors propagate.
pub fn copy_faces_with_merge(
    context: MergeContext<'_>,
    src: &mut Brep,
    faces: &[FaceId],
    dest: &mut Brep,
    relations: &mut Relations,
    copy: &mut TopologyCopy<'_>,
) -> Result<Vec<FaceId>> {
    brep_set_tolerance(context.kernel(), dest, src.tolerance(), true, true)?;
    // C++ constructs this local even when the caller supplies a merge object.
    let _local_merge = MergeState::<TopologyIntersector<MergeOperand>>::with_breps(
        context.kernel(),
        (&*dest, MergeOperand::Primary),
        Some((&*src, MergeOperand::Other)),
        dest.tolerance(),
        20.0 * PI / 180.0,
        None,
    )?;
    merge_copy_faces(context, src, dest, faces, relations, copy, None)
}
