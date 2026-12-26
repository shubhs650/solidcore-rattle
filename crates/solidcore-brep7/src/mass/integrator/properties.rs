// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass::integrator::properties` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::mass::integrator::properties::*;
pub(crate) use ::solidcore_brep3::mass::integrator::properties::*;
pub(crate) use ::solidcore_brep4::mass::integrator::properties::*;
use super::{OdeIntegrator, OdeOptions};
use crate::curve::curve::Curve;
use crate::error::mass::MassFailure;
use crate::error::{Failure, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{ids, AttributeStore, AttributeValue, ObjectKey};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::matrix::Matrix;
use crate::geom::tol::are_same;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions, LazyBrep};
use crate::surface::surface::Surface;
use crate::topology::brep::mirror::transform_matrix;
use crate::topology::brep::p3::brep_copy;
use crate::topology::brep::p5::transform;
use crate::topology::face::p2::{
    surface_knots_inside, trim_curve_breaks, OdeIsoCurveLength, PrecisePropertyLayout, PPF_ALL,
    PPF_AREA, PPF_AREA_FIRST_MOMENTS,
};
use crate::topology::loopuse::QueryTopology;
use crate::topology::{
    edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, VertexId,
};
use crate::{EntityRef, Result, SolidError};
/// `SmBrep::ComputePreciseProperties`, including density attributes and wire/point solids.
/// Missing UV trim curves of the integrated faces are made on `b`.
///
/// Not upstream (#16735): each volume-bounding face is closed onto its edges' curves and
/// vertices, and integrated on its surface continued past its domain where its trims leave
/// it and the continuation is certified. Known limit: a face whose trims leave its domain
/// but whose continuation is not certified is integrated clamped, as upstream does, and
/// keeps that integration's first-order, origin-dependent volume error; no bound for it is
/// reported (see `Unclamped::where_trims_may_leave`).
pub fn brep_properties(
    k: &Kernel,
    b: &mut Brep,
    accuracy: f64,
    origin: Point3,
    behavior: MassPropertyBehavior,
    attributes: &PropertyAttributes<'_>,
) -> Result<PreciseProperties> {
    let bbox = qbrep::calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?;
    brep_properties_in_box(k, b, accuracy, origin, behavior, attributes, &bbox)
}
/// [`brep_properties`] with the body's box given: its largest side sets every face's
/// error scale (not upstream: [`brep_properties`] takes the loose box, whose arc of a large
/// circle reaches a quarter of that circle away, #17361).
pub fn brep_properties_in_box(
    k: &Kernel,
    b: &mut Brep,
    accuracy: f64,
    origin: Point3,
    behavior: MassPropertyBehavior,
    attributes: &PropertyAttributes<'_>,
    bbox: &Extent3d,
) -> Result<PreciseProperties> {
    properties_in_box(
        k,
        &mut QueryTopology::Mutable(b.into()),
        accuracy,
        origin,
        behavior,
        attributes,
        bbox,
        None,
    )
}

/// [`brep_properties_in_box`] and its summands: each face use's, closure's and wire
/// edge's contribution as it is added to the total, in order (the rounding of the total is at most `gamma_(n-1)` times the sum of the
/// summands' magnitudes, per component). The total is the same, bit for bit.
///
/// # Errors
///
/// Those of [`brep_properties_in_box`]; [`SolidError::Unsupported`] for a body with a
/// shell vertex, whose ball is not recorded as a summand.
#[doc(hidden)] // (for the goldens' rounding bounds; the kernel itself does not call it)
pub fn brep_properties_in_box_terms(
    k: &Kernel,
    b: &mut Brep,
    accuracy: f64,
    origin: Point3,
    behavior: MassPropertyBehavior,
    attributes: &PropertyAttributes<'_>,
    bbox: &Extent3d,
) -> Result<(PreciseProperties, Vec<PreciseProperties>)> {
    let mut terms = Vec::new();
    let total = properties_in_box(
        k,
        &mut QueryTopology::Mutable(b.into()),
        accuracy,
        origin,
        behavior,
        attributes,
        bbox,
        Some(&mut terms),
    )?;
    Ok((total, terms))
}

/// The properties of the body in `bbox` about `origin` ([`brep_properties_in_box`]), its
/// summands recorded on `terms`. Not upstream (#33013): where its face summands' volumes
/// cancel ([`cancelling_turn`]), the body is measured on a copy turned so it is thin along z
/// ([`turned_pass`]), and that measure, turned back, is the body's: the first pass only
/// decides that the body is measured turned. Where the turned measure fails (other than a
/// cancel or a spent work budget, which stop the measure), the first pass's is kept.
#[allow(clippy::too_many_arguments)] // brep_properties_in_box's inputs and the record
fn properties_in_box(
    k: &Kernel,
    b: &mut QueryTopology<'_>,
    accuracy: f64,
    origin: Point3,
    behavior: MassPropertyBehavior,
    attributes: &PropertyAttributes<'_>,
    bbox: &Extent3d,
    terms: Option<&mut Vec<PreciseProperties>>,
) -> Result<PreciseProperties> {
    let mut first = terms.as_ref().map(|_| Vec::new());
    let (total, spread) = properties_pass(
        k,
        b,
        accuracy,
        origin,
        behavior,
        attributes,
        bbox,
        first.as_mut(),
    )?;
    let turn = if spread > CANCELLING * total.volume.abs() && turnable(b, attributes)? {
        cancelling_turn(&total, spread, &face_axes(b)?)
    } else {
        None
    };
    let (total, recorded) = match turn {
        Some(turn) => {
            k.work_counters.add_mass_turned_pass();
            let mut second = terms.as_ref().map(|_| Vec::new());
            match turned_pass(
                k,
                b,
                turn,
                accuracy,
                origin,
                behavior,
                attributes,
                bbox,
                second.as_mut(),
            ) {
                Ok(turned) => (turned, second),
                // A stop the caller asked for stops the measure; any other failure of the
                // turned copy leaves the body its first pass's measure, as before the turn.
                Err(e) if e.is_cancelled() => return Err(e),
                Err(_) => (total, first),
            }
        }
        None => (total, first),
    };
    if let (Some(terms), Some(recorded)) = (terms, recorded) {
        terms.extend(recorded);
    }
    Ok(total)
}

/// [`properties_pass`] on a copy of `b` turned by `turn` about `origin` (on a kernel of its
/// own, [`Kernel::metadata_view`]), the total and each summand turned back.
#[allow(clippy::too_many_arguments)] // properties_pass' inputs and the turn
fn turned_pass(
    k: &Kernel,
    b: &Brep,
    turn: Turn,
    accuracy: f64,
    origin: Point3,
    behavior: MassPropertyBehavior,
    attributes: &PropertyAttributes<'_>,
    bbox: &Extent3d,
    terms: Option<&mut Vec<PreciseProperties>>,
) -> Result<PreciseProperties> {
    let mut wk = k.metadata_view(&k.context);
    let mut copy = brep_copy(&mut wk, b)?;
    transform_matrix(&mut wk, &mut copy, &turn.about(origin), false)?;
    let mut recorded = terms.as_ref().map(|_| Vec::new());
    // (the box sets only the error scales, by its size, which the turn keeps)
    let (total, _) = properties_pass(
        k,
        &mut QueryTopology::Mutable((&mut copy).into()),
        accuracy,
        origin,
        behavior,
        attributes,
        bbox,
        recorded.as_mut(),
    )?;
    if let (Some(terms), Some(recorded)) = (terms, recorded) {
        terms.extend(recorded.iter().map(|t| turn.back(t)));
    }
    Ok(turn.back(&total))
}
/// `SmApiBrepComputeVolume`, computed about the bounding-box midpoint.
///
/// Use [`brep_volume_default`] when per-entity attributes are not needed.
pub fn brep_volume(
    k: &Kernel,
    b: &mut Brep,
    accuracy: f64,
    attributes: &PropertyAttributes<'_>,
) -> Result<f64> {
    valid_api_number(accuracy)?;
    let bbox = qbrep::calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?;
    Ok(brep_properties(
        k,
        b,
        accuracy,
        bbox.mid(),
        MassPropertyBehavior::default(),
        attributes,
    )?
    .volume)
}

/// Not upstream: about how much volume `b` encloses, integrated about the middle of `bbox`. Each
/// face is integrated to its own trims, not closed onto its edges
/// ([`MassPropertyBehavior::close_gaps`]): that is most of a measure's work on rounds. What lies
/// between the faces and their edges is missing, so the error grows with the edges' tolerances
/// and has no bound here: a value near zero, of either sign, decides nothing.
pub fn rough_volume(k: &Kernel, b: &mut QueryTopology<'_>, bbox: &Extent3d) -> Result<f64> {
    let store = AttributeStore::default();
    let properties = properties_in_box(
        k,
        b,
        ROUGH_ACCURACY,
        bbox.mid(),
        MassPropertyBehavior {
            close_gaps: false,
            ..MassPropertyBehavior::default()
        },
        &PropertyAttributes {
            store: &store,
            key_of: &|_| ObjectKey(0),
        },
        bbox,
        None,
    )?;
    Ok(properties.volume)
}

/// [`brep_clearly_encloses_volume`], in the box the kernel's queries take (never smaller than the
/// body's own).
fn clearly_encloses(k: &Kernel, b: &mut QueryTopology<'_>) -> Result<bool> {
    no_unsure_region(b)?;
    let bbox = match b {
        QueryTopology::Mutable(b) => {
            qbrep::calculate_bounding_box(k, b.edit()?, BoundingBoxOptions::default())?
        }
        QueryTopology::Prepared(b) | QueryTopology::Requested(b, _) => {
            qbrep::calculate_bounding_box(k, LazyBrep::Prepared(b), BoundingBoxOptions::default())?
        }
    };
    // A measure integrates a moved copy of such a body and makes nothing on the body itself.
    if far_from_origin(&bbox) {
        return Ok(false);
    }
    let volume = rough_volume(k, b, &bbox)?;
    let size = bbox.size();
    let around = size.x * size.y * size.z;
    Ok(volume.is_finite() && around > 0.0 && volume > CLEARLY_ENCLOSES * around)
}

/// Not upstream: whether `b` surely encloses a positive volume, decided cheaply: its volume to
/// its faces' own trims is more than a hundredth of its box, far more than the gaps between
/// faces and edges that leaves out. `false` says nothing (a thin shell, a body turned inside
/// out, one with loose edges or far from the origin): [`brep_mass_properties_estimated`] then
/// decides. It makes the UV trim curves on `b` that measure makes, so what is built on `b` next
/// is the same after either.
///
/// # Errors
/// [`SolidError::UnsureRegion`] for a body with a region the kernel is unsure of; those of the
/// integration.
pub fn brep_clearly_encloses_volume(k: &Kernel, b: &mut Brep) -> Result<bool> {
    clearly_encloses(k, &mut QueryTopology::Mutable(b.into()))
}

/// [`brep_clearly_encloses_volume`] of a B-rep read only, whose UV trim curves exist: the same
/// answer, and nothing is made on `b`.
///
/// # Errors
/// Those of [`brep_clearly_encloses_volume`]; [`SolidError::PreparationRequired`] where an edge
/// use of a face has no UV trim curve.
pub fn brep_clearly_encloses_volume_prepared(k: &Kernel, b: &Brep) -> Result<bool> {
    require_uv_trims(b, None)?;
    clearly_encloses(k, &mut QueryTopology::Prepared(b))
}

/// [`brep_volume`] without per-entity mass attributes. Attributes on `b` are
/// neither read nor modified; UV trim construction has the same effects as
/// [`brep_volume`].
///
/// # Errors
/// Those of [`brep_volume`].
pub fn brep_volume_default(k: &Kernel, b: &mut Brep, accuracy: f64) -> Result<f64> {
    let store = AttributeStore::default();
    brep_volume(
        k,
        b,
        accuracy,
        &PropertyAttributes {
            store: &store,
            key_of: &|_| ObjectKey(0),
        },
    )
}

/// [`brep_mass_properties`] without per-entity mass attributes. Uses `density`
/// uniformly, ignoring attributes attached to `b` and leaving them intact.
/// Missing UV trims may be created as in [`brep_mass_properties`].
///
/// # Errors
/// Those of [`brep_mass_properties`].
pub fn brep_mass_properties_default(
    k: &Kernel,
    b: &mut Brep,
    accuracy: f64,
    density: f64,
    origin: Point3,
) -> Result<MassProperties> {
    let store = AttributeStore::default();
    brep_mass_properties(
        k,
        b,
        accuracy,
        density,
        origin,
        &PropertyAttributes {
            store: &store,
            key_of: &|_| ObjectKey(0),
        },
    )
}
/// `SmApiBrepComputeMassProperties`, with upstream validation: integrated once about the
/// exact bounding box's midpoint (#17361), the moments then shifted to `origin` (which
/// avoids cancellation for a distant origin).
///
/// The accuracy is the integrator's requested accuracy: its error ESTIMATE is held under
/// it, which is not a proved bound (see [`EstimatedMassProperties`]).
///
/// [`brep_mass_properties_estimated`]'s computation with [`MassPropertyRequest::api`],
/// with upstream's statuses (an integration that does not converge is `SM_ERR`).
pub fn brep_mass_properties(
    k: &Kernel,
    b: &mut Brep,
    accuracy: f64,
    density: f64,
    origin: Point3,
    attributes: &PropertyAttributes<'_>,
) -> Result<MassProperties> {
    let r = estimate(
        k,
        &mut QueryTopology::Mutable(b.into()),
        accuracy,
        &MassPropertyRequest::api(density, origin),
        attributes,
        true,
    )?;
    Ok(MassProperties {
        properties: r.properties,
        centroid: r.centroid,
        inertia: r.inertia,
        products: r.products,
    })
}

/// Mass properties as `request` asks (one implementation:
/// [`brep_mass_properties`] is its `SmApiBrepComputeMassProperties` request). Integrated
/// once about the exact bounding box's middle (#17361): volume and moments over the
/// material regions (`SmBrep::ComputePreciseProperties`), the area of the faces between a
/// solid and a void, then the moments moved to the point asked, or to the centroid. **The
/// accuracy is requested and estimated, not proved** ([`EstimatedMassProperties`]).
///
/// `accuracy` must be finite and positive; it is clamped to
/// [[`ESTIMATE_ACCURACY_FINEST`], [`ESTIMATE_ACCURACY_COARSEST`]] ([`estimate_accuracy`]),
/// and the result's `requested_accuracy` is the clamped value.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an accuracy that is not finite and positive, an
/// invalid number (density, point), a density below epsilon, per-entity mass attributes, a body that is not a manifold
/// solid when `manifold_solid_only`, no mass or volume (or, for a body with no material
/// measured by its area, no area, or a non-finite area or centroid);
/// a non-finite result (the centroidal moments too); [`SolidError::NotConverged`] where the
/// integrator's step control fails (it cannot meet the requested accuracy's estimate:
/// #2545, WR-472's error scale off; the step count is not reported, `iterations` is 0);
/// [`SolidError::Degenerate`] for a non-finite integrand; [`SolidError::Unsupported`]
/// for a span the integrator took no step over; [`SolidError::UnsureRegion`]
/// for a body with a region the kernel is unsure of (its volume and its faces' area depend
/// on whether it is material: refused, not read as void); those of the integration.
pub fn brep_mass_properties_estimated(
    k: &Kernel,
    b: &mut Brep,
    accuracy: f64,
    request: &MassPropertyRequest,
    attributes: &PropertyAttributes<'_>,
) -> Result<EstimatedMassProperties> {
    let accuracy = estimate_accuracy(accuracy)?;
    no_unsure_region(b)?;
    estimate(
        k,
        &mut QueryTopology::Mutable(b.into()),
        accuracy,
        request,
        attributes,
        true,
    )
    .map_err(typed_failure)
}

/// [`brep_mass_properties_estimated`] of a B-rep read only, whose UV trim curves exist:
/// the same result, bit for bit, and nothing is made on `b`.
///
/// # Errors
///
/// Those of [`brep_mass_properties_estimated`]; [`SolidError::PreparationRequired`] where
/// an edge use of a face has no UV trim curve ([`missing_uv_trim`] names the first), or
/// the body's exact box would build a face's classification tree.
pub fn brep_mass_properties_estimated_prepared(
    k: &Kernel,
    b: &Brep,
    accuracy: f64,
    request: &MassPropertyRequest,
    attributes: &PropertyAttributes<'_>,
) -> Result<EstimatedMassProperties> {
    require_uv_trims(b, None)?;
    require_classification_trees(b)?;
    let accuracy = estimate_accuracy(accuracy)?;
    no_unsure_region(b)?;
    estimate(
        k,
        &mut QueryTopology::Prepared(b),
        accuracy,
        request,
        attributes,
        true,
    )
    .map_err(typed_failure)
}

/// The one computation of [`brep_mass_properties`] and
/// [`brep_mass_properties_estimated`], with upstream's statuses.
fn estimate(
    k: &Kernel,
    b: &mut QueryTopology<'_>,
    accuracy: f64,
    request: &MassPropertyRequest,
    attributes: &PropertyAttributes<'_>,
    may_move: bool,
) -> Result<EstimatedMassProperties> {
    let density = request.density;
    valid_api_number(accuracy)?;
    valid_api_number(density)?;
    if density < EFF_ZERO {
        return Err(SolidError::invalid_input(OP, "density below epsilon"));
    }
    if let MomentsAbout::Point(origin) = request.moments_about {
        for v in [origin.x, origin.y, origin.z] {
            valid_api_number(v)?;
        }
    }
    if faces(b)?
        .into_iter()
        .any(|f| attributes.has_mass(EntityRef::Face(f)))
        || edges(b)?
            .into_iter()
            .any(|e| attributes.has_mass(EntityRef::Edge(e)))
        || vertices(b)?
            .into_iter()
            .any(|v| attributes.has_mass(EntityRef::Vertex(v)))
    {
        return Err(SolidError::invalid_input(
            OP,
            "per-entity mass attributes override density",
        ));
    }
    if request.manifold_solid_only && !manifold_solid(b)? {
        return Err(SolidError::invalid_input(OP, "not a manifold solid"));
    }
    let bbox = match b {
        QueryTopology::Mutable(b) => qbrep::calculate_tight_bounding_box(k, b.edit()?)?,
        QueryTopology::Prepared(b) | QueryTopology::Requested(b, _) => {
            qbrep::calculate_tight_bounding_box(k, LazyBrep::Prepared(b))?
        }
    };
    let mid = bbox.mid();
    if may_move && far_from_origin(&bbox) && moves_by_itself(b)? {
        return estimate_moved(k, b, accuracy, request, mid);
    }
    if request.area_centroid_without_material && !has_material(b)? {
        return area_centroid(k, b, accuracy, mid);
    }
    let properties = properties_in_box(
        k,
        b,
        accuracy,
        mid,
        MassPropertyBehavior {
            density,
            ..MassPropertyBehavior::default()
        },
        attributes,
        &bbox,
        None,
    )?;
    valid_api_number(properties.mass)?;
    valid_api_number(properties.volume)?;
    // The floor under which a mass or volume counts as nonpositive scales with the body below
    // a millimetre: the cube of its box's diagonal, capped at 1 mm³, times `EFF_ZERO`. A true
    // solid smaller than a millimetre has a volume far under 1e-12 mm³ (the tip a block leaves
    // of a cone, 0.00002 mm high: 4.7e-15 mm³, #29866) and is measured; a body of a millimetre
    // or more keeps the absolute floor, and an inverted or empty one is still refused.
    let size = bbox.size();
    let diagonal_sq = size.x * size.x + size.y * size.y + size.z * size.z;
    let floor = EFF_ZERO * (diagonal_sq * diagonal_sq.sqrt()).min(1.0);
    if !(properties.mass >= floor && properties.volume >= floor && properties.volume > 0.0) {
        return Err(SolidError::invalid_input(OP, "nonpositive mass or volume"));
    }
    // [4] = static moment S about the midpoint; [7] = moments of inertia
    // (y^2+z^2, ...); [6] = products (yz, zx, xy) as raw positive integrals.
    let [_, _, _, _, static_moment, _, m6, m7] = properties.moments;
    let mass = properties.mass;
    let (inertia, products) = match request.moments_about {
        MomentsAbout::Point(origin) => {
            // Shift to origin: with d = mid - origin, the integral of (a+d_a)(b+d_b) dm
            // gains d_a S_b + d_b S_a + d_a d_b m.
            let d = mid - origin;
            let comp = |v: Vec3, i: usize| match i {
                0 => v.x,
                1 => v.y,
                _ => v.z,
            };
            let shift = |a: usize, b: usize| {
                comp(d, a) * comp(static_moment, b)
                    + comp(d, b) * comp(static_moment, a)
                    + comp(d, a) * comp(d, b) * mass
            };
            (
                m7 + Vec3::new(
                    shift(1, 1) + shift(2, 2),
                    shift(0, 0) + shift(2, 2),
                    shift(0, 0) + shift(1, 1),
                ),
                m6 + Vec3::new(shift(1, 2), shift(2, 0), shift(0, 1)),
            )
        }
        MomentsAbout::Centroid => {
            // the centroid's offset d = S / m from the midpoint; about the centroid the
            // integral of a b dm loses m d_a d_b
            let d = static_moment / mass;
            (
                Vec3::new(
                    m7.x - mass * (d.y * d.y + d.z * d.z),
                    m7.y - mass * (d.x * d.x + d.z * d.z),
                    m7.z - mass * (d.x * d.x + d.y * d.y),
                ),
                Vec3::new(
                    m6.x - mass * d.y * d.z,
                    m6.y - mass * d.z * d.x,
                    m6.z - mass * d.x * d.y,
                ),
            )
        }
    };
    let centroid = mid + static_moment / mass;
    let area = if request.sheet_faces_area {
        properties.area + faces_area_about(k, b, accuracy, AreaAbout::Point(mid), false, true)?.0
    } else {
        properties.area
    };
    let r = EstimatedMassProperties {
        requested_accuracy: accuracy,
        area,
        volume: properties.volume,
        mass,
        properties,
        centroid,
        inertia,
        products,
    };
    // the API's request keeps `SmApiBrepComputeMassProperties`' contract (no finiteness
    // test); the centroidal one refuses a number that is not finite
    if request.moments_about == MomentsAbout::Centroid {
        finite_result(&r)?;
    }
    Ok(r)
}

/// [`estimate`] of a body far from the origin ([`far_from_origin`]), integrated on a copy
/// moved by `-mid` (its box's middle to the origin), where the integrands are as exact,
/// relative to the body, as they are for a body at the origin (#27205). A translation is
/// rigid: volume, area and the moments about the centroid are the body's own; the centroid
/// is moved back by `mid`, and a point to take the moments about is moved with the copy.
/// The source is read, never changed, on both the mutable and the read-only path, so the
/// two give the same result. No entity has a mass of its own ([`estimate`] refused that
/// before the move), so the copy is measured at the request's density alone.
/// Only for a body that [`moves_by_itself`]: an error of the copy or of the move is then a
/// failure of its own and is returned.
fn estimate_moved(
    k: &Kernel,
    b: &QueryTopology<'_>,
    accuracy: f64,
    request: &MassPropertyRequest,
    mid: Point3,
) -> Result<EstimatedMassProperties> {
    let mut work = Kernel {
        tolerances: k.tolerances,
        seed: k.seed,
        fixes: k.fixes,
        memoize_curve_caches: k.memoize_curve_caches,
        certify_geometry: k.certify_geometry,
        cancel: k.cancel.clone(),
        ..Kernel::default()
    };
    let to_origin = Axis2Placement::new(Point3::ZERO - mid, Vec3::X, Vec3::Y);
    let mut copy = b.clone_standing_for_self_keeping_definitions()?;
    transform(&mut work, &mut copy, &to_origin, None, false)?;
    let moved = MassPropertyRequest {
        moments_about: match request.moments_about {
            MomentsAbout::Point(origin) => MomentsAbout::Point(origin - mid),
            MomentsAbout::Centroid => MomentsAbout::Centroid,
        },
        ..*request
    };
    let store = AttributeStore::default();
    let attributes = PropertyAttributes {
        store: &store,
        key_of: &|_| ObjectKey(0),
    };
    let mut r = estimate(
        &work,
        &mut QueryTopology::Mutable((&mut copy).into()),
        accuracy,
        &moved,
        &attributes,
        false,
    )?;
    r.centroid += mid;
    Ok(r)
}
