// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Not upstream (SolidCraft's `leaves_cavity`, from the fork's `capi/src/smlib_ops.cpp`): the
//! room test before an inward shell or a face offset inward.
//!
//! | Rust | SolidCraft |
//! |------|-----------|
//! | [`shell_wall_room`] | `leaves_cavity` |
//! | [`WallRoom`] | `leaves_cavity`'s `bool`, as a certified witness or none |
//! | `FaceSet` (private) | `FaceSet` (`add`, `nearest`) |
//!
//! An inward offset of `wall` from the faces of a solid leaves a cavity when some point inside
//! the solid lies farther than `wall` (and a margin) from every offset face. A point counts
//! only as the centre of a ball inside the solid, so that it is reached through material: the
//! balls start at face samples and step inward along the normal, then climb from ball to ball
//! to gain depth. For a single planar offset the climb can steer around a nearby boundary.
//! A step of `h` from a sample ends at a ball's centre when
//! no face is nearer to it than `h`. The test is a witness search on the closest-point
//! solves, then the witness certified on lower bounds of its distances
//! ([`face_distance_lower_bound`]): [`WallRoom::Room`] names a point that is there,
//! [`WallRoom::NotShown`] claims nothing (the capi refuses the shell then; C++ SMLib corrupts
//! memory on a wall with no room, solidcore#380).
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::error::native_failure;
use crate::geom::certified::above;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::Shape;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::nurbs::math::gamma;
use crate::query::api_queries::{face_bounding_box, face_classify_uv, face_closest_point_in_shape};
use crate::query::brep::{BrepQuery, LiveBrepObjects};
use crate::query::distance_bound::{
    face_distance_lower_bound, measurable, plane_distance_lower_bound,
    plane_side_distance_lower_bound, sphere_distance_lower_bound, BezierPatches,
};
use crate::surface::implicit::AnalyticSupport;
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::is_outward_solid;
use crate::topology::brep::p1 as brep_p1;
use crate::topology::brep::p2::is_manifold_solid;
use crate::topology::face::{
    p1::certified_uv_trim_domain,
    p2::{interior_line_samples, outer_faceuse},
};
use crate::topology::trimming_tools::create_uv_trim_curves;
use crate::topology::{Brep, BrepId, FaceId};
use crate::{Result, SolidError};
use std::collections::BTreeMap;

const OP: &str = "offset::wall_room::shell_wall_room";

/// The B-rep id every shape and face key here names the one body by.
pub const ONE: BrepId = BrepId::from_index(0);

/// Face samples per side of a face's domain.
const GRID: usize = 5;

/// The finest grid a face with no sample inside its trims is sampled on (sides double from
/// [`GRID`]).
const FINEST: usize = 40;

/// The most face samples taken.
const MAX_SAMPLES: usize = 2048;

/// The most climbing steps from one sample that take the point deeper.
const STEPS: usize = 48;

/// The most times one climb halves its stride (a step that would not take the point deeper);
/// a climb also ends once its stride is under a tenth of the tolerance.
const HALVINGS: usize = 64;

/// The room test's wider clearance for open shells, face offsets and internal offset checks,
/// in multiples of the body's tolerance. A shell with no open faces can certify room at one
/// zone tolerance across. Feature removal also uses this multiple as its absolute floor.
const RESOLUTION: f64 = 10.0;

/// What the search asks of a witness beyond the wall.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Margin {
    /// The direct step's length inward from a sample.
    pub step: f64,
    /// How far from the offset faces a point the search reaches must be for it to be
    /// certified; the bound is asked to reach it.
    pub found: f64,
    /// What the certificate claims: a clearance above this.
    pub claim: f64,
}

impl Margin {
    /// Ask for a cavity [`RESOLUTION`] tolerances across.
    pub fn resolution(wall: f64, tol: f64) -> Self {
        Self::cavity_width(wall, RESOLUTION * tol)
    }

    /// A witness past half the minimum width leaves room for a ball of that width. The direct
    /// step goes the full width past the wall so it can clear the claim despite rounding.
    fn cavity_width(wall: f64, width: f64) -> Self {
        let half = 0.5 * width;
        Self {
            step: wall + width,
            found: wall + half,
            claim: wall + half,
        }
    }

    /// Whether a feature is one the wall fills ([`feature_wall_room`]): the margin the room
    /// test had before solidcraft#27213, the larger of [`RESOLUTION`] tolerances and a
    /// thousandth of the wall, searched for in full, the claim the wall's alone. A pad a few
    /// micrometres wider than two walls stays one the wall fills, as it was.
    fn wall_fraction(wall: f64, tol: f64) -> Self {
        let step = wall + (RESOLUTION * tol).max(1e-3 * wall);
        Self {
            step,
            found: step,
            claim: wall,
        }
    }
}

/// Faces with their loose bounding boxes, for nearest-face queries.
pub struct FaceSet {
    pub faces: Vec<FaceId>,
    pub boxes: Vec<(Point3, Point3)>,
    /// Each face's shape (`SmApiFaceClosestPoint` makes one per query; it depends only on
    /// the face, so it is made once).
    pub shapes: Vec<Shape>,
}

impl FaceSet {
    pub const fn new() -> Self {
        Self {
            faces: Vec::new(),
            boxes: Vec::new(),
            shapes: Vec::new(),
        }
    }

    /// `add`: `false` when the face's box or shape cannot be made (an operation failure,
    /// `SolidError::is_operation_failure`); any other error is passed on.
    pub fn add(&mut self, k: &mut Kernel, b: &Brep, f: FaceId) -> Result<bool> {
        let bx = match face_bounding_box(k, b, f, false) {
            Ok(bx) => bx,
            Err(e) if e.is_operation_failure() => return Ok(false),
            Err(e) => return Err(e),
        };
        let shape = match Shape::new(k, &(ONE, b), &[], &[(ONE, f)], &[], &[]) {
            Ok(s) => s,
            Err(e) if e.is_operation_failure() => return Ok(false),
            Err(e) => return Err(e),
        };
        self.faces.push(f);
        self.boxes.push((bx.min(), bx.max()));
        self.shapes.push(shape);
        Ok(true)
    }

    /// `nearest`: the distance from `p` to the nearest face, with the nearest point; infinite
    /// when none answers (a face whose solve ends in an operation failure is skipped). The
    /// faces are solved nearest box first, so that a near face is found early, up to the first
    /// whose box is farther than the nearest face so far: no face past it can be nearer. Of
    /// faces as near as each other the first in the set answers, whatever the order solved.
    pub fn nearest(
        &self,
        k: &Kernel,
        live: &LiveBrepObjects<'_, '_>,
        p: Point3,
    ) -> Result<(f64, Option<Point3>)> {
        let mut order: Vec<(f64, usize)> = self
            .boxes
            .iter()
            .enumerate()
            .map(|(i, bx)| (box_distance(bx, p), i))
            .collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let (mut best, mut first, mut at) = (f64::INFINITY, usize::MAX, None);
        for (d, i) in order {
            if d > best {
                break;
            }
            let (Some(&f), Some(shape)) = (self.faces.get(i), self.shapes.get(i)) else {
                continue;
            };
            let c = match face_closest_point_in_shape(k, shape, live, (ONE, f), p) {
                Ok(c) => c,
                Err(e) if e.is_operation_failure() => continue,
                Err(e) => return Err(e),
            };
            if c.distance.is_finite() && (c.distance < best || (c.distance == best && i < first)) {
                best = c.distance;
                first = i;
                at = Some(c.point);
            }
        }
        Ok((best, at))
    }

    /// Whether `nearest(p)` is finite and at least `h`, without solving for a face whose box
    /// is `h` or farther from `p` (its distance is at least its box's, so it cannot be under
    /// `h`): the faces whose boxes are nearer are solved, the face at index `first` (the one
    /// the ball was stepped in from, where a face curving tighter than `h` comes back under
    /// it) before the rest, then nearest box first, and the first one found under `h` ends it.
    /// Where none of them answers, `nearest` is asked in full (a far face's answer decides
    /// whether any face answers). The same verdict as `nearest`'s, whatever the order.
    fn clear_of(
        &self,
        k: &Kernel,
        live: &LiveBrepObjects<'_, '_>,
        p: Point3,
        h: f64,
        first: usize,
    ) -> Result<bool> {
        let mut near: Vec<(f64, usize)> = self
            .boxes
            .iter()
            .enumerate()
            .map(|(i, bx)| (box_distance(bx, p), i))
            .filter(|&(d, _)| d < h)
            .collect();
        // (many boxes can hold `p`, all at box distance 0: the face the step left from is the
        // likeliest under `h`, and nearest-box order could solve every other one first)
        near.sort_by(|a, b| {
            (a.1 != first)
                .cmp(&(b.1 != first))
                .then(a.0.total_cmp(&b.0))
                .then(a.1.cmp(&b.1))
        });
        let mut answered = false;
        for (_, i) in near {
            let (Some(&f), Some(shape)) = (self.faces.get(i), self.shapes.get(i)) else {
                continue;
            };
            let c = match face_closest_point_in_shape(k, shape, live, (ONE, f), p) {
                Ok(c) => c,
                Err(e) if e.is_operation_failure() => continue,
                Err(e) => return Err(e),
            };
            if c.distance.is_finite() {
                if c.distance < h {
                    return Ok(false);
                }
                answered = true;
            }
        }
        if answered {
            return Ok(true);
        }
        let (r, _) = self.nearest(k, live, p)?;
        Ok(r.is_finite() && r >= h)
    }
}

/// The distance from `p` to the box `(lo, hi)`: 0 inside it.
fn box_distance((lo, hi): &(Point3, Point3), p: Point3) -> f64 {
    let mut bx = 0.0;
    for (l, (h, x)) in [lo.x, lo.y, lo.z]
        .into_iter()
        .zip([hi.x, hi.y, hi.z].into_iter().zip([p.x, p.y, p.z]))
    {
        let out = (l - x).max((x - h).max(0.0));
        bx += out * out;
    }
    f64::sqrt(bx)
}

/// What [`shell_wall_room`] shows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WallRoom {
    /// Room, with its witness: `centre` is at least `clearance` (a certified lower bound,
    /// above the wall and half the requested cavity width) from every offset face.
    /// It is reached from a face sample, a step along
    /// the inward normal of the face's outer faceuse (so into the closed solid's material)
    /// and then balls proved free of the boundary: the whole path is proved free of the
    /// boundary but its first `gap` (rounded up) at the sample, where the first ball touches
    /// the sample's face. So `centre` is inside the solid unless the boundary comes back
    /// within `gap` of the sample along its normal.
    Room {
        /// The witness.
        centre: Point3,
        /// Its certified distance from the offset faces.
        clearance: f64,
        /// The length of its path from the sample not proved free of the boundary.
        gap: f64,
    },
    /// No witness was found or proved: no claim either way. What the search asked for and what
    /// it reached, for the refusal's words: neither is a proof.
    NotShown {
        /// How far in from every offset face a witness had to be shown to be (more than this):
        /// the wall plus half the requested cavity width.
        needs: f64,
        /// The greatest depth reached in the search, from the offset faces or the single
        /// offset plane. `None` where the search did not reach a point.
        deepest: Option<f64>,
        /// The search reached a point at least `needs` in, but its certificate fell short
        /// (a bound that does not close in on a curved face, or a path not proved free of the
        /// boundary): not a body shown too thin.
        unproved: bool,
    },
    /// Every face is open: nothing is offset, so no point is near an offset face.
    NoWalls,
    /// The kernel cannot bound the distance to `face` (a surface kind without a NURBS form:
    /// an offset, STEP, curve-bounded or in-volume surface): no search, as any face may be
    /// the nearest to a witness, so the call refuses as a whole.
    Unmeasurable {
        /// The first such face, in the body's face order.
        face: FaceId,
    },
}

/// Whether an inward offset of `wall` (> 0) from every face of the solid `b` but `open`
/// leaves a cavity at least the kernel's resolution across: a point inside `b` farther than
/// `wall` and `5 tol` (`tol` the body's; half of [`RESOLUTION`] tolerances) from every face
/// that is offset, whatever the part's size or the wall. Samples: a 5 × 5 grid over each
/// offset face's domain, the points inside its trims, each with the inward unit normal there
/// (a face with none: the same on 10 × 10, then 20 × 20, then 40 × 40 grids until one lands;
/// at most 2048 in all); first the direct step of `wall + 10 tol` inward from each, then
/// climbing from a small ball at each: up to 48 steps that take the point deeper, a step that
/// would not being tried again at half its length (up to 64 times, and not below a tenth of
/// the tolerance), so a climb that overshoots the middle of a slab or a ball closes in on it.
/// A point the search reaches is certified once it is farther than `wall + 5 tol` from the
/// offset faces (the direct step lands `10 tol` past the wall, so a ball's rounding does not
/// decide it). Every face open is [`WallRoom::NoWalls`]; a face of a kind the bound cannot
/// measure is [`WallRoom::Unmeasurable`], before any search; a face whose box or shape cannot
/// be made is [`WallRoom::NotShown`], as is a search that finds no witness, with the depth it
/// asked for, the deepest it reached, and whether a point that deep was found but not proved.
/// The search runs on the closest-point solves; a witness it finds is then certified
/// ([`face_distance_lower_bound`], and for a face on a plane or a sphere its exact distance
/// from the whole plane or sphere, [`plane_distance_lower_bound`],
/// [`sphere_distance_lower_bound`]): its clearance from the offset faces above
/// `wall + 5 tol`, each ball of its path proved free of the boundary farther than the step to
/// the next, and the first ball's gap at its sample. A witness that does not certify is passed
/// over; a climb that passed one goes on, and the deepest point it ends on is certified once
/// more. The search is not a proof that there is no room: the deepest point it reports can be
/// short of the body's (a climb stalls on a ridge between two faces, where a sample's normal
/// does not lead to the deepest region).
/// Samples and faces whose evaluations or solves end in an operation failure
/// (`SolidError::is_operation_failure`) are skipped; the face classifications may make UV
/// trims on `b`.
///
/// # Errors
///
/// `InvalidInput` for a wall not finite and positive, a body that is not a closed manifold
/// solid, or one that is not a valid solid facing out ([`is_outward_solid`]: a body with every
/// face flipped is refused by the validity check's pointer check); the other errors of the
/// face boxes, shapes, classifications, evaluations, closest-point solves and distance bounds.
pub fn shell_wall_room(
    k: &mut Kernel,
    b: &mut Brep,
    open: &[FaceId],
    wall: f64,
) -> Result<WallRoom> {
    wall_room(k, b, open, wall, false, None, Margin::resolution)
}

/// [`shell_wall_room`] asking whether a feature is one the wall fills (taken off a shell
/// solid, `thin_features`): a witness has to be farther than the wall and the larger of
/// [`RESOLUTION`] tolerances and a thousandth of the wall (the room test's margin before
/// solidcraft#27213), and its certificate claims only the wall. So the features taken off are
/// those they were: a pad a few micrometres wider than two walls is filled, not kept with a
/// slit of a cavity inside it.
///
/// # Errors
/// As [`shell_wall_room`].
pub fn feature_wall_room(
    k: &mut Kernel,
    b: &mut Brep,
    open: &[FaceId],
    wall: f64,
) -> Result<WallRoom> {
    wall_room(k, b, open, wall, false, None, Margin::wall_fraction)
}

/// A wall a shell left thicker than asked, under a feature it kept solid
/// ([`thicker_under_a_cap`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThickWall {
    /// The point of the hollow's wall where the wall was measured.
    pub at: Point3,
    /// The point of the feature nearest to it.
    pub outside: Point3,
    /// How far apart the hollow and the outside of the body are there.
    pub thickness: f64,
}

/// Where taking the feature `feature` off `b` leaves the wall under it thickest, when that is
/// thicker than asked, `None` when no such place is found (solidcraft#36479): `base` is `b`
/// without the feature, closed by the faces `caps` over its footprint. The hollow of `base` ends `wall` under a cap, as if the outside were there. That
/// is the hollow of `b` only under a footprint no wider than two walls, where the walls of the
/// feature's own sides meet. Under a wider one the hollow rises into the feature.
///
/// Shown by a point of a cap farther than the wall from every face of `b` but the feature's
/// (the footprint's rim, where the face the feature stands on ends), with the point `wall`
/// under it farther than the wall from every face of `b`: the hollow of `b` reaches past the
/// hollow of `base` there. "Farther" is by the larger of [`RESOLUTION`] tolerances and a
/// thousandth of the wall, as in [`feature_wall_room`]. The points are samples of the caps,
/// each moved along its cap away from the nearest of those faces, and the thickest place met
/// is the one given. A search, not a proof: `None` is no claim, and the wall can be thicker
/// still elsewhere.
///
/// # Errors
/// Those of the classifications, evaluations and closest-point solves but operation failures,
/// whose samples and faces are skipped.
pub fn thicker_under_a_cap(
    k: &mut Kernel,
    b: &Brep,
    feature: &[FaceId],
    base: &Brep,
    caps: &[FaceId],
    wall: f64,
) -> Result<Option<ThickWall>> {
    let tol = b.tolerance();
    let past = Margin::wall_fraction(wall, tol).found;
    let (mut own, mut rest) = (FaceSet::new(), FaceSet::new());
    for f in brep_p1::faces(b, None)? {
        let set = if feature.contains(&f) {
            &mut own
        } else {
            &mut rest
        };
        if !set.add(k, b, f)? {
            return Ok(None);
        }
    }
    let mut samples: Vec<(Point3, Vec3, usize)> = Vec::new();
    // the classifications may make UV trims on the body they read
    let mut probe = base.clone_standing_for_self_keeping_definitions()?;
    for &f in caps {
        let Some(fu) = outer_faceuse(&probe, f)? else {
            continue;
        };
        let inward = if probe.faceuse(fu)?.orientation == OrientType::Same {
            -1.0
        } else {
            1.0
        };
        let domain = probe.face(f)?.uv_domain;
        let first = samples.len();
        sample_wall(k, &mut probe, f, domain, inward, 0, &mut samples)?;
        if samples.len() == first {
            sample_planar_trim(k, &probe, f, domain, inward, 0, &mut samples)?;
        }
    }
    // the closest-point solves read the body through a mutable view; its ids are `b`'s
    let mut read = b.clone_standing_for_self_keeping_definitions()?;
    let query = BrepQuery::of_brep(&read);
    let identity = query.effective_identity();
    let objects = LiveBrepObjects::new(&mut read, &identity, None)?;
    let k: &Kernel = k;
    let mut found: Option<ThickWall> = None;
    for (mut at, inward, _) in samples {
        k.check_cancelled(OP)?;
        let (mut d, mut rim) = rest.nearest(k, &objects, at)?;
        let mut stride = 0.9;
        for _ in 0..STEPS {
            if d >= past {
                let under = at + inward * wall;
                let (up, outside) = own.nearest(k, &objects, under)?;
                let thickness = up.min(rest.nearest(k, &objects, under)?.0);
                let thickest = found.map_or(past, |w| w.thickness);
                if let Some(outside) = outside.filter(|_| thickness >= thickest) {
                    found = Some(ThickWall {
                        at: under,
                        outside,
                        thickness,
                    });
                }
            }
            let Some(from) = rim.filter(|_| d.is_finite()) else {
                break;
            };
            let away = at - from;
            let Some((_, along)) = (away - inward * inward.dot(away)).length_and_unit() else {
                break;
            };
            // shorter than the distance to the rim, so the point stays over the cap
            let next = at + along * (stride * d);
            let (dn, rn) = rest.nearest(k, &objects, next)?;
            if above(dn, d + 1e-9 * d) {
                (at, d, rim) = (next, dn, rn);
            } else {
                stride *= 0.5;
                if stride * d < 0.1 * tol {
                    break;
                }
            }
        }
    }
    Ok(found)
}

/// [`shell_wall_room`] for a body its caller has proved a valid solid facing out
/// ([`is_outward_solid`] answered true, or a proof that stands in for it) and not changed
/// since, so it does not prove the orientation again. With no open faces, the minimum witness
/// ball diameter is the body's zone tolerance, the resolution at which the kernel separates
/// vertices. The constructed shell still has to pass the result checks.
///
/// # Errors
/// As [`shell_wall_room`], but for the solid test's.
pub fn shell_wall_room_of_proved(
    k: &mut Kernel,
    b: &mut Brep,
    open: &[FaceId],
    wall: f64,
) -> Result<WallRoom> {
    let margin = if open.is_empty() {
        Margin::cavity_width
    } else {
        Margin::resolution
    };
    wall_room(k, b, open, wall, true, None, margin)
}

/// Room behind the selected faces of a face offset on a solid whose orientation the caller
/// takes as given. A planar face can move inward along a thin wall even when the wall is too
/// narrow for the usual first ball of the climb. Its trim can also be small compared to the
/// UV domain of the plane it lies on. The search can steer around a nearby boundary and
/// must certify inward depth from the plane.
///
/// # Errors
/// As [`shell_wall_room_of_proved`].
pub fn face_offset_room_of_proved(
    k: &mut Kernel,
    b: &mut Brep,
    picked: &[FaceId],
    wall: f64,
) -> Result<WallRoom> {
    let open: Vec<_> = b
        .face_list()
        .iter()
        .copied()
        .filter(|f| !picked.contains(f))
        .collect();
    let planar_face_offset = match picked {
        [face] => b
            .face(*face)?
            .surface
            .as_ref()
            .is_some_and(|surface| matches!(surface.kind(), SurfaceKind::Plane(_)))
            .then_some(*face),
        _ => None,
    };
    wall_room(
        k,
        b,
        &open,
        wall,
        true,
        planar_face_offset,
        Margin::resolution,
    )
}

/// [`shell_wall_room`]; `proved`: the caller has proved `b` a valid solid facing out;
/// `planar_face_offset`: the selected wall of a single inward planar face offset;
/// `margin`: what a witness must show beyond the wall, from the wall and the body's tolerance.
fn wall_room(
    k: &mut Kernel,
    b: &mut Brep,
    open: &[FaceId],
    wall: f64,
    proved: bool,
    planar_face_offset: Option<FaceId>,
    margin: fn(f64, f64) -> Margin,
) -> Result<WallRoom> {
    if !(wall.is_finite() && wall > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "a wall is finite and positive",
        ));
    }
    if !is_manifold_solid(b)? {
        return Err(SolidError::invalid_input(
            OP,
            "a wall is offset inside a closed solid",
        ));
    }
    let list = brep_p1::faces(b, None)?;
    for &f in &list {
        let measurable = match b.face(f)?.surface.as_ref() {
            Some(s) => measurable(k, s)?,
            None => false,
        };
        if !measurable {
            return Ok(WallRoom::Unmeasurable { face: f });
        }
    }
    // the inward direction is read off the outer faceuses: they must face out of the
    // material, which manifold topology alone does not say (a body with every face flipped
    // is still manifold, and its volume still positive: the validity check's pointer check
    // is what refuses it)
    if !proved && !is_outward_solid(k, b)? {
        return Err(SolidError::invalid_input(
            OP,
            "a valid closed solid facing out",
        ));
    }
    let tol = b.tolerance();
    let m = margin(wall, tol);
    let min_seed = m.step - wall;
    let initial_seed = min_seed.max(1e3 * tol);
    if !m.step.is_finite() || !initial_seed.is_finite() {
        return Err(SolidError::invalid_input(
            OP,
            "the room search step must be finite",
        ));
    }
    let not_shown = |deepest: Option<f64>, unproved: bool| WallRoom::NotShown {
        needs: m.found,
        deepest,
        unproved,
    };
    let (mut all, mut walls) = (FaceSet::new(), FaceSet::new());
    for &f in &list {
        if !all.add(k, b, f)? {
            return Ok(not_shown(None, false));
        }
        if !open.contains(&f) && !walls.add(k, b, f)? {
            return Ok(not_shown(None, false));
        }
    }
    if walls.faces.is_empty() {
        return Ok(WallRoom::NoWalls);
    }
    // each sample with its face's index in `all`
    let mut samples: Vec<(Point3, Vec3, usize)> = Vec::new();
    for &f in &walls.faces {
        // (every offset face is in `all`: none first otherwise)
        let own = all.faces.iter().position(|&g| g == f).unwrap_or(usize::MAX);
        let Some(fu) = outer_faceuse(b, f)? else {
            continue;
        };
        let inward = if b.faceuse(fu)?.orientation == OrientType::Same {
            -1.0
        } else {
            1.0
        };
        let dom = b.face(f)?.uv_domain;
        let first = samples.len();
        sample_wall(k, b, f, dom, inward, own, &mut samples)?;
        if planar_face_offset.is_some() && samples.len() == first {
            sample_planar_trim(k, b, f, dom, inward, own, &mut samples)?;
        }
    }
    let query = BrepQuery::of_brep(b);
    let identity = query.effective_identity();
    let objects = LiveBrepObjects::new(b, &identity, None)?;
    let k: &Kernel = k;
    // A step of `h` inward from a sample ends at a ball's centre when no face is nearer to it
    // than `h` (the step crossed none, and the ball touches only the sample's face).
    let ball = |s: Point3, n: Vec3, h: f64| -> Result<Option<(Point3, f64, Point3)>> {
        let c = s + n * h;
        let (r, nearest) = all.nearest(k, &objects, c)?;
        Ok(nearest
            .filter(|_| r.is_finite() && r >= h * (1.0 - 1e-9))
            .map(|at| (c, r, at)))
    };
    // A point certified, or the note that one deep enough was found and not proved.
    let mut unproved = false;
    let mut patches = Patches::default();
    let mut certify = |s: Point3, chain: &[Point3]| -> Result<Option<WallRoom>> {
        let room = objects.with_brep(|b| {
            if let Some(face) = planar_face_offset {
                let Some(SurfaceKind::Plane(plane)) = b
                    .face(face)?
                    .surface
                    .as_ref()
                    .map(crate::surface::surface::Surface::kind)
                else {
                    return Ok(None);
                };
                let Some(fu) = outer_faceuse(b, face)? else {
                    return Ok(None);
                };
                let reverse = b.faceuse(fu)?.orientation == OrientType::Same;
                let depth = chain
                    .last()
                    .and_then(|&p| plane_side_distance_lower_bound(plane, p, reverse));
                if depth.is_none_or(|d| d <= m.claim) {
                    return Ok(None);
                }
            }
            certified(k, b, &mut patches, &all.faces, &walls.faces, s, chain, m)
        })?;
        unproved |= room.is_none();
        Ok(room)
    };
    // the farthest from the offset faces a point reached inside the body was, for the refusal
    let mut deepest: Option<f64> = None;
    let mut reached = |d: f64| {
        if d.is_finite() {
            deepest = Some(deepest.map_or(d, |x| x.max(d)));
        }
    };
    // First the direct step from each sample.
    let h = m.step * (1.0 - 1e-9);
    for &(s, n, own) in &samples {
        let c = s + n * m.step;
        // A sample is a point on a face: one nearer than `h` to `c` (its distance computed
        // below `h` by more than its rounding) shows the ball is not clear without a solve,
        // the nearest face being no farther. On T-5017's vase the samples across each flute
        // do, for nearly every sample: a closest-point solve per sample otherwise.
        let under = |q: &(Point3, Vec3, usize)| (q.0 - c).length() < h * (1.0 - 1e-12);
        if samples.iter().filter(|q| q.2 == own).any(under) || samples.iter().any(under) {
            continue;
        }
        // (the ball's verdict alone: `clear_of` solves only the faces whose boxes are nearer
        // than the step and stops at the first one under it, where most samples of a fluted
        // or ribbed face end, T-5017's vase: 3.5 s of nearest-face solves)
        if !all.clear_of(k, &objects, c, h, own)? {
            continue;
        }
        let d = walls.nearest(k, &objects, c)?.0;
        reached(d);
        if d >= m.found {
            if let Some(room) = certify(s, &[c])? {
                return Ok(room);
            }
        }
    }
    // Then climb from a small ball at each sample, by most of the ball's radius while
    // the depth grows. A planar offset can gain depth while going around a boundary.
    // A step that fails to gain depth is tried again at half the length.
    // A step counts as deeper when it gains more than rounding: a billionth of the depth, but
    // never more than a hundredth of the tolerance, so a large part still closes in on its
    // middle to well within the tolerance.
    let creep = |d: f64| (1e-9 * d).min(0.01 * tol);
    // with no face open the offset faces are all the faces, in the same order: the depth is the
    // ball's own radius, not asked for a second time
    let all_offset = walls.faces == all.faces;
    for &(s, n, _) in &samples {
        let mut seed = initial_seed;
        let mut start = ball(s, n, seed)?;
        // The size of an inscribed ball across the part does not bound how far it extends
        // along the move. Find a starting ball that fits before climbing along the part.
        while planar_face_offset.is_some() && start.is_none() && seed > min_seed && min_seed > 0.0 {
            k.check_cancelled(OP)?;
            seed = (0.5 * seed).max(min_seed);
            start = ball(s, n, seed)?;
        }
        let Some((mut c, mut r, mut boundary)) = start else {
            continue;
        };
        // (the depth of a point `p` whose nearest face of all is `r` away, at `boundary`)
        let depth_at = |p: Point3, r: f64, boundary: Point3| {
            if planar_face_offset.is_some() {
                Ok(((p - s).dot(n), None))
            } else if all_offset {
                Ok((r, Some(boundary)))
            } else {
                walls.nearest(k, &objects, p)
            }
        };
        let mut chain = vec![c];
        let (mut d, mut q) = depth_at(c, r, boundary)?;
        let mut stride = 0.9;
        let (mut steps, mut halvings) = (0, 0);
        // the chain's length when it was last certified: once at the first point past the
        // wall, and once more at the deepest point the climb ends on, where a curved face's
        // bound, which closes in on its surface only so far, has the most room to prove it
        let mut tried = 0;
        while steps < STEPS {
            reached(d);
            if d >= m.found && tried == 0 {
                tried = chain.len();
                if let Some(room) = certify(s, &chain)? {
                    return Ok(room);
                }
            }
            // a step this short moves the point by less than the claim can tell
            if stride * r < 0.1 * tol {
                break;
            }
            let next = if planar_face_offset.is_some() {
                let direction = planar_climb_direction(n, c - boundary, (m.found - d).max(0.0));
                c + direction * (stride * r)
            } else {
                let Some(at) = q.filter(|_| d > 0.0 && d.is_finite()) else {
                    break;
                };
                c + (c - at) * (stride * r / d)
            };
            let (rn, nearest) = all.nearest(k, &objects, next)?;
            let Some(nearest) = nearest.filter(|_| above(rn, 0.0) && rn.is_finite()) else {
                break;
            };
            let (dn, qn) = depth_at(next, rn, nearest)?;
            if dn <= d + creep(d) {
                halvings += 1;
                if halvings > HALVINGS {
                    break;
                }
                stride *= 0.5;
                continue;
            }
            steps += 1;
            (c, r, boundary, d, q) = (next, rn, nearest, dn, qn);
            chain.push(c);
        }
        reached(d);
        if d >= m.found && tried != chain.len() {
            if let Some(room) = certify(s, &chain)? {
                return Ok(room);
            }
        }
    }
    Ok(not_shown(deepest, unproved))
}

/// A straight step to the target is preferred when the plane through the nearest boundary
/// point perpendicular to `away` leaves room for it. Otherwise take the bisector of the
/// depth and clearance gradients when both can grow. This chooses a direction for the
/// search. The actual step and witness are checked against the exact faces.
fn planar_climb_direction(inward: Vec3, away: Vec3, remaining: f64) -> Vec3 {
    let Some((clearance, gradient)) = away.length_and_unit() else {
        return inward;
    };
    if -inward.dot(gradient) * remaining <= clearance {
        return inward;
    }
    (inward + gradient)
        .length_and_unit()
        .map_or(inward, |(_, dir)| dir)
}

/// Sample the grid on one wall, refining it when no point lands inside the trim.
fn sample_wall(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    domain: Extent2d,
    inward: f64,
    own: usize,
    samples: &mut Vec<(Point3, Vec3, usize)>,
) -> Result<()> {
    let first = samples.len();
    let mut side = GRID;
    while samples.len() == first && side <= FINEST {
        k.check_cancelled(OP)?;
        for i in 0..side {
            for j in 0..side {
                if samples.len() >= MAX_SAMPLES {
                    return Ok(());
                }
                let uv = domain.evaluate(
                    (i as f64 + 0.5) / side as f64,
                    (j as f64 + 0.5) / side as f64,
                );
                match face_classify_uv(k, b, f, uv) {
                    Ok(PointClassType::Face) => {}
                    Ok(_) => continue,
                    Err(e) if e.is_operation_failure() => continue,
                    Err(e) => return Err(e),
                }
                let Some(surf) = b.face(f)?.surface.as_ref() else {
                    return Ok(());
                };
                let at = surf.evaluate_point(k, uv);
                let n = surf.evaluate_normal(k, uv, Side::Left, Side::Left);
                let (at, n) = match (at, n) {
                    (Ok(at), Ok(n)) => (at, n),
                    (Err(e), _) | (_, Err(e)) if !e.is_operation_failure() => return Err(e),
                    _ => continue,
                };
                let len = n.length();
                if !above(len, 0.0) || !len.is_finite() {
                    continue;
                }
                samples.push((at, n * (inward / len), own));
            }
        }
        side *= 2;
    }
    Ok(())
}

/// A cap can occupy a small portion of its plane's chart or have arms shorter across than
/// the grid spacing even in its trim box. Classify whole isoparameter lines across the box
/// and choose the midpoints of their interior intervals. Only candidate points leave the
/// copy: the trim queries can adjust edge tolerances, and certification uses the input body.
fn sample_planar_trim(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    dom: Extent2d,
    inward: f64,
    own: usize,
    samples: &mut Vec<(Point3, Vec3, usize)>,
) -> Result<()> {
    k.check_cancelled(OP)?;
    let mut probe = b.clone_standing_for_self_keeping_definitions()?;
    if native_failure(create_uv_trim_curves(k, &mut probe, f))?.is_none() {
        return Ok(());
    }
    let domain = native_failure(certified_uv_trim_domain(k, &probe, f))?
        .flatten()
        .and_then(|trim| dom.intersect(&trim).ok());
    let Some(domain) = domain else {
        return Ok(());
    };
    let face = probe.face_mut(f)?;
    face.uv_domain = domain;
    let Some(surf) = face.surface.as_ref() else {
        return Ok(());
    };
    // The normal of a plane is constant over its chart.
    let Some(normal) =
        native_failure(surf.evaluate_normal(k, domain.evaluate(0.5, 0.5), Side::Left, Side::Left))?
    else {
        return Ok(());
    };
    let len = normal.length();
    if !above(len, 0.0) || !len.is_finite() {
        return Ok(());
    }
    if let Some(points) = native_failure(interior_line_samples(k, &mut probe, f, 0.5))? {
        let direction = normal * (inward / len);
        let available = MAX_SAMPLES.saturating_sub(samples.len());
        samples.extend(
            points
                .into_iter()
                .take(available)
                .map(|p| (p, direction, own)),
        );
    }
    Ok(())
}

/// The part of a step of computed length `step` from the sample not proved free of the
/// boundary, the step's end proved `lower` from every face: the step's length rounded up
/// (within `gamma_4` of exact), less `lower`, the difference rounded up; never below 0. A
/// step whose computed length equals `lower` still has a positive gap.
pub fn gap_of(step: f64, lower: f64) -> f64 {
    ((step * (1.0 + gamma(4)) - lower) * (1.0 + gamma(1))).max(0.0)
}

/// The certified lower bound of the distance from `p` to the nearest of `faces`, asked to
/// reach `want`.
fn least(
    k: &Kernel,
    b: &Brep,
    patches: &mut Patches,
    faces: &[FaceId],
    p: Point3,
    want: f64,
) -> Result<f64> {
    let mut best = f64::INFINITY;
    for &f in faces {
        best = best.min(face_least(k, b, patches, f, p, want)?);
    }
    Ok(best)
}

/// Each face's Bézier patches ([`BezierPatches`]), made the first time a bound on the face is
/// asked: the body does not change while its room is searched, and the certificate bounds
/// the same faces from every point of every chain (making them was a third of its time on
/// T-5017's vase). The bound from them is [`face_distance_lower_bound`]'s.
#[derive(Default)]
pub struct Patches(BTreeMap<FaceId, BezierPatches>);

impl Patches {
    /// [`face_distance_lower_bound`] of face `f` of `b` from `p`, asked to reach `want`, on the
    /// face's patches made once.
    fn bound(&mut self, k: &Kernel, b: &Brep, f: FaceId, p: Point3, want: f64) -> Result<f64> {
        let face = b.face(f)?;
        let Some(surf) = face.surface.as_ref() else {
            // (its refusal, by name)
            return face_distance_lower_bound(k, b, f, p, want);
        };
        let patches = match self.0.entry(f) {
            std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
            std::collections::btree_map::Entry::Vacant(e) => e.insert(BezierPatches::of(k, surf)?),
        };
        patches.distance_lower_bound(Some(&face.uv_domain), p, want)
    }
}

/// The certified lower bound of the distance from `p` to face `f`, asked to reach `want`: a
/// face on a plane or a sphere is bounded by its distance from the whole plane or sphere
/// ([`plane_distance_lower_bound`], [`sphere_distance_lower_bound`], exact to their rounding)
/// where that reaches `want`, else by the larger of that and its NURBS form's bound
/// ([`face_distance_lower_bound`], which from a ball's centre closes in only to about a
/// thousandth of its radius, and on a plane only to about a billionth of the part's size, so
/// short of the tolerance on a part 25 m across, solidcraft#27213).
pub fn face_least(
    k: &Kernel,
    b: &Brep,
    patches: &mut Patches,
    f: FaceId,
    p: Point3,
    want: f64,
) -> Result<f64> {
    let exact = match b.face(f)?.surface.as_ref() {
        Some(s) => match (s.kind(), AnalyticSupport::of(s)) {
            (SurfaceKind::Plane(plane), _) => plane_distance_lower_bound(plane, p),
            (_, Some(AnalyticSupport::Sphere { placement, radius })) => {
                sphere_distance_lower_bound(placement.origin(), radius, p)
            }
            _ => None,
        },
        None => None,
    };
    Ok(match exact {
        Some(lo) if lo >= want => lo,
        lo => patches.bound(k, b, f, p, want)?.max(lo.unwrap_or(0.0)),
    })
}

/// The witness at the end of `chain`, reached from the sample `s`, certified: each ball's
/// centre farther from every face than the step to the next (the step stays in a ball free
/// of the boundary), the last one farther than `m.claim` from the offset faces (the bound
/// asked to reach `m.found`, the depth the search found it at); `None` where a bound falls
/// short.
#[allow(clippy::too_many_arguments)]
pub fn certified(
    k: &Kernel,
    b: &Brep,
    patches: &mut Patches,
    all: &[FaceId],
    walls: &[FaceId],
    s: Point3,
    chain: &[Point3],
    m: Margin,
) -> Result<Option<WallRoom>> {
    let (Some(&first), Some(&last)) = (chain.first(), chain.last()) else {
        return Ok(None);
    };
    let step = (first - s).length();
    let gap = gap_of(
        step,
        least(k, b, patches, all, first, step * (1.0 + gamma(4)))?,
    );
    for (a, z) in chain.iter().zip(chain.iter().skip(1)) {
        // the step's length within gamma_4 of exact: rounded up, as the first one
        let step = (*z - *a).length() * (1.0 + gamma(4));
        if !above(least(k, b, patches, all, *a, step * (1.0 + 1e-6))?, step) {
            return Ok(None);
        }
    }
    let clearance = least(k, b, patches, walls, last, m.found)?;
    Ok((clearance > m.claim).then_some(WallRoom::Room {
        centre: last,
        clearance,
        gap,
    }))
}
