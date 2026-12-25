// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::continued` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::surface::extend::ExtendRefusal;
use crate::surface::side::BoxSide;

pub const OP: &str = "surface::continued::Surface::continued";

/// A full turn, degrees.
const TURN: f64 = 360.0;

/// Widens `row` at its end nearer `at` by `by`; whether that was its high end.
pub fn widen(row: &mut [f64; 2], at: f64, by: f64) -> bool {
    let high = (at - row[1]).abs() <= (at - row[0]).abs();
    if high {
        row[1] += by;
    } else {
        row[0] -= by;
    }
    high
}

/// The distance across a side, at `rho` model units per radian, that `room` degrees of a row
/// take (none for no room).
pub(super) fn room_distance(room: f64, rho: f64) -> f64 {
    room.max(0.0).to_radians() * rho
}

/// Holds `row`, grown from `old` at its `high` end (or low), within `[lo, hi]`: refused when
/// proved past them (beyond the rounding of the sums that made it, 2 ulps of its largest
/// term) naming the distance to the bound at `rho` per radian, set to them when within that
/// rounding.
pub fn within(
    row: &mut [f64; 2],
    old: [f64; 2],
    high: bool,
    [lo, hi]: [f64; 2],
    rho: f64,
    refusal: ExtendRefusal,
) -> Result<()> {
    let rounding = 2.0 * f64::EPSILON * row[0].abs().max(row[1].abs()).max(hi.abs()).max(lo.abs());
    if row[0] < lo - rounding || row[1] > hi + rounding {
        let room = if high { hi - old[1] } else { old[0] - lo };
        return Err(SolidError::ExtendRefused {
            operation: OP,
            refusal,
            distance: Some(room_distance(room, rho)),
        });
    }
    row[0] = row[0].max(lo);
    row[1] = row[1].min(hi);
    Ok(())
}

/// Holds a sweep `row` grown from `old` at its `high` end (or low) to at most a turn: refused
/// when proved over one, naming the distance to a full turn at `rho` per radian; set to
/// exactly one when within the rounding of the sum.
pub fn at_most_a_turn(
    row: &mut [f64; 2],
    old: [f64; 2],
    high: bool,
    rho: f64,
    op: &'static str,
) -> Result<()> {
    let span = row[1] - row[0];
    let rounding = 2.0 * f64::EPSILON * row[0].abs().max(row[1].abs()).max(TURN);
    if span - TURN > rounding {
        return Err(SolidError::ExtendRefused {
            operation: op,
            refusal: ExtendRefusal::OverATurn,
            distance: Some(room_distance(TURN - (old[1] - old[0]), rho)),
        });
    }
    if span > TURN {
        if high {
            row[1] = row[0] + TURN;
        } else {
            row[0] = row[1] - TURN;
        }
    }
    Ok(())
}

/// A face box's STEP rows: the STEP u (a revolution's sweep) and v (its generator) ranges,
/// the side's middle in STEP, and the held coordinate's value there (the end of its row the
/// side is at: the STEP image of the box's side is that row's end exactly).
pub struct Rows {
    pub sweep: [f64; 2],
    pub generator: [f64; 2],
    pub mid: Point2,
    pub at: f64,
}

/// [`Rows`] of the box `dom` by the NURBS to STEP map `step`, for a surface whose NURBS u is
/// its STEP v when `swap`.
pub fn step_rows(
    step: &dyn Fn(Point2) -> Result<Point2>,
    dom: &Extent2d,
    side: BoxSide,
    swap: bool,
) -> Result<Rows> {
    let (lo, hi, mid) = (
        step(dom.min())?,
        step(dom.max())?,
        step(side.point(dom, 0.5))?,
    );
    // the side holds the NURBS u for a u side: the generator coordinate when swapped
    let along = side.is_u() == swap;
    Ok(Rows {
        sweep: [lo.x.min(hi.x), lo.x.max(hi.x)],
        generator: [lo.y.min(hi.y), lo.y.max(hi.y)],
        mid,
        at: if along { mid.y } else { mid.x },
    })
}

/// The distance of `p` from the axis through `o` along the unit `z`.
pub fn axis_distance(p: Point3, o: Point3, z: Vec3) -> f64 {
    let r = p - o;
    (r - z * r.dot(z)).length()
}

/// The angle, degrees, of an arc of length `distance` on a circle of radius `rho`.
pub fn rate(rho: f64, distance: f64) -> Result<f64> {
    if rho.is_nan() || rho <= 0.0 {
        return Err(SolidError::invalid_input(
            OP,
            "the side's middle is on the axis",
        ));
    }
    Ok((distance / rho).to_degrees())
}
