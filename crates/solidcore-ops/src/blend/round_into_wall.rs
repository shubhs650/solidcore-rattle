// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::round_into_wall` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops2::blend::round_into_wall::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::blend::round_into_wall::{end_points, plan, run_no_further, WallColumn, WallPiece};
use solidcore::geom::attribute::{ids, Attribute, AttributeHandle, AttributeHandlers, Behavior};
use solidcore::topology::edge;
use solidcore::{EntityRef, Vec3};

use super::{
    blend_expect, blend_impl_in, done, edge_point, Blend, BlendOptions, Corners, InTurn, SplitEnds,
};
use crate::session::with_body;
use crate::sweep::Curve;
use crate::{Body, BooleanOp, Error, Result};

#[cfg(test)]
#[allow(clippy::disallowed_methods)] // the test's closed-form oracle, not ops geometry
pub mod tests {

#[allow(unused_imports)]
use ::solidcore::methods::*;

    use super::*;
    use crate::sweep::{extrude, DraftCorner};
    use crate::{make_cylinder, session, CheckLevel};
    use solidcore::kernel::UpstreamFixes;

    /// The disc's radius (5 thick, z 0 to 5) and the boss's (3 tall, under the disc, its axis
    /// 5 along x so its foot touches the disc's rim at (10, 0, 0)), as in ops'
    /// `tests/blend.rs` `round_into_wall`.
    const DISC: f64 = 10.0;
    const BOSS: f64 = 5.0;

    /// The disc and boss, and under the disc a block x -8..-5, y -1.5..1.5 hanging 3 with a
    /// 10 degree draft: its four walls lean, so they are an open run's column (half-spaces) in
    /// the plan, beside the boss's closed loop. Its foot is 2 or more from the rim, past a round
    /// of 1, and its walls lean away below the disc: it takes nothing from the rim round.
    fn boss_and_drafted_block() -> Body {
        let disc = make_cylinder([0.0, 0.0, 0.0], DISC, 5.0).unwrap();
        let boss = make_cylinder([BOSS, 0.0, -3.0], BOSS, 3.0).unwrap();
        let corners = [[-8.0, -1.5], [-5.0, -1.5], [-5.0, 1.5], [-8.0, 1.5]];
        let square: Vec<Curve> = (0..4)
            .map(|i| Curve::Line {
                start: [corners[i][0], corners[i][1], 0.0],
                end: [corners[(i + 1) % 4][0], corners[(i + 1) % 4][1], 0.0],
            })
            .collect();
        let block = extrude(
            &square,
            [0.0, 0.0, -1.0],
            3.0,
            10.0_f64.to_radians(),
            DraftCorner::default(),
            true,
        )
        .unwrap();
        let part = crate::boolean::boolean(disc, boss, BooleanOp::Union)
            .unwrap()
            .unwrap();
        crate::boolean::boolean(part, block, BooleanOp::Union)
            .unwrap()
            .unwrap()
    }

    /// The volume a round `r` of the disc's bottom rim takes off, less what lies within the
    /// boss's cylinder carried on up (`tests/blend.rs` `round_into_wall::taken` with its
    /// `round_section`): about the disc's axis the round's section is `r (1 - cos theta)` tall
    /// at `rho = DISC - r (1 - sin theta)`, outside the boss over the angle where
    /// `rho^2 - 2 BOSS rho cos(phi) + BOSS^2 > BOSS^2`. Midpoint rule on 400000 points.
    fn taken(r: f64) -> f64 {
        let angle = |rho: f64| {
            let c = (rho * rho) / (2.0 * BOSS * rho);
            if c >= 1.0 {
                std::f64::consts::TAU
            } else {
                std::f64::consts::TAU - 2.0 * det_acos(c)
            }
        };
        let n = 400_000_u32;
        let mut sum = 0.0;
        for i in 0..n {
            let theta = (f64::from(i) + 0.5) / f64::from(n) * std::f64::consts::FRAC_PI_2;
            let (sin, cos) = (
                solidcore::math::det::sin(theta),
                solidcore::math::det::cos(theta),
            );
            let rho = DISC - r * (1.0 - sin);
            let drho = r * cos * std::f64::consts::FRAC_PI_2;
            sum += rho * angle(rho) * r * (1.0 - cos) * drho;
        }
        sum / f64::from(n)
    }

    fn det_acos(c: f64) -> f64 {
        solidcore::math::det::acos(c)
    }

    /// The index of the disc's bottom rim (through (-10, 0, 0)) in `b`'s edge list.
    fn rim(b: &Body) -> usize {
        with_body("rim", b, |k, brep| {
            let q = Vec3::new(-DISC, 0.0, 0.0);
            for (i, &e) in brep.edge_list().to_vec().iter().enumerate() {
                let d = solidcore::query::api_queries::edge_closest_point(k, brep, e, q)?
                    .closest
                    .distance;
                if d < 1e-9 {
                    return Ok(Ok::<_, Error>(Some(i)));
                }
            }
            Ok(Ok(None))
        })
        .unwrap()
        .unwrap()
        .unwrap()
    }

    /// rev-49 and krev on #34792: the rim round into a boss touching the rim, which main builds
    /// through the boss's closed loop, still builds where the open run's column (the drafted
    /// block's leaning walls, new with T-7242) fails: the build is forced to fail whenever an
    /// open run's column is planned, and the closed loop's columns alone are built, as main
    /// does. The same round with the open run's column built takes the same: the block lies
    /// clear of the round.
    #[test]
    fn a_boss_round_main_builds_still_builds_when_the_open_runs_column_fails() {
        session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied()).unwrap();
        let expect = taken(1.0);
        for fail in [false, true] {
            let b = boss_and_drafted_block();
            let before = b.volume(1e-10).unwrap();
            let e = rim(&b);
            FAIL_OPEN_RUNS.with(|f| f.set(fail));
            FAILED_OPEN_RUNS.with(|n| n.set(0));
            let made = crate::blend::blend(&b, Blend::Round, &[e], &[1.0], &[], Corners::Filled);
            FAIL_OPEN_RUNS.with(|f| f.set(false));
            // the open run's column was planned, and (forced) failed
            if fail {
                assert!(
                    FAILED_OPEN_RUNS.with(std::cell::Cell::get) > 0,
                    "no open run planned"
                );
            }
            made.unwrap_or_else(|err| panic!("fail {fail}: {err:?}"));
            assert!(b.check(CheckLevel::All).unwrap().is_valid(), "fail {fail}");
            assert_eq!(b.solid_count().unwrap(), 1, "fail {fail}");
            let got = before - b.volume(1e-10).unwrap();
            assert!(
                ((got - expect) / expect).abs() < 1e-7,
                "fail {fail}: took {got}, expected {expect}"
            );
        }
    }
}
