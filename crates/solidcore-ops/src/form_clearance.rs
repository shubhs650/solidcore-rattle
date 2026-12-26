// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `form_clearance` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::form_clearance::*;
pub use ::solidcore_ops2::form_clearance::*;

use std::collections::BTreeMap;

use solidcore::form_clearance as kernel;
use solidcore::form_limit::ControlCage;
use solidcore_convert::{record_vec3, vec3};
use solidcore_record::Vec3;

use crate::body::Body;
use crate::contact::{copy_of, poisoned};
use crate::session::{run_on, Answer as Outcome};
use crate::Result;

pub use kernel::{raise::Raises, Answer, Want, Why, MAX_LOOKS};

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
pub mod tests {

    use super::*;
    use crate::body::make_box;
    use crate::cancel::{within, CancelToken};

    fn panel(z: f64) -> FormCage {
        let mut cage = FormCage {
            points: Vec::new(),
            placement: (Vec3::ZERO, [Vec3::X, Vec3::Y, Vec3::Z]),
            faces: Vec::new(),
            edges: Vec::new(),
            vertices: Vec::new(),
        };
        for y in 0..5 {
            for x in 0..5 {
                cage.points.push(Vec3::new(f64::from(x), f64::from(y), z));
            }
        }
        for y in 0..4 {
            for x in 0..4 {
                let a = y * 5 + x;
                cage.faces.push(vec![a, a + 1, a + 6, a + 5]);
            }
        }
        cage
    }

    #[test]
    fn a_panel_over_a_box_is_kept_raised_and_stopped() {
        let body = make_box([-5.0, -5.0, -10.0], [20.0, 20.0, 10.0]).unwrap();
        let want = Want {
            offset: 1.0,
            tolerance: 0.005,
        };
        let looks = &mut { MAX_LOOKS };
        let all: Vec<usize> = (0..16).collect();
        let found = body.form_clearance(&panel(1.0), &all, want, looks).unwrap();
        assert_eq!(found.answer, Answer::Kept);
        // the same panel standing beside the box, which ends at x = 15: its z runs along X
        let mut beside = panel(1.0);
        let axes = [Vec3::Y, Vec3::Z, Vec3::X];
        for (x, answer) in [(15.0, Answer::Kept), (14.9, Answer::Broken)] {
            beside.placement = (Vec3::new(x, 0.0, -8.0), axes);
            let found = body.form_clearance(&beside, &all, want, looks).unwrap();
            assert_eq!(found.answer, answer, "{x}: {found:?}");
        }
        // a quarter lower, every control point may be lifted: by 0.25 mm each, no more
        let low = panel(0.75);
        let found = body.form_clearance(&low, &all, want, looks).unwrap();
        assert_eq!(found.answer, Answer::Broken);
        assert!((found.least.unwrap().0 - 0.75).abs() < 1e-9);
        let raises: Vec<_> = (0..25)
            .map(|i| vec![(i, Vec3::new(0.0, 0.0, 1.0))])
            .collect();
        let found = body
            .form_raises(&low, &all, want, &raises, 5.0, looks)
            .unwrap();
        assert!(found.enough, "{found:?}");
        assert!(found.raises.iter().all(|&r| r < 0.4), "{found:?}");
        assert_eq!(low.moved_faces(&[0]).unwrap(), [0, 1, 4, 5]);
        let token = CancelToken::default();
        token.cancel();
        let stopped = within(&token, || body.form_clearance(&low, &all, want, looks));
        assert!(
            matches!(stopped, Err(crate::Error::Cancelled)),
            "{stopped:?}"
        );
    }

    /// An edge creased once is the same edge from either end. Creased twice, the later entry
    /// would decide whether it is sharp: refused, as a vertex creased twice, by every entry.
    #[test]
    fn a_cage_creased_twice_at_one_place_is_refused() {
        let body = make_box([-5.0, -5.0, -10.0], [20.0, 20.0, 10.0]).unwrap();
        let want = Want {
            offset: 1.0,
            tolerance: 0.005,
        };
        let looks = &mut { MAX_LOOKS };
        let raises = [vec![(12, Vec3::new(0.0, 0.0, 1.0))]];
        let refused = |cage: &FormCage, looks: &mut usize| {
            let clearance = body.form_clearance(cage, &[5], want, looks);
            assert!(
                matches!(clearance, Err(crate::Error::Refused { .. })),
                "{clearance:?}"
            );
            let raised = body.form_raises(cage, &[5], want, &raises, 5.0, looks);
            assert!(
                matches!(raised, Err(crate::Error::Refused { .. })),
                "{raised:?}"
            );
            assert!(cage.moved_faces(&[12]).is_err());
        };
        for ends in [[6, 7], [7, 6]] {
            let mut once = panel(1.5);
            once.edges = vec![(ends, 10.0)];
            once.vertices = vec![(12, 2.0)];
            assert!(body.form_clearance(&once, &[5], want, looks).is_ok());
            assert!(once.moved_faces(&[12]).is_ok());
        }
        let mut edge = panel(1.5);
        edge.edges = vec![([6, 7], 10.0), ([7, 6], 0.0)];
        refused(&edge, looks);
        let mut vertex = panel(1.5);
        vertex.vertices = vec![(12, 2.0), (12, 0.0)];
        refused(&vertex, looks);
    }
}
