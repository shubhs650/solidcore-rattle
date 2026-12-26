// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Whether a Form keeps an offset from a body over its whole evaluated surface, and the smallest
//! raises that bring it there: the kernel's proof and search
//! ([`solidcore::form_clearance`]) on a copy of the body, so a cancelled call changes nothing.
pub(crate) use ::solidcore_ops1::form_clearance::*;

use std::collections::BTreeMap;

use solidcore::form_clearance as kernel;
use solidcore::form_limit::ControlCage;
use solidcore_convert::{record_vec3, vec3};
use solidcore_record::Vec3;

use crate::body::Body;
use crate::contact::{copy_of, poisoned};
use crate::session::{run_on, Answer as Outcome};
use crate::Result;

pub(crate) use kernel::{raise::Raises, Answer, Want, Why, MAX_LOOKS};

/// The routine a cage is refused for before the kernel sees it.
const OP: &str = "form_clearance::cage";

impl Outcome for kernel::Clearance {}
impl Outcome for Raises {}

/// A Form's control cage: the surface is its Catmull–Clark limit.
#[derive(Clone, Debug, PartialEq)]
pub struct FormCage {
    /// Control points in millimetres, in the Form's own space.
    pub points: Vec<Vec3>,
    /// The Form's origin and axes in the body's space.
    pub placement: (Vec3, [Vec3; 3]),
    /// Faces as cycles of point indices, wound alike.
    pub faces: Vec<Vec<usize>>,
    /// Creased edges by their ends, with their sharpness.
    pub edges: Vec<([usize; 2], f64)>,
    /// Creased vertices with their sharpness.
    pub vertices: Vec<(usize, f64)>,
}

impl FormCage {
    /// The kernel's cage, in the body's space.
    ///
    /// # Errors
    /// `InvalidInput` for an edge or a vertex creased twice: which of the two sharpnesses the
    /// surface had would hang on their order. An edge is the same one from either end.
    fn kernel(&self) -> solidcore::Result<ControlCage> {
        let twice =
            || solidcore::SolidError::invalid_input(OP, "an edge or vertex is creased twice");
        let (origin, axes) = self.placement;
        let mut edges = BTreeMap::new();
        for &([a, b], sharpness) in &self.edges {
            if edges.insert([a.min(b), a.max(b)], sharpness).is_some() {
                return Err(twice());
            }
        }
        let mut vertices = BTreeMap::new();
        for &(vertex, sharpness) in &self.vertices {
            if vertices.insert(vertex, sharpness).is_some() {
                return Err(twice());
            }
        }
        let cage = ControlCage {
            points: self.points.iter().copied().map(vec3).collect(),
            faces: self.faces.clone(),
            edges,
            vertices,
            error: 0.0,
        };
        Ok(cage.placed(vec3(origin), axes.map(vec3)))
    }

    /// The faces whose surface moves when any of `points` does: those around them and the next
    /// ring.
    ///
    /// # Errors
    /// The kernel's refusal of a cage that is not one.
    pub fn moved_faces(&self, points: &[usize]) -> solidcore::Result<Vec<usize>> {
        let cage = self.kernel()?;
        Ok(cage
            .links()?
            .moved_faces(&cage, &points.iter().copied().collect()))
    }
}

/// How a Form stands against a body ([`Body::form_clearance`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Clearance {
    /// Proved kept, measured broken, or neither.
    pub answer: Answer,
    /// Of the places measured the one that keeps the offset least: its signed distance from the
    /// material and where it is.
    pub least: Option<(f64, Vec3)>,
}

impl Body {
    /// Whether the evaluated Form over `faces` of `cage` keeps `want` from this body, proved for
    /// every point of it or not at all ([`solidcore::form_clearance`]). `looks` counts down the
    /// work that is left for all answers about one edit, from [`MAX_LOOKS`]; an answer takes at
    /// most half of it.
    ///
    /// # Errors
    /// [`crate::Error::Refused`] for a cage, faces or distances the kernel refuses;
    /// [`crate::Error::Cancelled`]; those of the session.
    pub fn form_clearance(
        &self,
        cage: &FormCage,
        faces: &[usize],
        want: Want,
        looks: &mut usize,
    ) -> Result<Clearance> {
        poisoned(&[self])?;
        let found = run_on("form_clearance::clearance", &[("target", self)], |k| {
            let cage = cage.kernel()?;
            let mut b = copy_of(k, self)?;
            kernel::clearance(k, &mut b, &cage, faces, want, looks)
        })?;
        Ok(Clearance {
            answer: found.answer,
            least: found.least.map(|(d, at)| (d, record_vec3(at))),
        })
    }

    /// The smallest raises that bring the evaluated Form over `faces` to `want` from this body,
    /// as far as a search finds ([`solidcore::form_clearance::raise`]). Each raise names the
    /// control points it moves and how far each goes, in the body's space, a millimetre of it.
    /// `looks` is as for [`Body::form_clearance`], and only that proves.
    ///
    /// # Errors
    /// As [`Body::form_clearance`], and for a raise of points that are not there.
    pub fn form_raises(
        &self,
        cage: &FormCage,
        faces: &[usize],
        want: Want,
        raises: &[Vec<(usize, Vec3)>],
        cap: f64,
        looks: &mut usize,
    ) -> Result<Raises> {
        poisoned(&[self])?;
        let raises: Vec<Vec<_>> = raises
            .iter()
            .map(|moves| moves.iter().map(|&(i, by)| (i, vec3(by))).collect())
            .collect();
        run_on("form_clearance::raises", &[("target", self)], |k| {
            let cage = cage.kernel()?;
            let mut b = copy_of(k, self)?;
            kernel::raise::raise(k, &mut b, &cage, faces, want, (&raises, cap), looks)
        })
    }
}
