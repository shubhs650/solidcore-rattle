// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::feature_executive` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::feature_executive::*;
pub(crate) use ::solidcore_blend2::blend::feature_executive::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use crate::boolean::merge::p3::BooleanDriver;
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::boolean::BooleanFailure;
use crate::error::defeature::DefeatureFailure;
use crate::error::{
    ignore_status, EntityRef, Failure, Reason, Result, SolidError, SM_ERR, SM_ERR_ASSERT_FAILURE,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::BooleanOperation;
use crate::geom::context::{with_mark_lock, MarkType, ALL_MARKS};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{self, SmallTopoType};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_drop_lib::boundary_moves::refused_projection;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::topology::brep::p1 as bp1;
use crate::topology::face::p3::{
    FaceBreps, FaceIntersectOptions, FaceIntersection, IntersectObjects,
};
use crate::topology::topology_traverser::{self as traverser, Entity, Marks};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, LoopId, VertexId};

/// The defeaturing executive over a base B-rep (`SmFeatureExecutive`).
#[derive(Debug)]
pub struct FeatureExecutive<'a> {
    /// `m_pBaseBrep`: the original B-rep, which becomes the base.
    pub base: &'a mut Brep,
    /// `m_sFeatures`.
    pub features: Vec<Feature>,
    /// `m_eMarkType`.
    pub mark: MarkType,
    /// The marks upstream keeps on the base B-rep's objects.
    pub marks: Marks,
    /// The patch B-reps the loops index (upstream's `new SmBrep` patches).
    pub patches: Vec<Option<Brep>>,
}

impl<'a> FeatureExecutive<'a> {
    /// `SmFeatureExecutive(crContext, rOriginalBrep)`: takes an unlocked mark (advanced,
    /// locked and released again by the constructor's local lock).
    ///
    /// # Errors
    ///
    /// Those of the mark lock.
    pub fn new(k: &mut Kernel, original: &'a mut Brep) -> Result<Self> {
        // increment and lock an unlocked mark
        let mark = with_mark_lock(k, ALL_MARKS, |_, m| m)?;
        Ok(Self {
            base: original,
            features: Vec::new(),
            mark,
            marks: Marks::default(),
            patches: Vec::new(),
        })
    }

    /// `GetBaseBrep`.
    #[must_use]
    pub fn base_brep(&self) -> &Brep {
        self.base
    }

    /// `GetFeatures`.
    #[must_use]
    pub fn features(&self) -> &[Feature] {
        &self.features
    }

    /// `GetFeatures`, mutably (for the per-feature setters).
    pub fn features_mut(&mut self) -> &mut [Feature] {
        &mut self.features
    }

    /// `GetFeatureBreps`: each feature's B-rep (`None` before partitioning).
    #[must_use]
    pub fn feature_breps(&self) -> Vec<Option<&Brep>> {
        self.features.iter().map(|f| f.fbrep.as_ref()).collect()
    }

    /// The feature B-reps, given to the caller (upstream's caller deletes them).
    #[must_use]
    pub fn into_feature_breps(self) -> Vec<Option<Brep>> {
        self.features.into_iter().map(|f| f.fbrep).collect()
    }

    /// A patch B-rep of the executive.
    #[must_use]
    pub fn patch(&self, id: PatchId) -> Option<&Brep> {
        self.patches.get(id.0).and_then(Option::as_ref)
    }

    /// `SetBaseExtDist`: every feature's loops.
    pub fn set_base_ext_dist(&mut self, ext_distance: f64) {
        for f in &mut self.features {
            f.set_base_ext_dist(ext_distance);
        }
    }

    /// Not upstream: every feature's base patch caps `caps`' faces instead of extending them
    /// ([`EndCap`]).
    pub fn set_end_caps(&mut self, caps: &[EndCap]) {
        for f in &mut self.features {
            f.end_caps = caps.to_vec();
        }
    }

    /// `SetFeatureExtDist`: every feature's loops.
    pub fn set_feature_ext_dist(&mut self, ext_distance: f64) {
        for f in &mut self.features {
            f.set_feature_ext_dist(ext_distance);
        }
    }

    /// `SetBaseRBType`: every feature's loops.
    pub fn set_base_rb_type(&mut self, rb_type: RebuildBrepType) {
        for f in &mut self.features {
            f.set_base_rb_type(rb_type);
        }
    }

    /// `SetFeatureRBType`: every feature's loops.
    pub fn set_feature_rb_type(&mut self, rb_type: RebuildBrepType) {
        for f in &mut self.features {
            f.set_feature_rb_type(rb_type);
        }
    }

    /// `AddFeatureInternal`: a feature of `loops` collected from `face`; `None` when the
    /// loops do not partition the B-rep.
    fn add_feature_internal(
        &mut self,
        k: &mut Kernel,
        face: FaceId,
        loops: Vec<FeatureLoop>,
    ) -> Result<Option<usize>> {
        // Create the feature and add the loops
        let mut feature = Feature {
            loops,
            ..Feature::default()
        };
        let stat = collect_faces(k, self.base, &mut self.marks, self.mark, &mut feature, face);
        match stat {
            Ok(()) => {}
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            // SE_MSG(SM_ERR, "Feature edges do not partition the brep")
            Err(_) => return Ok(None),
        }
        self.features.push(feature);
        Ok(Some(self.features.len() - 1))
    }

    /// `AddFeature(pFace, rFLoops)`: a feature bounded by caller-made loops (copied, as
    /// upstream's copy constructor: only their edges and rebuild types); the feature's
    /// index, `None` when the loops do not partition the B-rep.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] and dangling ids.
    pub fn add_feature_with_loops(
        &mut self,
        k: &mut Kernel,
        face: FaceId,
        loops: &[FeatureLoop],
    ) -> Result<Option<usize>> {
        let copies = loops
            .iter()
            .map(|l| FeatureLoop::new(l.base_edges.clone(), l.base_rb_type, l.feat_rb_type))
            .collect();
        self.add_feature_internal(k, face, copies)
    }

    /// `AddFeature(pFace, rLoopEdges, eOptBaseRBType, eOptFeatureRBType)`: the loop
    /// edges are sorted into chains, one loop each (all of them one loop when they
    /// cannot be sorted).
    ///
    /// # Errors
    ///
    /// As [`FeatureExecutive::add_feature_with_loops`].
    pub fn add_feature_with_edges(
        &mut self,
        k: &mut Kernel,
        face: FaceId,
        loop_edges: &[EdgeId],
        base_rb_type: RebuildBrepType,
        feature_rb_type: RebuildBrepType,
    ) -> Result<Option<usize>> {
        let mut floops = Vec::new();
        // Use topology traverser to sort edges into loops
        let mut sorted = loop_edges.to_vec();
        let mut chain_start = Vec::new();
        let stat = fix_edge_chain_list(self.base, &mut sorted, &mut chain_start);
        match stat {
            Ok(()) => {
                let n_chains = chain_start.len();
                for ii in 0..n_chains {
                    let end = if ii + 1 == n_chains {
                        sorted.len()
                    } else {
                        *chain_start
                            .get(ii + 1)
                            .ok_or_else(|| defect(CHAIN_START_PAST_EDGES))?
                    };
                    let start = *chain_start
                        .get(ii)
                        .ok_or_else(|| defect(CHAIN_START_PAST_EDGES))?;
                    let edges = sorted
                        .get(start..end)
                        .ok_or_else(|| defect(CHAIN_START_PAST_EDGES))?
                        .to_vec();
                    floops.push(FeatureLoop::new(edges, base_rb_type, feature_rb_type));
                }
            }
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => {
                // Treat edge loops as a single SmFeatureLoop
                floops.push(FeatureLoop::new(
                    loop_edges.to_vec(),
                    base_rb_type,
                    feature_rb_type,
                ));
            }
        }
        // Pass the call along and return
        self.add_feature_with_loops(k, face, &floops)
    }

    /// `AddFeature(sFaces, eOptBaseRBType, eOptFeatureRBType)`: a feature of contiguous
    /// faces, bounded by their manifold edges with one face in the feature; `None` for
    /// no faces or when the boundary does not partition the B-rep.
    ///
    /// # Errors
    ///
    /// As [`FeatureExecutive::add_feature_with_loops`].
    pub fn add_feature(
        &mut self,
        k: &mut Kernel,
        faces: &[FaceId],
        base_rb_type: RebuildBrepType,
        feature_rb_type: RebuildBrepType,
    ) -> Result<Option<usize>> {
        let Some(&face) = faces.first() else {
            // SE_MSG(SM_ERR, "Adding a feature requires at least one face")
            return Ok(None);
        };
        // Get all the edges from sFaces
        let mut feature_edges: Vec<EdgeId> = Vec::new();
        for &f in faces {
            for e in face_edges(self.base, f, false)? {
                if !feature_edges.contains(&e) {
                    feature_edges.push(e);
                }
            }
        }
        // Determine which feature edges are on the boundary (will make SmFeatureLoops)
        let mut boundary = Vec::new();
        for &e in &feature_edges {
            let edge_faces = edge::faces(self.base, e, None)?;
            let common = edge_faces.iter().filter(|f| faces.contains(f)).count();
            // Each boundary edge must be manifold, with one face in and one face out
            if common == 1 && edge_faces.len() == 2 {
                boundary.push(e);
            }
        }
        // Use first face, since known to exist
        self.add_feature_with_edges(k, face, &boundary, base_rb_type, feature_rb_type)
    }

    /// The base put back as `saved` and the executive's features, patches and marks dropped
    /// ([`Self::do_defeature`]'s failed exits).
    pub fn put_back(&mut self, saved: crate::topology::Snapshot) {
        self.base.restore(saved);
        self.features.clear();
        self.patches.clear();
        self.marks = Marks::default();
    }

    /// `RestoreFeatures`: puts back the features that were partitioned but not
    /// rebuilt, and drops them (see the module docs for upstream's index slip).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from a callee.
    pub fn restore_features(&mut self, k: &mut Kernel) -> Result<()> {
        let mut ii = 0;
        while ii < self.features.len() {
            let Some(feature) = self.features.get_mut(ii) else {
                break;
            };
            match restore_feature(k, self.base, feature) {
                Ok(true) => {
                    self.features.remove(ii);
                }
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Ok(false) | Err(_) => ii += 1,
            }
        }
        Ok(())
    }
}
