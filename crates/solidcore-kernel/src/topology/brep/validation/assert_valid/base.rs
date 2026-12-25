// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid::base` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep2::topology::brep::validation::assert_valid::base::*;

use std::collections::BTreeSet;

use super::{class, Cx};
use crate::error::{EntityRef, Result};
use crate::geom::a_object;
use crate::topology::shell::ShellMembers;
use crate::topology::{Brep, BrepId, EdgeId, FaceId, FaceuseId, RegionId, ShellId, VertexId};

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::math::Vec3;
    use crate::Kernel;

    #[test]
    fn flat_index_handles_valid_duplicate_owner_and_out_of_range() {
        let mut k = Kernel::default();
        let mut b = crate::primitive::api_primitives::create_box(&mut k, Vec3::ZERO, 4.0, 4.0, 4.0)
            .unwrap();
        let idx = Index::new(&b);
        for &f in b.face_list() {
            assert!(idx.contains(&b, Owner::FaceList, EntityRef::Face(f)));
        }
        for (s, sh) in b.shells().iter() {
            if let ShellMembers::Faceuses(fus) = &sh.members {
                for &fu in fus {
                    assert!(idx.contains(
                        &b,
                        Owner::Entity(EntityRef::Shell(s)),
                        EntityRef::Faceuse(fu)
                    ));
                }
            }
        }
        // Corrupt case: add a second shell sharing an existing faceuse (exercises Overflow)
        // and check that both owners match while an unrelated shell does not.
        let (first_s, first_fu) = b
            .shells()
            .iter()
            .find_map(|(s, sh)| match &sh.members {
                ShellMembers::Faceuses(fus) => fus.first().copied().map(|fu| (s, fu)),
                _ => None,
            })
            .unwrap();
        let extra_s = b
            .add_shell_record(crate::topology::Shell {
                members: ShellMembers::Faceuses(vec![first_fu]),
                ..crate::topology::Shell::default()
            })
            .unwrap();
        let third_s = b
            .add_shell_record(crate::topology::Shell::default())
            .unwrap();
        let corrupt = Index::new(&b);
        assert!(corrupt.contains(
            &b,
            Owner::Entity(EntityRef::Shell(first_s)),
            EntityRef::Faceuse(first_fu)
        ));
        assert!(corrupt.contains(
            &b,
            Owner::Entity(EntityRef::Shell(extra_s)),
            EntityRef::Faceuse(first_fu)
        ));
        assert!(!corrupt.contains(
            &b,
            Owner::Entity(EntityRef::Shell(third_s)),
            EntityRef::Faceuse(first_fu)
        ));
    }
}

#[cfg(test)]
pub mod membership_tests {

    use super::*;

    /// Every (owner, member) pair of `b`'s lists, read off the lists one by one.
    fn pairs(b: &Brep) -> BTreeSet<(Owner, EntityRef)> {
        use EntityRef as E;
        let brep = Owner::Entity(E::Brep(BrepId::from_index(0)));
        let mut out = BTreeSet::new();
        out.extend(b.region_links().into_iter().map(|r| (brep, E::Region(r))));
        out.extend(b.face_list().iter().map(|&f| (Owner::FaceList, E::Face(f))));
        out.extend(b.edge_list().iter().map(|&e| (Owner::EdgeList, E::Edge(e))));
        out.extend(
            b.vertex_list()
                .iter()
                .map(|&v| (Owner::VertexList, E::Vertex(v))),
        );
        for (r, region) in b.regions().iter() {
            let owner = Owner::Entity(E::Region(r));
            out.extend(region.shells.iter().map(|&s| (owner, E::Shell(s))));
        }
        for (s, shell) in b.shells().iter() {
            if let ShellMembers::Faceuses(fus) = &shell.members {
                let owner = Owner::Entity(E::Shell(s));
                out.extend(fus.iter().map(|&fu| (owner, E::Faceuse(fu))));
            }
        }
        for (fu, faceuse) in b.faceuses().iter() {
            let owner = Owner::Entity(E::Faceuse(fu));
            out.extend(faceuse.loopuses.iter().map(|&lu| (owner, E::Loopuse(lu))));
        }
        for (f, face) in b.faces().iter() {
            let owner = Owner::Entity(E::Face(f));
            out.extend(face.loops.iter().map(|&l| (owner, E::Loop(l))));
        }
        for (e, edge) in b.edges().iter() {
            let owner = Owner::Entity(E::Edge(e));
            out.extend(edge.edgeuses.iter().map(|&eu| (owner, E::Edgeuse(eu))));
        }
        for (v, vertex) in b.vertices().iter() {
            let owner = Owner::Entity(E::Vertex(v));
            out.extend(
                vertex
                    .vertexuses
                    .iter()
                    .map(|&vu| (owner, E::Vertexuse(vu))),
            );
        }
        out
    }

    #[test]
    fn one_edge_at_a_busy_vertex_uses_indexed_membership() {
        let mut k = crate::kernel::Kernel::default();
        let mut b = crate::primitive::api_primitives::create_box(
            &mut k,
            crate::math::Point3::ZERO,
            1.0,
            2.0,
            3.0,
        )
        .unwrap();
        let e = b.edge_list()[0];
        let v = crate::topology::edge::vertices(&b, e, None)
            .unwrap()
            .into_iter()
            .flatten()
            .next()
            .unwrap();
        assert!(matches!(
            Index::for_local(&b, &[], &[e], &[v]),
            Index::Direct
        ));
        // Only exercise the selection rule. No geometric traversal is
        // needed to model the length of the apex's use list.
        let uses = &mut b.vertex_mut(v).unwrap().vertexuses;
        uses.resize(1024, uses[0]);
        assert!(matches!(
            Index::for_local(&b, &[], &[e], &[v]),
            Index::Full(_)
        ));
    }

    #[test]
    fn direct_lookup_matches_the_full_index_for_members_and_nonmembers() {
        let mut kernel = crate::kernel::Kernel::default();
        let body = crate::primitive::api_primitives::create_box(
            &mut kernel,
            crate::math::Point3::ZERO,
            1.0,
            2.0,
            3.0,
        )
        .unwrap();
        let full = Index::new(&body);
        assert!(matches!(full, Index::Full(_)), "expected a full index");
        let entries = pairs(&body);
        assert!(!entries.is_empty());
        for &(owner, _) in &entries {
            for &(_, member) in &entries {
                assert_eq!(
                    Index::Direct.contains(&body, owner, member),
                    full.contains(&body, owner, member),
                    "{owner:?} {member:?}"
                );
                assert_eq!(
                    full.contains(&body, owner, member),
                    entries.contains(&(owner, member)),
                    "{owner:?} {member:?}"
                );
            }
        }
    }
}
