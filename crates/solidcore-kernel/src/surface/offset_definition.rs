// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::offset_definition` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::offset_definition::*;
pub use ::solidcore_geometry6::surface::offset_definition::*;
pub use ::solidcore_geometry8::surface::offset_definition::*;
pub use ::solidcore_geometry9::surface::offset_definition::*;

use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::recertify::transform_rounding;
use crate::blend::fillet_section::station::as_b_spline;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::MAX_DERIVATIVE;
use crate::nurbs::srf_basic::Surface as Nurb;
use crate::offset::construction::sheets::{offset_net_bound, offset_net_bound_unrounded, AxisMap};
use crate::surface::procedural_blend::convert::{surface_of, surface_record};
use crate::surface::procedural_blend::record::{OffsetDefinitionRecord, ParameterMapRecord};
use crate::surface::procedural_blend::{Proof, UNCERTIFIED_CEILING};
use crate::surface::procedural_sweep::ProceduralSweep;
use crate::surface::surface::p2::{Surface, SurfaceKind};

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::kernel::KernelOptions;
    use crate::nurbs::math::{CPoint, NOW};
    use crate::offset::construction::sheets::certified_offset;
    use crate::surface::procedural_blend::convert::{
        definition_surface, face_definition, offset_record_bound, surface_of, surface_record,
    };
    use crate::surface::procedural_blend::record::{FaceDefinition, NurbsSurfaceRecord};

    /// The quadratic Bezier `(-10, 0), (0, 10), (10, 0)` in xy extruded 20 along z.
    fn parabola() -> Nurb {
        let net = [(-10.0, 0.0), (0.0, 10.0), (10.0, 0.0)]
            .iter()
            .map(|&(x, y)| vec![CPoint::new(x, y, 0.0, NOW), CPoint::new(x, y, 20.0, NOW)])
            .collect();
        Nurb::new(
            net,
            2,
            1,
            vec![0., 0., 0., 1., 1., 1.],
            vec![0., 0., 1., 1.],
        )
        .unwrap()
    }

    /// The parabola's certified offset by 2, wrapped with its definition, and its bound.
    fn sheet(k: &Kernel) -> (Surface, f64) {
        let base = parabola();
        let made = certified_offset(k, &base, 2.0, 1e-6).unwrap();
        let base = Surface::from(BSplineSurface::from_nurb(base, false));
        let net = BSplineSurface::from_nurb(made.surface.clone(), false);
        let bound = sheet_bound(k, &base, &net, 2.0).unwrap();
        let s = certified_sheet_surface(made.surface, base, 2.0, bound).unwrap();
        (s, bound)
    }

    /// check-once: a certified offset sheet has a content digest (the body check keeps its faces
    /// clean): the same for its copy, another for an offset by another distance, and its net
    /// alone (no definition) another again.
    #[test]
    fn an_offset_sheet_has_a_digest_of_its_definition_and_net() {
        use crate::geom::content::{Content, Digest};
        let k = Kernel::default();
        let digest = |s: &Surface| {
            let mut d = Digest::new();
            s.content(&mut d).map(|()| d.finish())
        };
        let (s, _) = sheet(&k);
        let a = digest(&s);
        assert!(a.is_some(), "a certified sheet has a digest");
        assert_eq!(a, digest(&s.clone()), "its copy has the same");
        let base = parabola();
        let made = certified_offset(&k, &base, 2.5, 1e-6).unwrap();
        let base_s = Surface::from(BSplineSurface::from_nurb(base, false));
        let net = BSplineSurface::from_nurb(made.surface.clone(), false);
        let bound = sheet_bound(&k, &base_s, &net, 2.5).unwrap();
        let other = certified_sheet_surface(made.surface, base_s, 2.5, bound).unwrap();
        assert!(digest(&other).is_some());
        assert_ne!(a, digest(&other), "another distance, another digest");
        let SurfaceKind::BSpline(bare) = s.kind() else {
            panic!("a certified sheet is a B-spline net");
        };
        assert_ne!(
            a,
            digest(&Surface::from(bare.clone())),
            "the net without its definition is another content"
        );
    }

    /// check-once: a bound the builder took on every patch of the net it made, kept with
    /// `keep_sheet_bound`, is what the sheet's proof reads back on that kernel: the same bits, one
    /// hit, no proof run.
    #[test]
    fn a_sheet_bound_the_builder_kept_is_read_not_proved() {
        use crate::geom::certificates::lock;
        let base = parabola();
        let made = certified_offset(&Kernel::default(), &base, 2.0, 1e-6).unwrap();
        let base = Surface::from(BSplineSurface::from_nurb(base, false));
        let net = BSplineSurface::from_nurb(made.surface.clone(), false);
        let proved = sheet_bound(&Kernel::default(), &base, &net, 2.0).unwrap();
        let told = Kernel::default();
        keep_sheet_bound(&told, &base, &net, 2.0, proved);
        let before = lock(&told).counts();
        let read = sheet_bound(&told, &base, &net, 2.0).unwrap();
        assert_eq!(read.to_bits(), proved.to_bits());
        assert_eq!(
            lock(&told).counts(),
            (before.0 + 1, before.1),
            "read, not proved"
        );
    }

    /// 35 parameters off any grid the certificate used: the largest `|net - definition|`.
    fn worst(k: &Kernel, s: &Surface) -> f64 {
        let def = s.offset_definition().unwrap();
        let mut most = 0.0_f64;
        for i in 0..35 {
            let t = f64::from(i);
            let uv = Point2::new((0.0137 + t * 0.0281) % 1.0, (0.311 + t * 0.6180) % 1.0);
            let net = s.evaluate(k, uv, 0, 0, EvaluateFlags::default()).unwrap()[0][0];
            let on = def.evaluate_definition(k, uv).unwrap();
            most = most.max((net - on).length());
        }
        most
    }

    /// The net as a reader builds it from the face's stored numbers, and the definition the
    /// writer records for `s`.
    fn written(k: &Kernel, s: &Surface) -> (FaceDefinition, Surface) {
        let SurfaceKind::BSpline(net) = s.kind() else {
            panic!("a certified sheet is a B-spline net");
        };
        let rec = face_definition(k, s)
            .unwrap()
            .expect("a certified sheet's definition is recorded");
        let json = serde_json::to_string(&rec).unwrap();
        let rec = serde_json::from_str(&json).unwrap();
        (
            rec,
            Surface::from(surface_of(&surface_record(net).unwrap()).unwrap()),
        )
    }

    #[test]
    fn a_certified_sheet_keeps_its_offset_definition() {
        let k = Kernel::new(&KernelOptions::default());
        let (s, bound) = sheet(&k);
        assert!(bound > 0.0);
        assert_eq!(s.certified_bound(), bound);
        assert!(s.procedural_definition().is_some());
        assert!(s.procedural_blend().is_none());
        let e = worst(&k, &s);
        assert!(e <= bound, "{e} past {bound}");
        // the definition is the offset: 2 from the base along its normal
        let def = s.offset_definition().unwrap();
        let uv = Point2::new(0.5, 0.5);
        let p = def
            .base()
            .evaluate(&k, uv, 0, 0, EvaluateFlags::default())
            .unwrap()[0][0];
        let q = def.evaluate_definition(&k, uv).unwrap();
        assert!(((q - p).length() - 2.0).abs() < 1e-12);
    }

    #[test]
    fn a_read_sheet_is_certified_again_and_a_moved_one_is_refused() {
        let k = Kernel::new(&KernelOptions::default());
        let (s, bound) = sheet(&k);
        let (rec, net) = written(&k, &s);
        let read = definition_surface(&k, &rec, &net).unwrap().unwrap();
        assert_eq!(read.certified_bound(), bound);
        assert!(worst(&k, &read) <= bound);
        // one control point moved by 1e-3 is past the bound: refused, not kept
        let SurfaceKind::BSpline(net_nurb) = net.kind() else {
            panic!("a B-spline net");
        };
        let mut moved = surface_record(net_nurb).unwrap();
        moved.points[0][2] += 1e-3;
        let moved = Surface::from(surface_of(&moved).unwrap());
        let FaceDefinition::Offset(stored) = &rec else {
            panic!("an offset");
        };
        let bound = stored.bound;
        assert!(
            matches!(definition_surface(&k, &rec, &moved), Ok(Err(eps)) if eps > bound),
            "a moved net is not certified within the stored bound"
        );
        // the distance changed by 1e-3: refused too
        let mut shifted = rec.clone();
        if let FaceDefinition::Offset(o) = &mut shifted {
            o.distance += 1e-3;
        }
        assert!(
            matches!(definition_surface(&k, &shifted, &net), Ok(Err(eps)) if eps > bound),
            "a changed distance is not certified within the stored bound"
        );
    }

    /// A base with an interior knot at 1/3 and the sheet reversed in u (map `a = 1, b = -1`): the
    /// writer proves the bound from the reversed net and map it writes, and the reader proves the
    /// same, so the sheet goes round.
    #[test]
    fn a_reversed_sheet_on_a_base_knotted_at_a_third_goes_round() {
        use crate::nurbs::b_spline_surface::p1::SurfParamType;
        use crate::nurbs::srf_basic::Direction;
        use crate::nurbs::srf_tool::p1::insert_knot;
        let k = Kernel::new(&KernelOptions::default());
        let base = insert_knot(&parabola(), 1.0 / 3.0, 1, Direction::U).unwrap();
        let made = certified_offset(&k, &base, 2.0, 1e-6).unwrap();
        let base = Surface::from(BSplineSurface::from_nurb(base, false));
        let net = BSplineSurface::from_nurb(made.surface.clone(), false);
        let bound = sheet_bound(&k, &base, &net, 2.0).unwrap();
        let mut s = certified_sheet_surface(made.surface, base, 2.0, bound).unwrap();
        s.reverse(&k, SurfParamType::U).unwrap();
        let (rec, net) = written(&k, &s);
        let FaceDefinition::Offset(stored) = &rec else {
            panic!("an offset");
        };
        assert_eq!(stored.map.b[0], -1.0);
        let read = definition_surface(&k, &rec, &net).unwrap().unwrap();
        assert_eq!(read.certified_bound(), stored.bound);
        assert!(worst(&k, &read) <= stored.bound);
    }

    #[test]
    fn the_definition_follows_a_motion_and_a_uniform_scale() {
        let k = Kernel::new(&KernelOptions::default());
        let (mut s, bound) = sheet(&k);
        let c = core::f64::consts::FRAC_1_SQRT_2;
        let place = Axis2Placement::new(
            Point3::new(3.0, -4.0, 5.0),
            Vec3::new(c, c, 0.0),
            Vec3::new(-c, c, 0.0),
        );
        s.transform(&k, &place, Some(Vec3::new(2.0, 2.0, 2.0)))
            .unwrap();
        let def = s.offset_definition().unwrap();
        assert_eq!(def.distance(), 4.0);
        let b = s.certified_bound();
        assert!(b >= 2.0 * bound, "{b} vs {bound}");
        let e = worst(&k, &s);
        assert!(e <= b, "{e} past {b}");
    }

    #[test]
    fn a_non_uniform_scale_drops_the_definition() {
        let k = Kernel::new(&KernelOptions::default());
        let (mut s, _) = sheet(&k);
        s.transform(
            &k,
            &Axis2Placement::IDENTITY,
            Some(Vec3::new(1.0, 2.0, 1.0)),
        )
        .unwrap();
        assert!(s.offset_definition().is_none());
        assert_eq!(s.certified_bound(), 0.0);
    }

    /// #28777: before the certificate counted its rounding, a record stated the bound without it,
    /// below what is proved now. Such a record reads back with its definition, on the bound proved
    /// now, also with "Certify geometry" off and proved after; one ulp less is no bound that was
    /// ever stated for these numbers, and is refused as a net past its bound.
    #[test]
    fn a_bound_stated_before_its_rounding_counted_reads_back() {
        let k = Kernel::new(&KernelOptions::default());
        let (s, bound) = sheet(&k);
        let (mut rec, net) = written(&k, &s);
        let SurfaceKind::BSpline(g) = net.kind() else {
            panic!("a B-spline net");
        };
        let FaceDefinition::Offset(o) = &mut rec else {
            panic!("an offset");
        };
        let def = OffsetDefinition::from_record(&k, o).unwrap();
        let old = net_bound_with(
            &k,
            &def.base,
            g,
            &def.map,
            def.distance,
            offset_net_bound_unrounded,
        )
        .unwrap();
        assert!(0.0 < old && old < bound, "{old} vs {bound}");
        o.bound = old;
        let read = definition_surface(&k, &rec, &net)
            .unwrap()
            .unwrap_or_else(|proved| panic!("proved {proved} past {old}"));
        assert_eq!(read.certified_bound(), bound);
        assert_eq!(read.offset_definition().unwrap().distance, 2.0);
        let mut fast = Kernel::new(&KernelOptions::default());
        fast.certify_geometry = false;
        let read = definition_surface(&fast, &rec, &net).unwrap().unwrap();
        let mut unproved = read.offset_definition().unwrap().clone();
        assert!(unproved.is_uncertified() && unproved.bound() == old);
        assert!(!matches!(
            unproved.prove_in_place(&k, g).unwrap(),
            Proof::NotProved
        ));
        assert!(!unproved.is_uncertified() && unproved.bound() == bound);
        let FaceDefinition::Offset(o) = &mut rec else {
            panic!("an offset");
        };
        o.bound = old.next_down();
        assert_eq!(
            definition_surface(&k, &rec, &net).unwrap().unwrap_err(),
            bound
        );
    }

    /// #28777: offsets of a base whose weights are all 0.77, or are on its first patch alone, 1 km
    /// from the origin and fitted to 1e-8, with the bounds 0.69.0 stated: written by that release's
    /// kernel. It divided a base patch's one weight out before it took the bound, so the bound
    /// comes back bit for bit only on the divided numbers. Each record reads back with its
    /// definition, on the bound proved now.
    #[test]
    fn a_bound_0_69_0_stated_on_a_base_of_one_weight_reads_back() {
        struct Written {
            name: String,
            definition: FaceDefinition,
            net: NurbsSurfaceRecord,
        }

        impl<'de> ::serde::Deserialize<'de> for Written {
            fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
                const __FIELDS: &[&str] = &["name", "definition", "net"];
                let mut name = None;
                let mut definition = None;
                let mut net = None;
                for __entry in ::serde::de::fields(__content, "struct Written", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "name" => ::serde::de::set(&mut name, "name", __value)?,
                        "definition" => ::serde::de::set(&mut definition, "definition", __value)?,
                        "net" => ::serde::de::set(&mut net, "net", __value)?,
                        _ => {}
                    }
                }
                Ok(Written {
                    name: ::serde::de::required(name, "name")?,
                    definition: ::serde::de::required(definition, "definition")?,
                    net: ::serde::de::required(net, "net")?,
                })
            }

            fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
                Self::from_content(::serde::de::take_named(__entries, &["name", "definition", "net"]))
            }
        }
        let records: Vec<Written> = serde_json::from_str(include_str!("../included/data/issue_28777_constant_weight_offsets_0_69_0.json"))
        .unwrap();
        assert_eq!(records.len(), 2);
        let k = Kernel::new(&KernelOptions::default());
        for Written {
            name,
            definition,
            net,
        } in records
        {
            let net = Surface::from(surface_of(&net).unwrap());
            let (SurfaceKind::BSpline(g), FaceDefinition::Offset(o)) = (net.kind(), &definition)
            else {
                panic!("{name}: an offset's B-spline net");
            };
            let def = OffsetDefinition::from_record(&k, o).unwrap();
            let by = |bound| net_bound_with(&k, &def.base, g, &def.map, def.distance, bound);
            let old = by(offset_net_bound_unrounded).unwrap();
            assert_eq!(old.to_bits(), o.bound.to_bits(), "{name}: {old}");
            let proved = by(offset_net_bound).unwrap();
            assert!(o.bound < proved, "{name}: {proved} within {}", o.bound);
            let read = definition_surface(&k, &definition, &net)
                .unwrap()
                .unwrap_or_else(|e| panic!("{name}: proved {e} past {}", o.bound));
            assert_eq!(read.certified_bound(), proved, "{name}");
        }
    }

    #[test]
    fn an_offset_by_zero_is_refused_when_read() {
        let k = Kernel::new(&KernelOptions::default());
        let (s, _) = sheet(&k);
        let (mut rec, net) = written(&k, &s);
        if let FaceDefinition::Offset(o) = &mut rec {
            o.distance = 0.0;
        }
        assert!(definition_surface(&k, &rec, &net).is_err());
    }

    /// The sheet's net with every control point's weight set to `w` (`w = 1`: the same points, stored
    /// rational; else the homogeneous points scaled by `w`).
    fn weighted(k: &Kernel, s: &Surface, w: f64) -> (FaceDefinition, Surface) {
        let (rec, net) = written(k, s);
        let SurfaceKind::BSpline(net_nurb) = net.kind() else {
            panic!("a B-spline net");
        };
        let g = net_nurb.gw_nurb().unwrap();
        let rows: Vec<Vec<CPoint>> = g
            .cpts()
            .iter()
            .map(|r| {
                r.iter()
                    .map(|p| CPoint::new(w * p.x, w * p.y, w * p.z, w))
                    .collect()
            })
            .collect();
        let (du, dv) = g.degrees();
        let rational = Nurb::new(rows, du, dv, g.u_knots().to_vec(), g.v_knots().to_vec()).unwrap();
        assert!(rational.is_rational());
        (
            rec,
            Surface::from(BSplineSurface::from_nurb(rational, false)),
        )
    }

    /// #28775: a rational net is certified as one (the offset of a surface of revolution is
    /// built as its base's circles turned). A net stored with every weight 2 and its homogeneous
    /// points doubled is the same surface: its patches' points are the polynomial net's again
    /// (a uniform weight divides out exactly), so it is certified with the bound it was written
    /// with and reads back with its definition.
    #[test]
    fn a_net_with_a_uniform_weight_is_certified_as_the_surface_it_is() {
        let k = Kernel::new(&KernelOptions::default());
        let (s, bound) = sheet(&k);
        let (rec, net) = weighted(&k, &s, 2.0);
        let read = definition_surface(&k, &rec, &net)
            .unwrap()
            .unwrap_or_else(|proved| panic!("proved {proved} past {bound}"));
        assert_eq!(read.certified_bound(), bound);
        let definition = read.offset_definition().expect("the definition is kept");
        assert_eq!(definition.distance, 2.0);
    }

    /// A net stored with every weight exactly one is the polynomial net: it is certified, and
    /// reads back with the definition it was written with.
    #[test]
    fn a_net_with_every_weight_one_is_certified_as_the_polynomial_it_is() {
        let k = Kernel::new(&KernelOptions::default());
        let (s, bound) = sheet(&k);
        let (rec, unit) = weighted(&k, &s, 1.0);
        let read = definition_surface(&k, &rec, &unit)
            .unwrap()
            .unwrap_or_else(|proved| panic!("proved {proved} past {bound}"));
        assert_eq!(read.certified_bound(), bound);
        let definition = read.offset_definition().expect("the definition is kept");
        assert_eq!(definition.distance, 2.0);
    }

    /// #24991: a sheet moved by a rigid motion (here translated 10 000 along x) is proved again
    /// for its moved numbers. The move rounds every number, so the reader's proof of the moved
    /// numbers is not the unmoved one: here it comes out about 2e-12 above it, and the unmoved
    /// bound, kept as it was, is refused by the reader. A moved record stores the reader's proof
    /// of its moved numbers ([`offset_record_bound`]), as the kernel's writer does: a reader on a
    /// kernel of its own proves the same, bit for bit, and takes the face.
    #[test]
    fn a_moved_sheet_stores_its_readers_proof_of_the_moved_numbers() {
        let k = Kernel::new(&KernelOptions::default());
        let (s, bound) = sheet(&k);
        let mut moved = s.clone();
        let shift = Axis2Placement::new(
            Point3::new(10_000.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        moved.transform(&k, &shift, None).unwrap();
        let (rec, net) = written(&k, &moved);
        let FaceDefinition::Offset(stored) = &rec else {
            panic!("an offset");
        };
        let SurfaceKind::BSpline(nurb) = net.kind() else {
            panic!("a B-spline net");
        };
        let numbers = surface_record(nurb).unwrap();
        // the writer's bound is the one a record moved outside the kernel stores
        assert_eq!(
            offset_record_bound(&k, stored, &numbers).unwrap().to_bits(),
            stored.bound.to_bits()
        );
        // a reader on a kernel of its own (nothing remembered) proves it again, bit for bit
        let fresh = Kernel::new(&KernelOptions::default());
        assert_eq!(
            offset_record_bound(&fresh, stored, &numbers)
                .unwrap()
                .to_bits(),
            stored.bound.to_bits()
        );
        let read = definition_surface(&fresh, &rec, &net).unwrap().unwrap();
        assert_eq!(read.certified_bound(), stored.bound);
        // the moved numbers prove above the unmoved bound: kept as it was, it is refused
        assert!(stored.bound > bound, "{} vs {bound}", stored.bound);
        let mut kept = rec.clone();
        if let FaceDefinition::Offset(o) = &mut kept {
            o.bound = bound;
        }
        assert!(
            matches!(definition_surface(&fresh, &kept, &net), Ok(Err(eps)) if eps == stored.bound),
            "the unmoved bound is refused for the moved numbers"
        );
    }
}
