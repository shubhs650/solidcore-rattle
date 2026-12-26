// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `error` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::error::*;
pub use ::solidcore_ops3::error::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::error::blend::BlendFailure;
pub use solidcore::error::dome::{DomeRefusal, DomeShape};
use solidcore::surface::extend::ExtendRefusal;
use solidcore::SolidError;
use std::borrow::Cow;

pub use solidcore::error::{ErrorClass, FailureCode};
pub use solidcore::topology::brep::SolidTest;
pub use solidcore_failure::{Bound, FitMeasure};

/// The kernel-to-ops typing of the two primitive refusals ops names (#31048).
#[cfg(test)]
pub mod named_primitive_refusal_tests {

    use super::{status, Error};
    use solidcore::error::{primitive::PrimitiveFailure, Failure, Reason};

    fn typed(failure: PrimitiveFailure) -> Error {
        status(
            Failure::new(
                "primitive::primitive_creation::p3",
                Reason::Primitive(failure),
            )
            .into_error(),
        )
    }

    #[test]
    fn a_turn_square_to_its_profile_is_refused_by_name_not_as_a_bare_status() {
        let e = typed(PrimitiveFailure::AxisNormalToProfile);
        assert_eq!(e, Error::AxisNormalToProfile);
        assert!(!e.is_generic_kernel_failure());
        assert!(
            e.to_string().contains("square to the profile's plane"),
            "{e}"
        );
    }

    #[test]
    fn a_loft_between_sections_with_different_loop_counts_says_how_many() {
        let e = typed(PrimitiveFailure::SectionLayersDiffer { first: 2, this: 1 });
        assert_eq!(e, Error::SectionLayersDiffer { first: 2, this: 1 });
        assert!(!e.is_generic_kernel_failure());
        assert!(
            e.to_string().contains("2 in the first, 1 in this one"),
            "{e}"
        );
    }

    #[test]
    fn the_other_primitive_refusals_keep_their_status() {
        assert!(typed(PrimitiveFailure::AxisInsideFace).is_axis_inside_face());
        assert!(typed(PrimitiveFailure::SectionLoopNoInterval).is_generic_kernel_failure());
    }
}

/// The kernel-to-ops typing of `compute_point_parameters`' ambiguous point solve: the typed
/// refusal carries its count and keeps its status; the `union_all` retry in SolidCraft fires on
/// it and on nothing else.
#[cfg(test)]
pub mod not_one_foot_tests {

    use super::{status, Error};
    use solidcore::error::{intersect::IntersectFailure, Failure, Reason};

    #[test]
    fn the_kernel_refusal_becomes_the_typed_error() {
        let e = Failure::new(
            "intersect::compute_point_parameters",
            Reason::Intersect(IntersectFailure::NotOneFoot { found: 2 }),
        )
        .into_error();
        let typed = status(e);
        assert_eq!(typed, Error::NotOneFoot { found: 2 });
        assert_eq!(
            typed.to_string(),
            "a classification found 2 nearest points on the face's surface, where one is needed"
        );
    }

    #[test]
    fn result_bounds_no_material_becomes_the_typed_error() {
        let e = Failure::new(
            "boolean::api_brep::boolean",
            Reason::Boolean(solidcore::error::boolean::BooleanFailure::ResultBoundsNoMaterial),
        )
        .into_error();
        let typed = status(e);
        assert_eq!(typed, Error::ResultBoundsNoMaterial);
        assert!(!typed.is_generic_kernel_failure());
        assert_eq!(
            typed.to_string(),
            solidcore::error::boolean::BooleanFailure::RESULT_BOUNDS_NO_MATERIAL
        );
    }
}

/// tangency-labs/solidcraft#31451: which lengths read alike once written to six decimals.
#[cfg(test)]
pub mod length_tests {

    use super::reads_alike;

    #[test]
    fn lengths_read_alike_to_six_decimals() {
        for alike in [(5.0, 5.0), (4.999_999_9, 5.0), (3_999.999_999_9, 4_000.0)] {
            assert!(reads_alike(alike.0, alike.1), "{alike:?}");
        }
        for apart in [(4.999_999, 5.0), (4.999, 5.0), (3_999.999, 4_000.0)] {
            assert!(!reads_alike(apart.0, apart.1), "{apart:?}");
        }
    }
}

/// solidcraft#27213: a shell's no-room refusal reads its lengths to six decimals, once, and
/// says which of its three answers the search gave; its name stays `NoRoom`.
#[cfg(test)]
pub mod wall_room_tests {

    use super::Error;

    #[test]
    fn a_wall_with_no_room_reads_its_sizes() {
        let e = |deepest, unproved| Error::WallLeavesNoRoom {
            wall: 12.5 - 4e-5,
            needs: 12.5 + 1e-5,
            deepest,
            unproved,
        };
        let head = "the room test could not certify a cavity: a wall of 12.49996 needs a point more than 12.50001 in from the faces it is offset from";
        assert_eq!(
            e(Some(12.5), false).to_string(),
            format!("{head}; the deepest point the search found is 12.5 in")
        );
        assert_eq!(
            e(Some(12.50002), true).to_string(),
            format!("{head}; a point 12.50002 in was found, but its distance was not proved")
        );
        assert_eq!(
            e(None, false).to_string(),
            format!("{head}; the search reached no point inside")
        );
        assert_eq!(e(None, false).name(), Error::NoRoom.name());
        assert_eq!(
            Error::WallLeavesNoRoom {
                wall: 2500.0,
                needs: 2500.00005,
                deepest: Some(0.0),
                unproved: false
            }
            .to_string(),
            "the room test could not certify a cavity: a wall of 2500 needs a point more than 2500.00005 in from the faces it is offset from; the deepest point the search found is 0 in"
        );
    }
}

#[cfg(test)]
pub mod datum_tests {

    use super::{status, Error};
    use crate::datum::DatumRefusal;
    use solidcore::error::datum::DatumFailure;
    use solidcore::error::{Failure, Reason};

    #[test]
    fn a_datum_refusal_arrives_typed() {
        let e = Failure::new(
            "geom::datum::test",
            Reason::Datum(DatumFailure::ParallelPlanes),
        )
        .into_error();
        assert_eq!(status(e), Error::Datum(DatumRefusal::ParallelPlanes));
    }

    #[test]
    fn a_development_refusal_arrives_typed() {
        use solidcore::develop::DevelopFailure;
        let e = Failure::new(
            "develop::test",
            Reason::Develop(DevelopFailure::NotExactClass),
        )
        .into_error();
        assert_eq!(
            status(e),
            Error::Develop(crate::develop::DevelopRefusal {
                face: None,
                why: DevelopFailure::NotExactClass,
            })
        );
    }
}

/// [`is_no_answer`] and [`Error::is_generic_kernel_failure`] name variants, never a status
/// number (RFC 0024 §7.2, §7.3 step A). [`Error::is_axis_inside_face`] stands in for one
/// status number, 1025, until the status leaves the error (§7.4).
#[cfg(test)]
pub mod no_answer_tests {

#[allow(unused_imports)]
use ::solidcore::methods::*;

    use super::{is_no_answer, status, Error};
    use solidcore::blend::round_room::RoundRefusal;
    use solidcore::error::blend::{BlendFailure, BlendRefusal, FitKind, FitSize, NoRoomReason};
    use solidcore::error::{
        boolean::BooleanFailure, curve::CurveFailure, datum::DatumFailure,
        defeature::DefeatureFailure, fill::FillFailure, geom::GeomFailure, heal::HealFailure,
        intersect::IntersectFailure, mass::MassFailure, nurbs::NurbsFailure, offset::OffsetFailure,
        primitive::PrimitiveFailure, query::QueryFailure, surface::SurfaceFailure,
        sweep::SweepFailure, teeth::TeethFailure, threads::ThreadFailure,
        topology::TopologyFailure, Failure, Reason, SM_ERR, SM_ERR_INVALID_INPUT,
    };
    use solidcore::surface::extend::ExtendRefusal;
    use solidcore::topology::{EdgeId, FaceId, RegionId};
    use solidcore::{EntityRef, SolidError};

    const OP: &str = "op";

    /// The rule `session::answer` applied before [`is_no_answer`]: an error that stands for a
    /// status ([`SolidError::is_status_answer`]) with no certificate past its budget in its
    /// cause chain.
    fn by_status(e: &SolidError) -> bool {
        e.is_status_answer()
            && !std::iter::successors(Some(e), |e| e.cause()).any(SolidError::is_not_certified)
    }

    /// One error of every [`SolidError`] variant.
    fn one_per_variant() -> Vec<SolidError> {
        let (edge, face) = (EdgeId::from_index(3), FaceId::from_index(4));
        vec![
            SolidError::invalid_input(OP, "x"),
            SolidError::NotFound {
                operation: OP,
                entity: EntityRef::Face(face),
            },
            SolidError::Degenerate {
                operation: OP,
                entity: None,
            },
            SolidError::NotConverged {
                operation: OP,
                iterations: 9,
            },
            SolidError::UnsureRegion {
                operation: OP,
                region: RegionId::from_index(1),
            },
            SolidError::Unsupported {
                operation: OP,
                reason: "x",
            },
            SolidError::FaceTrimsUnavailable {
                operation: OP,
                entity: EntityRef::Face(face),
            },
            SolidError::Upstream {
                operation: OP,
                code: SM_ERR,
                entity: None,
            },
            SolidError::port_invariant(OP, "owner"),
            SolidError::PreparationRequired { operation: OP },
            SolidError::cancelled(OP),
            SolidError::OutOfFuel {
                operation: OP,
                spent: 11,
                limit: 10,
            },
            SolidError::FilletRefused {
                operation: OP,
                code: SM_ERR,
                entity: Some(EntityRef::Edge(edge)),
                reason: Some(NoRoomReason::RailLeavesFace),
                fit: FitSize {
                    size: 3.0,
                    edge: Some(edge),
                    kind: FitKind::Radius,
                },
            },
            Failure::new(OP, Reason::Failed("x")).into_error(),
            BlendRefusal::RoundTooSmall {
                edge,
                turn: 0.1,
                tolerance: 1e-6,
                smallest_radius: 1e-5,
            }
            .error(OP, SM_ERR_INVALID_INPUT),
            SolidError::RoundRefused {
                operation: OP,
                code: SM_ERR,
                refusal: RoundRefusal::LawRadiusUnusable {
                    at: 2.0,
                    radius: f64::INFINITY,
                },
            },
            SolidError::ExtendRefused {
                operation: OP,
                refusal: ExtendRefusal::WeightVanishes,
                distance: Some(1.0),
            },
            SolidError::DefinitionNotCertified {
                operation: OP,
                face: EntityRef::Face(face),
                eps: 1e-9,
            },
            SolidError::unported("X::y", "geom.x"),
            SolidError::MeshTopology {
                open: 1,
                nonmanifold: 0,
                inconsistent: 0,
                start: [0.0; 3],
                end: [1.0, 0.0, 0.0],
            },
        ]
    }

    /// One typed failure of every failure area ([`Reason`]), and the certificate past its
    /// budget.
    fn one_per_area() -> Vec<SolidError> {
        let typed = |reason: Reason| Failure::new(OP, reason).into_error();
        vec![
            typed(Reason::Failed("x")),
            typed(Reason::Offset(OffsetFailure::LaminaEdgeOtherSide)),
            typed(Reason::Nurbs(NurbsFailure::Knots)),
            typed(Reason::Boolean(BooleanFailure::CoincidenceUnresolved)),
            typed(Reason::Defeature(DefeatureFailure::LoopNotPlanar)),
            typed(Reason::Intersect(IntersectFailure::NotOneFoot { found: 2 })),
            typed(Reason::Primitive(PrimitiveFailure::AxisInsideFace)),
            typed(Reason::Sweep(SweepFailure::BaseCurveEndsCoincide)),
            typed(Reason::Mass(MassFailure::MeshVolumeSignUncertain)),
            typed(Reason::Heal(HealFailure::ChangesStillTracked)),
            typed(Reason::Geom(GeomFailure::BoxNotSetUp)),
            typed(Reason::Curve(CurveFailure::AuxiliaryVectorZero)),
            typed(Reason::Datum(DatumFailure::ParallelPlanes)),
            typed(Reason::Develop(
                solidcore::develop::DevelopFailure::NotExactClass,
            )),
            typed(Reason::Query(QueryFailure::BoundOverflows)),
            typed(Reason::Topology(TopologyFailure::AllocationFailed)),
            typed(Reason::Surface(SurfaceFailure::AngleNotMeasured)),
            typed(Reason::Blend(BlendFailure::BevelVertexNotFilleted)),
            typed(Reason::Blend(BlendFailure::NotCertified {
                halvings: 4,
                stations: 64,
            })),
            typed(Reason::Fill(FillFailure::NoTouchingLine)),
            typed(Reason::Teeth(TeethFailure::OutOfRange {
                what: "x",
                value: 0.0,
                above: 0.0,
                up_to: 1.0,
            })),
            typed(Reason::Threads(ThreadFailure::NotFinite { what: "x" })),
            typed(Reason::FootPastDomainEnd {
                support: 0,
                s: [0.0, 1.0],
                uv: [[0.0, 2.0], [0.0, 1.0]],
                domain: [[0.0, 1.0], [0.0, 1.0]],
            }),
            typed(Reason::EdgeOffItsFaces {
                gap: 1e-3,
                bound: 1e-4,
                tolerance: 1e-5,
            }),
            // an invalid input built as a typed failure carries a status, unlike
            // `SolidError::InvalidInput`
            Failure::new(OP, Reason::Failed("x"))
                .with_status(SM_ERR_INVALID_INPUT)
                .into_error(),
        ]
    }

    /// Each error of [`one_per_variant`] and [`one_per_area`] as the cause of a typed stage
    /// failure, one and two stages down: what the chain holds decides, not the outer error.
    fn chained(errors: &[SolidError]) -> Vec<SolidError> {
        let stage = |cause: SolidError| {
            Failure::new("stage", Reason::Failed("the stage failed"))
                .caused_by(cause)
                .into_error()
        };
        errors
            .iter()
            .flat_map(|e| [stage(e.clone()), stage(stage(e.clone()))])
            .collect()
    }

    #[test]
    fn no_answer_names_the_variants_and_answers_as_the_status_rule() {
        let mut errors = one_per_variant();
        errors.extend(one_per_area());
        errors.extend(chained(&errors.clone()));
        let (mut answers, mut not) = (0, 0);
        for e in &errors {
            assert_eq!(is_no_answer(e), by_status(e), "{e:?}");
            if is_no_answer(e) {
                answers += 1;
            } else {
                not += 1;
            }
        }
        // both sides are reached, so the equality is not a vacuous one
        assert!(answers > 0 && not > 0, "{answers} no-answers, {not} others");
    }

    #[test]
    fn a_stop_an_unported_call_or_a_spent_certificate_is_not_a_missing_answer() {
        let stage = |cause: SolidError| {
            Failure::new("stage", Reason::Failed("the stage failed"))
                .caused_by(cause)
                .into_error()
        };
        assert!(is_no_answer(&stage(SolidError::invalid_input(OP, "x"))));
        for cause in [
            SolidError::cancelled(OP),
            SolidError::OutOfFuel {
                operation: OP,
                spent: 2,
                limit: 1,
            },
            SolidError::unported("X::y", "geom.x"),
            SolidError::port_invariant(OP, "owner"),
            SolidError::blend(
                OP,
                BlendFailure::NotCertified {
                    halvings: 4,
                    stations: 64,
                },
            ),
        ] {
            assert!(!is_no_answer(&stage(cause.clone())), "{cause:?}");
        }
        // a spent certificate in the middle of the chain counts, not only at its root
        let mid = Failure::new(
            OP,
            Reason::Blend(BlendFailure::NotCertified {
                halvings: 4,
                stations: 64,
            }),
        )
        .caused_by(SolidError::invalid_input(OP, "x"))
        .into_error();
        assert!(!is_no_answer(&stage(mid.clone())), "{mid:?}");
        assert_eq!(is_no_answer(&stage(mid.clone())), by_status(&stage(mid)));
    }

    #[test]
    #[allow(deprecated)] // the predicate is tested on the variant it stands in for
    fn a_generic_kernel_failure_is_the_status_variant_and_nothing_else() {
        assert!(Error::Status(SM_ERR).is_generic_kernel_failure());
        assert!(Error::Status(SM_ERR_INVALID_INPUT).is_generic_kernel_failure());
        for e in [
            Error::Argument,
            Error::NoRoom,
            Error::Empty,
            Error::Cancelled,
            Error::Refused {
                operation: OP,
                reason: "x",
            },
        ] {
            assert!(!e.is_generic_kernel_failure(), "{e:?}");
        }
        // a status not typed yet passes through ops as one; input the kernel refuses does not
        let upstream = SolidError::Upstream {
            operation: OP,
            code: SM_ERR,
            entity: None,
        };
        assert!(status(upstream).is_generic_kernel_failure());
        assert!(!status(SolidError::invalid_input(OP, "x")).is_generic_kernel_failure());
    }

    /// The kernel's face building stopped at an edge (`NoSectorForNewEdgeuse`) is named, and is
    /// still a generic kernel failure standing for `SM_ERR`, as the bare status it replaced; a
    /// bare status stands for its own number, and a named refusal for none.
    #[test]
    #[allow(deprecated)] // the status variant's number is read through the new accessor
    fn no_sector_for_a_new_edge_use_is_named_and_stands_for_sm_err() {
        let kernel = Failure::new(
            "topology::brep::p6",
            Reason::Topology(TopologyFailure::NoSectorForNewEdgeuse),
        )
        .into_error();
        let named = status(kernel);
        assert_eq!(named, Error::NoSectorForNewEdgeuse);
        assert!(named.is_generic_kernel_failure());
        assert_eq!(named.generic_status(), Some(SM_ERR));
        assert_eq!(
            Error::Status(SM_ERR_INVALID_INPUT).generic_status(),
            Some(SM_ERR_INVALID_INPUT)
        );
        assert_eq!(Error::NoRoom.generic_status(), None);
    }

    /// The kernel's cause for a profile across its axis, and an upstream status 1025, are the
    /// axis cause, on the ops error and on the kernel error alike; no other status or variant is,
    /// a neighbouring status or a blend failure that carries 1025 included. The error stays what
    /// it was: a generic kernel failure whose message names the status.
    #[test]
    #[allow(deprecated)] // the predicate is tested on the variant it stands in for
    fn a_profile_across_its_axis_is_the_axis_cause_and_nothing_else() {
        use super::is_axis_inside_face;
        use solidcore::error::{
            ErrorKind, SM_ERR_AXIS_INSIDE_FACE, SM_ERR_LICENSE_EXPIRED, SM_ERR_NOT_CONVERGING,
        };
        let primitive = |f| Failure::new(OP, Reason::Primitive(f)).into_error();
        let upstream = |code| SolidError::Upstream {
            operation: OP,
            code,
            entity: None,
        };
        let axis = status(primitive(PrimitiveFailure::AxisInsideFace));
        assert!(axis.is_axis_inside_face(), "{axis:?}");
        assert!(axis.is_generic_kernel_failure(), "{axis:?}");
        assert_eq!(axis, Error::Status(SM_ERR_AXIS_INSIDE_FACE));
        assert_eq!(axis.to_string(), "solidcore failed (status 1025)");
        for e in [
            primitive(PrimitiveFailure::AxisInsideFace),
            upstream(SM_ERR_AXIS_INSIDE_FACE),
        ] {
            assert!(is_axis_inside_face(&e), "{e:?}");
            assert!(status(e).is_axis_inside_face());
        }
        let helix = PrimitiveFailure::HelixDeviates {
            deviation: 0.5,
            tolerance: 0.25,
        };
        for e in [
            primitive(helix),
            primitive(PrimitiveFailure::AxisNormalToProfile),
            SolidError::sm_err(OP),
            upstream(SM_ERR_LICENSE_EXPIRED),
            upstream(-1),
            SolidError::invalid_input(OP, "x"),
        ] {
            assert!(!is_axis_inside_face(&e), "{e:?}");
            assert!(!status(e).is_axis_inside_face());
        }
        let others = [
            Error::Status(SM_ERR_NOT_CONVERGING),
            Error::Status(SM_ERR_INVALID_INPUT),
            Error::Status(SM_ERR_LICENSE_EXPIRED),
            Error::Status(-1),
            Error::BlendFailed {
                class: ErrorKind::Failed,
                status: SM_ERR_AXIS_INSIDE_FACE,
                phrase: "x".into(),
            },
            Error::Argument,
            Error::Refused {
                operation: OP,
                reason: "x",
            },
        ];
        for e in others {
            assert!(!e.is_axis_inside_face(), "{e:?}");
        }
    }

    /// [`passed_status`] gives the statuses SolidCraft's `smlib::core::blend::status` passes on
    /// (its test `a_boolean_failure_from_another_operation_keeps_its_status` pins the same
    /// values, from the kernel's status tables), and nothing for what that mapping types itself.
    #[test]
    fn passed_status_is_the_status_the_consumer_passes_on() {
        use super::passed_status;
        use solidcore::error::nurbs::BSplineFailure;
        use solidcore::error::SM_ERR_AXIS_INSIDE_FACE;
        let upstream = SolidError::Upstream {
            operation: OP,
            code: SM_ERR_AXIS_INSIDE_FACE,
            entity: None,
        };
        assert_eq!(passed_status(&upstream), Some(1025));
        let boolean = |cause: Option<SolidError>| {
            let f = Failure::new(
                "boolean::merge::p3",
                Reason::Failed("a Boolean of the tree failed"),
            );
            match cause {
                Some(c) => f.caused_by(c),
                None => f,
            }
            .into_error()
        };
        assert_eq!(passed_status(&boolean(None)), Some(1001));
        let inner = SolidError::sm_err("test::inner");
        assert_eq!(passed_status(&boolean(Some(inner))), Some(1001));
        let unported = SolidError::unported("test::callee", "test.unit");
        assert_eq!(passed_status(&boolean(Some(unported))), None);
        let cancelled = SolidError::cancelled("test::callee");
        assert_eq!(passed_status(&boolean(Some(cancelled))), None);
        let intersect = |f| Failure::new("intersect::point_class", f).into_error();
        let failed = IntersectFailure::Failed("no point");
        assert_eq!(passed_status(&intersect(failed)), Some(1001));
        let missing = IntersectFailure::Missing("the face's surface");
        assert_eq!(passed_status(&intersect(missing)), Some(1006));
        let primitive = |f| Failure::new("primitive::primitive_creation::p3", f).into_error();
        let axis = PrimitiveFailure::AxisInsideFace;
        assert_eq!(passed_status(&primitive(axis)), Some(1025));
        let helix = PrimitiveFailure::HelixDeviates {
            deviation: 0.5,
            tolerance: 0.25,
        };
        assert_eq!(passed_status(&primitive(helix)), Some(1021));
        let mass = Failure::new("mass::integrator", Reason::Mass(MassFailure::StepControl));
        assert_eq!(passed_status(&mass.into_error()), Some(1001));
        let heal = Failure::new(
            "heal::stitch::p1",
            Reason::Heal(HealFailure::NotYetHealable),
        );
        assert_eq!(passed_status(&heal.into_error()), Some(1040));
        let geom = |f| Failure::new("geom::matrix", Reason::Geom(f)).into_error();
        assert_eq!(passed_status(&geom(GeomFailure::CoincidentPoints)), Some(0));
        let small = GeomFailure::ToleranceTooSmall { tolerance: 0.0 };
        assert_eq!(passed_status(&geom(small)), Some(1007));
        // one failure of each other family the consumer's tests pin (crates/smlib/src/core/blend.rs)
        let op = "nurbs::b_spline_surface::p2::BSplineSurface::split_at";
        let b_spline = Failure::new(op, NurbsFailure::BSpline(BSplineFailure::ZeroAxis));
        assert_eq!(passed_status(&b_spline.into_error()), Some(1007));
        let sweep = |w| Failure::new("sweep::topology_sweep", w).into_error();
        assert_eq!(passed_status(&sweep(SweepFailure::NullTarget)), Some(1006));
        let curve =
            |c| Failure::new("curve::curve::p2::Curve::create_by_split_curve", c).into_error();
        let missing = CurveFailure::Missing("the curve's cache");
        assert_eq!(passed_status(&curve(missing)), Some(1006));
        let query = QueryFailure::InvalidValue("a vector of zero length has no direction");
        let query = Failure::new("query::edge", query).into_error();
        assert_eq!(passed_status(&query), Some(1007));
        let topology = TopologyFailure::Inconsistent("two outer loops");
        let topology = Failure::new("topology::edge", topology).into_error();
        assert_eq!(passed_status(&topology), Some(1005));
        let surface = SurfaceFailure::OutsideDomain("the point is outside the sweep");
        let surface =
            Failure::new("surface::surface::p2::Surface::step_inversion", surface).into_error();
        assert_eq!(passed_status(&surface), Some(1020));
        let offset = |o| Failure::new("offset::offset_executive::crossing_loops", o).into_error();
        assert_eq!(
            passed_status(&offset(OffsetFailure::Inconsistent("x"))),
            Some(1005)
        );
        // the refusals of those families that replaced no status
        let cap = SweepFailure::RailPastStationCap {
            asked: 1e-6,
            reached: 1e-3,
            wires: 64,
        };
        assert_eq!(passed_status(&sweep(cap)), None);
        let floor = CurveFailure::LengthBelowFloor {
            asked: 1e-12,
            floor: 1e-10,
            pieces: 8,
        };
        assert_eq!(passed_status(&curve(floor)), None);
        let folds = OffsetFailure::Folds {
            face: FaceId::from_index(1),
            distance: 2.0,
            largest: 1.0,
            at: None,
        };
        assert_eq!(passed_status(&offset(folds)), None);
        // what the consumer types itself: a stage of another family that only failed, input the
        // kernel refuses, a refusal of what is not supported or ported, a blend failure, a stop
        let offset = Failure::new(
            "offset::offset_executive::p2",
            Reason::Failed("the offset could not be built"),
        );
        for e in [
            offset.into_error(),
            SolidError::invalid_input(OP, "x"),
            SolidError::Unsupported {
                operation: OP,
                reason: "x",
            },
            SolidError::unported("X::y", "geom.x"),
            SolidError::blend(OP, BlendFailure::BevelVertexNotFilleted),
            SolidError::cancelled(OP),
        ] {
            assert_eq!(passed_status(&e), None, "{e:?}");
        }
    }
}

/// [`Error::remedy`]: every variant's remedy, as its doc comment says what a caller can do about
/// it (RFC 0024 §13).
#[cfg(test)]
pub mod remedy_tests {

    use super::*;
    use solidcore::error::ErrorKind;

    /// #8509: failure to certify is not a proof of a geometric wall limit.
    #[test]
    fn an_uncertified_offset_does_not_claim_a_largest_wall() {
        for (why, cause) in [
            (
                OffsetRefusal::NotCertified { distance: -0.5 },
                "its offset by -0.5 is neither proved regular nor proved to fold",
            ),
            (
                OffsetRefusal::LoopGapUncertified,
                "a bridge across a gap in its offset's loops is not certified within tolerance",
            ),
        ] {
            assert_eq!(
                why.to_string(),
                format!("{cause}; no largest wall is certified")
            );
        }
    }

    /// A resize to `size`, which meets the refusing check itself.
    fn closed(size: f64, measure: FitMeasure, bound: Bound, edge: Option<usize>) -> Remedy {
        Remedy::Resize {
            fit: Some(Fit::closed(size, measure, bound, edge)),
        }
    }

    /// A resize to short of `size`: the refusing check passes only short of it.
    fn open(size: f64, measure: FitMeasure, bound: Bound) -> Remedy {
        Remedy::Resize {
            fit: Some(Fit::open(size, measure, bound, None)),
        }
    }

    const UNSUPPORTED: Option<Remedy> = Some(Remedy::Unsupported);
    const REPORT: Option<Remedy> = Some(Remedy::Report);
    const SOME_SIZE: Option<Remedy> = Some(Remedy::Resize { fit: None });

    fn offset(why: OffsetRefusal) -> Error {
        Error::OffsetRefused { face: Some(4), why }
    }

    /// One row per variant, in the order of the enum, and a row for each part of a payload that
    /// decides the remedy (a size named or not, a dome's, an offset's or a turn's reason).
    #[allow(deprecated)] // the status variant has a remedy too: none
    fn rows() -> Vec<(Error, Option<Remedy>)> {
        use FitMeasure::{Distance, Radius, Setback, Wall};
        let p = [1.0, 2.0, 3.0];
        vec![
            (Error::Status(INVALID_INPUT), None),
            (
                Error::Refused {
                    operation: "op",
                    reason: "why",
                },
                None,
            ),
            (Error::Argument, None),
            (Error::Mesh("why".into()), None),
            (Error::Empty, None),
            // an intersection was missed: the kernel's fault
            (Error::EmptyRefuted { at: p }, REPORT),
            // an intersection was missed: the kernel's fault
            (Error::UnionLostMaterial { at: p }, REPORT),
            (Error::NotSolid, None),
            (Error::NotSolidBecause(SolidTest::NotManifold), None),
            // a blend's "larger than its faces allow" and a bead's "no leg builds" alike
            (Error::NoRoom, None),
            (
                Error::WallLeavesNoRoom {
                    wall: 2.0,
                    needs: 3.0,
                    deepest: Some(1.0),
                    unproved: false,
                },
                SOME_SIZE,
            ),
            (Error::WallsTouch, UNSUPPORTED),
            (
                Error::TooLarge {
                    size: 1.5,
                    kind: FitKind::Distance,
                    at: Some(p),
                    face: None,
                    why: None,
                    builds: true,
                    below: None,
                },
                Some(closed(1.5, Distance, Bound::AtMost, None)),
            ),
            (
                Error::TooLarge {
                    size: 1.5,
                    kind: FitKind::Chord,
                    at: None,
                    face: None,
                    why: Some(RoomReason::BallDoesNotFit),
                    builds: false,
                    below: None,
                },
                Some(closed(1.5, FitMeasure::Chord, Bound::AtMost, None)),
            ),
            // 0: the estimate was built and refused, so no size is named
            (
                Error::TooLarge {
                    size: 0.0,
                    kind: FitKind::Radius,
                    at: None,
                    face: None,
                    why: None,
                    builds: false,
                    below: None,
                },
                SOME_SIZE,
            ),
            (
                Error::BlendNotCertified {
                    halvings: 3,
                    stations: 40,
                },
                None,
            ),
            (
                Error::WallFolds {
                    largest: Some(0.5),
                    at: Some(p),
                },
                SOME_SIZE,
            ),
            (
                Error::WallFolds {
                    largest: None,
                    at: None,
                },
                SOME_SIZE,
            ),
            (Error::Unsupported("what"), UNSUPPORTED),
            (
                Error::CornerUnsupported {
                    why: None,
                    at: None,
                },
                UNSUPPORTED,
            ),
            (
                Error::FaceClosesToPoint {
                    at: Some(p),
                    walls_gap: None,
                },
                None,
            ),
            (
                Error::FaceClosesToPoint {
                    at: Some(p),
                    walls_gap: Some(0.15),
                },
                None,
            ),
            (Error::Dome(DomeRefusal::ReverseNotSupported), UNSUPPORTED),
            (Error::Dome(DomeRefusal::NotStar), None),
            (
                Error::TurnRefused {
                    room: false,
                    why: "why".into(),
                    at: None,
                    side_edge: None,
                    least_radius: None,
                },
                UNSUPPORTED,
            ),
            (
                Error::TurnRefused {
                    room: true,
                    why: "why".into(),
                    at: None,
                    side_edge: Some(7),
                    least_radius: Some(2.0),
                },
                None,
            ),
            (Error::CornerRefused { corner: 1 }, UNSUPPORTED),
            (
                Error::RoundsCross {
                    at: vec![p],
                    fit: Some(0.75),
                },
                Some(closed(0.75, Radius, Bound::AtMost, None)),
            ),
            (
                Error::RoundsCross {
                    at: vec![p],
                    fit: None,
                },
                SOME_SIZE,
            ),
            (
                Error::TaperEndUnsupported {
                    vertex: 2,
                    lean: Some(0.1),
                },
                UNSUPPORTED,
            ),
            (Error::FacesCloseAtBothEnds, None),
            (
                Error::RoomRunsOut {
                    at: 0.5,
                    largest: 1.25,
                },
                Some(closed(1.25, Radius, Bound::AtMost, None)),
            ),
            // a size that is not finite and positive: no size builds
            (
                Error::RoomRunsOut {
                    at: 0.5,
                    largest: f64::NAN,
                },
                None,
            ),
            (Error::NoEffect, None),
            (Error::CurveDoesNotCut, None),
            (Error::NotExact, None),
            (Error::ToolStopsShort, None),
            (
                Error::BlendsNotFollowed {
                    exact: true,
                    why: "why".into(),
                },
                UNSUPPORTED,
            ),
            (
                Error::BlendsNotFollowed {
                    exact: false,
                    why: "why".into(),
                },
                None,
            ),
            (Error::DraftCutsThrough { at: p, depth: 0.2 }, SOME_SIZE),
            (
                Error::Profile(solidcore::prism::profile::ProfileRefusal::FreeForm),
                None,
            ),
            (
                Error::Declined {
                    kind: "Declined",
                    words: "why".into(),
                },
                None,
            ),
            (Error::Degenerate, None),
            (Error::UnsureRegion { region: 3 }, None),
            (
                Error::DraftCornerRefused {
                    why: crate::sweep::CornerRefusal::WallCloses,
                    at: Some(p),
                },
                SOME_SIZE,
            ),
            (
                Error::DraftCornerRefused {
                    why: crate::sweep::CornerRefusal::Apart,
                    at: None,
                },
                UNSUPPORTED,
            ),
            (
                Error::DraftCornerRefused {
                    why: crate::sweep::CornerRefusal::NotExact,
                    at: None,
                },
                UNSUPPORTED,
            ),
            (
                Error::PathUndecided {
                    piece: 1,
                    check: crate::sweep::PathCheck::Gap,
                },
                None,
            ),
            (Error::PathGap { join: 0 }, None),
            (
                Error::SectionPastCorner {
                    piece: 1,
                    reach: 3.0,
                    radius: 2.0,
                },
                SOME_SIZE,
            ),
            (Error::BoundaryGap { join: 0, gap: 0.1 }, None),
            (
                Error::NoCrossing {
                    u: 0,
                    v: 1,
                    count: 2,
                },
                None,
            ),
            (
                Error::NetworkGap {
                    u: 0,
                    v: 1,
                    gap: 0.1,
                },
                None,
            ),
            (
                Error::Boundary(
                    solidcore::nurbs::network::NetworkSurfaceRefusal::TooManyPieces {
                        curve: curve(),
                    },
                ),
                None,
            ),
            (
                Error::BoundarySource {
                    curve: curve(),
                    problem: solidcore::nurbs::network::sources::SourceRefusal::Apart,
                },
                None,
            ),
            (Error::PastTolerance { bound: 0.1 }, None),
            (
                Error::TooFar {
                    largest: Some(4.0),
                    why: ExtendRefusal::PastPole,
                },
                Some(closed(4.0, Distance, Bound::AtMost, None)),
            ),
            (
                Error::TooFar {
                    largest: None,
                    why: ExtendRefusal::Folds,
                },
                SOME_SIZE,
            ),
            (
                Error::TooFar {
                    largest: Some(0.0),
                    why: ExtendRefusal::OverATurn,
                },
                None,
            ),
            (
                Error::RoundTooSmall {
                    edge: 3,
                    turn: 0.01,
                    tolerance: 1e-6,
                    smallest: -1.0,
                },
                None,
            ),
            (
                Error::OffsetPastTolerance {
                    tolerance: 0.01,
                    worst: 0.02,
                },
                None,
            ),
            (
                Error::RailPastTolerance {
                    asked: 0.01,
                    reached: 0.02,
                    wires: 64,
                },
                None,
            ),
            (Error::Exception, None),
            (
                Error::Invariant {
                    class: ErrorKind::PortInvariant,
                    defect: true,
                    operation: "op",
                    reason: "why",
                },
                REPORT,
            ),
            (
                Error::Invariant {
                    class: ErrorKind::Failed,
                    defect: true,
                    operation: "op",
                    reason: "why",
                },
                REPORT,
            ),
            (
                Error::ContactUndecided {
                    other: 0,
                    lower: 0.1,
                    upper: 0.2,
                },
                None,
            ),
            (Error::Cancelled, None),
            (
                Error::OutOfFuel {
                    op: "fillet",
                    spent: 10,
                    limit: 10,
                },
                Some(Remedy::MoreFuel),
            ),
            (Error::DefinitionNotCertified { face: 2, eps: 1e-6 }, None),
            (Error::Reentered, None),
            (Error::ChangedMeanwhile, None),
            (Error::NotOneFoot { found: 2 }, None),
            (Error::AxisNormalToProfile, None),
            (Error::SectionLayersDiffer { first: 2, this: 1 }, None),
            (
                Error::LoopLeftOpen(OpenLoop::EdgeOverreaches {
                    needed: 0.1,
                    limit: 0.01,
                }),
                None,
            ),
            (
                Error::OperandSelfIntersects {
                    face_a: 24,
                    face_b: 35,
                    in_other: false,
                    at: [15.1415, -2.5903, 2.0],
                },
                None,
            ),
            // a Boolean of solids keeping faces with every region void: the kernel's fault
            (Error::ResultBoundsNoMaterial, REPORT),
            // face building stopped at an edge: a generic failure, no way out named
            (Error::NoSectorForNewEdgeuse, None),
            (Error::Record("why".into()), None),
            // a panic: the kernel's fault
            (Error::Internal("fillet: panicked".into()), REPORT),
            (Error::Unported("what"), UNSUPPORTED),
            (
                Error::EdgeNotBlendable {
                    edge: 3,
                    reason: Unblendable::Smooth,
                },
                None,
            ),
            (
                Error::ContinuesInto {
                    edge: 3,
                    continues_into: 8,
                },
                Some(Remedy::ChangeInput {
                    what: InputChange::AlsoBlend { edge: Some(8) },
                }),
            ),
            (
                Error::RoundTooSmall {
                    edge: 3,
                    turn: 0.01,
                    tolerance: 1e-6,
                    smallest: 0.2,
                },
                Some(closed(0.2, Radius, Bound::AtLeast, Some(3))),
            ),
            (
                Error::SeamMismatch {
                    edge: 3,
                    why: crate::surface_cvs::SeamMismatch::Unclamped { a: true },
                },
                None,
            ),
            (Error::EdgeLeftBehind { edge: 3 }, None),
            (
                Error::SetbackTooShort {
                    vertex: Some(1),
                    least: 2.5,
                    at: None,
                    builds: true,
                    rails_cross: None,
                },
                Some(closed(2.5, Setback, Bound::AtLeast, None)),
            ),
            // the fill's test refused it, under open corners where no patch is the corner
            (
                Error::SetbackTooShort {
                    vertex: Some(1),
                    least: 2.5,
                    at: None,
                    builds: false,
                    rails_cross: None,
                },
                Some(closed(2.5, Setback, Bound::AtLeast, None)),
            ),
            // past the rails' crossing: a setback must reach past `least`
            (
                Error::SetbackTooShort {
                    vertex: None,
                    least: 2.5,
                    at: None,
                    builds: false,
                    rails_cross: Some(2.5),
                },
                Some(open(2.5, Setback, Bound::AtLeast)),
            ),
            (
                Error::SetbackTooLong {
                    vertex: 1,
                    largest: 3.0,
                },
                Some(open(3.0, Setback, Bound::AtMost)),
            ),
            // an angle: no measure names it yet
            (
                Error::ChamferAngleTooLarge {
                    edge: 3,
                    angle: 1.2,
                    largest: 1.0,
                },
                SOME_SIZE,
            ),
            (offset(OffsetRefusal::NotCertified { distance: 1.0 }), None),
            (
                offset(OffsetRefusal::Collapses {
                    distance: -2.0,
                    radius: 1.5,
                }),
                SOME_SIZE,
            ),
            (
                offset(OffsetRefusal::WallsMeetAcross {
                    distance: 3.0,
                    largest: 2.0,
                }),
                SOME_SIZE,
            ),
            (
                offset(OffsetRefusal::LoopsCross {
                    crossing: solidcore::error::offset::LoopCrossing::LeaveNoWay,
                }),
                UNSUPPORTED,
            ),
            (
                offset(OffsetRefusal::DistanceUnresolved {
                    distance: 1e-9,
                    resolution: 1e-6,
                }),
                Some(closed(1e-6, Wall, Bound::AtLeast, None)),
            ),
            (
                offset(OffsetRefusal::ToleranceUnresolved { tolerance: 1e-14 }),
                None,
            ),
            (offset(OffsetRefusal::SeamOpened), UNSUPPORTED),
            (offset(OffsetRefusal::ExactCurveUncut), UNSUPPORTED),
            (offset(OffsetRefusal::FacesApart), UNSUPPORTED),
            (
                offset(OffsetRefusal::PastSide { largest: 0.8 }),
                Some(closed(0.8, Distance, Bound::AtMost, None)),
            ),
            (
                offset(OffsetRefusal::FaceCloses { largest: 0.4 }),
                UNSUPPORTED,
            ),
            (
                offset(OffsetRefusal::SectionOrderLost {
                    distance: 0.5,
                    limit: [0.3, 0.31],
                }),
                Some(open(0.3, Distance, Bound::AtMost)),
            ),
            // the kernel's kind `Unsupported`
            (
                offset(OffsetRefusal::DraftClosesWall { largest: 0.1 }),
                UNSUPPORTED,
            ),
            (offset(OffsetRefusal::DraftConeCloses), SOME_SIZE),
            (offset(OffsetRefusal::DraftNeutralPlanePastApex), None),
            (offset(OffsetRefusal::ReachUncertified), UNSUPPORTED),
            (offset(OffsetRefusal::LoopGapUncertified), UNSUPPORTED),
            (
                offset(OffsetRefusal::SideMissesFace {
                    side: Some(2),
                    vertex: Some(5),
                    clear: 0.1,
                }),
                UNSUPPORTED,
            ),
            (offset(OffsetRefusal::TangentGapUncertified), UNSUPPORTED),
            (
                offset(OffsetRefusal::FeatureOverhangsOpening { at: p }),
                UNSUPPORTED,
            ),
            (
                offset(OffsetRefusal::VoidsTouch {
                    face: Some(1),
                    at: p,
                }),
                UNSUPPORTED,
            ),
            (
                offset(OffsetRefusal::SeamIncidence {
                    face: Some(1),
                    ends: 3,
                    rims: 2,
                }),
                UNSUPPORTED,
            ),
            (offset(OffsetRefusal::EdgeVanishes), UNSUPPORTED),
            // a joined sheet offset's own (#32027): a smaller distance keeps the face, an edge
            // three faces share no size helps
            (
                offset(OffsetRefusal::SheetFaceVanishes { distance: -21.0 }),
                SOME_SIZE,
            ),
            (
                offset(OffsetRefusal::SheetOffsetEmpty { distance: -10.0 }),
                SOME_SIZE,
            ),
            (
                offset(OffsetRefusal::SheetNonManifold { edge: Some(2) }),
                UNSUPPORTED,
            ),
            (offset(OffsetRefusal::SheetClosedBesideOpen), UNSUPPORTED),
            (
                offset(OffsetRefusal::SheetNotJoined {
                    defect: "CurveOffSheet",
                    stage: "the closedness check (S2)",
                    cause: None,
                    edge: Some(2),
                    unextended: None,
                    unextended_operation: None,
                }),
                UNSUPPORTED,
            ),
            // stopped on the kernel's own fault (a step that failed as a defect: the block
            // 100 × 60 × 20 moved in by 10, a mitre line collapsing in S2): report it
            (
                offset(OffsetRefusal::SheetNotJoined {
                    defect: "a mitre line collapsed",
                    stage: "the raw offset surface (S2)",
                    cause: Some(ErrorKind::StageFailed),
                    edge: None,
                    unextended: None,
                    unextended_operation: None,
                }),
                REPORT,
            ),
            // stopped on a kind that is no defect (a rail missing the other face's offset)
            (
                offset(OffsetRefusal::SheetNotJoined {
                    defect: "a free corner the lamina convention could not solve",
                    stage: "the raw offset surface (S2)",
                    cause: Some(ErrorKind::Unsupported),
                    edge: None,
                    unextended: None,
                    unextended_operation: None,
                }),
                UNSUPPORTED,
            ),
            // the extension is the kernel's, not a size the caller asks
            (
                offset(OffsetRefusal::NotExtended {
                    refusal: ExtendRefusal::PastPole,
                    largest: Some(0.3),
                }),
                None,
            ),
            // the kernel's kind `Unsupported`, not a defect
            (
                offset(OffsetRefusal::Unsound {
                    what: Unsoundness::GeometryUnchecked,
                }),
                UNSUPPORTED,
            ),
            (
                offset(OffsetRefusal::Phrase {
                    class: ErrorKind::Failed,
                    defect: false,
                    phrase: "why".into(),
                }),
                None,
            ),
            // a consistency check of the kernel's own that did not hold, of kind `Failed`
            (
                offset(OffsetRefusal::Phrase {
                    class: ErrorKind::Failed,
                    defect: true,
                    phrase: "why".into(),
                }),
                REPORT,
            ),
            (
                Error::BlendFailed {
                    class: ErrorKind::FilletTooLarge,
                    status: solidcore::error::SM_ERR,
                    phrase: "why".into(),
                },
                SOME_SIZE,
            ),
            (
                Error::Datum(crate::datum::DatumRefusal::ParallelPlanes),
                None,
            ),
            (
                Error::Develop(crate::develop::DevelopRefusal {
                    face: None,
                    why: solidcore::develop::DevelopFailure::NotExactClass,
                }),
                None,
            ),
        ]
    }

    fn curve() -> solidcore::nurbs::network::CurveId {
        solidcore::nurbs::network::CurveId {
            family: solidcore::nurbs::network::Family::U,
            index: 0,
        }
    }

    /// Each variant's remedy, as its doc comment says; the rows name all 77 variants.
    #[test]
    fn every_variant_says_what_to_do_about_it() {
        let rows = rows();
        for (e, remedy) in &rows {
            assert_eq!(e.remedy(), *remedy, "{e:?}");
        }
        let variants: std::collections::HashSet<_> = rows
            .iter()
            .map(|(e, _)| std::mem::discriminant(e))
            .collect();
        assert_eq!(variants.len(), 78);
    }

    /// A variant that carries the kernel's kind has that kind's remedy, whatever the kind.
    #[test]
    fn a_carried_kernel_kind_gives_the_kinds_remedy() {
        for class in [
            ErrorKind::PortInvariant,
            ErrorKind::OutOfFuel,
            ErrorKind::FilletTooLarge,
            ErrorKind::TangentContinuationEnd,
            ErrorKind::RailLeavesFace,
            ErrorKind::Failed,
        ] {
            let kind = class.remedy::<usize>(None);
            let blend = Error::BlendFailed {
                class,
                status: solidcore::error::SM_ERR,
                phrase: "why".into(),
            };
            let invariant = Error::Invariant {
                class,
                defect: class.is_defect(),
                operation: "op",
                reason: "why",
            };
            let phrase = offset(OffsetRefusal::Phrase {
                class,
                defect: class.is_defect(),
                phrase: "why".into(),
            });
            for e in [blend, invariant, phrase] {
                assert_eq!(e.remedy(), kind, "{e:?}");
            }
        }
    }
}

#[cfg(test)]
pub mod chamfer_angle_message_tests {

    use super::Error;

    #[test]
    fn a_too_large_chamfer_angle_is_worded_in_degrees() {
        let e = Error::ChamferAngleTooLarge {
            edge: 1,
            angle: 100.0 * std::f64::consts::PI / 180.0,
            largest: std::f64::consts::FRAC_PI_2,
        };
        assert_eq!(
            e.to_string(),
            "the chamfer angle 100° runs past the other face: below 90° fits"
        );
    }

    /// The limit is rounded down: 89.996° fits, and must not be shown as "below 90°".
    #[test]
    fn the_limit_is_rounded_down_not_to_the_nearest() {
        let e = Error::ChamferAngleTooLarge {
            edge: 1,
            angle: 100.0 * std::f64::consts::PI / 180.0,
            largest: 89.996 * std::f64::consts::PI / 180.0,
        };
        assert!(e.to_string().ends_with("below 89.99° fits"), "{e}");
    }
}
