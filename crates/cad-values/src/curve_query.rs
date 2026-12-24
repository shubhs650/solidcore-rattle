// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curve queries as data: where a curve is nearest a point or a ray ([`CurvePoint`],
//! [`CurveRayPoint`]), where two curves cross ([`Crossing`]), where a curve meets a plane
//! ([`PlaneSection`], [`PlanePart`]), what an imported cubic Bézier stands as ([`CubicStanding`],
//! [`CubicPiece`]) and what a fit spline's bounds certify ([`FitSplineBounds`]). Plain data: the
//! queries themselves are the kernel's, through solidcore-ops' `curve` and `curve_fit`.

use crate::{Vec2, Vec3};

/// The point of a free curve nearest a given point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvePoint {
    /// The curve's parameter there, the record's.
    pub parameter: f64,
    /// The curve's point there.
    pub point: [f64; 3],
    /// Its distance from the given point: the kernel solve's (not certified). A solution
    /// within the tolerance of an end is snapped to that end and keeps the solve's distance, so
    /// it is the distance to `point` within the tolerance.
    pub distance: f64,
}

impl ::serde::Serialize for CurvePoint {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CurvePoint", 3)?;
        __state.serialize_field("parameter", &self.parameter)?;
        __state.serialize_field("point", &self.point)?;
        __state.serialize_field("distance", &self.distance)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CurvePoint {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["parameter", "point", "distance"];
        let mut parameter = None;
        let mut point = None;
        let mut distance = None;
        for __entry in ::serde::de::fields(__content, "struct CurvePoint", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "parameter" => ::serde::de::set(&mut parameter, "parameter", __value)?,
                "point" => ::serde::de::set(&mut point, "point", __value)?,
                "distance" => ::serde::de::set(&mut distance, "distance", __value)?,
                _ => {}
            }
        }
        Ok(CurvePoint {
            parameter: ::serde::de::required(parameter, "parameter")?,
            point: ::serde::de::required(point, "point")?,
            distance: ::serde::de::required(distance, "distance")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["parameter", "point", "distance"]))
    }
}

/// The point of a free curve nearest a ray.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveRayPoint {
    /// The curve's parameter there, the record's.
    pub parameter: f64,
    /// The curve's point there.
    pub point: [f64; 3],
    /// The ray's point nearest it.
    pub on_ray: [f64; 3],
    /// The distance between the two: the kernel solve's (not certified).
    pub distance: f64,
}

impl ::serde::Serialize for CurveRayPoint {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CurveRayPoint", 4)?;
        __state.serialize_field("parameter", &self.parameter)?;
        __state.serialize_field("point", &self.point)?;
        __state.serialize_field("on_ray", &self.on_ray)?;
        __state.serialize_field("distance", &self.distance)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CurveRayPoint {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["parameter", "point", "on_ray", "distance"];
        let mut parameter = None;
        let mut point = None;
        let mut on_ray = None;
        let mut distance = None;
        for __entry in ::serde::de::fields(__content, "struct CurveRayPoint", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "parameter" => ::serde::de::set(&mut parameter, "parameter", __value)?,
                "point" => ::serde::de::set(&mut point, "point", __value)?,
                "on_ray" => ::serde::de::set(&mut on_ray, "on_ray", __value)?,
                "distance" => ::serde::de::set(&mut distance, "distance", __value)?,
                _ => {}
            }
        }
        Ok(CurveRayPoint {
            parameter: ::serde::de::required(parameter, "parameter")?,
            point: ::serde::de::required(point, "point")?,
            on_ray: ::serde::de::required(on_ray, "on_ray")?,
            distance: ::serde::de::required(distance, "distance")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["parameter", "point", "on_ray", "distance"]))
    }
}

/// Where two free curves cross.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossing {
    /// The first curve's parameter there, the record's.
    pub a: f64,
    /// The second curve's parameter there, the record's.
    pub b: f64,
    /// The first curve's point there.
    pub on_a: [f64; 3],
    /// The second curve's point there: `on_a` within the tolerance in space; as seen along a
    /// direction, the point the second curve passes behind or in front of it.
    pub on_b: [f64; 3],
}

impl ::serde::Serialize for Crossing {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Crossing", 4)?;
        __state.serialize_field("a", &self.a)?;
        __state.serialize_field("b", &self.b)?;
        __state.serialize_field("on_a", &self.on_a)?;
        __state.serialize_field("on_b", &self.on_b)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Crossing {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["a", "b", "on_a", "on_b"];
        let mut a = None;
        let mut b = None;
        let mut on_a = None;
        let mut on_b = None;
        for __entry in ::serde::de::fields(__content, "struct Crossing", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "a" => ::serde::de::set(&mut a, "a", __value)?,
                "b" => ::serde::de::set(&mut b, "b", __value)?,
                "on_a" => ::serde::de::set(&mut on_a, "on_a", __value)?,
                "on_b" => ::serde::de::set(&mut on_b, "on_b", __value)?,
                _ => {}
            }
        }
        Ok(Crossing {
            a: ::serde::de::required(a, "a")?,
            b: ::serde::de::required(b, "b")?,
            on_a: ::serde::de::required(on_a, "on_a")?,
            on_b: ::serde::de::required(on_b, "on_b")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["a", "b", "on_a", "on_b"]))
    }
}

/// Where a curve meets a plane.
#[derive(Clone, Debug, PartialEq)]
pub enum PlaneSection {
    /// The curve lies in the plane over the whole interval.
    InPlane,
    /// The curve meets the plane at isolated points and over parts of its interval, or
    /// misses it.
    Meets {
        /// The isolated intersections, in curve order and in the plane's local coordinates.
        /// A point at an end of a part in `in_plane` is not among them.
        points: Vec<Vec2>,
        /// The parts of the curve lying in the plane, in curve order. Together they never
        /// cover the whole interval.
        in_plane: Vec<PlanePart>,
    },
}

impl ::serde::Serialize for PlaneSection {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            PlaneSection::InPlane => __serializer.serialize_unit_variant("PlaneSection", 0, "in_plane"),
            PlaneSection::Meets { points, in_plane } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("PlaneSection", 1, "meets", 2)?;
                __state.serialize_field("points", points)?;
                __state.serialize_field("in_plane", in_plane)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for PlaneSection {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["in_plane", "meets"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "in_plane" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(PlaneSection::InPlane)
            }
            "meets" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["points", "in_plane"];
                let mut points = None;
                let mut in_plane = None;
                for __entry in ::serde::de::fields(__content, "struct variant PlaneSection::Meets", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        "in_plane" => ::serde::de::set(&mut in_plane, "in_plane", __value)?,
                        _ => {}
                    }
                }
                Ok(PlaneSection::Meets {
                    points: ::serde::de::required(points, "points")?,
                    in_plane: ::serde::de::required(in_plane, "in_plane")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// A part of a curve lying in a plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanePart {
    /// The part's interval in the record's parameter (radians on a circle or ellipse).
    pub interval: [f64; 2],
    /// The curve's points at the two ends of `interval`.
    pub ends: [Vec3; 2],
}

impl ::serde::Serialize for PlanePart {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("PlanePart", 2)?;
        __state.serialize_field("interval", &self.interval)?;
        __state.serialize_field("ends", &self.ends)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for PlanePart {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["interval", "ends"];
        let mut interval = None;
        let mut ends = None;
        for __entry in ::serde::de::fields(__content, "struct PlanePart", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "interval" => ::serde::de::set(&mut interval, "interval", __value)?,
                "ends" => ::serde::de::set(&mut ends, "ends", __value)?,
                _ => {}
            }
        }
        Ok(PlanePart {
            interval: ::serde::de::required(interval, "interval")?,
            ends: ::serde::de::required(ends, "ends")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["interval", "ends"]))
    }
}

/// What a cubic Bézier curve on `[0, 1]`, the curve a profile cubic is built as, stands as in
/// the model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CubicStanding {
    /// The whole curve lies within the model's zone tolerance of the segment between its ends:
    /// the model cannot tell it from that segment.
    Chord,
    /// A curve that passes the B-spline curve check.
    Curve,
    /// A curve the B-spline curve check refuses (a speed or a radius of curvature below its
    /// tolerance, for example), which no body could keep.
    Refused,
}

impl ::serde::Serialize for CubicStanding {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CubicStanding::Chord => __serializer.serialize_unit_variant("CubicStanding", 0, "chord"),
            CubicStanding::Curve => __serializer.serialize_unit_variant("CubicStanding", 1, "curve"),
            CubicStanding::Refused => __serializer.serialize_unit_variant("CubicStanding", 2, "refused"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CubicStanding {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["chord", "curve", "refused"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "chord" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(CubicStanding::Chord)
            }
            "curve" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(CubicStanding::Curve)
            }
            "refused" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(CubicStanding::Refused)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// One piece of an imported cubic Bézier curve: the cubic Bézier curve through `points` on
/// `[0, 1]` and what it stands as.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CubicPiece {
    /// Its four control points.
    pub points: [[f64; 3]; 4],
    /// What it stands as in the model.
    pub standing: CubicStanding,
}

impl ::serde::Serialize for CubicPiece {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CubicPiece", 2)?;
        __state.serialize_field("points", &self.points)?;
        __state.serialize_field("standing", &self.standing)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CubicPiece {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["points", "standing"];
        let mut points = None;
        let mut standing = None;
        for __entry in ::serde::de::fields(__content, "struct CubicPiece", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "points" => ::serde::de::set(&mut points, "points", __value)?,
                "standing" => ::serde::de::set(&mut standing, "standing", __value)?,
                _ => {}
            }
        }
        Ok(CubicPiece {
            points: ::serde::de::required(points, "points")?,
            standing: ::serde::de::required(standing, "standing")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["points", "standing"]))
    }
}

/// What a fit spline's bounds certify, in the points' units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FitSplineBounds {
    /// How far, at most, a point given with a fit point is from the curve there; 0 without
    /// such points.
    pub deviation: f64,
    /// How far, at most, the curve is from the polygon through its fit points, each span
    /// against its chord at the same share of the span.
    pub bulge: f64,
}

impl ::serde::Serialize for FitSplineBounds {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("FitSplineBounds", 2)?;
        __state.serialize_field("deviation", &self.deviation)?;
        __state.serialize_field("bulge", &self.bulge)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for FitSplineBounds {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["deviation", "bulge"];
        let mut deviation = None;
        let mut bulge = None;
        for __entry in ::serde::de::fields(__content, "struct FitSplineBounds", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "deviation" => ::serde::de::set(&mut deviation, "deviation", __value)?,
                "bulge" => ::serde::de::set(&mut bulge, "bulge", __value)?,
                _ => {}
            }
        }
        Ok(FitSplineBounds {
            deviation: ::serde::de::required(deviation, "deviation")?,
            bulge: ::serde::de::required(bulge, "bulge")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["deviation", "bulge"]))
    }
}

/// Maximum number of active control points per planar B-spline span (`MAX_BEZIER_DEGREE + 1`).
pub const MAX_BSPLINE_COLS: usize = crate::MAX_BEZIER_DEGREE + 1;

/// Exact closest-point result on a non-rational planar B-spline, including the active control
/// point indices, basis weights, and unit left normal for envelope-theorem derivatives.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanarBsplineClosest {
    /// Signed distance to the curve (positive on the left of its tangent).
    pub signed_dist: f64,
    /// Unit left normal at the closest point, or zero when the tangent is degenerate.
    pub normal: Vec2,
    /// Effective spline degree (`1..=MAX_BEZIER_DEGREE`).
    pub degree: usize,
    /// Control-point indices active on the winning knot span (`0..=degree` are populated).
    pub cp_indices: [usize; MAX_BSPLINE_COLS],
    /// Cox–de Boor basis weights for `cp_indices` at the closest parameter (`0..=degree`).
    pub basis: [f64; MAX_BSPLINE_COLS],
    /// Whether the closest point is interior, C1-smooth, orthogonal, non-degenerate, and
    /// unambiguous so the envelope-theorem gradient applies directly.
    pub analytic_grad_ok: bool,
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;

    #[test]
    fn curve_query_data_keeps_its_serde_names() {
        assert_eq!(
            serde_json::to_string(&CubicStanding::Chord).unwrap(),
            "\"chord\""
        );
        let s = PlaneSection::Meets {
            points: vec![Vec2::new(1.0, 2.0)],
            in_plane: Vec::new(),
        };
        let json = serde_json::to_string(&s).unwrap();
        assert!(json.starts_with("{\"meets\":"), "{json}");
        assert_eq!(serde_json::from_str::<PlaneSection>(&json).unwrap(), s);
        assert_eq!(
            serde_json::to_string(&PlaneSection::InPlane).unwrap(),
            "\"in_plane\""
        );
    }
}

/// What an ellipse is measured against ([`EllipseClosest`], solidcore-ops'
/// `curve::ellipse_closest`).
#[derive(Clone, Debug, PartialEq)]
pub enum EllipseTarget {
    /// A point.
    Point {
        /// The point.
        point: [f64; 3],
    },
    /// The segment between two points.
    Segment {
        /// One end.
        start: [f64; 3],
        /// The other end.
        end: [f64; 3],
    },
    /// A circle (`angle` a full turn) or a circular arc: from `center + radius * start`,
    /// `angle` radians round `normal` by the right hand.
    Arc {
        /// Its centre.
        center: [f64; 3],
        /// The normal of its plane.
        normal: [f64; 3],
        /// The direction from the centre to its start, perpendicular to `normal`.
        start: [f64; 3],
        /// Its radius.
        radius: f64,
        /// How far round it runs, in radians, in `(0, 2π]`.
        angle: f64,
    },
    /// A plane that runs on for ever.
    Plane {
        /// A point on it.
        point: [f64; 3],
        /// Its normal.
        normal: [f64; 3],
    },
    /// Another whole ellipse (or circle) record.
    Ellipse {
        /// The ellipse.
        curve: crate::brep::Curve,
    },
}

impl ::serde::Serialize for EllipseTarget {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            EllipseTarget::Point { point } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("EllipseTarget", 2)?;
                __state.serialize_field("kind", &"point")?;
                __state.serialize_field("point", point)?;
                __state.end()
            }
            EllipseTarget::Segment { start, end } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("EllipseTarget", 3)?;
                __state.serialize_field("kind", &"segment")?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("end", end)?;
                __state.end()
            }
            EllipseTarget::Arc { center, normal, start, radius, angle } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("EllipseTarget", 6)?;
                __state.serialize_field("kind", &"arc")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("normal", normal)?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("radius", radius)?;
                __state.serialize_field("angle", angle)?;
                __state.end()
            }
            EllipseTarget::Plane { point, normal } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("EllipseTarget", 3)?;
                __state.serialize_field("kind", &"plane")?;
                __state.serialize_field("point", point)?;
                __state.serialize_field("normal", normal)?;
                __state.end()
            }
            EllipseTarget::Ellipse { curve } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("EllipseTarget", 2)?;
                __state.serialize_field("kind", &"ellipse")?;
                __state.serialize_field("curve", curve)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for EllipseTarget {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["point", "segment", "arc", "plane", "ellipse"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum EllipseTarget", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "point" => {
                const __FIELDS: &[&str] = &["point"];
                let mut point = None;
                for __entry in ::serde::de::fields(__content, "struct variant EllipseTarget::Point", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "point" => ::serde::de::set(&mut point, "point", __value)?,
                        _ => {}
                    }
                }
                Ok(EllipseTarget::Point {
                    point: ::serde::de::required(point, "point")?,
                })
            }
            "segment" => {
                const __FIELDS: &[&str] = &["start", "end"];
                let mut start = None;
                let mut end = None;
                for __entry in ::serde::de::fields(__content, "struct variant EllipseTarget::Segment", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        _ => {}
                    }
                }
                Ok(EllipseTarget::Segment {
                    start: ::serde::de::required(start, "start")?,
                    end: ::serde::de::required(end, "end")?,
                })
            }
            "arc" => {
                const __FIELDS: &[&str] = &["center", "normal", "start", "radius", "angle"];
                let mut center = None;
                let mut normal = None;
                let mut start = None;
                let mut radius = None;
                let mut angle = None;
                for __entry in ::serde::de::fields(__content, "struct variant EllipseTarget::Arc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "normal" => ::serde::de::set(&mut normal, "normal", __value)?,
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        "angle" => ::serde::de::set(&mut angle, "angle", __value)?,
                        _ => {}
                    }
                }
                Ok(EllipseTarget::Arc {
                    center: ::serde::de::required(center, "center")?,
                    normal: ::serde::de::required(normal, "normal")?,
                    start: ::serde::de::required(start, "start")?,
                    radius: ::serde::de::required(radius, "radius")?,
                    angle: ::serde::de::required(angle, "angle")?,
                })
            }
            "plane" => {
                const __FIELDS: &[&str] = &["point", "normal"];
                let mut point = None;
                let mut normal = None;
                for __entry in ::serde::de::fields(__content, "struct variant EllipseTarget::Plane", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "point" => ::serde::de::set(&mut point, "point", __value)?,
                        "normal" => ::serde::de::set(&mut normal, "normal", __value)?,
                        _ => {}
                    }
                }
                Ok(EllipseTarget::Plane {
                    point: ::serde::de::required(point, "point")?,
                    normal: ::serde::de::required(normal, "normal")?,
                })
            }
            "ellipse" => {
                const __FIELDS: &[&str] = &["curve"];
                let mut curve = None;
                for __entry in ::serde::de::fields(__content, "struct variant EllipseTarget::Ellipse", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        _ => {}
                    }
                }
                Ok(EllipseTarget::Ellipse {
                    curve: ::serde::de::required(curve, "curve")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// The closest points of an ellipse, over a range of its parameter, and an [`EllipseTarget`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EllipseClosest {
    /// The ellipse's parameter at `on_ellipse`, the record's (radians), within the range asked.
    pub parameter: f64,
    /// The point on the ellipse.
    pub on_ellipse: [f64; 3],
    /// The point on the target.
    pub on_target: [f64; 3],
    /// The distance between the two.
    pub distance: f64,
    /// Whether the answer is proved closest: by a closed form, or by a search whose certified
    /// lower bound closed to within its tolerance (1e-9 of the ellipse's size). False where the
    /// search stopped at its split limit first.
    pub certified: bool,
    /// How much lower than `distance` the true closest distance could be: 0 for a closed form,
    /// within the tolerance where certified, the bound left open where not.
    pub gap: f64,
}

impl ::serde::Serialize for EllipseClosest {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("EllipseClosest", 6)?;
        __state.serialize_field("parameter", &self.parameter)?;
        __state.serialize_field("on_ellipse", &self.on_ellipse)?;
        __state.serialize_field("on_target", &self.on_target)?;
        __state.serialize_field("distance", &self.distance)?;
        __state.serialize_field("certified", &self.certified)?;
        __state.serialize_field("gap", &self.gap)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for EllipseClosest {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["parameter", "on_ellipse", "on_target", "distance", "certified", "gap"];
        let mut parameter = None;
        let mut on_ellipse = None;
        let mut on_target = None;
        let mut distance = None;
        let mut certified = None;
        let mut gap = None;
        for __entry in ::serde::de::fields(__content, "struct EllipseClosest", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "parameter" => ::serde::de::set(&mut parameter, "parameter", __value)?,
                "on_ellipse" => ::serde::de::set(&mut on_ellipse, "on_ellipse", __value)?,
                "on_target" => ::serde::de::set(&mut on_target, "on_target", __value)?,
                "distance" => ::serde::de::set(&mut distance, "distance", __value)?,
                "certified" => ::serde::de::set(&mut certified, "certified", __value)?,
                "gap" => ::serde::de::set(&mut gap, "gap", __value)?,
                _ => {}
            }
        }
        Ok(EllipseClosest {
            parameter: ::serde::de::required(parameter, "parameter")?,
            on_ellipse: ::serde::de::required(on_ellipse, "on_ellipse")?,
            on_target: ::serde::de::required(on_target, "on_target")?,
            distance: ::serde::de::required(distance, "distance")?,
            certified: ::serde::de::required(certified, "certified")?,
            gap: ::serde::de::required(gap, "gap")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["parameter", "on_ellipse", "on_target", "distance", "certified", "gap"]))
    }
}
