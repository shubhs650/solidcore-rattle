// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Planar projections as data: an edge read exactly in a plane ([`PlanarPiece`], [`PlanarSpline`]),
//! a projected image ready for a sketch ([`Projection`]), how two sketch planes stand to each
//! other ([`PlaneRelation`]) and a piece of a projected outline ([`OutlinePiece`]). Plain data:
//! projecting, classifying and tidying are the kernel's, through solidcore-ops'
//! `conic_projection`, `spline_projection` and `outline`.

use crate::{Seg2, Vec2};

/// A free-form curve of several spans in a plane, as the one B-spline it is.
#[derive(Clone, Debug, PartialEq)]
pub struct PlanarSpline {
    /// Its degree.
    pub degree: usize,
    /// Its clamped knots.
    pub knots: Vec<f64>,
    /// Its control points in the plane's coordinates.
    pub points: Vec<Vec2>,
    /// Its weights (empty: all one).
    pub weights: Vec<f64>,
}

impl ::serde::Serialize for PlanarSpline {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("PlanarSpline", 4)?;
        __state.serialize_field("degree", &self.degree)?;
        __state.serialize_field("knots", &self.knots)?;
        __state.serialize_field("points", &self.points)?;
        __state.serialize_field("weights", &self.weights)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for PlanarSpline {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["degree", "knots", "points", "weights"];
        let mut degree = None;
        let mut knots = None;
        let mut points = None;
        let mut weights = None;
        for __entry in ::serde::de::fields(__content, "struct PlanarSpline", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                "points" => ::serde::de::set(&mut points, "points", __value)?,
                "weights" => ::serde::de::set(&mut weights, "weights", __value)?,
                _ => {}
            }
        }
        Ok(PlanarSpline {
            degree: ::serde::de::required(degree, "degree")?,
            knots: ::serde::de::required(knots, "knots")?,
            points: ::serde::de::required(points, "points")?,
            weights: ::serde::de::required(weights, "weights")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["degree", "knots", "points", "weights"]))
    }
}

/// One piece of an edge read exactly in a plane.
#[derive(Clone, Debug, PartialEq)]
pub enum PlanarPiece {
    /// A line, arc or single free-form segment.
    Seg(Seg2),
    /// A free-form curve of several spans.
    Spline(PlanarSpline),
}

impl ::serde::Serialize for PlanarPiece {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            PlanarPiece::Seg(__field0) => __serializer.serialize_newtype_variant("PlanarPiece", 0, "seg", __field0),
            PlanarPiece::Spline(__field0) => __serializer.serialize_newtype_variant("PlanarPiece", 1, "spline", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for PlanarPiece {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["seg", "spline"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "seg" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(PlanarPiece::Seg(::serde::Deserialize::from_content(__content)?))
            }
            "spline" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(PlanarPiece::Spline(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// A planar projected image, ready for an application's link state.
#[derive(Clone, Debug, PartialEq)]
pub enum Projection {
    /// An already exact native segment.
    Segment(Seg2),
    /// A point image.
    Point(Vec2),
    /// A complete linear image.
    Line(Vec2, Vec2),
    /// A control spline.
    Spline {
        /// Its exact spline definition.
        spline: PlanarSpline,
        /// The requested source degree.
        degree: usize,
        /// Whether the source omitted uniform knots.
        implicit: bool,
    },
    /// A rational quadratic conic.
    Conic {
        /// Its first point.
        a: Vec2,
        /// Its middle control point.
        apex: Vec2,
        /// Its last point.
        b: Vec2,
        /// Its conic weight ratio.
        rho: f64,
    },
    /// A full ellipse.
    Ellipse {
        /// Its centre.
        center: Vec2,
        /// A point on its major axis.
        major: Vec2,
        /// Its minor radius.
        minor: f64,
    },
}

impl ::serde::Serialize for Projection {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Projection::Segment(__field0) => __serializer.serialize_newtype_variant("Projection", 0, "segment", __field0),
            Projection::Point(__field0) => __serializer.serialize_newtype_variant("Projection", 1, "point", __field0),
            Projection::Line(__field0, __field1) => {
                use ::serde::ser::SerializeTupleVariant as _;
                let mut __state = __serializer.serialize_tuple_variant("Projection", 2, "line", 2)?;
                __state.serialize_field(__field0)?;
                __state.serialize_field(__field1)?;
                __state.end()
            }
            Projection::Spline { spline, degree, implicit } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Projection", 3, "spline", 3)?;
                __state.serialize_field("spline", spline)?;
                __state.serialize_field("degree", degree)?;
                __state.serialize_field("implicit", implicit)?;
                __state.end()
            }
            Projection::Conic { a, apex, b, rho } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Projection", 4, "conic", 4)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("apex", apex)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("rho", rho)?;
                __state.end()
            }
            Projection::Ellipse { center, major, minor } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Projection", 5, "ellipse", 3)?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("major", major)?;
                __state.serialize_field("minor", minor)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Projection {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["segment", "point", "line", "spline", "conic", "ellipse"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "segment" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(Projection::Segment(::serde::Deserialize::from_content(__content)?))
            }
            "point" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(Projection::Point(::serde::Deserialize::from_content(__content)?))
            }
            "line" => {
                let __content = ::serde::de::payload(__payload, "tuple variant")?;
                let mut __items = ::serde::de::items(__content, "tuple variant Projection::Line", 2)?;
                Ok(Projection::Line(::serde::de::item(&mut __items)?, ::serde::de::item(&mut __items)?))
            }
            "spline" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["spline", "degree", "implicit"];
                let mut spline = None;
                let mut degree = None;
                let mut implicit = None;
                for __entry in ::serde::de::fields(__content, "struct variant Projection::Spline", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "spline" => ::serde::de::set(&mut spline, "spline", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        "implicit" => ::serde::de::set(&mut implicit, "implicit", __value)?,
                        _ => {}
                    }
                }
                Ok(Projection::Spline {
                    spline: ::serde::de::required(spline, "spline")?,
                    degree: ::serde::de::required(degree, "degree")?,
                    implicit: ::serde::de::required(implicit, "implicit")?,
                })
            }
            "conic" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["a", "apex", "b", "rho"];
                let mut a = None;
                let mut apex = None;
                let mut b = None;
                let mut rho = None;
                for __entry in ::serde::de::fields(__content, "struct variant Projection::Conic", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "apex" => ::serde::de::set(&mut apex, "apex", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "rho" => ::serde::de::set(&mut rho, "rho", __value)?,
                        _ => {}
                    }
                }
                Ok(Projection::Conic {
                    a: ::serde::de::required(a, "a")?,
                    apex: ::serde::de::required(apex, "apex")?,
                    b: ::serde::de::required(b, "b")?,
                    rho: ::serde::de::required(rho, "rho")?,
                })
            }
            "ellipse" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["center", "major", "minor"];
                let mut center = None;
                let mut major = None;
                let mut minor = None;
                for __entry in ::serde::de::fields(__content, "struct variant Projection::Ellipse", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "major" => ::serde::de::set(&mut major, "major", __value)?,
                        "minor" => ::serde::de::set(&mut minor, "minor", __value)?,
                        _ => {}
                    }
                }
                Ok(Projection::Ellipse {
                    center: ::serde::de::required(center, "center")?,
                    major: ::serde::de::required(major, "major")?,
                    minor: ::serde::de::required(minor, "minor")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// The relative orientation of two sketch planes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlaneRelation {
    /// Their normals are parallel.
    pub parallel: bool,
    /// Their projected plane has only roundoff width.
    pub edge_on: bool,
    /// Their projection reverses orientation.
    pub flip: bool,
}

impl ::serde::Serialize for PlaneRelation {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("PlaneRelation", 3)?;
        __state.serialize_field("parallel", &self.parallel)?;
        __state.serialize_field("edge_on", &self.edge_on)?;
        __state.serialize_field("flip", &self.flip)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for PlaneRelation {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["parallel", "edge_on", "flip"];
        let mut parallel = None;
        let mut edge_on = None;
        let mut flip = None;
        for __entry in ::serde::de::fields(__content, "struct PlaneRelation", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "parallel" => ::serde::de::set(&mut parallel, "parallel", __value)?,
                "edge_on" => ::serde::de::set(&mut edge_on, "edge_on", __value)?,
                "flip" => ::serde::de::set(&mut flip, "flip", __value)?,
                _ => {}
            }
        }
        Ok(PlaneRelation {
            parallel: ::serde::de::required(parallel, "parallel")?,
            edge_on: ::serde::de::required(edge_on, "edge_on")?,
            flip: ::serde::de::required(flip, "flip")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["parallel", "edge_on", "flip"]))
    }
}

/// One piece of a planar outline (the kernel's `solidcore::eval::outline::pieces::Piece`, on the record's vectors).
#[derive(Clone, Debug, PartialEq)]
pub enum OutlinePiece {
    /// A point.
    Point(Vec2),
    /// A line from the first point to the second.
    Line(Vec2, Vec2),
    /// A circle: its centre and radius.
    Circle(Vec2, f64),
    /// A counter-clockwise arc about `c` from `a` to `b`.
    Arc {
        /// Its centre.
        c: Vec2,
        /// Its start.
        a: Vec2,
        /// Its end.
        b: Vec2,
    },
    /// A rational quadratic conic from `a` to `b` with control `apex` and shape `rho`.
    Conic {
        /// Its start.
        a: Vec2,
        /// Its middle control point.
        apex: Vec2,
        /// Its end.
        b: Vec2,
        /// Its shape: the middle weight `w` over `1 + w`.
        rho: f64,
    },
    /// A full ellipse: its centre, the end of its major axis and its minor radius.
    Ellipse {
        /// Its centre.
        c: Vec2,
        /// The end of its major axis.
        major: Vec2,
        /// Its minor radius.
        minor: f64,
    },
    /// A spline through (`control` false) or over (`control`) its points, with its own knots and
    /// weights where it has them.
    Spline {
        /// Its points.
        pts: Vec<Vec2>,
        /// The points are control points.
        control: bool,
        /// Its degree.
        degree: u8,
        /// It closes on itself.
        periodic: bool,
        /// Its knots and weights, where they are not uniform.
        nurbs: Option<(Vec<f64>, Vec<f64>)>,
    },
}

impl ::serde::Serialize for OutlinePiece {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OutlinePiece::Point(__field0) => __serializer.serialize_newtype_variant("OutlinePiece", 0, "point", __field0),
            OutlinePiece::Line(__field0, __field1) => {
                use ::serde::ser::SerializeTupleVariant as _;
                let mut __state = __serializer.serialize_tuple_variant("OutlinePiece", 1, "line", 2)?;
                __state.serialize_field(__field0)?;
                __state.serialize_field(__field1)?;
                __state.end()
            }
            OutlinePiece::Circle(__field0, __field1) => {
                use ::serde::ser::SerializeTupleVariant as _;
                let mut __state = __serializer.serialize_tuple_variant("OutlinePiece", 2, "circle", 2)?;
                __state.serialize_field(__field0)?;
                __state.serialize_field(__field1)?;
                __state.end()
            }
            OutlinePiece::Arc { c, a, b } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("OutlinePiece", 3, "arc", 3)?;
                __state.serialize_field("c", c)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OutlinePiece::Conic { a, apex, b, rho } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("OutlinePiece", 4, "conic", 4)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("apex", apex)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("rho", rho)?;
                __state.end()
            }
            OutlinePiece::Ellipse { c, major, minor } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("OutlinePiece", 5, "ellipse", 3)?;
                __state.serialize_field("c", c)?;
                __state.serialize_field("major", major)?;
                __state.serialize_field("minor", minor)?;
                __state.end()
            }
            OutlinePiece::Spline { pts, control, degree, periodic, nurbs } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("OutlinePiece", 6, "spline", 5)?;
                __state.serialize_field("pts", pts)?;
                __state.serialize_field("control", control)?;
                __state.serialize_field("degree", degree)?;
                __state.serialize_field("periodic", periodic)?;
                __state.serialize_field("nurbs", nurbs)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OutlinePiece {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["point", "line", "circle", "arc", "conic", "ellipse", "spline"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "point" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(OutlinePiece::Point(::serde::Deserialize::from_content(__content)?))
            }
            "line" => {
                let __content = ::serde::de::payload(__payload, "tuple variant")?;
                let mut __items = ::serde::de::items(__content, "tuple variant OutlinePiece::Line", 2)?;
                Ok(OutlinePiece::Line(::serde::de::item(&mut __items)?, ::serde::de::item(&mut __items)?))
            }
            "circle" => {
                let __content = ::serde::de::payload(__payload, "tuple variant")?;
                let mut __items = ::serde::de::items(__content, "tuple variant OutlinePiece::Circle", 2)?;
                Ok(OutlinePiece::Circle(::serde::de::item(&mut __items)?, ::serde::de::item(&mut __items)?))
            }
            "arc" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["c", "a", "b"];
                let mut c = None;
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OutlinePiece::Arc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "c" => ::serde::de::set(&mut c, "c", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OutlinePiece::Arc {
                    c: ::serde::de::required(c, "c")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "conic" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["a", "apex", "b", "rho"];
                let mut a = None;
                let mut apex = None;
                let mut b = None;
                let mut rho = None;
                for __entry in ::serde::de::fields(__content, "struct variant OutlinePiece::Conic", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "apex" => ::serde::de::set(&mut apex, "apex", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "rho" => ::serde::de::set(&mut rho, "rho", __value)?,
                        _ => {}
                    }
                }
                Ok(OutlinePiece::Conic {
                    a: ::serde::de::required(a, "a")?,
                    apex: ::serde::de::required(apex, "apex")?,
                    b: ::serde::de::required(b, "b")?,
                    rho: ::serde::de::required(rho, "rho")?,
                })
            }
            "ellipse" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["c", "major", "minor"];
                let mut c = None;
                let mut major = None;
                let mut minor = None;
                for __entry in ::serde::de::fields(__content, "struct variant OutlinePiece::Ellipse", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "c" => ::serde::de::set(&mut c, "c", __value)?,
                        "major" => ::serde::de::set(&mut major, "major", __value)?,
                        "minor" => ::serde::de::set(&mut minor, "minor", __value)?,
                        _ => {}
                    }
                }
                Ok(OutlinePiece::Ellipse {
                    c: ::serde::de::required(c, "c")?,
                    major: ::serde::de::required(major, "major")?,
                    minor: ::serde::de::required(minor, "minor")?,
                })
            }
            "spline" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["pts", "control", "degree", "periodic", "nurbs"];
                let mut pts = None;
                let mut control = None;
                let mut degree = None;
                let mut periodic = None;
                let mut nurbs = None;
                for __entry in ::serde::de::fields(__content, "struct variant OutlinePiece::Spline", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                        "control" => ::serde::de::set(&mut control, "control", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        "periodic" => ::serde::de::set(&mut periodic, "periodic", __value)?,
                        "nurbs" => ::serde::de::set(&mut nurbs, "nurbs", __value)?,
                        _ => {}
                    }
                }
                Ok(OutlinePiece::Spline {
                    pts: ::serde::de::required(pts, "pts")?,
                    control: ::serde::de::required(control, "control")?,
                    degree: ::serde::de::required(degree, "degree")?,
                    periodic: ::serde::de::required(periodic, "periodic")?,
                    nurbs: ::serde::de::required(nurbs, "nurbs")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;

    #[test]
    fn projection_data_keeps_its_serde_names() {
        let p = PlanarPiece::Spline(PlanarSpline {
            degree: 1,
            knots: vec![0.0, 0.0, 1.0, 1.0],
            points: vec![Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)],
            weights: Vec::new(),
        });
        let json = serde_json::to_string(&p).unwrap();
        assert!(json.starts_with("{\"spline\":"), "{json}");
        assert_eq!(serde_json::from_str::<PlanarPiece>(&json).unwrap(), p);
        let o = OutlinePiece::Line(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0));
        let json = serde_json::to_string(&o).unwrap();
        assert!(json.starts_with("{\"line\":"), "{json}");
    }
}
