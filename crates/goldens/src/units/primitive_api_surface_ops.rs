// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `primitive.api_surface_ops`: the `SM_API` surface utilities
//! (`SmApiCreateSurface`, `SmApiCreateSurfaceFromCornerPoints`,
//! `SmApiCreateSurfaceFromOrderedPoints`, `SmApiCreateOffsetSurface`, `SmApiDropCurveToSrf`,
//! `SmApiLiftUVCurveFromSrf`).
//!
//! Ported from upstream `source/SM_API/src/SmApiSurfaces.cpp`, `SmApiCurves.cpp`; checked
//! against its golden. Rust: `solidcore::primitive::api_surface_ops`.
//!
//! A case is one API call (`op` plus its arguments; floats may be `"NaN"`, `"inf"`,
//! `"-inf"`). Input surfaces and curves are made by the `SM_API` constructors; a
//! constructor failure records `-2` alone. The record is the status (`0` = `SM_SUCCESS`, else the `SmStatus`;
//! `1007` for a Rust `InvalidInput`, `-1` for a Rust error upstream cannot produce),
//! then the result, reported as the values `rec`. A case that reaches an unported unit
//! is deferred.

use serde::{Deserialize, Deserializer, Serialize, Serializer};
use serde_json::Value;

use solidcore::curve::curve::{Curve, CurveKind};
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::primitive::api_curves;
use solidcore::primitive::api_primitives;
use solidcore::primitive::api_surface_ops as api;
use solidcore::surface::surface::Surface;
use solidcore::topology::brep::p1;
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 400;

/// Generated `SmApiCreateSurfaceFromOrderedPoints` cases (stream `ordered`, own seeds).
pub const MIN_GENERATED_ORDERED: usize = 120;

/// `primitive.api_surface_ops` runner.
pub struct Runner;

// ---- inputs -------------------------------------------------------------------------

/// A float that may be written `"NaN"`, `"inf"` or `"-inf"` in JSON.
#[derive(Debug, Clone, Copy, PartialEq)]
struct F(f64);

impl Serialize for F {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        if self.0.is_nan() {
            s.serialize_str("NaN")
        } else if self.0 == f64::INFINITY {
            s.serialize_str("inf")
        } else if self.0 == f64::NEG_INFINITY {
            s.serialize_str("-inf")
        } else {
            s.serialize_f64(self.0)
        }
    }
}

impl<'de> Deserialize<'de> for F {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        match Value::deserialize(d)? {
            Value::Number(n) => n
                .as_f64()
                .map(F)
                .ok_or_else(|| serde::de::Error::custom("bad number")),
            Value::String(s) if s == "NaN" => Ok(F(f64::NAN)),
            Value::String(s) if s == "inf" => Ok(F(f64::INFINITY)),
            Value::String(s) if s == "-inf" => Ok(F(f64::NEG_INFINITY)),
            other => Err(serde::de::Error::custom(format!("bad float {other}"))),
        }
    }
}

type P3 = [F; 3];

/// One input surface, made by an `SM_API` constructor.
#[derive(Debug, Clone)]
enum Srf {
    Net { rows: u64, columns: u64, points: Vec<P3> },
    Corners { corners: [P3; 4] },
    SphereFace { center: P3, radius: F },
    Torus { center: P3, major: F, minor: F },
    Ordered { rows: u64, columns: u64, points: Vec<P3> },
}

impl ::serde::Serialize for Srf {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Srf::Net { rows, columns, points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Srf", 4)?;
                __state.serialize_field("kind", &"net")?;
                __state.serialize_field("rows", rows)?;
                __state.serialize_field("columns", columns)?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            Srf::Corners { corners } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Srf", 2)?;
                __state.serialize_field("kind", &"corners")?;
                __state.serialize_field("corners", corners)?;
                __state.end()
            }
            Srf::SphereFace { center, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Srf", 3)?;
                __state.serialize_field("kind", &"sphere_face")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            Srf::Torus { center, major, minor } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Srf", 4)?;
                __state.serialize_field("kind", &"torus")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("major", major)?;
                __state.serialize_field("minor", minor)?;
                __state.end()
            }
            Srf::Ordered { rows, columns, points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Srf", 4)?;
                __state.serialize_field("kind", &"ordered")?;
                __state.serialize_field("rows", rows)?;
                __state.serialize_field("columns", columns)?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Srf {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["net", "corners", "sphere_face", "torus", "ordered"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum Srf", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "net" => {
                const __FIELDS: &[&str] = &["rows", "columns", "points"];
                let mut rows = None;
                let mut columns = None;
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant Srf::Net", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "rows" => ::serde::de::set(&mut rows, "rows", __value)?,
                        "columns" => ::serde::de::set(&mut columns, "columns", __value)?,
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => {}
                    }
                }
                Ok(Srf::Net {
                    rows: ::serde::de::required(rows, "rows")?,
                    columns: ::serde::de::required(columns, "columns")?,
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "corners" => {
                const __FIELDS: &[&str] = &["corners"];
                let mut corners = None;
                for __entry in ::serde::de::fields(__content, "struct variant Srf::Corners", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "corners" => ::serde::de::set(&mut corners, "corners", __value)?,
                        _ => {}
                    }
                }
                Ok(Srf::Corners {
                    corners: ::serde::de::required(corners, "corners")?,
                })
            }
            "sphere_face" => {
                const __FIELDS: &[&str] = &["center", "radius"];
                let mut center = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant Srf::SphereFace", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => {}
                    }
                }
                Ok(Srf::SphereFace {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "torus" => {
                const __FIELDS: &[&str] = &["center", "major", "minor"];
                let mut center = None;
                let mut major = None;
                let mut minor = None;
                for __entry in ::serde::de::fields(__content, "struct variant Srf::Torus", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "major" => ::serde::de::set(&mut major, "major", __value)?,
                        "minor" => ::serde::de::set(&mut minor, "minor", __value)?,
                        _ => {}
                    }
                }
                Ok(Srf::Torus {
                    center: ::serde::de::required(center, "center")?,
                    major: ::serde::de::required(major, "major")?,
                    minor: ::serde::de::required(minor, "minor")?,
                })
            }
            "ordered" => {
                const __FIELDS: &[&str] = &["rows", "columns", "points"];
                let mut rows = None;
                let mut columns = None;
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant Srf::Ordered", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "rows" => ::serde::de::set(&mut rows, "rows", __value)?,
                        "columns" => ::serde::de::set(&mut columns, "columns", __value)?,
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => {}
                    }
                }
                Ok(Srf::Ordered {
                    rows: ::serde::de::required(rows, "rows")?,
                    columns: ::serde::de::required(columns, "columns")?,
                    points: ::serde::de::required(points, "points")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// One input curve, made by an `SM_API` constructor.
#[derive(Debug, Clone)]
enum Crv {
    Curve { points: Vec<P3> },
    Circle { center: P3, radius: F },
    Arc { center: P3, radius: F, start_deg: F, end_deg: F },
    Segment { start: P3, end: P3 },
}

impl ::serde::Serialize for Crv {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Crv::Curve { points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Crv", 2)?;
                __state.serialize_field("kind", &"curve")?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            Crv::Circle { center, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Crv", 3)?;
                __state.serialize_field("kind", &"circle")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            Crv::Arc { center, radius, start_deg, end_deg } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Crv", 5)?;
                __state.serialize_field("kind", &"arc")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.serialize_field("start_deg", start_deg)?;
                __state.serialize_field("end_deg", end_deg)?;
                __state.end()
            }
            Crv::Segment { start, end } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Crv", 3)?;
                __state.serialize_field("kind", &"segment")?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("end", end)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Crv {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["curve", "circle", "arc", "segment"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum Crv", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "curve" => {
                const __FIELDS: &[&str] = &["points"];
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant Crv::Curve", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => {}
                    }
                }
                Ok(Crv::Curve {
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "circle" => {
                const __FIELDS: &[&str] = &["center", "radius"];
                let mut center = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant Crv::Circle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => {}
                    }
                }
                Ok(Crv::Circle {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "arc" => {
                const __FIELDS: &[&str] = &["center", "radius", "start_deg", "end_deg"];
                let mut center = None;
                let mut radius = None;
                let mut start_deg = None;
                let mut end_deg = None;
                for __entry in ::serde::de::fields(__content, "struct variant Crv::Arc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        "start_deg" => ::serde::de::set(&mut start_deg, "start_deg", __value)?,
                        "end_deg" => ::serde::de::set(&mut end_deg, "end_deg", __value)?,
                        _ => {}
                    }
                }
                Ok(Crv::Arc {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                    start_deg: ::serde::de::required(start_deg, "start_deg")?,
                    end_deg: ::serde::de::required(end_deg, "end_deg")?,
                })
            }
            "segment" => {
                const __FIELDS: &[&str] = &["start", "end"];
                let mut start = None;
                let mut end = None;
                for __entry in ::serde::de::fields(__content, "struct variant Crv::Segment", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        _ => {}
                    }
                }
                Ok(Crv::Segment {
                    start: ::serde::de::required(start, "start")?,
                    end: ::serde::de::required(end, "end")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
enum In {
    Net {
        rows: u64,
        columns: u64,
        points: Vec<P3>,
    },
    Corners {
        corners: [P3; 4],
    },
    Ordered {
        rows: u64,
        columns: u64,
        points: Vec<P3>,
    },
    Offset {
        surface: Srf,
        distance: F,
    },
    Drop {
        curve: Crv,
        surface: Srf,
        lift: bool,
    },
    Lift {
        uv_curve: Crv,
        surface: Srf,
    },
}

impl ::serde::Serialize for In {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            In::Net { rows, columns, points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 4)?;
                __state.serialize_field("op", &"net")?;
                __state.serialize_field("rows", rows)?;
                __state.serialize_field("columns", columns)?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            In::Corners { corners } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 2)?;
                __state.serialize_field("op", &"corners")?;
                __state.serialize_field("corners", corners)?;
                __state.end()
            }
            In::Ordered { rows, columns, points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 4)?;
                __state.serialize_field("op", &"ordered")?;
                __state.serialize_field("rows", rows)?;
                __state.serialize_field("columns", columns)?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            In::Offset { surface, distance } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 3)?;
                __state.serialize_field("op", &"offset")?;
                __state.serialize_field("surface", surface)?;
                __state.serialize_field("distance", distance)?;
                __state.end()
            }
            In::Drop { curve, surface, lift } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 4)?;
                __state.serialize_field("op", &"drop")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("surface", surface)?;
                __state.serialize_field("lift", lift)?;
                __state.end()
            }
            In::Lift { uv_curve, surface } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 3)?;
                __state.serialize_field("op", &"lift")?;
                __state.serialize_field("uv_curve", uv_curve)?;
                __state.serialize_field("surface", surface)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for In {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["net", "corners", "ordered", "offset", "drop", "lift"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum In", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "net" => {
                const __FIELDS: &[&str] = &["rows", "columns", "points"];
                let mut rows = None;
                let mut columns = None;
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Net", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "rows" => ::serde::de::set(&mut rows, "rows", __value)?,
                        "columns" => ::serde::de::set(&mut columns, "columns", __value)?,
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Net {
                    rows: ::serde::de::required(rows, "rows")?,
                    columns: ::serde::de::required(columns, "columns")?,
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "corners" => {
                const __FIELDS: &[&str] = &["corners"];
                let mut corners = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Corners", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "corners" => ::serde::de::set(&mut corners, "corners", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Corners {
                    corners: ::serde::de::required(corners, "corners")?,
                })
            }
            "ordered" => {
                const __FIELDS: &[&str] = &["rows", "columns", "points"];
                let mut rows = None;
                let mut columns = None;
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Ordered", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "rows" => ::serde::de::set(&mut rows, "rows", __value)?,
                        "columns" => ::serde::de::set(&mut columns, "columns", __value)?,
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Ordered {
                    rows: ::serde::de::required(rows, "rows")?,
                    columns: ::serde::de::required(columns, "columns")?,
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "offset" => {
                const __FIELDS: &[&str] = &["surface", "distance"];
                let mut surface = None;
                let mut distance = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Offset", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "surface" => ::serde::de::set(&mut surface, "surface", __value)?,
                        "distance" => ::serde::de::set(&mut distance, "distance", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Offset {
                    surface: ::serde::de::required(surface, "surface")?,
                    distance: ::serde::de::required(distance, "distance")?,
                })
            }
            "drop" => {
                const __FIELDS: &[&str] = &["curve", "surface", "lift"];
                let mut curve = None;
                let mut surface = None;
                let mut lift = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Drop", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "surface" => ::serde::de::set(&mut surface, "surface", __value)?,
                        "lift" => ::serde::de::set(&mut lift, "lift", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Drop {
                    curve: ::serde::de::required(curve, "curve")?,
                    surface: ::serde::de::required(surface, "surface")?,
                    lift: lift.unwrap_or_default(),
                })
            }
            "lift" => {
                const __FIELDS: &[&str] = &["uv_curve", "surface"];
                let mut uv_curve = None;
                let mut surface = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Lift", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv_curve" => ::serde::de::set(&mut uv_curve, "uv_curve", __value)?,
                        "surface" => ::serde::de::set(&mut surface, "surface", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Lift {
                    uv_curve: ::serde::de::required(uv_curve, "uv_curve")?,
                    surface: ::serde::de::required(surface, "surface")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

fn a3(p: &P3) -> [f64; 3] {
    [p[0].0, p[1].0, p[2].0]
}

fn v3(p: &P3) -> Vec3 {
    Vec3::from_array(a3(p))
}

// ---- Rust side --------------------------------------------------------------------

/// The `SmStatus` of a Rust error; `1007` for `InvalidInput`, `-1` for one upstream
/// cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } => 1007.0,
        e if solidcore::error::nurbs::upstream_status(e).is_some() => {
            f64::from(solidcore::error::nurbs::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

fn flag(b: bool) -> f64 {
    f64::from(u8::from(b))
}

fn put_ivl(o: &mut Vec<f64>, e: &Extent1d) {
    o.extend([e.min(), e.max()]);
}

fn put_dom(o: &mut Vec<f64>, d: &Extent2d) {
    let (lo, hi) = (d.min(), d.max());
    o.extend([lo.x, lo.y, hi.x, hi.y]);
}

/// The shim's `put_bspline_surface`.
fn put_bspline_surface(o: &mut Vec<f64>, s: &BSplineSurface) {
    o.extend([
        flag(s.gw_nurb().is_some()),
        f64::from(s.knot_type() as i32),
        f64::from(s.form() as i32),
    ]);
    if let Some(sur) = s.gw_nurb() {
        let ix = sur.indices();
        o.extend([ix.n, ix.m, ix.p, ix.q, ix.r, ix.s].map(|x| x as f64));
        for row in sur.rows() {
            for p in row {
                o.extend([p.x, p.y, p.z, p.w]);
            }
        }
        o.extend_from_slice(sur.u_knots());
        o.extend_from_slice(sur.v_knots());
    }
}

/// The shim's `put_surface_samples`: the virtual `GetType`, `GetNaturalUVDomain` and
/// `EvaluatePoint` of the surface.
fn put_surface_samples(k: &Kernel, o: &mut Vec<f64>, s: &Surface) -> Result<(), Box<Output>> {
    o.push(s.type_code() as f64);
    let dom = match s.natural_uv_domain_with_nurb(k) {
        Ok(d) => d,
        Err(e) => return Err(Box::new(failed(&e))),
    };
    put_dom(o, &dom);
    let f = [0.0, 0.5, 1.0];
    for fu in f {
        for fv in f {
            match s.evaluate_point(k, dom.evaluate(fu, fv)) {
                Ok(p) => o.extend([0.0, p.x, p.y, p.z]),
                Err(e) => {
                    if let Some(d) = Output::unported(&e) {
                        return Err(Box::new(d));
                    }
                    o.push(status(&e));
                }
            }
        }
    }
    Ok(())
}

/// `put_bspline` of the shim; `type_code` and `natural` are the virtual
/// `GetType` / `GetNaturalInterval` of the object.
fn put_bspline(o: &mut Vec<f64>, type_code: i64, c: &BSplineCurve, natural: &Extent1d) {
    o.extend([
        type_code as f64,
        c.dim() as f64,
        f64::from(c.knot_type() as i32),
        f64::from(c.form() as i32),
    ]);
    match c.gw_nurb() {
        None => o.push(0.0),
        Some(cur) => {
            o.extend([1.0, cur.n() as f64, cur.degree() as f64, cur.m() as f64]);
            for p in cur.cpts() {
                o.extend([p.x, p.y, p.z, p.w]);
            }
            o.extend_from_slice(cur.knots());
            put_ivl(o, natural);
        }
    }
}

/// [`put_bspline`] of a curve of an `SmBSplineCurve` class.
fn put_curve(o: &mut Vec<f64>, c: &Curve) -> Result<(), HarnessError> {
    let natural = c.natural_interval();
    let tc = c.type_code();
    match c.kind() {
        CurveKind::BSpline(b) => put_bspline(o, tc, b, &natural),
        CurveKind::Line(l) => {
            let base = l
                .base_with_nurb()
                .map_err(|e| HarnessError::new(e.to_string()))?;
            put_bspline(o, tc, &base, &natural);
        }
        CurveKind::Ellipse(e) => put_bspline(o, tc, e.base(), &natural),
        CurveKind::Hyperbola(h) => put_bspline(o, tc, h.base(), &natural),
        CurveKind::Parabola(p) => put_bspline(o, tc, p.base(), &natural),
        _ => return Err(HarnessError::new("curve is not an SmBSplineCurve class")),
    }
    Ok(())
}

fn put_curves(o: &mut Vec<f64>, v: &[Curve]) -> Result<(), HarnessError> {
    o.push(v.len() as f64);
    for c in v {
        put_curve(o, c)?;
    }
    Ok(())
}

fn record(o: Vec<f64>) -> Output {
    Output::new().values("rec", o)
}

fn failed(e: &SolidError) -> Output {
    Output::unported(e).unwrap_or_else(|| record(vec![status(e)]))
}

/// An input's constructor failed (`-2`), or reached an unported unit.
fn build_failed(e: &SolidError) -> Box<Output> {
    Box::new(Output::unported(e).unwrap_or_else(|| record(vec![-2.0])))
}

/// The shim's `read_surface` (a sphere face's surface is a copy of the face's).
fn surface_of(k: &mut Kernel, s: &Srf) -> Result<Surface, Box<Output>> {
    let made = match s {
        Srf::Net {
            rows,
            columns,
            points,
        } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            api::create_surface(&pts, *rows, *columns)
        }
        Srf::Corners { corners } => {
            let [a, b, c, d] = corners.each_ref().map(v3);
            api::create_surface_from_corner_points(a, b, c, d)
        }
        Srf::Ordered {
            rows,
            columns,
            points,
        } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            api::create_surface_from_ordered_points(&pts, *rows, *columns)
        }
        Srf::SphereFace { center, radius } => {
            let b = api_primitives::create_sphere(k, v3(center), radius.0)
                .map_err(|e| build_failed(&e))?;
            let faces = p1::faces(&b, None).map_err(|e| build_failed(&e))?;
            let face = faces.first().ok_or_else(|| Box::new(record(vec![-2.0])))?;
            return b
                .face(*face)
                .ok()
                .and_then(|f| f.surface.clone())
                .ok_or_else(|| Box::new(record(vec![-2.0])));
        }
        Srf::Torus {
            center,
            major,
            minor,
        } => {
            return api_primitives::create_torus_surface(k, v3(center), major.0, minor.0)
                .map(Surface::from)
                .map_err(|e| build_failed(&e));
        }
    };
    made.map(Surface::from).map_err(|e| build_failed(&e))
}

fn curve_of(c: &Crv) -> Result<Curve, Box<Output>> {
    let made = match c {
        Crv::Curve { points } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            api_curves::create_curve(&pts).map(Curve::from)
        }
        Crv::Circle { center, radius } => {
            api_curves::create_circle(v3(center), radius.0).map(Curve::from)
        }
        Crv::Arc {
            center,
            radius,
            start_deg,
            end_deg,
        } => api_curves::create_arc(v3(center), radius.0, start_deg.0, end_deg.0)
            .map(Curve::from),
        Crv::Segment { start, end } => {
            api_curves::create_line_segment(v3(start), v3(end)).map(Curve::from)
        }
    };
    made.map_err(|e| build_failed(&e))
}

/// The record of a created B-spline surface (ops net, corners and ordered).
fn created(k: &Kernel, r: solidcore::Result<BSplineSurface>) -> Output {
    match r {
        Ok(b) => {
            let s = Surface::from(b);
            let mut o = vec![0.0, s.type_code() as f64];
            if let solidcore::surface::surface::SurfaceKind::BSpline(b) = s.kind() {
                put_bspline_surface(&mut o, b);
            }
            match put_surface_samples(k, &mut o, &s) {
                Ok(()) => record(o),
                Err(d) => *d,
            }
        }
        Err(e) => failed(&e),
    }
}

fn rust(i: &In) -> Result<Output, HarnessError> {
    let mut k = Kernel::default();
    Ok(match i {
        In::Net {
            rows,
            columns,
            points,
        } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            created(&k, api::create_surface(&pts, *rows, *columns))
        }
        In::Corners { corners } => {
            let [a, b, c, d] = corners.each_ref().map(v3);
            created(&k, api::create_surface_from_corner_points(a, b, c, d))
        }
        In::Ordered {
            rows,
            columns,
            points,
        } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            created(&k, api::create_surface_from_ordered_points(&pts, *rows, *columns))
        }
        In::Offset { surface, distance } => {
            let s = match surface_of(&mut k, surface) {
                Ok(s) => s,
                Err(out) => return Ok(*out),
            };
            match api::create_offset_surface(&k, &s, distance.0) {
                Ok(r) => {
                    let mut o = vec![0.0];
                    match put_surface_samples(&k, &mut o, &r) {
                        Ok(()) => record(o),
                        Err(d) => *d,
                    }
                }
                Err(e) => failed(&e),
            }
        }
        In::Drop {
            curve,
            surface,
            lift,
        } => {
            let c = match curve_of(curve) {
                Ok(c) => c,
                Err(out) => return Ok(*out),
            };
            let s = match surface_of(&mut k, surface) {
                Ok(s) => s,
                Err(out) => return Ok(*out),
            };
            match api::drop_curve_to_srf(&k, &c, &s, *lift) {
                Ok(d) => {
                    let mut o = vec![0.0];
                    put_curves(&mut o, &d.uv_curves)?;
                    if let Some(c3) = &d.curves_3d {
                        put_curves(&mut o, c3)?;
                    }
                    record(o)
                }
                Err(e) => failed(&e),
            }
        }
        In::Lift { uv_curve, surface } => {
            let c = match curve_of(uv_curve) {
                Ok(c) => c,
                Err(out) => return Ok(*out),
            };
            let s = match surface_of(&mut k, surface) {
                Ok(s) => s,
                Err(out) => return Ok(*out),
            };
            match api::lift_uv_curve_from_srf(&k, &c, &s) {
                Ok(c3) => {
                    let mut o = vec![0.0];
                    put_curves(&mut o, core::slice::from_ref(&c3))?;
                    record(o)
                }
                Err(e) => failed(&e),
            }
        }
    })
}

// ---- generation -------------------------------------------------------------------

fn p3(p: [f64; 3]) -> P3 {
    [F(p[0]), F(p[1]), F(p[2])]
}

/// A wavy control net over `[0, 10 rows] x [0, 10 cols]`.
fn net(rng: &mut Rng, rows: u64, columns: u64) -> Vec<P3> {
    let amp = rng.uniform(0.0, 4.0);
    let tilt = rng.uniform(-0.3, 0.3);
    let mut v = Vec::new();
    for i in 0..rows {
        for j in 0..columns {
            let (x, y) = (i as f64 * 10.0, j as f64 * 10.0);
            let z = tilt * x + amp * (det::sin(x * 0.07) + det::cos(y * 0.05)) + rng.uniform(-0.5, 0.5);
            v.push(p3([x, y, z]));
        }
    }
    v
}

/// An ordered grid of `rows x columns` samples of a smooth height field over the unit
/// lattice (sometimes jittered, sometimes with a row repeated), at a random scale from
/// `1e-3` to `1e3`.
fn ordered_grid(rng: &mut Rng, rows: u64, columns: u64) -> Vec<P3> {
    let scale = det::powi(10f64, rng.range_i64(-3, 3) as i32);
    let amp = rng.uniform(0.0, 3.0);
    let jitter = if rng.chance(0.5) { rng.uniform(0.0, 0.3) } else { 0.0 };
    let repeat_row = rng.chance(0.08).then(|| rng.below(rows.max(1)));
    let mut v = Vec::new();
    for i in 0..rows {
        let ii = if repeat_row == Some(i) && i > 0 { i - 1 } else { i };
        for j in 0..columns {
            let x = ii as f64 + jitter * rng.uniform(-1.0, 1.0);
            let y = j as f64 + jitter * rng.uniform(-1.0, 1.0);
            let z = amp * (det::sin(x * 0.6) * det::cos(y * 0.4));
            v.push(p3([x * scale, y * scale, z * scale]));
        }
    }
    v
}

fn gen_surface(rng: &mut Rng) -> Srf {
    if rng.chance(0.5) {
        let rows = 4 + rng.below(4);
        let columns = 4 + rng.below(4);
        Srf::Net {
            rows,
            columns,
            points: net(rng, rows, columns),
        }
    } else {
        let s = rng.uniform(5.0, 40.0);
        let z = [rng.uniform(-3.0, 3.0), rng.uniform(-3.0, 3.0), rng.uniform(-3.0, 3.0), rng.uniform(-3.0, 3.0)];
        Srf::Corners {
            corners: [
                p3([0.0, 0.0, z[0]]),
                p3([s, 0.0, z[1]]),
                p3([0.0, s, z[2]]),
                p3([s, s, z[3]]),
            ],
        }
    }
}

/// A curve above the surfaces' footprint (x, y in `[lo, hi]`).
fn gen_curve(rng: &mut Rng, lo: f64, hi: f64, z: f64) -> Crv {
    match rng.below(4) {
        0 => {
            let n = 4 + rng.below(4) as usize;
            Crv::Curve {
                points: (0..n)
                    .map(|_| p3([rng.uniform(lo, hi), rng.uniform(lo, hi), z + rng.uniform(-1.0, 1.0)]))
                    .collect(),
            }
        }
        1 => Crv::Circle {
            center: p3([rng.uniform(lo, hi), rng.uniform(lo, hi), z]),
            radius: F(rng.uniform(0.1, (hi - lo) / 3.0)),
        },
        2 => Crv::Arc {
            center: p3([rng.uniform(lo, hi), rng.uniform(lo, hi), z]),
            radius: F(rng.uniform(0.1, (hi - lo) / 3.0)),
            start_deg: F(rng.uniform(-90.0, 90.0)),
            end_deg: F(rng.uniform(100.0, 270.0)),
        },
        _ => Crv::Segment {
            start: p3([rng.uniform(lo, hi), rng.uniform(lo, hi), z]),
            end: p3([rng.uniform(lo, hi), rng.uniform(lo, hi), z]),
        },
    }
}

/// A case of the `ordered` stream: mostly an `SmApiCreateSurfaceFromOrderedPoints` call
/// (grids of 0 to 10 rows and columns, fewer than 4 failing the fit, sometimes a point
/// short), else an offset, drop or lift on an ordered-points surface.
fn gen_ordered(rng: &mut Rng) -> In {
    if rng.chance(0.3) {
        let rows = 4 + rng.below(5);
        let columns = 4 + rng.below(5);
        let surface = Srf::Ordered {
            rows,
            columns,
            points: ordered_grid(rng, rows, columns),
        };
        return match rng.below(3) {
            0 => In::Offset {
                surface,
                distance: F(rng.uniform(-0.5, 0.5)),
            },
            1 => In::Drop {
                curve: gen_curve(rng, 0.5, rows.min(columns) as f64 - 1.5, 2.0),
                surface,
                lift: rng.chance(0.7),
            },
            _ => In::Lift {
                uv_curve: gen_curve(rng, 0.05, 0.95, 0.0),
                surface,
            },
        };
    }
    let rows = if rng.chance(0.8) { 4 + rng.below(7) } else { rng.below(4) };
    let columns = if rng.chance(0.8) { 4 + rng.below(7) } else { rng.below(4) };
    let mut points = ordered_grid(rng, rows, columns);
    if rng.chance(0.05) {
        points.pop();
    }
    In::Ordered {
        rows,
        columns,
        points,
    }
}

fn gen_case(rng: &mut Rng) -> In {
    match rng.below(5) {
        0 => {
            let rows = rng.below(8);
            let columns = rng.below(8);
            let mut points = net(rng, rows, columns);
            if rng.chance(0.1) {
                points.pop();
            }
            In::Net {
                rows,
                columns,
                points,
            }
        }
        1 => match gen_surface(rng) {
            Srf::Corners { corners } => In::Corners { corners },
            // (gen_surface makes no sphere face, torus or ordered-points surface)
            Srf::Net { .. } | Srf::SphereFace { .. } | Srf::Torus { .. } | Srf::Ordered { .. } => In::Corners {
                corners: [
                    p3(rng.point3(-20.0, 20.0)),
                    p3(rng.point3(-20.0, 20.0)),
                    p3(rng.point3(-20.0, 20.0)),
                    p3(rng.point3(-20.0, 20.0)),
                ],
            },
        },
        2 => match rng.below(5) {
            // an analytic sphere face or torus, offset inward past collapse or not
            0 => {
                let radius = rng.uniform(1.0, 20.0);
                In::Offset {
                    surface: Srf::SphereFace {
                        center: p3(rng.point3(-10.0, 10.0)),
                        radius: F(radius),
                    },
                    distance: F(radius * rng.uniform(-2.5, 1.0)),
                }
            }
            1 => {
                let minor = rng.uniform(0.5, 4.0);
                In::Offset {
                    surface: Srf::Torus {
                        center: p3(rng.point3(-10.0, 10.0)),
                        major: F(minor * rng.uniform(1.5, 6.0)),
                        minor: F(minor),
                    },
                    distance: F(minor * rng.uniform(-3.0, 1.0)),
                }
            }
            _ => In::Offset {
                surface: gen_surface(rng),
                distance: F(if rng.chance(0.05) { 0.0 } else { rng.uniform(-3.0, 3.0) }),
            },
        },
        3 => {
            let z = rng.uniform(-20.0, 20.0);
            In::Drop {
                curve: gen_curve(rng, 2.0, 28.0, z),
                surface: gen_surface(rng),
                lift: rng.chance(0.7),
            }
        }
        _ => In::Lift {
            uv_curve: gen_curve(rng, 0.05, 0.95, 0.0),
            surface: gen_surface(rng),
        },
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "primitive.api_surface_ops"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        serde_json::to_value(gen_case(rng)).ok()
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let gen_ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        let mut v = default_cases(self, &gen_ctx)?;
        // the ordered-points cases under their own names and seeds, so that each `gen`
        // case stays the one the baseline has
        let ordered_ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED_ORDERED),
            ..ctx.clone()
        };
        for mut c in ordered_ctx.generated_cases("primitive.api_surface_ops:ordered", |rng| {
            serde_json::to_value(gen_ordered(rng)).ok()
        }) {
            c.unit = self.id().to_string();
            c.name = c.name.replacen("gen", "ordered", 1);
            v.push(c);
        }
        Ok(v)
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        rust(&case.parse()?)
    }
}
