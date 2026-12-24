// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Issue #1462: caller attributes through the public fillet APIs. Each side tags its own
//! fresh body (the C++ shim with `SmLongAttribute`s, the Rust side with
//! `Brep::add_attribute`): every face (`GetFaces` order) gets id = value =
//! `ATTRIBUTE_BASE + index`, every edge (`GetEdges` order) `ATTRIBUTE_BASE + 500 + index`.
//! Then `SmApiFilletEdges`, `SmApiFilletEdgesPerEdge`, `SmApiVariableRadiusFillet`,
//! `SmApiCircularFillet` or `SmApiChamferFillet` runs, and the record compares the API
//! status, the body's counts and, per face (edge), its area (length) with the set of
//! attributes it carries, rows sorted by attributes.
//!
//! Checked against the golden of unit `blend.fillet_executive_p3`.

use super::end_to_end::status;
use crate::{HarnessError, Output};
use solidcore::blend::fillet_executive::api;
use solidcore::blend::fillet_standard_solver::p1::FilletSurfaceGeneratorType;
use solidcore::geom::attribute::{Attribute, Behavior};
use solidcore::kernel::Kernel;
use solidcore::mass::integrator::properties::{edge_length, face_area};
use solidcore::math::Vec3;
use solidcore::primitive::api_primitives as primitives;
use solidcore::topology::brep::p1;
use solidcore::topology::Brep;
use solidcore::{EntityRef, Result as SolidResult, SolidError};
use super::contract;

/// `boolean.api_brep`'s attribute ids: `ATTRIBUTE_BASE + 1000 operand + 500 kind + index`.
const ATTRIBUTE_BASE: u64 = 10007;
/// `boolean.api_brep`'s face area accuracy.
const AREA_ACCURACY: f64 = 1e-4;
/// `boolean.api_brep`'s edge length accuracy.
const LENGTH_ACCURACY: f64 = 1e-9;

/// Sorts measure rows (`measure attributes...`) as `boolean.api_brep` does: by their
/// attribute part, then by measure.
fn sort_rows(rows: &mut [Vec<f64>]) {
    rows.sort_by(|x, y| {
        let (mx, ax) = x.split_first().map_or((0.0, &[][..]), |(m, a)| (*m, a));
        let (my, ay) = y.split_first().map_or((0.0, &[][..]), |(m, a)| (*m, a));
        ax.iter()
            .zip(ay)
            .map(|(p, q)| p.total_cmp(q))
            .find(|o| o.is_ne())
            .unwrap_or_else(|| ax.len().cmp(&ay.len()))
            .then(mx.total_cmp(&my))
    });
}

/// The public fillet entry point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Api {
    /// `SmApiFilletEdges`.
    FilletEdges,
    /// `SmApiFilletEdgesPerEdge`, every edge with `radius` and the generator `xsect`.
    PerEdge,
    /// `SmApiVariableRadiusFillet` from `radius` to `radius_end`.
    VariableRadius,
    /// `SmApiCircularFillet` (every blendable edge).
    Circular,
    /// `SmApiChamferFillet` (every blendable edge).
    Chamfer,
}

impl ::serde::Serialize for Api {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Api::FilletEdges => __serializer.serialize_unit_variant("Api", 0, "fillet_edges"),
            Api::PerEdge => __serializer.serialize_unit_variant("Api", 1, "per_edge"),
            Api::VariableRadius => __serializer.serialize_unit_variant("Api", 2, "variable_radius"),
            Api::Circular => __serializer.serialize_unit_variant("Api", 3, "circular"),
            Api::Chamfer => __serializer.serialize_unit_variant("Api", 4, "chamfer"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Api {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["fillet_edges", "per_edge", "variable_radius", "circular", "chamfer"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "fillet_edges" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Api::FilletEdges)
            }
            "per_edge" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Api::PerEdge)
            }
            "variable_radius" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Api::VariableRadius)
            }
            "circular" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Api::Circular)
            }
            "chamfer" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Api::Chamfer)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// The body: `SmApiCreateBox`, `SmApiCreateCylinder`, the union / difference of two
/// boxes, or the union of a box (`a`: origin, size) with a cylinder (base centre
/// `origin`, `radius`, `height`; #1485).
#[derive(Debug, Clone)]
pub(super) enum Body {
    Box { origin: [f64; 3], size: [f64; 3] },
    Cylinder { origin: [f64; 3], radius: f64, height: f64 },
    BoxUnion { a: [[f64; 3]; 2], b: [[f64; 3]; 2] },
    BoxDifference { a: [[f64; 3]; 2], b: [[f64; 3]; 2] },
    BoxCylinderUnion { a: [[f64; 3]; 2], origin: [f64; 3], radius: f64, height: f64 },
}

impl ::serde::Serialize for Body {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Body::Box { origin, size } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Body", 0, "box", 2)?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("size", size)?;
                __state.end()
            }
            Body::Cylinder { origin, radius, height } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Body", 1, "cylinder", 3)?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("radius", radius)?;
                __state.serialize_field("height", height)?;
                __state.end()
            }
            Body::BoxUnion { a, b } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Body", 2, "box_union", 2)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Body::BoxDifference { a, b } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Body", 3, "box_difference", 2)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Body::BoxCylinderUnion { a, origin, radius, height } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Body", 4, "box_cylinder_union", 4)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("radius", radius)?;
                __state.serialize_field("height", height)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Body {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["box", "cylinder", "box_union", "box_difference", "box_cylinder_union"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "box" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["origin", "size"];
                let mut origin = None;
                let mut size = None;
                for __entry in ::serde::de::fields(__content, "struct variant Body::Box", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "size" => ::serde::de::set(&mut size, "size", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Body::Box {
                    origin: ::serde::de::required(origin, "origin")?,
                    size: ::serde::de::required(size, "size")?,
                })
            }
            "cylinder" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["origin", "radius", "height"];
                let mut origin = None;
                let mut radius = None;
                let mut height = None;
                for __entry in ::serde::de::fields(__content, "struct variant Body::Cylinder", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        "height" => ::serde::de::set(&mut height, "height", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Body::Cylinder {
                    origin: ::serde::de::required(origin, "origin")?,
                    radius: ::serde::de::required(radius, "radius")?,
                    height: ::serde::de::required(height, "height")?,
                })
            }
            "box_union" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Body::BoxUnion", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Body::BoxUnion {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "box_difference" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Body::BoxDifference", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Body::BoxDifference {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "box_cylinder_union" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["a", "origin", "radius", "height"];
                let mut a = None;
                let mut origin = None;
                let mut radius = None;
                let mut height = None;
                for __entry in ::serde::de::fields(__content, "struct variant Body::BoxCylinderUnion", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        "height" => ::serde::de::set(&mut height, "height", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Body::BoxCylinderUnion {
                    a: ::serde::de::required(a, "a")?,
                    origin: ::serde::de::required(origin, "origin")?,
                    radius: ::serde::de::required(radius, "radius")?,
                    height: ::serde::de::required(height, "height")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

fn one() -> f64 {
    1.0
}
fn circular() -> u32 {
    1
}

/// One attributed fillet case.
#[derive(Debug, Clone)]
pub(super) struct AttributedFillet {
    api: Api,
    body: Body,
    /// `SmAttributeBehaviorType` of every tag (0 copy).
    behavior: u8,
    radius: f64,
    radius_end: f64,
    /// Apis `fillet_edges` / `variable_radius`: 0 linear, 1 circular, 2 blend curve;
    /// `per_edge`: the `SmFilletSurfaceGeneratorType` (1 linear, 2 circular, 3 blend).
    xsect: u32,
    continuity: u32,
    thumbweight: f64,
    /// `GetEdges` indices (none for `circular` / `chamfer`).
    edges: Vec<usize>,
}

impl ::serde::Serialize for AttributedFillet {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("AttributedFillet", 9)?;
        __state.serialize_field("api", &self.api)?;
        __state.serialize_field("body", &self.body)?;
        __state.serialize_field("behavior", &self.behavior)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("radius_end", &self.radius_end)?;
        __state.serialize_field("xsect", &self.xsect)?;
        __state.serialize_field("continuity", &self.continuity)?;
        __state.serialize_field("thumbweight", &self.thumbweight)?;
        __state.serialize_field("edges", &self.edges)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for AttributedFillet {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["api", "body", "behavior", "radius", "radius_end", "xsect", "continuity", "thumbweight", "edges"];
        let mut api = None;
        let mut body = None;
        let mut behavior = None;
        let mut radius = None;
        let mut radius_end = None;
        let mut xsect = None;
        let mut continuity = None;
        let mut thumbweight = None;
        let mut edges = None;
        for __entry in ::serde::de::fields(__content, "struct AttributedFillet", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "api" => ::serde::de::set(&mut api, "api", __value)?,
                "body" => ::serde::de::set(&mut body, "body", __value)?,
                "behavior" => ::serde::de::set(&mut behavior, "behavior", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "radius_end" => ::serde::de::set(&mut radius_end, "radius_end", __value)?,
                "xsect" => ::serde::de::set(&mut xsect, "xsect", __value)?,
                "continuity" => ::serde::de::set(&mut continuity, "continuity", __value)?,
                "thumbweight" => ::serde::de::set(&mut thumbweight, "thumbweight", __value)?,
                "edges" => ::serde::de::set(&mut edges, "edges", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(AttributedFillet {
            api: ::serde::de::required(api, "api")?,
            body: ::serde::de::required(body, "body")?,
            behavior: behavior.unwrap_or_default(),
            radius: ::serde::de::required(radius, "radius")?,
            radius_end: radius_end.unwrap_or_default(),
            xsect: xsect.unwrap_or_else(circular),
            continuity: continuity.unwrap_or_else(circular),
            thumbweight: thumbweight.unwrap_or_else(one),
            edges: edges.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["api", "body", "behavior", "radius", "radius_end", "xsect", "continuity", "thumbweight", "edges"]))
    }
}

impl AttributedFillet {
    fn wire(&self) -> Vec<f64> {
        let api = match self.api {
            Api::FilletEdges => 0.0,
            Api::PerEdge => 1.0,
            Api::VariableRadius => 2.0,
            Api::Circular => 3.0,
            Api::Chamfer => 4.0,
        };
        let mut out = vec![api, f64::from(self.behavior)];
        let mut params = Vec::new();
        let kind = match &self.body {
            Body::Box { origin, size } => {
                params.extend(origin.iter().chain(size));
                0.0
            }
            Body::Cylinder {
                origin,
                radius,
                height,
            } => {
                params.extend(origin);
                params.extend([*radius, *height]);
                2.0
            }
            Body::BoxUnion { a, b } | Body::BoxDifference { a, b } => {
                params.extend(a.iter().chain(b).flatten());
                if matches!(self.body, Body::BoxUnion { .. }) {
                    3.0
                } else {
                    4.0
                }
            }
            Body::BoxCylinderUnion {
                a,
                origin,
                radius,
                height,
            } => {
                params.extend(a.iter().flatten());
                params.extend(origin);
                params.extend([*radius, *height]);
                5.0
            }
        };
        params.resize(contract::SOURCE_PARAMS, 0.0);
        out.push(kind);
        out.extend(params);
        out.extend([
            self.radius,
            self.radius_end,
            f64::from(self.xsect),
            f64::from(self.continuity),
            self.thumbweight,
            self.edges.len() as f64,
        ]);
        out.extend(self.edges.iter().map(|&i| i as f64));
        out
    }
}

/// `status V E F`, then the face rows and the edge rows.
fn output(values: &[f64]) -> Result<Output, HarnessError> {
    let (head, rest) = values
        .split_at_checked(4)
        .ok_or_else(|| HarnessError::new("missing status and counts"))?;
    if head.iter().any(|v| !v.is_finite() || v.fract() != 0.0) {
        return Err(HarnessError::new("invalid status/counts"));
    }
    let mut out = Output::new();
    out.ints.insert(
        "api_status_vertex_edge_face_counts".into(),
        head.iter().map(|v| *v as i64).collect(),
    );
    Ok(out.values("attributes", rest.to_vec()))
}

fn build(k: &mut Kernel, body: &Body) -> SolidResult<Brep> {
    let boxed = |k: &mut Kernel, b: &[[f64; 3]; 2]| {
        let [origin, [x, y, z]] = *b;
        primitives::create_box(k, Vec3::from(origin), x, y, z)
    };
    match body {
        Body::Box { origin, size } => {
            let [x, y, z] = *size;
            primitives::create_box(k, Vec3::from(*origin), x, y, z)
        }
        Body::Cylinder {
            origin,
            radius,
            height,
        } => primitives::create_cylinder(k, Vec3::from(*origin), *radius, *height),
        Body::BoxUnion { a, b } => {
            let (a, b) = (boxed(k, a)?, boxed(k, b)?);
            solidcore::boolean::api_brep::boolean_union(k, a, b)
        }
        Body::BoxDifference { a, b } => {
            let (a, b) = (boxed(k, a)?, boxed(k, b)?);
            solidcore::boolean::api_brep::boolean_difference(k, a, b)
        }
        Body::BoxCylinderUnion {
            a,
            origin,
            radius,
            height,
        } => {
            let a = boxed(k, a)?;
            let b = primitives::create_cylinder(k, Vec3::from(*origin), *radius, *height)?;
            solidcore::boolean::api_brep::boolean_union(k, a, b)
        }
    }
}

/// The shim's `tag`.
fn tag(b: &mut Brep, behavior: Behavior) -> SolidResult<()> {
    let faces = p1::faces(b, None)?;
    let edges = p1::edges(b, None)?;
    let tagged = faces
        .into_iter()
        .enumerate()
        .map(|(i, f)| (EntityRef::Face(f), i as u64))
        .chain(
            edges
                .into_iter()
                .enumerate()
                .map(|(i, e)| (EntityRef::Edge(e), 500 + i as u64)),
        );
    for (entity, offset) in tagged {
        let id = ATTRIBUTE_BASE + offset;
        b.add_attribute(entity, Attribute::long(id, id as i64, behavior))?;
    }
    Ok(())
}

/// The shim's `row`: `measure n` then per attribute `id behavior value users`, ascending.
fn row(b: &Brep, entity: EntityRef, measure: f64) -> Vec<f64> {
    let mut entries: Vec<[f64; 4]> = b
        .entity_attributes(entity)
        .into_iter()
        .map(|(_, a)| {
            [
                a.attribute_id() as f64,
                f64::from(a.behavior() as u8),
                a.long_value().map_or(0.0, |v| v as f64),
                a.users().len() as f64,
            ]
        })
        .collect();
    entries.sort_by(|x, y| {
        x.iter()
            .zip(y)
            .map(|(p, q)| p.total_cmp(q))
            .find(|o| o.is_ne())
            .unwrap_or(core::cmp::Ordering::Equal)
    });
    let mut out = vec![measure, entries.len() as f64];
    out.extend(entries.into_iter().flatten());
    out
}

/// The shim's `put_attributes`.
fn put_attributes(k: &Kernel, o: &mut Vec<f64>, b: &mut Brep) -> SolidResult<()> {
    let measured = |r: SolidResult<f64>| -> SolidResult<f64> {
        match r {
            Ok(v) => Ok(v),
            Err(e) if e.is_unported() => Err(e),
            Err(e) => Ok(-status(e)?),
        }
    };
    let mut face_rows = Vec::new();
    for f in p1::faces(b, None)? {
        let area = measured(face_area(k, b, f, AREA_ACCURACY))?;
        face_rows.push(row(b, EntityRef::Face(f), area));
    }
    sort_rows(&mut face_rows);
    o.push(face_rows.len() as f64);
    o.extend(face_rows.into_iter().flatten());
    let mut edge_rows = Vec::new();
    for e in p1::edges(b, None)? {
        let length = measured(edge_length(k, b, e, LENGTH_ACCURACY))?;
        edge_rows.push(row(b, EntityRef::Edge(e), length));
    }
    sort_rows(&mut edge_rows);
    o.push(edge_rows.len() as f64);
    o.extend(edge_rows.into_iter().flatten());
    Ok(())
}

fn generator(code: u32) -> SolidResult<FilletSurfaceGeneratorType> {
    Ok(match code {
        1 => FilletSurfaceGeneratorType::Linear,
        2 => FilletSurfaceGeneratorType::Circular,
        3 => FilletSurfaceGeneratorType::BlendCurve,
        _ => {
            return Err(SolidError::invalid_input(
                "harness::attributed_fillet",
                "generator type",
            ))
        }
    })
}

/// The Rust side of `input`: the body is built and tagged as the shim does, then the
/// `solidcore::blend::fillet_executive::api` entry point runs on it.
pub(super) fn rust(input: &AttributedFillet) -> Result<Output, HarnessError> {
    let wire = input.wire();
    contract::validate_attributed(&wire).map_err(|e| HarnessError::new(e.to_string()))?;
    let mut k = crate::runner_kernel();
    let mut run = || -> SolidResult<Vec<f64>> {
        let behavior = Behavior::from_code(i32::from(input.behavior))?;
        let mut body = build(&mut k, &input.body)?;
        tag(&mut body, behavior)?;
        let all = p1::edges(&body, None)?;
        let edges = input
            .edges
            .iter()
            .map(|&i| {
                all.get(i).copied().ok_or_else(|| {
                    SolidError::invalid_input("harness::attributed_fillet", "edge index")
                })
            })
            .collect::<SolidResult<Vec<_>>>()?;
        let k = &mut k;
        let result = match input.api {
            Api::FilletEdges => api::fillet_edges(
                k,
                &mut body,
                &edges,
                input.radius,
                input.xsect,
                input.continuity,
                input.thumbweight,
            ),
            Api::PerEdge => {
                let radii = vec![input.radius; edges.len()];
                let types = vec![generator(input.xsect)?; edges.len()];
                api::fillet_edges_per_edge(
                    k,
                    &mut body,
                    &edges,
                    &radii,
                    &types,
                    input.continuity,
                    input.thumbweight,
                )
            }
            Api::VariableRadius => api::variable_radius_fillet(
                k,
                &mut body,
                &edges,
                input.radius,
                input.radius_end,
                input.xsect,
                input.continuity,
            ),
            Api::Circular => api::circular_fillet(k, &mut body, input.radius),
            Api::Chamfer => api::chamfer_fillet(k, &mut body, input.radius),
        };
        let mut values = vec![match result {
            Ok(()) => 0.0,
            Err(error) => status(error)?,
        }];
        values.extend([
            p1::vertices(&body, None)?.len() as f64,
            p1::edges(&body, None)?.len() as f64,
            p1::faces(&body, None)?.len() as f64,
        ]);
        put_attributes(k, &mut values, &mut body)?;
        Ok(values)
    };
    match run() {
        Ok(values) => output(&values),
        Err(error) => {
            Output::unported(&error).ok_or_else(|| HarnessError::new(error.to_string()))
        }
    }
}
