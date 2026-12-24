// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Portable B-rep data, independent of a modelling backend: SolidCraft's native B-rep record.
//! Millimetres, radians, right-handed Z-up. See SolidCraft's docs/native-brep.md for semantics.
//! Validation checks structure and resource budgets only: counts, indices, finite numbers, knot
//! vectors, parameter ranges, topology and canonical order. It computes no geometry; the kernel
//! checks that frames are orthonormal, planes and placements not degenerate, and that the
//! geometry agrees with the topology. Neither certifies geometric validity or trust.
//!
//! The records follow SMLib's flat form (`SmBrepData`): one record per logical use, the mated
//! halves a kernel keeps at run time left for it to rebuild. Names are STEP's B-rep names; each
//! type says its SMLib counterpart and STEP entity. Curves and surfaces are unbounded: an edge's
//! bounds are its `interval`, a face's its `domain` and loops.
use serde::{Deserialize, Serialize};

/// A blend face's definition, also reachable here as `brep::blend`.
pub use crate::blend;
mod curve2;
mod footprint;
/// A body's face and edge history, also reachable here as `brep::history`.
pub use crate::history;
pub mod part;
pub mod sweep;
mod topology;
pub use curve2::Curve2;

/// The record's version, written by this crate. Version 5 adds the offset definitions
/// ([`blend::BlendDefinition::Offset`] and [`blend::BlendDefinition::BlendOffset`]); a version-4
/// reader refuses a version-5 record by its version, and a version-5 reader reads version 4 as
/// it always did.
pub const VERSION: u32 = 5;
/// The oldest version this crate reads.
pub const OLDEST_VERSION: u32 = 4;
/// The first version that carries an offset definition.
const OFFSET_VERSION: u32 = 5;
/// The most items (records, points, knots, uses) [`Brep::validate`] takes in a record that comes
/// from outside the kernel: a file, the control channel, pasted data. A record the kernel built
/// ([`Brep::validate_built`]) has no such cap. A STEP file may take more, up to [`item_limit`].
pub const MAX_ITEMS: usize = 4_000_000;
/// Bytes of STEP text one item is charged when a file raises this floor (#812).
///
/// About 0.9e6 STEP points per 100 MB, plus knots and pcurves, so 16 bytes per item puts a
/// 64 MB file on the `4_000_000` floor and a 256 MB file at `16_000_000`.
pub const ITEM_BYTES: u64 = 16;
/// The most items [`item_limit`] allows, whatever the size of the file.
pub const ITEM_LIMIT_CEILING: usize = 16_000_000;
/// The most shells, and twice that plus one the regions, a record that comes from outside the
/// kernel may have: a file, the control channel, pasted data. A record the kernel built keeps no
/// such cap ([`Brep::validate_built`]); readers that build a record from another format (STEP, the
/// CAD interchange model) use this as their own bound and say so by name.
pub const MAX_SHELLS: usize = 1024;

/// The tolerance a face's stand-in surface is fitted to, from the tolerances the record states:
/// half the least tolerance the record can state for the face. A face with its own positive,
/// finite tolerance takes the least of it and the body's, else the body's; the body's is half its
/// zone (the record's tolerance), and the fit takes half of that, so the face's edges keep room
/// within it.
#[must_use]
pub fn approximation_tolerance(face_tolerance: f64, body_tolerance: f64) -> f64 {
    let body = body_tolerance / 2.0;
    let least = if face_tolerance.is_finite() && face_tolerance > 0.0 {
        face_tolerance.min(body)
    } else {
        body
    };
    least / 2.0
}
/// Maximum number of nested geometry edges, with the root at depth zero.
pub const MAX_DEPTH: usize = 16;
/// The highest spline degree a record may carry.
pub const MAX_SPLINE_DEGREE: usize = 16;
/// Most control points one spline direction may carry.
pub const MAX_SPLINE_CONTROLS: usize = 131_072;
const TAU: f64 = std::f64::consts::TAU;

/// The item cap for a file of `file_bytes`: `file_bytes / `[`ITEM_BYTES`], but never under
/// [`MAX_ITEMS`] and never over [`ITEM_LIMIT_CEILING`]. It is the same on every machine, so a
/// file that imports on one imports on all, and it only ever grows from [`MAX_ITEMS`].
pub fn item_limit(file_bytes: u64) -> usize {
    let cap = (file_bytes / ITEM_BYTES).clamp(MAX_ITEMS as u64, ITEM_LIMIT_CEILING as u64);
    usize::try_from(cap).unwrap_or(usize::MAX)
}

/// A body (SMLib `SmBrep`, STEP `MANIFOLD_SOLID_BREP`/`BREP_WITH_VOIDS`/`SHELL_BASED_SURFACE_MODEL`).
/// Every list is in canonical order (docs/native-brep.md, "Canonical order"): a face's index
/// here is its face index everywhere, and so for edges and vertices.
#[derive(Clone, Debug, PartialEq)]
pub struct Brep {
    pub version: u32,
    /// Intersection tolerance, mm (SMLib's per-brep `XSectTol3d`).
    pub tolerance: f64,
    /// `regions[0]` is the infinite region, then the bounded regions.
    pub regions: Vec<Region>,
    pub shells: Vec<Shell>,
    pub faces: Vec<Face>,
    pub edges: Vec<Edge>,
    pub vertices: Vec<Vertex>,
}

impl ::serde::Serialize for Brep {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Brep", 7)?;
        __state.serialize_field("version", &self.version)?;
        __state.serialize_field("tolerance", &self.tolerance)?;
        __state.serialize_field("regions", &self.regions)?;
        __state.serialize_field("shells", &self.shells)?;
        __state.serialize_field("faces", &self.faces)?;
        __state.serialize_field("edges", &self.edges)?;
        __state.serialize_field("vertices", &self.vertices)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Brep {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["version", "tolerance", "regions", "shells", "faces", "edges", "vertices"];
        let mut version = None;
        let mut tolerance = None;
        let mut regions = None;
        let mut shells = None;
        let mut faces = None;
        let mut edges = None;
        let mut vertices = None;
        for __entry in ::serde::de::fields(__content, "struct Brep", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "version" => ::serde::de::set(&mut version, "version", __value)?,
                "tolerance" => ::serde::de::set(&mut tolerance, "tolerance", __value)?,
                "regions" => ::serde::de::set(&mut regions, "regions", __value)?,
                "shells" => ::serde::de::set(&mut shells, "shells", __value)?,
                "faces" => ::serde::de::set(&mut faces, "faces", __value)?,
                "edges" => ::serde::de::set(&mut edges, "edges", __value)?,
                "vertices" => ::serde::de::set(&mut vertices, "vertices", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(Brep {
            version: ::serde::de::required(version, "version")?,
            tolerance: ::serde::de::required(tolerance, "tolerance")?,
            regions: ::serde::de::required(regions, "regions")?,
            shells: ::serde::de::required(shells, "shells")?,
            faces: ::serde::de::required(faces, "faces")?,
            edges: ::serde::de::required(edges, "edges")?,
            vertices: ::serde::de::required(vertices, "vertices")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["version", "tolerance", "regions", "shells", "faces", "edges", "vertices"]))
    }
}

/// A connected volume of space (SMLib `SmRegionData`). The infinite region has no outer shell
/// and is never a void. A bounded region's `shells[0]` is its outer shell, a closed face shell;
/// the rest are inner shells. A closed shell separates two regions and is listed by both: as
/// the outer shell of the one it encloses and as an inner shell of the one around it. An open
/// shell, a wire shell or a vertex shell lies in one region and is listed by that one only.
#[derive(Clone, Debug, PartialEq)]
pub struct Region {
    pub shells: Vec<u32>,
    /// A bounded region that is empty space (a void), not material. False for the infinite region.
    pub void: bool,
}

impl ::serde::Serialize for Region {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Region", 2)?;
        __state.serialize_field("shells", &self.shells)?;
        __state.serialize_field("void", &self.void)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Region {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["shells", "void"];
        let mut shells = None;
        let mut void = None;
        for __entry in ::serde::de::fields(__content, "struct Region", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "shells" => ::serde::de::set(&mut shells, "shells", __value)?,
                "void" => ::serde::de::set(&mut void, "void", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(Region {
            shells: ::serde::de::required(shells, "shells")?,
            void: ::serde::de::required(void, "void")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["shells", "void"]))
    }
}

/// A connected boundary component (SMLib `SmShellData`; STEP `CLOSED_SHELL`/`OPEN_SHELL`,
/// `WIRE_SHELL`, `VERTEX_SHELL`). One record stands for both runtime sides of a shell.
#[derive(Clone, Debug, PartialEq)]
pub enum Shell {
    /// Connected faces, with wire edges embedded in them (`wires`, edges no face uses).
    Faces {
        faces: Vec<OrientedFace>,
        wires: Vec<u32>,
    },
    /// A connected graph of wire edges and no faces.
    Wire { edges: Vec<u32> },
    /// One isolated point.
    Vertex { vertex: u32 },
}

impl ::serde::Serialize for Shell {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Shell::Faces { faces, wires } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Shell", 3)?;
                __state.serialize_field("kind", &"faces")?;
                __state.serialize_field("faces", faces)?;
                __state.serialize_field("wires", wires)?;
                __state.end()
            }
            Shell::Wire { edges } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Shell", 2)?;
                __state.serialize_field("kind", &"wire")?;
                __state.serialize_field("edges", edges)?;
                __state.end()
            }
            Shell::Vertex { vertex } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Shell", 2)?;
                __state.serialize_field("kind", &"vertex")?;
                __state.serialize_field("vertex", vertex)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Shell {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["faces", "wire", "vertex"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum Shell", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "faces" => {
                const __FIELDS: &[&str] = &["faces", "wires"];
                let mut faces = None;
                let mut wires = None;
                for __entry in ::serde::de::fields(__content, "struct variant Shell::Faces", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "faces" => ::serde::de::set(&mut faces, "faces", __value)?,
                        "wires" => ::serde::de::set(&mut wires, "wires", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Shell::Faces {
                    faces: ::serde::de::required(faces, "faces")?,
                    wires: ::serde::de::required(wires, "wires")?,
                })
            }
            "wire" => {
                const __FIELDS: &[&str] = &["edges"];
                let mut edges = None;
                for __entry in ::serde::de::fields(__content, "struct variant Shell::Wire", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "edges" => ::serde::de::set(&mut edges, "edges", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Shell::Wire {
                    edges: ::serde::de::required(edges, "edges")?,
                })
            }
            "vertex" => {
                const __FIELDS: &[&str] = &["vertex"];
                let mut vertex = None;
                for __entry in ::serde::de::fields(__content, "struct variant Shell::Vertex", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vertex" => ::serde::de::set(&mut vertex, "vertex", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Shell::Vertex {
                    vertex: ::serde::de::required(vertex, "vertex")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// A face as one shell uses it (SMLib `SmFaceuseData`, STEP `ORIENTED_FACE`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrientedFace {
    pub face: u32,
    /// The face's normal in this shell is the natural normal (∂S/∂u × ∂S/∂v) of the surface its
    /// (u, v) are on, [`Face::parameters`]: its NURBS form when it has one. In a closed shell the
    /// normals point out of the material.
    pub forward: bool,
}

impl ::serde::Serialize for OrientedFace {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("OrientedFace", 2)?;
        __state.serialize_field("face", &self.face)?;
        __state.serialize_field("forward", &self.forward)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for OrientedFace {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["face", "forward"];
        let mut face = None;
        let mut forward = None;
        for __entry in ::serde::de::fields(__content, "struct OrientedFace", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "face" => ::serde::de::set(&mut face, "face", __value)?,
                "forward" => ::serde::de::set(&mut forward, "forward", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(OrientedFace {
            face: ::serde::de::required(face, "face")?,
            forward: ::serde::de::required(forward, "forward")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["face", "forward"]))
    }
}

/// A bounded piece of a surface (SMLib `SmFaceData`, STEP `ADVANCED_FACE`).
#[derive(Clone, Debug, PartialEq)]
pub struct Face {
    /// What the face is: its surface as the producer names it (a cylinder, a NURBS…).
    pub surface: Surface,
    /// The NURBS form the face is parameterised on, when it differs from `surface`'s own
    /// parameters: a cylinder, cone, sphere, torus or placed revolution as SMLib holds it (every
    /// SMLib analytic surface is a B-spline surface, its trims in that NURBS's parameters), and a
    /// ball patch's own net. When given, `domain` and every pcurve are in this surface's (u, v),
    /// and `surface` only says what it is; it is a `Spline` or `RationalSpline` and `surface` is a
    /// cylinder, cone, sphere, ball patch, torus or placed revolution
    /// (docs/native-brep.md, "Surfaces").
    pub nurbs: Option<Surface>,
    /// The modelled rectangle in surface parameters, `[[u0, u1], [v0, v1]]`, inside the
    /// surface's natural domain and around every loop.
    pub domain: [[f64; 2]; 2],
    /// One outer loop and any inner ones, in the producer's order (truck lists some holes
    /// first; SMLib's import puts the outer loop first, as SMLib requires). Loops are stored
    /// relative to the surface's natural normal, whatever side a shell uses: seen from that
    /// normal, the outer loop runs counter-clockwise and inner loops clockwise, which is what
    /// tells them apart. The first loop is an edge loop.
    pub loops: Vec<Loop>,
}

impl ::serde::Serialize for Face {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Face", 3 + usize::from(!Option::is_none(&self.nurbs)))?;
        __state.serialize_field("surface", &self.surface)?;
        if !Option::is_none(&self.nurbs) {
            __state.serialize_field("nurbs", &self.nurbs)?;
        }
        __state.serialize_field("domain", &self.domain)?;
        __state.serialize_field("loops", &self.loops)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Face {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["surface", "nurbs", "domain", "loops"];
        let mut surface = None;
        let mut nurbs = None;
        let mut domain = None;
        let mut loops = None;
        for __entry in ::serde::de::fields(__content, "struct Face", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "surface" => ::serde::de::set(&mut surface, "surface", __value)?,
                "nurbs" => ::serde::de::set(&mut nurbs, "nurbs", __value)?,
                "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                "loops" => ::serde::de::set(&mut loops, "loops", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(Face {
            surface: ::serde::de::required(surface, "surface")?,
            nurbs: nurbs.unwrap_or_default(),
            domain: ::serde::de::required(domain, "domain")?,
            loops: ::serde::de::required(loops, "loops")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["surface", "nurbs", "domain", "loops"]))
    }
}

/// A face boundary (SMLib `SmLoopData`; STEP `FACE_BOUND` of an `EDGE_LOOP` or `VERTEX_LOOP`).
#[derive(Clone, Debug, PartialEq)]
pub enum Loop {
    /// A closed chain of oriented edges, in traversal order (STEP `EDGE_LOOP`).
    Edges { edges: Vec<OrientedEdge> },
    /// A one-vertex loop: a pole or a collapsed boundary (STEP `VERTEX_LOOP`). Inner only.
    Vertex { vertex: u32 },
}

impl ::serde::Serialize for Loop {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Loop::Edges { edges } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Loop", 2)?;
                __state.serialize_field("kind", &"edges")?;
                __state.serialize_field("edges", edges)?;
                __state.end()
            }
            Loop::Vertex { vertex } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Loop", 2)?;
                __state.serialize_field("kind", &"vertex")?;
                __state.serialize_field("vertex", vertex)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Loop {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["edges", "vertex"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum Loop", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "edges" => {
                const __FIELDS: &[&str] = &["edges"];
                let mut edges = None;
                for __entry in ::serde::de::fields(__content, "struct variant Loop::Edges", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "edges" => ::serde::de::set(&mut edges, "edges", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Loop::Edges {
                    edges: ::serde::de::required(edges, "edges")?,
                })
            }
            "vertex" => {
                const __FIELDS: &[&str] = &["vertex"];
                let mut vertex = None;
                for __entry in ::serde::de::fields(__content, "struct variant Loop::Vertex", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "vertex" => ::serde::de::set(&mut vertex, "vertex", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Loop::Vertex {
                    vertex: ::serde::de::required(vertex, "vertex")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// One occurrence of an edge in a face's loop (SMLib `SmEUData`, one mated pair of runtime
/// edgeuses; STEP `ORIENTED_EDGE` with its `PCURVE`).
#[derive(Clone, Debug, PartialEq)]
pub struct OrientedEdge {
    pub edge: u32,
    /// The loop runs along the edge from interval min (start vertex) to max (end vertex).
    pub forward: bool,
    /// The edge in this face's (u, v), on the edge's own interval and running min → max
    /// whatever `forward` says. A seam edge has two uses on one face, each with its pcurve.
    pub pcurve: Curve2,
}

impl ::serde::Serialize for OrientedEdge {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("OrientedEdge", 3)?;
        __state.serialize_field("edge", &self.edge)?;
        __state.serialize_field("forward", &self.forward)?;
        __state.serialize_field("pcurve", &self.pcurve)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for OrientedEdge {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["edge", "forward", "pcurve"];
        let mut edge = None;
        let mut forward = None;
        let mut pcurve = None;
        for __entry in ::serde::de::fields(__content, "struct OrientedEdge", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "edge" => ::serde::de::set(&mut edge, "edge", __value)?,
                "forward" => ::serde::de::set(&mut forward, "forward", __value)?,
                "pcurve" => ::serde::de::set(&mut pcurve, "pcurve", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(OrientedEdge {
            edge: ::serde::de::required(edge, "edge")?,
            forward: ::serde::de::required(forward, "forward")?,
            pcurve: ::serde::de::required(pcurve, "pcurve")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["edge", "forward", "pcurve"]))
    }
}

/// A bounded piece of a curve (SMLib `SmEdgeData`, STEP `EDGE_CURVE`).
#[derive(Clone, Debug, PartialEq)]
pub struct Edge {
    /// What the edge is: its curve as the producer names it (a line, a circle…).
    pub curve: Curve,
    /// The NURBS form the edge is parameterised on, when it differs from `curve`'s own
    /// parameter: a circle or ellipse as SMLib holds it (every SMLib conic is a B-spline curve,
    /// the trims on it in that NURBS's parameter). When given, `interval` and the pcurves' parameter
    /// are this curve's, and `curve` only says what it is; it is a `Spline` or `RationalSpline` and
    /// `curve` is a line, circle or ellipse (docs/native-brep.md, "Curves").
    pub nurbs: Option<Curve>,
    /// The modelled interval in the edge's parameter ([`Edge::parameters`]), min < max.
    pub interval: [f64; 2],
    /// `[start, end]`, at interval min and max; equal for a closed edge.
    pub vertices: [u32; 2],
    /// mm.
    pub tolerance: f64,
    /// Every oriented edge on this edge, each once, the primary use (the first in canonical
    /// order) first and the rest in radial order: right-hand rule about the edge's direction.
    /// Empty for a wire edge.
    pub uses: Vec<EdgeUseRef>,
}

impl ::serde::Serialize for Edge {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Edge", 5 + usize::from(!Option::is_none(&self.nurbs)))?;
        __state.serialize_field("curve", &self.curve)?;
        if !Option::is_none(&self.nurbs) {
            __state.serialize_field("nurbs", &self.nurbs)?;
        }
        __state.serialize_field("interval", &self.interval)?;
        __state.serialize_field("vertices", &self.vertices)?;
        __state.serialize_field("tolerance", &self.tolerance)?;
        __state.serialize_field("uses", &self.uses)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Edge {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["curve", "nurbs", "interval", "vertices", "tolerance", "uses"];
        let mut curve = None;
        let mut nurbs = None;
        let mut interval = None;
        let mut vertices = None;
        let mut tolerance = None;
        let mut uses = None;
        for __entry in ::serde::de::fields(__content, "struct Edge", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                "nurbs" => ::serde::de::set(&mut nurbs, "nurbs", __value)?,
                "interval" => ::serde::de::set(&mut interval, "interval", __value)?,
                "vertices" => ::serde::de::set(&mut vertices, "vertices", __value)?,
                "tolerance" => ::serde::de::set(&mut tolerance, "tolerance", __value)?,
                "uses" => ::serde::de::set(&mut uses, "uses", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(Edge {
            curve: ::serde::de::required(curve, "curve")?,
            nurbs: nurbs.unwrap_or_default(),
            interval: ::serde::de::required(interval, "interval")?,
            vertices: ::serde::de::required(vertices, "vertices")?,
            tolerance: ::serde::de::required(tolerance, "tolerance")?,
            uses: ::serde::de::required(uses, "uses")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["curve", "nurbs", "interval", "vertices", "tolerance", "uses"]))
    }
}

/// Where one use of an edge sits (SMLib `SmEUData`'s radial fields): `faces[face]`,
/// `loops[loop]`, `edges[position]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct EdgeUseRef {
    pub face: u32,
    pub r#loop: u32,
    pub position: u32,
    /// Going round the edge, the radial cycle enters this use at the side on the surface's
    /// natural normal (SMLib's selected member of the mated pair). It follows from the loop
    /// convention: always `!forward` of the use it names.
    pub upper: bool,
}

impl ::serde::Serialize for EdgeUseRef {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("EdgeUseRef", 4)?;
        __state.serialize_field("face", &self.face)?;
        __state.serialize_field("loop", &self.r#loop)?;
        __state.serialize_field("position", &self.position)?;
        __state.serialize_field("upper", &self.upper)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for EdgeUseRef {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["face", "loop", "position", "upper"];
        let mut face = None;
        let mut r#loop = None;
        let mut position = None;
        let mut upper = None;
        for __entry in ::serde::de::fields(__content, "struct EdgeUseRef", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "face" => ::serde::de::set(&mut face, "face", __value)?,
                "loop" => ::serde::de::set(&mut r#loop, "loop", __value)?,
                "position" => ::serde::de::set(&mut position, "position", __value)?,
                "upper" => ::serde::de::set(&mut upper, "upper", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(EdgeUseRef {
            face: ::serde::de::required(face, "face")?,
            r#loop: ::serde::de::required(r#loop, "loop")?,
            position: ::serde::de::required(position, "position")?,
            upper: ::serde::de::required(upper, "upper")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["face", "loop", "position", "upper"]))
    }
}

/// A point (SMLib `SmVertexData`, STEP `VERTEX_POINT`).
#[derive(Clone, Debug, PartialEq)]
pub struct Vertex {
    pub point: [f64; 3],
    /// mm.
    pub tolerance: f64,
}

impl ::serde::Serialize for Vertex {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Vertex", 2)?;
        __state.serialize_field("point", &self.point)?;
        __state.serialize_field("tolerance", &self.tolerance)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Vertex {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["point", "tolerance"];
        let mut point = None;
        let mut tolerance = None;
        for __entry in ::serde::de::fields(__content, "struct Vertex", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "point" => ::serde::de::set(&mut point, "point", __value)?,
                "tolerance" => ::serde::de::set(&mut tolerance, "tolerance", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(Vertex {
            point: ::serde::de::required(point, "point")?,
            tolerance: ::serde::de::required(tolerance, "tolerance")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["point", "tolerance"]))
    }
}

/// Right-handed orthonormal frame; z = `x_axis` × `y_axis` (STEP `AXIS2_PLACEMENT_3D`).
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    pub origin: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
}

impl ::serde::Serialize for Frame {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Frame", 3)?;
        __state.serialize_field("origin", &self.origin)?;
        __state.serialize_field("x_axis", &self.x_axis)?;
        __state.serialize_field("y_axis", &self.y_axis)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Frame {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["origin", "x_axis", "y_axis"];
        let mut origin = None;
        let mut x_axis = None;
        let mut y_axis = None;
        for __entry in ::serde::de::fields(__content, "struct Frame", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                "x_axis" => ::serde::de::set(&mut x_axis, "x_axis", __value)?,
                "y_axis" => ::serde::de::set(&mut y_axis, "y_axis", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(Frame {
            origin: ::serde::de::required(origin, "origin")?,
            x_axis: ::serde::de::required(x_axis, "x_axis")?,
            y_axis: ::serde::de::required(y_axis, "y_axis")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["origin", "x_axis", "y_axis"]))
    }
}

/// Unbounded 3D curves, each with its parameter `t` (docs/native-brep.md, "Curves").
#[derive(Clone, Debug, PartialEq)]
pub enum Curve {
    /// The line through both points: `start + t * (end - start)`, t = 0 at `start` and 1 at
    /// `end` (STEP `LINE`; truck's `Line`).
    Line { start: [f64; 3], end: [f64; 3] },
    /// `origin + radius * (cos t * x + sin t * y)`, t the angle from x (STEP `CIRCLE`).
    Circle { frame: Frame, radius: f64 },
    /// `origin + radii[0] cos t * x + radii[1] sin t * y` (STEP `ELLIPSE`).
    Ellipse { frame: Frame, radii: [f64; 2] },
    /// Straight segments; segment i spans t in [i, i + 1] (STEP `POLYLINE`).
    Polyline { points: Vec<[f64; 3]> },
    /// A B-spline on its knots (STEP `B_SPLINE_CURVE_WITH_KNOTS`).
    Spline {
        knots: Vec<f64>,
        points: Vec<[f64; 3]>,
    },
    /// A NURBS curve: homogeneous `[x*w, y*w, z*w, w]` coefficients (STEP `RATIONAL_B_SPLINE_CURVE`).
    RationalSpline {
        knots: Vec<f64>,
        homogeneous: Vec<[f64; 4]>,
    },
    /// The intersection of two surfaces, traced from `leader` (a polyline or spline near it)
    /// to within `tolerance`: the procedural curve itself, exactly as its producer holds it
    /// (STEP `INTERSECTION_CURVE`). t is the leader's parameter.
    SurfaceIntersection {
        surfaces: [Box<Surface>; 2],
        leader: Box<Curve>,
        tolerance: f64,
    },
}

impl ::serde::Serialize for Curve {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Curve::Line { start, end } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Curve", 3)?;
                __state.serialize_field("kind", &"line")?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("end", end)?;
                __state.end()
            }
            Curve::Circle { frame, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Curve", 3)?;
                __state.serialize_field("kind", &"circle")?;
                __state.serialize_field("frame", frame)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            Curve::Ellipse { frame, radii } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Curve", 3)?;
                __state.serialize_field("kind", &"ellipse")?;
                __state.serialize_field("frame", frame)?;
                __state.serialize_field("radii", radii)?;
                __state.end()
            }
            Curve::Polyline { points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Curve", 2)?;
                __state.serialize_field("kind", &"polyline")?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            Curve::Spline { knots, points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Curve", 3)?;
                __state.serialize_field("kind", &"spline")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            Curve::RationalSpline { knots, homogeneous } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Curve", 3)?;
                __state.serialize_field("kind", &"rational_spline")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("homogeneous", homogeneous)?;
                __state.end()
            }
            Curve::SurfaceIntersection { surfaces, leader, tolerance } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Curve", 4)?;
                __state.serialize_field("kind", &"surface_intersection")?;
                __state.serialize_field("surfaces", surfaces)?;
                __state.serialize_field("leader", leader)?;
                __state.serialize_field("tolerance", tolerance)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Curve {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["line", "circle", "ellipse", "polyline", "spline", "rational_spline", "surface_intersection"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum Curve", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "line" => {
                const __FIELDS: &[&str] = &["start", "end"];
                let mut start = None;
                let mut end = None;
                for __entry in ::serde::de::fields(__content, "struct variant Curve::Line", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Curve::Line {
                    start: ::serde::de::required(start, "start")?,
                    end: ::serde::de::required(end, "end")?,
                })
            }
            "circle" => {
                const __FIELDS: &[&str] = &["frame", "radius"];
                let mut frame = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant Curve::Circle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "frame" => ::serde::de::set(&mut frame, "frame", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Curve::Circle {
                    frame: ::serde::de::required(frame, "frame")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "ellipse" => {
                const __FIELDS: &[&str] = &["frame", "radii"];
                let mut frame = None;
                let mut radii = None;
                for __entry in ::serde::de::fields(__content, "struct variant Curve::Ellipse", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "frame" => ::serde::de::set(&mut frame, "frame", __value)?,
                        "radii" => ::serde::de::set(&mut radii, "radii", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Curve::Ellipse {
                    frame: ::serde::de::required(frame, "frame")?,
                    radii: ::serde::de::required(radii, "radii")?,
                })
            }
            "polyline" => {
                const __FIELDS: &[&str] = &["points"];
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant Curve::Polyline", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Curve::Polyline {
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "spline" => {
                const __FIELDS: &[&str] = &["knots", "points"];
                let mut knots = None;
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant Curve::Spline", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Curve::Spline {
                    knots: ::serde::de::required(knots, "knots")?,
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "rational_spline" => {
                const __FIELDS: &[&str] = &["knots", "homogeneous"];
                let mut knots = None;
                let mut homogeneous = None;
                for __entry in ::serde::de::fields(__content, "struct variant Curve::RationalSpline", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "homogeneous" => ::serde::de::set(&mut homogeneous, "homogeneous", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Curve::RationalSpline {
                    knots: ::serde::de::required(knots, "knots")?,
                    homogeneous: ::serde::de::required(homogeneous, "homogeneous")?,
                })
            }
            "surface_intersection" => {
                const __FIELDS: &[&str] = &["surfaces", "leader", "tolerance"];
                let mut surfaces = None;
                let mut leader = None;
                let mut tolerance = None;
                for __entry in ::serde::de::fields(__content, "struct variant Curve::SurfaceIntersection", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "surfaces" => ::serde::de::set(&mut surfaces, "surfaces", __value)?,
                        "leader" => ::serde::de::set(&mut leader, "leader", __value)?,
                        "tolerance" => ::serde::de::set(&mut tolerance, "tolerance", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Curve::SurfaceIntersection {
                    surfaces: ::serde::de::required(surfaces, "surfaces")?,
                    leader: ::serde::de::required(leader, "leader")?,
                    tolerance: ::serde::de::required(tolerance, "tolerance")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// Unbounded surfaces, each with its (u, v) (docs/native-brep.md, "Surfaces"). Natural
/// normals are ∂S/∂u × ∂S/∂v.
#[derive(Clone, Debug, PartialEq)]
pub enum Surface {
    /// `origin + u * u_axis + v * v_axis` (STEP `PLANE`).
    Plane {
        origin: [f64; 3],
        u_axis: [f64; 3],
        v_axis: [f64; 3],
    },
    /// `origin + u * (u_point - origin) + v * (v_point - origin)`: the plane through three points,
    /// as its producer holds them (axes worked out from them would round; truck's `Plane`).
    PlaneThrough {
        origin: [f64; 3],
        u_point: [f64; 3],
        v_point: [f64; 3],
    },
    /// `origin + v z + radius (cos u x + sin u y)`: u the angle, v the height (STEP
    /// `CYLINDRICAL_SURFACE`).
    Cylinder { frame: Frame, radius: f64 },
    /// `origin + v z + r(v) (cos u x + sin u y)`, `r(v) = radius_at_origin + v tan(half_angle)`,
    /// on the side of the apex where r(v) ≥ 0: above it for a positive half angle, below it for
    /// a negative one (a cone narrowing along z, as SMLib makes them) (STEP `CONICAL_SURFACE`).
    /// Its half angle is at least 10⁻¹² unless the face carries its NURBS form, which is then
    /// the face's geometry (a cone narrower than that, its apex past 10¹² radii).
    Cone {
        frame: Frame,
        radius_at_origin: f64,
        half_angle: f64,
    },
    /// `origin + radius (cos v (cos u x + sin u y) + sin v z)`: u the longitude, v the latitude
    /// in [-π/2, π/2] (STEP `SPHERICAL_SURFACE`).
    Sphere { frame: Frame, radius: f64 },
    /// `origin + (R + r cos w)(cos u x + sin u y) + r sin w z`, `w = v + tube_start`: u the
    /// longitude, v the meridian angle measured from `tube_start` (radians; 0, the outer equator,
    /// in STEP `TOROIDAL_SURFACE` and older records). The tube start is the tube's own reference,
    /// as the frame's x axis is the longitude's: a face's form starts its tube on a quarter line
    /// from there (`form`). A ring torus (`major_radius > minor_radius`) unless the face carries
    /// its NURBS form, which is then the face's geometry (a tube that reaches the axis).
    Torus {
        frame: Frame,
        major_radius: f64,
        minor_radius: f64,
        tube_start: f64,
    },
    /// A rational patch on the sphere of `center` and `radius`: the corner of three equal rounds as
    /// SMLib holds it (`SmBallPatch`). It has no (u, v) of its own: the face's `nurbs` is the patch,
    /// and this says it lies on that sphere, whose offsets are exact and collapse at its centre.
    BallPatch { center: [f64; 3], radius: f64 },
    /// A tensor-product B-spline: `points[i][j]`, i along u (STEP `B_SPLINE_SURFACE_WITH_KNOTS`).
    Spline {
        u_knots: Vec<f64>,
        v_knots: Vec<f64>,
        points: Vec<Vec<[f64; 3]>>,
    },
    /// A NURBS surface: homogeneous `[x*w, y*w, z*w, w]` coefficients.
    RationalSpline {
        u_knots: Vec<f64>,
        v_knots: Vec<f64>,
        homogeneous: Vec<Vec<[f64; 4]>>,
    },
    /// `profile` revolved about `origin` and unit `axis` (right-hand rule), then mapped by the
    /// column-major affine `matrix`: the revolution exactly as its producer holds it, nothing
    /// baked into the profile (truck's `RevolutedCurve` under a `Processor`). When `forward`,
    /// u is the profile's parameter and v the angle in [0, 2π); otherwise u and v swap (u the
    /// angle, v the profile's), which reverses the natural normal.
    PlacedRevolution {
        profile: Box<Curve>,
        origin: [f64; 3],
        axis: [f64; 3],
        matrix: [[f64; 4]; 4],
        forward: bool,
    },
    /// A blend by its definition: a procedural blend's definition S, or a round of an exact
    /// class's ([`blend::BlendDefinition`]). It has no (u, v) of its own: the face's `nurbs` is
    /// its net B, certified within the definition's bound of S (an exact round's net is S), and
    /// the face's (u, v) are the net's. The kernel rebuilds the definition and certifies the net
    /// again before the face is an operand. An offset sheet (a definition of `S + d n`) and an
    /// offset of a blend by its definition are blends too.
    Blend {
        definition: Box<blend::BlendDefinition>,
    },
    /// A screw-swept wall by its definition ([`sweep::SweepDefinition`]): a thread's flank or a
    /// coil, the profile carried by a screw motion. It has no (u, v) of its own: the face's
    /// `nurbs` is its net, which the kernel certifies within its bound of the definition, and the
    /// face's (u, v) are the net's, which the definition's map takes to its own. The kernel
    /// rebuilds the definition and certifies the net again before the face is an operand.
    Sweep {
        definition: Box<sweep::SweepDefinition>,
    },
}

impl ::serde::Serialize for Surface {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Surface::Plane { origin, u_axis, v_axis } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 4)?;
                __state.serialize_field("kind", &"plane")?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("u_axis", u_axis)?;
                __state.serialize_field("v_axis", v_axis)?;
                __state.end()
            }
            Surface::PlaneThrough { origin, u_point, v_point } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 4)?;
                __state.serialize_field("kind", &"plane_through")?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("u_point", u_point)?;
                __state.serialize_field("v_point", v_point)?;
                __state.end()
            }
            Surface::Cylinder { frame, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 3)?;
                __state.serialize_field("kind", &"cylinder")?;
                __state.serialize_field("frame", frame)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            Surface::Cone { frame, radius_at_origin, half_angle } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 4)?;
                __state.serialize_field("kind", &"cone")?;
                __state.serialize_field("frame", frame)?;
                __state.serialize_field("radius_at_origin", radius_at_origin)?;
                __state.serialize_field("half_angle", half_angle)?;
                __state.end()
            }
            Surface::Sphere { frame, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 3)?;
                __state.serialize_field("kind", &"sphere")?;
                __state.serialize_field("frame", frame)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            Surface::Torus { frame, major_radius, minor_radius, tube_start } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 4 + usize::from(!is_zero(tube_start)))?;
                __state.serialize_field("kind", &"torus")?;
                __state.serialize_field("frame", frame)?;
                __state.serialize_field("major_radius", major_radius)?;
                __state.serialize_field("minor_radius", minor_radius)?;
                if !is_zero(tube_start) {
                    __state.serialize_field("tube_start", tube_start)?;
                }
                __state.end()
            }
            Surface::BallPatch { center, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 3)?;
                __state.serialize_field("kind", &"ball_patch")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            Surface::Spline { u_knots, v_knots, points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 4)?;
                __state.serialize_field("kind", &"spline")?;
                __state.serialize_field("u_knots", u_knots)?;
                __state.serialize_field("v_knots", v_knots)?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            Surface::RationalSpline { u_knots, v_knots, homogeneous } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 4)?;
                __state.serialize_field("kind", &"rational_spline")?;
                __state.serialize_field("u_knots", u_knots)?;
                __state.serialize_field("v_knots", v_knots)?;
                __state.serialize_field("homogeneous", homogeneous)?;
                __state.end()
            }
            Surface::PlacedRevolution { profile, origin, axis, matrix, forward } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 6)?;
                __state.serialize_field("kind", &"placed_revolution")?;
                __state.serialize_field("profile", profile)?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("axis", axis)?;
                __state.serialize_field("matrix", matrix)?;
                __state.serialize_field("forward", forward)?;
                __state.end()
            }
            Surface::Blend { definition } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 2)?;
                __state.serialize_field("kind", &"blend")?;
                __state.serialize_field("definition", definition)?;
                __state.end()
            }
            Surface::Sweep { definition } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Surface", 2)?;
                __state.serialize_field("kind", &"sweep")?;
                __state.serialize_field("definition", definition)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Surface {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["plane", "plane_through", "cylinder", "cone", "sphere", "torus", "ball_patch", "spline", "rational_spline", "placed_revolution", "blend", "sweep"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum Surface", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "plane" => {
                const __FIELDS: &[&str] = &["origin", "u_axis", "v_axis"];
                let mut origin = None;
                let mut u_axis = None;
                let mut v_axis = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::Plane", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "u_axis" => ::serde::de::set(&mut u_axis, "u_axis", __value)?,
                        "v_axis" => ::serde::de::set(&mut v_axis, "v_axis", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::Plane {
                    origin: ::serde::de::required(origin, "origin")?,
                    u_axis: ::serde::de::required(u_axis, "u_axis")?,
                    v_axis: ::serde::de::required(v_axis, "v_axis")?,
                })
            }
            "plane_through" => {
                const __FIELDS: &[&str] = &["origin", "u_point", "v_point"];
                let mut origin = None;
                let mut u_point = None;
                let mut v_point = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::PlaneThrough", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "u_point" => ::serde::de::set(&mut u_point, "u_point", __value)?,
                        "v_point" => ::serde::de::set(&mut v_point, "v_point", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::PlaneThrough {
                    origin: ::serde::de::required(origin, "origin")?,
                    u_point: ::serde::de::required(u_point, "u_point")?,
                    v_point: ::serde::de::required(v_point, "v_point")?,
                })
            }
            "cylinder" => {
                const __FIELDS: &[&str] = &["frame", "radius"];
                let mut frame = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::Cylinder", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "frame" => ::serde::de::set(&mut frame, "frame", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::Cylinder {
                    frame: ::serde::de::required(frame, "frame")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "cone" => {
                const __FIELDS: &[&str] = &["frame", "radius_at_origin", "half_angle"];
                let mut frame = None;
                let mut radius_at_origin = None;
                let mut half_angle = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::Cone", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "frame" => ::serde::de::set(&mut frame, "frame", __value)?,
                        "radius_at_origin" => ::serde::de::set(&mut radius_at_origin, "radius_at_origin", __value)?,
                        "half_angle" => ::serde::de::set(&mut half_angle, "half_angle", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::Cone {
                    frame: ::serde::de::required(frame, "frame")?,
                    radius_at_origin: ::serde::de::required(radius_at_origin, "radius_at_origin")?,
                    half_angle: ::serde::de::required(half_angle, "half_angle")?,
                })
            }
            "sphere" => {
                const __FIELDS: &[&str] = &["frame", "radius"];
                let mut frame = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::Sphere", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "frame" => ::serde::de::set(&mut frame, "frame", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::Sphere {
                    frame: ::serde::de::required(frame, "frame")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "torus" => {
                const __FIELDS: &[&str] = &["frame", "major_radius", "minor_radius", "tube_start"];
                let mut frame = None;
                let mut major_radius = None;
                let mut minor_radius = None;
                let mut tube_start = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::Torus", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "frame" => ::serde::de::set(&mut frame, "frame", __value)?,
                        "major_radius" => ::serde::de::set(&mut major_radius, "major_radius", __value)?,
                        "minor_radius" => ::serde::de::set(&mut minor_radius, "minor_radius", __value)?,
                        "tube_start" => ::serde::de::set(&mut tube_start, "tube_start", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::Torus {
                    frame: ::serde::de::required(frame, "frame")?,
                    major_radius: ::serde::de::required(major_radius, "major_radius")?,
                    minor_radius: ::serde::de::required(minor_radius, "minor_radius")?,
                    tube_start: tube_start.unwrap_or_default(),
                })
            }
            "ball_patch" => {
                const __FIELDS: &[&str] = &["center", "radius"];
                let mut center = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::BallPatch", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::BallPatch {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "spline" => {
                const __FIELDS: &[&str] = &["u_knots", "v_knots", "points"];
                let mut u_knots = None;
                let mut v_knots = None;
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::Spline", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "u_knots" => ::serde::de::set(&mut u_knots, "u_knots", __value)?,
                        "v_knots" => ::serde::de::set(&mut v_knots, "v_knots", __value)?,
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::Spline {
                    u_knots: ::serde::de::required(u_knots, "u_knots")?,
                    v_knots: ::serde::de::required(v_knots, "v_knots")?,
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "rational_spline" => {
                const __FIELDS: &[&str] = &["u_knots", "v_knots", "homogeneous"];
                let mut u_knots = None;
                let mut v_knots = None;
                let mut homogeneous = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::RationalSpline", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "u_knots" => ::serde::de::set(&mut u_knots, "u_knots", __value)?,
                        "v_knots" => ::serde::de::set(&mut v_knots, "v_knots", __value)?,
                        "homogeneous" => ::serde::de::set(&mut homogeneous, "homogeneous", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::RationalSpline {
                    u_knots: ::serde::de::required(u_knots, "u_knots")?,
                    v_knots: ::serde::de::required(v_knots, "v_knots")?,
                    homogeneous: ::serde::de::required(homogeneous, "homogeneous")?,
                })
            }
            "placed_revolution" => {
                const __FIELDS: &[&str] = &["profile", "origin", "axis", "matrix", "forward"];
                let mut profile = None;
                let mut origin = None;
                let mut axis = None;
                let mut matrix = None;
                let mut forward = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::PlacedRevolution", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "profile" => ::serde::de::set(&mut profile, "profile", __value)?,
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "axis" => ::serde::de::set(&mut axis, "axis", __value)?,
                        "matrix" => ::serde::de::set(&mut matrix, "matrix", __value)?,
                        "forward" => ::serde::de::set(&mut forward, "forward", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::PlacedRevolution {
                    profile: ::serde::de::required(profile, "profile")?,
                    origin: ::serde::de::required(origin, "origin")?,
                    axis: ::serde::de::required(axis, "axis")?,
                    matrix: ::serde::de::required(matrix, "matrix")?,
                    forward: ::serde::de::required(forward, "forward")?,
                })
            }
            "blend" => {
                const __FIELDS: &[&str] = &["definition"];
                let mut definition = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::Blend", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "definition" => ::serde::de::set(&mut definition, "definition", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::Blend {
                    definition: ::serde::de::required(definition, "definition")?,
                })
            }
            "sweep" => {
                const __FIELDS: &[&str] = &["definition"];
                let mut definition = None;
                for __entry in ::serde::de::fields(__content, "struct variant Surface::Sweep", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "definition" => ::serde::de::set(&mut definition, "definition", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Surface::Sweep {
                    definition: ::serde::de::required(definition, "definition")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// Why a record is refused.
#[derive(Clone, Debug)]
pub struct Invalid(pub &'static str);

// Written by hand so cad-values keeps serde as its only dependency; the message is the one the
// record gave.
impl std::fmt::Display for Invalid {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "portable B-rep: {}", self.0)
    }
}

impl std::error::Error for Invalid {}

/// A record check's result.
pub type Result<T> = std::result::Result<T, Invalid>;

/// `Ok` if `condition` holds, else [`Invalid`] with `message`.
pub fn require(condition: bool, message: &'static str) -> Result<()> {
    if condition {
        Ok(())
    } else {
        Err(Invalid(message))
    }
}

/// The items counted so far and the most allowed, shared by the checks of one input.
/// `overflowed` is the total that first passed the cap.
#[derive(Debug)]
pub struct Budget {
    used: usize,
    limit: usize,
    /// Whether the counts of a record's own structure are capped too: its shells and regions.
    /// True for a record that comes from outside the kernel; a record the kernel built is bounded
    /// by the inputs it came from ([`Brep::validate_built`]).
    caps: bool,
    /// The running total that first passed `limit`, or [`usize::MAX`] when that addition
    /// overflowed. Unset until an add fails. [`Brep::validate`] ignores it.
    overflowed: Option<usize>,
}
impl Budget {
    /// The budget of a record from outside the kernel: [`MAX_ITEMS`].
    pub fn input() -> Budget {
        Budget::capped(MAX_ITEMS)
    }

    fn capped(limit: usize) -> Budget {
        Budget {
            used: 0,
            limit,
            caps: true,
            overflowed: None,
        }
    }

    /// The budget of a record the kernel built in memory: no item budget, and no cap on the
    /// counts of its own structure.
    fn built() -> Budget {
        Budget {
            used: 0,
            limit: usize::MAX,
            caps: false,
            overflowed: None,
        }
    }

    fn add(&mut self, n: usize) -> Result<()> {
        let Some(sum) = self.used.checked_add(n) else {
            self.overflowed = Some(usize::MAX);
            return Err(Invalid("item budget"));
        };
        self.used = sum;
        if sum > self.limit {
            self.overflowed = Some(sum);
            Err(Invalid("item budget"))
        } else {
            Ok(())
        }
    }
}
fn numbers(values: impl IntoIterator<Item = f64>) -> Result<()> {
    require(
        values.into_iter().all(|v| v.is_finite() && v.abs() <= 1e12),
        "non-finite or excessive coordinate",
    )
}
fn points<const N: usize>(values: &[[f64; N]], budget: &mut Budget) -> Result<()> {
    budget.add(values.len())?;
    numbers(values.iter().flatten().copied())
}
fn knots(values: &[f64], count: usize, budget: &mut Budget) -> Result<()> {
    budget.add(values.len())?;
    numbers(values.iter().copied())?;
    let degree = values
        .len()
        .checked_sub(count.saturating_add(1))
        .ok_or(Invalid("spline degree"))?;
    require(
        (2..=MAX_SPLINE_CONTROLS).contains(&count)
            && (1..=MAX_SPLINE_DEGREE).contains(&degree)
            && degree < count,
        "spline degree or size",
    )?;
    require(
        values.windows(2).all(|w| w.first() <= w.get(1)),
        "unordered knots",
    )?;
    require(
        values.get(degree) < values.get(count),
        "empty spline domain",
    )?;
    // No knot may have multiplicity greater than degree + 1.
    let mut run = 1;
    for pair in values.windows(2) {
        run = if pair.first() == pair.get(1) {
            run + 1
        } else {
            1
        };
        require(run <= degree + 1, "knot multiplicity")?;
    }
    Ok(())
}
fn weights(values: &[[f64; 4]]) -> Result<()> {
    require(
        values.iter().all(|p| p.get(3).is_some_and(|w| *w >= 1e-12)),
        "non-positive rational weight",
    )
}
fn grid<const N: usize>(
    u: &[f64],
    v: &[f64],
    rows: &[Vec<[f64; N]>],
    budget: &mut Budget,
) -> Result<()> {
    let columns = rows.first().map_or(0, Vec::len);
    knots(u, rows.len(), budget)?;
    knots(v, columns, budget)?;
    for row in rows {
        require(row.len() == columns, "ragged surface")?;
        points(row, budget)?;
    }
    Ok(())
}
/// A frame's numbers. That its axes are orthonormal is the kernel's check.
fn frame(f: &Frame, budget: &mut Budget) -> Result<()> {
    points(&[f.origin, f.x_axis, f.y_axis], budget)
}
/// A field left out of a record where it is zero (its default). By reference: serde's
/// `skip_serializing_if` passes one.
#[allow(clippy::trivially_copy_pass_by_ref)]
fn is_zero(x: &f64) -> bool {
    *x == 0.0
}
fn radius(r: f64) -> Result<()> {
    require(r.is_finite() && (1e-12..=1e12).contains(&r), "radius")
}
/// A tolerance in mm.
fn tolerance(t: f64) -> Result<()> {
    require(t.is_finite() && t > 0. && t <= 1e3, "tolerance")
}

/// A parameter's natural range: periodic with period 2π, or between two bounds (infinite for
/// an unbounded direction).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Natural {
    Periodic,
    Range(f64, f64),
}
/// The natural range of an unbounded direction.
pub const UNBOUNDED: Natural = Natural::Range(f64::NEG_INFINITY, f64::INFINITY);

/// The active interval of a spline's knots (already validated): `[knots[degree], knots[count]]`
/// for `count` control points.
pub fn knot_domain(k: &[f64], count: usize) -> Natural {
    let degree = k.len().saturating_sub(count + 1);
    match (k.get(degree), k.get(count)) {
        (Some(a), Some(b)) => Natural::Range(*a, *b),
        _ => Natural::Range(0., 0.),
    }
}
fn curve_natural(c: &Curve) -> Natural {
    match c {
        Curve::Line { .. } => UNBOUNDED,
        Curve::Circle { .. } | Curve::Ellipse { .. } => Natural::Periodic,
        Curve::Polyline { points } => Natural::Range(0., points.len().saturating_sub(1) as f64),
        Curve::Spline { knots, points } => knot_domain(knots, points.len()),
        Curve::RationalSpline { knots, homogeneous } => knot_domain(knots, homogeneous.len()),
        Curve::SurfaceIntersection { leader, .. } => curve_natural(leader),
    }
}
/// The natural ranges of the (u, v) a face's domain and pcurves are on, [`Face::parameters`]:
/// a plane's or a spline's. Other surfaces are labels whose (u, v) are their NURBS form's, which
/// validation requires; their natural ranges are the kernel's (a cone's apex is computed).
fn parameter_natural(s: &Surface) -> Result<[Natural; 2]> {
    match s {
        Surface::Plane { .. } | Surface::PlaneThrough { .. } => Ok([UNBOUNDED; 2]),
        Surface::Spline {
            u_knots,
            v_knots,
            points,
        } => Ok([
            knot_domain(u_knots, points.len()),
            knot_domain(v_knots, points.first().map_or(0, Vec::len)),
        ]),
        Surface::RationalSpline {
            u_knots,
            v_knots,
            homogeneous,
        } => Ok([
            knot_domain(u_knots, homogeneous.len()),
            knot_domain(v_knots, homogeneous.first().map_or(0, Vec::len)),
        ]),
        _ => Err(Invalid("a face's parameters on a surface without its own")),
    }
}
impl Curve {
    /// The range of `t`. Call on a validated record.
    pub fn natural(&self) -> Natural {
        curve_natural(self)
    }
}

/// The structure of one curve record from outside the kernel, as [`Brep::validate`] checks an
/// edge's, counted against `budget`.
pub fn check_curve(c: &Curve, budget: &mut Budget) -> Result<()> {
    curve(c, 0, budget)
}

/// The structure of one surface record from outside the kernel, as [`Brep::validate`] checks a
/// face's, counted against `budget`.
pub fn check_surface(s: &Surface, budget: &mut Budget) -> Result<()> {
    surface(s, 0, budget)
}

/// The structure of one pcurve record from outside the kernel, as [`Brep::validate`] checks an
/// oriented edge's, counted against `budget`.
pub fn check_curve2(c: &Curve2, budget: &mut Budget) -> Result<()> {
    curve2::curve2(c, budget)
}

/// `[min, max]` is a parameter interval inside `natural`, as [`Brep::validate`] checks an edge's
/// and a face's: finite, min < max, and at most one turn long where periodic.
pub fn check_interval(r: &[f64; 2], natural: Natural) -> Result<()> {
    interval(r, natural)
}

/// `[min, max]`: finite, min < max, inside `natural` (at most one turn long where periodic).
fn interval(r: &[f64; 2], natural: Natural) -> Result<()> {
    numbers(*r)?;
    require(r[0] < r[1], "empty parameter interval")?;
    match natural {
        Natural::Periodic => {
            let slack = 1e-12 * (1. + r[0].abs().max(r[1].abs()));
            require(
                r[1] - r[0] <= TAU + slack,
                "parameter interval exceeds one turn",
            )
        }
        Natural::Range(a, b) => require(
            a <= r[0] && r[1] <= b,
            "parameter interval outside the natural domain",
        ),
    }
}

fn curve(c: &Curve, depth: usize, budget: &mut Budget) -> Result<()> {
    require(depth <= MAX_DEPTH, "geometry depth")?;
    budget.add(1)?;
    match c {
        Curve::Line { start, end } => {
            points(&[*start, *end], budget)?;
            require(start != end, "collapsed line")
        }
        Curve::Circle {
            frame: f,
            radius: r,
        } => {
            frame(f, budget)?;
            radius(*r)
        }
        Curve::Ellipse { frame: f, radii } => {
            frame(f, budget)?;
            radii.iter().try_for_each(|r| radius(*r))
        }
        Curve::Polyline { points: p } => {
            require(p.len() >= 2, "empty polyline")?;
            points(p, budget)?;
            require(
                p.windows(2).all(|p| p.first() != p.get(1)),
                "collapsed polyline segment",
            )
        }
        Curve::Spline {
            knots: k,
            points: p,
        } => {
            knots(k, p.len(), budget)?;
            points(p, budget)
        }
        Curve::RationalSpline {
            knots: k,
            homogeneous: p,
        } => {
            knots(k, p.len(), budget)?;
            points(p, budget)?;
            weights(p)
        }
        Curve::SurfaceIntersection {
            surfaces,
            leader,
            tolerance,
        } => {
            require(
                tolerance.is_finite() && (0.0..=1e3).contains(tolerance),
                "intersection tolerance",
            )?;
            for s in surfaces {
                surface(s, depth + 1, budget)?;
            }
            // The leader is only a starting guess for the trace: its knots are the producer's,
            // and a traced polyline may repeat a point.
            require(depth < MAX_DEPTH, "geometry depth")?;
            budget.add(1)?;
            match &**leader {
                Curve::Polyline { points: p } => {
                    require(p.len() >= 2, "empty intersection leader")?;
                    points(p, budget)
                }
                Curve::Spline {
                    knots: k,
                    points: p,
                } => {
                    knots(k, p.len(), budget)?;
                    points(p, budget)
                }
                _ => Err(Invalid("intersection leader")),
            }
        }
    }
}
/// A face's own surface: as [`surface`], except that a cone or torus label, which a face always
/// carries with its NURBS form (the form is the face's geometry and the label a proved name for
/// it), may be degenerate: a cone of half angle under 10⁻¹² (its apex past 10¹² radii) and a
/// torus whose tube reaches its axis (`major_radius <= minor_radius`). A bare cone or torus,
/// with no form to compute from, keeps [`surface`]'s limits.
fn face_label(s: &Surface, budget: &mut Budget) -> Result<()> {
    match s {
        Surface::Cone {
            frame: f,
            radius_at_origin,
            half_angle,
        } => {
            budget.add(1)?;
            frame(f, budget)?;
            numbers([*radius_at_origin, *half_angle])?;
            require(
                *radius_at_origin >= 0. && half_angle.abs() < std::f64::consts::FRAC_PI_2,
                "cone dimensions",
            )
        }
        Surface::Torus {
            frame: f,
            major_radius,
            minor_radius,
            tube_start,
        } => {
            budget.add(1)?;
            frame(f, budget)?;
            radius(*major_radius)?;
            radius(*minor_radius)?;
            require(
                tube_start.is_finite() && tube_start.abs() <= std::f64::consts::TAU,
                "torus tube start",
            )
        }
        _ => surface(s, 0, budget),
    }
}

fn surface(s: &Surface, depth: usize, budget: &mut Budget) -> Result<()> {
    require(depth <= MAX_DEPTH, "geometry depth")?;
    budget.add(1)?;
    match s {
        Surface::Plane {
            origin,
            u_axis,
            v_axis,
        } => {
            points(&[*origin, *u_axis, *v_axis], budget)?;
            Ok(())
        }
        Surface::PlaneThrough {
            origin,
            u_point,
            v_point,
        } => points(&[*origin, *u_point, *v_point], budget),
        Surface::Cylinder {
            frame: f,
            radius: r,
        }
        | Surface::Sphere {
            frame: f,
            radius: r,
        } => {
            frame(f, budget)?;
            radius(*r)
        }
        Surface::Cone {
            frame: f,
            radius_at_origin,
            half_angle,
        } => {
            frame(f, budget)?;
            numbers([*radius_at_origin, *half_angle])?;
            require(
                *radius_at_origin >= 0.
                    && half_angle.abs() >= 1e-12
                    && half_angle.abs() < std::f64::consts::FRAC_PI_2,
                "cone dimensions",
            )
        }
        Surface::Torus {
            frame: f,
            major_radius,
            minor_radius,
            tube_start,
        } => {
            frame(f, budget)?;
            radius(*major_radius)?;
            radius(*minor_radius)?;
            require(
                tube_start.is_finite() && tube_start.abs() <= std::f64::consts::TAU,
                "torus tube start",
            )?;
            require(major_radius > minor_radius, "ring torus radii")
        }
        Surface::BallPatch { center, radius: r } => {
            points(&[*center], budget)?;
            radius(*r)
        }
        Surface::Spline {
            u_knots,
            v_knots,
            points: p,
        } => grid(u_knots, v_knots, p, budget),
        Surface::RationalSpline {
            u_knots,
            v_knots,
            homogeneous: p,
        } => {
            grid(u_knots, v_knots, p, budget)?;
            for row in p {
                weights(row)?;
            }
            Ok(())
        }
        Surface::PlacedRevolution {
            profile,
            origin,
            axis,
            matrix,
            ..
        } => {
            points(&[*origin, *axis], budget)?;
            points(matrix, budget)?;
            curve(profile, depth + 1, budget)
        }
        Surface::Blend { definition } => {
            definition.validate().map_err(|e| Invalid(e.reason))?;
            budget.add(definition.items())
        }
        Surface::Sweep { definition } => definition.validate(budget),
    }
}

impl Edge {
    /// The curve the edge's parameter is on: its NURBS form when it has one, else its curve.
    /// Everything that evaluates the edge at a parameter goes through this, with `interval`.
    pub fn parameters(&self) -> &Curve {
        self.nurbs.as_ref().unwrap_or(&self.curve)
    }
}

impl Face {
    /// The surface the face's (u, v) are on: its NURBS form when it has one, else its surface.
    /// Everything that evaluates the face's domain or pcurves goes through this.
    pub fn parameters(&self) -> &Surface {
        self.nurbs.as_ref().unwrap_or(&self.surface)
    }
}

impl Brep {
    /// Validate portable structure without calling a kernel or evaluating geometry: resource
    /// budgets, geometry records, parameter ranges, references, loops, regions, every edge's
    /// list of uses and the canonical order. Computes nothing: that frames are orthonormal and
    /// planes and placements not degenerate, watertightness, that edges lie on their surfaces and
    /// that pcurves lift onto their edges are the kernel's checks.
    ///
    /// For a record from outside the kernel (a file, the control channel, pasted data): it is
    /// refused past [`MAX_ITEMS`] items, so hostile input is bounded before anything walks it.
    /// [`Self::validate_file`] raises that cap when the file's text pays for the record.
    pub fn validate(&self) -> Result<()> {
        self.validate_within(&mut Budget::input())
    }

    /// [`Self::validate`] for a record read from a file of `file_bytes`.
    ///
    /// The same walk, with the item cap from [`item_limit`] instead of [`MAX_ITEMS`]. Past that
    /// cap the walk stops, so the rest of the record is checked without a cap before the error
    /// says the record is valid but too large: a record that is also invalid reports that
    /// refusal, never "valid". The error names the count that first passed the cap and the cap.
    /// Any other refusal is that [`Invalid`]'s message, not prefixed again.
    pub fn validate_file(&self, file_bytes: u64) -> std::result::Result<(), String> {
        let mut budget = Budget::capped(item_limit(file_bytes));
        match self.validate_within(&mut budget) {
            Ok(()) => Ok(()),
            Err(Invalid("item budget")) => {
                if let Err(e) = self.validate_built() {
                    return Err(e.to_string());
                }
                let counted = budget.overflowed.unwrap_or(usize::MAX);
                let cap = budget.limit;
                Err(format!(
                    "portable B-rep: the file is valid but too large: {counted} items, cap {cap}"
                ))
            }
            Err(e) => Err(e.to_string()),
        }
    }

    /// [`Brep::validate`] for a record the kernel built in memory (an operation's result, a
    /// body's own record, a part of a validated record): every check but the caps that bound a
    /// record from outside the kernel, which are the item budget and the counts of shells and
    /// regions that [`MAX_SHELLS`] sets. The record already sits in memory, its size set by inputs
    /// that were bounded where they came in, and the checks are linear in it; a cap here would only
    /// refuse a real result.
    pub fn validate_built(&self) -> Result<()> {
        self.validate_within(&mut Budget::built())
    }

    fn validate_within(&self, budget: &mut Budget) -> Result<()> {
        require(
            (OLDEST_VERSION..=VERSION).contains(&self.version),
            "unsupported version",
        )?;
        tolerance(self.tolerance)?;
        require(!self.shells.is_empty(), "shell count")?;
        require(!self.regions.is_empty(), "region count")?;
        // The caps on shells and regions belong to the item budget: they bound a record before
        // anything walks it. A record the kernel built is bounded by the inputs it came from, and
        // a cap here refuses a result that is sound: sewing the patches of a large Form goes
        // through one record in which every loose patch is a shell of its own, and the sewn body
        // is a single closed shell (#23997).
        if budget.caps {
            require(self.shells.len() <= MAX_SHELLS, "shell count")?;
            require(self.regions.len() <= 2 * MAX_SHELLS + 1, "region count")?;
        }
        budget.add(self.regions.len() + self.faces.len() + self.edges.len())?;
        for v in &self.vertices {
            points(&[v.point], budget)?;
            tolerance(v.tolerance)?;
        }
        for e in &self.edges {
            curve(&e.curve, 0, budget)?;
            if let Some(n) = &e.nurbs {
                curve(n, 0, budget)?;
                require(
                    matches!(n, Curve::Spline { .. } | Curve::RationalSpline { .. }),
                    "NURBS form is not a NURBS",
                )?;
                require(
                    matches!(
                        e.curve,
                        Curve::Line { .. } | Curve::Circle { .. } | Curve::Ellipse { .. }
                    ),
                    "NURBS form on a curve that is not a line, circle or ellipse",
                )?;
            }
            // A circle or ellipse is a label: its geometry is its NURBS form.
            require(
                e.nurbs.is_some()
                    || !matches!(e.curve, Curve::Circle { .. } | Curve::Ellipse { .. }),
                "a circle or ellipse without its NURBS form",
            )?;
            interval(&e.interval, curve_natural(e.parameters()))?;
            require(
                e.vertices
                    .iter()
                    .all(|&v| (v as usize) < self.vertices.len()),
                "edge vertices",
            )?;
            tolerance(e.tolerance)?;
            budget.add(e.uses.len())?;
        }
        for f in &self.faces {
            require(
                self.version >= OFFSET_VERSION
                    || !matches!(&f.surface, Surface::Blend { definition }
                        if matches!(definition.as_ref(), blend::BlendDefinition::Offset(_))),
                "an offset needs record version 5",
            )?;
            require(
                self.version >= OFFSET_VERSION
                    || !matches!(&f.surface, Surface::Blend { definition }
                        if matches!(definition.as_ref(), blend::BlendDefinition::BlendOffset(_))),
                "an offset of a blend by its definition needs record version 5",
            )?;
            if f.nurbs.is_some() {
                face_label(&f.surface, budget)?;
            } else {
                surface(&f.surface, 0, budget)?;
            }
            if let Some(n) = &f.nurbs {
                surface(n, 0, budget)?;
                require(
                    matches!(n, Surface::Spline { .. } | Surface::RationalSpline { .. }),
                    "NURBS form is not a NURBS",
                )?;
                require(
                    matches!(
                        f.surface,
                        Surface::Cylinder { .. }
                            | Surface::Cone { .. }
                            | Surface::Sphere { .. }
                            | Surface::BallPatch { .. }
                            | Surface::Torus { .. }
                            | Surface::PlacedRevolution { .. }
                            | Surface::Blend { .. }
                            | Surface::Sweep { .. }
                    ),
                    "NURBS form on a surface that is not a cylinder, cone, sphere, ball patch, torus, revolution, blend or sweep",
                )?;
            }
            // A cylinder, cone, sphere, ball patch, torus, revolution, blend or sweep is a label:
            // its geometry is its form.
            require(
                f.nurbs.is_some()
                    || !matches!(
                        f.surface,
                        Surface::Cylinder { .. }
                            | Surface::Cone { .. }
                            | Surface::Sphere { .. }
                            | Surface::BallPatch { .. }
                            | Surface::Torus { .. }
                            | Surface::PlacedRevolution { .. }
                            | Surface::Blend { .. }
                            | Surface::Sweep { .. }
                    ),
                "a cylinder, cone, sphere, ball patch, torus, revolution, blend or sweep without its NURBS form",
            )?;
            let [u, v] = parameter_natural(f.parameters())?;
            interval(&f.domain[0], u)?;
            interval(&f.domain[1], v)?;
            budget.add(f.loops.len())?;
            for l in &f.loops {
                if let Loop::Edges { edges } = l {
                    budget.add(edges.len())?;
                    for e in edges {
                        curve2::curve2(&e.pcurve, budget)?;
                    }
                }
            }
        }
        topology::check(self)
    }
}

#[cfg(test)]
mod tests;
