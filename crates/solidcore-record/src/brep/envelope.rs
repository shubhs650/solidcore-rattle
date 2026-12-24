// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Stable version-one body metadata records. Runtime model types never define this wire contract.

pub const VERSION: u32 = 1;

#[derive(Clone, Debug, PartialEq)]
pub struct Metadata {
    pub version: u32,
    pub color: Option<[f32; 3]>,
    pub paint: Option<Paint>,
    pub boundaries: Option<Vec<Vec<[f64; 3]>>>,
    pub face_sources: Option<Vec<Option<FaceSource>>>,
    pub history: Option<History>,
    pub preserve_boundaries: bool,
}

impl ::serde::Serialize for Metadata {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Metadata", 7)?;
        __state.serialize_field("version", &self.version)?;
        __state.serialize_field("color", &self.color)?;
        __state.serialize_field("paint", &self.paint)?;
        __state.serialize_field("boundaries", &self.boundaries)?;
        __state.serialize_field("face_sources", &self.face_sources)?;
        __state.serialize_field("history", &self.history)?;
        __state.serialize_field("preserve_boundaries", &self.preserve_boundaries)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Metadata {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["version", "color", "paint", "boundaries", "face_sources", "history", "preserve_boundaries"];
        let mut version = None;
        let mut color = None;
        let mut paint = None;
        let mut boundaries = None;
        let mut face_sources = None;
        let mut history = None;
        let mut preserve_boundaries = None;
        for __entry in ::serde::de::fields(__content, "struct Metadata", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "version" => ::serde::de::set(&mut version, "version", __value)?,
                "color" => ::serde::de::set(&mut color, "color", __value)?,
                "paint" => ::serde::de::set(&mut paint, "paint", __value)?,
                "boundaries" => ::serde::de::set(&mut boundaries, "boundaries", __value)?,
                "face_sources" => ::serde::de::set(&mut face_sources, "face_sources", __value)?,
                "history" => ::serde::de::set(&mut history, "history", __value)?,
                "preserve_boundaries" => ::serde::de::set(&mut preserve_boundaries, "preserve_boundaries", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(Metadata {
            version: ::serde::de::required(version, "version")?,
            color: ::serde::de::required(color, "color")?,
            paint: ::serde::de::required(paint, "paint")?,
            boundaries: ::serde::de::required(boundaries, "boundaries")?,
            face_sources: ::serde::de::required(face_sources, "face_sources")?,
            history: ::serde::de::required(history, "history")?,
            preserve_boundaries: ::serde::de::required(preserve_boundaries, "preserve_boundaries")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["version", "color", "paint", "boundaries", "face_sources", "history", "preserve_boundaries"]))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Plane {
    pub origin: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
}

impl ::serde::Serialize for Plane {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Plane", 3)?;
        __state.serialize_field("origin", &self.origin)?;
        __state.serialize_field("x_axis", &self.x_axis)?;
        __state.serialize_field("y_axis", &self.y_axis)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Plane {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["origin", "x_axis", "y_axis"];
        let mut origin = None;
        let mut x_axis = None;
        let mut y_axis = None;
        for __entry in ::serde::de::fields(__content, "struct Plane", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                "x_axis" => ::serde::de::set(&mut x_axis, "x_axis", __value)?,
                "y_axis" => ::serde::de::set(&mut y_axis, "y_axis", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(Plane {
            origin: ::serde::de::required(origin, "origin")?,
            x_axis: ::serde::de::required(x_axis, "x_axis")?,
            y_axis: ::serde::de::required(y_axis, "y_axis")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["origin", "x_axis", "y_axis"]))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Segment {
    Line {
        start: [f64; 2],
        end: [f64; 2],
    },
    Arc {
        center: [f64; 2],
        radius: f64,
        start: f64,
        sweep: f64,
    },
    Cubic {
        points: [[f64; 2]; 4],
    },
    Conic {
        points: [[f64; 2]; 3],
        middle_weight: f64,
    },
    Bezier {
        points: Vec<[f64; 2]>,
    },
}

impl ::serde::Serialize for Segment {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Segment::Line { start, end } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Segment", 3)?;
                __state.serialize_field("kind", &"line")?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("end", end)?;
                __state.end()
            }
            Segment::Arc { center, radius, start, sweep } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Segment", 5)?;
                __state.serialize_field("kind", &"arc")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("sweep", sweep)?;
                __state.end()
            }
            Segment::Cubic { points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Segment", 2)?;
                __state.serialize_field("kind", &"cubic")?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            Segment::Conic { points, middle_weight } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Segment", 3)?;
                __state.serialize_field("kind", &"conic")?;
                __state.serialize_field("points", points)?;
                __state.serialize_field("middle_weight", middle_weight)?;
                __state.end()
            }
            Segment::Bezier { points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Segment", 2)?;
                __state.serialize_field("kind", &"bezier")?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Segment {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["line", "arc", "cubic", "conic", "bezier"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum Segment", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "line" => {
                const __FIELDS: &[&str] = &["start", "end"];
                let mut start = None;
                let mut end = None;
                for __entry in ::serde::de::fields(__content, "struct variant Segment::Line", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Segment::Line {
                    start: ::serde::de::required(start, "start")?,
                    end: ::serde::de::required(end, "end")?,
                })
            }
            "arc" => {
                const __FIELDS: &[&str] = &["center", "radius", "start", "sweep"];
                let mut center = None;
                let mut radius = None;
                let mut start = None;
                let mut sweep = None;
                for __entry in ::serde::de::fields(__content, "struct variant Segment::Arc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "sweep" => ::serde::de::set(&mut sweep, "sweep", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Segment::Arc {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                    start: ::serde::de::required(start, "start")?,
                    sweep: ::serde::de::required(sweep, "sweep")?,
                })
            }
            "cubic" => {
                const __FIELDS: &[&str] = &["points"];
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant Segment::Cubic", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Segment::Cubic {
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "conic" => {
                const __FIELDS: &[&str] = &["points", "middle_weight"];
                let mut points = None;
                let mut middle_weight = None;
                for __entry in ::serde::de::fields(__content, "struct variant Segment::Conic", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        "middle_weight" => ::serde::de::set(&mut middle_weight, "middle_weight", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Segment::Conic {
                    points: ::serde::de::required(points, "points")?,
                    middle_weight: ::serde::de::required(middle_weight, "middle_weight")?,
                })
            }
            "bezier" => {
                const __FIELDS: &[&str] = &["points"];
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant Segment::Bezier", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Segment::Bezier {
                    points: ::serde::de::required(points, "points")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Region {
    pub outer: Vec<Segment>,
    pub holes: Vec<Vec<Segment>>,
}

impl ::serde::Serialize for Region {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Region", 2)?;
        __state.serialize_field("outer", &self.outer)?;
        __state.serialize_field("holes", &self.holes)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Region {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["outer", "holes"];
        let mut outer = None;
        let mut holes = None;
        for __entry in ::serde::de::fields(__content, "struct Region", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "outer" => ::serde::de::set(&mut outer, "outer", __value)?,
                "holes" => ::serde::de::set(&mut holes, "holes", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(Region {
            outer: ::serde::de::required(outer, "outer")?,
            holes: ::serde::de::required(holes, "holes")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["outer", "holes"]))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum FaceSource {
    ExtrusionSide {
        segment: Segment,
        plane: Option<Plane>,
        coalesced: bool,
    },
    CertifiedExtrusionSide {
        producer: u64,
        sketch: u64,
        curve: String,
        plane: Option<Plane>,
    },
    ExtrusionCap {
        high: bool,
        region: Region,
        plane: Plane,
    },
    CertifiedExtrusionCap {
        producer: u64,
        sketch: u64,
        high: bool,
        outer: Vec<String>,
        holes: Vec<Vec<String>>,
        plane: Plane,
    },
    CylinderCap {
        producer: u64,
        high: bool,
        plane: Plane,
    },
    BoxFace {
        producer: Option<u64>,
        axis: u8,
        high: bool,
        plane: Plane,
    },
    PlanarShell {
        producer: Option<u64>,
        source: Box<FaceSource>,
        inner: bool,
        plane: Plane,
    },
    Imported {
        item: u64,
        face: u64,
        payload_sha256: Option<String>,
        producer: Option<u64>,
    },
}

impl ::serde::Serialize for FaceSource {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            FaceSource::ExtrusionSide { segment, plane, coalesced } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceSource", 4)?;
                __state.serialize_field("kind", &"extrusion_side")?;
                __state.serialize_field("segment", segment)?;
                __state.serialize_field("plane", plane)?;
                __state.serialize_field("coalesced", coalesced)?;
                __state.end()
            }
            FaceSource::CertifiedExtrusionSide { producer, sketch, curve, plane } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceSource", 5)?;
                __state.serialize_field("kind", &"certified_extrusion_side")?;
                __state.serialize_field("producer", producer)?;
                __state.serialize_field("sketch", sketch)?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("plane", plane)?;
                __state.end()
            }
            FaceSource::ExtrusionCap { high, region, plane } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceSource", 4)?;
                __state.serialize_field("kind", &"extrusion_cap")?;
                __state.serialize_field("high", high)?;
                __state.serialize_field("region", region)?;
                __state.serialize_field("plane", plane)?;
                __state.end()
            }
            FaceSource::CertifiedExtrusionCap { producer, sketch, high, outer, holes, plane } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceSource", 7)?;
                __state.serialize_field("kind", &"certified_extrusion_cap")?;
                __state.serialize_field("producer", producer)?;
                __state.serialize_field("sketch", sketch)?;
                __state.serialize_field("high", high)?;
                __state.serialize_field("outer", outer)?;
                __state.serialize_field("holes", holes)?;
                __state.serialize_field("plane", plane)?;
                __state.end()
            }
            FaceSource::CylinderCap { producer, high, plane } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceSource", 4)?;
                __state.serialize_field("kind", &"cylinder_cap")?;
                __state.serialize_field("producer", producer)?;
                __state.serialize_field("high", high)?;
                __state.serialize_field("plane", plane)?;
                __state.end()
            }
            FaceSource::BoxFace { producer, axis, high, plane } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceSource", 5)?;
                __state.serialize_field("kind", &"box_face")?;
                __state.serialize_field("producer", producer)?;
                __state.serialize_field("axis", axis)?;
                __state.serialize_field("high", high)?;
                __state.serialize_field("plane", plane)?;
                __state.end()
            }
            FaceSource::PlanarShell { producer, source, inner, plane } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceSource", 5)?;
                __state.serialize_field("kind", &"planar_shell")?;
                __state.serialize_field("producer", producer)?;
                __state.serialize_field("source", source)?;
                __state.serialize_field("inner", inner)?;
                __state.serialize_field("plane", plane)?;
                __state.end()
            }
            FaceSource::Imported { item, face, payload_sha256, producer } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceSource", 5)?;
                __state.serialize_field("kind", &"imported")?;
                __state.serialize_field("item", item)?;
                __state.serialize_field("face", face)?;
                __state.serialize_field("payload_sha256", payload_sha256)?;
                __state.serialize_field("producer", producer)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for FaceSource {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["extrusion_side", "certified_extrusion_side", "extrusion_cap", "certified_extrusion_cap", "cylinder_cap", "box_face", "planar_shell", "imported"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum FaceSource", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "extrusion_side" => {
                const __FIELDS: &[&str] = &["segment", "plane", "coalesced"];
                let mut segment = None;
                let mut plane = None;
                let mut coalesced = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceSource::ExtrusionSide", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "segment" => ::serde::de::set(&mut segment, "segment", __value)?,
                        "plane" => ::serde::de::set(&mut plane, "plane", __value)?,
                        "coalesced" => ::serde::de::set(&mut coalesced, "coalesced", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceSource::ExtrusionSide {
                    segment: ::serde::de::required(segment, "segment")?,
                    plane: ::serde::de::required(plane, "plane")?,
                    coalesced: ::serde::de::required(coalesced, "coalesced")?,
                })
            }
            "certified_extrusion_side" => {
                const __FIELDS: &[&str] = &["producer", "sketch", "curve", "plane"];
                let mut producer = None;
                let mut sketch = None;
                let mut curve = None;
                let mut plane = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceSource::CertifiedExtrusionSide", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "producer" => ::serde::de::set(&mut producer, "producer", __value)?,
                        "sketch" => ::serde::de::set(&mut sketch, "sketch", __value)?,
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "plane" => ::serde::de::set(&mut plane, "plane", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceSource::CertifiedExtrusionSide {
                    producer: ::serde::de::required(producer, "producer")?,
                    sketch: ::serde::de::required(sketch, "sketch")?,
                    curve: ::serde::de::required(curve, "curve")?,
                    plane: ::serde::de::required(plane, "plane")?,
                })
            }
            "extrusion_cap" => {
                const __FIELDS: &[&str] = &["high", "region", "plane"];
                let mut high = None;
                let mut region = None;
                let mut plane = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceSource::ExtrusionCap", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "high" => ::serde::de::set(&mut high, "high", __value)?,
                        "region" => ::serde::de::set(&mut region, "region", __value)?,
                        "plane" => ::serde::de::set(&mut plane, "plane", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceSource::ExtrusionCap {
                    high: ::serde::de::required(high, "high")?,
                    region: ::serde::de::required(region, "region")?,
                    plane: ::serde::de::required(plane, "plane")?,
                })
            }
            "certified_extrusion_cap" => {
                const __FIELDS: &[&str] = &["producer", "sketch", "high", "outer", "holes", "plane"];
                let mut producer = None;
                let mut sketch = None;
                let mut high = None;
                let mut outer = None;
                let mut holes = None;
                let mut plane = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceSource::CertifiedExtrusionCap", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "producer" => ::serde::de::set(&mut producer, "producer", __value)?,
                        "sketch" => ::serde::de::set(&mut sketch, "sketch", __value)?,
                        "high" => ::serde::de::set(&mut high, "high", __value)?,
                        "outer" => ::serde::de::set(&mut outer, "outer", __value)?,
                        "holes" => ::serde::de::set(&mut holes, "holes", __value)?,
                        "plane" => ::serde::de::set(&mut plane, "plane", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceSource::CertifiedExtrusionCap {
                    producer: ::serde::de::required(producer, "producer")?,
                    sketch: ::serde::de::required(sketch, "sketch")?,
                    high: ::serde::de::required(high, "high")?,
                    outer: ::serde::de::required(outer, "outer")?,
                    holes: ::serde::de::required(holes, "holes")?,
                    plane: ::serde::de::required(plane, "plane")?,
                })
            }
            "cylinder_cap" => {
                const __FIELDS: &[&str] = &["producer", "high", "plane"];
                let mut producer = None;
                let mut high = None;
                let mut plane = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceSource::CylinderCap", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "producer" => ::serde::de::set(&mut producer, "producer", __value)?,
                        "high" => ::serde::de::set(&mut high, "high", __value)?,
                        "plane" => ::serde::de::set(&mut plane, "plane", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceSource::CylinderCap {
                    producer: ::serde::de::required(producer, "producer")?,
                    high: ::serde::de::required(high, "high")?,
                    plane: ::serde::de::required(plane, "plane")?,
                })
            }
            "box_face" => {
                const __FIELDS: &[&str] = &["producer", "axis", "high", "plane"];
                let mut producer = None;
                let mut axis = None;
                let mut high = None;
                let mut plane = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceSource::BoxFace", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "producer" => ::serde::de::set(&mut producer, "producer", __value)?,
                        "axis" => ::serde::de::set(&mut axis, "axis", __value)?,
                        "high" => ::serde::de::set(&mut high, "high", __value)?,
                        "plane" => ::serde::de::set(&mut plane, "plane", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceSource::BoxFace {
                    producer: ::serde::de::required(producer, "producer")?,
                    axis: ::serde::de::required(axis, "axis")?,
                    high: ::serde::de::required(high, "high")?,
                    plane: ::serde::de::required(plane, "plane")?,
                })
            }
            "planar_shell" => {
                const __FIELDS: &[&str] = &["producer", "source", "inner", "plane"];
                let mut producer = None;
                let mut source = None;
                let mut inner = None;
                let mut plane = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceSource::PlanarShell", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "producer" => ::serde::de::set(&mut producer, "producer", __value)?,
                        "source" => ::serde::de::set(&mut source, "source", __value)?,
                        "inner" => ::serde::de::set(&mut inner, "inner", __value)?,
                        "plane" => ::serde::de::set(&mut plane, "plane", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceSource::PlanarShell {
                    producer: ::serde::de::required(producer, "producer")?,
                    source: ::serde::de::required(source, "source")?,
                    inner: ::serde::de::required(inner, "inner")?,
                    plane: ::serde::de::required(plane, "plane")?,
                })
            }
            "imported" => {
                const __FIELDS: &[&str] = &["item", "face", "payload_sha256", "producer"];
                let mut item = None;
                let mut face = None;
                let mut payload_sha256 = None;
                let mut producer = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceSource::Imported", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "item" => ::serde::de::set(&mut item, "item", __value)?,
                        "face" => ::serde::de::set(&mut face, "face", __value)?,
                        "payload_sha256" => ::serde::de::set(&mut payload_sha256, "payload_sha256", __value)?,
                        "producer" => ::serde::de::set(&mut producer, "producer", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceSource::Imported {
                    item: ::serde::de::required(item, "item")?,
                    face: ::serde::de::required(face, "face")?,
                    payload_sha256: ::serde::de::required(payload_sha256, "payload_sha256")?,
                    producer: ::serde::de::required(producer, "producer")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Paint {
    pub opacity: f32,
    pub faces: Vec<FacePaint>,
}

impl ::serde::Serialize for Paint {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Paint", 2)?;
        __state.serialize_field("opacity", &self.opacity)?;
        __state.serialize_field("faces", &self.faces)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Paint {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["opacity", "faces"];
        let mut opacity = None;
        let mut faces = None;
        for __entry in ::serde::de::fields(__content, "struct Paint", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "opacity" => ::serde::de::set(&mut opacity, "opacity", __value)?,
                "faces" => ::serde::de::set(&mut faces, "faces", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(Paint {
            opacity: ::serde::de::required(opacity, "opacity")?,
            faces: ::serde::de::required(faces, "faces")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["opacity", "faces"]))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct FacePaint {
    pub face: u32,
    pub color: [f32; 3],
    pub opacity: f32,
}

impl ::serde::Serialize for FacePaint {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("FacePaint", 3)?;
        __state.serialize_field("face", &self.face)?;
        __state.serialize_field("color", &self.color)?;
        __state.serialize_field("opacity", &self.opacity)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for FacePaint {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["face", "color", "opacity"];
        let mut face = None;
        let mut color = None;
        let mut opacity = None;
        for __entry in ::serde::de::fields(__content, "struct FacePaint", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "face" => ::serde::de::set(&mut face, "face", __value)?,
                "color" => ::serde::de::set(&mut color, "color", __value)?,
                "opacity" => ::serde::de::set(&mut opacity, "opacity", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(FacePaint {
            face: ::serde::de::required(face, "face")?,
            color: ::serde::de::required(color, "color")?,
            opacity: ::serde::de::required(opacity, "opacity")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["face", "color", "opacity"]))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct History {
    pub operands: u32,
    pub faces: Vec<FaceHistory>,
    pub edges: Vec<EdgeHistory>,
}

impl ::serde::Serialize for History {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("History", 3)?;
        __state.serialize_field("operands", &self.operands)?;
        __state.serialize_field("faces", &self.faces)?;
        __state.serialize_field("edges", &self.edges)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for History {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["operands", "faces", "edges"];
        let mut operands = None;
        let mut faces = None;
        let mut edges = None;
        for __entry in ::serde::de::fields(__content, "struct History", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "operands" => ::serde::de::set(&mut operands, "operands", __value)?,
                "faces" => ::serde::de::set(&mut faces, "faces", __value)?,
                "edges" => ::serde::de::set(&mut edges, "edges", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(History {
            operands: ::serde::de::required(operands, "operands")?,
            faces: ::serde::de::required(faces, "faces")?,
            edges: ::serde::de::required(edges, "edges")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["operands", "faces", "edges"]))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct FaceHistory {
    pub origins: Vec<FaceOrigin>,
    pub change: Change,
}

impl ::serde::Serialize for FaceHistory {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("FaceHistory", 2)?;
        __state.serialize_field("origins", &self.origins)?;
        __state.serialize_field("change", &self.change)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for FaceHistory {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["origins", "change"];
        let mut origins = None;
        let mut change = None;
        for __entry in ::serde::de::fields(__content, "struct FaceHistory", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "origins" => ::serde::de::set(&mut origins, "origins", __value)?,
                "change" => ::serde::de::set(&mut change, "change", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(FaceHistory {
            origins: ::serde::de::required(origins, "origins")?,
            change: ::serde::de::required(change, "change")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["origins", "change"]))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct EdgeHistory {
    pub faces: Vec<u32>,
    pub origins: Vec<EdgeOrigin>,
}

impl ::serde::Serialize for EdgeHistory {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("EdgeHistory", 2)?;
        __state.serialize_field("faces", &self.faces)?;
        __state.serialize_field("origins", &self.origins)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for EdgeHistory {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["faces", "origins"];
        let mut faces = None;
        let mut origins = None;
        for __entry in ::serde::de::fields(__content, "struct EdgeHistory", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "faces" => ::serde::de::set(&mut faces, "faces", __value)?,
                "origins" => ::serde::de::set(&mut origins, "origins", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(EdgeHistory {
            faces: ::serde::de::required(faces, "faces")?,
            origins: ::serde::de::required(origins, "origins")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["faces", "origins"]))
    }
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum FaceOrigin {
    Face { operand: u32, face: u32 },
    Profile { segment: u32 },
    Cap { end: bool },
    Edge { operand: u32, edge: u32 },
    Offset { operand: u32, face: u32 },
}

impl ::serde::Serialize for FaceOrigin {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            FaceOrigin::Face { operand, face } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceOrigin", 3)?;
                __state.serialize_field("kind", &"face")?;
                __state.serialize_field("operand", operand)?;
                __state.serialize_field("face", face)?;
                __state.end()
            }
            FaceOrigin::Profile { segment } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceOrigin", 2)?;
                __state.serialize_field("kind", &"profile")?;
                __state.serialize_field("segment", segment)?;
                __state.end()
            }
            FaceOrigin::Cap { end } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceOrigin", 2)?;
                __state.serialize_field("kind", &"cap")?;
                __state.serialize_field("end", end)?;
                __state.end()
            }
            FaceOrigin::Edge { operand, edge } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceOrigin", 3)?;
                __state.serialize_field("kind", &"edge")?;
                __state.serialize_field("operand", operand)?;
                __state.serialize_field("edge", edge)?;
                __state.end()
            }
            FaceOrigin::Offset { operand, face } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("FaceOrigin", 3)?;
                __state.serialize_field("kind", &"offset")?;
                __state.serialize_field("operand", operand)?;
                __state.serialize_field("face", face)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for FaceOrigin {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["face", "profile", "cap", "edge", "offset"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum FaceOrigin", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "face" => {
                const __FIELDS: &[&str] = &["operand", "face"];
                let mut operand = None;
                let mut face = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceOrigin::Face", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "operand" => ::serde::de::set(&mut operand, "operand", __value)?,
                        "face" => ::serde::de::set(&mut face, "face", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceOrigin::Face {
                    operand: ::serde::de::required(operand, "operand")?,
                    face: ::serde::de::required(face, "face")?,
                })
            }
            "profile" => {
                const __FIELDS: &[&str] = &["segment"];
                let mut segment = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceOrigin::Profile", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "segment" => ::serde::de::set(&mut segment, "segment", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceOrigin::Profile {
                    segment: ::serde::de::required(segment, "segment")?,
                })
            }
            "cap" => {
                const __FIELDS: &[&str] = &["end"];
                let mut end = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceOrigin::Cap", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceOrigin::Cap {
                    end: ::serde::de::required(end, "end")?,
                })
            }
            "edge" => {
                const __FIELDS: &[&str] = &["operand", "edge"];
                let mut operand = None;
                let mut edge = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceOrigin::Edge", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "operand" => ::serde::de::set(&mut operand, "operand", __value)?,
                        "edge" => ::serde::de::set(&mut edge, "edge", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceOrigin::Edge {
                    operand: ::serde::de::required(operand, "operand")?,
                    edge: ::serde::de::required(edge, "edge")?,
                })
            }
            "offset" => {
                const __FIELDS: &[&str] = &["operand", "face"];
                let mut operand = None;
                let mut face = None;
                for __entry in ::serde::de::fields(__content, "struct variant FaceOrigin::Offset", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "operand" => ::serde::de::set(&mut operand, "operand", __value)?,
                        "face" => ::serde::de::set(&mut face, "face", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(FaceOrigin::Offset {
                    operand: ::serde::de::required(operand, "operand")?,
                    face: ::serde::de::required(face, "face")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum EdgeOrigin {
    Edge { operand: u32, edge: u32 },
    Meeting { sides: [Vec<FaceOrigin>; 2] },
}

impl ::serde::Serialize for EdgeOrigin {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            EdgeOrigin::Edge { operand, edge } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("EdgeOrigin", 3)?;
                __state.serialize_field("kind", &"edge")?;
                __state.serialize_field("operand", operand)?;
                __state.serialize_field("edge", edge)?;
                __state.end()
            }
            EdgeOrigin::Meeting { sides } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("EdgeOrigin", 2)?;
                __state.serialize_field("kind", &"meeting")?;
                __state.serialize_field("sides", sides)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for EdgeOrigin {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["edge", "meeting"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum EdgeOrigin", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "edge" => {
                const __FIELDS: &[&str] = &["operand", "edge"];
                let mut operand = None;
                let mut edge = None;
                for __entry in ::serde::de::fields(__content, "struct variant EdgeOrigin::Edge", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "operand" => ::serde::de::set(&mut operand, "operand", __value)?,
                        "edge" => ::serde::de::set(&mut edge, "edge", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(EdgeOrigin::Edge {
                    operand: ::serde::de::required(operand, "operand")?,
                    edge: ::serde::de::required(edge, "edge")?,
                })
            }
            "meeting" => {
                const __FIELDS: &[&str] = &["sides"];
                let mut sides = None;
                for __entry in ::serde::de::fields(__content, "struct variant EdgeOrigin::Meeting", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "sides" => ::serde::de::set(&mut sides, "sides", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(EdgeOrigin::Meeting {
                    sides: ::serde::de::required(sides, "sides")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Change {
    Kept,
    Modified,
    Split,
    Merged,
    Generated,
}

impl ::serde::Serialize for Change {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Change::Kept => __serializer.serialize_unit_variant("Change", 0, "kept"),
            Change::Modified => __serializer.serialize_unit_variant("Change", 1, "modified"),
            Change::Split => __serializer.serialize_unit_variant("Change", 2, "split"),
            Change::Merged => __serializer.serialize_unit_variant("Change", 3, "merged"),
            Change::Generated => __serializer.serialize_unit_variant("Change", 4, "generated"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Change {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["kept", "modified", "split", "merged", "generated"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "kept" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Change::Kept)
            }
            "modified" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Change::Modified)
            }
            "split" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Change::Split)
            }
            "merged" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Change::Merged)
            }
            "generated" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Change::Generated)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}
