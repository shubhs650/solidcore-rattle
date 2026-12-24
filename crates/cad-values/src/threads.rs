// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Screw threads of the kernel's catalogue as data: the items (series) and the groups they stand
//! in with the facts of each series (its family of series, its sides, its unit, its profile,
//! whether it has sizes off its lists, the standard of its chamfered tip), a thread's view (its
//! designation and nominal, dimensions, form, classes and how well founded it is, and what its
//! designation says besides the size), the limits of size of one class, the tap drills and the
//! one drill a tapped hole takes, the basic groove of one side, the rule a hole is fitted by, and
//! why the kernel refused. Plain data: every number, name and rule is the kernel's
//! (`solidcore::threads`), which works them out from the rules of the standards. A custom thread,
//! `Custom <d>x<P>x<angle>` or `Custom <symbol><d>x<P>` (the item `Custom`, its profile a
//! [`CustomProfile`]), is a thread
//! like any other: a standard's profile at a diameter and pitch no standard lists.


/// A group of the catalogue (the kernel's catalogue `Group`), in the catalogue's order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ThreadGroup {
    /// `1. Metric and unified fastener threads`.
    Fastener,
    /// `2. Pipe and sealing threads`.
    Pipe,
    /// `3. Power transmission and motion threads`.
    Power,
    /// `4. Speciality and legacy threads`.
    Speciality,
    /// `5. Custom threads`: the group of the item `Custom` alone, last.
    Custom,
}

impl ::serde::Serialize for ThreadGroup {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ThreadGroup::Fastener => __serializer.serialize_unit_variant("ThreadGroup", 0, "fastener"),
            ThreadGroup::Pipe => __serializer.serialize_unit_variant("ThreadGroup", 1, "pipe"),
            ThreadGroup::Power => __serializer.serialize_unit_variant("ThreadGroup", 2, "power"),
            ThreadGroup::Speciality => __serializer.serialize_unit_variant("ThreadGroup", 3, "speciality"),
            ThreadGroup::Custom => __serializer.serialize_unit_variant("ThreadGroup", 4, "custom"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadGroup {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["fastener", "pipe", "power", "speciality", "custom"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "fastener" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadGroup::Fastener)
            }
            "pipe" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadGroup::Pipe)
            }
            "power" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadGroup::Power)
            }
            "speciality" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadGroup::Speciality)
            }
            "custom" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadGroup::Custom)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// An item of the catalogue: a series of threads, such as UNC or ISO metric coarse (the kernel's
/// catalogue `Item`), in the catalogue's order. Its name and its group are the kernel's
/// ([`CatalogueItem`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ThreadItem {
    /// `ISO metric coarse (M)`.
    IsoMetricCoarse,
    /// `ISO metric fine (M)`.
    IsoMetricFine,
    /// `MJ`.
    Mj,
    /// `UNC`.
    Unc,
    /// `UNF`.
    Unf,
    /// `UNEF`.
    Unef,
    /// `UN constant pitch`.
    UnConstantPitch,
    /// `UNS special sizes`.
    Uns,
    /// `UNJ`.
    Unj,
    /// `NPT`.
    Npt,
    /// `NPTF`.
    Nptf,
    /// `NPSM`.
    Npsm,
    /// `NPSL`.
    Npsl,
    /// `NPSH`.
    Npsh,
    /// `BSPP (G)`.
    BsppG,
    /// `BSPT (R, Rp, Rc)`: the catalogue lists the R thread of each size.
    BsptR,
    /// `Pg`.
    Pg,
    /// `Acme`.
    Acme,
    /// `Stub Acme`.
    StubAcme,
    /// `Trapezoidal (Tr)`.
    Trapezoidal,
    /// `Square`.
    Square,
    /// `Buttress, metric (DIN 513)`.
    ButtressMetric,
    /// `Buttress, inch (ANSI B1.9)`.
    ButtressInch,
    /// `Whitworth BSW`.
    WhitworthBsw,
    /// `Whitworth BSF`.
    WhitworthBsf,
    /// `BA`.
    Ba,
    /// `Knuckle (Rd, DIN 405)`.
    Knuckle,
    /// `STI, inch`.
    StiInch,
    /// `STI, metric`.
    StiMetric,
    /// `Camera filter (ISO 1948)`: ISO 1948 / JIS B 7111 screw-in photographic filter threads.
    CameraFilter,
    /// `Custom`: a thread off the standards' lists, `Custom <d>x<P>x<angle>` for a V or
    /// `Custom <symbol><d>x<P>`, in millimetres
    /// (`Custom 10x1.5x60`, `Custom Tr20x2.5`): a standard's profile at the diameter and pitch
    /// the designation gives. It lists no sizes; it is last, in its own group.
    Custom,
}

impl ::serde::Serialize for ThreadItem {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ThreadItem::IsoMetricCoarse => __serializer.serialize_unit_variant("ThreadItem", 0, "iso_metric_coarse"),
            ThreadItem::IsoMetricFine => __serializer.serialize_unit_variant("ThreadItem", 1, "iso_metric_fine"),
            ThreadItem::Mj => __serializer.serialize_unit_variant("ThreadItem", 2, "mj"),
            ThreadItem::Unc => __serializer.serialize_unit_variant("ThreadItem", 3, "unc"),
            ThreadItem::Unf => __serializer.serialize_unit_variant("ThreadItem", 4, "unf"),
            ThreadItem::Unef => __serializer.serialize_unit_variant("ThreadItem", 5, "unef"),
            ThreadItem::UnConstantPitch => __serializer.serialize_unit_variant("ThreadItem", 6, "un_constant_pitch"),
            ThreadItem::Uns => __serializer.serialize_unit_variant("ThreadItem", 7, "uns"),
            ThreadItem::Unj => __serializer.serialize_unit_variant("ThreadItem", 8, "unj"),
            ThreadItem::Npt => __serializer.serialize_unit_variant("ThreadItem", 9, "npt"),
            ThreadItem::Nptf => __serializer.serialize_unit_variant("ThreadItem", 10, "nptf"),
            ThreadItem::Npsm => __serializer.serialize_unit_variant("ThreadItem", 11, "npsm"),
            ThreadItem::Npsl => __serializer.serialize_unit_variant("ThreadItem", 12, "npsl"),
            ThreadItem::Npsh => __serializer.serialize_unit_variant("ThreadItem", 13, "npsh"),
            ThreadItem::BsppG => __serializer.serialize_unit_variant("ThreadItem", 14, "bspp_g"),
            ThreadItem::BsptR => __serializer.serialize_unit_variant("ThreadItem", 15, "bspt_r"),
            ThreadItem::Pg => __serializer.serialize_unit_variant("ThreadItem", 16, "pg"),
            ThreadItem::Acme => __serializer.serialize_unit_variant("ThreadItem", 17, "acme"),
            ThreadItem::StubAcme => __serializer.serialize_unit_variant("ThreadItem", 18, "stub_acme"),
            ThreadItem::Trapezoidal => __serializer.serialize_unit_variant("ThreadItem", 19, "trapezoidal"),
            ThreadItem::Square => __serializer.serialize_unit_variant("ThreadItem", 20, "square"),
            ThreadItem::ButtressMetric => __serializer.serialize_unit_variant("ThreadItem", 21, "buttress_metric"),
            ThreadItem::ButtressInch => __serializer.serialize_unit_variant("ThreadItem", 22, "buttress_inch"),
            ThreadItem::WhitworthBsw => __serializer.serialize_unit_variant("ThreadItem", 23, "whitworth_bsw"),
            ThreadItem::WhitworthBsf => __serializer.serialize_unit_variant("ThreadItem", 24, "whitworth_bsf"),
            ThreadItem::Ba => __serializer.serialize_unit_variant("ThreadItem", 25, "ba"),
            ThreadItem::Knuckle => __serializer.serialize_unit_variant("ThreadItem", 26, "knuckle"),
            ThreadItem::StiInch => __serializer.serialize_unit_variant("ThreadItem", 27, "sti_inch"),
            ThreadItem::StiMetric => __serializer.serialize_unit_variant("ThreadItem", 28, "sti_metric"),
            ThreadItem::CameraFilter => __serializer.serialize_unit_variant("ThreadItem", 29, "camera_filter"),
            ThreadItem::Custom => __serializer.serialize_unit_variant("ThreadItem", 30, "custom"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadItem {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["iso_metric_coarse", "iso_metric_fine", "mj", "unc", "unf", "unef", "un_constant_pitch", "uns", "unj", "npt", "nptf", "npsm", "npsl", "npsh", "bspp_g", "bspt_r", "pg", "acme", "stub_acme", "trapezoidal", "square", "buttress_metric", "buttress_inch", "whitworth_bsw", "whitworth_bsf", "ba", "knuckle", "sti_inch", "sti_metric", "camera_filter", "custom"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "iso_metric_coarse" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::IsoMetricCoarse)
            }
            "iso_metric_fine" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::IsoMetricFine)
            }
            "mj" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Mj)
            }
            "unc" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Unc)
            }
            "unf" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Unf)
            }
            "unef" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Unef)
            }
            "un_constant_pitch" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::UnConstantPitch)
            }
            "uns" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Uns)
            }
            "unj" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Unj)
            }
            "npt" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Npt)
            }
            "nptf" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Nptf)
            }
            "npsm" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Npsm)
            }
            "npsl" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Npsl)
            }
            "npsh" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Npsh)
            }
            "bspp_g" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::BsppG)
            }
            "bspt_r" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::BsptR)
            }
            "pg" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Pg)
            }
            "acme" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Acme)
            }
            "stub_acme" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::StubAcme)
            }
            "trapezoidal" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Trapezoidal)
            }
            "square" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Square)
            }
            "buttress_metric" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::ButtressMetric)
            }
            "buttress_inch" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::ButtressInch)
            }
            "whitworth_bsw" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::WhitworthBsw)
            }
            "whitworth_bsf" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::WhitworthBsf)
            }
            "ba" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Ba)
            }
            "knuckle" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Knuckle)
            }
            "sti_inch" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::StiInch)
            }
            "sti_metric" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::StiMetric)
            }
            "camera_filter" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::CameraFilter)
            }
            "custom" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadItem::Custom)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// An item of the catalogue with its name and its group, as the kernel names them, and the facts of
/// its series the kernel gives.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct CatalogueItem {
    /// The item.
    pub item: ThreadItem,
    /// The catalogue's name for it (`UNC`, `ISO metric coarse (M)`).
    pub name: String,
    /// The group it stands in.
    pub group: ThreadGroup,
    /// The catalogue's name for the group (`1. Metric and unified fastener threads`).
    pub group_name: String,
    /// The family of series it stands in: ISO metric for ISO metric coarse and fine, Unified for UNC,
    /// UNF, UNEF, UN (constant pitch) and UNS; `None` for every other series. A thread of one series
    /// takes a designation of another series of its family (series UNC takes `1/4-28 UNF`), and of
    /// no other.
    pub family: Option<ThreadFamily>,
    /// On which sides the series has threads: ISO 7-1's series has its R threads outside and its Rc
    /// and Rp threads inside, so both; the STI inch threads, tapped holes, the inside alone.
    pub sides: ThreadSides,
    /// The unit of its standard, that of its sizes ([`CatalogueThread::unit`]).
    pub unit: ThreadUnit,
    /// The kind of profile of its sizes ([`ThreadForm::profile`]).
    pub profile: ThreadProfile,
    /// Whether the kernel reads sizes of the series off its lists by its family's rule (ISO metric
    /// `M8.5x1`, `1/4-21 UNS`, `Tr 25x5`).
    pub off_list_sizes: bool,
    /// The standard that gives its chamfered tip's depth: ISO 4753 for ISO metric coarse and fine;
    /// `None` for every other series.
    pub tip: Option<TipStandard>,
}

impl ::serde::Serialize for CatalogueItem {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CatalogueItem", 10)?;
        __state.serialize_field("item", &self.item)?;
        __state.serialize_field("name", &self.name)?;
        __state.serialize_field("group", &self.group)?;
        __state.serialize_field("group_name", &self.group_name)?;
        __state.serialize_field("family", &self.family)?;
        __state.serialize_field("sides", &self.sides)?;
        __state.serialize_field("unit", &self.unit)?;
        __state.serialize_field("profile", &self.profile)?;
        __state.serialize_field("off_list_sizes", &self.off_list_sizes)?;
        __state.serialize_field("tip", &self.tip)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CatalogueItem {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["item", "name", "group", "group_name", "family", "sides", "unit", "profile", "off_list_sizes", "tip"];
        let mut item = None;
        let mut name = None;
        let mut group = None;
        let mut group_name = None;
        let mut family = None;
        let mut sides = None;
        let mut unit = None;
        let mut profile = None;
        let mut off_list_sizes = None;
        let mut tip = None;
        for __entry in ::serde::de::fields(__content, "struct CatalogueItem", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "item" => ::serde::de::set(&mut item, "item", __value)?,
                "name" => ::serde::de::set(&mut name, "name", __value)?,
                "group" => ::serde::de::set(&mut group, "group", __value)?,
                "group_name" => ::serde::de::set(&mut group_name, "group_name", __value)?,
                "family" => ::serde::de::set(&mut family, "family", __value)?,
                "sides" => ::serde::de::set(&mut sides, "sides", __value)?,
                "unit" => ::serde::de::set(&mut unit, "unit", __value)?,
                "profile" => ::serde::de::set(&mut profile, "profile", __value)?,
                "off_list_sizes" => ::serde::de::set(&mut off_list_sizes, "off_list_sizes", __value)?,
                "tip" => ::serde::de::set(&mut tip, "tip", __value)?,
                _ => {}
            }
        }
        Ok(CatalogueItem {
            item: ::serde::de::required(item, "item")?,
            name: ::serde::de::required(name, "name")?,
            group: ::serde::de::required(group, "group")?,
            group_name: ::serde::de::required(group_name, "group_name")?,
            family: ::serde::de::required(family, "family")?,
            sides: ::serde::de::required(sides, "sides")?,
            unit: ::serde::de::required(unit, "unit")?,
            profile: ::serde::de::required(profile, "profile")?,
            off_list_sizes: ::serde::de::required(off_list_sizes, "off_list_sizes")?,
            tip: ::serde::de::required(tip, "tip")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["item", "name", "group", "group_name", "family", "sides", "unit", "profile", "off_list_sizes", "tip"]))
    }
}

/// A family of series whose threads take each other's designations (the kernel's catalogue
/// `SeriesFamily`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ThreadFamily {
    /// The ISO metric threads of ISO 261: ISO metric coarse and fine.
    IsoMetric,
    /// The unified inch threads of ASME B1.1: UNC, UNF, UNEF, UN (constant pitch) and UNS.
    Unified,
}

impl ::serde::Serialize for ThreadFamily {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ThreadFamily::IsoMetric => __serializer.serialize_unit_variant("ThreadFamily", 0, "iso_metric"),
            ThreadFamily::Unified => __serializer.serialize_unit_variant("ThreadFamily", 1, "unified"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadFamily {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["iso_metric", "unified"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "iso_metric" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadFamily::IsoMetric)
            }
            "unified" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadFamily::Unified)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// On which sides a series has threads (the kernel's catalogue `Sides`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ThreadSides {
    /// Whether the series has external threads (screws).
    pub external: bool,
    /// Whether the series has internal threads (nuts, tapped holes).
    pub internal: bool,
}

impl ::serde::Serialize for ThreadSides {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ThreadSides", 2)?;
        __state.serialize_field("external", &self.external)?;
        __state.serialize_field("internal", &self.internal)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadSides {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["external", "internal"];
        let mut external = None;
        let mut internal = None;
        for __entry in ::serde::de::fields(__content, "struct ThreadSides", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "external" => ::serde::de::set(&mut external, "external", __value)?,
                "internal" => ::serde::de::set(&mut internal, "internal", __value)?,
                _ => {}
            }
        }
        Ok(ThreadSides {
            external: ::serde::de::required(external, "external")?,
            internal: ::serde::de::required(internal, "internal")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["external", "internal"]))
    }
}

/// The standard that gives a series' chamfered tip its depth (the kernel's catalogue `Tip`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TipStandard {
    /// ISO 4753's chamfered end, down to the root diameter d3 of ISO 724 that the thread's basic
    /// dimensions give ([`ThreadDimensions::root_external`]).
    Iso4753,
}

impl ::serde::Serialize for TipStandard {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            TipStandard::Iso4753 => __serializer.serialize_unit_variant("TipStandard", 0, "iso4753"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for TipStandard {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["iso4753"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "iso4753" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(TipStandard::Iso4753)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// How a hole is fitted with a size of a series (the kernel's catalogue `FitRule`). A shaft takes
/// the size whose basic major diameter is nearest its diameter, whatever the rule.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FitRule {
    /// The size whose basic major diameter the hole is drawn at, else the one whose tap drill is
    /// nearest the hole.
    Nominal,
    /// The size whose tap drill is nearest the hole alone, as designs saved before the nominal rule
    /// were fitted.
    DrillOnly,
}

impl ::serde::Serialize for FitRule {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            FitRule::Nominal => __serializer.serialize_unit_variant("FitRule", 0, "nominal"),
            FitRule::DrillOnly => __serializer.serialize_unit_variant("FitRule", 1, "drill_only"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for FitRule {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["nominal", "drill_only"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "nominal" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(FitRule::Nominal)
            }
            "drill_only" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(FitRule::DrillOnly)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// The profile of a custom thread (the item `Custom`), as its designation names it after `Custom`
/// (the kernel's `custom::Profile`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CustomProfile {
    /// A symmetric V of ISO 68-1's basic construction at this included angle, degrees, from 20 to
    /// 90 (`V60`; at 60 degrees the ISO metric profile).
    V(f64),
    /// ISO 2904's 30 degree trapezoidal profile (`Tr`).
    Trapezoidal,
    /// The general purpose Acme profile of 29 degrees (`Acme`).
    Acme,
    /// DIN 513's buttress profile, flanks of 3 and 30 degrees (`S`).
    MetricButtress,
    /// The inch buttress profile, flanks of 7 and 45 degrees (`Butt`).
    InchButtress,
    /// The square profile (`Square`).
    Square,
}

impl ::serde::Serialize for CustomProfile {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CustomProfile::V(__field0) => __serializer.serialize_newtype_variant("CustomProfile", 0, "v", __field0),
            CustomProfile::Trapezoidal => __serializer.serialize_unit_variant("CustomProfile", 1, "trapezoidal"),
            CustomProfile::Acme => __serializer.serialize_unit_variant("CustomProfile", 2, "acme"),
            CustomProfile::MetricButtress => __serializer.serialize_unit_variant("CustomProfile", 3, "metric_buttress"),
            CustomProfile::InchButtress => __serializer.serialize_unit_variant("CustomProfile", 4, "inch_buttress"),
            CustomProfile::Square => __serializer.serialize_unit_variant("CustomProfile", 5, "square"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CustomProfile {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["v", "trapezoidal", "acme", "metric_buttress", "inch_buttress", "square"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "v" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CustomProfile::V(::serde::Deserialize::from_content(__content)?))
            }
            "trapezoidal" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(CustomProfile::Trapezoidal)
            }
            "acme" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(CustomProfile::Acme)
            }
            "metric_buttress" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(CustomProfile::MetricButtress)
            }
            "inch_buttress" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(CustomProfile::InchButtress)
            }
            "square" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(CustomProfile::Square)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// The unit of a standard's numbers, or of a drill table's.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ThreadUnit {
    /// Inches.
    Inch,
    /// Millimetres.
    Millimetre,
}

impl ::serde::Serialize for ThreadUnit {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ThreadUnit::Inch => __serializer.serialize_unit_variant("ThreadUnit", 0, "inch"),
            ThreadUnit::Millimetre => __serializer.serialize_unit_variant("ThreadUnit", 1, "millimetre"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadUnit {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["inch", "millimetre"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "inch" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadUnit::Inch)
            }
            "millimetre" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadUnit::Millimetre)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// Which of two mating threads: the screw (external) or the nut (internal).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ThreadSide {
    /// The external thread (a screw, a bolt).
    External,
    /// The internal thread (a nut, a tapped hole).
    Internal,
}

impl ::serde::Serialize for ThreadSide {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ThreadSide::External => __serializer.serialize_unit_variant("ThreadSide", 0, "external"),
            ThreadSide::Internal => __serializer.serialize_unit_variant("ThreadSide", 1, "internal"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadSide {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["external", "internal"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "external" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadSide::External)
            }
            "internal" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadSide::Internal)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// The kind of profile a thread has, for drawing it (the kernel's catalogue `Profile`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ThreadProfile {
    /// A symmetric V with flat (truncated) crests and roots: ISO metric, unified, STI, the American
    /// pipe and hose threads; MJ and UNJ with a rounded root ([`ThreadDimensions::root_radius`]).
    V,
    /// A symmetric V rounded at crest and root: Whitworth BSW and BSF, the pipe threads G and R, BA
    /// and Pg.
    RoundedV,
    /// A trapezoid, flat at crest and root: Acme, Stub Acme and the metric trapezoidal thread Tr.
    Trapezoidal,
    /// Two unequal flanks: the inch and the metric buttress threads.
    Buttress,
    /// Arcs at crest and root joined by short flanks: the knuckle thread Rd.
    Round,
    /// The square thread.
    Square,
}

impl ::serde::Serialize for ThreadProfile {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ThreadProfile::V => __serializer.serialize_unit_variant("ThreadProfile", 0, "v"),
            ThreadProfile::RoundedV => __serializer.serialize_unit_variant("ThreadProfile", 1, "rounded_v"),
            ThreadProfile::Trapezoidal => __serializer.serialize_unit_variant("ThreadProfile", 2, "trapezoidal"),
            ThreadProfile::Buttress => __serializer.serialize_unit_variant("ThreadProfile", 3, "buttress"),
            ThreadProfile::Round => __serializer.serialize_unit_variant("ThreadProfile", 4, "round"),
            ThreadProfile::Square => __serializer.serialize_unit_variant("ThreadProfile", 5, "square"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadProfile {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["v", "rounded_v", "trapezoidal", "buttress", "round", "square"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "v" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadProfile::V)
            }
            "rounded_v" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadProfile::RoundedV)
            }
            "trapezoidal" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadProfile::Trapezoidal)
            }
            "buttress" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadProfile::Buttress)
            }
            "round" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadProfile::Round)
            }
            "square" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ThreadProfile::Square)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// What a CAD program needs to draw a thread's profile (the kernel's catalogue `Form`): its kind,
/// its flank angles and, for a taper thread, its taper. Angles in degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreadForm {
    /// The kind of profile.
    pub profile: ThreadProfile,
    /// The angles of the two flanks, each from the normal to the axis: for a buttress thread the
    /// pressure flank first, for a symmetric thread half the included angle each. `None` where the
    /// kernel states no angle (the square thread).
    pub flanks: Option<[f64; 2]>,
    /// The included angle between the flanks, as the kernel gives it: the sum of the two flank
    /// angles.
    pub included_angle: Option<f64>,
    /// The taper on the diameter (1/16 for R, NPT and NPTF); `None` for a parallel thread.
    pub taper: Option<f64>,
}

impl ::serde::Serialize for ThreadForm {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ThreadForm", 4)?;
        __state.serialize_field("profile", &self.profile)?;
        __state.serialize_field("flanks", &self.flanks)?;
        __state.serialize_field("included_angle", &self.included_angle)?;
        __state.serialize_field("taper", &self.taper)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadForm {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["profile", "flanks", "included_angle", "taper"];
        let mut profile = None;
        let mut flanks = None;
        let mut included_angle = None;
        let mut taper = None;
        for __entry in ::serde::de::fields(__content, "struct ThreadForm", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "profile" => ::serde::de::set(&mut profile, "profile", __value)?,
                "flanks" => ::serde::de::set(&mut flanks, "flanks", __value)?,
                "included_angle" => ::serde::de::set(&mut included_angle, "included_angle", __value)?,
                "taper" => ::serde::de::set(&mut taper, "taper", __value)?,
                _ => {}
            }
        }
        Ok(ThreadForm {
            profile: ::serde::de::required(profile, "profile")?,
            flanks: ::serde::de::required(flanks, "flanks")?,
            included_angle: ::serde::de::required(included_angle, "included_angle")?,
            taper: ::serde::de::required(taper, "taper")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["profile", "flanks", "included_angle", "taper"]))
    }
}

/// The basic dimensions of a thread in one unit (the kernel's catalogue `Dimensions`). A dimension
/// the thread's family does not give is `None`; which ones each family gives, and what they are
/// where a standard has no basic size, the kernel says.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreadDimensions {
    /// The unit of every length here.
    pub unit: ThreadUnit,
    /// The major diameter (for a pipe thread the one the kernel names: for NPT and NPTF the
    /// pipe's outside diameter).
    pub major: f64,
    /// The pitch.
    pub pitch: f64,
    /// Threads per inch, where the standard counts them.
    pub tpi: Option<f64>,
    /// The pitch diameter.
    pub pitch_diameter: Option<f64>,
    /// The minor diameter of the internal thread.
    pub minor_internal: Option<f64>,
    /// The root (minor) diameter of the external thread.
    pub root_external: Option<f64>,
    /// The major diameter of the internal thread, where it differs from the external one.
    pub major_internal: Option<f64>,
    /// The height (depth) of the thread.
    pub thread_height: Option<f64>,
    /// The crest clearance (trapezoidal).
    pub crest_clearance: Option<f64>,
    /// The smallest and the largest radius of the external thread's root (MJ, UNJ).
    pub root_radius: Option<[f64; 2]>,
    /// The radius at crest and root of a rounded profile (Pg).
    pub crest_root_radius: Option<f64>,
    /// E0, the pitch diameter at the small end of the external taper thread (NPT, NPTF).
    pub pitch_diameter_at_small_end: Option<f64>,
    /// L2, the length of effective thread (NPT, NPTF).
    pub effective_thread_length: Option<f64>,
}

impl ::serde::Serialize for ThreadDimensions {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ThreadDimensions", 14)?;
        __state.serialize_field("unit", &self.unit)?;
        __state.serialize_field("major", &self.major)?;
        __state.serialize_field("pitch", &self.pitch)?;
        __state.serialize_field("tpi", &self.tpi)?;
        __state.serialize_field("pitch_diameter", &self.pitch_diameter)?;
        __state.serialize_field("minor_internal", &self.minor_internal)?;
        __state.serialize_field("root_external", &self.root_external)?;
        __state.serialize_field("major_internal", &self.major_internal)?;
        __state.serialize_field("thread_height", &self.thread_height)?;
        __state.serialize_field("crest_clearance", &self.crest_clearance)?;
        __state.serialize_field("root_radius", &self.root_radius)?;
        __state.serialize_field("crest_root_radius", &self.crest_root_radius)?;
        __state.serialize_field("pitch_diameter_at_small_end", &self.pitch_diameter_at_small_end)?;
        __state.serialize_field("effective_thread_length", &self.effective_thread_length)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadDimensions {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["unit", "major", "pitch", "tpi", "pitch_diameter", "minor_internal", "root_external", "major_internal", "thread_height", "crest_clearance", "root_radius", "crest_root_radius", "pitch_diameter_at_small_end", "effective_thread_length"];
        let mut unit = None;
        let mut major = None;
        let mut pitch = None;
        let mut tpi = None;
        let mut pitch_diameter = None;
        let mut minor_internal = None;
        let mut root_external = None;
        let mut major_internal = None;
        let mut thread_height = None;
        let mut crest_clearance = None;
        let mut root_radius = None;
        let mut crest_root_radius = None;
        let mut pitch_diameter_at_small_end = None;
        let mut effective_thread_length = None;
        for __entry in ::serde::de::fields(__content, "struct ThreadDimensions", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "unit" => ::serde::de::set(&mut unit, "unit", __value)?,
                "major" => ::serde::de::set(&mut major, "major", __value)?,
                "pitch" => ::serde::de::set(&mut pitch, "pitch", __value)?,
                "tpi" => ::serde::de::set(&mut tpi, "tpi", __value)?,
                "pitch_diameter" => ::serde::de::set(&mut pitch_diameter, "pitch_diameter", __value)?,
                "minor_internal" => ::serde::de::set(&mut minor_internal, "minor_internal", __value)?,
                "root_external" => ::serde::de::set(&mut root_external, "root_external", __value)?,
                "major_internal" => ::serde::de::set(&mut major_internal, "major_internal", __value)?,
                "thread_height" => ::serde::de::set(&mut thread_height, "thread_height", __value)?,
                "crest_clearance" => ::serde::de::set(&mut crest_clearance, "crest_clearance", __value)?,
                "root_radius" => ::serde::de::set(&mut root_radius, "root_radius", __value)?,
                "crest_root_radius" => ::serde::de::set(&mut crest_root_radius, "crest_root_radius", __value)?,
                "pitch_diameter_at_small_end" => ::serde::de::set(&mut pitch_diameter_at_small_end, "pitch_diameter_at_small_end", __value)?,
                "effective_thread_length" => ::serde::de::set(&mut effective_thread_length, "effective_thread_length", __value)?,
                _ => {}
            }
        }
        Ok(ThreadDimensions {
            unit: ::serde::de::required(unit, "unit")?,
            major: ::serde::de::required(major, "major")?,
            pitch: ::serde::de::required(pitch, "pitch")?,
            tpi: ::serde::de::required(tpi, "tpi")?,
            pitch_diameter: ::serde::de::required(pitch_diameter, "pitch_diameter")?,
            minor_internal: ::serde::de::required(minor_internal, "minor_internal")?,
            root_external: ::serde::de::required(root_external, "root_external")?,
            major_internal: ::serde::de::required(major_internal, "major_internal")?,
            thread_height: ::serde::de::required(thread_height, "thread_height")?,
            crest_clearance: ::serde::de::required(crest_clearance, "crest_clearance")?,
            root_radius: ::serde::de::required(root_radius, "root_radius")?,
            crest_root_radius: ::serde::de::required(crest_root_radius, "crest_root_radius")?,
            pitch_diameter_at_small_end: ::serde::de::required(pitch_diameter_at_small_end, "pitch_diameter_at_small_end")?,
            effective_thread_length: ::serde::de::required(effective_thread_length, "effective_thread_length")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["unit", "major", "pitch", "tpi", "pitch_diameter", "minor_internal", "root_external", "major_internal", "thread_height", "crest_clearance", "root_radius", "crest_root_radius", "pitch_diameter_at_small_end", "effective_thread_length"]))
    }
}

/// A tolerance class of a catalogue thread: its name as the limits files write it (`2A`, `6g`,
/// `2G`, `close (class 3)`; `external` or `internal` for a pipe thread with one tolerance a side,
/// `nipple` or `coupling` for a hose thread), and its side. The name and the side together name
/// one class of a thread.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct ThreadClass {
    /// The class's name, without the side.
    pub name: String,
    /// The side the class is for.
    pub side: ThreadSide,
}

impl ::serde::Serialize for ThreadClass {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ThreadClass", 2)?;
        __state.serialize_field("name", &self.name)?;
        __state.serialize_field("side", &self.side)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadClass {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["name", "side"];
        let mut name = None;
        let mut side = None;
        for __entry in ::serde::de::fields(__content, "struct ThreadClass", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "name" => ::serde::de::set(&mut name, "name", __value)?,
                "side" => ::serde::de::set(&mut side, "side", __value)?,
                _ => {}
            }
        }
        Ok(ThreadClass {
            name: ::serde::de::required(name, "name")?,
            side: ::serde::de::required(side, "side")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["name", "side"]))
    }
}

/// How a rule of the threads database stands (the kernel's `Basis`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RuleBasis {
    /// Stated in a free source: the words are in a local file.
    StatedInAFreeSource,
    /// Stated in a free source, details inferred: the formula is stated, its rounding or constants
    /// were found from the numbers.
    StatedDetailsInferred,
    /// Inferred from the numbers: a rule that reproduces the table but is written in no free page.
    InferredFromTheNumbers,
    /// No rule, a true input: a committee's choice or a measured value, held as a list.
    NoRuleATrueInput,
}

impl ::serde::Serialize for RuleBasis {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            RuleBasis::StatedInAFreeSource => __serializer.serialize_unit_variant("RuleBasis", 0, "stated_in_a_free_source"),
            RuleBasis::StatedDetailsInferred => __serializer.serialize_unit_variant("RuleBasis", 1, "stated_details_inferred"),
            RuleBasis::InferredFromTheNumbers => __serializer.serialize_unit_variant("RuleBasis", 2, "inferred_from_the_numbers"),
            RuleBasis::NoRuleATrueInput => __serializer.serialize_unit_variant("RuleBasis", 3, "no_rule_a_true_input"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for RuleBasis {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["stated_in_a_free_source", "stated_details_inferred", "inferred_from_the_numbers", "no_rule_a_true_input"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "stated_in_a_free_source" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(RuleBasis::StatedInAFreeSource)
            }
            "stated_details_inferred" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(RuleBasis::StatedDetailsInferred)
            }
            "inferred_from_the_numbers" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(RuleBasis::InferredFromTheNumbers)
            }
            "no_rule_a_true_input" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(RuleBasis::NoRuleATrueInput)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// Where the sizes and the dimensions of a family stand, for a family that rests on publishers'
/// values (the knuckle, Pg and square families; the kernel's `Standing` of a family).
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct FamilyStanding {
    /// How the list of sizes stands.
    pub sizes: RuleBasis,
    /// How the dimensions stand; `None` where the family gives no dimensions beyond the diameter
    /// and the pitch.
    pub dimensions: Option<RuleBasis>,
    /// The sources the values rest on, in a few words.
    pub sources: String,
}

impl ::serde::Serialize for FamilyStanding {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("FamilyStanding", 3)?;
        __state.serialize_field("sizes", &self.sizes)?;
        __state.serialize_field("dimensions", &self.dimensions)?;
        __state.serialize_field("sources", &self.sources)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for FamilyStanding {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["sizes", "dimensions", "sources"];
        let mut sizes = None;
        let mut dimensions = None;
        let mut sources = None;
        for __entry in ::serde::de::fields(__content, "struct FamilyStanding", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "sizes" => ::serde::de::set(&mut sizes, "sizes", __value)?,
                "dimensions" => ::serde::de::set(&mut dimensions, "dimensions", __value)?,
                "sources" => ::serde::de::set(&mut sources, "sources", __value)?,
                _ => {}
            }
        }
        Ok(FamilyStanding {
            sizes: ::serde::de::required(sizes, "sizes")?,
            dimensions: ::serde::de::required(dimensions, "dimensions")?,
            sources: ::serde::de::required(sources, "sources")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["sizes", "dimensions", "sources"]))
    }
}

/// How well founded a catalogue thread is: the catalogue's grade (the kernel's catalogue
/// `Standing`), or for a custom thread that it is the user's.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum ThreadStanding {
    /// Confirmed by the standard, handbook or specification that defines it (grade A): exactly the
    /// threads that list classes ([`CatalogueThread::classes`]).
    Standard,
    /// Resting on publishers' tables (grades B and C).
    Publishers {
        /// The family's own account, where it gives one (knuckle, Pg, square).
        account: Option<FamilyStanding>,
    },
    /// A custom thread (the item `Custom`): the user's diameter and pitch on a standard's
    /// construction of its profile. No standard lists it, and it has no classes.
    UserDefined,
}

impl ::serde::Serialize for ThreadStanding {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ThreadStanding::Standard => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadStanding", 1)?;
                __state.serialize_field("type", &"standard")?;
                __state.end()
            }
            ThreadStanding::Publishers { account } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadStanding", 2)?;
                __state.serialize_field("type", &"publishers")?;
                __state.serialize_field("account", account)?;
                __state.end()
            }
            ThreadStanding::UserDefined => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadStanding", 1)?;
                __state.serialize_field("type", &"user_defined")?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadStanding {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["standard", "publishers", "user_defined"];
        let (__variant, __content) = ::serde::de::tagged(__content, "type", "internally tagged enum ThreadStanding", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "standard" => Ok(ThreadStanding::Standard),
            "publishers" => {
                const __FIELDS: &[&str] = &["account"];
                let mut account = None;
                for __entry in ::serde::de::fields(__content, "struct variant ThreadStanding::Publishers", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "account" => ::serde::de::set(&mut account, "account", __value)?,
                        _ => {}
                    }
                }
                Ok(ThreadStanding::Publishers {
                    account: ::serde::de::required(account, "account")?,
                })
            }
            "user_defined" => Ok(ThreadStanding::UserDefined),
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// A thread as data, the same view whatever its family: its designation, item and group, the unit
/// of its standard, its basic dimensions in that unit and in millimetres, its form, its tolerance
/// classes and how well founded it is, and what the designation it was read from says besides the
/// size (its starts, its hand, a class). A thread of the catalogue's lists, or a size off them that
/// the kernel works out by its family's rule (`M7x0.9`, `1/4-21 UNS`), or an internal pipe thread
/// Rc or Rp, or a custom thread (`Custom 10x1.5x60`).
#[derive(Clone, Debug, PartialEq)]
pub struct CatalogueThread {
    /// The family's designation, one spelling for every thread of the family (`1/4-20 UNC`,
    /// `Custom 10x1.5x60`); finding it again gives this thread. It names the size alone: no lead,
    /// hand or class.
    pub designation: String,
    /// Whether the catalogue lists the thread: false for a size off the catalogue's lists that the
    /// kernel works out by its family's rule (`M7x0.9`, `1/4-21 UNS`, `Tr 25x5`), for an inch
    /// buttress size off the handbook's preferred series, for the internal pipe threads Rc and Rp
    /// of the item `BSPT (R, Rp, Rc)`, and for every custom thread.
    pub listed: bool,
    /// The number of starts the designation gives by its lead: 2 for `M16xPh3P1.5` (lead 3,
    /// pitch 1.5) and `Tr 40x14(P7)` (lead 14, pitch 7); 1 for a designation that gives no lead.
    pub starts: u32,
    /// Whether the designation ends in `LH`, a left-hand thread (`M8x1-LH`, `Tr 40x7LH`).
    pub left_hand: bool,
    /// The tolerance class the designation writes after the size, as the thread's classes name it
    /// (`2A` of `1/4-20 UNC-2A`, `6g` of `M8x1-6g`, `2G` of `1/2-10 ACME-2G`, `A` of `G 1/2 A`);
    /// `None` where it writes none. A name only: [`CatalogueThread::classes`] says on which side
    /// the thread has it.
    pub class: Option<String>,
    /// The item it stands in.
    pub item: ThreadItem,
    /// The group of its item.
    pub group: ThreadGroup,
    /// The unit of its standard.
    pub unit: ThreadUnit,
    /// Its basic dimensions in the unit of its standard.
    pub dimensions: ThreadDimensions,
    /// The same dimensions in millimetres: an inch length times 25.4, unrounded.
    pub dimensions_mm: ThreadDimensions,
    /// Its form.
    pub form: ThreadForm,
    /// The tolerance classes the kernel gives limits for, each with its side, in the family's
    /// order; empty where the family has none. The taper pipe threads (R, NPT, NPTF) list their
    /// classes but have no limits of size: they are toleranced by gauging.
    pub classes: Vec<ThreadClass>,
    /// How well founded it is.
    pub standing: ThreadStanding,
    /// The size's nominal as its standard writes it, without its pitch, threads per inch or the
    /// symbol of its series: `M6` of `M6` and `M6x0.75`, `1/4` of `1/4-20 UNC`, `#10` of
    /// `#10-24 UNC`, `G 1/2`, `Tr 40` of `Tr 40x7`.
    pub nominal: String,
    /// A custom thread's profile, a V's angle as the designation was read; `None` for every other
    /// thread.
    pub custom: Option<CustomProfile>,
}

impl ::serde::Serialize for CatalogueThread {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CatalogueThread", 15)?;
        __state.serialize_field("designation", &self.designation)?;
        __state.serialize_field("listed", &self.listed)?;
        __state.serialize_field("starts", &self.starts)?;
        __state.serialize_field("left_hand", &self.left_hand)?;
        __state.serialize_field("class", &self.class)?;
        __state.serialize_field("item", &self.item)?;
        __state.serialize_field("group", &self.group)?;
        __state.serialize_field("unit", &self.unit)?;
        __state.serialize_field("dimensions", &self.dimensions)?;
        __state.serialize_field("dimensions_mm", &self.dimensions_mm)?;
        __state.serialize_field("form", &self.form)?;
        __state.serialize_field("classes", &self.classes)?;
        __state.serialize_field("standing", &self.standing)?;
        __state.serialize_field("nominal", &self.nominal)?;
        __state.serialize_field("custom", &self.custom)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CatalogueThread {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["designation", "listed", "starts", "left_hand", "class", "item", "group", "unit", "dimensions", "dimensions_mm", "form", "classes", "standing", "nominal", "custom"];
        let mut designation = None;
        let mut listed = None;
        let mut starts = None;
        let mut left_hand = None;
        let mut class = None;
        let mut item = None;
        let mut group = None;
        let mut unit = None;
        let mut dimensions = None;
        let mut dimensions_mm = None;
        let mut form = None;
        let mut classes = None;
        let mut standing = None;
        let mut nominal = None;
        let mut custom = None;
        for __entry in ::serde::de::fields(__content, "struct CatalogueThread", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "designation" => ::serde::de::set(&mut designation, "designation", __value)?,
                "listed" => ::serde::de::set(&mut listed, "listed", __value)?,
                "starts" => ::serde::de::set(&mut starts, "starts", __value)?,
                "left_hand" => ::serde::de::set(&mut left_hand, "left_hand", __value)?,
                "class" => ::serde::de::set(&mut class, "class", __value)?,
                "item" => ::serde::de::set(&mut item, "item", __value)?,
                "group" => ::serde::de::set(&mut group, "group", __value)?,
                "unit" => ::serde::de::set(&mut unit, "unit", __value)?,
                "dimensions" => ::serde::de::set(&mut dimensions, "dimensions", __value)?,
                "dimensions_mm" => ::serde::de::set(&mut dimensions_mm, "dimensions_mm", __value)?,
                "form" => ::serde::de::set(&mut form, "form", __value)?,
                "classes" => ::serde::de::set(&mut classes, "classes", __value)?,
                "standing" => ::serde::de::set(&mut standing, "standing", __value)?,
                "nominal" => ::serde::de::set(&mut nominal, "nominal", __value)?,
                "custom" => ::serde::de::set(&mut custom, "custom", __value)?,
                _ => {}
            }
        }
        Ok(CatalogueThread {
            designation: ::serde::de::required(designation, "designation")?,
            listed: ::serde::de::required(listed, "listed")?,
            starts: ::serde::de::required(starts, "starts")?,
            left_hand: ::serde::de::required(left_hand, "left_hand")?,
            class: ::serde::de::required(class, "class")?,
            item: ::serde::de::required(item, "item")?,
            group: ::serde::de::required(group, "group")?,
            unit: ::serde::de::required(unit, "unit")?,
            dimensions: ::serde::de::required(dimensions, "dimensions")?,
            dimensions_mm: ::serde::de::required(dimensions_mm, "dimensions_mm")?,
            form: ::serde::de::required(form, "form")?,
            classes: ::serde::de::required(classes, "classes")?,
            standing: ::serde::de::required(standing, "standing")?,
            nominal: ::serde::de::required(nominal, "nominal")?,
            custom: ::serde::de::required(custom, "custom")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["designation", "listed", "starts", "left_hand", "class", "item", "group", "unit", "dimensions", "dimensions_mm", "form", "classes", "standing", "nominal", "custom"]))
    }
}

/// Limits of size: the largest and smallest major, pitch and minor diameter (the kernel's
/// `Limits`). A limit the standard does not give for a side is `None`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SizeLimits {
    /// The largest major diameter.
    pub major_max: Option<f64>,
    /// The smallest major diameter.
    pub major_min: Option<f64>,
    /// The largest pitch diameter.
    pub pitch_max: Option<f64>,
    /// The smallest pitch diameter.
    pub pitch_min: Option<f64>,
    /// The largest minor diameter.
    pub minor_max: Option<f64>,
    /// The smallest minor diameter.
    pub minor_min: Option<f64>,
}

impl ::serde::Serialize for SizeLimits {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SizeLimits", 6)?;
        __state.serialize_field("major_max", &self.major_max)?;
        __state.serialize_field("major_min", &self.major_min)?;
        __state.serialize_field("pitch_max", &self.pitch_max)?;
        __state.serialize_field("pitch_min", &self.pitch_min)?;
        __state.serialize_field("minor_max", &self.minor_max)?;
        __state.serialize_field("minor_min", &self.minor_min)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SizeLimits {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["major_max", "major_min", "pitch_max", "pitch_min", "minor_max", "minor_min"];
        let mut major_max = None;
        let mut major_min = None;
        let mut pitch_max = None;
        let mut pitch_min = None;
        let mut minor_max = None;
        let mut minor_min = None;
        for __entry in ::serde::de::fields(__content, "struct SizeLimits", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "major_max" => ::serde::de::set(&mut major_max, "major_max", __value)?,
                "major_min" => ::serde::de::set(&mut major_min, "major_min", __value)?,
                "pitch_max" => ::serde::de::set(&mut pitch_max, "pitch_max", __value)?,
                "pitch_min" => ::serde::de::set(&mut pitch_min, "pitch_min", __value)?,
                "minor_max" => ::serde::de::set(&mut minor_max, "minor_max", __value)?,
                "minor_min" => ::serde::de::set(&mut minor_min, "minor_min", __value)?,
                _ => {}
            }
        }
        Ok(SizeLimits {
            major_max: ::serde::de::required(major_max, "major_max")?,
            major_min: ::serde::de::required(major_min, "major_min")?,
            pitch_max: ::serde::de::required(pitch_max, "pitch_max")?,
            pitch_min: ::serde::de::required(pitch_min, "pitch_min")?,
            minor_max: ::serde::de::required(minor_max, "minor_max")?,
            minor_min: ::serde::de::required(minor_min, "minor_min")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["major_max", "major_min", "pitch_max", "pitch_min", "minor_max", "minor_min"]))
    }
}

/// What a tolerance named by a provenance stands on (the kernel's `RestsOn`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RestsOn {
    /// The pitch diameter tolerance.
    PitchDiameterTolerance,
}

impl ::serde::Serialize for RestsOn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            RestsOn::PitchDiameterTolerance => __serializer.serialize_unit_variant("RestsOn", 0, "pitch_diameter_tolerance"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for RestsOn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["pitch_diameter_tolerance"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "pitch_diameter_tolerance" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(RestsOn::PitchDiameterTolerance)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// Where the limits of a class come from (the kernel's `Provenance`: the limits files' columns
/// `limits_from` and `tolerances_from`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LimitsProvenance {
    /// The thread and class stand in the handbook's printed tables (unified).
    HandbookTable,
    /// Worked out by the construction the handbook's tables follow (unified).
    HandbookConstruction,
    /// Printed in the specification's tables (UNJ).
    SpecificationTable,
    /// Worked out by the specification's construction (UNJ).
    SpecificationConstruction,
    /// The tolerance is printed in the handbook's table (inch buttress).
    Table,
    /// The tolerance is worked out by the handbook's formula (inch buttress).
    Formula,
    /// The deviation and both tolerances stand on the standard's own pages (metric, trapezoidal).
    Standard,
    /// The named tolerance is printed alike by two publishers (metric).
    TwoPublishers {
        /// The tolerance.
        rests_on: RestsOn,
    },
    /// The named tolerance stands on one reference page only (metric, trapezoidal).
    ReferencePage {
        /// The tolerance.
        rests_on: RestsOn,
    },
}

impl ::serde::Serialize for LimitsProvenance {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            LimitsProvenance::HandbookTable => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("LimitsProvenance", 1)?;
                __state.serialize_field("type", &"handbook_table")?;
                __state.end()
            }
            LimitsProvenance::HandbookConstruction => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("LimitsProvenance", 1)?;
                __state.serialize_field("type", &"handbook_construction")?;
                __state.end()
            }
            LimitsProvenance::SpecificationTable => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("LimitsProvenance", 1)?;
                __state.serialize_field("type", &"specification_table")?;
                __state.end()
            }
            LimitsProvenance::SpecificationConstruction => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("LimitsProvenance", 1)?;
                __state.serialize_field("type", &"specification_construction")?;
                __state.end()
            }
            LimitsProvenance::Table => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("LimitsProvenance", 1)?;
                __state.serialize_field("type", &"table")?;
                __state.end()
            }
            LimitsProvenance::Formula => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("LimitsProvenance", 1)?;
                __state.serialize_field("type", &"formula")?;
                __state.end()
            }
            LimitsProvenance::Standard => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("LimitsProvenance", 1)?;
                __state.serialize_field("type", &"standard")?;
                __state.end()
            }
            LimitsProvenance::TwoPublishers { rests_on } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("LimitsProvenance", 2)?;
                __state.serialize_field("type", &"two_publishers")?;
                __state.serialize_field("rests_on", rests_on)?;
                __state.end()
            }
            LimitsProvenance::ReferencePage { rests_on } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("LimitsProvenance", 2)?;
                __state.serialize_field("type", &"reference_page")?;
                __state.serialize_field("rests_on", rests_on)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for LimitsProvenance {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["handbook_table", "handbook_construction", "specification_table", "specification_construction", "table", "formula", "standard", "two_publishers", "reference_page"];
        let (__variant, __content) = ::serde::de::tagged(__content, "type", "internally tagged enum LimitsProvenance", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "handbook_table" => Ok(LimitsProvenance::HandbookTable),
            "handbook_construction" => Ok(LimitsProvenance::HandbookConstruction),
            "specification_table" => Ok(LimitsProvenance::SpecificationTable),
            "specification_construction" => Ok(LimitsProvenance::SpecificationConstruction),
            "table" => Ok(LimitsProvenance::Table),
            "formula" => Ok(LimitsProvenance::Formula),
            "standard" => Ok(LimitsProvenance::Standard),
            "two_publishers" => {
                const __FIELDS: &[&str] = &["rests_on"];
                let mut rests_on = None;
                for __entry in ::serde::de::fields(__content, "struct variant LimitsProvenance::TwoPublishers", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "rests_on" => ::serde::de::set(&mut rests_on, "rests_on", __value)?,
                        _ => {}
                    }
                }
                Ok(LimitsProvenance::TwoPublishers {
                    rests_on: ::serde::de::required(rests_on, "rests_on")?,
                })
            }
            "reference_page" => {
                const __FIELDS: &[&str] = &["rests_on"];
                let mut rests_on = None;
                for __entry in ::serde::de::fields(__content, "struct variant LimitsProvenance::ReferencePage", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "rests_on" => ::serde::de::set(&mut rests_on, "rests_on", __value)?,
                        _ => {}
                    }
                }
                Ok(LimitsProvenance::ReferencePage {
                    rests_on: ::serde::de::required(rests_on, "rests_on")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// The limits of size of a catalogue thread in one class (the kernel's catalogue `ClassLimits`).
#[derive(Clone, Debug, PartialEq)]
pub struct ClassLimits {
    /// The class.
    pub class: ThreadClass,
    /// The side.
    pub side: ThreadSide,
    /// The unit of `limits`, the standard's.
    pub unit: ThreadUnit,
    /// The limits in the unit of the standard. Which limits a side has is the thread's family's to
    /// say; the others are `None`.
    pub limits: SizeLimits,
    /// The limits in millimetres as the limits files write them: an inch limit times 25.4 rounded
    /// to four places, a millimetre limit as it is.
    pub limits_mm: SizeLimits,
    /// Where the limits come from, for the families that say (unified, UNJ, metric, inch buttress,
    /// Whitworth, hose, STI, trapezoidal).
    pub provenance: Option<LimitsProvenance>,
}

impl ::serde::Serialize for ClassLimits {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ClassLimits", 6)?;
        __state.serialize_field("class", &self.class)?;
        __state.serialize_field("side", &self.side)?;
        __state.serialize_field("unit", &self.unit)?;
        __state.serialize_field("limits", &self.limits)?;
        __state.serialize_field("limits_mm", &self.limits_mm)?;
        __state.serialize_field("provenance", &self.provenance)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ClassLimits {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["class", "side", "unit", "limits", "limits_mm", "provenance"];
        let mut class = None;
        let mut side = None;
        let mut unit = None;
        let mut limits = None;
        let mut limits_mm = None;
        let mut provenance = None;
        for __entry in ::serde::de::fields(__content, "struct ClassLimits", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "class" => ::serde::de::set(&mut class, "class", __value)?,
                "side" => ::serde::de::set(&mut side, "side", __value)?,
                "unit" => ::serde::de::set(&mut unit, "unit", __value)?,
                "limits" => ::serde::de::set(&mut limits, "limits", __value)?,
                "limits_mm" => ::serde::de::set(&mut limits_mm, "limits_mm", __value)?,
                "provenance" => ::serde::de::set(&mut provenance, "provenance", __value)?,
                _ => {}
            }
        }
        Ok(ClassLimits {
            class: ::serde::de::required(class, "class")?,
            side: ::serde::de::required(side, "side")?,
            unit: ::serde::de::required(unit, "unit")?,
            limits: ::serde::de::required(limits, "limits")?,
            limits_mm: ::serde::de::required(limits_mm, "limits_mm")?,
            provenance: ::serde::de::required(provenance, "provenance")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["class", "side", "unit", "limits", "limits_mm", "provenance"]))
    }
}

/// A table of tap drills (the kernel's `tap_drills::Series`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DrillTable {
    /// ISO 2306 table 1: ISO metric coarse threads, 1 to 56 mm.
    MetricCoarse,
    /// ISO 2306 table 2: ISO metric fine threads, 2.5 x 0.35 to 52 x 4.
    MetricFine,
    /// ISO 2306 table 3: UNC, No. 1 to 2 in.
    Unc,
    /// ISO 2306 table 4: UNF, No. 0 to 1 1/2 in.
    Unf,
    /// ISO 2306 table 5: G (ISO 228-1), 1/8 to 2.
    G,
    /// ISO 2306 table 6: Rp (ISO 7-1), 1/8 to 2.
    Rp,
    /// The federal handbook H28 (1969), appendix A3, tables A3.1 and A3.2: unified threads, several
    /// inch drills each.
    Handbook,
}

impl ::serde::Serialize for DrillTable {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            DrillTable::MetricCoarse => __serializer.serialize_unit_variant("DrillTable", 0, "metric_coarse"),
            DrillTable::MetricFine => __serializer.serialize_unit_variant("DrillTable", 1, "metric_fine"),
            DrillTable::Unc => __serializer.serialize_unit_variant("DrillTable", 2, "unc"),
            DrillTable::Unf => __serializer.serialize_unit_variant("DrillTable", 3, "unf"),
            DrillTable::G => __serializer.serialize_unit_variant("DrillTable", 4, "g"),
            DrillTable::Rp => __serializer.serialize_unit_variant("DrillTable", 5, "rp"),
            DrillTable::Handbook => __serializer.serialize_unit_variant("DrillTable", 6, "handbook"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for DrillTable {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["metric_coarse", "metric_fine", "unc", "unf", "g", "rp", "handbook"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "metric_coarse" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillTable::MetricCoarse)
            }
            "metric_fine" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillTable::MetricFine)
            }
            "unc" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillTable::Unc)
            }
            "unf" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillTable::Unf)
            }
            "g" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillTable::G)
            }
            "rp" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillTable::Rp)
            }
            "handbook" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillTable::Handbook)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// Where a tap drill comes from (the kernel's catalogue `TapDrillFrom`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TapDrillFrom {
    /// A table of tap drills.
    Table {
        /// The table.
        table: DrillTable,
    },
    /// The Pg family's rule: d1 rounded half up to 0.1 mm.
    PgRule,
    /// The internal thread's basic minor diameter, to 0.001 mm: the one drill of a custom thread,
    /// which no standard gives a drill.
    BasicMinor,
}

impl ::serde::Serialize for TapDrillFrom {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            TapDrillFrom::Table { table } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("TapDrillFrom", 2)?;
                __state.serialize_field("type", &"table")?;
                __state.serialize_field("table", table)?;
                __state.end()
            }
            TapDrillFrom::PgRule => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("TapDrillFrom", 1)?;
                __state.serialize_field("type", &"pg_rule")?;
                __state.end()
            }
            TapDrillFrom::BasicMinor => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("TapDrillFrom", 1)?;
                __state.serialize_field("type", &"basic_minor")?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for TapDrillFrom {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["table", "pg_rule", "basic_minor"];
        let (__variant, __content) = ::serde::de::tagged(__content, "type", "internally tagged enum TapDrillFrom", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "table" => {
                const __FIELDS: &[&str] = &["table"];
                let mut table = None;
                for __entry in ::serde::de::fields(__content, "struct variant TapDrillFrom::Table", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "table" => ::serde::de::set(&mut table, "table", __value)?,
                        _ => {}
                    }
                }
                Ok(TapDrillFrom::Table {
                    table: ::serde::de::required(table, "table")?,
                })
            }
            "pg_rule" => Ok(TapDrillFrom::PgRule),
            "basic_minor" => Ok(TapDrillFrom::BasicMinor),
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// The class a drill is given for (the kernel's `tap_drills::Class`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DrillClass {
    /// ISO 2306: one drill for every tolerance class of the thread.
    Iso,
    /// The handbook's table A3.1, classes 1B and 2B.
    B1And2B,
    /// The handbook's table A3.2, class 3B.
    B3,
}

impl ::serde::Serialize for DrillClass {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            DrillClass::Iso => __serializer.serialize_unit_variant("DrillClass", 0, "iso_2306"),
            DrillClass::B1And2B => __serializer.serialize_unit_variant("DrillClass", 1, "1b_and_2b"),
            DrillClass::B3 => __serializer.serialize_unit_variant("DrillClass", 2, "3b"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for DrillClass {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["iso_2306", "1b_and_2b", "3b"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "iso_2306" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillClass::Iso)
            }
            "1b_and_2b" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillClass::B1And2B)
            }
            "3b" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillClass::B3)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// Which readings of the handbook's tables have a drill's line (the kernel's
/// `tap_drills::Editions`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DrillEditions {
    /// Both: the 1969 handbook and the 1991 federal standard.
    Both,
    /// Only the 1969 handbook's reading.
    Only1969,
    /// Only the 1991 federal standard's reading.
    Only1991,
}

impl ::serde::Serialize for DrillEditions {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            DrillEditions::Both => __serializer.serialize_unit_variant("DrillEditions", 0, "both"),
            DrillEditions::Only1969 => __serializer.serialize_unit_variant("DrillEditions", 1, "only1969"),
            DrillEditions::Only1991 => __serializer.serialize_unit_variant("DrillEditions", 2, "only1991"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for DrillEditions {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["both", "only1969", "only1991"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "both" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillEditions::Both)
            }
            "only1969" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillEditions::Only1969)
            }
            "only1991" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillEditions::Only1991)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// What a cell of the handbook's tap drill tables printed otherwise than the rule is (the kernel's
/// `tap_drills::Quantity`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DrillQuantity {
    /// The percentage of thread the drill leaves.
    PercentOfThread,
    /// The probable mean oversize.
    ProbableOversize,
    /// The percentage of thread at the probable hole.
    PercentAtProbableHole,
}

impl ::serde::Serialize for DrillQuantity {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            DrillQuantity::PercentOfThread => __serializer.serialize_unit_variant("DrillQuantity", 0, "percent_of_thread"),
            DrillQuantity::ProbableOversize => __serializer.serialize_unit_variant("DrillQuantity", 1, "probable_oversize"),
            DrillQuantity::PercentAtProbableHole => __serializer.serialize_unit_variant("DrillQuantity", 2, "percent_at_probable_hole"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for DrillQuantity {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["percent_of_thread", "probable_oversize", "percent_at_probable_hole"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "percent_of_thread" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillQuantity::PercentOfThread)
            }
            "probable_oversize" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillQuantity::ProbableOversize)
            }
            "percent_at_probable_hole" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(DrillQuantity::PercentAtProbableHole)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// A cell of a drill's line kept as printed, with the rule's value beside it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeptDrillCell {
    /// What the cell is.
    pub quantity: DrillQuantity,
    /// The printed value (a percentage, or an oversize in inches).
    pub printed: f64,
    /// The value the rule gives.
    pub rule: f64,
}

impl ::serde::Serialize for KeptDrillCell {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("KeptDrillCell", 3)?;
        __state.serialize_field("quantity", &self.quantity)?;
        __state.serialize_field("printed", &self.printed)?;
        __state.serialize_field("rule", &self.rule)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for KeptDrillCell {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["quantity", "printed", "rule"];
        let mut quantity = None;
        let mut printed = None;
        let mut rule = None;
        for __entry in ::serde::de::fields(__content, "struct KeptDrillCell", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "quantity" => ::serde::de::set(&mut quantity, "quantity", __value)?,
                "printed" => ::serde::de::set(&mut printed, "printed", __value)?,
                "rule" => ::serde::de::set(&mut rule, "rule", __value)?,
                _ => {}
            }
        }
        Ok(KeptDrillCell {
            quantity: ::serde::de::required(quantity, "quantity")?,
            printed: ::serde::de::required(printed, "printed")?,
            rule: ::serde::de::required(rule, "rule")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["quantity", "printed", "rule"]))
    }
}

/// A drill as its table gives it (the kernel's `tap_drills::Drill`).
#[derive(Clone, Debug, PartialEq)]
pub struct TableDrill {
    /// The class it is given for.
    pub class: DrillClass,
    /// The drill's diameter in the table's unit, as printed (ISO 2306 to 0.01 mm, the handbook to
    /// 0.0001 in).
    pub diameter: f64,
    /// The unit of the table.
    pub unit: ThreadUnit,
    /// The diameter in millimetres (for the handbook, the inch diameter times 25.4 rounded to four
    /// places).
    pub diameter_mm: f64,
    /// The drill's name as a fraction of an inch (`17/64`, `1-25/32`, `2`) when it is a whole
    /// number of 64ths; `None` for a number, letter or decimal drill and for the ISO drills.
    pub fraction: Option<String>,
    /// The percentage of thread the drill leaves, a whole number (100 per cent is 1.299038 pitches
    /// on the diameter). The handbook prints it; for ISO 2306 it is the database's arithmetic, and
    /// `None` for the pipe threads.
    pub percent_of_thread: Option<i64>,
    /// The probable mean oversize of the hole, inches (the handbook, for its smaller threads).
    pub probable_oversize: Option<f64>,
    /// The probable hole: the drill plus the oversize, inches.
    pub probable_hole: Option<f64>,
    /// The probable hole in millimetres, rounded to four places.
    pub probable_hole_mm: Option<f64>,
    /// The percentage of thread at the probable hole.
    pub percent_at_probable_hole: Option<i64>,
    /// ISO 2306 marks the drill as not shown in ISO/R 235.
    pub not_in_iso_r_235: bool,
    /// The readings of the handbook's tables that have the line (`None` for ISO 2306).
    pub editions: Option<DrillEditions>,
    /// The cells of the line kept as printed, each with the value the rule gives.
    pub kept_as_printed: Vec<KeptDrillCell>,
}

impl ::serde::Serialize for TableDrill {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("TableDrill", 13)?;
        __state.serialize_field("class", &self.class)?;
        __state.serialize_field("diameter", &self.diameter)?;
        __state.serialize_field("unit", &self.unit)?;
        __state.serialize_field("diameter_mm", &self.diameter_mm)?;
        __state.serialize_field("fraction", &self.fraction)?;
        __state.serialize_field("percent_of_thread", &self.percent_of_thread)?;
        __state.serialize_field("probable_oversize", &self.probable_oversize)?;
        __state.serialize_field("probable_hole", &self.probable_hole)?;
        __state.serialize_field("probable_hole_mm", &self.probable_hole_mm)?;
        __state.serialize_field("percent_at_probable_hole", &self.percent_at_probable_hole)?;
        __state.serialize_field("not_in_iso_r_235", &self.not_in_iso_r_235)?;
        __state.serialize_field("editions", &self.editions)?;
        __state.serialize_field("kept_as_printed", &self.kept_as_printed)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for TableDrill {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["class", "diameter", "unit", "diameter_mm", "fraction", "percent_of_thread", "probable_oversize", "probable_hole", "probable_hole_mm", "percent_at_probable_hole", "not_in_iso_r_235", "editions", "kept_as_printed"];
        let mut class = None;
        let mut diameter = None;
        let mut unit = None;
        let mut diameter_mm = None;
        let mut fraction = None;
        let mut percent_of_thread = None;
        let mut probable_oversize = None;
        let mut probable_hole = None;
        let mut probable_hole_mm = None;
        let mut percent_at_probable_hole = None;
        let mut not_in_iso_r_235 = None;
        let mut editions = None;
        let mut kept_as_printed = None;
        for __entry in ::serde::de::fields(__content, "struct TableDrill", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "class" => ::serde::de::set(&mut class, "class", __value)?,
                "diameter" => ::serde::de::set(&mut diameter, "diameter", __value)?,
                "unit" => ::serde::de::set(&mut unit, "unit", __value)?,
                "diameter_mm" => ::serde::de::set(&mut diameter_mm, "diameter_mm", __value)?,
                "fraction" => ::serde::de::set(&mut fraction, "fraction", __value)?,
                "percent_of_thread" => ::serde::de::set(&mut percent_of_thread, "percent_of_thread", __value)?,
                "probable_oversize" => ::serde::de::set(&mut probable_oversize, "probable_oversize", __value)?,
                "probable_hole" => ::serde::de::set(&mut probable_hole, "probable_hole", __value)?,
                "probable_hole_mm" => ::serde::de::set(&mut probable_hole_mm, "probable_hole_mm", __value)?,
                "percent_at_probable_hole" => ::serde::de::set(&mut percent_at_probable_hole, "percent_at_probable_hole", __value)?,
                "not_in_iso_r_235" => ::serde::de::set(&mut not_in_iso_r_235, "not_in_iso_r_235", __value)?,
                "editions" => ::serde::de::set(&mut editions, "editions", __value)?,
                "kept_as_printed" => ::serde::de::set(&mut kept_as_printed, "kept_as_printed", __value)?,
                _ => {}
            }
        }
        Ok(TableDrill {
            class: ::serde::de::required(class, "class")?,
            diameter: ::serde::de::required(diameter, "diameter")?,
            unit: ::serde::de::required(unit, "unit")?,
            diameter_mm: ::serde::de::required(diameter_mm, "diameter_mm")?,
            fraction: ::serde::de::required(fraction, "fraction")?,
            percent_of_thread: ::serde::de::required(percent_of_thread, "percent_of_thread")?,
            probable_oversize: ::serde::de::required(probable_oversize, "probable_oversize")?,
            probable_hole: ::serde::de::required(probable_hole, "probable_hole")?,
            probable_hole_mm: ::serde::de::required(probable_hole_mm, "probable_hole_mm")?,
            percent_at_probable_hole: ::serde::de::required(percent_at_probable_hole, "percent_at_probable_hole")?,
            not_in_iso_r_235: ::serde::de::required(not_in_iso_r_235, "not_in_iso_r_235")?,
            editions: ::serde::de::required(editions, "editions")?,
            kept_as_printed: ::serde::de::required(kept_as_printed, "kept_as_printed")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["class", "diameter", "unit", "diameter_mm", "fraction", "percent_of_thread", "probable_oversize", "probable_hole", "probable_hole_mm", "percent_at_probable_hole", "not_in_iso_r_235", "editions", "kept_as_printed"]))
    }
}

/// A tap drill of a catalogue thread (the kernel's catalogue `TapDrill`).
#[derive(Clone, Debug, PartialEq)]
pub struct TapDrill {
    /// Where it comes from.
    pub from: TapDrillFrom,
    /// The drill's diameter in millimetres.
    pub diameter_mm: f64,
    /// The drill as its table gives it; `None` for the Pg rule and a custom thread's basic minor
    /// diameter.
    pub drill: Option<TableDrill>,
}

impl ::serde::Serialize for TapDrill {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("TapDrill", 3)?;
        __state.serialize_field("from", &self.from)?;
        __state.serialize_field("diameter_mm", &self.diameter_mm)?;
        __state.serialize_field("drill", &self.drill)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for TapDrill {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["from", "diameter_mm", "drill"];
        let mut from = None;
        let mut diameter_mm = None;
        let mut drill = None;
        for __entry in ::serde::de::fields(__content, "struct TapDrill", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "from" => ::serde::de::set(&mut from, "from", __value)?,
                "diameter_mm" => ::serde::de::set(&mut diameter_mm, "diameter_mm", __value)?,
                "drill" => ::serde::de::set(&mut drill, "drill", __value)?,
                _ => {}
            }
        }
        Ok(TapDrill {
            from: ::serde::de::required(from, "from")?,
            diameter_mm: ::serde::de::required(diameter_mm, "diameter_mm")?,
            drill: ::serde::de::required(drill, "drill")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["from", "diameter_mm", "drill"]))
    }
}

/// The one drill a tapped hole of a thread takes (the kernel's catalogue `DefaultDrill`), with the
/// table it comes from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DefaultDrill {
    /// The drill's diameter in millimetres.
    pub diameter_mm: f64,
    /// The unit of the table the drill comes from: inches for the federal handbook's drills,
    /// millimetres for ISO 2306's, and millimetres for a drill from no table (the Pg rule, ISO
    /// 2306's rule for a size its tables do not list, an internal minor diameter).
    pub unit: ThreadUnit,
    /// The table it comes from; `None` for a drill from no table.
    pub from_table: Option<DrillTable>,
}

impl ::serde::Serialize for DefaultDrill {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("DefaultDrill", 3)?;
        __state.serialize_field("diameter_mm", &self.diameter_mm)?;
        __state.serialize_field("unit", &self.unit)?;
        __state.serialize_field("from_table", &self.from_table)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for DefaultDrill {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["diameter_mm", "unit", "from_table"];
        let mut diameter_mm = None;
        let mut unit = None;
        let mut from_table = None;
        for __entry in ::serde::de::fields(__content, "struct DefaultDrill", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "diameter_mm" => ::serde::de::set(&mut diameter_mm, "diameter_mm", __value)?,
                "unit" => ::serde::de::set(&mut unit, "unit", __value)?,
                "from_table" => ::serde::de::set(&mut from_table, "from_table", __value)?,
                _ => {}
            }
        }
        Ok(DefaultDrill {
            diameter_mm: ::serde::de::required(diameter_mm, "diameter_mm")?,
            unit: ::serde::de::required(unit, "unit")?,
            from_table: ::serde::de::required(from_table, "from_table")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["diameter_mm", "unit", "from_table"]))
    }
}

/// The basic groove of a thread on one side (the kernel's catalogue `Groove`): the space between
/// its teeth in an axial half-plane, radii from the axis, as the standard's basic profile of that
/// side's member draws it with straight flanks and flat crests and roots (rounds are not modelled,
/// so every groove is a polygon a screw sweep carries exactly). Millimetres; angles in radians. A
/// modelled thread in a tolerance class is cut with a groove of the same kind at the middle of the
/// class's limits of size, with the same flanks (the kernel's `Thread::modelled_groove`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreadGroove {
    /// The angle of the groove's wall towards -z from the radial direction. With the thread's steep
    /// flank towards +z: an external groove's -z wall is a buttress thread's pressure flank, an
    /// internal groove's +z wall is (swap the two for the steep flank towards -z).
    pub flank_lo: f64,
    /// The angle of the groove's wall towards +z from the radial direction.
    pub flank_hi: f64,
    /// The radius of the teeth's crest: the major radius (external), the minor (internal).
    pub crest_r: f64,
    /// The axial width of a tooth at its crest.
    pub crest_flat: f64,
    /// The radius of the groove's root: the external thread's minor radius, the internal
    /// thread's major.
    pub root_r: f64,
    /// The basic depth of engagement: half the external crest diameter less the internal one (for a
    /// modelled thread in a class, this side's crest at the middle of the class, its mate's basic).
    pub basic_depth: f64,
    /// An internal thread's groove (a nut's, a tapped hole's): its teeth's crests towards the axis.
    pub internal: bool,
    /// A taper thread's taper on the diameter (1/16 for R, Rc, NPT and NPTF); `None` for a parallel
    /// thread. A taper thread's radii are those at its gauge plane (ISO 7-1's gauge plane, the
    /// American threads' hand-tight plane), the diameters growing towards the large end.
    pub taper: Option<f64>,
    /// A taper thread's gauge length: from the small end of the external thread to the gauge plane
    /// (ISO 7-1's basic gauge length, the hand-tight engagement L1 of NPT and NPTF). The internal
    /// thread has its gauge plane at its face.
    pub gauge_length: Option<f64>,
    /// A taper thread's external thread length from its small end: ISO 7-1's useful thread for the
    /// basic gauge length, the effective thread length L2 of NPT and NPTF.
    pub thread_length: Option<f64>,
    /// The thread's pitch: the axial length of one tooth and one groove, so that the groove is
    /// whole on its own.
    pub pitch: f64,
}

impl ::serde::Serialize for ThreadGroove {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ThreadGroove", 11)?;
        __state.serialize_field("flank_lo", &self.flank_lo)?;
        __state.serialize_field("flank_hi", &self.flank_hi)?;
        __state.serialize_field("crest_r", &self.crest_r)?;
        __state.serialize_field("crest_flat", &self.crest_flat)?;
        __state.serialize_field("root_r", &self.root_r)?;
        __state.serialize_field("basic_depth", &self.basic_depth)?;
        __state.serialize_field("internal", &self.internal)?;
        __state.serialize_field("taper", &self.taper)?;
        __state.serialize_field("gauge_length", &self.gauge_length)?;
        __state.serialize_field("thread_length", &self.thread_length)?;
        __state.serialize_field("pitch", &self.pitch)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadGroove {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["flank_lo", "flank_hi", "crest_r", "crest_flat", "root_r", "basic_depth", "internal", "taper", "gauge_length", "thread_length", "pitch"];
        let mut flank_lo = None;
        let mut flank_hi = None;
        let mut crest_r = None;
        let mut crest_flat = None;
        let mut root_r = None;
        let mut basic_depth = None;
        let mut internal = None;
        let mut taper = None;
        let mut gauge_length = None;
        let mut thread_length = None;
        let mut pitch = None;
        for __entry in ::serde::de::fields(__content, "struct ThreadGroove", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "flank_lo" => ::serde::de::set(&mut flank_lo, "flank_lo", __value)?,
                "flank_hi" => ::serde::de::set(&mut flank_hi, "flank_hi", __value)?,
                "crest_r" => ::serde::de::set(&mut crest_r, "crest_r", __value)?,
                "crest_flat" => ::serde::de::set(&mut crest_flat, "crest_flat", __value)?,
                "root_r" => ::serde::de::set(&mut root_r, "root_r", __value)?,
                "basic_depth" => ::serde::de::set(&mut basic_depth, "basic_depth", __value)?,
                "internal" => ::serde::de::set(&mut internal, "internal", __value)?,
                "taper" => ::serde::de::set(&mut taper, "taper", __value)?,
                "gauge_length" => ::serde::de::set(&mut gauge_length, "gauge_length", __value)?,
                "thread_length" => ::serde::de::set(&mut thread_length, "thread_length", __value)?,
                "pitch" => ::serde::de::set(&mut pitch, "pitch", __value)?,
                _ => {}
            }
        }
        Ok(ThreadGroove {
            flank_lo: ::serde::de::required(flank_lo, "flank_lo")?,
            flank_hi: ::serde::de::required(flank_hi, "flank_hi")?,
            crest_r: ::serde::de::required(crest_r, "crest_r")?,
            crest_flat: ::serde::de::required(crest_flat, "crest_flat")?,
            root_r: ::serde::de::required(root_r, "root_r")?,
            basic_depth: ::serde::de::required(basic_depth, "basic_depth")?,
            internal: ::serde::de::required(internal, "internal")?,
            taper: ::serde::de::required(taper, "taper")?,
            gauge_length: ::serde::de::required(gauge_length, "gauge_length")?,
            thread_length: ::serde::de::required(thread_length, "thread_length")?,
            pitch: ::serde::de::required(pitch, "pitch")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["flank_lo", "flank_hi", "crest_r", "crest_flat", "root_r", "basic_depth", "internal", "taper", "gauge_length", "thread_length", "pitch"]))
    }
}

/// Why no thread, limits or drill was given, as data: the kernel's `ThreadFailure` variant for
/// variant, another refusal of the kernel's, a class the thread does not offer, or what a
/// designation writes that its standard does not (the kernel's catalogue `Misread`). A client
/// words a refusal for its users.
#[derive(Clone, Debug, PartialEq)]
pub enum ThreadRefusal {
    /// A number is NaN or infinite.
    NotFinite {
        /// What the number is, in the kernel's words (`diameter`, `threads per inch`).
        what: String,
    },
    /// A number lies outside the range the construction is made for: above `above` and at most
    /// `up_to`.
    OutOfRange {
        /// What the number is, in the kernel's words.
        what: String,
        /// The number given.
        value: f64,
        /// The smallest value allowed (exclusive).
        above: f64,
        /// The largest value allowed (inclusive).
        up_to: f64,
    },
    /// The numbers are each in range but do not make a thread together.
    Invalid {
        /// What is wrong, in the kernel's few words.
        why: String,
    },
    /// No thread, size or class of that name or those numbers.
    NotFound {
        /// What was looked for, in the kernel's words.
        what: String,
    },
    /// The exact arithmetic would leave its range (only for absurdly large inputs).
    Arithmetic {
        /// The quantity being worked out, in the kernel's words.
        what: String,
    },
    /// The thread has no class of this name and side; the classes it has are in its view
    /// ([`CatalogueThread::classes`]). The kernel is not asked for limits.
    ClassNotOffered {
        /// The class asked for.
        class: ThreadClass,
    },
    /// An ISO metric size followed by an end shaped as a tolerance class (a grade and a letter,
    /// once or twice: `M8-5g`, `M8-6d`) that is no class of ISO 965-1.
    NotAClass {
        /// The end as written.
        class: String,
    },
    /// An ISO metric class written the same for both diameters (`M8-6g6g`), which ISO 965-1
    /// writes once (`6g`).
    RepeatedClass {
        /// The class as written.
        class: String,
    },
    /// A unified callout whose symbol (`UNC`, `UNF` or `UNEF`) names another series than its size
    /// and pitch stand in: `1/4-20 UNF` names UNF, and its size and pitch are `1/4-20 UNC`.
    SymbolMismatch {
        /// The series the symbol names.
        named: ThreadItem,
        /// The thread its size and pitch name, by its designation.
        found: String,
    },
    /// A refusal of the kernel that is not a thread failure: the routine that refused.
    Kernel {
        /// The kernel routine that refused, by its path.
        operation: String,
    },
}

impl ::serde::Serialize for ThreadRefusal {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ThreadRefusal::NotFinite { what } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadRefusal", 2)?;
                __state.serialize_field("type", &"not_finite")?;
                __state.serialize_field("what", what)?;
                __state.end()
            }
            ThreadRefusal::OutOfRange { what, value, above, up_to } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadRefusal", 5)?;
                __state.serialize_field("type", &"out_of_range")?;
                __state.serialize_field("what", what)?;
                __state.serialize_field("value", value)?;
                __state.serialize_field("above", above)?;
                __state.serialize_field("up_to", up_to)?;
                __state.end()
            }
            ThreadRefusal::Invalid { why } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadRefusal", 2)?;
                __state.serialize_field("type", &"invalid")?;
                __state.serialize_field("why", why)?;
                __state.end()
            }
            ThreadRefusal::NotFound { what } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadRefusal", 2)?;
                __state.serialize_field("type", &"not_found")?;
                __state.serialize_field("what", what)?;
                __state.end()
            }
            ThreadRefusal::Arithmetic { what } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadRefusal", 2)?;
                __state.serialize_field("type", &"arithmetic")?;
                __state.serialize_field("what", what)?;
                __state.end()
            }
            ThreadRefusal::ClassNotOffered { class } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadRefusal", 2)?;
                __state.serialize_field("type", &"class_not_offered")?;
                __state.serialize_field("class", class)?;
                __state.end()
            }
            ThreadRefusal::NotAClass { class } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadRefusal", 2)?;
                __state.serialize_field("type", &"not_a_class")?;
                __state.serialize_field("class", class)?;
                __state.end()
            }
            ThreadRefusal::RepeatedClass { class } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadRefusal", 2)?;
                __state.serialize_field("type", &"repeated_class")?;
                __state.serialize_field("class", class)?;
                __state.end()
            }
            ThreadRefusal::SymbolMismatch { named, found } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadRefusal", 3)?;
                __state.serialize_field("type", &"symbol_mismatch")?;
                __state.serialize_field("named", named)?;
                __state.serialize_field("found", found)?;
                __state.end()
            }
            ThreadRefusal::Kernel { operation } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("ThreadRefusal", 2)?;
                __state.serialize_field("type", &"kernel")?;
                __state.serialize_field("operation", operation)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ThreadRefusal {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["not_finite", "out_of_range", "invalid", "not_found", "arithmetic", "class_not_offered", "not_a_class", "repeated_class", "symbol_mismatch", "kernel"];
        let (__variant, __content) = ::serde::de::tagged(__content, "type", "internally tagged enum ThreadRefusal", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "not_finite" => {
                const __FIELDS: &[&str] = &["what"];
                let mut what = None;
                for __entry in ::serde::de::fields(__content, "struct variant ThreadRefusal::NotFinite", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "what" => ::serde::de::set(&mut what, "what", __value)?,
                        _ => {}
                    }
                }
                Ok(ThreadRefusal::NotFinite {
                    what: ::serde::de::required(what, "what")?,
                })
            }
            "out_of_range" => {
                const __FIELDS: &[&str] = &["what", "value", "above", "up_to"];
                let mut what = None;
                let mut value = None;
                let mut above = None;
                let mut up_to = None;
                for __entry in ::serde::de::fields(__content, "struct variant ThreadRefusal::OutOfRange", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "what" => ::serde::de::set(&mut what, "what", __value)?,
                        "value" => ::serde::de::set(&mut value, "value", __value)?,
                        "above" => ::serde::de::set(&mut above, "above", __value)?,
                        "up_to" => ::serde::de::set(&mut up_to, "up_to", __value)?,
                        _ => {}
                    }
                }
                Ok(ThreadRefusal::OutOfRange {
                    what: ::serde::de::required(what, "what")?,
                    value: ::serde::de::required(value, "value")?,
                    above: ::serde::de::required(above, "above")?,
                    up_to: ::serde::de::required(up_to, "up_to")?,
                })
            }
            "invalid" => {
                const __FIELDS: &[&str] = &["why"];
                let mut why = None;
                for __entry in ::serde::de::fields(__content, "struct variant ThreadRefusal::Invalid", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "why" => ::serde::de::set(&mut why, "why", __value)?,
                        _ => {}
                    }
                }
                Ok(ThreadRefusal::Invalid {
                    why: ::serde::de::required(why, "why")?,
                })
            }
            "not_found" => {
                const __FIELDS: &[&str] = &["what"];
                let mut what = None;
                for __entry in ::serde::de::fields(__content, "struct variant ThreadRefusal::NotFound", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "what" => ::serde::de::set(&mut what, "what", __value)?,
                        _ => {}
                    }
                }
                Ok(ThreadRefusal::NotFound {
                    what: ::serde::de::required(what, "what")?,
                })
            }
            "arithmetic" => {
                const __FIELDS: &[&str] = &["what"];
                let mut what = None;
                for __entry in ::serde::de::fields(__content, "struct variant ThreadRefusal::Arithmetic", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "what" => ::serde::de::set(&mut what, "what", __value)?,
                        _ => {}
                    }
                }
                Ok(ThreadRefusal::Arithmetic {
                    what: ::serde::de::required(what, "what")?,
                })
            }
            "class_not_offered" => {
                const __FIELDS: &[&str] = &["class"];
                let mut class = None;
                for __entry in ::serde::de::fields(__content, "struct variant ThreadRefusal::ClassNotOffered", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "class" => ::serde::de::set(&mut class, "class", __value)?,
                        _ => {}
                    }
                }
                Ok(ThreadRefusal::ClassNotOffered {
                    class: ::serde::de::required(class, "class")?,
                })
            }
            "not_a_class" => {
                const __FIELDS: &[&str] = &["class"];
                let mut class = None;
                for __entry in ::serde::de::fields(__content, "struct variant ThreadRefusal::NotAClass", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "class" => ::serde::de::set(&mut class, "class", __value)?,
                        _ => {}
                    }
                }
                Ok(ThreadRefusal::NotAClass {
                    class: ::serde::de::required(class, "class")?,
                })
            }
            "repeated_class" => {
                const __FIELDS: &[&str] = &["class"];
                let mut class = None;
                for __entry in ::serde::de::fields(__content, "struct variant ThreadRefusal::RepeatedClass", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "class" => ::serde::de::set(&mut class, "class", __value)?,
                        _ => {}
                    }
                }
                Ok(ThreadRefusal::RepeatedClass {
                    class: ::serde::de::required(class, "class")?,
                })
            }
            "symbol_mismatch" => {
                const __FIELDS: &[&str] = &["named", "found"];
                let mut named = None;
                let mut found = None;
                for __entry in ::serde::de::fields(__content, "struct variant ThreadRefusal::SymbolMismatch", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "named" => ::serde::de::set(&mut named, "named", __value)?,
                        "found" => ::serde::de::set(&mut found, "found", __value)?,
                        _ => {}
                    }
                }
                Ok(ThreadRefusal::SymbolMismatch {
                    named: ::serde::de::required(named, "named")?,
                    found: ::serde::de::required(found, "found")?,
                })
            }
            "kernel" => {
                const __FIELDS: &[&str] = &["operation"];
                let mut operation = None;
                for __entry in ::serde::de::fields(__content, "struct variant ThreadRefusal::Kernel", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "operation" => ::serde::de::set(&mut operation, "operation", __value)?,
                        _ => {}
                    }
                }
                Ok(ThreadRefusal::Kernel {
                    operation: ::serde::de::required(operation, "operation")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}
