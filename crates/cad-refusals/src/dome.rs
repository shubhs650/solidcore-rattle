// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A dome's shape and why a dome is refused (solidcore's `error::dome`, re-exported there), and
//! the refusals' words.

/// The shape of a dome on a circular or outlined face: the input an application names with its
/// refusals, so a build without a kernel has it too.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DomeShape {
    /// The quarter-ellipse meridian: on a circle, the half ellipsoid of revolution.
    Elliptical,
    /// The sphere through the rim and the apex, on a circle: a spherical cap.
    Spherical,
}

/// Why a dome is refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DomeRefusal {
    /// The face is not planar.
    NotPlanar,
    /// The face has holes; a dome takes one outline.
    Holes,
    /// The outline does not close, or an edge has no curve the kernel reads.
    OpenOutline,
    /// The outline is not star-shaped about its centroid, so the cap would fold (or the sign
    /// of its turn could not be proved).
    NotStar,
    /// The height is zero or negative.
    NonPositiveHeight,
    /// The height is not a finite number.
    NonFiniteHeight,
    /// A spherical dome needs a circular face.
    SphericalNeedsCircle,
    /// A dome cut into the body is not built yet.
    ReverseNotSupported,
}

impl ::std::fmt::Display for DomeRefusal {
    fn fmt(&self, __f: &mut ::std::fmt::Formatter<'_>) -> ::std::fmt::Result {
        match self {
            DomeRefusal::NotPlanar => __f.write_str("the face is not planar"),
            DomeRefusal::Holes => __f.write_str("the face has holes, and a dome takes one outline"),
            DomeRefusal::OpenOutline => __f.write_str("the face's outline does not close, or an edge has no curve the kernel can read"),
            DomeRefusal::NotStar => __f.write_str("the face's outline is not star-shaped about its centre, so the dome would fold over"),
            DomeRefusal::NonPositiveHeight => __f.write_str("the height must be positive"),
            DomeRefusal::NonFiniteHeight => __f.write_str("the height is not a finite number"),
            DomeRefusal::SphericalNeedsCircle => __f.write_str("a spherical dome needs a circular face"),
            DomeRefusal::ReverseNotSupported => __f.write_str("a dome cut into the body is not supported yet"),
        }
    }
}

impl ::std::error::Error for DomeRefusal {}
