// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::geometry` has in this crate, besides all that the crates below have under this name.



/// Right-handed orthonormal frame; z = `x_axis × y_axis` (STEP `AXIS2_PLACEMENT_3D`).
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    /// The origin.
    pub origin: [f64; 3],
    /// The unit x axis.
    pub x_axis: [f64; 3],
    /// The unit y axis, square to x.
    pub y_axis: [f64; 3],
}
