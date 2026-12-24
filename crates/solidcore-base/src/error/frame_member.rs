// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A frame member's refusals (named by ops' error).

/// Why an exact stock path or its section cannot be used.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// A line has no finite direction or has coordinates outside the model's range.
    Line,
    /// The circle data do not define one finite open arc.
    Arc,
    /// No finite frame can be laid square to the starting tangent.
    Frame,
    /// Two consecutive curves do not meet; the index names the later curve.
    Connection(usize),
    /// Two consecutive curves do not have the same tangent; the index names the later curve.
    Tangency(usize),
    /// Stock must have two distinct ends.
    Closed,
    /// The section reaches the bend axis; the index names that arc.
    Bend(usize),
    /// The section has no finite certified directional enclosure.
    Profile,
    /// The path is empty or exceeds the command's bound.
    Count,
}

impl ::std::fmt::Display for Refusal {
    fn fmt(&self, __f: &mut ::std::fmt::Formatter<'_>) -> ::std::fmt::Result {
        match self {
            Refusal::Line => __f.write_str("the line has no length or has invalid coordinates"),
            Refusal::Arc => __f.write_str("the arc needs a finite, open circular path"),
            Refusal::Frame => __f.write_str("no plane square to the member"),
            Refusal::Connection(__0) => write!(__f, "curve {__0} is not connected end to end in path order; pick the curves in order along the path"),
            Refusal::Tangency(__0) => write!(__f, "curve {__0} is not tangent to the previous curve; draw a bend arc"),
            Refusal::Closed => __f.write_str("not supported yet: a continuous member must have two open ends"),
            Refusal::Bend(__0) => write!(__f, "arc {__0}: the bend radius is too small for the anchored profile"),
            Refusal::Profile => __f.write_str("not supported yet: the profile has no certified bound for bend clearance"),
            Refusal::Count => __f.write_str("a member path needs 1 to 1000 curves"),
        }
    }
}

impl ::std::error::Error for Refusal {}
