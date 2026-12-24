// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Exact straight parameter-line restriction of a positive rational tensor, moved to the neutral
//! `solidcore-nurbs` with its knot-vector half and re-exported here.
pub use solidcore_nurbs::parameter_line::{
    basis_bezier, extract, restrict_row, split_basis, Error,
};
