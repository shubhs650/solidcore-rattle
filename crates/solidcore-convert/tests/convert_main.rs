// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Run the record conversion tests together so the kernel links once for these
//! five modules (#14926). For example, run the B-rep tests with
//! `cargo test -p solidcore-convert --test convert brep::`.
//!
//! Keep `round_trip.rs` in its own executable. It runs a child process with
//! `--exact geometry_depth_is_bounded`, which needs the unqualified test name.

#[path = "convert/brep.rs"]
mod brep;
#[path = "convert/corpus.rs"]
mod corpus;
#[path = "convert/flat_parity.rs"]
mod flat_parity;
#[path = "convert/issue_3185_label_margins.rs"]
mod issue_3185_label_margins;
#[path = "convert/order_pieces.rs"]
mod order_pieces;
#[path = "included/support/solidcraft_fixes.rs"]
mod solidcraft_fixes;
