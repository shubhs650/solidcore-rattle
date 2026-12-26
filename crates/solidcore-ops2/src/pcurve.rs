// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `pcurve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops1::pcurve::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::eval::pcurve as k;
use solidcore_record::brep::{
    check_curve, check_curve2, check_interval, check_surface, Budget, Curve, Curve2, Surface,
};

pub(crate) use solidcore::eval::pcurve::{drop_unsupported_knots, Error, SURFACE_GAP_MARGIN};

/// Pcurves made by the kernel's existing bare-use trim construction.
#[derive(Clone, Copy, Debug, Default)]
pub struct KernelTrims;

impl Trims for KernelTrims {
    fn trims(&self, face: &TrimFace<'_>) -> std::result::Result<Vec<Vec<Curve2>>, String> {
        use solidcore_record::brep::Loop;
        let (record, bare) = trim_sheet(face)?;
        let (body, input) =
            crate::Body::from_record_bare(&record, false, &bare).map_err(|e| e.to_string())?;
        let (made, output) = body.to_record().map_err(|e| e.to_string())?;
        let [made_face] = made.faces.as_slice() else {
            return Err("trim construction did not keep one face".into());
        };
        let uses: Vec<_> = made_face
            .loops
            .iter()
            .flat_map(|l| match l {
                Loop::Edges { edges } => edges.as_slice(),
                Loop::Vertex { .. } => &[],
            })
            .collect();
        face.loops
            .iter()
            .map(|l| {
                l.iter()
                    .map(|u| {
                        if let Some(pc) = &u.pcurve {
                            return Ok(pc.clone());
                        }
                        let id = input
                            .edges
                            .get(u.edge as usize)
                            .ok_or("input trim edge lost")?;
                        let edge = output
                            .edges
                            .iter()
                            .position(|e| e == id)
                            .ok_or("output trim edge lost")?;
                        uses.iter()
                            .find(|m| m.edge as usize == edge && m.forward == u.forward)
                            .map(|m| m.pcurve.clone())
                            .ok_or_else(|| "trim use lost".into())
                    })
                    .collect()
            })
            .collect()
    }
}

/// The parameters that bracket monotone pieces in both coordinates of a trim curve.
pub fn monotone_breaks(c: &Curve2) -> crate::Result<Vec<f64>> {
    check_curve2(c, &mut Budget::input()).map_err(|_| crate::Error::Argument)?;
    let curve = solidcore_convert::curve2(c);
    crate::session::run("pcurve::monotone_breaks", |k| {
        Ok(Ok(curve.monotone_breaks(k)?))
    })?
}

/// Whether a loop's pcurves (each paired with its forward sense) wind clockwise.
/// `None` means the kernel's certified bounds could not determine the orientation.
///
/// # Errors
/// The pcurve records are malformed or the kernel cancelled the check.
pub fn loop_is_clockwise(pcurves: &[(&Curve2, bool)]) -> crate::Result<Option<bool>> {
    let mut budget = Budget::input();
    let mut curves = Vec::new();
    for &(curve, forward) in pcurves {
        check_curve2(curve, &mut budget).map_err(|e| crate::Error::Record(e.to_string()))?;
        curves.push((solidcore_convert::curve2(curve), forward));
    }
    let curves: Vec<_> = curves
        .iter()
        .map(|(curve, forward)| (curve, *forward))
        .collect();
    crate::session::run("pcurve::loop_is_clockwise", |k| {
        k::loop_is_clockwise(k, &curves)
    })
}
