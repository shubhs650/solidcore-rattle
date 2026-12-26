// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Exact directed side normalization and compatible tensor preparation for quad caps.
//! Joins retain the preceding endpoint within the existing 1e-9 source tolerance;
//! bottom/top own tolerated tensor corner joins. No side is sampled or refitted.
pub(crate) use ::solidcore_geom::geom::form_fill::quad_cap::*;
use super::rechart::Tensor;
use crate::error::nurbs::NurbsFailure;
use crate::geom::spline_space::{embed, Space};
use crate::{Result, SolidError, Vec3};
/// Normalize four ordered source sides, embed their exact curves in compatible
/// spaces, blend and qualify the resulting positive rational tensor. Side order
/// remains bottom/right/top/left along the rim; internal reversal changes only
/// the two tensor-positive side representations, never source ownership.
pub fn construct(sides: [&[Piece<'_>]; 4]) -> Result<Tensor> {
    match support(sides)? {
        CapSupport::Tensor(tensor) => Ok(tensor),
        CapSupport::PlanarRim(_) => invalid("quad cap has no conservative regularity certificate"),
    }
}

/// Choose a tensor chart or a plane bounded by the same four exact edges.
pub fn support(sides: [&[Piece<'_>]; 4]) -> Result<CapSupport<Tensor>> {
    if sides
        .iter()
        .any(|side| side.is_empty() || side.len() > MAX_PIECES)
        || sides.iter().map(|side| side.len()).sum::<usize>() > MAX_PIECES
    {
        return invalid("quad cap needs four complete bounded sides");
    }
    let mut curves = Vec::new();
    let mut first = None;
    let mut previous = None;
    for (index, side) in sides.into_iter().enumerate() {
        let degree = side.iter().map(|piece| piece.degree).max().unwrap_or(0);
        if !(1..=MAX_DEGREE).contains(&degree) {
            return invalid("invalid quad cap curve degree");
        }
        let mut knots = Vec::new();
        knots.extend(std::iter::repeat_n(0.0, degree + 1));
        let mut points = Vec::new();
        let mut end = 0.0;
        for (piece, curve) in side.iter().enumerate() {
            let [a, b] = curve.range;
            if a != end
                || !(a < b && b <= 1.0)
                || curve.degree > degree
                || curve.controls.len() > MAX_AXIS_CONTROLS
                || curve.knots.len() != curve.controls.len() + curve.degree + 1
            {
                return invalid("quad cap curve pieces must partition a bounded unit side");
            }
            let space = Space::new(curve.degree, curve.knots.to_vec())?;
            if space.domain() != [0.0, 1.0] {
                return invalid("quad cap piece has a non-unit curve domain");
            }
            let mut row = curve.controls.to_vec();
            if !valid(&row) {
                return invalid("quad cap curve needs positive finite homogeneous controls");
            }
            let start = *row.first().ok_or_else(|| bad("empty quad cap curve"))?;
            if previous.is_some_and(|old| !join(old, start, false)) {
                return invalid("quad cap boundary pieces do not meet");
            }
            let scale = previous.map_or(1.0, |old: [f64; 4]| old[3]) / start[3];
            for point in &mut row {
                *point = point.map(|x| x * scale);
            }
            if !valid(&row) {
                return invalid("quad cap weights cannot be normalized");
            }
            first = first.or_else(|| row.first().copied());
            previous = row.last().copied();
            let space = if curve.degree == degree {
                space
            } else {
                let raised = Space::polynomial(degree, 0.0, 1.0)?;
                row = embed(&space, &row, &raised)?;
                raised
            };
            if points.len().saturating_add(row.len()) > MAX_AXIS_CONTROLS + usize::from(piece > 0) {
                return Err(SolidError::nurbs(OP, NurbsFailure::Storage));
            }
            let inside = space
                .knots()
                .get(degree + 1..space.count())
                .ok_or_else(|| bad("quad cap interior knot range"))?;
            knots.extend(inside.iter().map(|&k| a + (b - a) * k));
            knots.extend(std::iter::repeat_n(
                b,
                degree + usize::from(piece + 1 == side.len()),
            ));
            points.extend(row.into_iter().skip(usize::from(piece > 0)));
            end = b;
        }
        if end != 1.0 {
            return invalid("quad cap boundary side is incomplete");
        }
        if index >= 2 {
            knots = knots.into_iter().rev().map(|k| 1.0 - k).collect();
            points.reverse();
        }
        curves.push(Curve {
            space: Space::new(degree, knots)?,
            points,
        });
    }
    if !first.zip(previous).is_some_and(|(a, b)| join(a, b, true)) {
        return invalid("quad cap boundary positions or weights do not close");
    }
    let [bottom, right, top, left]: [Curve; 4] =
        curves.try_into().map_err(|_| bad("quad cap side count"))?;
    let (u, [bottom, top]) = compatible(&bottom, &top)?;
    let (v, [left, right]) = compatible(&left, &right)?;
    let net = super::coons(
        [u.degree(), v.degree()],
        [u.knots(), v.knots()],
        [&bottom, &top, &left, &right],
    )?;
    // Preserve the old Patch::surface projection/weight round trip exactly;
    // changing that rounding during an ownership migration would alter geometry.
    let controls = net
        .points
        .into_iter()
        .zip(net.weights)
        .map(|(point, w)| [point.x * w, point.y * w, point.z * w, w])
        .collect::<Vec<_>>();
    if !valid(&controls) {
        return invalid("quad cap has invalid homogeneous tensor controls");
    }
    let degree = [u.degree(), v.degree()];
    let count = [u.count(), v.count()];
    let knots = [u.knots().to_vec(), v.knots().to_vec()];
    let tensor = Tensor {
        degree,
        knots,
        controls,
    };
    if super::regularity::certify(
        degree,
        [&tensor.knots[0], &tensor.knots[1]],
        count,
        &tensor.controls,
    )? {
        Ok(CapSupport::Tensor(tensor))
    } else if simple_planar_rim(&tensor, count) {
        Ok(CapSupport::PlanarRim(tensor))
    } else {
        invalid("quad cap has no conservative regularity certificate")
    }
}

// A positive-weight side stays inside its control hull. Each side advances
// along its chord and stays in its own open angular sector about the centre.
// This proves the four trimmed curves form one simple wire even if a Coons
// chart for its interior folds at a nearly tangent corner.
fn simple_planar_rim(tensor: &Tensor, count: [usize; 2]) -> bool {
    use crate::eval::{planar_tensor::PlanarTensor, uv, EvalSurface, SurfaceEval};
    let surface = EvalSurface::nurbs(
        tensor.degree,
        tensor.knots.clone(),
        count,
        tensor.controls.clone(),
    );
    let domain = uv::domain(&surface);
    let surface = SurfaceEval::Eval(surface, domain);
    let Some(plane) = PlanarTensor::of(&surface, [[0.0, 1.0]; 2]) else {
        return false;
    };
    let [nu, nv] = count;
    let n = tensor.controls.len();
    let row = |side, i| match side {
        0 => i,
        1 => (i + 1) * nu - 1,
        2 => n - 1 - i,
        _ => (nv - 1 - i) * nu,
    };
    let xy = |i: usize| {
        let &[x, y, z, w] = tensor.controls.get(i)?;
        let p = Vec3::new(x / w, y / w, z / w) - plane.origin;
        Some([p.dot(plane.u), p.dot(plane.v)])
    };
    let [Some(a), Some(b), Some(c), Some(d)] = [0, 1, 2, 3].map(|side| xy(row(side, 0))) else {
        return false;
    };
    let corners = [a, b, c, d];
    let center = corners
        .iter()
        .fold([0.0; 2], |[x, y], p| [x + p[0] * 0.25, y + p[1] * 0.25]);
    let sub = |a: [f64; 2], b: [f64; 2]| [a[0] - b[0], a[1] - b[1]];
    let cross = |a: [f64; 2], b: [f64; 2]| a[0] * b[1] - a[1] * b[0];
    let scale = corners
        .iter()
        .flat_map(|&p| sub(p, center))
        .map(f64::abs)
        .fold(0.0, f64::max);
    let margin = 128.0 * f64::EPSILON * scale * scale;
    corners
        .iter()
        .zip(corners.iter().cycle().skip(1))
        .enumerate()
        .all(|(side, (&start, &end))| {
            let len = if side % 2 == 0 { nu } else { nv };
            let (a, b) = (sub(start, center), sub(end, center));
            let chord = sub(end, start);
            cross(a, b) > margin
                && (1..len).all(|i| {
                    let (Some(p), Some(previous)) = (xy(row(side, i)), xy(row(side, i - 1))) else {
                        return false;
                    };
                    let radial = sub(p, center);
                    let step = sub(p, previous);
                    step[0] * chord[0] + step[1] * chord[1] > margin
                        && (i == len - 1
                            || (cross(a, radial) > margin && cross(radial, b) > margin))
                })
        })
}
