// SPDX-License-Identifier: Apache-2.0
//! Models the pressure-vessel parts of fixtures/vessels with solidcore, and writes each as a STEP file.
//!
//!     vessels FOLDER
//!
//! tools/parity/steps compiles this over both versions of solidcore; the Rust version's files are the fixtures.
//! It takes its sines from solidcore, whose results don't depend on the compiler. Lengths are in mm. Each part is a body of revolution about z, but for its nozzle and its bolt holes.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU};

use solidcore::math::det;
use solidcore_ops::Body;
use solidcore_ops::boolean::{BooleanOp, boolean};
use solidcore_ops::sweep::{Curve, revolve};
use solidcore_step::write::product::{Header, solidcore_bodies};

type Made = Result<Body, String>;

const THICKNESS: f64 = 12.0;
/// The inner radius of the shell and its heads.
const RADIUS: f64 = 500.0;
const LENGTH: f64 = 2000.0;
/// The cylindrical part of a head, up to its weld.
const SKIRT: f64 = 50.0;
const O: [f64; 3] = [0.0; 3];
const Z: [f64; 3] = [0.0, 0.0, 1.0];

/// A point of a profile, by its distance from the axis and its height.
fn at([r, z]: [f64; 2]) -> [f64; 3] {
    [r, 0.0, z]
}

fn line(start: [f64; 2], end: [f64; 2]) -> Curve {
    Curve::Line { start: at(start), end: at(end) }
}

/// An arc in the plane of the profiles, its angles from the direction away from the axis towards z.
fn arc(center: [f64; 2], radius: f64, start: f64, end: f64) -> Curve {
    Curve::Arc { center: at(center), axis: [0.0, -1.0, 0.0], reference: [1.0, 0.0, 0.0], radius, start, end }
}

fn polygon(points: &[[f64; 2]]) -> Vec<Curve> {
    (0..points.len()).map(|i| line(points[i], points[(i + 1) % points.len()])).collect()
}

fn turned(profile: &[Curve]) -> Made {
    revolve(profile, O, Z, TAU, true).map_err(|error| error.to_string())
}

fn combined(a: Body, b: Body, op: BooleanOp) -> Made {
    boolean(a, b, op).map_err(|error| error.to_string())?.ok_or_else(|| "nothing is left".to_owned())
}

fn cylinder(origin: [f64; 3], radius: f64, height: f64) -> Made {
    solidcore_ops::body::make_cylinder(origin, radius, height).map_err(|error| error.to_string())
}

/// A tube along x from the axis of the vessel.
fn rod_along_x(height: f64, radius: f64, length: f64) -> Made {
    let points = [[0.0, height], [length, height], [length, height + radius], [0.0, height + radius]];
    revolve(&polygon(&points), at([0.0, height]), [1.0, 0.0, 0.0], TAU, true).map_err(|error| error.to_string())
}

fn shell() -> Made {
    let outer = RADIUS + THICKNESS;
    turned(&polygon(&[[RADIUS, 0.0], [outer, 0.0], [outer, LENGTH], [RADIUS, LENGTH]]))
}

/// A quarter of an ellipse from the end of its first axis, across the axis of the vessel, to that of its second.
fn quarter_ellipse(across: f64, along: f64) -> Curve {
    let w = FRAC_1_SQRT_2;
    let [a, b, c] = [at([across, 0.0]), at([across, along]), at([0.0, along])];
    Curve::Nurbs {
        degree: 2,
        points: vec![[a[0], a[1], a[2], 1.0], [b[0], b[1], b[2], w], [c[0], c[1], c[2], 1.0]],
        knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
    }
}

fn reversed(curve: Curve) -> Curve {
    match curve {
        Curve::Line { start, end } => Curve::Line { start: end, end: start },
        Curve::Nurbs { degree, mut points, knots } => {
            points.reverse();
            Curve::Nurbs { degree, points, knots: knots.iter().rev().map(|knot| 1.0 - knot).collect() }
        }
        Curve::Arc { center, axis, reference, radius, start, end } => {
            // The same arc about the opposite axis
            Curve::Arc { center, axis: axis.map(|x| -x), reference, radius, start: -end, end: -start }
        }
    }
}

/// A head from its outer and inner line, each from the skirt's top to the axis.
fn head(outer: Vec<Curve>, inner: Vec<Curve>, outer_top: f64, inner_top: f64) -> Made {
    let wall = RADIUS + THICKNESS;
    let mut profile = vec![line([RADIUS, -SKIRT], [wall, -SKIRT]), line([wall, -SKIRT], [wall, 0.0])];
    profile.extend(outer);
    profile.push(line([0.0, outer_top], [0.0, inner_top]));
    profile.extend(inner.into_iter().rev().map(reversed));
    profile.push(line([RADIUS, 0.0], [RADIUS, -SKIRT]));
    turned(&profile)
}

/// 2:1: half as deep as its radius.
fn ellipsoidal_head() -> Made {
    let (outer, depth) = (RADIUS + THICKNESS, RADIUS / 2.0);
    let top = depth + THICKNESS;
    head(vec![quarter_ellipse(outer, top)], vec![quarter_ellipse(RADIUS, depth)], top, depth)
}

/// A crown as round as the shell is wide, and a knuckle a tenth of that.
fn torispherical_head() -> Made {
    let (crown, knuckle) = (2.0 * RADIUS, 0.2 * RADIUS);
    let across = RADIUS - knuckle;
    let below = ((crown - knuckle).powi(2) - across * across).sqrt();
    let turn = det::atan2(below, across);
    let wall = |out: f64| {
        vec![
            arc([across, 0.0], knuckle + out, 0.0, turn),
            arc([0.0, -below], crown + out, turn, FRAC_PI_2),
        ]
    };
    head(wall(THICKNESS), wall(0.0), crown + THICKNESS - below, crown - below)
}

/// A reducer to half of the shell's width.
fn cone() -> Made {
    let (low, high, height) = (RADIUS, RADIUS / 2.0, 600.0);
    let slope = (low - high) / height;
    let out = THICKNESS * (1.0 + slope * slope).sqrt();
    turned(&polygon(&[[low, 0.0], [low + out, 0.0], [high + out, height], [high, height]]))
}

/// A set-in nozzle, flush with the inside of the shell.
fn nozzle_junction() -> Made {
    let (bore, wall, reach, height) = (100.0, 10.0, 712.0, 600.0);
    let length = 1200.0;
    let outside = cylinder(O, RADIUS + THICKNESS, length)?;
    let with_nozzle = combined(outside, rod_along_x(height, bore + wall, reach)?, BooleanOp::Union)?;
    let hollow = combined(with_nozzle, cylinder([0.0, 0.0, -10.0], RADIUS, length + 20.0)?, BooleanOp::Subtract)?;
    combined(hollow, rod_along_x(height, bore, reach + 10.0)?, BooleanOp::Subtract)
}

/// Like an NPS 8 class 300 flange: a raised face, a tapered hub and twelve bolt holes.
fn weld_neck_flange() -> Made {
    let bore = 101.35;
    let mut flange = turned(&polygon(&[
        [bore, 0.0],
        [134.95, 0.0],
        [134.95, 1.6],
        [190.0, 1.6],
        [190.0, 41.3],
        [130.0, 41.3],
        [109.55, 98.0],
        [109.55, 111.1],
        [bore, 111.1],
    ]))?;
    for hole in 0..12 {
        // Between the main axes, as flanges are bolted
        let (sin, cos) = det::sin_cos((f64::from(hole) + 0.5) * TAU / 12.0);
        flange = combined(flange, cylinder([165.1 * cos, 165.1 * sin, -5.0], 12.7, 60.0)?, BooleanOp::Subtract)?;
    }
    Ok(flange)
}

fn main() {
    let folder = std::env::args().nth(1).expect("a folder to write to");
    let parts: [(&str, fn() -> Made); 6] = [
        ("cylindrical-shell", shell),
        ("ellipsoidal-head", ellipsoidal_head),
        ("torispherical-head", torispherical_head),
        ("cone", cone),
        ("nozzle-junction", nozzle_junction),
        ("weld-neck-flange", weld_neck_flange),
    ];
    for (name, make) in parts {
        let header = Header {
            file_name: format!("{name}.step"),
            description: "A test case of solidcore-rattle".to_owned(),
            ..Header::default()
        };
        let text = make().and_then(|body| solidcore_bodies(&[(name, &body)], &header).map_err(|error| error.to_string()));
        match text {
            Ok(text) => {
                std::fs::write(format!("{folder}/{name}.step"), text).expect("the file can be written");
                println!("{name}: written");
            }
            Err(why) => println!("{name}: {why}"),
        }
    }
}
