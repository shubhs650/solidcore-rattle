// SPDX-License-Identifier: Apache-2.0
//! `step-mesh`: from a STEP file to B-rep records and closed second-order surface meshes.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use step_mesh::{Error, MeshOptions, Part, Result, export, mesh, read_step};

const USAGE: &str = "\
usage: step-mesh FILE.step [--out FOLDER] [--chord MM] [--size MM] [--angle DEGREES] [--vtk] [--no-mesh]

For each body, numbered from 1, it writes to FOLDER (by default the current one):
  FILE-1.brep.json   the exact B-rep record
  FILE-1.mesh.json   the surface as triangles with six nodes: each knows its CAD face, and the nodes in the middle
                     of sides lie on the geometry
  FILE-1.vtk         the same mesh for ParaView, with --vtk
and one FILE.summary.json with each body's faces, volume, area and whether its mesh is closed.

  --chord MM         the farthest a flat triangle may stand off the geometry (a thousandth of the body's extent)
  --size MM          the longest side of a triangle (a fifth of the body's extent)
  --angle DEGREES    the smallest angle to aim for, up to 30 (25)
  --no-mesh          only the records and the summary

It ends with 0 when every body was read, meshed and closed, or is a sheet; with 1 otherwise.
";

struct Options {
    file: PathBuf,
    out: PathBuf,
    mesh: MeshOptions,
    vtk: bool,
    is_meshed: bool,
}

fn main() -> ExitCode {
    let words: Vec<String> = std::env::args().skip(1).collect();
    if words.is_empty() || words.iter().any(|word| word == "--help" || word == "-h") {
        print!("{USAGE}");
        return ExitCode::from(if words.is_empty() { 2 } else { 0 });
    }
    let options = match options(&words) {
        Ok(options) => options,
        Err(error) => {
            eprintln!("error: {error}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    match run(&options) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::FAILURE
        }
    }
}

fn options(words: &[String]) -> Result<Options> {
    let mut file = None;
    let mut out = PathBuf::from(".");
    let mut mesh = MeshOptions::default();
    let (mut vtk, mut is_meshed) = (false, true);
    let mut words = words.iter();
    while let Some(word) = words.next() {
        let mut value = || words.next().ok_or_else(|| Error(format!("{word} needs a value")));
        match word.as_str() {
            "--out" => out = PathBuf::from(value()?),
            "--chord" => mesh.chord = Some(positive(word, value()?)?),
            "--size" => mesh.size = Some(positive(word, value()?)?),
            "--angle" => mesh.min_angle = positive(word, value()?)?,
            "--vtk" => vtk = true,
            "--no-mesh" => is_meshed = false,
            other if other.starts_with('-') => return Err(Error(format!("there is no option {other}"))),
            other if file.is_none() => file = Some(PathBuf::from(other)),
            other => return Err(Error(format!("one file at a time: {other}"))),
        }
    }
    let file = file.ok_or_else(|| Error("which file?".to_owned()))?;
    Ok(Options { file, out, mesh, vtk, is_meshed })
}

fn positive(name: &str, text: &str) -> Result<f64> {
    let number = text.parse::<f64>().ok().filter(|it| it.is_finite() && *it > 0.0);
    number.ok_or_else(|| Error(format!("{name} takes a number above 0, not {text}")))
}

/// Converts the file, and says whether all of it went well.
fn run(options: &Options) -> Result<bool> {
    let named = |path: &Path, error: std::io::Error| Error(format!("{}: {error}", path.display()));
    let bytes = std::fs::read(&options.file).map_err(|error| named(&options.file, error))?;
    let model = read_step(&String::from_utf8_lossy(&bytes))?;
    std::fs::create_dir_all(&options.out).map_err(|error| named(&options.out, error))?;
    let stem = options.file.file_stem().map_or_else(|| "body".to_owned(), |it| it.to_string_lossy().into_owned());
    let write = |name: &str, text: &str| {
        let path = options.out.join(name);
        std::fs::write(&path, text).map_err(|error| named(&path, error))
    };

    let mut is_good = !model.parts.is_empty();
    let mut entries = Vec::new();
    for (index, part) in model.parts.iter().enumerate() {
        let name = format!("{stem}-{}", index + 1);
        write(&format!("{name}.brep.json"), &export::record_json(&part.record)?)?;
        let mut entry = describe(part);
        let result = convert(part, options, &mut entry, |ending, text| write(&format!("{name}.{ending}"), text));
        match result {
            Ok(is_closed) => is_good &= is_closed || part.is_sheet,
            Err(error) => {
                is_good = false;
                let _ = write!(entry, ",\"error\":{}", quoted(&error.0));
                println!("{name}: {error}");
            }
        }
        entries.push(format!("{{{entry}}}"));
    }
    for failure in &model.failures {
        is_good = false;
        entries.push(format!("{{\"item\":{},\"error\":{}}}", failure.item, quoted(&failure.why)));
        println!("#{}: not read: {}", failure.item, failure.why);
    }
    write(&format!("{stem}.summary.json"), &format!("[{}]\n", entries.join(",\n")))?;
    Ok(is_good)
}

/// The start of a body's entry in the summary: what the file says about it.
fn describe(part: &Part) -> String {
    let record = &part.record;
    let notes: Vec<String> = part.notes.iter().map(|note| quoted(note)).collect();
    format!(
        "\"item\":{},\"name\":{},\"sheet\":{},\"faces\":{},\"edges\":{},\"vertices\":{},\"tolerance\":{:?},\
         \"notes\":[{}],\"placements\":{:?}",
        part.item,
        quoted(&part.name),
        part.is_sheet,
        record.faces.len(),
        record.edges.len(),
        record.vertices.len(),
        record.tolerance,
        notes.join(","),
        part.placements,
    )
}

/// Measures and meshes a body, adds what it finds to the body's entry in the summary, and says whether the mesh
/// is closed.
fn convert(
    part: &Part,
    options: &Options,
    entry: &mut String,
    write: impl Fn(&str, &str) -> Result<()>,
) -> Result<bool> {
    let measures = part.measures()?;
    let _ = write!(entry, ",\"volume\":{:?},\"area\":{:?}", measures.volume, measures.area);
    let faces = part.record.faces.len();
    print!("#{} {:?}: {faces} faces, {:.6} mm3, {:.6} mm2", part.item, part.name, measures.volume, measures.area);
    if !options.is_meshed {
        println!();
        return Ok(true);
    }
    let mesh = match mesh(&part.record, measures.extent, &options.mesh) {
        Ok(mesh) => mesh,
        Err(error) => {
            println!();
            return Err(error);
        }
    };
    write("mesh.json", &export::mesh_json(part, &mesh))?;
    if options.vtk {
        write("vtk", &export::mesh_vtk(part, &mesh))?;
    }
    // Nothing is inside an open mesh.
    let volume = if mesh.is_closed() { mesh.volume() } else { 0.0 };
    let _ = write!(
        entry,
        ",\"mesh\":{{\"nodes\":{},\"corners\":{},\"triangles\":{},\"closed\":{},\"open_sides\":{},\"shared_sides\":{},\
         \"volume\":{:?},\"area\":{:?},\"least_angle\":{:?},\"folded\":{}}}",
        mesh.nodes.len(),
        mesh.corner_count,
        mesh.triangles.len(),
        mesh.is_closed(),
        mesh.open_sides,
        mesh.shared_sides,
        volume,
        mesh.area(),
        mesh.least_angle(),
        mesh.folded(),
    );
    println!(
        "; {} triangles, {}, {:.6} mm3, {:.6} mm2, {:.1} degrees or more, {} folded",
        mesh.triangles.len(),
        if mesh.is_closed() { "closed" } else { "open" },
        volume,
        mesh.area(),
        mesh.least_angle(),
        mesh.folded(),
    );
    Ok(mesh.is_closed())
}

/// A JSON string.
fn quoted(text: &str) -> String {
    serde_json::to_string(&text).unwrap_or_else(|_| "\"\"".to_owned())
}
