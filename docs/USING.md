# Using the kernel from your own program

Your program lives in its own folder and names the crates of this one that it uses. `tools/rk` builds both together, so an
edit on either side gives a new binary at once. [`examples/mesher`](../examples/mesher) is a complete one, 60 lines long, that
reads a STEP file, meshes each part and asks something of each CAD face.

## 1. Say what there is

A `graph.json` beside your sources:

```json
{
  "crates": {
    "mesher": {
      "folder": ".",
      "root": "src/lib.rs",
      "binaries": { "mesher": "src/main.rs" },
      "deps": ["step_mesh"]
    }
  }
}
```

| Key | What it says | If it is left out |
|---|---|---|
| `folder` | where the crate is, from the folder of `graph.json` | it has to be there |
| `root` | the library's first file, from `folder` | the crate has only binaries |
| `binaries` | each binary's name and first file; it may use the library by the crate's name | none |
| `tests` | the same for test programs in files of their own | the library's `#[test]` functions are run anyway |
| `deps` | the crates that it uses, by the names that `tools/rk list` prints | none |
| `dev_deps` | the crates that only its tests use | none |
| `edition` | the Rust edition of its `.rs` files | `2024` |

A file may hold several crates. Their names must differ from the kernel's.

## 2. Build it

```sh
tools/rk --also ../mesher check mesher             # every type and borrow error, in about 2 s
tools/rk --also ../mesher build mesher:mesher      # .rk/debug/mesher
tools/rk --also ../mesher watch mesher:mesher      # again at each change of a file, of yours or of the kernel's
tools/rk --also ../mesher quick mesher --watch     # the same for the tests
tools/rk --also ../mesher build mesher:mesher -O   # .rk/release/mesher
```

The first build compiles all that the program uses of the kernel, 20 to 60 s for the whole way from STEP to a mesh. `watch` keeps
that in memory: after an edit in the example's `src/main.rs` or `src/lib.rs`, the new binary was there in 0.01 to 0.03 s, on a
machine that was busy with other builds.

### With proofs

```sh
tools/rk --also ../mesher prove --trial mesher     # what in your library has no proof yet
tools/rk --also ../mesher prove --alone mesher     # its proof, which assumes the contracts of the kernel's crates
tools/rk --also ../mesher prove --joined mesher    # all proofs joined: bazel-bin/.rk/prove/mesher/alone/mesher_program.verdict
```

The last proves everything below your program first, if that isn't in Bazel's cache, which takes most of a day for the whole kernel.
**For a program over the whole kernel, the joining needs more than the 13 GB that this port had: a machine with 32 GB by estimate, 64 GB to be safe**
([what is known](PROOF-STATUS.md#what-a-release-needs)). Each crate's own proof takes up to 13 GB.
After that an edit of yours costs only your own crates' proofs. The program that it writes is linked from proved code only, and checked once more as a
whole. An older one stays there when a build fails, so go by the command's exit status. Bazel works on a copy of your folder's `src`, so your
sources have to be there. A `.rt` file that starts with `#![dialect(Rust)]` can have contracts too, as `rattle/docs/GUIDE.md` in the toolchain says.

This was tried with a program of 20 lines over `cad-mesh`: 80 s, with `cad-mesh` and the standard library proved before.

## 3. What to call

| To | Use | It gives |
|---|---|---|
| read STEP | `step_mesh::read_step` | each part's B-rep record, its name, the STEP entity of each face, and where the assembly places it |
| mesh a part | `step_mesh::mesh` | six-node triangles in the order of a C3D10 element's face, the CAD face of each, the nodes along each CAD edge |
| judge the mesh | `Mesh::is_closed`, `folded`, `least_angle`, `volume`, `area`; `Part::measures` for the exact values | |
| walk the topology | the record itself, `solidcore_record::brep::Brep`: faces, loops, edges and vertices as lists | |
| evaluate curves and surfaces | `solidcore_convert::curve` and its neighbours, or `solidcore_convert::brep::to_kernel` for the whole body | the kernel's own types |

[`apps/step-mesh/README.md`](../apps/step-mesh/README.md) describes the mesh. Lengths are in millimetres.

## What to know first

- `.rs` files are Rattle's Rust dialect: most plain Rust compiles, without crates.io, build scripts and procedural macros.
  [`RATTLE-SUPPORT.md`](RATTLE-SUPPORT.md) lists what it refuses or does otherwise.
- A panic ends the process; `catch_unwind` never returns an error. The kernel returns its refusals as errors, so handle those,
  and run what may panic in a process of its own.
- These builds skip the proofs, and Rattle then guarantees nothing, even for safe code. One trap to know: a glob such as
  `use std::vec::*` brings in functions that check no bounds. [`PROOF-STATUS.md`](PROOF-STATUS.md) says which crates are proved
  memory-safe.
