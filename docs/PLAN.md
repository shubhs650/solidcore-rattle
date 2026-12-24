<!-- SPDX-License-Identifier: Apache-2.0 -->

# Plan

The end state is a complete, independent Rattle kernel, maintained for years, that replaces the Rust version. **A fast
edit-build-test loop is a primary requirement, equal to correctness.** The first consumer is a finite-element mesher in
Rattle, so STEP import, B-rep topology, surface evaluation and analysis-quality surface meshing come first.

## Strategy

1. **Dialect first, idiomatic later.** Crates come across as `.rs` files with the smallest changes that compile, and
   the same file compiles under `rustc` where practical. `.rt` with contracts only where a contract earns its place.
2. **Automate the port.** `tools/port` takes the pinned source and writes the tree. Manual changes are small patches.
3. **Fix patterns, not files.** One rule for all instances, recorded in `docs/PORTING-RULES.md`.
4. **Work bottom-up,** in dependency order, with many small crates.
5. **The Rust version is the oracle,** not infallible. Match it first, and log suspected faults.

## Phases

A phase starts when the gate before it has passed. The evidence, with commands and numbers, goes to `STATUS.md`.

### Phase 0: prove the premise

Set up the toolchain; build the oracle and record its tests; audit the source; probe every risky feature; port
`solidcore-numerics`, `cad-values`, `cad-mesh` and `cad-geom` with their tests; benchmark build times; estimate the full size.

**Gate:** the four crates pass parity, and Rattle's median edit-to-binary time is at least 3 times better than
Cargo's. Report whatever the result. The benchmark isn't tuned to pass.

### Phase 1: foundations

The serialisation, error, `libm` and `spade` replacements, then `solidcore-par`, `solidcore-failure`, `cad-refusals`,
`solidcore-nurbs` and `solidcore-record`.

**Gate:** the test and differential suites pass, and record files round-trip identically between the two versions.

### Phase 2: the kernel core

Cut `solidcore-kernel` into layered crates: base, geom, geometry, intersect, brep. Port maths, curves, surfaces,
evaluation, topology, queries, intersection, healing, mass properties, primitives and booleans.

**Gate:** the matching golden units agree with the oracle.

### Phase 3: STEP to mesh, the first useful release

`solidcore-convert`, what is needed of `solidcore-ops`, `solidcore-step` and `solidcore-tess`. A command-line tool reads
STEP and writes the B-rep record, and a closed surface mesh with a CAD face ID on every triangle and the on-surface
midside point of every edge (for C3D10 elements).

**Gate:** the STEP fixtures give the same bodies, faces, closure and volumes as the oracle. So do pressure-vessel cases that
the oracle generates: cylindrical shell, 2:1 ellipsoidal and torispherical heads, cone, nozzle-to-shell junction, weld-neck flange.

### Phase 4: the full modelling kernel

Blends, offsets and shells, sweeps, threads, deform, forms, faceted, mesh fitting, hidden-line removal, develop, local
operations and STEP export.

**Gate:** every golden unit is ported and compared, with each difference explained.

### Phase 5: an independent Rattle kernel

- Memory-safety proofs for every crate that ships.
- Functional contracts, in this order: interval arithmetic and outward rounding, exact predicates, knot-vector and basis
  invariants, B-rep topology invariants, evaluation error bounds.
- Optimised run time within 1.5 times Rust's on a fixed set of benchmarks.
- `docs/MAINTAINING.md`, including how to take upstream changes with the port tool.

## Parity

- The harness runs the same inputs through both versions and compares `f64` results bit for bit. A difference has a cause:
  iteration order, a maths function, evaluation order, the compiler. A tolerance needs a named case and a written reason.
- Map iteration order is deterministic wherever it can reach a result.
- The same input gives the same kind of error.
- When results disagree, reduce the case, and check the dialect's known differences and the compiler's known bugs before
  changing the algorithm.

The other rules are in `CLAUDE.md`.
