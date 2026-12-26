# Working on solidcore-rattle

A port of the solidcore CAD kernel from Rust to Rattle. `STATUS.md` says where it stands and what comes next: read it
first, and keep it current. The goal, phases and gates are in `docs/PLAN.md`.

## Set up

```sh
scripts/setup.sh --oracle        # the pinned compiler, Bazelisk and the pinned solidcore, in ~/.cache/solidcore-rattle
```

Never build the compiler from source, and never take another build of it. If the archive's hash differs or a host is
blocked, stop and say which.

## Every day

```sh
tools/rk check [CRATE] [--tests]          # types and borrows of all crates in about 15 s, with every error
tools/rk test [CRATE] [-k TEXT] [-O]      # build and run tests, unproved; -O for the slow ones above the kernel
tools/rk quick [CRATE] [-k TEXT] [--watch] # the same tests as one program: faster, but not the ones that macros write
tools/rk build [CRATE:BINARY] [-O]        # build; -O crate by crate, or with --whole as one, which needs 13 GB for the kernel
tools/rk watch CRATE:BINARY               # build at each change, in about 0.1 s
tools/rk --also FOLDER build ...           # with a program in another folder that uses the kernel: docs/USING.md
tools/rk prove --alone CRATE              # memory safety, with Bazel; slow. Without --alone, of all below it too
tools/rk prove --joined CRATE             # its program's verdict, from the crates' own proofs, which it makes if they are missing
tools/rk prove --trial CRATE              # its open goals in seconds or minutes; proves nothing
tools/rk proved [CRATE]                   # which crates are proved as they stand
tools/port/target/release/port generate     # write crates/ from the pinned source
tools/port/target/release/port check        # crates/ is what generate writes
cargo test --workspace                    # the same files under rustc
tools/parity/parity CRATE --seeds 60      # compare with the Rust version, bit for bit
tools/parity/goldens [UNIT]... [-O]       # solidcore's own golden units, in both versions, case by case
tools/parity/tests CRATE...               # solidcore's own tests in both versions, crate by crate; the kernel takes 90 minutes
tools/parity/records                      # record files round-trip the same in both versions
tools/parity/steps                        # apps/step-mesh on every STEP fixture and vessel, in both versions
tools/parity/exports                      # solidcore's recorded bodies to STEP and back and meshed, in both versions; 1 hour
tools/parity/sorts                        # support/unstable against Rust's library
tools/parity/triangulations               # support/spade against the real crate
tools/probes/run [NAME]                   # what the compiler supports
tools/bench/compile                       # build times against Cargo; needs a quiet machine, 10 minutes
tools/bench/whole                         # the same for the whole kernel; 10 GB of disk
tools/bench/run                           # run time of optimised programs against Rust; needs a quiet machine
```

## Rules

- **Never edit `crates/` by hand.** Change a rule in `tools/port`, or save a patch with `tools/port/new-patch.sh`: one file
  for each crate, saved before any rule changes. `support/`, `apps/`, `contracts/`, `tools/` and `docs/` are written by hand.
- `solidcore-kernel` is cut into 21 crates below it (`solidcore-base`, `-geom`, `-geometry1` to `10`, `-intersect`, `-brep1` to `8`),
  `solidcore-blend` into eight, `solidcore-offset` into three, `solidcore-ops` into six and `solidcore-step` into three, by the files in `tools/port/cuts`, which
  `tools/cut/plan` writes. The crate itself has the tests and re-exports the rest. `docs/PORTING-RULES.md`, rule 18, says how to cut
  one again.
- Never delete, skip or weaken a test, loosen a tolerance or stub a function to pass a gate. A function that isn't
  ported returns an explicit "not ported" error and is listed in `STATUS.md`.
- `f64` results match the Rust version bit for bit. A tolerance needs a named case and a reason, in
  `tools/parity/accepted.json`.
- Errors count: the same input gives the same kind of error.
- No axiom, no `unproved` and no weaker contract without an entry in `docs/PROOF-STATUS.md`.
- No `unsafe` in ported code, and no C or Rust linked into the kernel. The Rust version runs as a process of its own.
- A suspected fault of upstream goes to `docs/UPSTREAM-FINDINGS.md`. Match it; don't fix it.
- When the compiler refuses something, find every instance, add one rule, and write it in `docs/PORTING-RULES.md`.
- Keep licences, notices and file headers.
- Only one worker at a time changes `tools/port` or a crate that others use.

## Pitfalls

- **Look things up.** Rattle isn't Rust, and little is known about it: `AGENTS.md`, `skills/rattle/SKILL.md` and
  `rattle/docs/GUIDE.md` in the toolchain, and `rattle/tests/dialect/README.md` for the Rust dialect.
- An unproved build checks types and borrows, but even safe code can corrupt memory in it.
- A panic ends the process, with SIGILL. `catch_unwind` never returns an error.
- When results differ, look at `docs/RATTLE-SUPPORT.md` and the dialect's known differences before the algorithm: a
  NaN's sign, the order of equal elements after an unstable sort, `size_of`, `std`'s `sin` and its like.
- Compare with `rustc` at opt-level 0. Level 1 changes the sign of some NaNs.
- Generated code names `::std::result::Result`, because some files have a `Result` of their own.
- Never run two of `tools/rk` at once in one folder: they write the same `.rk/`.
- Memory is the limit (15 GB, no swap): one optimised build, or one `rustc` build of the kernel, at a time.
- Stop only processes that you started. Watch the disk: the Rust version's `bin/` reaches tens of gigabytes.
