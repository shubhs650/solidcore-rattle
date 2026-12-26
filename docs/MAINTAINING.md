<!-- SPDX-License-Identifier: Apache-2.0 -->

# Maintaining the port

`crates/` is written by a tool from a pinned commit of solidcore. While that holds, upstream's changes come in by moving the pin.
Whoever wants to develop the kernel here instead can stop at any time: see "Leaving upstream".

## Where things are

| Folder | Who writes it |
|---|---|
| `crates/` | `tools/port`, from the pinned source, its rules (`docs/PORTING-RULES.md`) and `patches/`. Never by hand |
| `support/` | by hand: what replaces `serde`, `libm`, `spade`, `rayon` and others |
| `apps/` | by hand: programs of this project, over solidcore's public functions |
| `contracts/CRATE/` | by hand: the clauses that `port generate` adds to a copy of each file, and their `specs/` and `proofs/` (rule 21) |
| `patches/CRATE.patch` | `tools/port/new-patch.sh`, from an edit of `crates/CRATE` |
| `tools/port/cuts/CRATE.txt` | `tools/cut/plan`: which crate each part of a crate goes to that is too large to prove |
| `tools/port/data.txt`, `not-const.txt`, `unstable.txt`, `crates.txt` | by hand: the names that some rules need |
| `docs/parity/` | the comparisons, each of which writes its own report |

## A change of one's own

1. Edit the file in `crates/CRATE` and test it: `tools/rk watch step_mesh` or `tools/rk quick CRATE -k NAME --watch` builds at each save.
2. If the same edit is wanted in many places, write a rule in `tools/port/src` and a paragraph in `docs/PORTING-RULES.md`. Otherwise save
   it: `tools/port/new-patch.sh CRATE`. A patch holds all the changes of its crate, so save it before changing a rule.
3. `tools/port/target/release/port generate`, then `port check`.
4. Run what the edit can reach, as below.

A change of the kernel's own code, or of the blends', is a patch of the crate before its cut: `new-patch.sh --whole` says how. After it, a part
may need another place, which `port generate` or `tools/rk check` shows: make the plan again (rule 18).

## What to run

| After a change of | Run |
|---|---|
| anything | `tools/rk check --tests`, about a minute for all crates |
| one crate | `tools/rk test CRATE`, with `-O` for `solidcore-ops`, `solidcore` and `goldens` |
| a calculation | `tools/parity/parity CRATE` for the foundations, and `tools/parity/goldens UNIT` for the kernel, `-O` for all units |
| `support/serde`, `solidcore-record` | `tools/parity/records` |
| STEP, meshing, `apps/step-mesh` | `tools/parity/steps`; before a release also `tools/parity/exports` |
| `support/spade`, `support/unstable`, `support/libm` | `tools/parity/triangulations`, `tools/parity/sorts`, their tests |
| a crate that is listed as memory-safe | `tools/rk prove --alone CRATE`, and update `docs/PROOF-STATUS.md`. If its contracts or public types changed, each crate above it too |
| anything that ships, before a release | `tools/rk prove --joined step-mesh`, which proves what has changed and joins all into the program's verdict. It needs a machine with 32 GB or more: [what a release needs](PROOF-STATUS.md#what-a-release-needs) |
| what builds cost | `tools/bench/compile`, `tools/bench/whole`, on a quiet machine |
| what programs cost, against Rust | `tools/bench/run`, on a quiet machine |

A result that differs from the Rust version is a fault until it is explained. Look at `docs/RATTLE-SUPPORT.md` first: most differences so
far were a `NaN`'s sign, the order of equal elements, or a function of `std` in place of `det`.

## A contract

1. Name the function and its clause in `contracts/CRATE/clauses.txt`, and put what the clause says in `contracts/CRATE/specs/`. The
   file's `port generate` output is then a `.rt` file for Rattle, and the plain one is still what `rustc` builds.
2. `port generate`, then `tools/rk prove --trial CRATE`. It lists each open goal with all that is known there, in about 10 s for
   `cad-geom`; `--only PREFIX` narrows it.
3. Answer the goals in `contracts/CRATE/proofs/`. A loop's invariant goes in `proofs/Invariants.antt`.
4. `tools/rk prove --alone CRATE`, which is what counts, and a row in `docs/PROOF-STATUS.md`. Without `--alone` it proves all crates below too. It also notes in `docs/proofs.json` which files the
   proof was of. `tools/rk proved CRATE` then says whether the crate and all below it are proved as they stand, and fails if not.

If upstream changes such a function, its goals change too, and the trial shows which answers no longer fit.

## Taking upstream's changes

1. Put the new commit in `PINS.md` and in `scripts/setup.sh`, and run `scripts/setup.sh --oracle`. It fetches that commit only.
2. `tools/port/target/release/port audit` and `port survey` list what is new: constructs that no rule knows, and crates that aren't in
   `crates.txt`. A new dependency on a third-party crate stops the port with its name.
3. `port generate`. It stops at what it can't do, and says where:
   - *a derive's attribute, a dependency or a file has no rule*: add one.
   - *a patch doesn't apply*: generate without it (move the file away), make the edit again in the new code, and save it.
   - *the cut has no module …*: make the plan again (rule 18).
4. `tools/rk check --tests`. When the compiler refuses something, find every instance and add one rule. The dialect's
   README in the toolchain lists what it refuses and the way round it.
5. Run the tests and all comparisons. The Rust version is built from the same new commit, so it stays the reference. Upstream's
   golden numbers may have changed, which is fine as long as both versions agree.
6. Prove the changed crates again, and join them: `tools/rk prove --joined step-mesh`.
7. Update the counts in `STATUS.md`.

### What one move cost in a rehearsal

On 24 and 25 December the move was tried with solidcore's newest commit then, `69b1cc7f`, against the pinned `ba0ef954`. It changes
571 files by 104,209 lines, 123 of them new files. The pin itself stays where it is. What didn't go through by itself:

- One name in `unstable.txt` that upstream no longer has. The port stops and names it: delete the line.
- Three patches: two hunks of `solidcore-kernel-whole.patch` (`curve/curve/p2.rs`, `topology/face/p4.rs`), one of `solidcore-sweep.patch`, and
  one of `cad-geom.patch`, whose function had only moved. `patch` leaves each refused hunk in a `.rej` file beside the crate as generated
  without its patch: put the edit in the new place and save the patch again.
- The cuts of the kernel and of the blends, which don't know the new modules. Both plans came out of the tools without an edit: 23 crates
  for the kernel, two more than now, and six for the blends.
- Two places that Rattle refused, in 1.7 million lines with tests: `found.extend(faces)` for a `&Vec`, now `faces.iter().copied()`, and a test's closure
  that takes a `Box<dyn FnMut>`, now a function. Both are in patches.

No new rule was needed. `tools/rk quick` then passed on the kernel, on what lies below it and on `solidcore-offset`: 8,876 tests, with 10
ignored upstream and 4 that end by a panic. The golden units weren't compared, since that takes a Rust version of the same commit.

| Step | Time | Memory |
|---|--:|--:|
| `port generate` | 1 min | 1 GB |
| `tools/refs/run` on the kernel in one piece, both runs | 2.5 min | 9 GB |
| `tools/cut/plan solidcore-kernel` | a few minutes | |
| `tools/refs/run` on the blends in one piece, both runs, and the plan | 5 min | 2 GB |
| `tools/rk check --tests` | 2.5 min, beside other work | |

The order matters: the kernel's cut comes first, since the crates above it name its traits. For the blends, write everything below them as
usual, and then them and what is above with `--whole`:

```sh
$port generate --out /tmp/whole solidcore-numerics ... solidcore-meshfit                    # the crates before it in crates.txt
$port generate --whole --out /tmp/whole solidcore-blend solidcore-offset ... goldens        # it, and those after it
```

A test that catches a panic can't pass in Rattle. If upstream adds one, give it a line in `tools/aborts.txt` with the panic that ends
it, and an entry in `STATUS.md`. That is only for tests whose subject is the catching.

## A newer Rattle

The pinned compiler is an unofficial build of a research preview that nobody maintains. To take another build, change its address and
hash in `PINS.md` and `scripts/setup.sh`, on purpose and with the reason in `docs/DECISIONS.md`. Then `tools/probes/run --table`
shows what has changed in what it supports, and every comparison and proof has to be run again.

## Leaving upstream

To develop the kernel here without upstream, delete `tools/port`, `tools/cut`, `tools/refs` and `patches/`, and take the first line of each
file and `port check` out of the rules. The crates are ordinary code. The comparisons still work against the last pinned commit, for as long
as results are meant to stay the same. Converting a crate from `.rs` to `.rt`, for contracts, is such a step for that crate: from then on
its upstream changes are merged by hand.
