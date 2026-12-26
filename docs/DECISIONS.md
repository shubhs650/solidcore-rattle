<!-- SPDX-License-Identifier: Apache-2.0 -->

# Decisions

Technical choices, newest last, each with its reason. A later entry may replace an earlier one and says so.

1. **The port tool is written in Rust,** with `syn`, and edits the source's text by position. It has to parse Rust
   exactly, and it runs beside the oracle, which needs Rust anyway. It is no part of the kernel.
2. **The generated tree is committed.** A session or a person can build and read it without the tool, and
   `port check` shows that it is what the tool writes.
3. **The ported files compile under `rustc` too.** That tells a rule's mistake from the compiler's.
4. **serde is replaced by `support/serde`.** `Serialize` first kept serde's shape; decision 33 changed that.
   `Deserialize` is new: a value is read from a tree
   (`de::Content`), so an impl is one plain function with no visitor and no generics, which compiles quickly.
   Known differences: an error in the data doesn't name its line and column; a struct that is given as a list
   doesn't fill trailing `default` fields; a map keyed by an enum words the error for a key that isn't text in its
   own way. The *kind* of error is the same in all cases compared.
5. **`thiserror` is replaced by written impls,** and `libm` by `support/libm`, which holds the same algorithms.
6. **Examples in documentation become ordinary tests,** since Rattle has no `rustdoc`.
7. **`tools/rk` runs the builds,** in Python. `rattle build` compiles and links a program by itself, but takes no
   tests, so `rk` runs the compiler's separate steps for those and keeps their outputs by content hash.
8. **Each test runs in a process of its own,** as Rattle's own rules do, since a panic ends the process.
9. **The differential harness compares text,** in which each `f64` is written as its bits. One generated program is
   compiled by both compilers. A case that panics has to panic in both.
10. **The harness builds the oracle at opt-level 0.** At level 1, LLVM swaps the operands of some additions. That
    changes the sign of a NaN, and with it `total_cmp`'s order. See `docs/UPSTREAM-FINDINGS.md`.
11. **`LICENSE` is solidcore's file,** which carries NVIDIA's copyright line. It replaces the plain Apache-2.0 text
    that the repository started with.
12. **`cadmpeg-ir` and `solidcore-cadir` are left out** until someone asks for them. No phase's gate needs them.
13. **`catch_unwind` stays in the libraries.** The same file works under both compilers, and in Rattle the call simply never
    returns an error: a panic ends the process. Tests that catch a panic go through `support/caught`, so that no check is
    skipped. The tests that need a *library* to catch one are in `tools/aborts.txt` and `STATUS.md`.
14. **`tools/rk quick` builds many crates' tests as one program,** which is faster than one for each. `tools/rk test` stays the
    one that counts, since it runs each crate as it is and the tests that macros write.
15. **`support/flate2` is a gzip reader of our own,** since only `GzDecoder` is used, to read test cases. It checks the
    length and the CRC.
16. **`support/serde` keeps serde's buffering where it shows:** within a tagged enum an integer may stand for a variant, and an
    `f32` is rounded from an `f64`. The harness found both.
17. **The corpus' pictures aren't copied.** They are 6.7 MB, and no test reads them.
18. **`support/spade` keeps spade's source with few changes,** in place of a new triangulation, since the order in which it
    makes faces reaches solidcore's meshes. What solidcore doesn't use stays where it compiles, because spade's own tests need it.
19. **The golden comparison comes before the cut into crates.** The gate of Phase 2 is that the units agree. A cut moves code and
    changes no logic, so the same comparison then shows that the cut is right.
20. **The crates above the kernel are compiled already in Phase 2,** because the golden harness links the facade `solidcore`. Their
    gates stay in their phases.
21. **`rayon` is replaced by `support/rayon`,** a small pool without `unsafe` (see 47), and Rust's unstable sorts by
    `support/unstable`, a safe port of Rust 1.99.1's algorithms, wherever equal elements can be told apart.
22. **One patch file for each crate.** Numbered patches had to apply in order, and a change to one broke the next.
23. **`fixtures/` is in the repository** (131 MB, 6 MB compressed), since kernel tests and golden units read it. `upstream/`, NVIDIA's
    test files, isn't: `scripts/setup.sh --oracle` fetches and links it, as solidcore's own CI does.
24. **The kernel's `test-support` feature is on in `tools/rk test`, `check` and `quick` only,** as Cargo's resolver has it.
25. **Child processes aren't ported,** since Rattle can't start any. What used them to isolate cases gets a script that starts one
    process for each: `tools/parity/goldens` does so for the golden units.
26. **The Rust golden harness is built at opt-level 1.** The kernel takes 10 GB at level 3. Digests are made of `Debug` text, which
    doesn't show a NaN's sign, so what decision 10 says doesn't matter here. solidcore states that its goldens agree at 1 and 3.
27. **The kernel is cut part by part, by a plan that a program makes.** `layers.toml` names a crate for each module, but 235 of its
    links go the wrong way, and upstream cuts them by hand, one at a time. Here a minimum cut over rustc's own reference graph decides for
    each function and type. It needs no change of logic and no inverted call, and it can be made again for a newer upstream.
28. **`solidcore-kernel` stays, as the crate that re-exports the five and holds their tests.** So nothing above it changes, and a change in
    one crate's tests doesn't compile the others again. The tests see private parts, which the cut makes public for that.
29. **Rule 18 makes 13,600 parts `pub` that upstream keeps private.** They are public between the crates of the cut only by
    convention: users should keep to the paths that `solidcore` documents.
30. **`apps/step-mesh` is written here, and both compilers build it.** Upstream has no such program. It uses solidcore's public
    functions only, so the same source over the Rust crates is an exact reference, and no patch to the mesher was needed:
    the mesher keeps the curve parameters of its nodes to itself, so the program finds them again, to the last bit where the
    mesher halved an interval.
31. **A middle node is placed from its side alone,** not from a triangle, and once for each side. On an edge it is the curve's point
    as far from one end as from the other; on a surface, the nearest point to the side's middle. Both keep the map of a
    quadratic element even.
32. **The vessels' STEP files are fixtures,** made with the Rust version and kept in `fixtures/vessels`. The port has to write the same
    text when it models them, so they test the modelling and the STEP writer too.
33. **`Serialize` writes to a `&mut dyn Sink`.** serde's `serialize<S: Serializer>` needs a format's generic methods, which need
    `serialize` again, and Rattle can't generate a proof of such a cycle yet: 83 functions of `cad-values` had that one refusal.
    Now each impl is one function that isn't generic over the format. It is also shorter, and is compiled once rather than once for
    each format. The record's binary format, upstream's one hand-written `Serializer`, became a `Sink` by a patch. The wire formats
    are the same.
34. **Slow tests run optimised.** `tools/rk test -O` builds the same tests with `-O3`. Some of `solidcore-ops` take over 7 minutes each
    without it.
35. **Contracts are added to a copy, by the port tool.** A contract needs a `.rt` file. Turning ported files into `.rt` for good would end
    both the comparison with rustc on the same files and the easy merge of upstream changes. The clauses are a list of their own
    instead, so they survive a new upstream as long as the function keeps its name (rule 21).
36. **The thread pool's thread-local holds a weak reference.** Rattle asks for a proof that dropping a thread-local ends, and that of an
    `Arc` of the pool can't be had, since the pool holds jobs of any type.
37. **What an interval promises.** `cad-geom`'s interval arithmetic promises that its result holds the exact result for any two numbers
    that the operands hold. An end that is a NaN promises nothing, and no test on an interval passes with one.
38. **Optimised programs are built crate by crate.** `rattle build -O` compiles all crates as one, which takes 13 GB for the whole kernel.
    `tools/rk build -O` optimises each crate by itself and links them: 3 GB, and only the crates that changed. `--whole` gives the
    compiler's own way, which `tools/bench/compile` measures.
39. **A parallel call starts threads only when they are worth it.** rayon keeps a pool of threads. `support/rayon` can't without `unsafe`,
    so it starts them for each call, at 50 to 70 microseconds each. Most of the kernel's parallel calls are shorter than that. The caller now works
    alone until the time that its items take says that the rest is worth more than a start. The results don't depend on who does what.
40. **The kernel's largest layers are split by size, into crates with numbers.** The prover's memory grows with a crate, and
    `-geometry` and `-brep` were ten times too large for it. The numbers have no meaning of their own, and no user needs to name one of these
    crates: `solidcore-kernel` re-exports all.
41. **`solidcore-blend` is cut into eight crates** by the same tool, as its 235,000 lines are too many for one proof. Its own crate keeps its tests
    and re-exports the rest, like the kernel's. So are `-offset`, into three, `-ops`, into six, and `-step`, into three: whole, none of their proofs fits in 16 GB.
42. **The topology's store is a file of its own,** `topology/arena.rs`, by a patch after the cut. A file with contracts can't have modules in files
    below it, and `topology.rs` has many. Its path in the crate's interface is the same as before.
43. **`docs/proofs.json` remembers proofs.** Bazel knows what is proved only where its cache is, which is gigabytes and not in the repository.
    So `tools/rk prove` notes the hash of what it proved, and `tools/rk proved` compares. A change of a body below a crate shows up too,
    though the crate's own proof still holds then: `prove` finds that out in seconds.
44. **A crate is proved without its unit tests first.** The theorem of the tests takes as long and as much memory as the crate's own, and tests
    don't ship. So `tools/rk prove --alone CRATE` proves what ships, `--tests` adds the tests, and `docs/proofs.json` says which it was.
45. **`step-mesh` says that a mesh is closed only by a proved check.** The check is a hand-written pair of files, `closed.rt` with the
    contract and `closed.rustc.rs` for rustc, and `port check` compares the two like generated ones (rule 21).
46. **A large proof runs in parts.** 16 GB of memory should do for each crate. So `prove --alone` runs the compiler's own steps with fewer threads,
    and starts them again from what they have written when they hold too much. Nothing is left out: the last run links all parts into the
    theorem. The rules of the toolchain stay as they are.
47. **The thread pool keeps its threads.** It first started threads for each call. On a busy machine a new thread waits for its turn, and
    a STEP import took five times as long as on one core. Rattle's `std::lang::rust::native::thread::Scope::defer` makes a closure that borrows
    from the caller into one that any thread may run, and the scope waits for it, so a kept pool needs no `unsafe`. Whoever gives a task
    takes it back if no thread has come for it, so calls within calls can't lock each other out. `rustc` gets the old one.
48. **`goldens` stays unproved.** The plan asks for proofs of every crate that ships. `goldens` is the harness that compares the two versions, with
    557,000 lines of test code. Nothing links it, and what it runs is proved crate by crate.
49. **Data attached by an application is boxed once more.** Upstream's `Carried<P>` is generic, and Rattle's prover can't follow a downcast to such
    a type. The type isn't public, `Provenance` is unchanged, and the box costs one allocation for each tagged face or edge.
50. **A thread's memos are in a static.** Upstream keeps them in a thread-local. There a proof would have to show that dropping them ends without a
    panic. Now a call drops the memos of threads that have ended. No result depends on them, only the time that a call takes.
51. **The parts of a cut crate show only what is their own.** Each part re-exported all parts below it, which was the shortest way to keep the paths.
    The prover writes everything that a crate's interface shows into its contracts, so the last parts had 2.5 GB of them, and all crates together 69 GB.
    Now only the last part re-exports the others (rule 18). Nobody outside names a part, so nothing changes for a user.
52. **Every crate is proved in slices** (`sliced = True` in the generated build files). A program's verdict then reads only the parts of each
    proof that the program reaches. For a program over 15 crates that took 1.9 GB and 12 s, not 5.7 GB and 76 s. The price is a proof
    file about half as large again. A sliced crate can only stand on sliced ones, so all of them are, those in `support/` too.
53. **The joined proof of `step-mesh` is left to a machine with more memory.** One step of it needs over 12.5 GB already for a program that unites a box and a
    ball, and this machine allows 13.3 GB in all. Neither parts, slices, one thread nor smaller contracts help with that step (`docs/PROOF-STATUS.md`, "What a release
    needs"). Swap would go around the limit that the machine sets, so it isn't used. Until that proof is there, nothing here is called a safe release.
