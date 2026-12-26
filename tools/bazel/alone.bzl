# SPDX-License-Identifier: Apache-2.0
"""A crate's own proof, without those of the crates below it, in less memory than the usual rule takes."""

load("@rattle//bazel:proofs.bzl", "ProofInfo")

# The usual rule gives a theorem 12 threads, each with memory of its own. The theorem is the same with any number.
_THREADS = "3"

# The usual rule has libc grow each thread's heap by 64 MiB in huge pages and keep what is freed. That is quick with many
# threads, but takes up to 4 GB more for a crate of the kernel. This gives freed memory back, in the same processor time.
_THRIFT = {"GLIBC_TUNABLES": "glibc.malloc.top_pad=1048576:glibc.malloc.trim_threshold=16777216:glibc.malloc.mmap_threshold=1048576:glibc.malloc.tcache_count=100"}

# A crate's contracts hold most of those below it, and to write them takes over four times their size. The usual rule needs
# 12.6 GB for a crate above this many others of ours. With one thread, and thrift, that is 11.5 GB.
_MANY = 43

AloneInfo = provider(fields = {
    "all_checked": "A depset of what shows that it and each of the crates below it is proved.",
    "below": "A depset of the labels of all our crates below it.",
    "contracts": "What is written thriftily of it and of the crates below it: each File by the path of the usual one.",
    "theorems": "The same for the theorems of it and of the crates below it.",
})

def _again(ctx, action, script, renamed, threads = _THREADS):
    """The same step as `action`, with other names for its outputs, and what `renamed` has for those of its inputs."""
    outputs = {}
    for file in action.outputs.to_list():
        name = "alone/" + file.basename
        outputs[file.path] = ctx.actions.declare_directory(name) if file.is_directory else ctx.actions.declare_file(name)
    paths = {path: file.path for path, file in (outputs | renamed).items()}
    words = [paths.get(word, word) for word in action.argv]
    words[words.index("--threads") + 1] = threads
    ctx.actions.run(
        executable = script or words[0],
        arguments = words if script else words[1:],
        inputs = depset([file for file in action.inputs.to_list() if file.path not in renamed] + renamed.values()),
        outputs = outputs.values(),
        env = action.env | _THRIFT,
        mnemonic = action.mnemonic + "Alone",
        progress_message = "Checking the %s of %%{label}" % words[1],
        execution_requirements = {"resources:memory:3000": ""},
    )
    return outputs

def _alone_impl(target, ctx):
    steps = {action.mnemonic: action for action in target.actions}
    if "RattleTheorem" not in steps or ctx.label.repo_name:
        return [AloneInfo(all_checked = depset(), below = depset(), contracts = {}, theorems = {})]
    others = [dep[AloneInfo] for dep in ctx.rule.attr.deps if AloneInfo in dep]
    ours = [dep.label for dep in ctx.rule.attr.deps if not dep.label.repo_name]
    below = depset(ours, transitive = [it.below for it in others])
    contracts = {path: file for it in others for path, file in it.contracts.items()}
    theorems = {path: file for it in others for path, file in it.theorems.items()}
    if len(below.to_list()) >= _MANY and "RattleContracts" in steps:
        contracts = contracts | _again(ctx, steps["RattleContracts"], None, contracts, threads = "1")

    theorem = _again(ctx, steps["RattleTheorem"], ctx.file._in_parts, contracts)
    last = _again(ctx, steps["RattleTyping"], None, contracts | theorem) if "RattleTyping" in steps else theorem
    tests = getattr(ctx.rule.attr, "with_tests", None)

    checked = depset([file for file in last.values() if not file.is_directory])

    # A verdict reads the theorems of all crates below the program, and its own.
    theorems = theorems | theorem | last
    # Three threads finish a program over the kernel's geometry in half the time of one. But they take 12 GB where one takes 9, and
    # get hardly anywhere when that isn't there, so a larger program needs one.
    verdict = _again(ctx, steps["RattleVerdict"], ctx.file._in_parts, contracts | theorems, threads = "1") if "RattleVerdict" in steps else {}
    all_checked = depset(transitive = [checked] + [it.all_checked for it in others])
    return [
        AloneInfo(all_checked = all_checked, below = below, contracts = contracts, theorems = theorems),
        OutputGroupInfo(
            alone = checked,
            # Of a crate in slices, a verdict takes and checks only what the program reaches. So the crates' own checks come with it.
            verdict = depset([file for file in verdict.values() if not file.is_directory], transitive = [all_checked]),
            alone_tests = depset([tests[ProofInfo].theorem] if tests else []),
        ),
    ]

# A theorem assumes the contracts below its crate, so it needs only them. `bazel build` of a crate wants the theorems of
# all that is below too, and that of its unit tests, which `--output_groups=alone` with this leaves out.
alone = aspect(
    implementation = _alone_impl,
    attr_aspects = ["deps"],
    attrs = {"_in_parts": attr.label(default = "//tools/bazel:in_parts.sh", allow_single_file = True)},
)
