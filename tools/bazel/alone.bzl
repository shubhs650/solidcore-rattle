# SPDX-License-Identifier: Apache-2.0
"""A crate's own proof, without those of the crates below it, in less memory than the usual rule takes."""

load("@rattle//bazel:proofs.bzl", "ProofInfo")

# The usual rule gives a theorem 12 threads, each with memory of its own. The theorem is the same with any number.
_THREADS = "2"

def _again(ctx, action, script, renamed):
    """The same step as `action`, with other names for its outputs, and what `renamed` has for those of its inputs."""
    outputs = {}
    for file in action.outputs.to_list():
        name = "alone/" + file.basename
        outputs[file.path] = ctx.actions.declare_directory(name) if file.is_directory else ctx.actions.declare_file(name)
    paths = {path: file.path for path, file in (outputs | renamed).items()}
    words = [paths.get(word, word) for word in action.argv]
    if script:
        words[words.index("--threads") + 1] = _THREADS
    ctx.actions.run(
        executable = script or words[0],
        arguments = words if script else words[1:],
        inputs = depset([file for file in action.inputs.to_list() if file.path not in renamed] + renamed.values()),
        outputs = outputs.values(),
        env = action.env,
        mnemonic = action.mnemonic + "Alone",
        progress_message = "Checking the %s of %%{label}" % words[1],
        execution_requirements = {"resources:memory:3000": ""},
    )
    return outputs

def _own(ctx, target):
    """The file that says that the crate is proved."""
    steps = {action.mnemonic: action for action in target.actions}
    theorem = _again(ctx, steps["RattleTheorem"], ctx.file._in_parts, {})
    last = _again(ctx, steps["RattleTyping"], None, theorem) if "RattleTyping" in steps else theorem
    return [file for file in last.values() if not file.is_directory]

def _alone_impl(target, ctx):
    if ProofInfo not in target:
        return []
    tests = getattr(ctx.rule.attr, "with_tests", None)
    return [OutputGroupInfo(
        alone = depset(_own(ctx, target)),
        alone_tests = depset([tests[ProofInfo].theorem] if tests else []),
    )]

# A theorem assumes the contracts below its crate, so it needs only them. `bazel build` of a crate wants the theorems of
# all that is below too, and that of its unit tests, which `--output_groups=alone` with this leaves out.
alone = aspect(
    implementation = _alone_impl,
    attrs = {"_in_parts": attr.label(default = "//tools/bazel:in_parts.sh", allow_single_file = True)},
)
