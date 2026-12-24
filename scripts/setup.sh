#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Fetches what PINS.md pins and prepares it. Running it again only does what is missing.
#
#   scripts/setup.sh            the Rattle toolchain, its standard library's code, and Bazelisk
#   scripts/setup.sh --oracle   also the pinned solidcore source, for tools/port and the comparisons
#
# Everything goes to $SOLIDCORE_RATTLE_STORE (default: ~/.cache/solidcore-rattle), outside the repository.
set -euo pipefail

store=${SOLIDCORE_RATTLE_STORE:-$HOME/.cache/solidcore-rattle}
archive_url=https://github.com/Decryptu/rattle-prebuilt/releases/latest/download/rattle-bootstrapped.tar.zst
archive_sha256=90d6f508b55c08c34d7ed2f948891975eb593b5cfc6d047a7a9200d4191fb03c
source_url=https://github.com/tangency-labs/solidcore
source_commit=ba0ef9549e5269b61e84cc9f8460c0ffb32b916f
bazelisk_url=https://github.com/bazelbuild/bazelisk/releases/latest/download/bazelisk-linux-amd64

say() { printf '== %s\n' "$*"; }
as_root() { if [ "$(id -u)" = 0 ]; then "$@"; else sudo "$@"; fi; }

for feature in avx2 bmi2 fma; do
    grep -qw "$feature" /proc/cpuinfo || { echo "error: this processor lacks $feature, which Rattle's code needs" >&2; exit 1; }
done
mkdir -p "$store"

if ! command -v zstd >/dev/null || ! command -v patch >/dev/null; then
    say "installing zstd and patch"
    as_root apt-get update -qq
    as_root apt-get install -y -qq zstd patch
fi

if ! command -v bazel >/dev/null; then
    say "installing Bazelisk as bazel"
    curl -fsSL --retry 3 -o "$store/bazel" "$bazelisk_url"
    as_root install -m 755 "$store/bazel" /usr/local/bin/bazel
fi

toolchain=$store/toolchain
if [ "$(cat "$toolchain/.sha256" 2>/dev/null)" != "$archive_sha256" ]; then
    say "fetching the Rattle toolchain"
    curl -fL --retry 3 -o "$store/rattle.tar.zst" "$archive_url"
    # Another build must never take this one's place.
    echo "$archive_sha256  $store/rattle.tar.zst" | sha256sum -c -
    rm -rf "$toolchain"
    mkdir -p "$toolchain"
    tar --zstd -xf "$store/rattle.tar.zst" -C "$toolchain"
    echo "$archive_sha256" > "$toolchain/.sha256"
    rm "$store/rattle.tar.zst"
fi

rattle_home=$toolchain/rattle/rattle
if [ ! -e "$rattle_home/bazel-bin/library/std/std.rts" ]; then
    say "compiling the standard library (about half a minute)"
    (cd "$rattle_home" && bazel build --output_groups=code //library/std)
fi

if [ "${1:-}" = --oracle ]; then
    if [ "$(git -C "$store/solidcore" rev-parse HEAD 2>/dev/null)" != "$source_commit" ]; then
        say "fetching solidcore"
        rm -rf "$store/solidcore"
        git init -q "$store/solidcore"
        git -C "$store/solidcore" fetch -q --depth 1 "$source_url" "$source_commit"
        git -C "$store/solidcore" checkout -q FETCH_HEAD
    fi
    command -v cargo >/dev/null || { echo "error: the oracle needs Rust; see https://rustup.rs" >&2; exit 1; }
    (cd "$(dirname "$0")/../tools/port" && cargo build -q)
fi

say "ready: $rattle_home/build/rattle"
