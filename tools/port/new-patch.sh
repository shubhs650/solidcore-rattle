#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Saves what was changed by hand in crates/CRATE as patches/CRATE.patch, which `port generate` applies after the
# rules. It holds all of the crate's changes: say why beside each change, in the code.
#
#   tools/port/new-patch.sh CRATE...
#
# Change the rules and the patched files at different times: first save the patch, then change a rule and
# generate.
set -euo pipefail
cd "$(dirname "$0")/../.."
source=${SOLIDCORE_RATTLE_STORE:-$HOME/.cache/solidcore-rattle}/solidcore
fresh=$(mktemp -d)
trap 'rm -rf "$fresh"' EXIT
mkdir -p "$fresh/a/tools/port" patches
cp tools/port/*.txt "$fresh/a/tools/port/"
port=$PWD/tools/port/target/release/port
(cd "$fresh/a" && "$port" generate --source "$source" "$@")

for crate in "$@"; do
    mkdir -p "$fresh/b/crates"
    ln -s "$PWD/crates/$crate" "$fresh/b/crates/$crate"
    (cd "$fresh" && diff -ruN "a/crates/$crate" "b/crates/$crate") | sed -E '/^(---|\+\+\+) /s/\t.*//' > "$fresh/patch" || true
    if [ -s "$fresh/patch" ]; then
        cp "$fresh/patch" "patches/$crate.patch"
        echo "patches/$crate.patch: $(grep -c '^@@' "$fresh/patch") changes"
    else
        rm -f "patches/$crate.patch"
        echo "$crate has none"
    fi
done
