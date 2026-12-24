#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Saves what was changed by hand in crates/CRATE as patches/CRATE.patch, which `port generate` applies after the
# rules. It holds all of the crate's changes: say why beside each change, in the code.
#
#   tools/port/new-patch.sh CRATE...
#   tools/port/new-patch.sh --whole FOLDER    the kernel before its cut into crates, as
#                                             `port generate --whole --out FOLDER solidcore-kernel` wrote it
#
# Change the rules and the patched files at different times: first save the patch, then change a rule and
# generate.
set -euo pipefail
cd "$(dirname "$0")/../.."
source=${SOLIDCORE_RATTLE_STORE:-$HOME/.cache/solidcore-rattle}/solidcore
port=$PWD/tools/port/target/release/port
whole=patches/solidcore-kernel-whole.patch
fresh=$(mktemp -d)
trap 'rm -rf "$fresh"' EXIT
mkdir -p "$fresh/a/tools/port" "$fresh/a/patches" "$fresh/b/crates" patches
cp tools/port/*.txt "$fresh/a/tools/port/"

# save CRATE FOLDER PATCH
save() {
    ln -s "$(realpath "$2")" "$fresh/b/crates/$1"
    (cd "$fresh" && diff -ruN "a/crates/$1" "b/crates/$1") | sed -E '/^(---|\+\+\+) /s/\t.*//' > "$fresh/patch" || true
    if [ -s "$fresh/patch" ]; then
        cp "$fresh/patch" "$3"
        echo "$3: $(grep -c '^@@' "$fresh/patch") changes"
    else
        rm -f "$3"
        echo "$1 has none"
    fi
}

if [ "$1" = --whole ]; then
    (cd "$fresh/a" && "$port" generate --whole --source "$source" solidcore-kernel)
    save solidcore-kernel "$2/crates/solidcore-kernel" "$whole"
    exit
fi
# The crates of the cut are made from the kernel with its own patch.
cp "$whole" "$fresh/a/patches/"
(cd "$fresh/a" && "$port" generate --source "$source" "$@")
for crate in "$@"; do
    save "$crate" "crates/$crate" "patches/$crate.patch"
done
