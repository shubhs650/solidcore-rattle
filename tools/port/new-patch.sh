#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Saves what was changed by hand in crates/CRATE as patches/CRATE.patch, which `port generate` applies after the
# rules. It holds all of the crate's changes: say why beside each change, in the code.
#
#   tools/port/new-patch.sh CRATE...
#   tools/port/new-patch.sh --whole FOLDER CRATE    a crate before its cut into several, as
#                                                   `port generate --whole --out FOLDER CRATE` wrote it
#
# In a file with contracts, change the copy for rustc, NAME.rustc.rs: that is the file as it was before them.
#
# Change the rules and the patched files at different times: first save the patch, then change a rule and
# generate.
set -euo pipefail
cd "$(dirname "$0")/../.."
source=${SOLIDCORE_RATTLE_STORE:-$HOME/.cache/solidcore-rattle}/solidcore
port=$PWD/tools/port/target/release/port
fresh=$(mktemp -d)
trap 'rm -rf "$fresh"' EXIT
mkdir -p "$fresh/a/tools/port" "$fresh/a/patches" "$fresh/b/crates" patches
cp -r tools/port/*.txt tools/port/cuts "$fresh/a/tools/port/"

# Takes back what contracts/CRATE adds: docs/PORTING-RULES.md, rule 21.
without_contracts() {
    [ -d "contracts/$1" ] || return 0
    rm -rf "$2/specs" "$2/proofs"
    find "$2/src" -name '*.rustc.rs' | while read -r file; do
        rm -f "${file%.rustc.rs}.rt"
        mv "$file" "${file%.rustc.rs}.rs"
    done
    find "$2/src" -name '*.rs' -exec sed -i '/^ *#\[cfg_attr(target_feature = "sse2", path = ".*[.]rustc[.]rs")\]$/d' {} +
}

# save CRATE FOLDER PATCH
save() {
    cp -r "$(realpath "$2")" "$fresh/b/crates/$1"
    without_contracts "$1" "$fresh/b/crates/$1"
    (cd "$fresh" && diff -ruN "a/crates/$1" "b/crates/$1") | sed -E '/^(---|\+\+\+) /s/\t.*//' > "$fresh/patch" || true
    if [ -s "$fresh/patch" ]; then
        # What stands above the first change is a note, which stays.
        { [ ! -f "$3" ] || sed '/^diff /,$d' "$3"; cat "$fresh/patch"; } > "$fresh/noted"
        cp "$fresh/noted" "$3"
        echo "$3: $(grep -c '^@@' "$fresh/patch") changes"
    else
        rm -f "$3"
        echo "$1 has none"
    fi
}

if [ "$1" = --whole ]; then
    (cd "$fresh/a" && "$port" generate --whole --source "$source" "$3")
    save "$3" "$2/crates/$3" "patches/$3-whole.patch"
    exit
fi
# The crates of a cut are made from the whole with its own patch.
cp patches/*-whole.patch "$fresh/a/patches/"
(cd "$fresh/a" && "$port" generate --source "$source" "$@")
for crate in "$@"; do
    save "$crate" "crates/$crate" "patches/$crate.patch"
done
