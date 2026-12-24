#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Saves what was changed by hand in crates/CRATE as a patch, which `port generate` then applies.
#
#   tools/port/new-patch.sh CRATE NAME 'why the change is needed'
set -euo pipefail
cd "$(dirname "$0")/../.."
crate=$1 name=$2 why=$3
source=${SOLIDCORE_RATTLE_STORE:-$HOME/.cache/solidcore-rattle}/solidcore
fresh=$(mktemp -d)
trap 'rm -rf "$fresh"' EXIT
mkdir -p "$fresh/a/crates" "$fresh/b/crates" "patches/$crate"

cp -r "crates/$crate" "$fresh/b/crates/"
cp -r tools patches "$fresh/a/" 2>/dev/null
port=$PWD/tools/port/target/debug/port
(cd "$fresh/a" && "$port" generate --source "$source" "$crate")

count=$(find "patches/$crate" -name '*.patch' | wc -l)
patch=$(printf 'patches/%s/%04d-%s.patch' "$crate" $((count + 1)) "$name")
{
    printf '%s\n\n' "$why"
    (cd "$fresh" && diff -ruN "a/crates/$crate" "b/crates/$crate") | sed -E '/^(---|\+\+\+) /s/\t.*//' || true
} > "$patch"
echo "$patch"
