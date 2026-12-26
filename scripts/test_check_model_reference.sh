#!/usr/bin/env bash
# Runs check_model_reference.sh in a throwaway repository.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
file=crates/sixdof-cli/tests/model_revision.rs
mkdir -p "$work/scripts" "$work/$(dirname "$file")"
cp "$root/scripts/check_model_reference.sh" "$work/scripts/"
table() { echo "const REFERENCE: &[(u32, [u64; 1])] = &[(1, [$1])];"; }
table 10 > "$work/$file"
git -C "$work" init -q
git -C "$work" add .
git -C "$work" -c user.name=test -c user.email=test@example.invalid -c commit.gpgsign=false commit -qm base
"$work/scripts/check_model_reference.sh" HEAD
{ table 10; echo '#[cfg(any())]'; table 11; } > "$work/$file"
if "$work/scripts/check_model_reference.sh" HEAD; then
    echo "a second REFERENCE table was accepted" >&2
    exit 1
fi
both() { table 10; echo "const ROTATION_REFERENCE: &[(u32, [u64; 1])] = &[(1, [$1])];"; }
both 20 > "$work/$file"
git -C "$work" -c user.name=test -c user.email=test@example.invalid -c commit.gpgsign=false commit -qam rotation
"$work/scripts/check_model_reference.sh" HEAD
both 21 > "$work/$file"
if "$work/scripts/check_model_reference.sh" HEAD; then
    echo "an edited ROTATION_REFERENCE entry was accepted" >&2
    exit 1
fi
table 10 > "$work/$file"
if "$work/scripts/check_model_reference.sh" HEAD; then
    echo "a removed ROTATION_REFERENCE table was accepted" >&2
    exit 1
fi
