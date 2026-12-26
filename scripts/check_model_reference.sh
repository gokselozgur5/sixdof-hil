#!/usr/bin/env bash
# Usage: check_model_reference.sh <base-commit>
# Fails unless the base REFERENCE entries are an unchanged prefix of the current ones.
set -euo pipefail
base=${1:?usage: check_model_reference.sh <base-commit>}
cd "$(dirname "$0")/.."
file=crates/sixdof-cli/tests/model_revision.rs
old=$(git show "$base:$file") || { echo "cannot read $file at $base" >&2; exit 1; }

BASE_SOURCE=$old python3 - "$file" <<'PY'
import os, re, sys

# Strings are matched too, so that "//" inside one is not taken for a comment.
LEXEMES = r'''(r(#*)".*?"\2|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])')|//[^\n]*|/\*.*?\*/'''

def entries(source, side):
    code = re.sub(LEXEMES, lambda m: m[1] or " ", source, flags=re.S)
    starts = list(re.finditer(r"\bconst\s+REFERENCE\s*:[^=]*=\s*&\s*\[", code))
    if len(starts) != 1:
        sys.exit(f"{side}: expected exactly one REFERENCE table, found {len(starts)}")
    found, depth, entry = [], 0, ""
    for char in re.sub(r",(?=[\])])", "", "".join(code[starts[0].end():].split())):
        depth += (char in "([") - (char in ")]")
        if depth < 0 or (depth == 0 and char == ","):
            found.append(entry)
            entry = ""
            if depth < 0:
                break
        else:
            entry += char
    found = [e for e in found if e]
    if depth >= 0 or not found or not all(re.match(r"\(\d+,\[", e) for e in found):
        sys.exit(f"{side}: cannot parse the REFERENCE table")
    return found

old = entries(os.environ["BASE_SOURCE"], "base")
with open(sys.argv[1], encoding="utf-8") as source:
    new = entries(source.read(), "head")
if new[: len(old)] != old:
    sys.exit("an existing REFERENCE entry was edited or removed; append a new one instead")
revisions = [int(re.match(r"\((\d+)", e)[1]) for e in new]
if any(a >= b for a, b in zip(revisions, revisions[1:])):
    sys.exit("REFERENCE revisions must increase; append under a new model revision")
print(f"REFERENCE ok: {len(old)} base entries unchanged, {len(new) - len(old)} appended")
PY
