#!/usr/bin/env bash
# Usage: check_model_reference.sh <base-commit>
# Fails unless each base *REFERENCE table is an unchanged prefix of the current one.
set -euo pipefail
base=${1:?usage: check_model_reference.sh <base-commit>}
cd "$(dirname "$0")/.."
file=crates/sixdof-cli/tests/model_revision.rs
old=$(git show "$base:$file") || { echo "cannot read $file at $base" >&2; exit 1; }

BASE_SOURCE=$old python3 - "$file" <<'PY'
import os, re, sys

# Strings are matched too, so that "//" inside one is not taken for a comment.
LEXEMES = r'''(r(#*)".*?"\2|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])')|//[^\n]*|/\*.*?\*/'''

def tables(source, side):
    code = re.sub(LEXEMES, lambda m: m[1] or " ", source, flags=re.S)
    result = {}
    for start in re.finditer(r"\bconst\s+(\w*REFERENCE)\s*:[^=]*=\s*&\s*\[", code):
        if start[1] in result:
            sys.exit(f"{side}: {start[1]} is declared more than once")
        result[start[1]] = entries(code, start, side)
    if "REFERENCE" not in result:
        sys.exit(f"{side}: cannot find the REFERENCE table")
    return result

def entries(code, start, side):
    found, depth, entry = [], 0, ""
    for char in re.sub(r",(?=[\])])", "", "".join(code[start.end():].split())):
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
        sys.exit(f"{side}: cannot parse {start[1]}")
    return found

old = tables(os.environ["BASE_SOURCE"], "base")
with open(sys.argv[1], encoding="utf-8") as source:
    new = tables(source.read(), "head")
for name, table in new.items():
    before = old.get(name, [])
    if table[: len(before)] != before:
        sys.exit(f"an existing {name} entry was edited or removed; append a new one instead")
    revisions = [int(re.match(r"\((\d+)", e)[1]) for e in table]
    if any(a >= b for a, b in zip(revisions, revisions[1:])):
        sys.exit(f"{name} revisions must increase; append under a new model revision")
if missing := old.keys() - new.keys():
    sys.exit(f"reference tables were removed: {', '.join(sorted(missing))}")
print(f"reference tables ok: {', '.join(sorted(new))}")
PY
