#!/usr/bin/env bash
# gen_code.sh: the code artheia generates from system/wc/package.art (src/lib, proto/system/wc) and from
# system/planner/package.art (src/planner/lib, proto/system/planner).
#   tools/gen_code.sh <chariot-contracts checkout> [--check]
# The generated files are tracked: consumers fetch this repository at a commit and cannot run code generation.
# --check: regenerate in a clean export of HEAD and compare the whole trees (CI). Needs `artheia` on the PATH
# (ARTHEIA overrides the command). The imported packages (system.contracts, system.mavlink, system.spr, system.drive) are links into the
# chariot-contracts checkout, for this step only.
set -euo pipefail
[ $# -ge 1 ] || { sed -n 2,8p "$0"; exit 2; }
CONTRACTS="$(cd "$1" && pwd)"; CHECK="${2:-}"
PKG="$(cd "$(dirname "$0")/.." && pwd)"
T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
if [ "$CHECK" = --check ]; then git -C "$PKG" archive HEAD | tar -x -C "$T"; else cp -r "$PKG/." "$T/"; fi
rm -rf "$T/src/lib" "$T/src/planner/lib" "$T/proto/system/wc" "$T/proto/system/planner" "$T/system/drive" "$T/system/contracts" "$T/system/mavlink" "$T/system/spr"
ln -s "$CONTRACTS/system/contracts" "$T/system/contracts"
ln -s "$CONTRACTS/system/mavlink" "$T/system/mavlink"
ln -s "$CONTRACTS/system/spr" "$T/system/spr"
ln -s "$CONTRACTS/system/drive" "$T/system/drive"
# the generator writes workspace-relative labels, so it runs in the root
(cd "$T" && ${ARTHEIA:-artheia} gen-fc-lib system/wc/package.art --out src --proto-out proto --ns ara::wc &&
    ${ARTHEIA:-artheia} gen-fc-lib system/planner/package.art --out src/planner --proto-out proto --ns ara::planner)
if [ "$CHECK" = --check ]; then
    diff -r "$T/src" "$PKG/src"; diff -r "$T/proto" "$PKG/proto"; echo "generated code is current"
else
    rm -rf "$PKG/src/lib" "$PKG/src/planner/lib" "$PKG/proto/system/wc" "$PKG/proto/system/planner"; mkdir -p "$PKG/src/planner" "$PKG/proto/system"
    cp -r "$T/src/lib" "$PKG/src/lib"; cp -r "$T/proto/system/wc" "$PKG/proto/system/wc"
    cp -r "$T/src/planner/lib" "$PKG/src/planner/lib"; cp -r "$T/proto/system/planner" "$PKG/proto/system/planner"
    [ -e "$PKG/src/planner/impl" ] || cp -r "$T/src/planner/impl" "$PKG/src/planner/impl"      # the first time only: then it is ours
fi
