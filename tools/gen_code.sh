#!/usr/bin/env bash
# gen_code.sh: the code artheia generates from system/wc/package.art (src/lib, proto/system/wc) and from system/guard and
# system/planner (src/<part>/lib, proto/system/<part>).
#   tools/gen_code.sh <chariot-contracts checkout> [--check]
# The generated files are tracked: consumers fetch this repository at a commit and cannot run code generation.
# --check: regenerate in a clean export of HEAD and compare the whole trees (CI). Needs `artheia` on the PATH
# (ARTHEIA overrides the command). The imported packages (system.contracts, .mavlink, .spr, .drive) are links into the
# chariot-contracts checkout, for this step only.
set -euo pipefail
[ $# -ge 1 ] || { sed -n 2,8p "$0"; exit 2; }
CONTRACTS="$(cd "$1" && pwd)"; CHECK="${2:-}"
PARTS="guard planner"
PKG="$(cd "$(dirname "$0")/.." && pwd)"
T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
if [ "$CHECK" = --check ]; then git -C "$PKG" archive HEAD | tar -x -C "$T"; else cp -r "$PKG/." "$T/"; fi
rm -rf "$T/src/lib" "$T/proto/system/wc"
for p in $PARTS; do rm -rf "$T/src/$p/lib" "$T/proto/system/$p"; done
for i in contracts mavlink spr drive; do rm -rf "$T/system/$i"; ln -s "$CONTRACTS/system/$i" "$T/system/$i"; done
# the generator writes workspace-relative labels, so it runs in the root
cd "$T"
${ARTHEIA:-artheia} gen-fc-lib system/wc/package.art --out src --proto-out proto --ns ara::wc
for p in $PARTS; do ${ARTHEIA:-artheia} gen-fc-lib "system/$p/package.art" --out "src/$p" --proto-out proto --ns "ara::$p"; done
if [ "$CHECK" = --check ]; then
    diff -r "$T/src" "$PKG/src"; diff -r "$T/proto" "$PKG/proto"; echo "generated code is current"
else
    rm -rf "$PKG/src/lib" "$PKG/proto/system/wc"; mkdir -p "$PKG/src" "$PKG/proto/system"
    cp -r "$T/src/lib" "$PKG/src/lib"; cp -r "$T/proto/system/wc" "$PKG/proto/system/wc"
    for p in $PARTS; do
        rm -rf "$PKG/src/$p/lib" "$PKG/proto/system/$p"; mkdir -p "$PKG/src/$p"
        cp -r "$T/src/$p/lib" "$PKG/src/$p/lib"; cp -r "$T/proto/system/$p" "$PKG/proto/system/$p"
        [ -e "$PKG/src/$p/impl" ] || cp -r "$T/src/$p/impl" "$PKG/src/$p/impl"      # the first time only: then it is ours
    done
fi
