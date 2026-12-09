#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# FRACTURE: 2026 LCF Industries
# The update / recovery guard where tools/check_untouched.py cannot run. That script needs the tag frozen-base-11, which
# exists only on Hortator's developer's machine (its commit is in no published history). FRACTURE's rule is stricter:
# every file check_untouched.py protects stays byte for byte as in Hortator 44c9ad4, the commit FRACTURE starts from,
# except firmware/src/core.h, of which check_untouched.py protects only the boot-guard tail (its last 5 lines): so
# does this (FRACTURE's INSERT RAT is a type in core.h's enum).
# Run from anywhere; needs that commit in the clone's history (CI fetches it).
#   tools/fracture_frozen_check.sh [BASE]        (default: 44c9ad4aa57bebf63f412bd552e57143c30b4065)
set -e
cd "$(dirname "$0")/.."
BASE="${1:-44c9ad4aa57bebf63f412bd552e57143c30b4065}"
FROZEN="firmware/hal firmware/loader firmware/crt0.S firmware/app.ld firmware/src/ota.c firmware/src/usb.c
firmware/src/usb_app.c firmware/src/storage.c firmware/src/main.c"
git cat-file -e "$BASE^{commit}" 2>/dev/null || { echo "fracture guard: Hortator base $BASE is not in this clone"; exit 1; }
# shellcheck disable=SC2086
if ! git diff --quiet "$BASE" -- $FROZEN; then
    echo "fracture guard: the update / recovery path differs from Hortator $BASE:"
    # shellcheck disable=SC2086
    git diff --stat "$BASE" -- $FROZEN
    exit 1
fi
if [ "$(git show "$BASE:firmware/src/core.h" | tail -n 5)" != "$(tail -n 5 firmware/src/core.h)" ]; then
    echo "fracture guard: firmware/src/core.h's boot-guard tail (its last 5 lines) differs from Hortator $BASE"
    exit 1
fi
# shellcheck disable=SC2086
UNTRACKED=$(git ls-files --others --exclude-standard -- $FROZEN)
[ -z "$UNTRACKED" ] || { echo "fracture guard: new files in the frozen paths: $UNTRACKED"; exit 1; }
echo "fracture guard: ok (update / recovery path identical to Hortator ${BASE%"${BASE#???????}"})"
