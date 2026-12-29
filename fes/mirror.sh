#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-or-later
# mirror.sh BARE_CLONE: rewrites a fresh bare clone of upstream for this
# repository's `master`. Upstream's history holds dumps of the NEC DSP programs,
# the CX4 table and the sound CPU's start-up ROM, and builds that contain them;
# FES publishes none of them. The start-up ROM is a table in SMP.vhd and becomes
# zeros there. Every commit is kept, with its author and date, and names the
# commit it came from. The same input gives the same commit ids, so a new
# upstream commit extends `master` as a fast-forward. Needs git-filter-repo.
set -eu
cd "$1"
git filter-repo --force --invert-paths \
  --path-glob '*/chip/DSP/dsp11b23410_*.mif' --path-glob '*/chip/DSP/dsp1b23410_*.mif' \
  --path-glob '*/chip/DSP/dsp1b234_*.mif' --path-glob '*/chip/CX4/drom.mif' \
  --path-glob 'releases/*.rbf' \
  --prune-empty never --prune-degenerate never --preserve-commit-hashes --preserve-commit-encoding \
  --blob-callback '
import re, zlib
def blank(m):
    data = bytes(int(x, 16) for x in re.findall(rb"(?i)x\"([0-9a-f]{2})\"", m[2]))
    if zlib.crc32(data) != 0x44BB3A40:
        return m[0]
    return m[1] + re.sub(rb"(?i)x\"[0-9a-f]{2}\"", b"x\"00\"", m[2])
if b"IPLROM" in blob.data:
    blob.data = re.sub(rb"(?is)(constant\s+IPLROM\s*:\s*\w+\s*:=\s*)(\(.*?\)\s*;)", blank, blob.data)
' \
  --commit-callback 'commit.message = commit.message.rstrip() + b"\n\nFES-Upstream-Commit: " + commit.original_id + b"\n"'
