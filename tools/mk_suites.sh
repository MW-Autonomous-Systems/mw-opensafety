#!/bin/bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
# mk_suites.sh OUT FILE...: write the test registration include (OS_REG lines) for the given
# test sources, the same grep rules as the Makefile target out/os_suites.inc (the build variants
# err, sanitize and fuzz use it for their own test lists). Prints nothing.
set -e
out=$1
shift
: > "$out"
for f in "$@"; do
  s=$(sed -n 's/^OS_SUITE(\([A-Za-z0-9_]*\)).*/\1/p' "$f" | head -1)
  grep -o '^OS_TEST([A-Za-z0-9_]*)' "$f" | sed "s/OS_TEST(\(.*\))/OS_REG($s, \1)/" >> "$out" || true
  for v in DEVICE:'!OS_SNMT_WITH_SCM' CONTROLLER:'OS_SNMT_WITH_SCM'; do
    grep -o "^OS_TEST_${v%%:*}([A-Za-z0-9_]*)" "$f" | \
      sed "s/OS_TEST_${v%%:*}(\(.*\))/#if ${v##*:}\nOS_REG($s, \1)\n#endif/" >> "$out" || true
  done
done
