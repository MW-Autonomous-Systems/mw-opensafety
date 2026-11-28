#!/bin/bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
#
# Run one make target of this repository in a throw-away container: a private copy of the
# working tree (uncommitted edits included, .git and out/ left out), no network, no mount but
# the copy, deleted afterwards.
#
# Usage: tools/run-in-container.sh [-i IMAGE] [-d SUBDIR] <make args...>
#   IMAGE   docker image (default mwos-tool:0.1; the interop run uses mwos-iop:0.1)
#   SUBDIR  directory inside the copy where make runs (default: the repository root)
# Environment:
#   RUN_TAIL      lines of the log to print (default 60)
#   RUN_LABEL     docker label silo=<value> put on the container (default mwos-run-<pid>)
#   REPORT_DIR    where out/report* and the log are kept (default <repo>/reports/last)
#   RUN_COPYBACK  paths relative to the repo root, copied from the copy back into the real tree
#                 after a successful run (for generated files, for example test/golden_py)
# The images are built once from docker/ (network needed for the build only):
#   docker build -t mwos-tool:0.1 -f docker/toolchain.Dockerfile docker
#   docker build -t mwos-iop:0.1 -f docker/iop.Dockerfile docker
set -u
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
img=mwos-tool:0.1
sub=.
while getopts "i:d:" o; do
  case $o in i) img=$OPTARG ;; d) sub=$OPTARG ;; *) exit 2 ;; esac
done
shift $((OPTIND - 1))
label=${RUN_LABEL:-mwos-run-$$}
report=${REPORT_DIR:-$root/reports/last}
work=$(mktemp -d "${TMPDIR:-/tmp}/mwos-run.XXXXXX")
cleanup() {
  docker rm -f $(docker ps -aq --filter "label=silo=$label") >/dev/null 2>&1
  rm -rf -- "$work"
}
trap cleanup EXIT
tar -C "$root" --exclude=./.git --exclude=./out --exclude=./reports --exclude='./iop/out' \
  -cf - . | tar -C "$work" -xf -
log="$work/run.log"
docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
  --label "silo=$label" -v "$work:/w" -w "/w/$sub" "$img" \
  make "$@" >"$log" 2>&1
rc=$?
tail -n "${RUN_TAIL:-60}" "$log"
mkdir -p "$report"
find "$report" -mindepth 1 -delete
cp -r "$work/$sub"/out/report* "$report/" 2>/dev/null
cp "$log" "$report/log.txt"
if [ "$rc" -eq 0 ] && [ -n "${RUN_COPYBACK:-}" ]; then
  for rel in $RUN_COPYBACK; do
    case "$rel" in /* | *..*) echo "run-in-container: refused copy-back $rel"; continue ;; esac
    src="$work/$rel"; dst="$root/$rel"
    if [ -d "$src" ]; then mkdir -p "$dst" && cp -r "$src/." "$dst/"; else cp "$src" "$dst"; fi
    echo "run-in-container: copied back $rel"
  done
fi
echo "run-in-container: exit $rc ($img, make $*)"
exit $rc
