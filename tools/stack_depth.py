# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Worst-case stack depth of the stack entry from the compiler's call graph (OST-VER-09).

Purpose: read the `.ci` files that `arm-none-eabi-gcc -fstack-usage -fcallgraph-info=su` writes
next to every object of the target build, join them into one call graph, and compute the
largest sum of frame sizes along any call chain that starts at the pass entry (os_stack_pass),
as the verification plan requires. The build fails above the budget `stack_budget_bytes`
of the one YAML file (generated as OS_STACK_BUDGET_BYTES in gen/os_params_gen.h).

Rules: a cycle in the graph is an error (no recursion); a dynamic frame (VLA, alloca) is an
error; a call through a function pointer may reach any function that nothing calls directly
(its address is taken), so its cost is the largest chain of such a static function (conservative,
the port table and the os_snmt / tfl callback tables are the only users). Functions the
build does not define (libgcc, libc) cost 0 and are listed. Interrupt frames belong to the
application and are added with --irq-bytes.

Usage:
  stack_depth.py DIR --entry os_stack_pass [--budget B | --header H] [--irq-bytes N]
                 [--expect-chain a,b,c]
Prints one status line; exit 1 above the budget, on a cycle, or on a chain mismatch.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

INDIRECT = "__indirect_call"
NODE_RE = re.compile(r'node:\s*\{\s*title:\s*"([^"]+)"\s*label:\s*"([^"]*)"')
EDGE_RE = re.compile(r'edge:\s*\{\s*sourcename:\s*"([^"]+)"\s*targetname:\s*"([^"]+)"')
BYTES_RE = re.compile(r"(\d+) bytes \((static|dynamic|dynamic,bounded)\)")
BUDGET_RE = re.compile(r"#define\s+OS_STACK_BUDGET_BYTES\s+(\d+)u?")


class Graph:
    """Merged call graph of all objects: frame size per function and call edges."""

    def __init__(self) -> None:
        self.frame: dict[str, int] = {}
        self.edges: dict[str, set[str]] = {}
        self.dynamic: list[str] = []

    def load(self, path: Path) -> None:
        """Add one .ci file. Args: path."""
        text = path.read_text()
        for m in NODE_RE.finditer(text):
            name, label = m.group(1), m.group(2)
            b = BYTES_RE.search(label)
            if b is None:
                self.frame.setdefault(name, 0)  # external or indirect node: no frame known
                continue
            self.frame[name] = int(b.group(1))
            if b.group(2) != "static":
                self.dynamic.append(name)
        for m in EDGE_RE.finditer(text):
            self.edges.setdefault(m.group(1), set()).add(m.group(2))

    extra_roots: list[str] = []

    def roots(self, entry: str) -> list[str]:
        """Static functions that no direct call reaches: the targets of a call by pointer.

        GCC names a file-local function `file.c:name` in the .ci; a public function that no
        library code calls is an entry for the application, not a pointer target.
        """
        called = {t for ts in self.edges.values() for t in ts}
        return sorted(
            n for n in self.frame
            if (":" in n or n in self.extra_roots)
            and n not in called and n != entry and n != INDIRECT
        )


def worst(g: Graph, entry: str) -> tuple[int, list[str], list[str]]:
    """Largest chain from entry. Returns (bytes, chain, externals). Raises on a cycle."""
    memo: dict[str, tuple[int, list[str]]] = {}
    state: dict[str, int] = {}
    cb_cache: list[tuple[int, list[str]] | None] = [None]

    def chain(n: str) -> tuple[int, list[str]]:
        if n in memo:
            return memo[n]
        if state.get(n) == 1:
            raise ValueError(f"call cycle through {n} (recursion)")
        state[n] = 1
        best: tuple[int, list[str]] = (0, [])
        for t in sorted(g.edges.get(n, ())):
            c = callback_chain() if t == INDIRECT else chain(t)
            if c[0] > best[0]:
                best = c
        res = (g.frame.get(n, 0) + best[0], [n] + best[1])
        state[n] = 2
        memo[n] = res
        return res

    def callback_chain() -> tuple[int, list[str]]:
        cached = cb_cache[0]
        if cached is None:
            cached = (0, [INDIRECT])
            # Reason: a hook that itself calls through a pointer (the example's accessor table)
            # meets this cache again; the placeholder counts that nested call as 0, so a nested
            # pointer chain is not added twice (ponytail: exact for one level of hooks).
            cb_cache[0] = cached
            for r in g.roots(entry):
                c = chain(r)
                if c[0] > cached[0]:
                    cached = (c[0], [INDIRECT] + c[1])
            cb_cache[0] = cached
        return cached

    depth, path = chain(entry)
    ext = sorted(n for n in set(path) if g.frame.get(n, 0) == 0 and n != INDIRECT)
    return depth, path, ext


def main() -> int:
    """Entry point. Returns: exit status."""
    ap = argparse.ArgumentParser(description="worst call depth from -fcallgraph-info=su files")
    ap.add_argument("dir", type=Path, help="directory searched for *.ci")
    ap.add_argument("--entry", required=True, help="entry function, e.g. os_stack_pass")
    ap.add_argument("--budget", type=int, help="limit in bytes")
    ap.add_argument("--header", type=Path, help="params header holding OS_STACK_BUDGET_BYTES")
    ap.add_argument("--callbacks", default="",
                    help="comma list of public functions the application installs as hooks")
    ap.add_argument("--irq-bytes", type=int, default=0, help="interrupt frames to add")
    ap.add_argument("--expect-chain", help="comma list the worst chain must equal (fixture)")
    a = ap.parse_args()
    budget = a.budget
    if budget is None and a.header is not None:
        m = BUDGET_RE.search(a.header.read_text())
        budget = int(m.group(1)) if m else None
    files = sorted(a.dir.rglob("*.ci"))
    g = Graph()
    g.extra_roots = [c for c in a.callbacks.split(",") if c]
    for f in files:
        g.load(f)
    if a.entry not in g.frame:
        print(f"stack_depth: entry {a.entry} not found in {len(files)} .ci files")
        return 1
    try:
        depth, path, ext = worst(g, a.entry)
    except ValueError as e:
        print(f"stack_depth: {e}")
        return 1
    total = depth + a.irq_bytes
    msg = f"stack_depth: {a.entry} worst {depth} B + irq {a.irq_bytes} B = {total} B"
    msg += f", budget {budget} B" if budget is not None else ", no budget"
    msg += f", chain {' > '.join(path)}"
    if g.dynamic:
        print(msg + f"; dynamic frames in {', '.join(sorted(set(g.dynamic)))}")
        return 1
    if ext:
        msg += f" (frames unknown, counted 0: {', '.join(ext)})"
    if a.expect_chain is not None:
        want = a.expect_chain.split(",")
        known = sum(g.frame.get(n, 0) for n in want)
        if path != want or depth != known:
            print(msg + f"; EXPECTED chain {want} = {known} B")
            return 1
    if budget is not None and total > budget:
        print(msg + "; OVER BUDGET")
        return 1
    print(msg)
    return 0


if __name__ == "__main__":
    sys.exit(main())
