"""A gate on how long solves take (C-52): the benchmarks of `benches/solve.rs`
run in two checkouts of the crate, one built from the commit to compare with
and one from the commit to check, on the same machine in turns, and the check
fails if one of them takes longer than the other by more than a share.

    python tools/timegate.py BASE_DIR HEAD_DIR [--rounds 3] [--threshold 1.3]
        [--filter REGEX] [--measurement 1.0]

A shared machine is slower and faster by turns; so each checkout runs its
benchmarks `--rounds` times, the two taking turns (the first of each round
the other one than the round before), and each benchmark is taken at the
fastest it ran. A benchmark is slower when its fastest run in HEAD_DIR is
more than `--threshold` times its fastest in BASE_DIR. One that only one of
them has is shown and not compared. The table goes to standard output and,
under GitHub Actions, to the job's summary.

It needs `cargo` and nothing but Python's own library.
"""

import argparse
import os
import re
import subprocess
import sys
import tempfile
from typing import Dict, List, Optional

#: What criterion writes of a benchmark with `--output-format bencher`: the
#: time on the line of its name, or on the next one when criterion had
#: something to say between them (an error reading what it saved before).
LINE = re.compile(r"^test (\S+)\s+\.\.\.(?:[^\n]*\n)?\s*bench:\s+([\d,]+) ns/iter", re.M)


def run(checkout: str, extra: List[str]) -> Dict[str, float]:
    """Each benchmark of `checkout` and how many nanoseconds an iteration
    took. Criterion keeps what it measures in a directory of its own for
    this run (`CRITERION_HOME`), so that it compares with nothing saved
    before: a cache that brings `target/` back may bring half of
    `target/criterion` with it, and criterion then writes an error between
    a benchmark's name and its time (it did on CI from f74f3ff on)."""
    offline = ["--offline"] if os.environ.get("TIMEGATE_OFFLINE") else []
    command = ["cargo", "bench"] + offline + [
        "--bench", "solve", "--", "--output-format", "bencher",
    ] + extra
    with tempfile.TemporaryDirectory(prefix="timegate-") as home:
        env = dict(os.environ, CRITERION_HOME=home)
        done = subprocess.run(command, cwd=checkout, capture_output=True, text=True, env=env)
    if done.returncode != 0:
        sys.stderr.write(done.stdout + done.stderr)
        raise SystemExit(f"the benchmarks of {checkout} failed")
    out: Dict[str, float] = {}
    for m in LINE.finditer(done.stdout):
        out[m.group(1)] = float(m.group(2).replace(",", ""))
    if not out:
        # What it said instead, to see why.
        tail = lambda text: "\n".join(text.splitlines()[-40:])  # noqa: E731
        sys.stderr.write(f"standard output:\n{tail(done.stdout)}\n")
        sys.stderr.write(f"standard error:\n{tail(done.stderr)}\n")
        raise SystemExit(f"no benchmark of {checkout} said how long it took")
    return out


def fastest(into: Dict[str, float], got: Dict[str, float]) -> None:
    for name, ns in got.items():
        into[name] = min(ns, into.get(name, ns))


def table(base: Dict[str, float], head: Dict[str, float], threshold: float) -> List[str]:
    rows = ["| benchmark | base | head | head / base |", "|---|---:|---:|---:|"]
    for name in sorted(set(base) | set(head)):
        b, h = base.get(name), head.get(name)
        if b is None or h is None:
            ratio = "new" if b is None else "gone"
        else:
            ratio = f"{h / b:.2f}" + (" **slower**" if h > threshold * b else "")
        show = lambda v: "-" if v is None else f"{v / 1e3:,.1f} us"  # noqa: E731
        rows.append(f"| `{name}` | {show(b)} | {show(h)} | {ratio} |")
    return rows


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("base")
    parser.add_argument("head")
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--threshold", type=float, default=1.3)
    parser.add_argument("--filter", default=None, help="which benchmarks (a regex)")
    parser.add_argument("--measurement", type=float, default=1.0,
                        help="seconds each benchmark is measured for, a round")
    args = parser.parse_args(argv)
    extra = ["--warm-up-time", "0.5", "--measurement-time", str(args.measurement)]
    if args.filter:
        extra.append(args.filter)
    base: Dict[str, float] = {}
    head: Dict[str, float] = {}
    for k in range(args.rounds):
        turns = [(args.base, base), (args.head, head)]
        if k % 2:
            turns.reverse()
        for checkout, into in turns:
            fastest(into, run(checkout, extra))
    rows = table(base, head, args.threshold)
    slower = [n for n in base if n in head and head[n] > args.threshold * base[n]]
    verdict = (
        f"{len(slower)} of {len(set(base) & set(head))} benchmarks more than "
        f"{args.threshold:g} times as slow: {', '.join(slower)}"
        if slower
        else f"no benchmark more than {args.threshold:g} times as slow "
        f"({len(set(base) & set(head))} compared, the fastest of {args.rounds} rounds each)"
    )
    text = "\n".join(["## Time gate", "", verdict, ""] + rows) + "\n"
    print(text)
    summary = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary:
        with open(summary, "a", encoding="utf-8") as f:
            f.write(text)
    return 1 if slower else 0


if __name__ == "__main__":
    sys.exit(main())
