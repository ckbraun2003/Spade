"""scripts/budget_gaps.py: what a gate run's budget lines say the budget table does not cover (O322).

    python scripts/budget_gaps.py <debug|release> <table.tsv> <log> [<log> ...]
    python scripts/budget_gaps.py --selftest

Each <log> is a ctest or spade_tests output holding the `[ budget   ] Suite.Name cpu=... wall=... watchdog=... verdict=...` lines of one run
(the gate's budget-rel.txt, a ctest LastTest.log, a -L gpu sweep). Prints, for the config named:

  gap:  a test whose wall was over 3 s and which has no quiet_wall_s in the table for that config. Its watchdog is the bare 60 s floor, so
        a slower gate or one longer sweep stops it as "[ hung ]". The table's own header rule: a row for every test over 3 s.
  near: a test whose wall was over half its watchdog, row or not: one slower gate away from the same stop.
  over: a test whose verdict was "over" its CPU budget.

A test seen in more than one log, or more than once, counts at its least wall. The last line is `budget_gaps: G gap, N near, O over (T tests)`.
Exit 0 when all three are 0, 1 when any is not, 2 on a bad call or a log with no budget lines at all (a log that never ran the budget
listener would otherwise read as "no gaps"). Reads only; never edits the table. --selftest runs it on a made-up table and logs (a gap, a near miss, an over, a covered test, a log with
no budget lines, a missing log) and exits 0 when every answer is the one written down here.
"""
import re
import sys

LINE = re.compile(r"\[ budget   \] (\S+) cpu=([0-9.]+) s wall=([0-9.]+) s .*?watchdog=(\d+) s verdict=(\w+)")
HEADER = "test\tconfig\tcpu_median_s\truns\tquiet_wall_s\tnote"
WALL_OVER_S = 3.0


def table_walls(path, config):
    have = set()
    for number, line in enumerate(open(path, encoding="utf-8"), 1):
        line = line.rstrip("\n")
        if not line or line.startswith("#") or line == HEADER:
            continue
        cols = line.split("\t")
        if len(cols) != 6:
            sys.exit("budget_gaps: %s line %d: expected 6 tab-separated columns, found %d" % (path, number, len(cols)))
        if cols[1] == config and cols[4] != "-":
            have.add(cols[0])
    return have


def selftest():
    import io
    import os
    import tempfile
    from contextlib import redirect_stdout, redirect_stderr

    rows = [HEADER,
            "Covered.Slow\tdebug\t-\t-\t10\tx",
            "Covered.Slow\trelease\t-\t-\t1\tx",
            "Median.NoWall\tdebug\t5.000\t3\t-\tx"]
    log = [
        "[ budget   ] Covered.Slow cpu=1.000 s wall=12.000 s wall/cpu=12.00 cpu_budget=none watchdog=200 s verdict=unbudgeted",
        "[ budget   ] Gap.Slow cpu=1.000 s wall=7.500 s wall/cpu=7.50 cpu_budget=none watchdog=60 s verdict=unbudgeted",
        "[ budget   ] Gap.Slow cpu=1.000 s wall=6.000 s wall/cpu=6.00 cpu_budget=none watchdog=60 s verdict=unbudgeted",
        "[ budget   ] Median.NoWall cpu=5.000 s wall=4.000 s wall/cpu=0.80 cpu_budget=6.250 s watchdog=60 s verdict=within",
        "[ budget   ] Quick.Fast cpu=0.000 s wall=2.900 s wall/cpu=- cpu_budget=none watchdog=60 s verdict=unbudgeted",
        "[ budget   ] Near.Miss cpu=1.000 s wall=31.000 s wall/cpu=31.00 cpu_budget=none watchdog=60 s verdict=unbudgeted",
        "[ budget   ] Burn.Over cpu=9.000 s wall=2.000 s wall/cpu=0.22 cpu_budget=6.000 s watchdog=60 s verdict=over",
        "noise: not a budget line",
    ]
    failures = []

    def check(what, got, want):
        if got != want:
            failures.append("%s: got %r, wanted %r" % (what, got, want))

    def run(args):
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            rc = main(["budget_gaps.py"] + args)
        return rc, out.getvalue().splitlines()

    with tempfile.TemporaryDirectory() as d:
        t, g, e = (os.path.join(d, n) for n in ("t.tsv", "g.log", "e.log"))
        open(t, "w", encoding="utf-8", newline="\n").write("\n".join(rows) + "\n")
        open(g, "w", encoding="utf-8", newline="\n").write("\n".join(log) + "\n")
        open(e, "w", encoding="utf-8").write("nothing here\n")
        rc, out = run(["debug", t, g])
        check("exit with findings", rc, 1)
        check("last line", out[-1], "budget_gaps: 3 gap, 1 near, 1 over (6 tests)")  # Gap.Slow, Median.NoWall, Near.Miss
        check("the least wall of a repeated test", [l for l in out if l.startswith("gap:  Gap.Slow")][0].split(" wall=")[1].split(" ")[0], "6.000")
        check("a test over 3 s with a wall row is not a gap", any(l.startswith("gap:  Covered.Slow") for l in out), False)
        check("a test under 3 s is not a gap", any("Quick.Fast" in l for l in out), False)
        check("a median with no wall is a gap", any(l.startswith("gap:  Median.NoWall") for l in out), True)
        rc, out = run(["release", t, g])
        check("release has its own rows", any(l.startswith("gap:  Covered.Slow") for l in out), False)
        check("release: a debug-only row does not cover", any(l.startswith("gap:  Gap.Slow") for l in out), True)
        check("no budget lines", run(["debug", t, e])[0], 2)
        check("missing log", run(["debug", t, os.path.join(d, "none.log")])[0], 2)
        check("bad config", run(["both", t, g])[0], 2)
        open(g, "w", encoding="utf-8", newline="\n").write(
            "[ budget   ] A.B cpu=1.000 s wall=1.000 s wall/cpu=1.00 cpu_budget=none watchdog=60 s verdict=unbudgeted\n")
        rc, out = run(["debug", t, g])
        check("clean exit", (rc, out[-1]), (0, "budget_gaps: 0 gap, 0 near, 0 over (1 tests)"))
    for f in failures:
        print("selftest FAIL: " + f)
    if not failures:
        print("selftest ok")
    return 1 if failures else 0


def main(argv):
    if len(argv) == 2 and argv[1] == "--selftest":
        return selftest()
    if len(argv) < 4 or argv[1] not in ("debug", "release"):
        sys.stderr.write(__doc__)
        return 2
    config, table, logs = argv[1], argv[2], argv[3:]
    have = table_walls(table, config)
    seen = {}
    for path in logs:
        try:
            text = open(path, encoding="utf-8", errors="replace").read().split("\n")
        except OSError as e:
            sys.stderr.write("budget_gaps: cannot read %s: %s\n" % (path, e.strerror))
            return 2
        for line in text:
            m = LINE.search(line)
            if m:
                name, wall = m.group(1), float(m.group(3))
                cpu, dog, verdict = float(m.group(2)), int(m.group(4)), m.group(5)
                if name not in seen or wall < seen[name][0]:
                    seen[name] = (wall, cpu, dog, verdict)
    if not seen:
        print("budget_gaps: no [ budget   ] lines in %s" % ", ".join(logs))
        return 2
    gaps = sorted(((w, n) for n, (w, c, d, v) in seen.items() if w > WALL_OVER_S and n not in have), reverse=True)
    near = sorted(((w / d, w, d, n) for n, (w, c, d, v) in seen.items() if w > 0.5 * d), reverse=True)
    over = sorted(n for n, (w, c, d, v) in seen.items() if v == "over")
    for w, n in gaps:
        print("gap:  %s wall=%.3f s, no quiet_wall_s for %s in %s" % (n, w, config, table))
    for r, w, d, n in near:
        print("near: %s wall=%.3f s is %.0f%% of its %d s watchdog" % (n, w, 100 * r, d))
    for n in over:
        print("over: %s is over its CPU budget" % n)
    print("budget_gaps: %d gap, %d near, %d over (%d tests)" % (len(gaps), len(near), len(over), len(seen)))
    return 0 if not (gaps or near or over) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
