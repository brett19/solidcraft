#!/usr/bin/env python3
"""Reduce a capture of SolidCraft's scx calls (SOLIDCRAFT_SCX_CAPTURE_DIR) to scx's `sc-calls`
test data (scx PF4309): one JSON per call under `<out>/<area>/<case>.json`, the operand bodies
once each under `<out>/bodies/<sha256>.scxb` (STEP texts under `<out>/step/`), plus
`index.json`, `perf.json` (calls past the time budget: perf rows, not gate cases), `gaps.json`
(calls scx answered Unsupported or Defect: known gaps, not gate cases), and `SHA256SUMS`.

Usage:
  reduce.py <capture-dir> <out-dir> [--timings replay.json] [--max-cases 3000]
            [--max-bytes 25000000] [--case-bytes 5000000] [--slow-ms 1000]
            [--trivial-ms 1] [--trivial-faces 6] [--deny-list paths.txt]

`--timings` takes replay reports (comma-separated) (scx-rig `calls` runner, release build): a case whose replay
took past `--slow-ms` moves to perf.json. Without it, the capture's own wall times decide.

The case JSON carries no machine paths or user names: the call site is a path inside the
SolidCraft repository, the test a test name, every operand a content hash.

Every expectation is an outcome, never a recorded value:
- `expect.outcome` "ok": the call answers Ok; where it makes a body, the body passes the full
  check by SolidCraft's rule (scx-rig `check::verdict`: Clean, or Warned) as it did when captured;
- `expect.outcome` "refused": the call refuses with an error of kind Refused (its name may change);
- `expect.derived`: relations a replay derives from the operands themselves (a rigid move keeps the
  volume; a union holds at least its larger operand's volume and at most their sum; ...).
`recorded` (counts, volume, area, error names, times) feeds only a changed-report.
"""

import argparse
import collections
import hashlib
import json
import os
import re
import shutil
import sys

AREA = {
    "boolean": "booleans",
    "combine_sheet_rule": "booleans",
    "squeezed_into": "booleans",
    "split": "booleans",
    "blend_with": "blends",
    "blend_open": "blends",
    "shell": "offsets",
    "thicken": "offsets",
    "offset_faces": "offsets",
    "move_faces": "local",
    "remove_faces": "local",
    "check": "checks",
    "check_edit": "checks",
    "mass": "mass",
    "display_plan": "mesh",
    "plan": "mesh",
    "tessellate": "mesh",
    "step_import": "imports",
    "transform": "transform",
}

# How many cases an op takes in each round of the selection: the modelling operations first.
WEIGHT = {
    "boolean": 4, "blend_with": 4, "blend_open": 2, "combine_sheet_rule": 2, "split": 2,
    "shell": 2, "thicken": 2, "offset_faces": 2, "move_faces": 2, "remove_faces": 2,
    "display_plan": 2, "plan": 1, "tessellate": 1, "check": 1, "check_edit": 1, "mass": 1,
    "squeezed_into": 1, "step_import": 1, "transform": 1,
}

# Ops whose result is a body the replay checks.
MAKES_BODY = {
    "boolean", "combine_sheet_rule", "squeezed_into", "blend_with", "blend_open", "shell",
    "thicken", "offset_faces", "move_faces", "remove_faces", "transform",
}

SAFE_SITE = re.compile(r"^crates/[A-Za-z0-9_./-]+\.rs:\d+$")


def canon(v):
    return json.dumps(v, sort_keys=True, separators=(",", ":"))


def site_of(s):
    """The call site as a path inside the repository (no machine path)."""
    s = s or ""
    i = s.find("crates/")
    s = s[i:] if i >= 0 else os.path.basename(s)
    return s if SAFE_SITE.match(s) else "unknown"


def read_calls(cap):
    d = os.path.join(cap, "calls")
    for name in sorted(os.listdir(d)):
        if not name.endswith(".jsonl"):
            continue
        with open(os.path.join(d, name), encoding="utf-8", errors="replace") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    yield json.loads(line)
                except json.JSONDecodeError:
                    continue  # a line cut by a killed process


def operand_file(cap, o):
    if "body" in o:
        return "bodies", o["body"] + ".scxb"
    if "step" in o and "unrecorded" not in o:
        return "step", o["step"] + ".step"
    return None


def key_of(c):
    ops = [(o.get("role"), o.get("body") or o.get("step")) for o in c.get("operands", [])]
    s = c.get("settings") or {}
    return canon([c["op"], ops, c.get("options"), s.get("proofs"), c.get("resolution")])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("capture")
    ap.add_argument("out")
    ap.add_argument("--timings")
    ap.add_argument("--max-cases", type=int, default=3000)
    ap.add_argument("--max-bytes", type=int, default=19_000_000, help="operand bytes (the case JSON comes on top)")
    ap.add_argument("--max-suite-ms", type=float, default=90_000.0, help="the replay's whole time, by the timings' case_ms")
    ap.add_argument("--case-bytes", type=int, default=5_000_000)
    ap.add_argument("--slow-ms", type=float, default=1000.0)
    ap.add_argument("--trivial-ms", type=float, default=1.0)
    ap.add_argument("--trivial-faces", type=int, default=6)
    ap.add_argument("--deny-list", help="files whose sha256 may not appear among the operands (user designs)")
    ap.add_argument("--perf-cases", help="also write the slow calls as cases under this directory, to time them with the replay")
    ap.add_argument("--sc-commit", default="")
    ap.add_argument("--scx-commit", default="")
    a = ap.parse_args()

    deny = set()
    if a.deny_list:
        with open(a.deny_list) as f:
            deny = {l.split()[0] for l in f if l.strip()}

    stats = collections.Counter()
    by_op_raw = collections.Counter()
    groups = {}
    for c in read_calls(a.capture):
        stats["calls"] += 1
        by_op_raw[c["op"]] += 1
        k = key_of(c)
        g = groups.get(k)
        if g is None:
            groups[k] = g = {"call": c, "n": 0, "tests": collections.Counter(), "sites": collections.Counter(), "wall": [], "outcomes": collections.Counter()}
        g["n"] += 1
        test = c.get("test")
        if not test or test.startswith("--"):
            # Captures before the hook skipped libtest's flags read `--ignored` for the test.
            test = c.get("thread")
        if test and test != "main":
            g["tests"][test] += 1
        g["sites"][site_of(c.get("site"))] += 1
        g["wall"].append(c.get("wall_ms") or 0.0)
        oc = c.get("outcome") or {}
        g["outcomes"][canon([oc.get("ok"), oc.get("kind"), oc.get("name")])] += 1
    stats["distinct"] = len(groups)

    timings = {}
    for path in (a.timings or "").split(","):
        if path:
            with open(path) as f:
                for r in json.load(f).get("cases", []):
                    # Best of the reports' times (another job's load only slows a run); a
                    # failure in any report is kept.
                    t = timings.get(r["case"])
                    if t is None:
                        timings[r["case"]] = dict(r)
                        continue
                    for k in ("ms", "case_ms"):
                        if k in r:
                            t[k] = min(t.get(k, r[k]), r[k])
                    if r.get("verdict") != "pass":
                        t["verdict"], t["why"] = r["verdict"], r.get("why", "")

    sizes = {}

    def size_of(o):
        p = operand_file(a.capture, o)
        if not p:
            return 0
        if p not in sizes:
            try:
                sizes[p] = os.path.getsize(os.path.join(a.capture, *p))
            except OSError:
                sizes[p] = -1
        return sizes[p]

    gate, perf, gaps, dropped = [], [], [], collections.Counter()
    for k, g in groups.items():
        c = g["call"]
        oc = c.get("outcome") or {}
        ops = c.get("operands", [])
        if not c.get("replay"):
            dropped["not_replayable:" + c["op"]] += 1
            continue
        if any(size_of(o) < 0 for o in ops) or any(operand_file(a.capture, o) is None for o in ops):
            dropped["operand_missing:" + c["op"]] += 1
            continue
        if any((o.get("body") or o.get("step")) in deny for o in ops):
            dropped["denied"] += 1
            continue
        if len(g["outcomes"]) > 1:
            # The same call answered differently: flaky or load-dependent. Not a gate case.
            dropped["unstable:" + c["op"]] += 1
            gaps.append(("unstable", g))
            continue
        kind = oc.get("kind")
        if oc.get("ok") is False and kind in ("cancelled", "exhausted"):
            dropped[kind + ":" + c["op"]] += 1
            continue
        if oc.get("ok") is False and kind in ("unsupported", "defect"):
            gaps.append((kind, g))
            continue
        wall = sorted(g["wall"])[len(g["wall"]) // 2]
        faces = max([o.get("faces", 0) for o in ops] or [0])
        if wall < a.trivial_ms and faces <= a.trivial_faces:
            dropped["trivial:" + c["op"]] += 1
            continue
        nbytes = sum(max(size_of(o), 0) for o in ops)
        g["bytes"], g["wall_med"], g["faces"] = nbytes, wall, faces
        if nbytes > a.case_bytes:
            perf.append(("big", g))
            continue
        gate.append(g)

    def case_name(g):
        c = g["call"]
        h = hashlib.sha256(key_of(c).encode()).hexdigest()[:12]
        return f"{AREA.get(c['op'], 'other')}/{c['op']}-{h}"

    for g in gate:
        g["case"] = case_name(g)
    # Slow by the replay's release timing where there is one, else by the capture's.
    still = []
    for g in gate:
        t = timings.get(g["case"])
        if t and t.get("verdict") in ("FAIL", "input"):
            # Fails at the capture's own scx (an Ok whose body fails the full check, ...): a
            # finding for scx, not a gate case.
            g["why"] = t.get("why", "")
            gaps.append(("fails_at_capture_gate" if t["verdict"] == "FAIL" else "input", g))
            continue
        ms = t["ms"] if t else g["wall_med"]
        if ms > a.slow_ms:
            g["slow_ms"] = ms
            perf.append(("slow", g))
        else:
            still.append(g)
    gate = still

    # Selection: the ops in turn (a fair share of the case budget each); inside an op, the
    # least covered call site and test first, refusals before builds, then the fewest new
    # operand bytes (so the byte budget buys many cases), then the more faces.
    by_op = collections.defaultdict(list)
    for g in gate:
        by_op[g["call"]["op"]].append(g)
    site_seen = collections.Counter()

    test_seen = collections.Counter()

    def new_bytes(g):
        n = 0
        for o in g["call"]["operands"]:
            if (o.get("body") or o.get("step")) not in used_bodies:
                n += max(size_of(o), 0)
        return n

    def rank(g):
        c = g["call"]
        refused = (c.get("outcome") or {}).get("ok") is False
        site = next(iter(g["sites"]))
        test = min(g["tests"]) if g["tests"] else ""
        # Bytes in 16 kB steps, so among cases of about the same size the larger body wins.
        return (site_seen[site], test_seen[test], 0 if refused else 1, new_bytes(g) // 16384, -g["faces"])

    for op in by_op:
        by_op[op].sort(key=lambda g: (-g["faces"], g["bytes"]))
    chosen, used_bodies, total, suite_ms = [], set(), 0, 0.0
    queues = {op: list(v) for op, v in by_op.items()}
    while len(chosen) < a.max_cases and any(queues.values()):
        progressed = False
        for op in sorted(queues):
            for _ in range(WEIGHT.get(op, 1)):
                q = queues[op]
                if not q or len(chosen) >= a.max_cases:
                    break
                q.sort(key=rank)
                g = q.pop(0)
                new = new_bytes(g)
                t = timings.get(g["case"]) or {}
                cost = t.get("case_ms") or 3 * t.get("ms", g["wall_med"]) + 5
                if total + new > a.max_bytes or suite_ms + cost > a.max_suite_ms:
                    dropped["over_budget:" + op] += 1
                    continue
                suite_ms += cost
                for o in g["call"]["operands"]:
                    used_bodies.add(o.get("body") or o.get("step"))
                total += new
                site_seen[next(iter(g["sites"]))] += 1
                if g["tests"]:
                    test_seen[min(g["tests"])] += 1
                chosen.append(g)
                progressed = True
        if not progressed:
            break
    for q in queues.values():
        for g in q:
            dropped["not_chosen:" + g["call"]["op"]] += 1

    if os.path.exists(a.out):
        shutil.rmtree(a.out)
    os.makedirs(a.out)

    def copy_operands(c, into):
        refs = []
        for o in c["operands"]:
            sub, name = operand_file(a.capture, o)
            dst = os.path.join(into, sub, name)
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            if not os.path.exists(dst):
                shutil.copyfile(os.path.join(a.capture, sub, name), dst)
            r = {"role": o["role"], "file": f"{sub}/{name}"}
            for f in ("faces", "edges", "vertices", "resolution"):
                if f in o:
                    r[f] = o[f]
            refs.append(r)
        return refs

    def case_json(g):
        c = g["call"]
        oc = c.get("outcome") or {}
        expect = {}
        if oc.get("ok"):
            expect["outcome"] = "ok"
            if c["op"] in MAKES_BODY:
                expect["result_passes_full_check"] = True
            if c["op"] in ("check", "check_edit"):
                definite = [k for k in oc.get("finding_kinds", []) if k != "VertexNotManifold"]
                expect["verdict_passes"] = not definite
        else:
            expect["outcome"] = "refused"
        derived = []
        op = c["op"]
        opt = c.get("options") or {}
        if oc.get("ok"):
            if op == "transform":
                derived.append("volume_equals_operand")
            if op == "boolean" and opt.get("op") == "Union":
                derived.append("union_volume_between_max_and_sum")
            if op == "boolean" and opt.get("op") == "Subtract":
                derived.append("subtract_volume_at_most_a")
            if op == "boolean" and opt.get("op") == "Intersect":
                derived.append("intersect_volume_at_most_min")
        if derived:
            expect["derived"] = derived
        recorded = {k: v for k, v in oc.items() if k not in ("text",)}
        recorded["wall_ms_capture"] = round(g["wall_med"], 3)
        return {
            "format": "sc-calls/1",
            "case": g["case"],
            "op": c["op"],
            "options": c.get("options") or {},
            "options_debug": c.get("options_debug") or [],
            "settings": c.get("settings"),
            "resolution": c.get("resolution"),
            "operands": copy_operands(c, a.out),
            "expect": expect,
            "recorded": recorded,
            "origin": {
                "calls": g["n"],
                "sites": sorted(g["sites"]),
                "tests": sorted(g["tests"])[:20],
            },
        }

    index = []
    for g in chosen:
        cj = case_json(g)
        p = os.path.join(a.out, g["case"] + ".json")
        os.makedirs(os.path.dirname(p), exist_ok=True)
        with open(p, "w") as f:
            json.dump(cj, f, sort_keys=True, separators=(",", ":"))
            f.write("\n")
        index.append({"case": g["case"], "op": cj["op"], "expect": cj["expect"]["outcome"]})

    def row(why, g):
        c = g["call"]
        return {
            "why": why,
            "case": g.get("case") or case_name(g),
            "op": c["op"],
            "ms": round(g.get("slow_ms", g.get("wall_med", 0.0)), 1),
            "bytes": g.get("bytes"),
            "faces": g.get("faces"),
            "operands": [o.get("body") or o.get("step") for o in c["operands"]],
            "options": c.get("options"),
            "outcome": {k: v for k, v in (c.get("outcome") or {}).items() if k != "text"},
            "sites": sorted(g["sites"]),
            "tests": sorted(g["tests"])[:5],
            "replay": g.get("why"),
        }

    if a.perf_cases:
        if os.path.exists(a.perf_cases):
            shutil.rmtree(a.perf_cases)
        os.makedirs(a.perf_cases)
        out_root = a.out
        for why, g in perf:
            if why != "slow":
                continue
            a.out = a.perf_cases
            cj = case_json(g)
            a.out = out_root
            p = os.path.join(a.perf_cases, g["case"] + ".json")
            os.makedirs(os.path.dirname(p), exist_ok=True)
            with open(p, "w") as f:
                json.dump(cj, f, indent=1, sort_keys=True)
    with open(os.path.join(a.out, "perf.json"), "w") as f:
        json.dump([row(w, g) for w, g in sorted(perf, key=lambda x: -x[1].get("slow_ms", x[1].get("wall_med", 0)))], f, indent=1)
    with open(os.path.join(a.out, "gaps.json"), "w") as f:
        json.dump([row(w, g) for w, g in gaps], f, indent=1)
    by_op_chosen = collections.Counter(g["call"]["op"] for g in chosen)
    summary = {
        "sc_commit": a.sc_commit,
        "scx_commit": a.scx_commit,
        "calls_captured": stats["calls"],
        "calls_by_op": dict(sorted(by_op_raw.items())),
        "distinct_calls": stats["distinct"],
        "cases": len(chosen),
        "cases_by_op": dict(sorted(by_op_chosen.items())),
        "operand_bytes": total,
        "replay_ms_estimate": round(suite_ms),
        "perf_rows": len(perf),
        "gap_rows": len(gaps),
        "dropped": dict(sorted(dropped.items())),
    }
    with open(os.path.join(a.out, "index.json"), "w") as f:
        json.dump({"summary": summary, "cases": index}, f, indent=1)
    # SHA256SUMS of every file, paths relative to the root.
    sums = []
    for root, _, files in os.walk(a.out):
        for n in files:
            p = os.path.join(root, n)
            rel = os.path.relpath(p, a.out)
            if rel == "SHA256SUMS":
                continue
            with open(p, "rb") as f:
                sums.append((rel, hashlib.sha256(f.read()).hexdigest()))
    with open(os.path.join(a.out, "SHA256SUMS"), "w") as f:
        for rel, h in sorted(sums):
            f.write(f"{h}  {rel}\n")
    json.dump(summary, sys.stdout, indent=1)
    print()


if __name__ == "__main__":
    main()
