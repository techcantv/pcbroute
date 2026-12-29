"""pcbroute-hard: the slow, thorough router beside pcbroute.

    python3 -I tools/pcbroute_hard.py -de IN.dsn -do OUT.ses [--rules RULES.json] [--plane-mode reserve|refill] [pcbroute options]

pcbroute reads the board and scores the result; the search is hard/hard.cpp (`make hard`; $PCBROUTE and $PCBROUTE_HARD
name other binaries than build/pcbroute and build/pcbroute-hard). It fits the grid to the board's pads and routes. If
connections are missing, pcbroute itself has a go (with its options), so by pcbroute's own count the result never has more of
them open than pcbroute's; if some still are, three bolder attempts follow. The first result that connects everything is
taken, else the one with the fewest open connections, then the fewest vias.
--rules: the board rules a DSN has no place for (hard_rules.py). reserve (the default): a pour is a wall to other nets;
refill: tracks may cross another net's pour at a price, and pours cut into islands are joined again.
Exit code as pcbroute's: 0 all connected, 2 connections open. Standard library only."""
import argparse
import bisect
import collections
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor

BUILD = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "build")

NAME = "pcbroute-hard"
ROUNDS, LIMIT, REACH, NEAR, PASSES, CLEAN_VIA, RESCUE = 40, 600, 0.7, 4, 12, 20, 60
# price per mm through another net's pour, preferred direction (share), mm of track a via costs
TRIES = [("3", "0", "6"), ("0.5", "0", "1.5"), ("0.5", "0.8", "6"), ("0.5", "-0.3", "1.5")]
BUDGET = 2400          # s: no new attempts after this 
VIA = re.compile(r"Via\[(\d+)-(\d+)\]_([\d.]+):([\d.]+)_um")
EVAL = re.compile(r"eval: (\d+) nets, (\d+) connections, (\d+) open, (\d+) violations, ([\d.]+) mm of track, (\d+) vias")


def say(s):
    print(s, flush=True)


def shape(r, poly, segs):
    return " ".join([f"{r:.1f}", str(int(poly)), str(len(segs)), *(f"{x:.1f}" for g in segs for x in g)])


def item_shape(i):
    return shape(i["r"], i["poly"], i["segs"])


def ring(pts):
    return [[*p, *q] for p, q in zip(pts, pts[1:] + pts[:1])]


def box(i):
    xs = [v for g in i["segs"] for v in (g[0], g[2])]
    ys = [v for g in i["segs"] for v in (g[1], g[3])]
    return min(xs), min(ys), max(xs), max(ys)


def span(t, i):
    depth, quoted = 0, False
    for k in range(i, len(t)):
        c = t[k]
        if c == '"':
            quoted = not quoted
        elif not quoted and c == "(":
            depth += 1
        elif not quoted and c == ")":
            depth -= 1
            if not depth:
                return k + 1
    raise SystemExit("unbalanced DSN")


def dsn_rules(text, layers, n_classes):
    """What the board dump leaves out: resolution, edge clearance (um), and per class the via (name, um, drill um) and
    the layers its nets may use (a bit each). Class 0 is the structure's own rule, the others the DSN's in order."""
    res = re.search(r"\(resolution um ([\d.]+)\)", text)
    edge = re.search(r"\(edge_clearance ([\d.]+)\)", text)

    def via(block, key):
        m = re.search(r"\(" + key + r"((?:\s+(?:\"[^\"]*\"|[^\s()]+))+)", block)
        for v in re.findall(r'"[^"]*"|[^\s()]+', m[1]) if m else ():
            n = VIA.fullmatch(v.strip('"'))
            if n and int(n[1]) == 0 and int(n[2]) == len(layers) - 1 and float(n[3]) > 0 and float(n[4]) > 0:
                return v.strip('"'), float(n[3]), float(n[4])
    first = via(text, "via")
    if not first:
        raise SystemExit(f"{NAME}: the board has no through via with a size this router can read")
    every = (1 << len(layers)) - 1
    out = [(first, every)]
    net = text.find("(network")
    for m in re.finditer(r"\(class\s", text[net:] if net >= 0 else ""):
        block = text[net + m.start():span(text, net + m.start())]
        ul = re.search(r"\(use_layer((?:\s+(?:\"[^\"]*\"|[^\s()]+))+)", block)
        names = [x.strip('"') for x in re.findall(r'"[^"]*"|[^\s()]+', ul[1])] if ul else None
        mask = sum(1 << k for k, n in enumerate(layers) if n in names) if names else every
        out.append((via(block, "use_via") or first, mask or every))
    if len(out) != n_classes:          # never guess which rule is whose
        raise SystemExit(f"{NAME}: {len(out)} net classes in the DSN, {n_classes} on the board as pcbroute reads it")
    return float(res[1]) if res else 1.0, float(edge[1]) if edge else 500.0, out


def best_grid(b):
    """(pitch, (shift x, shift y)) um on which most of the tracks that fit between neighbouring pads have a grid line: the
    coarsest pitch within 1.5 % of the best. Tracks of the class most nets are in."""
    use = collections.Counter(n["cls"] for n in b["nets"] if n["pins"] > 0)
    c = b["classes"][use.most_common(1)[0][0]] if use else b["classes"][0]
    w, c = c["width"], c["clearance"]
    gaps, by, reach = ([], []), collections.defaultdict(set), 4 * (w + c) + c
    for i in b["items"]:
        if i["k"] != "plane":
            x0, y0, x1, y1 = box(i)
            by[i["layer"]].add(tuple(round(v, 1) for v in (x0 - i["r"], y0 - i["r"], x1 + i["r"], y1 + i["r"])))
    for P in by.values():
        P = sorted(P)[:20000]
        for x in (0, 1):
            y = 1 - x
            Q = sorted(P, key=lambda p: p[x])
            at = [p[x] for p in Q]
            for q in P:
                for z in Q[bisect.bisect_right(at, q[2 + x]):bisect.bisect_right(at, q[2 + x] + reach)]:
                    if min(z[2 + y], q[2 + y]) - max(z[y], q[y]) > 0.5 * (q[2 + y] - q[y]):
                        if z[x] - q[2 + x] >= w + 2 * c - 0.01:
                            gaps[x].append((q[2 + x], z[x]))
                        break
    lines = [collections.Counter((s + c + w / 2, e - c - w / 2) for s, e in g) for g in gaps]

    def lanes(G, p, o):
        n, need = 0, math.ceil((w + c) / p - 1e-4) * p
        for (s, e), k in G.items():
            f = math.ceil((s + o) / p - 1e-4) * p - o
            if f <= e + 0.01:
                n += k * (1 + math.floor((e - f + 0.01) / need))
        return n
    best = {}
    for p in sorted({round(v, 1) for v in (63.5, 75, 80, 90, 100, 127, *(math.ceil((w + c) / k * 10) / 10
                                                                         for k in (3, 4, 5, 6))) if 60 <= v <= 130}):
        d = max(5.0, p / 20)
        offs = [round(k * d, 1) for k in range(math.ceil(p / d - 1e-9))]
        off = [max((lanes(G, p, o), -o) for o in offs) if G else (0, 0.0) for G in lines]
        best[p] = (off[0][0] + off[1][0], -off[0][1], -off[1][1])
    top = max(v[0] for v in best.values())
    if not top:
        return 100.0, (0.0, 0.0)
    p = max(k for k, v in best.items() if v[0] >= 0.985 * top)
    return p, best[p][1:]


def board_input(b, edge, classes, R):
    """The router's input but for its first line (the grid)."""
    items, layers = b["items"], b["layers"]
    ln = [f"{edge}", str(len(b["classes"]))]
    ln += [f"{max(c['width'], R.get('min_width', 0))} {max(c['clearance'], R.get('min_clearance', 0))} {v[1]} {v[2]} {mask}"
           for c, (v, mask) in zip(b["classes"], classes)]
    ln += [str(len(b["nets"]))] + [f"{n['cls']} {n['pins']}" for n in b["nets"]]
    body = [f"{3 if i['k'] == 'plane' else 0} {i['net']} {i['layer']} {i['group']} {item_shape(i)}" for i in items]
    bare = [z for z in R.get("keepouts", ()) if z] if R else []

    def forbids(k, what):          # 1: with the class's clearance (a hole), 2: a rule area, which copper may touch
        z = box(k)
        area = k["poly"] and not k["r"] and any(all(abs(u - v) < 10 for u, v in zip(z, q)) for q in bare)
        return (2 if area else 1) if k[what] else 0
    rest = [str(len(b["keepouts"]))] + [f"{k['layer']} {forbids(k, 'wires')} {forbids(k, 'vias')} {item_shape(k)}" for k in b["keepouts"]]
    rest += [shape(0.0, 1, ring(b["outline"]))]
    if R:
        own, boxes = [0.0] * len(items), []
        for i in items:
            x0, y0, x1, y1 = box(i)
            boxes.append((x0 - i["r"] - 1, y0 - i["r"] - 1, x1 + i["r"] + 1, y1 + i["r"] + 1))
        for q in R["pads"]:          # pads that ask for more clearance than their class
            for t, (i, z) in enumerate(zip(items, boxes)):
                if i["k"] != "plane" and z[0] <= q["x"] <= z[2] and z[1] <= q["y"] <= z[3] and \
                        (b["nets"][i["net"]]["name"] if i["net"] >= 0 else "") in (q["net"], ""):
                    own[t] = max(own[t], q["own"])
        ec = max(edge, R["edge_clearance"])          # board edges and cut-outs: copper of no net on every layer
        cut = [f"0 -1 {l} -1 {shape(0.0, 0, [e])}" for e in R["edges"] for l in range(len(layers))] if ec > 0 else []
        own += [ec] * len(cut)
        nid = {n["name"]: k for k, n in enumerate(b["nets"])}
        for q in R["art"]:          # copper artwork: part of the pad of its net that it touches, else an obstacle
            if q["layer"] not in layers:
                continue
            P, l, net, grp = q["pts"], layers.index(q["layer"]), nid.get(q["net"], -1), -1
            for i, z in zip(items, boxes) if net >= 0 else ():
                if i["net"] == net and i["layer"] == l and i["k"] != "plane":
                    x, y = (z[0] + z[2]) / 2, (z[1] + z[3]) / 2
                    odd = sum((u[1] > y) != (v[1] > y) and x < (v[0] - u[0]) * (y - u[1]) / (v[1] - u[1]) + u[0]
                              for u, v in zip(P, P[1:] + P[:1])) % 2
                    if odd or any(z[0] <= p[0] <= z[2] and z[1] <= p[1] <= z[3] for p in P):
                        grp = i["group"]
                        break
            cut.append(f"0 {net if grp >= 0 else -1} {l} {grp} {shape(0.0, 1, ring(P))}")
            own.append(0.0)
        for q in R["pads"]:          # holes without copper: KiCad wants the edge clearance to them
            if q["hole"] and not q["net"] and q["own"] >= R["hole_clearance"]:
                cut += [f"0 -1 {l} -1 {shape(q['hole'] / 2, 0, [[q['x'], q['y'], q['x'], q['y']]])}" for l in range(len(layers))]
                own += [max(R["hole_clearance"], R["edge_clearance"])] * len(layers)
        body = body + cut
        hol = [q for q in R["pads"] if q["hole"]]
        rest += [f"R {R['min_width']} {R['hole_to_hole']} {R['hole_clearance']}", " ".join(f"{v:g}" for v in own),
                 str(len(hol))] + [f"{q['x']} {q['y']} {q['hole']}" for q in hol]
        if R["areas"]:          # where custom rules allow less
            rest += [f"A {len(R['areas'])}"] + [f"{int(q['outer'])} {q['clearance']} {q['width']} {shape(0.0, 1, ring(q['pts']))}"
                                                for q in R["areas"]]
    return "\n".join(ln + [str(len(body))] + body + rest) + "\n"


def grid_line(b, step, shift):
    xs, ys = [p[0] for p in b["outline"]], [p[1] for p in b["outline"]]
    x0, y0 = (math.floor(min(v) / step) * step - s for v, s in ((xs, shift[0]), (ys, shift[1])))
    nx, ny = (math.ceil((max(v) - o) / step) + 1 for v, o in ((xs, x0), (ys, y0)))
    return f"{len(b['layers'])} {step} {x0} {y0} {nx} {ny}\n"


def ses_text(b, classes, res, path):
    names = [f'"{x}"' if re.search(r"[\s()]", x) else x for x in b["layers"]]
    by, vias = {}, {}
    for line in open(path):
        v = line.split()
        n = int(v[1])
        if v[0] == "W":
            xy = " ".join(str(round(float(x) * res)) for x in v[5:])
            by.setdefault(n, []).append(f"        (wire (path {names[int(v[2])]} {round(float(v[3]) * res)} {xy}))")
        else:
            via = classes[b["nets"][n]["cls"]][0]
            vias[via[0]] = via[1]
            by.setdefault(n, []).append(f'        (via "{via[0]}" {round(float(v[2]) * res)} {round(float(v[3]) * res)})')
    lib = "\n".join(f'      (padstack "{n}"\n' + "\n".join(f"        (shape (circle {x} {round(d * res)} 0 0))" for x in names) +
                    "\n        (attach off)\n      )" for n, d in vias.items())
    net = "\n".join(f'      (net "{b["nets"][n]["name"]}"\n' + "\n".join(w) + "\n      )" for n, w in sorted(by.items()))
    return (f"(session {NAME}\n  (base_design board)\n  (routes\n    (resolution um {res:g})\n    (library_out\n{lib}\n    )\n"
            f"    (network_out\n{net}\n    )\n  )\n)\n")


def free_kb():
    """Free memory in kB, or None where it cannot be read (then attempts run one after the other)."""
    try:
        with open("/proc/meminfo") as f:
            return int(re.search(r"MemAvailable:\s+(\d+)", f.read())[1])
    except (OSError, TypeError):
        return None


def child_kb():
    try:
        import resource
        return resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss
    except ImportError:
        return None


class Run:
    def __init__(self, dsn, rules=None, refill=False, extra=(), threads=2, pcbroute=None, hard=None, work=None):
        self.dsn, self.refill, self.extra, self.threads, self.work = dsn, refill, list(extra), threads, work
        self.mode = ["--plane-mode", "refill"] if refill else []
        self.pcbroute, self.hard = (pcbroute or os.environ.get("PCBROUTE") or os.path.join(BUILD, "pcbroute"),
                                   hard or os.environ.get("PCBROUTE_HARD") or os.path.join(BUILD, "pcbroute-hard"))
        for exe, target in ((self.pcbroute, "make"), (self.hard, "make hard")):
            if not os.path.isfile(exe):
                raise SystemExit(f"{NAME}: {exe} is missing: build it with `{target}`")
        text = open(dsn).read()
        dump = os.path.join(work, "board.json")
        p = subprocess.run([self.pcbroute, "-de", dsn, "--dump-board", dump], capture_output=True, text=True, timeout=600)
        if p.returncode or not os.path.exists(dump):
            raise SystemExit(f"{NAME}: the board could not be read: {(p.stdout + p.stderr)[-400:]}")
        self.b = b = json.load(open(dump))
        if not b["outline"]:
            raise SystemExit(f"{NAME}: the board has no outline")
        self.res, edge, self.classes = dsn_rules(text, b["layers"], len(b["classes"]))
        self.body = board_input(b, edge, self.classes, rules or {})

    def search(self, grid, tag, knobs=None, log=None):
        """One run of the search on a grid: its own summary (a dict). knobs None: only count what this grid cannot join."""
        inp, out = (os.path.join(self.work, f"{tag}.{e}") for e in ("in", "out"))
        with open(inp, "w") as f:
            f.write(grid_line(self.b, *grid) + self.body)
        env = {k: v for k, v in os.environ.items() if k not in ("NNPOUR", "NNDIR", "NNRESCUE", "NNMEND", "NNCHAIN")}
        pour, way, via = knobs or ("0", "0", "1.5")
        if knobs:
            env.update(NNDIR=way, NNRESCUE=str(RESCUE), **(dict(NNPOUR=pour, NNMEND="1") if self.refill else {}))
        cmd = [self.hard, inp, out, str(ROUNDS if knobs else -1), str(LIMIT), str(self.threads), str(REACH), str(NEAR), via,
               str(PASSES), str(CLEAN_VIA)]
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, errors="replace")
        err = []

        def read():
            for line in p.stderr:
                err.append(line)
                if log:
                    say(line.rstrip("\n"))
        t = threading.Thread(target=read, daemon=True)
        t.start()
        res = p.stdout.read()
        t.join()
        if p.wait():
            raise RuntimeError(f"the search stopped (exit {p.returncode}): {''.join(err)[-300:]}")
        return json.loads(res)

    def attempt(self, k, grid, log=False):
        """(score, session text) of attempt k, scored by pcbroute; None when it failed."""
        try:
            info = self.search(grid, f"try{k}", TRIES[k], log)
        except (RuntimeError, OSError, ValueError) as e:
            say(f"attempt {k + 1}: {e}")
            return None
        ses = os.path.join(self.work, f"try{k}.ses")
        with open(ses, "w") as f:
            f.write(ses_text(self.b, self.classes, self.res, os.path.join(self.work, f"try{k}.out")))
        return self.score(ses, f"attempt {k + 1}", info["rounds"])

    def usual(self):
        """pcbroute's own result, scored the same way; None when it failed."""
        ses = os.path.join(self.work, "pcbroute.ses")
        try:
            p = subprocess.run([self.pcbroute, "-de", self.dsn, "-do", ses, "--time-limit", str(LIMIT), *self.extra, *self.mode],
                               capture_output=True, text=True, errors="replace", timeout=2 * LIMIT + 300)
        except (OSError, subprocess.TimeoutExpired) as e:
            say(f"pcbroute: {e}")
            return None
        if not os.path.exists(ses):
            say(f"pcbroute: no result: {(p.stdout + p.stderr)[-300:]}")
            return None
        m = re.search(r"(\d+) rounds", p.stdout + p.stderr)
        x = self.score(ses, "pcbroute", int(m[1]) if m else 0)
        return x if x and not x[0]["violations"] else None

    def score(self, ses, who, rounds):
        mode = self.mode
        p = subprocess.run([self.pcbroute, "-de", self.dsn, *mode, "--eval", ses], capture_output=True, text=True, timeout=900)
        m = EVAL.search(p.stdout)
        if not m:
            say(f"{who}: no score: {(p.stdout + p.stderr)[-300:]}")
            return None
        x = dict(zip(("nets", "connections", "open", "violations"), map(int, m.groups()[:4])), mm=float(m[5]), vias=int(m[6]),
                 rounds=rounds, first=[s.strip() for s in p.stderr.splitlines() if "violation:" in s][:5])
        say(f"{who}: {x['open']} connections open, {x['vias']} vias, {x['mm']:.0f} mm")
        with open(ses) as f:
            return x, f.read()

    def route(self):
        t0 = time.monotonic()
        fit = best_grid(self.b)
        lost = self.search(fit, "grid")["walled_links"]
        if lost >= 3 and lost - self.search((50.0, (0.0, 0.0)), "grid")["walled_links"] >= 3:
            fit = (50.0, (0.0, 0.0))
        nets = sum(n["pins"] > 0 for n in self.b["nets"])
        say(f"grid {fit[0]:g} um fitted to the pads, {nets} nets to route")
        got, tries = [self.attempt(0, fit, log=True)], range(1, len(TRIES))
        if not (got[0] and got[0][0]["open"] == 0):
            got.append(self.usual())
        if not any(x and x[0]["open"] == 0 for x in got):
            one, free = child_kb(), free_kb()          # side by side only when the memory is there
            side = 1 if not one or not free or (os.cpu_count() or 1) < 6 else max(1, min(3, int(free * 0.7 // max(one, 1))))
            say(f"trying {len(tries)} other ways, {side} at a time")
            with ThreadPoolExecutor(side) as ex:
                for x in ex.map(lambda k: self.attempt(k, fit) if time.monotonic() - t0 < BUDGET else None, tries):
                    got.append(x)
        good = [x for x in got if x]
        if not good:
            raise SystemExit(f"{NAME}: no attempt gave a result")
        done = [x for x in good if x[0]["open"] == 0]
        return done[0] if done else min(good, key=lambda x: (x[0]["open"], x[0]["vias"]))


def main(argv=None):
    ap = argparse.ArgumentParser(prog=NAME, description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-de", required=True, metavar="IN.dsn")
    ap.add_argument("-do", required=True, metavar="OUT.ses")
    ap.add_argument("--rules", help="RULES.json of hard_rules.py")
    ap.add_argument("--plane-mode", choices=("reserve", "refill"), default="reserve")
    ap.add_argument("-mt", type=int, default=2, help="search threads of one attempt (default 2)")
    a, other = ap.parse_known_args(argv)
    t0 = time.monotonic()
    rules = json.load(open(a.rules)) if a.rules else None
    with tempfile.TemporaryDirectory(prefix="route-hard-") as work:
        x, text = Run(a.de, rules, a.plane_mode == "refill", other, threads=max(1, a.mt), work=work).route()
    with open(a.do, "w") as f:
        f.write(text)
    for v in x["first"]:
        say(v)
    say(f"{NAME}: {x['nets']} nets, {x['connections']} connections, {x['open']} unrouted, {x['rounds']} rounds, "
        f"{x['violations']} violations, {x['vias']} vias, total {time.monotonic() - t0:.1f} s")
    return 2 if x["open"] else 0


if __name__ == "__main__":
    sys.exit(main())
