"""pcbroute reads the keepouts inside footprint images (KiCad writes one per copper layer for every bare NPTH hole,
and the footprint's rule areas there): placed, rotated and mirrored with their component, and obeyed by routing and
by --eval. --no-image-keepouts reads only the structure's, as before.

usage: python3 -I tests/test_image_keepouts.py   (PCBROUTE=path/to/pcbroute, default build/pcbroute;
       PCBROUTE_OLD=build-old/pcbroute, a build from before the fix, adds the A/B case)
"""
import json
import os
import re
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROUTER = os.environ.get("PCBROUTE", os.path.join(HERE, "..", "build", "pcbroute"))
OLD = os.environ.get("PCBROUTE_OLD", os.path.join(HERE, "..", "build-old", "pcbroute"))

HEAD = """(pcb test.dsn
  (resolution um 10)
  (unit um)
  (structure
    (layer F.Cu (type signal))
    (layer B.Cu (type signal))
    (boundary (path pcb 0  0 0  20000 0  20000 10000  0 10000  0 0))
    (via V)
    (rule (width 200) (clearance 200))
  )
"""

LIB = """  (library
    (image P (pin TH 1 0 0))
    (image M (keepout "" (circle F.Cu 3000)) (keepout "" (circle B.Cu 3000)))
    (image K
      (keepout "" (polygon F.Cu 0  1000 0  2000 0  2000 500  1000 500))
      (via_keepout "" (circle signal 400 0 1500))
    )
    (padstack TH (shape (circle F.Cu 800)) (shape (circle B.Cu 800)) (attach off))
    (padstack V (shape (circle F.Cu 600)) (shape (circle B.Cu 600)) (attach off))
  )
  (network
    (net N1 (pins A1-1 B1-1))
    (class default N1 (circuit (use_via V)) (rule (width 200) (clearance 200)))
  )
)
"""


def dsn(places):
    """places: (image, ref, x, y, side, rotation)"""
    comps = {}
    for img, ref, x, y, side, rot in places:
        comps.setdefault(img, []).append(f"(place {ref} {x} {y} {side} {rot})")
    pl = "".join(f"    (component {img} {' '.join(p)})\n" for img, p in comps.items())
    return HEAD + "  (placement\n" + pl + "  )\n" + LIB


def run(router, text, *args):
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "test.dsn")
        with open(p, "w") as f:
            f.write(text)
        out = {}
        if "--dump-board" in args:
            j = os.path.join(d, "dump.json")
            rest = [a for a in args if a != "--dump-board"]
            subprocess.run([router, "-de", p, *rest, "--dump-board", j], check=True, capture_output=True)
            with open(j) as f:
                out["dump"] = json.load(f)
        else:
            s = os.path.join(d, "test.ses")
            r = subprocess.run([router, "-de", p, "-do", s, "-mt", "1", *args], capture_output=True, text=True)
            out["route"] = r
            ev = subprocess.run([ROUTER, "-de", p, "--eval", s], capture_output=True, text=True)
            out["eval"] = ev.stdout + ev.stderr
        return out


def boxes(dump):
    res = []
    for k in dump["keepouts"]:
        xs = [v for s in k["segs"] for v in (s[0], s[2])]
        ys = [v for s in k["segs"] for v in (s[1], s[3])]
        res.append((k["layer"], k["wires"], k["vias"], round(min(xs)), round(min(ys)), round(max(xs)), round(max(ys)),
                    round(k["r"])))
    return sorted(res)


def violations(ev):
    m = re.search(r"(\d+) violations?", ev)
    return int(m.group(1)) if m else None


class ImageKeepouts(unittest.TestCase):
    def test_placed_rotated_mirrored(self):
        d = run(ROUTER, dsn([("P", "A1", 1000, 1000, "front", 0), ("P", "B1", 19000, 1000, "front", 0),
                             ("K", "K1", 5000, 5000, "front", 0), ("K", "K2", 5000, 5000, "front", 90),
                             ("K", "K3", 5000, 5000, "back", 0)]), "--dump-board")["dump"]
        F, B = 0, 1
        self.assertEqual(boxes(d), sorted([
            # K1: as drawn, on F.Cu (wires and vias); its via keepout at (0, 1500) on every layer
            (F, 1, 1, 6000, 5000, 7000, 5500, 0), (-1, 0, 1, 5000, 6500, 5000, 6500, 200),
            # K2: turned 90 degrees counter-clockwise about the part's origin
            (F, 1, 1, 4500, 6000, 5000, 7000, 0), (-1, 0, 1, 3500, 5000, 3500, 5000, 200),
            # K3: on the back: x mirrored, F.Cu becomes B.Cu
            (B, 1, 1, 3000, 5000, 4000, 5500, 0), (-1, 0, 1, 5000, 6500, 5000, 6500, 200),
        ]))

    def test_switch_off(self):
        d = run(ROUTER, dsn([("P", "A1", 1000, 1000, "front", 0), ("P", "B1", 19000, 1000, "front", 0),
                             ("K", "K1", 5000, 5000, "back", 90)]), "--dump-board", "--no-image-keepouts")["dump"]
        self.assertEqual(d["keepouts"], [])

    def test_route_goes_around_a_hole(self):
        board = dsn([("P", "A1", 2000, 5000, "front", 0), ("P", "B1", 18000, 5000, "front", 0),
                     ("M", "H1", 10000, 5000, "front", 0)])
        r = run(ROUTER, board)
        self.assertEqual(r["route"].returncode, 0, r["route"].stderr)
        self.assertIn("0 unrouted", r["route"].stderr + r["route"].stdout)
        self.assertEqual(violations(r["eval"]), 0, r["eval"])

    def test_route_keeps_the_class_clearance_from_a_hole(self):
        # KiCad writes a bare hole, or a pad without a net, as an image keepout, and its DRC holds other copper to the
        # default class's clearance from it (200 here): the track's edge must stay that far from the 3 mm hole
        board = dsn([("P", "A1", 2000, 5000, "front", 0), ("P", "B1", 18000, 5000, "front", 0),
                     ("M", "H1", 10000, 5000, "front", 0)])
        with tempfile.TemporaryDirectory() as d:
            p, s = os.path.join(d, "test.dsn"), os.path.join(d, "test.ses")
            with open(p, "w") as f:
                f.write(board)
            r = subprocess.run([ROUTER, "-de", p, "-do", s, "-mt", "1"], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            with open(s) as f:
                ses = f.read()
        gap = 1e9
        for w, *xy in re.findall(r"\(wire \(path \S+ (\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+)\)\)", ses):
            ax, ay, bx, by = (int(v) / 10 for v in xy)  # resolution um 10
            # distance from the hole's centre to the segment, less the hole's radius and the track's half width
            dx, dy = bx - ax, by - ay
            t = max(0.0, min(1.0, ((10000 - ax) * dx + (5000 - ay) * dy) / (dx * dx + dy * dy or 1)))
            dist = ((ax + t * dx - 10000) ** 2 + (ay + t * dy - 5000) ** 2) ** 0.5
            gap = min(gap, dist - 1500 - int(w) / 20)
        self.assertGreaterEqual(gap, 199, ses)

    def test_rule_area_keeps_no_clearance(self):
        # a footprint's rule area comes twice: in the image and as a board keepout (KiCad's export). KiCad's DRC
        # gives it no clearance, unlike a hole. Two walls of it, on both layers, leave a 400 um corridor: a 200 um
        # track gets through only when copper may run right up to them (the SHT4x's notched keepout, where the
        # default clearance made all four pads unreachable)
        walls = [(-4000, -5000, 4000, -200), (-4000, 200, 4000, 5000)]
        poly = lambda l, x0, y0, x1, y1, dx=0, dy=0: (f'(keepout "" (polygon {l} 0  {x0 + dx} {y0 + dy}  {x1 + dx} {y0 + dy}  '
                                                       f'{x1 + dx} {y1 + dy}  {x0 + dx} {y1 + dy}))')
        image = "    (image R " + " ".join(poly(l, *w) for w in walls for l in ("F.Cu", "B.Cu")) + ")\n"
        board = dsn([("P", "A1", 2000, 5000, "front", 0), ("P", "B1", 18000, 5000, "front", 0),
                     ("R", "U1", 10000, 5000, "front", 0)]).replace("    (padstack TH", image + "    (padstack TH")
        end = "    (rule (width 200) (clearance 200))\n  )\n"
        both = board.replace(end, end[:-4] + "".join("    " + poly(l, *w, 10000, 5000) + "\n" for w in walls
                                                        for l in ("F.Cu", "B.Cu")) + "  )\n", 1)
        self.assertNotEqual(both, board)
        r = run(ROUTER, both)
        self.assertIn("0 unrouted", r["route"].stderr + r["route"].stdout)
        self.assertEqual(violations(r["eval"]), 0, r["eval"])
        # the image's alone (no board keepout): taken as a hole, it keeps the class clearance and the corridor is shut
        r = run(ROUTER, board)
        self.assertNotIn(" 0 unrouted", r["route"].stderr + r["route"].stdout)

    @unittest.skipUnless(os.path.exists(OLD), "no pre-fix build (PCBROUTE_OLD)")
    def test_old_build_crosses_the_hole_and_eval_sees_it(self):
        board = dsn([("P", "A1", 2000, 5000, "front", 0), ("P", "B1", 18000, 5000, "front", 0),
                     ("M", "H1", 10000, 5000, "front", 0)])
        r = run(OLD, board)
        self.assertGreater(violations(r["eval"]), 0, r["eval"])


if __name__ == "__main__":
    unittest.main()
