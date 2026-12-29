"""pcbroute-hard (tools/pcbroute_hard.py and hard/hard.cpp): the DSN's class rules, and small boards routed for real:
layers a class may not use stay free of its tracks, each class keeps its own via, a net with a plane goes down to it.

usage: python3 -I tests/test_hard.py   (after make; PCBROUTE=path/to/pcbroute, default build/pcbroute)"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

HOME = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HOME, "tools"))
import pcbroute_hard as rh  # noqa: E402

ROUTER = os.environ.get("PCBROUTE", os.path.join(HOME, "build", "pcbroute"))


def dsn(use_layer="", plane=False):
    """40 x 20 mm, four layers: SIG joins two pads with a wall of other copper on F.Cu between them; PWR a class with a
    bigger via; GND four pads, over a plane on In1 when asked."""
    lay = "".join(f"(layer {n} (type signal) (property (index {k})))" for k, n in enumerate(("F.Cu", "In1.Cu", "In2.Cu", "B.Cu")))
    comp = lambda n, x, y: f'(component "{n}" (place {n} {x} {y} front 0))'  # noqa: E731
    pads = {"A1": (5000, -10000), "A2": (35000, -10000), "P1": (5000, -14000), "P2": (35000, -14000), "W": (20000, -10000),
            "G1": (3000, -3000), "G2": (37000, -3000), "G3": (3000, -17000), "G4": (37000, -17000)}
    image = lambda n: f'(image "{n}" (pin {"wall" if n == "W" else "pad"} 1 0 0))'  # noqa: E731
    via = lambda n, d: f'(padstack "{n}" ' + "".join(f"(shape (circle {x} {d}))" for x in ("F.Cu", "In1.Cu", "In2.Cu", "B.Cu")) + "(attach off))"  # noqa: E731
    pl = "(plane GND (polygon In1.Cu 0 500 -500 39500 -500 39500 -19500 500 -19500 500 -500))" if plane else ""
    return f"""(pcb t (parser (string_quote ") (space_in_quoted_tokens on)) (resolution um 10) (unit um)
 (structure {lay} (boundary (path pcb 0 0 0 40000 0 40000 -20000 0 -20000 0 0)) {pl}
  (via "Via[0-3]_600:300_um" "Via[0-3]_900:400_um") (rule (width 200) (clearance 200)) (pcbroute_rules (edge_clearance 300)))
 (placement {"".join(comp(n, *p) for n, p in pads.items())})
 (library {"".join(image(n) for n in pads)} (padstack pad (shape (rect F.Cu -400 -400 400 400)) (attach off))
  (padstack wall (shape (rect F.Cu -300 -9500 300 9500)) (attach off)) {via("Via[0-3]_600:300_um", 600)} {via("Via[0-3]_900:400_um", 900)})
 (network (net SIG (pins A1-1 A2-1)) (net PWR (pins P1-1 P2-1)) (net WALL (pins W-1)) (net GND (pins G1-1 G2-1 G3-1 G4-1))
  (class Default SIG WALL GND (circuit {use_layer} (use_via "Via[0-3]_600:300_um")) (rule (width 200) (clearance 200)))
  (class Power PWR (circuit (use_via "Via[0-3]_900:400_um")) (rule (width 400) (clearance 200))))
 (wiring))"""


class Rules(unittest.TestCase):
    def test_classes(self):
        lay = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
        res, edge, cls = rh.dsn_rules(dsn("(use_layer F.Cu B.Cu)"), lay, 3)
        self.assertEqual((res, edge), (10.0, 300.0))
        self.assertEqual(cls[1], (("Via[0-3]_600:300_um", 600.0, 300.0), 0b1001))
        self.assertEqual(cls[2], (("Via[0-3]_900:400_um", 900.0, 400.0), 0b1111))
        with self.assertRaises(SystemExit):          # another number of classes than pcbroute read
            rh.dsn_rules(dsn(), lay, 2)

    def test_no_usable_via(self):
        with self.assertRaises(SystemExit):
            rh.dsn_rules(dsn().replace("_600:300_um", "_-0.001:-0.001_um").replace("_900:400_um", "_-0.001:-0.001_um"),
                         ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"], 3)


class Routes(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not os.path.isfile(ROUTER) or not shutil.which("g++"):
            raise unittest.SkipTest("needs pcbroute and g++")
        cls.dir = tempfile.mkdtemp()
        exe = os.path.join(cls.dir, "pcbroute-hard")
        subprocess.run(["g++", "-O1", "-ffp-contract=off", "-std=c++20", "-pthread", os.path.join(HOME, "hard", "hard.cpp"),
                        "-o", exe], check=True, capture_output=True)
        cls.env = dict(os.environ, PCBROUTE=ROUTER, PCBROUTE_HARD=exe)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.dir)

    def route(self, text, *args):
        d, s = os.path.join(self.dir, "b.dsn"), os.path.join(self.dir, "b.ses")
        with open(d, "w") as f:
            f.write(text)
        p = subprocess.run([sys.executable, "-I", os.path.join(HOME, "tools", "pcbroute_hard.py"), "-de", d, "-do", s, *args], capture_output=True, text=True,
                           env=self.env)
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        with open(s) as f:
            t = f.read()
        out = {}
        for b in re.split(r"\(net ", t)[1:]:
            out[b.split()[0].strip('"')] = (set(re.findall(r"\(path (\S+)", b)), re.findall(r'\(via "([^"]+)"', b))
        return out, p.stdout

    def test_layers_and_vias(self):
        n, _ = self.route(dsn("(use_layer F.Cu B.Cu)"))
        self.assertTrue(n["SIG"][0] <= {"F.Cu", "B.Cu"}, n["SIG"])          # under the wall, never on an inner layer
        self.assertIn("B.Cu", n["SIG"][0])
        self.assertEqual(set(n["SIG"][1]), {"Via[0-3]_600:300_um"})
        self.assertEqual(set(n["PWR"][1]), {"Via[0-3]_900:400_um"})

    def test_plane_reached_by_vias(self):
        for mode in ("reserve", "refill"):
            n, _ = self.route(dsn("(use_layer F.Cu In2.Cu B.Cu)", plane=True), "--plane-mode", mode)
            self.assertEqual(len(n["GND"][1]), 4, (mode, n["GND"]))          # each pad its own via, no tracks across the board
            self.assertNotIn("In1.Cu", n["SIG"][0], mode)

    def test_pcbroute_steps_in(self):
        """An attempt that leaves connections open: pcbroute's result is taken when it has none."""
        d = os.path.join(self.dir, "c.dsn")
        with open(d, "w") as f:
            f.write(dsn())
        with tempfile.TemporaryDirectory() as work, mock.patch.dict(os.environ, self.env):
            r = rh.Run(d, extra=["-it", "40", "--patience", "8"], work=work)
            with mock.patch.object(r, "attempt", return_value=({"open": 1, "vias": 0}, "bad")) as a:
                x, text = r.route()
            self.assertEqual((x["open"], a.call_count), (0, 1))
            self.assertIn("(network_out", text)

    def test_keepouts(self):
        """A wall of keep-outs with a gap of 0.45 mm, for 0.2 mm track and 0.2 mm clearance: rule areas let the track through,
        anything else (a hole) keeps the clearance and closes the gap."""
        wall = "".join(f'(keepout "" (polygon signal 0 25000 {a} 26000 {a} 26000 {b} 25000 {b} 25000 {a}))' for a, b in ((-300, -9775), (-10225, -19700)))
        d = os.path.join(self.dir, "k.dsn")
        with open(d, "w") as f:
            f.write(dsn().replace("(boundary", wall + " (boundary"))
        um = dict(edges=[], art=[], areas=[], pads=[], min_clearance=0, edge_clearance=300, min_width=0, hole_clearance=250, hole_to_hole=250)
        boxes = [[25000, -9775, 26000, -300], [25000, -19700, 26000, -10225]]
        with mock.patch.dict(os.environ, self.env):
            for areas, through in ((boxes, True), ([], False), (None, False)):          # None: rules of an older version
                with tempfile.TemporaryDirectory() as work:
                    r = rh.Run(d, um if areas is None else dict(um, keepouts=areas), extra=["-it", "40", "--patience", "8"], work=work)
                    self.assertEqual(r.search((50.0, (0.0, 0.0)), "wall")["walled_links"] == 0, through, areas)
            with tempfile.TemporaryDirectory() as work:          # one of the two a rule area: 2, the other as before: 1
                r = rh.Run(d, dict(um, keepouts=boxes[:1]), work=work)
                self.assertEqual(sorted(re.findall(r"(?m)^-1 (\d) (\d) 0\.0 1 4 25000", r.body)), [("1", "1"), ("2", "2")])


if __name__ == "__main__":
    unittest.main()
