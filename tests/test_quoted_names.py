"""Names KiCad has to quote in a DSN: pin references with a quoted pad name (A1-"J3-14") or a quoted component
reference ("J1 Fencers"-6) belong to their net, and layer names with spaces or parentheses ("Top Layer",
"Inner1 (GND)") come back quoted in the SES. A bare net name may contain a quote (key_", written unquoted by KiCad). Before the fix the pins were dropped (the net routed without them while
reporting 0 unrouted) and KiCad rejected the SES.

usage: python3 -I tests/test_quoted_names.py   (PCBROUTE=path/to/pcbroute, default build/pcbroute)
"""
import json
import os
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROUTER = os.environ.get("PCBROUTE", os.path.join(HERE, "..", "build", "pcbroute"))

DSN = """(pcb test.dsn
  (parser (string_quote ") (space_in_quoted_tokens on))
  (resolution um 10)
  (unit um)
  (structure
    (layer "Top Layer" (type signal))
    (layer "Inner1 (GND)" (type signal))
    (layer "Bottom Layer" (type signal))
    (boundary (path pcb 0  0 0  20000 0  20000 10000  0 10000  0 0))
    (via V)
    (rule (width 200) (clearance 200))
  )
  (placement
    (component MOD (place A1 3000 5000 front 0))
    (component P (place "J1 Fencers" 17000 2000 front 0) (place R7 17000 8000 front 0))
  )
  (library
    (image MOD (pin TH "J3-14" 0 0) (pin TH "J3-15" 0 -2000))
    (image P (pin TH 6 0 0) (pin TH 2 1500 0))
    (padstack TH (shape (circle "Top Layer" 800)) (shape (circle "Inner1 (GND)" 800))
      (shape (circle "Bottom Layer" 800)) (attach off))
    (padstack V (shape (circle "Top Layer" 600)) (shape (circle "Inner1 (GND)" 600))
      (shape (circle "Bottom Layer" 600)) (attach off))
  )
  (network
    (net N1 (pins A1-"J3-14" "J1 Fencers"-6))
    (net key_" (pins A1-"J3-15" R7-2))
    (class default N1 key_" (circuit (use_via V)) (rule (width 200) (clearance 200)))
  )
)
"""


class QuotedNames(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.TemporaryDirectory()
        self.dsn = os.path.join(self.d.name, "test.dsn")
        with open(self.dsn, "w") as f:
            f.write(DSN)

    def tearDown(self):
        self.d.cleanup()

    def test_quoted_pins_join_their_nets(self):
        j = os.path.join(self.d.name, "dump.json")
        subprocess.run([ROUTER, "-de", self.dsn, "--dump-board", j], check=True, capture_output=True)
        dump = json.load(open(j))
        names = [n["name"] for n in dump["nets"]]
        pads = {}
        for it in dump["items"]:
            if it["k"] == "pad" and it["net"] >= 0:
                pads.setdefault(names[it["net"]], set()).add(it["group"])
        self.assertEqual(len(pads.get("N1", ())), 2, pads)
        self.assertEqual(len(pads.get('key_"', ())), 2, pads)  # a bare net name with a quote in it stays bare

    def test_ses_quotes_layer_names(self):
        ses = os.path.join(self.d.name, "test.ses")
        r = subprocess.run([ROUTER, "-de", self.dsn, "-do", ses, "-mt", "1"], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("2 connections, 0 unrouted", r.stderr + r.stdout)
        text = open(ses).read()
        self.assertIn('"Top Layer"', text)
        self.assertIn('"Inner1 (GND)"', text)
        self.assertNotIn("(path Top Layer", text)
        ev = subprocess.run([ROUTER, "-de", self.dsn, "--eval", ses], capture_output=True, text=True)
        self.assertIn("0 violations", ev.stdout + ev.stderr)


if __name__ == "__main__":
    unittest.main()
