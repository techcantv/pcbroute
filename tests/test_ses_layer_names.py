"""Layer names with spaces or parentheses ("In1.Cu (GND)", legal in KiCad) must come back quoted in the SES: unquoted,
the rest of the name reads as coordinates (2026-12-22).

    python3 tests/test_ses_layer_names.py [path/to/pcbroute]
"""
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "build/pcbroute")
DSN = """(pcb t.dsn
  (parser (string_quote ") (space_in_quoted_tokens on))
  (resolution um 10) (unit um)
  (structure
    (layer "Top (Sig)" (type signal)) (layer Bottom (type signal))
    (boundary (path pcb 0 0 0 20000 0 20000 -10000 0 -10000 0 0))
    (via "Via[0-1]_600:300_um")
    (rule (width 200) (clearance 200)))
  (placement (component R (place R1 5000 -5000 front 0) (place R2 15000 -5000 front 0)))
  (library
    (image R (pin P 1 0 0))
    (padstack P (shape (circle "Top (Sig)" 1000)) (attach off))
    (padstack "Via[0-1]_600:300_um" (shape (circle "Top (Sig)" 600)) (shape (circle Bottom 600)) (attach off)))
  (network (net A (pins R1-1 R2-1)) (class d A (rule (width 200) (clearance 200))))
  (wiring))
"""
with tempfile.TemporaryDirectory() as td:
    open(td + "/t.dsn", "w").write(DSN)
    subprocess.run([BIN, "-de", td + "/t.dsn", "-do", td + "/t.ses", "-mt", "1"], check=True, capture_output=True)
    ses = open(td + "/t.ses").read()
    assert '(path "Top (Sig)" ' in ses and "(path Top" not in ses, ses
    assert '(circle "Top (Sig)" ' in ses and "(circle Bottom " in ses, ses
    e = subprocess.run([BIN, "-de", td + "/t.dsn", "--eval", td + "/t.ses"], capture_output=True, text=True)
    assert re.search(r"1 connections, 0 open, 0 violations", e.stdout + e.stderr), e.stdout + e.stderr
print("ok")
