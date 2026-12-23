#!/usr/bin/env python3
"""The panel is up to date, and each of its PVs is a record of the databases"""
import re
import sys
from pathlib import Path

top = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(top / "opi"))
import make_bob  # noqa: E402

records = {f: set(re.findall(r'record\(\w+, "\$\(P\)\$\(R\)(\w+)"', (top / "bcmSup" / f).read_text()))
           for f in ("bcm.template", "bcmMonitor.template")}
text = make_bob.screen()
bad = []
for name in set(re.findall(r"<(?:pv_name|y_pv)>([^<]+)<", text)):
    m = re.fullmatch(r"\$\(P\):\$\(R\)(\w*):(\w+)(\[\d\])?", name)
    if not m or m[1] not in [""] + make_bob.MONITORS or \
            m[2] not in records["bcmMonitor.template" if m[1] else "bcm.template"]:
        bad.append(name)
assert not bad, bad
assert (top / "opi" / "bcm.bob").read_text() == text, "run opi/make_bob.py"
print("panel ok")
