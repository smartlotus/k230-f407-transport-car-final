#!/usr/bin/env python3
"""Print {spec: trace_sha256} for the six nominal scenarios at level 0.
Run with cwd = repo root and PYTHONPATH=<root>:<root>/k230."""
import json
import sys

from host.sim.kin.scenario import run_scenario, DEFAULT

SPECS = [
    ("z1-g0", {"zone": 1, "grids": []}),
    ("z1-g3", {"zone": 1, "grids": [3]}),
    ("z1-g37", {"zone": 1, "grids": [3, 7]}),
    ("z2-g0", {"zone": 2, "grids": []}),
    ("z2-g3", {"zone": 2, "grids": [3]}),
    ("z2-g37", {"zone": 2, "grids": [3, 7]}),
]

out = {}
for name, spec in SPECS:
    full = dict(DEFAULT)
    full.update(spec)
    full["configure"] = {"telemetry_level": 0}
    r = run_scenario(full)
    out[name] = {"trace_sha256": r["trace_sha256"], "outcome": r["outcome"],
                 "cycles": r.get("cycles")}
    print(name, r["outcome"], r["trace_sha256"][:16], flush=True)
print(json.dumps(out))
