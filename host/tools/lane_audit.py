"""Measure lane and turn clearance on the official field mask (M1-9).

    python -B -m host.tools.lane_audit          print both tables
    python -B -m host.tools.lane_audit --check  also compare with config, exit 1 on >0.5 mm

Edges: the body (chassis envelope, no arm) is swept along every path edge every
1 mm at yaw 0 and 90 deg; the minimum distance to the nearest forbidden
rectangle is the edge's one-sided clearance. Nodes: the body rotates in place
every 1 deg; the minimum is the node's turn clearance. Blue start zones are
allowed ground (START is in the mask's ALLOWED set), never forbidden.
"""
import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from host.sim.kin.judge import Judge
from host.sim.kin.mask import FieldMask
from host.tools.gen_config import load as load_config

TOLERANCE_MM = 0.5


def _leaf(config, *path):
    node = config
    for key in path:
        node = node[key]
    return node["value"]


def _judge(config):
    mask = FieldMask.load()
    hw = float(_leaf(config, "vehicle", "chassis", "envelope_width_mm")) / 2.0
    hl = float(_leaf(config, "vehicle", "chassis", "length_mm")) / 2.0
    return Judge(mask, hw, hl, 1)


def _node_positions(config):
    """Audit position per node: node 0 uses zone1_exit, node 2 zone2_exit."""
    nodes = [tuple(p) for p in _leaf(config, "field", "nodes_mm")]
    z1 = _leaf(config, "field", "start_zones", "zone1_exit")
    z2 = _leaf(config, "field", "start_zones", "zone2_exit")
    pos = [tuple(float(v) for v in p) for p in nodes]
    pos[0] = (float(z1[0]), float(z1[1]))
    pos[2] = (float(z2[0]), float(z2[1]))
    return pos


def _edge_endpoints(config):
    """Path edges as position pairs; a node-0 endpoint becomes zone1_exit."""
    pos = _node_positions(config)
    edges = []
    for a, b in _leaf(config, "field", "path_edges"):
        edges.append((pos[int(a)], pos[int(b)]))
    return edges


def measure_edges(judge, edges):
    """One-sided clearance per edge: body swept every 1 mm at yaw 0 and 90."""
    out = []
    for a, b in edges:
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(1, int(math.ceil(length)))
        best = None
        for i in range(steps + 1):
            t = i / steps
            x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
            for yaw in (0.0, 90.0):
                clr = judge.clearance(x, y, yaw)[0]
                if best is None or clr < best:
                    best = clr
        out.append(best)
    return out


def measure_turns(judge, positions):
    """Minimum clearance per node rotating in place every 1 deg."""
    out = []
    for x, y in positions:
        best = None
        for yaw in range(360):
            clr = judge.clearance(x, y, float(yaw))[0]
            if best is None or clr < best:
                best = clr
        out.append(best)
    return out


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--check", action="store_true",
                     help="compare with config lane_clearance_mm / turn_clearance_mm")
    args = cli.parse_args(argv)
    config = load_config()
    judge = _judge(config)
    edges = _edge_endpoints(config)
    positions = _node_positions(config)
    edge_clear = measure_edges(judge, edges)
    turn_clear = measure_turns(judge, positions)

    print("edge  a->b (mm)                clearance_mm")
    for i, ((a, b), clr) in enumerate(zip(edges, edge_clear), 1):
        print("%-3d  (%7.1f,%7.1f)->(%7.1f,%7.1f)  %9.3f"
              % (i, a[0], a[1], b[0], b[1], clr))
    print("node  pos (mm)                 turn_clearance_mm")
    for i, ((x, y), clr) in enumerate(zip(positions, turn_clear)):
        print("%-3d  (%7.1f,%7.1f)          %9.3f" % (i, x, y, clr))

    if not args.check:
        return 0
    want_edges = [float(v) for v in _leaf(config, "field", "lane_clearance_mm")]
    want_turns = [float(v) for v in _leaf(config, "field", "turn_clearance_mm")]
    bad = []
    if len(want_edges) != len(edge_clear):
        bad.append("lane_clearance_mm has %d entries, %d edges"
                   % (len(want_edges), len(edge_clear)))
    for i, (got, want) in enumerate(zip(edge_clear, want_edges)):
        if abs(got - want) > TOLERANCE_MM:
            bad.append("edge %d: measured %.3f vs config %.3f"
                       % (i + 1, got, want))
    if len(want_turns) != len(turn_clear):
        bad.append("turn_clearance_mm has %d entries, %d nodes"
                   % (len(want_turns), len(turn_clear)))
    for i, (got, want) in enumerate(zip(turn_clear, want_turns)):
        if abs(got - want) > TOLERANCE_MM:
            bad.append("node %d: measured %.3f vs config %.3f"
                       % (i, got, want))
    if bad:
        for line in bad:
            print("MISMATCH " + line, file=sys.stderr)
        return 1
    print("lane_audit --check: all clearances within %.1f mm" % TOLERANCE_MM)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
