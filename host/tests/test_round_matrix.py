"""round_matrix: summary rows match the lead's matrix-lead.json format."""
import json
import tempfile
import unittest
from pathlib import Path

from host.sim.blender import round_matrix

DATA = Path(__file__).resolve().parent / "data"
LEAD = Path("evidence/m5/blender-robustness-data/matrix-lead.json")


def lead_row(zone, task, seed):
    rows = json.loads(LEAD.read_text())
    return [r for r in rows if r["zone"] == zone and r["task"] == task and r["render_seed"] == seed][0]


class RoundMatrixTests(unittest.TestCase):
    def test_summary_matches_lead_row_pass(self):
        result = json.loads((DATA / "round-matrix-m-z2-t2-s0.json").read_text())
        row = round_matrix.summarize(result, seed=0)
        self.assertEqual(row, lead_row(2, "521+231+125+312", 0))

    def test_summary_matches_lead_row_failure(self):
        result = json.loads((DATA / "round-matrix-m-z2-t1-s0.json").read_text())
        row = round_matrix.summarize(result, seed=0)
        lead = lead_row(2, "152+312+215+123", 0)
        self.assertEqual(row["passed"], lead["passed"])
        self.assertEqual(row["state"], lead["state"])
        self.assertEqual(row["failure"], lead["failure"])
        self.assertEqual(row["acquisition_heights_mm"], lead["acquisition_heights_mm"])
        self.assertEqual(row["telemetry_sha256"], lead["telemetry_sha256"])

    def test_expand_and_skip_existing(self):
        with tempfile.TemporaryDirectory() as tmp:
            specs = round_matrix.expand([2], ["152+312+215+123"], [0, 1], tmp)
            self.assertEqual(len(specs), 2)
            self.assertEqual(specs[0]["seed"], 0)
            # Pre-seed the seed-0 combination; a fake runner handles the rest.
            done = Path(tmp) / round_matrix.run_dir_name(2, "152+312+215+123", 0)
            done.mkdir(parents=True)
            existing = json.loads((DATA / "round-matrix-m-z2-t2-s0.json").read_text())
            (done / "result.json").write_text(json.dumps(existing))
            ran = []

            def runner(spec):
                ran.append(spec["seed"])
                out = Path(spec["out"])
                out.mkdir(parents=True)
                result = dict(existing, passed=False,
                              status=dict(existing["status"], state="FAULT",
                                          mission_fault="TIMEOUT", stage=6))
                (out / "result.json").write_text(json.dumps(result))

            rows = round_matrix.run_matrix(specs, runner, jobs=1)
            self.assertEqual(ran, [1])
            self.assertEqual(len(rows), 2)
            self.assertTrue(rows[0]["passed"])
            self.assertEqual(rows[0]["render_seed"], 0)
            self.assertEqual(rows[1]["failure"], "mission fault TIMEOUT at stage 6")

    def test_classify_variants(self):
        base = {"passed": False, "status": {"state": "DONE", "picks": 12, "places": 12,
                                          "elapsed_ms": 180000, "mission_fault": None}}
        self.assertEqual(round_matrix.classify_failure(dict(base, passed=True)), None)
        self.assertEqual(round_matrix.classify_failure(base),
                         "all 12 picks and places done but the round ran past 180 s")
        self.assertEqual(round_matrix.classify_failure(
            dict(base, status=dict(base["status"], mission_fault="INTERLOCK", stage=3))),
            "mission fault INTERLOCK at stage 3")
        self.assertEqual(round_matrix.classify_failure(
            dict(base, fixture_error="Carrier load 5 missed bay 2: clearance=1.0, error=4.5")),
            "carrier bay offset over 4 mm: Carrier load 5 missed bay 2: clearance=1.0, error=4.5")

    def test_missing_result_marks_no_result(self):
        with tempfile.TemporaryDirectory() as tmp:
            specs = round_matrix.expand([1], ["152+312+215+123"], [0], tmp)
            rows = round_matrix.run_matrix(specs, lambda spec: None, jobs=1)
            self.assertEqual(rows[0]["state"], "NO-RESULT")
            self.assertFalse(rows[0]["passed"])


if __name__ == "__main__":
    unittest.main()
