"""IMPORT_MANIFEST.json covers the frozen legacy tree and the 2026-11-21 archive import."""
import hashlib
import json
import unittest

from tools import import_legacy

ROOT = import_legacy.ROOT


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class ArchiveImportTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = import_legacy.verify()
        cls.manifest = json.loads(import_legacy.MANIFEST.read_text(encoding="utf-8"))

    def test_verify_has_no_errors(self):
        self.assertEqual(self.report["errors"], [])

    def test_required_model_and_rule_hashes(self):
        expected = {
            "k230/models/topface/topface.kmodel":
                "f9bb4021ec0ca812e2dca333953ba72ca775b1c8a18fccf0f9ac0ec87f241f88",
            "assets/models/field_heatmap.onnx":
                "adc397fb5e96472a6750c9dbf2928c0a455bcb4d27a01559383d9794ae7a73c2",
            "assets/rules/2027-attachment-2-2-scoring-and-rules.pdf":
                "5da7fe1dbc1442b3dee738e36c979bdde4f2eae59c49677b70d4de69d26f86c7",
            "assets/rules/2027-competition-briefing-slides.pdf":
                "8037efb99dba5185f11b9b0cba30f71025b77fba2d3a7f875d6e0fa9aeccd498",
        }
        for name, digest in expected.items():
            self.assertEqual(sha256(ROOT / name), digest, name)

    def test_model_metadata_matches_the_files(self):
        identity = json.loads((ROOT / "k230/models/topface/identity.json").read_text(encoding="utf-8"))
        self.assertEqual(identity["kmodel_sha256"], sha256(ROOT / "k230/models/topface/topface.kmodel"))
        exported = json.loads(
            (ROOT / "research/field_keypoints/evidence/onnx-export.json").read_text(encoding="utf-8"))
        self.assertEqual(exported["sha256"], sha256(ROOT / "assets/models/field_heatmap.onnx"))

    def test_missing_inputs_statuses(self):
        status = {m["name"]: m["status"] for m in self.manifest["missing_inputs"]}
        self.assertEqual(status["TopFace board model directory (topface.kmodel, identity.json, "
                                  "output_contract.json)"], "IMPORTED")
        self.assertEqual(status["R37 float ONNX field_heatmap.onnx"], "IMPORTED")
        # M3-1: the v6 client headers were imported and renamed; the capture is
        # the remaining missing input.
        self.assertEqual(status["Radar v6 client headers radar_v6.h, radar_startup.h, "
                                  "path_plan.h"], "IMPORTED")
        self.assertEqual(status["Bidirectional radar UART capture and installed "
                                  "firmware identification"], "MISSING")

    def test_not_imported_has_no_unexpected_differences(self):
        reasons = [entry["reason"] for entry in self.manifest["archive"]["not_imported"]]
        self.assertFalse([reason for reason in reasons if reason.startswith("differs")])


if __name__ == "__main__":
    unittest.main()
