import unittest
import csv
import tempfile
import copy
import hashlib
import json
from pathlib import Path
from unittest.mock import patch
from source_clock import interpolate, apply_source_clock
from build_runtime_tdfg_dashboard import DEFAULT_SOURCE_SYNC_EVIDENCE, main, build_dashboard, pack_payload, unpack_payload


class SourceClockTest(unittest.TestCase):
    def test_cli_uses_standing_sync_confirmation_for_source_generation(self):
        with patch("sys.argv", ["build_runtime_tdfg_dashboard.py", "--analysis-dir", "unused", "--output-dir", "unused", "--data-only", "--source-is-generation-time"]), \
                patch("build_runtime_tdfg_dashboard.build_dashboard", return_value={"summary": {}}) as build:
            main()
        self.assertEqual(build.call_args.args[3], DEFAULT_SOURCE_SYNC_EVIDENCE)
        self.assertTrue(build.call_args.args[4])

    def test_derived_clocks_require_current_passed_independent_validation(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            payload, _ = self.source_fixture(root)
            path = root / "clock_snapshots.csv"
            lines = path.read_text().splitlines()
            lines[0] += ",source_kind"
            for i in range(1, len(lines)):
                lines[i] += ",inferred_from_trace_anchor"
            path.write_text("\n".join(lines) + "\n")
            with self.assertRaisesRegex(ValueError, "independent preparation validation"):
                apply_source_clock(payload, root, root, "current-run sync")
            report = {"run_id": "test", "status": "failed", "snapshots_sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
            audit = root / "clock_preparation_validation.json"
            audit.write_text(json.dumps(report))
            with self.assertRaisesRegex(ValueError, "preparation failed"):
                apply_source_clock(payload, root, root, "current-run sync")
            report["status"] = "passed"
            audit.write_text(json.dumps(report))
            result = apply_source_clock(payload, root, root, "current-run sync")
            self.assertEqual(result["observation_basis"], "inferred_from_trace_anchor")
            self.assertTrue(result["host_mapping_pass"])
            path.write_text(path.read_text() + "\n")
            with self.assertRaisesRegex(ValueError, "stale"):
                apply_source_clock(payload, root, root, "current-run sync")

    def test_large_epoch_integer_precision_and_drift(self):
        epoch = 1792477257075706644
        pairs = [(epoch, 1000), (epoch+1000000, 1001100)]
        self.assertEqual(interpolate(epoch, pairs), 1000)
        self.assertEqual(interpolate(epoch+500000, pairs), 501050)
        self.assertEqual(interpolate(epoch+1000000, pairs), 1001100)

    def test_no_extrapolation(self):
        self.assertIsNone(interpolate(9, [(10, 100), (20, 110)]))
        self.assertIsNone(interpolate(21, [(10, 100), (20, 110)]))
        self.assertIsNone(interpolate(10, [(10, 100)]))

    def test_provisional_mapping_preserves_physical_unknown(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent, prefix="tdfg-clock-") as tmp:
            root = Path(tmp)
            epoch = 1792477257075706644
            with (root/"clock_snapshots.csv").open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["run_id", "realtime_ns", "raw_ns"])
                w.writerows(["test", epoch+i*1000000, 1000+i*1000000] for i in range(25))
            frame = {"source_index": 1, "source_timestamp_ns": str(epoch+500000), "ingress_ns": "1001000",
                     "first_control_ns": "2001000", "physical_e2e_ms": None,
                     "nodes": [{"kind": "source", "start_ns": None}]}
            payload = {"run": {"run_id": "test"}, "frames": [frame]}
            report = apply_source_clock(payload, root, root, "user confirms sync")
            self.assertTrue(report["host_mapping_pass"])
            self.assertEqual(report["source_alignment_status"], "provisional")
            self.assertEqual(frame["nodes"][0]["start_ns"], "501000")
            self.assertEqual(frame["nodes"][0]["start_ms"], -.5)
            self.assertEqual(frame["source_header_to_control_ms"], 1.5)
            self.assertIsNone(frame["physical_e2e_ms"])
            self.assertIsNone(report["cross_host_error_bound_ns"])

    def source_fixture(self, root, *, ingress=True, covered=True):
        epoch, raw = 1792477257075706644, 1032216000000123
        with (root/"clock_snapshots.csv").open("w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["run_id", "realtime_ns", "raw_ns"])
            writer.writerows(["test", epoch+i*1000000, raw+i*1000000] for i in range(25))
        origin = raw+500001
        frame = {"id": "frame-1", "source_index": 1, "source_timestamp_ns": str(epoch+500001 if covered else epoch-1),
                 "ingress_ns": str(raw+1000000) if ingress else None, "first_control_ns": str(raw+4000001),
                 "physical_e2e_ms": None, "ingress_to_control_ms": 3.000001 if ingress else None,
                 "nodes": [{"id": "source", "module": "sensor", "kind": "source", "start_ns": None, "end_ns": None},
                           {"id": "prediction", "module": "prediction", "kind": "module", "parent_id": None,
                            "start_ns": str(raw+2000000), "end_ns": str(raw+4000001),
                            "publish_ns": str(raw+3500000), "callback_start_ns": str(raw+2000001), "callback_end_ns": str(raw+4000001),
                            "release_ns": str(raw+1500000), "deadline_ns": str(raw+3000000), "deadline_completion_ns": str(raw+4000001),
                            "start_ms": 1.0, "end_ms": 3.000001, "publish_ms": 2.5, "callback_end_ms": 3.000001,
                            "deadline_ms": 2.0, "deadline_completion_ms": 3.000001,
                            "duration_ms": 2.000001, "signed_slack_ms": -1.000001, "response_ms": 2.500001,
                            "deadline_miss": True},
                           {"id": "control", "module": "control", "kind": "control", "parent_id": None,
                            "start_ns": str(raw+4000001), "end_ns": str(raw+4100001), "start_ms": 3.000001, "end_ms": 3.100001}],
                 "edges": [],
                 "control_uses": [{"id": "control", "planning_node_id": "prediction", "start_ns": str(raw+4000001),
                                   "end_ns": str(raw+4100001), "start_ms": 3.000001, "end_ms": 3.100001}],
                 "planning_outputs": []}
        return {"schema_version": "runtime-tdfg-dashboard-v1", "run": {"run_id": "test"}, "frames": [frame]}, origin

    def test_source_origin_rebases_endpoints_not_durations_or_deadlines(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent, prefix="tdfg-clock-") as tmp:
            root = Path(tmp)
            payload, origin = self.source_fixture(root)
            frame = payload["frames"][0]
            before = copy.deepcopy(frame)
            report = apply_source_clock(payload, root, root, "user confirms sync", source_is_generation_time=True)
            node = frame["nodes"][1]
            self.assertEqual(frame["timeline_origin_ns"], str(origin))
            self.assertEqual(frame["nodes"][0]["start_ms"], 0)
            self.assertEqual(frame["generation_time_basis"], "user_defined_source_header")
            self.assertEqual(frame["physical_e2e_ms"], 3.5)
            self.assertEqual(frame["ingress_ns"], before["ingress_ns"])
            self.assertEqual(frame["ingress_to_control_ms"], before["ingress_to_control_ms"])
            for relative, absolute in (("start_ms", "start_ns"), ("end_ms", "end_ns"), ("publish_ms", "publish_ns"),
                                       ("callback_start_ms", "callback_start_ns"), ("callback_end_ms", "callback_end_ns"),
                                       ("release_ms", "release_ns"), ("deadline_ms", "deadline_ns"), ("deadline_completion_ms", "deadline_completion_ns")):
                self.assertEqual(node[absolute], before["nodes"][1][absolute])
                self.assertEqual(node[relative], (int(node[absolute])-origin)/1e6)
            for field in ("duration_ms", "signed_slack_ms", "response_ms", "deadline_miss"):
                self.assertEqual(node[field], before["nodes"][1][field])
            self.assertEqual(frame["control_uses"][0]["start_ms"], 3.5)
            self.assertEqual(frame["control_uses"][0]["end_ms"], 3.6)
            self.assertFalse(report["physical_generation_semantics_verified"])
            self.assertIsNone(report["cross_host_error_bound_ns"])
            packed = pack_payload(payload)
            self.assertEqual(packed["metadata"]["codec"]["node_derived_fields"]["start_ms"], ["start_ns", "$timeline_origin_ns"])
            self.assertEqual(unpack_payload(packed), payload)

    def test_source_origin_without_ingress_still_computes_response(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent, prefix="tdfg-clock-") as tmp:
            root = Path(tmp)
            payload, origin = self.source_fixture(root, ingress=False)
            frame = payload["frames"][0]
            apply_source_clock(payload, root, root, "user confirms sync", source_is_generation_time=True)
            self.assertEqual(frame["timeline_origin_ns"], str(origin))
            self.assertEqual(frame["nodes"][0]["start_ms"], 0)
            self.assertEqual(frame["physical_e2e_ms"], 3.5)
            self.assertIsNone(frame["source_header_to_ingress_ms"])
            self.assertEqual(unpack_payload(pack_payload(payload)), payload)

    def test_unmapped_source_has_no_ingress_fallback(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent, prefix="tdfg-clock-") as tmp:
            root = Path(tmp)
            payload, _ = self.source_fixture(root, covered=False)
            frame = payload["frames"][0]
            apply_source_clock(payload, root, root, "user confirms sync", source_is_generation_time=True)
            self.assertIsNone(frame["timeline_origin_ns"])
            self.assertIsNone(frame["physical_e2e_ms"])
            self.assertTrue(all(n["start_ms"] is None for n in frame["nodes"]))
            self.assertIsNone(frame["control_uses"][0]["start_ms"])
            self.assertEqual(unpack_payload(pack_payload(payload)), payload)

    def test_generation_time_requires_sync_evidence(self):
        with self.assertRaisesRegex(ValueError, "requires source_sync_evidence"):
            apply_source_clock({}, ".", ".", None, source_is_generation_time=True)
        with self.assertRaisesRegex(ValueError, "requires source_sync_evidence"):
            build_dashboard(".", ".", source_is_generation_time=True)
