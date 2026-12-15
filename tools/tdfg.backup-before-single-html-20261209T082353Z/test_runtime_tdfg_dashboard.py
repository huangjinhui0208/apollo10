"""Semantic checks for message lineage, endpoint clocks, and node deadlines.

Run with ``python -m unittest discover -s reusable_scripts/tdfg -p 'test_*.py'``.
The optional real-run checks use the original local trace cache and never write it.
"""
import collections
import copy
import csv
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from build_runtime_tdfg_dashboard import Builder, PERCEPTION, delta_ms, main, pack_payload, pair_stages, unpack_payload


BASE = 10**18 + 123
RUN = "semantic-fixture"


def event(event_id, phase, at, module="prediction", trace="901", proc="0", tid="11"):
    return {"run_id": RUN, "event_id": str(event_id), "module": module,
            "phase": phase, "mono_ns": str(BASE + at), "pid": "1", "tid": tid,
            "trace_id": trace, "proc_id": proc}


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    columns = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def fixture(root, extra_unconsumed_fusion=False):
    """Two complete source chains plus one source with no observed downstream job."""
    (root / "run_manifest.json").write_text(json.dumps({"run_id": RUN, "application_clock_domain": "CLOCK_MONOTONIC_RAW"}), encoding="utf-8")
    contexts, events = collections.defaultdict(list), collections.defaultdict(list)
    counters = collections.Counter()

    def next_id(module):
        counters[module] += 1
        return str(counters[module])

    def context(module, edge, at, trace, proc, channel, seq, source_tag):
        row = {"run_id": RUN, "event_id": next_id(module), "module": module,
               "edge": edge, "mono_ns": str(BASE + round(at * 1e6)),
               "trace_id": trace, "proc_id": str(proc), "pid": "1", "tid": "11",
               "channel": channel, "input_seq": str(seq) if edge == "in" else "0",
               "output_seq": str(seq) if edge == "out" else "0", "data_ts_ns": source_tag,
               "trace_valid": "1", "primary_parent_trace_id": "0", "parent_trace_count": "0"}
        contexts[module].append(row)
        return row

    def emit(module, phase, at, trace, proc="0", event_id=None):
        row = event(event_id or next_id(module), phase, round(at * 1e6), module, trace, str(proc))
        events[module].append(row)
        return row

    def callback(module, inp, finish):
        emit(module, "proc_enter", (int(inp["mono_ns"]) - BASE) / 1e6,
             inp["trace_id"], inp["proc_id"], inp["event_id"])
        emit(module, "proc_exit", finish, inp["trace_id"], inp["proc_id"])

    parents = []
    tags = {"101": str(18 * 10**17 + 1), "102": str(18 * 10**17 + 2), "103": str(18 * 10**17 + 3)}
    for sensor, fused, start, due in [("101", "901", 0, 70), ("102", "902", 100, 120)]:
        tag = tags[sensor]
        previous = "/sensor/lidar"
        for index, (module, _) in enumerate(PERCEPTION):
            inp_at = start + index * (10 if start == 0 else 2)
            out_at = inp_at + (8 if start == 0 else 1)
            context(module, "in", inp_at, sensor, sensor, previous, 0, tag)
            channel = "/pipeline/" + str(index)
            context(module, "out", out_at, sensor, sensor, channel, 0, tag)
            previous = channel
        module = "perception.multi_sensor_fusion"
        context(module, "in", due - 1, sensor, sensor, "/fusion/input/lidar", 0, tag)
        context(module, "out", due, fused, sensor, "/apollo/perception/obstacles", fused, tag)
        parents.append({"run_id": RUN, "fusion_trace_id": fused, "parent_trace_id": sensor,
                        "frame_time_ns": tag, "sensor_ts_ns": tag, "sensor_kind": "lidar",
                        "is_main_sensor": "1"})

    if extra_unconsumed_fusion:
        module = "perception.multi_sensor_fusion"
        context(module, "in", 114, "101", "999", "/fusion/input/lidar", 0, tags["101"])
        context(module, "out", 115, "903", "999", "/apollo/perception/obstacles", 903, tags["101"])
        parents.append({"run_id": RUN, "fusion_trace_id": "903", "parent_trace_id": "101",
                        "frame_time_ns": tags["101"], "sensor_ts_ns": tags["101"],
                        "sensor_kind": "lidar", "is_main_sensor": "1"})

    # Retain an input that never produced any downstream work in the capture.
    module = PERCEPTION[0][0]
    context(module, "in", 500, "103", "103", "/sensor/lidar", 0, tags["103"])
    context(module, "out", 501, "103", "103", "/pipeline/0", 0, tags["103"])

    for tr, tag, start, pub, end in [("901", tags["101"], 75, 110, 120),
                                     ("902", tags["102"], 125, 180, 190)]:
        inp = context("prediction", "in", start, tr, 0, "/apollo/perception/obstacles", tr, tag)
        context("prediction", "out", pub, tr, 0, "/apollo/prediction", tr, tag)
        callback("prediction", inp, end)
    emit("prediction", "incomplete_enter", 80, "901")
    emit("prediction", "async_draw_enter", 90, "901")
    emit("prediction", "async_draw_exit", 135, "901")

    for tr, sensor, proc, start, pub, seq in [("901", "101", 1, 115, 130, 201),
                                            ("901", "101", 2, 140, 150, 202),
                                            ("902", "102", 3, 195, 250, 203)]:
        inp = context("planning", "in", start, tr, proc, "/apollo/prediction", tr, tags[sensor])
        context("planning", "out", pub, tr, proc, "/apollo/planning", seq, tags[sensor])
        callback("planning", inp, pub + 1)
    for proc, tr, sensor, seq, at, solve in [(1, "901", "101", 201, 160, True),
                                           (2, "901", "101", 201, 170, True),
                                           (3, "901", "101", 202, 180, True),
                                           (4, "902", "102", 203, 400, False)]:
        inp = context("control", "in", at, tr, proc, "/apollo/planning", seq, tags[sensor])
        context("control", "out", at + 1, tr, proc, "/apollo/control", proc, tags[sensor])
        emit("control", "proc_enter", at - .1, "0", proc)
        emit("control", "proc_ready", at, tr, proc, inp["event_id"])
        if solve:
            emit("control", "solve_enter", at + .1, tr, proc)
            emit("control", "solve_exit", at + .5, tr, proc)
        emit("control", "proc_exit", at + 2, "0", proc)

    for module, rows in contexts.items():
        write_csv(root / "inputs/trace/message_context" / (module + ".csv"), rows)
    for module, rows in events.items():
        write_csv(root / "inputs/trace/events" / (module + ".csv"), rows)
    write_csv(root / "inputs/trace/fusion_inputs/perception.multi_sensor_fusion.csv", parents)


class PairingSemantics(unittest.TestCase):
    def test_missing_phase_has_an_explicit_source_identity_error(self):
        with self.assertRaisesRegex(ValueError, "Missing phase.*prediction:1"):
            pair_stages([event(1, None, 0)])

    def test_truncated_final_trace_row_is_audited_and_not_paired(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "run_manifest.json").write_text(json.dumps({"run_id": RUN, "application_clock_domain": "CLOCK_MONOTONIC_RAW"}))
            path = root / "inputs/trace/events/prediction.csv"
            write_csv(path, [event(1, "proc_enter", 0)])
            with path.open("a") as handle:
                handle.write(RUN + ",2")
            original = path.read_bytes()
            builder = Builder(root)
            rows = builder.load(path)
            spans = pair_stages(rows)
            self.assertEqual(len(rows), 1)
            self.assertEqual(spans[0]["status"], "missing_exit")
            self.assertIsNone(spans[0]["end_ns"])
            self.assertEqual(builder.audit[0]["kind"], "truncated_trace_csv_tail")
            self.assertEqual(builder.audit[0]["csv_record"], 3)
            self.assertIn("phase", builder.audit[0]["missing_fields"])
            self.assertEqual(path.read_bytes(), original)

    def test_malformed_middle_trace_row_is_not_silently_discarded(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "run_manifest.json").write_text(json.dumps({"run_id": RUN, "application_clock_domain": "CLOCK_MONOTONIC_RAW"}))
            path = root / "inputs/trace/events/prediction.csv"
            write_csv(path, [event(1, "proc_enter", 0)])
            with path.open("a") as handle:
                handle.write(RUN + ",2\n")
                handle.write(",".join(event(3, "proc_exit", 5).values()) + "\n")
            with self.assertRaisesRegex(ValueError, "Malformed CSV record"):
                Builder(root).load(path)

    def test_integer_ns_subtraction_preserves_low_bits(self):
        self.assertEqual(delta_ms(str(BASE + 7), str(BASE)), .000007)
        span = pair_stages([event(1, "solve_enter", 0), event(2, "solve_exit", 7)])[0]
        self.assertEqual(span["start_ns"], str(BASE))
        self.assertEqual(span["end_ns"], str(BASE + 7))
        self.assertEqual(span["duration_ms"], .000007)

    def test_repeated_invocations_and_unordered_storage_are_preserved(self):
        rows = [event(1, "solve_enter", 0), event(2, "solve_exit", 2),
                event(3, "solve_enter", 10), event(4, "solve_exit", 14)]
        spans = pair_stages(list(reversed(rows)))
        self.assertEqual([s["duration_ms"] for s in spans], [.000002, .000004])
        self.assertEqual(len({s["id"] for s in spans}), 2)

    def test_incomplete_endpoints_never_invent_a_duration(self):
        spans = pair_stages([event(1, "only_enter", 1), event(2, "orphan_exit", 2)])
        self.assertEqual({s["status"] for s in spans}, {"missing_exit", "missing_enter"})
        self.assertTrue(all(s["duration_ms"] is None for s in spans))

    def test_negative_duration_is_rejected(self):
        with self.assertRaises(ValueError):
            pair_stages([event(1, "solve_enter", 10), event(2, "solve_exit", 1)])

    def test_duplicate_event_identity_is_rejected(self):
        duplicate = event(1, "solve_enter", 10)
        with self.assertRaises(ValueError):
            pair_stages([duplicate, dict(duplicate), event(2, "solve_exit", 20)])


class SyntheticLineageSemantics(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="tdfg-semantics-", dir=Path(__file__).resolve().parent)
        fixture(Path(cls.temp.name))
        cls.payload = Builder(cls.temp.name).build()
        cls.frames = {f["source_trace_id"]: f for f in cls.payload["frames"]}

    @classmethod
    def tearDownClass(cls):
        assert Path(cls.temp.name).resolve().parent == Path(__file__).resolve().parent
        cls.temp.cleanup()

    def test_one_source_can_have_two_planning_messages_and_three_control_selections(self):
        frame = self.frames["101"]
        self.assertEqual(frame["planning_output_count"], 2)
        self.assertEqual(frame["control_use_count"], 3)
        self.assertEqual(frame["verified_control_solve_count"], 3)
        self.assertEqual(frame["additional_reuses"], 1)
        self.assertEqual([r["additional_reuses"] for r in frame["planning_outputs"]], [1, 0])
        self.assertEqual(frame["ingress_to_control_ms"], 160)

    def test_unconsumed_source_remains_in_ledger(self):
        frame = self.frames["103"]
        self.assertEqual(frame["control_use_count"], 0)
        self.assertIsNone(frame["ingress_to_control_ms"])
        self.assertEqual(frame["status"], "no_control_consumption_observed")

    def test_equal_deadline_is_meet_and_last_fusion_has_unknown_deadline(self):
        first = next(n for n in self.frames["101"]["nodes"] if n["module"] == "prediction" and n["kind"] == "module")
        last = next(n for n in self.frames["102"]["nodes"] if n["module"] == "prediction" and n["kind"] == "module")
        self.assertFalse(first["deadline_miss"])
        self.assertEqual(first["signed_slack_ms"], 0)
        self.assertIsNone(last["deadline_ns"])
        self.assertIsNone(last["deadline_miss"])

    def test_deadline_includes_intermediate_fusion_without_prediction_consumption(self):
        with tempfile.TemporaryDirectory(prefix="tdfg-next-fusion-", dir=Path(__file__).resolve().parent) as folder:
            fixture(Path(folder), extra_unconsumed_fusion=True)
            payload = Builder(folder).build()
            frame = next(f for f in payload["frames"] if f["source_trace_id"] == "101")
            pred = next(n for n in frame["nodes"] if n["module"] == "prediction" and n["kind"] == "module")
            self.assertEqual(pred["deadline_ns"], str(BASE + 115_000_000))
            self.assertTrue(pred["deadline_miss"])
            self.assertEqual(pred["signed_slack_ms"], -5)
            self.assertEqual(len([n for n in frame["nodes"] if n["module"] == "prediction" and n["kind"] == "module"]), 1)
            assert Path(folder).resolve().parent == Path(__file__).resolve().parent

    def test_selection_without_solver_is_not_counted_as_verified_solve(self):
        frame = self.frames["102"]
        self.assertEqual(frame["control_use_count"], 1)
        self.assertEqual(frame["verified_control_solve_count"], 0)
        self.assertEqual(frame["ingress_to_control_ms"], 300)
        self.assertEqual(frame["first_control_ns"], str(BASE + 400_000_000))
        self.assertIsNone(frame["first_verified_solve_control_ns"])
        self.assertIsNone(frame["ingress_to_verified_solve_control_ms"])

    def test_unconfigured_children_do_not_inherit_parent_deadline(self):
        stages = [n for n in self.frames["101"]["nodes"] if n["kind"] == "stage"]
        self.assertTrue(stages)
        self.assertTrue(all(n["deadline_policy_id"] in (None, "proc_stage_next_ready_proxy_v1") for n in stages))
        self.assertTrue(all(n["deadline_policy_id"] is None for n in stages if n.get("stage") == "async_draw"))

    def test_async_and_incomplete_stages_survive_callback_boundary(self):
        nodes = self.frames["101"]["nodes"]
        asynchronous = next(n for n in nodes if n.get("stage") == "async_draw")
        missing = next(n for n in nodes if n.get("stage") == "incomplete")
        self.assertEqual(asynchronous["end_ns"], str(BASE + 135_000_000))
        self.assertEqual(asynchronous["duration_ms"], 45)
        self.assertIsNone(missing["end_ns"])
        self.assertIsNone(missing["duration_ms"])

    def test_unverified_sensor_clock_cannot_produce_physical_e2e(self):
        self.assertFalse(self.payload["run"]["physical_source_time_calibrated"])
        self.assertTrue(all(f["physical_e2e_ms"] is None for f in self.payload["frames"]))
        self.assertEqual(self.payload["summary"]["metrics"]["physical_e2e_ms"]["count"], 0)
        self.assertTrue(all(isinstance(f["source_timestamp_ns"], str) for f in self.payload["frames"]))


class PackedPayloadSemantics(unittest.TestCase):
    def payload(self):
        plan, stage, control = "global:规划:9007199254740993", "global:内部阶段:2", "global:控制:3"
        return {"schema_version": "runtime-tdfg-dashboard-v1", "metadata": {"note": "中文元数据"},
                "frames": [{"id": "source:一", "source_timestamp_ns": str(BASE + 7),
                            "nodes": [{"id": plan, "parent_id": None, "label": "规划轨迹 🚗", "start_ns": str(BASE),
                                       "end_ns": str(BASE + 7), "nullable": None, "empty": "", "literal_marker": "~",
                                       "flag": False, "zero": 0, "duration_ms": .000007, "nested": {"数组": [None, False, 0]}},
                                      {"id": stage, "parent_id": plan, "label": "细阶段", "start_ns": str(BASE + 1),
                                       "end_ns": None, "flag": True},
                                      {"id": control, "parent_id": None, "label": "实际消费", "start_ns": str(BASE + 9)}],
                            "edges": [{"source": plan, "target": control, "verified": True}],
                            "control_uses": [{"id": control, "planning_node_id": plan, "planning_message_id": "message:一"}],
                            "planning_outputs": [{"id": "message:一", "planning_node_id": plan, "following_control_id": control},
                                                 {"id": "message:二", "planning_node_id": plan, "following_control_id": "outside-frame:控制"}]}]}

    def test_every_field_survives_json_transport_without_input_mutation(self):
        payload = self.payload()
        before = copy.deepcopy(payload)
        packed = json.loads(json.dumps(pack_payload(payload), ensure_ascii=False, allow_nan=False))
        self.assertEqual(unpack_payload(packed), before)
        self.assertEqual(payload, before)
        decoded = unpack_payload(packed)["frames"][0]["nodes"]
        self.assertIn("nullable", decoded[0])
        self.assertIsNone(decoded[0]["nullable"])
        self.assertNotIn("nullable", decoded[1])
        self.assertEqual(decoded[0]["end_ns"], str(BASE + 7))
        self.assertEqual(decoded[0]["literal_marker"], "~")
        self.assertIs(decoded[0]["flag"], False)
        self.assertEqual(decoded[0]["label"], "规划轨迹 🚗")

    def test_packed_references_share_short_ids_and_original_ids_remain_recoverable(self):
        original = self.payload()
        packed = pack_payload(original)
        codec, frame = packed["metadata"]["codec"], packed["frames"][0]

        def cell(row, field):
            if codec.get("node_rows") == "sparse_index_value_pairs":
                cells = list(codec["node_default_cells"])
                for offset in range(0, len(row), 2):
                    cells[row[offset]] = row[offset + 1]
            else:
                cells = row
            value = cells[codec["node_columns"].index(field)]
            if value == codec.get("derived_cell") and field == "id":
                return "n" + str(frame["nodes"].index(row))
            if field in codec["node_string_fields"] and isinstance(value, int) and not isinstance(value, bool):
                text = codec["node_strings"][value]
                return codec["node_string_prefixes"][text[0]] + text[1] if isinstance(text, list) else text
            return value

        ids = [cell(row, "id") for row in frame["nodes"]]
        self.assertEqual(len(set(ids)), 3)
        self.assertEqual([cell(row, "original_id") for row in frame["nodes"]],
                         [node["id"] for node in original["frames"][0]["nodes"]])
        self.assertEqual(cell(frame["nodes"][1], "parent_id"), ids[0])
        self.assertEqual((frame["edges"][0]["source"], frame["edges"][0]["target"]), (ids[0], ids[2]))
        self.assertEqual((frame["control_uses"][0]["planning_node_id"], frame["control_uses"][0]["id"]), (ids[0], ids[2]))
        self.assertEqual(frame["planning_outputs"][0]["planning_node_id"], ids[0])
        self.assertEqual(frame["planning_outputs"][0]["following_control_id"], ids[2])
        self.assertEqual(frame["planning_outputs"][1]["following_control_id"], "outside-frame:控制")

    def test_actual_dataset_node_fields_round_trip(self):
        # This payload contains the complete synthetic pipeline schema, including
        # deadline, provenance, inclusive-stage, control, and reuse fields.
        with tempfile.TemporaryDirectory(prefix="tdfg-codec-", dir=Path(__file__).resolve().parent) as folder:
            fixture(Path(folder))
            payload = Builder(folder).build()
            packed = json.loads(json.dumps(pack_payload(payload), ensure_ascii=False, allow_nan=False))
            self.assertEqual(unpack_payload(packed), payload)
            assert Path(folder).resolve().parent == Path(__file__).resolve().parent


class DeadlineConfigurationSemantics(unittest.TestCase):
    def test_execution_budget_override_replaces_builtin_release_and_completion(self):
        with tempfile.TemporaryDirectory(prefix="tdfg-override-", dir=Path(__file__).resolve().parent) as folder:
            root = Path(folder)
            fixture(root)
            module = PERCEPTION[0][0]
            # Writer entry is at 8 ms, while this measured callback exits at 12 ms.
            # A 10 ms execution budget must therefore miss by 2 ms.
            write_csv(root / "inputs/trace/events" / (module + ".csv"),
                      [event(1, "proc_enter", 0, module, "101", "101"),
                       event(50, "proc_exit", 12_000_000, module, "101", "101")])
            config = {"node_budgets": [{"module": name, "stage": "proc", "budget_ms": budget,
                                       "policy_id": "explicit-" + name, "evidence": "Explicit execution-budget test"}
                                      for name, budget in [(module, 10), ("prediction", 40)]]}
            config_path = root / "deadlines.json"
            config_path.write_text(json.dumps(config), encoding="utf-8")
            payload = Builder(root, config_path).build()
            frame = next(f for f in payload["frames"] if f["source_trace_id"] == "101")
            for name, budget, slack, completion_ms in [(module, 10, -2, 12), ("prediction", 40, -5, 120)]:
                with self.subTest(module=name):
                    node = next(n for n in frame["nodes"] if n["module"] == name and n["kind"] == "module")
                    self.assertEqual(node["deadline_policy_id"], "explicit-" + name)
                    self.assertEqual(node["release_ns"], node["start_ns"])
                    self.assertEqual(node["deadline_completion_ns"], node["end_ns"])
                    self.assertEqual(int(node["deadline_ns"]) - int(node["release_ns"]), budget * 1_000_000)
                    self.assertEqual(node["deadline_completion_ms"], completion_ms)
                    self.assertEqual(node["signed_slack_ms"], slack)
                    self.assertTrue(node["deadline_miss"])
            assert root.resolve().parent == Path(__file__).resolve().parent

    def test_clock_contract_requires_same_run_explicit_raw_declaration(self):
        with tempfile.TemporaryDirectory(prefix="tdfg-clock-", dir=Path(__file__).resolve().parent) as folder:
            root = Path(folder)
            manifest_path = root / "run_manifest.json"
            clock_path = root / "clock_alignment.json"
            cases = [({"run_id": RUN}, None, False),
                     ({"run_id": RUN, "application_clock_domain": "CLOCK_MONOTONIC"}, None, False),
                     ({"run_id": RUN, "application_clock_domain": "CLOCK_MONOTONIC_RAW"}, None, True),
                     ({"run_id": RUN}, {"run_id": RUN, "source_clock": "CLOCK_MONOTONIC_RAW"}, True),
                     ({"run_id": RUN}, {"run_id": "another-run", "source_clock": "CLOCK_MONOTONIC_RAW"}, False),
                     ({"run_id": RUN, "application_clock_domain": "CLOCK_MONOTONIC_RAW"},
                      {"run_id": RUN, "source_clock": "CLOCK_BOOTTIME"}, False)]
            for manifest, clock, valid in cases:
                with self.subTest(manifest=manifest, clock=clock):
                    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
                    if clock is not None:
                        clock_path.write_text(json.dumps(clock), encoding="utf-8")
                    elif clock_path.exists():
                        clock_path.unlink()
                    if valid:
                        self.assertEqual(Builder(root).run, RUN)
                    else:
                        with self.assertRaises(ValueError):
                            Builder(root)
            assert root.resolve().parent == Path(__file__).resolve().parent

    def test_cli_deadline_config_rejects_nonfinite_and_negative_budgets(self):
        with tempfile.TemporaryDirectory(prefix="tdfg-budget-", dir=Path(__file__).resolve().parent) as folder:
            root = Path(folder)
            (root / "run_manifest.json").write_text(json.dumps({"run_id": RUN, "application_clock_domain": "CLOCK_MONOTONIC_RAW"}), encoding="utf-8")
            config_path = root / "deadlines.json"
            for value in (float("nan"), float("inf"), float("-inf"), -.001, "NaN", "Infinity", "-inf"):
                with self.subTest(budget_ms=value):
                    config = {"node_budgets": [{"module": "planning", "stage": "proc", "budget_ms": value,
                                               "policy_id": "configured-test", "evidence": "Explicit test budget"}]}
                    config_path.write_text(json.dumps(config), encoding="utf-8")
                    argv = ["build_runtime_tdfg_dashboard.py", "--analysis-dir", str(root), "--output-dir", str(root / "output"),
                            "--deadline-config", str(config_path)]
                    with mock.patch("sys.argv", argv), self.assertRaises(ValueError):
                        main()
            assert root.resolve().parent == Path(__file__).resolve().parent


class OriginalRunIntegration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        default_root = Path(__file__).resolve().parents[2] / "runtime-analysis-perfetto"
        cls.root = Path(os.environ.get("TDFG_TEST_ANALYSIS_DIR", str(default_root)))
        required = cls.root / "inputs/trace/events/prediction.942621.csv"
        if not required.exists():
            raise unittest.SkipTest("Original pw_20261020_141904 local cache unavailable")
        cls.payload = Builder(cls.root).build()

    def by_old_frame(self, number):
        matches = [f for f in self.payload["frames"] if number in f["prediction_frame_indices"]]
        self.assertEqual(len(matches), 1)
        return matches[0]

    def test_c14_endpoint_and_reuse_regressions(self):
        expected = {660: (344.056704, 13), 661: (349.877696, 17), 663: (357.792704, 14),
                    665: (357.427200, 13), 672: (341.530240, 13), 673: (330.509760, 21),
                    676: (452.804704, 17)}
        for number, (latency, uses) in expected.items():
            with self.subTest(frame=number):
                frame = self.by_old_frame(number)
                self.assertAlmostEqual(frame["ingress_to_control_ms"], latency, places=6)
                self.assertEqual(frame["verified_control_solve_count"], uses)
                self.assertEqual(frame["additional_reuses"], uses - 1)
                self.assertIsNone(frame["physical_e2e_ms"])
        pred = next(n for n in self.by_old_frame(676)["nodes"] if n["module"] == "prediction" and n["kind"] == "module")
        self.assertTrue(pred["deadline_miss"])
        self.assertAlmostEqual(pred["signed_slack_ms"], -128.591776, places=6)

    def test_qp_retry_is_kept_as_two_independent_solve_spans(self):
        nodes = self.by_old_frame(159)["nodes"]
        solves = [n for n in nodes if n["module"] == "planning" and n.get("stage") == "piecewise_qp_osqp_solve"]
        self.assertEqual(len(solves), 2)
        self.assertEqual(len({n["id"] for n in solves}), 2)
        self.assertTrue(all(n["duration_ms"] is not None for n in solves))

    def test_async_draw_is_retained_after_callback_completion(self):
        nodes = self.by_old_frame(42)["nodes"]
        pred = next(n for n in nodes if n["module"] == "prediction" and n["kind"] == "module")
        draw = next(n for n in nodes if n["module"] == "prediction" and n.get("stage") == "semantic_base_async_draw")
        self.assertAlmostEqual(delta_ms(draw["end_ns"], pred["callback_end_ns"]), 11.540288, places=6)


if __name__ == "__main__":
    unittest.main()
