import collections
import unittest

from build_runtime_tdfg_dashboard import Builder, main_flow_deadline_specs


BASE = 10**18 + 17


def job(name, module, at, spans=(), end=None, pid="1"):
    def stamp(t):
        return str(BASE+t) if t is not None else None
    return {"id": name, "input": {"pid": pid, "tid": "10", "mono_ns": stamp(at+100)},
            "callback": {"start_ns": stamp(at), "end_ns": stamp(end)},
            "stages": [{"id": i, "stage": label, "tid": "10", "start_ns": stamp(start), "end_ns": stamp(stop)}
                       for i, label, start, stop in spans]}


class MainFlowDeadlines(unittest.TestCase):
    def test_complete_stream_next_ready_and_nested_exclusion(self):
        jobs = collections.defaultdict(list)
        jobs["prediction"] = [job("p1", "prediction", 0,
            [("c1", "container", 10, 20), ("p1s", "perception", 25, 90), ("nested", "model", 30, 80), ("w1", "writer", 95, 110)], 120),
            job("p2", "prediction", 1000, [("c2", "container", 1010, 1020), ("p2s", "perception", 1030, 1090), ("w2", "writer", 1095, 1110)], 1120),
            job("other-pid", "prediction", 500, [("other-c", "container", 510, 520)], 530, pid="2")]
        specs = main_flow_deadline_specs(jobs, {"p1":(str(BASE-10),BASE+500),"p2":(str(BASE+990),None)})
        self.assertEqual(specs["c1"][0], BASE+500)  # Next true upstream output, even if no callback consumes it.
        self.assertEqual(specs["p1s"][0], BASE+1020)  # Next container completion, not perception start.
        self.assertEqual(specs["w1"][0], BASE+1090)
        self.assertEqual(specs["p1s"][2], str(BASE+20))
        self.assertNotIn("nested", specs)
        self.assertIsNone(specs["w2"][0])

    def test_planning_uses_all_inputs_not_only_linked_frames(self):
        jobs = collections.defaultdict(list)
        jobs["planning"] = [job("linked", "planning", 0, end=700), job("unlinked", "planning", 500, end=800)]
        specs = main_flow_deadline_specs(jobs, {"linked":(str(BASE),BASE+500)})
        self.assertEqual(specs["linked"][0], BASE+500)
        self.assertIsNone(specs["unlinked"][0])

    def test_control_strict_ten_ms_from_proc_enter_and_missing_exit(self):
        jobs = collections.defaultdict(list)
        jobs["control"] = [job("equal", "control", 0, end=10_000_000),
                           job("over", "control", 20_000_000, end=30_000_001),
                           job("missing", "control", 40_000_000)]
        specs = main_flow_deadline_specs(jobs)
        builder = Builder.__new__(Builder)
        builder.enabled = {}
        for key, expected in (("equal", False), ("over", True), ("missing", None)):
            due, policy, release, completion, _ = specs[key]
            self.assertEqual(due-int(release), 10_000_000)
            node = {"end_ns": completion}
            builder.deadline(node, due, policy, completion)
            self.assertIs(node["deadline_miss"], expected)

    def test_missing_predecessor_end_is_not_replaced_by_stage_start(self):
        jobs = collections.defaultdict(list)
        jobs["planning"] = [job("l", "planning", 0, [("r", "runonce", 1, None), ("w", "writer", 10, 15)], 20)]
        self.assertIsNone(main_flow_deadline_specs(jobs)["w"][2])
