"""Unit tests for message handoff classification (Phase 4)."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import pandas as pd

TOOLS_ROOT = Path(__file__).resolve().parents[2]
if str(TOOLS_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOLS_ROOT))

from trace_analyzer.analysis.drop_event import _handoff_drops
from trace_analyzer.analysis.message_handoff import (
    REASON_EXCEED,
    REASON_NO_DST,
    REASON_ORDER,
    _match_edge,
    analyze_message_handoff,
    build_message_handoff_table,
)
from trace_analyzer.analysis.quality_table import build_quality_table
from trace_analyzer.config import DROP_RULE_CONFIG

EDGE = {
    "name": "perception_to_prediction",
    "src_module": "perception.multi_sensor_fusion",
    "src_channel": "/apollo/perception/obstacles",
    "dst_module": "prediction",
    "dst_channel": "/apollo/perception/obstacles",
}

GROUND_EDGE = {
    "name": "ground_to_detection",
    "src_module": "perception.pointcloud_ground_detection",
    "src_channel": "/perception/lidar/pointcloud_ground_detection",
    "dst_module": "perception.lidar_detection",
    "dst_channel": "/perception/lidar/pointcloud_ground_detection",
}


def _row(
    *,
    module: str,
    edge: str,
    channel: str,
    trace_id: str,
    event_id: str,
    mono_ns: int,
    output_seq: int = 0,
    input_seq: int = 0,
) -> dict:
    return {
        "module": module,
        "edge": edge,
        "channel": channel,
        "trace_id": trace_id,
        "event_id": event_id,
        "mono_ns": mono_ns,
        "output_seq": output_seq,
        "input_seq": input_seq,
        "data_ts_ns": 0,
    }


def _pair(
    tid: str,
    src_eid: str,
    dst_eid: str,
    src_ns: int,
    dst_ns: int,
) -> list[dict]:
    return [
        _row(
            module=EDGE["src_module"],
            edge="out",
            channel=EDGE["src_channel"],
            trace_id=tid,
            event_id=src_eid,
            mono_ns=src_ns,
            output_seq=1,
        ),
        _row(
            module=EDGE["dst_module"],
            edge="in",
            channel=EDGE["dst_channel"],
            trace_id=tid,
            event_id=dst_eid,
            mono_ns=dst_ns,
            input_seq=1,
        ),
    ]


class MessageHandoffClassifyTest(unittest.TestCase):
    def test_normal_matched(self):
        msgs = pd.DataFrame(_pair("1", "s1", "d1", 1_000_000, 2_000_000))
        matched, unmatched = _match_edge(msgs, EDGE)
        self.assertEqual(len(matched), 1)
        self.assertTrue(unmatched.empty)
        self.assertAlmostEqual(float(matched.iloc[0]["handoff_ms"]), 1.0, places=3)

    def test_all_negative_timestamp_order_error(self):
        msgs = pd.DataFrame(_pair("1", "s1", "d1", 3_000_000, 2_000_000))
        matched, unmatched = _match_edge(msgs, EDGE)
        self.assertTrue(matched.empty)
        self.assertEqual(len(unmatched), 1)
        self.assertEqual(unmatched.iloc[0]["reason"], REASON_ORDER)
        self.assertLess(float(unmatched.iloc[0]["handoff_ms"]), 0.0)

    def test_mixed_prefers_min_nonneg(self):
        rows = _pair("1", "s1", "d_neg", 5_000_000, 4_000_000)
        rows.append(
            _row(
                module=EDGE["dst_module"],
                edge="in",
                channel=EDGE["dst_channel"],
                trace_id="1",
                event_id="d_pos_far",
                mono_ns=20_000_000,
                input_seq=2,
            )
        )
        rows.append(
            _row(
                module=EDGE["dst_module"],
                edge="in",
                channel=EDGE["dst_channel"],
                trace_id="1",
                event_id="d_pos_near",
                mono_ns=6_000_000,
                input_seq=3,
            )
        )
        matched, unmatched = _match_edge(pd.DataFrame(rows), EDGE)
        self.assertEqual(len(matched), 1)
        self.assertEqual(matched.iloc[0]["event_id_dst"], "d_pos_near")
        self.assertAlmostEqual(float(matched.iloc[0]["handoff_ms"]), 1.0, places=3)
        self.assertTrue(unmatched.empty)

    def test_no_dst(self):
        msgs = pd.DataFrame(
            [
                _row(
                    module=EDGE["src_module"],
                    edge="out",
                    channel=EDGE["src_channel"],
                    trace_id="1",
                    event_id="s1",
                    mono_ns=1_000_000,
                    output_seq=1,
                )
            ]
        )
        matched, unmatched = _match_edge(msgs, EDGE)
        self.assertTrue(matched.empty)
        self.assertEqual(unmatched.iloc[0]["reason"], REASON_NO_DST)

    def test_exceed_window(self):
        # default HANDOFF_MAX_MS for perception_to_prediction is 50ms
        msgs = pd.DataFrame(_pair("1", "s1", "d1", 1_000_000, 1_000_000 + 80_000_000))
        matched, unmatched = _match_edge(msgs, EDGE)
        self.assertTrue(matched.empty)
        self.assertEqual(unmatched.iloc[0]["reason"], REASON_EXCEED)
        self.assertGreater(float(unmatched.iloc[0]["handoff_ms"]), 50.0)

    def test_order_error_excluded_from_percentiles_and_hard_drop(self):
        rows = []
        rows.extend(_pair("1", "s1", "d1", 1_000_000, 2_000_000))  # +1ms matched
        rows.extend(_pair("2", "s2", "d2", 10_000_000, 8_000_000))  # negative
        msgs = pd.DataFrame(rows)
        detail, unmatched, stats = analyze_message_handoff(msgs)
        self.assertEqual(len(detail), 1)
        self.assertEqual(float(stats.iloc[0]["count"]), 1)
        self.assertEqual(int(stats.iloc[0]["negative_handoff_count"]), 1)
        self.assertEqual(int(stats.iloc[0]["lost_count"]), 0)
        self.assertNotIn(
            REASON_ORDER, DROP_RULE_CONFIG["hard_drop"]["handoff_reasons"]
        )
        self.assertNotIn(
            "dst_before_src", DROP_RULE_CONFIG["hard_drop"]["handoff_reasons"]
        )

        table, _ = build_message_handoff_table(msgs)
        drops, _ = _handoff_drops(table, origin_ns=0, event_id=1, periods={})
        self.assertEqual(len(drops), 0)

        qt = build_quality_table(
            messages=msgs,
            e2e_frame=pd.DataFrame(),
            handoff=table,
            module_phase=pd.DataFrame(),
            trace_link=pd.DataFrame(),
            control_usage=pd.DataFrame(),
            drop_event=pd.DataFrame(),
            origin_ns=0,
        )
        by_name = {r["metric_name"]: r for _, r in qt.iterrows()}
        self.assertEqual(int(by_name["negative_handoff_count"]["metric_value"]), 1)
        self.assertGreater(float(by_name["negative_handoff_rate"]["metric_value"]), 0.0)


class RealRunGroundToDetectionTest(unittest.TestCase):
    """202607201611: negative ground→det handoffs must be order errors, not drops."""

    RUN = Path("/media/ssd/apollo10/data/scb_data/202607201611/trace")

    @unittest.skipUnless(RUN.is_dir(), "202607201611 trace not present")
    def test_negatives_are_timestamp_order_error(self):
        from trace_analyzer.io.loader import load_run

        _, messages, _, _ = load_run(self.RUN)
        matched, unmatched = _match_edge(messages, GROUND_EDGE)
        order = unmatched[unmatched["reason"] == REASON_ORDER]
        no_dst = unmatched[unmatched["reason"] == REASON_NO_DST]
        self.assertEqual(len(order), 110, msg=f"order={len(order)} unmatched={len(unmatched)}")
        self.assertEqual(len(no_dst), 0)
        self.assertGreaterEqual(float(matched["handoff_ms"].min()), 0.0)
        # hard_drop path must ignore order errors
        table_rows = []
        for _, r in order.iterrows():
            table_rows.append(
                {
                    "edge_name": GROUND_EDGE["name"],
                    "matched": 0,
                    "unmatched_reason": REASON_ORDER,
                    "mono_ns_src": r["mono_ns_src"],
                    "trace_id": r["trace_id"],
                }
            )
        drops, _ = _handoff_drops(
            pd.DataFrame(table_rows), origin_ns=0, event_id=1, periods={}
        )
        self.assertEqual(len(drops), 0)


if __name__ == "__main__":
    unittest.main()
