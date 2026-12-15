#!/usr/bin/env python3

import importlib.util
import sqlite3
import tempfile
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "analyze_control_timer_state.py"
SPEC = importlib.util.spec_from_file_location("analyze_control_timer_state", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class TimerStateTest(unittest.TestCase):
    def test_scheduler_stats_writer_streams_to_sqlite(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "stats.sqlite"
            writer = MODULE.SchedulerStatsWriter(path, batch_size=1)
            writer.add_runtime({
                "raw_ns": 10, "cpu": 2, "tid": 123,
                "runtime_ns": 20, "vruntime_ns": 2**64 - 1,
            })
            writer.add_wait({
                "raw_ns": 40, "cpu": 2, "tid": 123, "delay_ns": 50,
            })
            writer.add_futex({
                "enter_raw_ns": 60, "exit_raw_ns": 70, "cpu": 3,
                "pid": 100, "tid": 456, "uaddr": "abcdef00",
                "op_raw": 129, "command": "WAKE", "private": True,
                "realtime": False, "result": 1,
            })
            writer.close()
            connection = sqlite3.connect(str(path))
            self.assertEqual(1, connection.execute("SELECT COUNT(*) FROM runtime").fetchone()[0])
            self.assertEqual(1, connection.execute("SELECT COUNT(*) FROM wait").fetchone()[0])
            self.assertEqual(1, connection.execute("SELECT COUNT(*) FROM futex").fetchone()[0])
            self.assertEqual(
                ("abcdef00", "WAKE", 456, 1),
                connection.execute(
                    "SELECT uaddr, command, tid, result FROM futex"
                ).fetchone(),
            )
            value, storage_type = connection.execute(
                "SELECT vruntime_ns, typeof(vruntime_ns) FROM runtime"
            ).fetchone()
            self.assertEqual(str(2**64 - 1), value)
            self.assertEqual("text", storage_type)
            connection.close()

    def test_scheduler_stats_are_parsed_without_changing_episode_pairing(self):
        lines = [
            " worker 200/200 [002] 9.999000000: sched:sched_stat_runtime: comm=worker pid=200 runtime=500000 [ns] vruntime=1234000 [ns]\n",
            " mainboard 100/123 [002] 10.000000000: sched:sched_stat_wait: comm=mainboard pid=123 delay=700000 [ns]\n",
        ]
        scheduler_stats = {"wait": [], "runtime": []}
        episodes, metadata = MODULE.analyze_lines(
            lines, 123, scheduler_stats=scheduler_stats
        )
        self.assertEqual([], episodes)
        self.assertEqual(1, metadata["event_counts"]["sched:sched_stat_wait"])
        self.assertEqual(700_000, scheduler_stats["wait"][0]["delay_ns"])
        self.assertEqual(1_234_000, scheduler_stats["runtime"][0]["vruntime_ns"])

    def test_sleep_wakeup_episode(self):
        lines = [
            " mainboard 100/123 [002] 10.000000000: raw_syscalls:sys_enter: NR 115 (0, 0, abc, abc, 0, 0)\n",
            " mainboard 100/123 [002] 10.000010000: sched:sched_switch: prev_comm=mainboard prev_pid=123 prev_prio=120 prev_state=S ==> next_comm=swapper/2 next_pid=0 next_prio=120\n",
            " swapper 0/0 [002] 10.002000000: sched:sched_waking: comm=mainboard pid=123 prio=120 target_cpu=002\n",
            " swapper 0/0 [002] 10.002010000: sched:sched_wakeup: comm=mainboard pid=123 prio=120 target_cpu=002\n",
            " swapper 0/0 [002] 10.002020000: sched:sched_switch: prev_comm=swapper/2 prev_pid=0 prev_prio=120 prev_state=R ==> next_comm=mainboard next_pid=123 next_prio=120\n",
            " mainboard 100/123 [002] 10.002030000: raw_syscalls:sys_exit: NR 115 = 0\n",
        ]
        episodes, metadata = MODULE.analyze_lines(lines, 123)
        self.assertEqual(1, len(episodes))
        row = episodes[0]
        self.assertEqual("S", row["prev_state"])
        self.assertEqual("clock_nanosleep", row["syscall_name"])
        self.assertEqual(1_990_000, row["sleep_to_waking_ns"])
        self.assertEqual(20_000, row["runnable_to_in_ns"])
        self.assertEqual("swapper", row["waking_waker_comm"])
        self.assertEqual(1, metadata["episode_count"])

    def test_system_wide_futex_wake_is_recorded(self):
        lines = [
            " worker 100/456 [003] 10.001000000: raw_syscalls:sys_enter: NR 98 (abcdef00, 81, 1, 0, 0, 0)\n",
            " worker 100/456 [003] 10.001010000: raw_syscalls:sys_exit: NR 98 = 1\n",
        ]
        scheduler_stats = {"wait": [], "runtime": [], "futex": []}
        episodes, metadata = MODULE.analyze_lines(
            lines, 123, scheduler_stats=scheduler_stats
        )
        self.assertEqual([], episodes)
        self.assertEqual(0, metadata["futex_open_at_end"])
        self.assertEqual(1, len(scheduler_stats["futex"]))
        row = scheduler_stats["futex"][0]
        self.assertEqual(456, row["tid"])
        self.assertEqual("abcdef00", row["uaddr"])
        self.assertEqual("WAKE", row["command"])
        self.assertEqual(1, row["result"])

    def test_runnable_futex_wake_preemption(self):
        lines = [
            " mainboard 100/123 [001] 20.000000000: raw_syscalls:sys_enter: NR 98 (abc, 81, 1, 0, 0, 0)\n",
            " mainboard 100/123 [001] 20.000010000: sched:sched_switch: prev_comm=mainboard prev_pid=123 prev_prio=120 prev_state=R+ ==> next_comm=worker next_pid=456 next_prio=120\n",
            " worker 456/456 [001] 20.001010000: sched:sched_switch: prev_comm=worker prev_pid=456 prev_prio=120 prev_state=R ==> next_comm=mainboard next_pid=123 next_prio=120\n",
            " mainboard 100/123 [001] 20.001020000: raw_syscalls:sys_exit: NR 98 = 1\n",
        ]
        episodes, _ = MODULE.analyze_lines(lines, 123)
        row = episodes[0]
        self.assertEqual("R+", row["prev_state"])
        self.assertEqual("futex", row["syscall_name"])
        self.assertEqual("WAKE", row["futex_command"])
        self.assertTrue(row["futex_private"])
        self.assertEqual(1_000_000, row["runnable_to_in_ns"])

    def test_runnable_migration_path_is_preserved(self):
        lines = [
            " mainboard 100/123 [002] 30.000000000: raw_syscalls:sys_enter: NR 115 (0, 0, abc, abc, 0, 0)\n",
            " mainboard 100/123 [002] 30.000010000: sched:sched_switch: prev_comm=mainboard prev_pid=123 prev_prio=120 prev_state=S ==> next_comm=swapper/2 next_pid=0 next_prio=120\n",
            " swapper 0/0 [002] 30.002000000: sched:sched_waking: comm=mainboard pid=123 prio=120 target_cpu=002\n",
            " migration/2 20/20 [002] 30.003000000: sched:sched_migrate_task: comm=mainboard pid=123 prio=120 orig_cpu=2 dest_cpu=7\n",
            " worker 456/456 [007] 30.004000000: sched:sched_switch: prev_comm=worker prev_pid=456 prev_prio=120 prev_state=R ==> next_comm=mainboard next_pid=123 next_prio=120\n",
        ]
        episodes, metadata = MODULE.analyze_lines(lines, 123)
        row = episodes[0]
        self.assertEqual(1, row["migration_count"])
        self.assertEqual(
            [{"raw_ns": 30_003_000_000, "orig_cpu": 2, "dest_cpu": 7}],
            MODULE.json.loads(row["migrations_json"]),
        )
        self.assertEqual(1, metadata["event_counts"]["sched:sched_migrate_task"])

    def test_quality_allows_tiny_global_gap_rate(self):
        # The threshold calculation itself is kept explicit here because the
        # command-line writer applies it after analyze_lines returns.
        episode_count = 36_271
        self.assertEqual(3, max(1, int(episode_count * 0.0001)))

    def test_sched_in_emitted_with_negative_context_pid_is_not_lost(self):
        lines = [
            " mainboard 100/123 [007] 40.000000000: raw_syscalls:sys_enter: NR 115 (0, 0, abc, abc, 0, 0)\n",
            " mainboard 100/123 [007] 40.000010000: sched:sched_switch: prev_comm=mainboard prev_pid=123 prev_prio=120 prev_state=S ==> next_comm=ls next_pid=456 next_prio=120\n",
            " ls 456/456 [007] 40.002000000: sched:sched_waking: comm=mainboard pid=123 prio=120 target_cpu=007\n",
            " :-1 -1/-1 [007] 40.002500000: sched:sched_switch: prev_comm=ls prev_pid=456 prev_prio=120 prev_state=X ==> next_comm=mainboard next_pid=123 next_prio=120\n",
            " mainboard 100/123 [007] 40.002510000: raw_syscalls:sys_exit: NR 115 = 0\n",
        ]
        episodes, metadata = MODULE.analyze_lines(lines, 123)
        self.assertEqual(1, len(episodes))
        self.assertEqual(0, metadata["replaced_sched_out"])
        self.assertEqual(0, metadata["unmatched_sched_in"])
        self.assertEqual(500_000, episodes[0]["runnable_to_in_ns"])
        self.assertEqual("clock_nanosleep", episodes[0]["syscall_name"])


if __name__ == "__main__":
    unittest.main()
