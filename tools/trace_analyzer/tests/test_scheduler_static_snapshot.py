#!/usr/bin/env python3

import importlib.util
import unittest
from pathlib import Path


SCRIPT = (
    Path(__file__).resolve().parents[1]
    / "scripts"
    / "collect_scheduler_static_snapshot.py"
)
SPEC = importlib.util.spec_from_file_location("scheduler_snapshot", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class SchedulerStaticSnapshotTest(unittest.TestCase):
    def test_compact_cpu_list(self):
        self.assertEqual("0-2,4,7-8", MODULE.compact_cpu_list({0, 1, 2, 4, 7, 8}))

    def test_v1_membership_does_not_resolve_to_v2_mount(self):
        membership = {
            "hierarchy": "2",
            "controllers": ["cpu", "cpuacct"],
            "path": "/user.slice",
        }
        mounts = [
            {
                "version": 2,
                "root": "/",
                "mount_point": "/sys/fs/cgroup/unified",
                "controllers": [],
            },
            {
                "version": 1,
                "root": "/",
                "mount_point": "/sys/fs/cgroup/cpu,cpuacct",
                "controllers": ["rw", "cpu", "cpuacct"],
            },
        ]
        result = MODULE.resolve_cgroup_path(membership, mounts)
        self.assertEqual(
            [Path("/sys/fs/cgroup/cpu,cpuacct/user.slice")], result
        )

    def test_v2_membership_only_resolves_to_unified_mount(self):
        membership = {
            "hierarchy": "0",
            "controllers": [],
            "path": "/user.slice",
        }
        mounts = [
            {
                "version": 2,
                "root": "/",
                "mount_point": "/sys/fs/cgroup/unified",
                "controllers": [],
            },
            {
                "version": 1,
                "root": "/",
                "mount_point": "/sys/fs/cgroup/cpu,cpuacct",
                "controllers": ["rw", "cpu", "cpuacct"],
            },
        ]
        result = MODULE.resolve_cgroup_path(membership, mounts)
        self.assertEqual([Path("/sys/fs/cgroup/unified/user.slice")], result)


if __name__ == "__main__":
    unittest.main()
