#!/usr/bin/env python3

"""Emit sparse NVTX markers paired with local clock samples."""

import argparse
import ctypes
import json
import os
import time


MARKER_PREFIX = "APOLLO_CLOCK_SYNC"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--duration", type=float, required=True)
    parser.add_argument("--interval-ms", type=float, default=250.0)
    args = parser.parse_args()

    library = ctypes.CDLL("libnvToolsExt.so.1")
    mark = library.nvtxMarkA
    mark.argtypes = [ctypes.c_char_p]
    mark.restype = ctypes.c_int

    deadline = time.monotonic() + args.duration
    sequence = 0
    interval_s = args.interval_ms / 1000.0
    with open(args.output, "w", encoding="utf-8", buffering=1) as stream:
        while time.monotonic() < deadline:
            raw_before = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
            monotonic_before = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            realtime_before = time.time_ns()
            marker = (
                f"{MARKER_PREFIX} seq={sequence} raw_before_ns={raw_before} "
                f"monotonic_before_ns={monotonic_before} "
                f"realtime_before_ns={realtime_before} pid={os.getpid()}"
            )
            mark(marker.encode("ascii"))
            raw_after = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
            monotonic_after = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            realtime_after = time.time_ns()
            stream.write(json.dumps({
                "seq": sequence,
                "raw_before_ns": raw_before,
                "raw_after_ns": raw_after,
                "monotonic_before_ns": monotonic_before,
                "monotonic_after_ns": monotonic_after,
                "realtime_before_ns": realtime_before,
                "realtime_after_ns": realtime_after,
                "sample_span_ns": raw_after - raw_before,
            }) + "\n")
            sequence += 1
            time.sleep(interval_s)


if __name__ == "__main__":
    main()
