#!/usr/bin/env python3
import argparse
import ctypes
import json
import os
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--duration", type=float, default=3.0)
    parser.add_argument("--interval", type=float, default=0.25)
    args = parser.parse_args()

    library = ctypes.CDLL("libnvToolsExt.so.1")
    mark = library.nvtxMarkA
    mark.argtypes = [ctypes.c_char_p]
    mark.restype = ctypes.c_int

    deadline = time.monotonic() + args.duration
    sequence = 0
    with open(args.output, "w", encoding="utf-8", buffering=1) as stream:
        while time.monotonic() < deadline:
            raw_before = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
            mono_before = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            realtime_before = time.time_ns()
            marker = (
                f"APOLLO_CLOCK_SYNC seq={sequence} "
                f"raw_before_ns={raw_before} mono_before_ns={mono_before} "
                f"realtime_before_ns={realtime_before} pid={os.getpid()} "
                f"tid={getattr(os, 'gettid', lambda: os.getpid())()}"
            )
            mark(marker.encode("ascii"))
            raw_after = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
            mono_after = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            realtime_after = time.time_ns()
            stream.write(
                json.dumps(
                    {
                        "seq": sequence,
                        "raw_before_ns": raw_before,
                        "raw_after_ns": raw_after,
                        "monotonic_before_ns": mono_before,
                        "monotonic_after_ns": mono_after,
                        "realtime_before_ns": realtime_before,
                        "realtime_after_ns": realtime_after,
                        "sample_span_ns": raw_after - raw_before,
                    }
                )
                + "\n"
            )
            sequence += 1
            time.sleep(args.interval)


if __name__ == "__main__":
    main()
