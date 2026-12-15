#!/usr/bin/env python3

import argparse
import sqlite3


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("sqlite")
    args = parser.parse_args()
    connection = sqlite3.connect("file:{}?mode=ro".format(args.sqlite), uri=True)
    for (name,) in connection.execute(
        "SELECT name FROM sqlite_master WHERE type='table' ORDER BY name"
    ):
        if any(token in name.upper() for token in ("SCHED", "THREAD", "PROCESS", "STRING")):
            print("TABLE", name)
            for column in connection.execute("PRAGMA table_info('{}')".format(name)):
                print("  ", column)


if __name__ == "__main__":
    main()
