#!/usr/bin/env python3
"""Bring the shaker's configuration, test and moves over from an AxonDrive checkout, under this project's names.

    python3 tools/import_from_axondrive.py ~/repos/axondrive

    systems/arm_rcm_R1_L2_L3.json   ->  systems/a2_rcm_shaker_test_config.json   (the "ports" section of the file here is kept)
    tests/t_R001_R1_L2_L3.json      ->  tests/a2_rcm_shaker_test.json            (its system step names the file above)
    moves/<the moves the test uses> ->  moves/                                   (any other move here is removed)

Run it again whenever the test, its limits or the configuration change in AxonDrive, then run the unit tests.
"""
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)


def main(argv):
    if len(argv) != 1 or argv[0] in ("-h", "--help"):
        print(__doc__); return 2
    from src import shaker
    try:
        done = shaker.import_from(os.path.expanduser(argv[0]), HERE)
    except FileNotFoundError as e:
        print("import stopped, nothing was changed: %s" % e); return 1
    print("%d files written. Now run: python3 -m pytest simulation/" % len(done))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
