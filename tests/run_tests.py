"""All tests of the AI controller, with one command and no hardware:

    python3 tests/run_tests.py            everything
    python3 tests/run_tests.py quick      without the tests that open the GUI

Nothing here talks to a machine: the GUI tests start sprayer_controller.py
in a sandbox whose OctoPrint is a stand-in on 127.0.0.1, with every other
network address and every serial port blocked. They need a display (on a
Pi without one: xvfb-run python3 tests/run_tests.py)."""
import os
import sys
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

QUICK = ["test_rules", "test_look_rules", "test_measurement", "test_look_pictures"]
GUI = ["test_off_identical", "test_pass_files", "test_ai_flow", "test_look_flow", "test_replay"]


def main(argv):
    names = QUICK + ([] if "quick" in argv else GUI)
    suite = unittest.TestSuite()
    for name in names:
        suite.addTests(unittest.defaultTestLoader.loadTestsFromName(name))
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
