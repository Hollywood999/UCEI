"""What the AI controller reads from the pictures of a pass.

Part 1 needs no recordings: small generated pictures of a plate with a
round opening moving past the camera, a nozzle tip, and (or not) a wet
spot. Part 2 runs on real recordings and is skipped unless
SPRAYER_TEST_RECORDINGS and SPRAYER_TEST_CALIBRATION point to them;
SPRAYER_TEST_REFERENCE may name a JSON file with the readings to expect
({"jobs": {"<day>/<folder>": {"layers": [{"layer": 1, "e": [x, y]}]}}})."""
import json
import math
import os
import sys
import time
import unittest

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(_v, "1")          # the times printed below are for one thread
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import common

if common.have_cv():
    import numpy as np
    import cv2
    import ai_controller as ai
    import fake_recorder as fr
    cv2.setNumThreads(1)

TOL = 0.15


def dist(v):
    return math.hypot(v[0], v[1])


@unittest.skipUnless(common.have_cv(), "needs numpy and OpenCV")
class GeneratedPictures(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = ai.load_settings(os.path.join(common.tmp_root(), "none.json"))[0]
        cls.cfg = dict(cls.base, use_tracker=False, circle_finder_may_shift=True)
        cls.gcode = fr.sample_gcode()
        cls.n = 0

    def read(self, cfg=None, tracker=None, cal_look=None, **look):
        type(self).n += 1
        folder = os.path.join(common.tmp_root(), f"gen_{self.n:02d}")
        os.makedirs(folder)
        with open(os.path.join(folder, "job.gcode"), "w") as f:
            f.write(self.gcode)
        fr.synthetic_pass(folder, self.gcode, self.cfg, seed=self.n, **look)
        cal_look = {k: v for k, v in look.items() if k in ("plate", "mask")} if cal_look is None else cal_look
        cal = ai.load_calibration(common.generated_calibration(**cal_look))
        return ai.measure_recording(folder, cfg or self.cfg, cal, tracker, expect_gcode=self.gcode)

    def test_centre_is_read_with_its_sign(self):
        for want in ((0.0, 0.0), (-0.8, 0.35), (0.6, -0.5), (0.0, 1.2), (-1.5, -0.4)):
            m = self.read(e_mm=want, ink=1.2)
            self.assertIsNotNone(m["centre"], m["centre_why"])
            self.assertLess(dist((m["centre"][0] - want[0], m["centre"][1] - want[1])), TOL, f"{want} read as {m['centre']}")
            self.assertTrue(m["view_clear"])

    def test_colour_does_not_matter_for_the_centre(self):
        looks = {"green on white": dict(plate=(236, 238, 236), mask=(150, 150, 150), ink=2.5, ink_channels=(1, 0, 1)),
                 "blue on yellow": dict(plate=(60, 210, 220), mask=(120, 120, 120), ink=2.5, ink_channels=(0, 1, 1)),
                 "dark ink on grey": dict(plate=(120, 120, 122), mask=(70, 70, 72), ink=2.0),
                 "light ink on dark": dict(plate=(70, 70, 72), mask=(140, 140, 140), ink=-3.0),
                 "black on black": dict(plate=(16, 16, 16), mask=(9, 9, 9), ink=1.5)}
        for name, look in looks.items():
            m = self.read(e_mm=(0.6, 0.2), **look)
            self.assertIsNotNone(m["centre"], f"{name}: {m['centre_why']}")
            self.assertLess(dist((m["centre"][0] - 0.6, m["centre"][1] - 0.2)), TOL, f"{name}: read as {m['centre']}")
            state, why = ai.judge_spot(m, [], self.cfg)
            self.assertEqual(state, ai.UNKNOWN if name == "black on black" else ai.SEEN, f"{name}: {why}")

    def test_wet_spot_states(self):
        m = self.read(e_mm=(0.2, 0.1), ink=1.2)
        self.assertEqual(ai.judge_spot(m, [], self.cfg)[0], ai.SEEN)
        self.assertLess(m["spot"]["wide_mm"], self.cfg["too_wide_mm"])
        dry = self.read(e_mm=(0.2, 0.1), ink=0)
        self.assertEqual(ai.judge_spot(dry, [], self.cfg)[0], ai.UNKNOWN)          # never seen in this job: can't tell
        self.assertEqual(ai.judge_spot(dry, [1.2], self.cfg)[0], ai.NONE)          # seen before, gone now: no ink
        flood = self.read(e_mm=(0.0, 0.0), ink=3.0, wide_px=16.0)
        self.assertEqual(ai.judge_spot(flood, [], self.cfg)[0], ai.TOO_MUCH)

    def test_too_dark_and_too_bright_are_cannot_tell(self):
        dark = self.read(e_mm=(0.3, 0.3), ink=1.5, plate=(16, 16, 16), mask=(9, 9, 9))
        state, why = ai.judge_spot(dark, [1.2], self.cfg)
        self.assertEqual(state, ai.UNKNOWN)
        self.assertIn("too dark", why)
        bright = self.read(e_mm=(0.3, 0.3), ink=1.5, plate=(255, 255, 255), mask=(150, 150, 150))
        state, why = ai.judge_spot(bright, [1.2], self.cfg)
        self.assertEqual(state, ai.UNKNOWN)
        self.assertIn("too bright", why)

    def test_brush_put_back_differently(self):
        m = self.read(e_mm=(-0.5, 0.3), ink=1.2, tip_shift=(5.0, -2.0))
        self.assertAlmostEqual(m["tip_shift"][0], 5.0, delta=0.6)
        self.assertAlmostEqual(m["tip_shift"][1], -2.0, delta=0.6)
        self.assertLess(dist((m["centre"][0] + 0.5, m["centre"][1] - 0.3)), TOL)
        far = self.read(e_mm=(-0.5, 0.3), ink=1.2, tip_shift=(16.0, 0.0))             # too far: says so, reads nothing
        self.assertIsNone(far["centre"])
        self.assertRegex(far["centre_why"], "moved|not found")

    def test_reference_from_another_plate_is_noticed(self):
        """The nozzle-tip reference was made on a light plate, the job runs on a black one: the tip no longer
        matches, and the reading says to make the reference again instead of guessing."""
        m = self.read(e_mm=(0.4, 0.3), ink=1.5, plate=(16, 16, 16), mask=(9, 9, 9), cal_look={})
        if m["centre"] is None:
            self.assertIn("calibrate", m["centre_why"])
        else:
            self.assertLess(dist((m["centre"][0] - 0.4, m["centre"][1] - 0.3)), TOL)

    def test_no_reference_no_reading(self):
        folder = os.path.join(common.tmp_root(), "gen_noref")
        os.makedirs(folder)
        with open(os.path.join(folder, "job.gcode"), "w") as f:
            f.write(self.gcode)
        fr.synthetic_pass(folder, self.gcode, self.cfg, e_mm=(0.4, 0.0), ink=1.2)
        m = ai.measure_recording(folder, self.cfg, ai.load_calibration(os.path.join(common.tmp_root(), "none.npz")), None)
        self.assertIsNone(m["centre"])
        self.assertIn("reference", m["centre_why"])
        self.assertTrue(m["view_clear"])

    def test_bad_recordings_never_raise(self):
        empty = os.path.join(common.tmp_root(), "gen_empty")
        os.makedirs(empty)
        for folder in (empty, os.path.join(common.tmp_root(), "gen_not_there")):
            m = ai.measure_recording(folder, self.cfg, None, None)
            self.assertIsNone(m["centre"])
            self.assertTrue(m["centre_why"])
        m = self.read(e_mm=(0.0, 0.0), ink=1.2, garbage=True)
        self.assertIsNone(m["centre"])
        self.assertIsNone(m["spot"])

    def test_a_plate_the_tracker_has_never_seen_cannot_move_the_path(self):
        """The trained tracker knows one kind of plate. On the generated plates it may find the opening in the
        wrong place; such a reading must either be right or be marked as not to be acted on."""
        tracker = ai.Tracker()
        if tracker.net is None:
            self.skipTest(f"tracker not loaded: {tracker.problem}")
        used = wrong = 0
        for want in ((0.0, 0.0), (-0.8, 0.35), (0.6, -0.5)):
            m = self.read(cfg=self.base, tracker=tracker, e_mm=want, ink=1.2)
            if m["centre"] is None:
                continue
            off = dist((m["centre"][0] - want[0], m["centre"][1] - want[1]))
            doubt = ai.centre_doubt(m, self.base)
            p = ai.build_proposal(m, {"pass_no": 1, "passes": 3, "total": (0.0, 0.0), "angle": 29, "history": [],
                                      "known_changes": [], "unclog_before": False}, self.base)
            if off > 0.3:
                wrong += 1
                self.assertTrue(doubt, f"{want} read as {m['centre']} by the {m['how']} and trusted")
                self.assertEqual(p["step"], (0.0, 0.0))
            elif not doubt:
                used += 1
        print(f"\n    generated plates, tracker on: {wrong} wrong reading(s), all held back; {used} right and usable", end=" ")


def recordings():
    if not (common.RECORDINGS and os.path.isdir(common.RECORDINGS) and os.path.isfile(common.CALIBRATION)):
        return []
    out = []
    for day in sorted(os.listdir(common.RECORDINGS)):
        d = os.path.join(common.RECORDINGS, day)
        if os.path.isdir(d):
            out += [os.path.join(d, n) for n in sorted(os.listdir(d))
                    if n.endswith("_raster") and os.path.isfile(os.path.join(d, n, "frames.csv"))]
    return out


@unittest.skipUnless(common.have_cv() and common.RECORDINGS, "real recordings not given (SPRAYER_TEST_RECORDINGS)")
class RealRecordings(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = ai.load_settings(os.path.join(common.tmp_root(), "none.json"))[0]
        cls.paths = sorted(recordings())
        if not cls.paths:
            raise unittest.SkipTest("no recordings or no calibration file found")
        cal, tracker = ai.load_calibration(common.CALIBRATION), ai.Tracker()
        cls.m, cls.seconds = {}, []
        for p in cls.paths:
            t = time.time()
            m = ai.measure_recording(p, cls.cfg, cal, tracker)
            cls.seconds.append((time.time() - t) / max(1, len(m["per_layer"])))
            cls.m[os.path.basename(os.path.dirname(p)) + "/" + os.path.basename(p)] = m
        cls.ref = {}
        ref = os.environ.get("SPRAYER_TEST_REFERENCE")
        if ref and os.path.isfile(ref):
            with open(ref) as f:
                cls.ref = json.load(f)["jobs"]

    def test_1_readings_match_the_reference(self):
        if not self.ref:
            self.skipTest("no reference readings given (SPRAYER_TEST_REFERENCE)")
        diffs, missing = [], []
        for job, r in self.ref.items():
            layers = self.m[job]["per_layer"]
            for row in r["layers"]:
                lay = layers[row["layer"] - 1]
                if lay["centre"] is None:
                    missing.append(f"{job} pass {row['layer']}: {lay['centre_why']}")
                    continue
                diffs.append(dist((lay["centre"][0] - row["e"][0], lay["centre"][1] - row["e"][1])))
        self.assertEqual(missing, [])
        self.assertGreaterEqual(len(diffs), 25)
        self.assertLess(max(diffs), 0.05)
        print(f"\n    {len(diffs)} passes: centre within {max(diffs):.3f} mm of the reference (mean {sum(diffs) / len(diffs):.3f})", end=" ")

    def test_2_moving_the_path_moves_the_reading_the_other_way(self):
        """Between some recorded jobs the path was moved by hand. Moving the path centre by +s must lower
        the reading by s: that is the sign the controller's shift relies on."""
        jobs = sorted(self.m)
        pairs = []
        for a, b in zip(jobs, jobs[1:]):
            ca, cb = (self.centre_of(j) for j in (a, b))
            ea, eb = (self.m[j]["per_layer"][0]["centre"] for j in (a, b))
            if ea is None or eb is None or dist((cb[0] - ca[0], cb[1] - ca[1])) < 0.2:
                continue
            dc, de = (cb[0] - ca[0], cb[1] - ca[1]), (eb[0] - ea[0], eb[1] - ea[1])
            pairs.append((dc, de))
            self.assertLess(dist((de[0] + dc[0], de[1] + dc[1])), 0.4, f"{a} -> {b}: path moved {dc}, reading changed {de}")
            self.assertLess(de[0] * dc[0] + de[1] * dc[1], 0)
            # the controller's own step from the first reading, had it been applied: predicted to shrink the error
            step = ai.plan_shift(ea, (0.0, 0.0), self.cfg)["step"]
            if step != (0.0, 0.0):
                self.assertLess(dist((ea[0] - step[0], ea[1] - step[1])), dist(ea))
        self.assertGreaterEqual(len(pairs), 3)
        print(f"\n    {len(pairs)} hand-moved paths: reading changed by minus the move, within 0.4 mm", end=" ")

    def centre_of(self, job):
        with open(os.path.join(common.RECORDINGS, *job.split("/"), "job.gcode")) as f:
            return ai.path_centre(ai.gcode_layers(f.read())[0]["pts"])

    def test_3_wet_spot_fades_in_the_job_that_ran_dry(self):
        """In the last recorded job the wet spot is clear on pass 1 and gone by pass 4."""
        m = self.m[sorted(self.m)[-1]]
        states, known = [], []
        for lay in m["per_layer"]:
            s, _ = ai.judge_spot(lay, known, self.cfg)
            states.append(s)
            if s == ai.SEEN and lay["spot"]:
                known.append(abs(lay["spot"]["change"]))
        self.assertEqual(states[:2], [ai.SEEN, ai.SEEN])
        self.assertIn(states[3], (ai.NONE, ai.UNKNOWN))
        self.assertNotIn(ai.TOO_MUCH, states)
        print(f"\n    last job, pass by pass: {states}", end=" ")

    def test_4_no_normal_pass_is_called_too_much(self):
        for job, m in self.m.items():
            for k, lay in enumerate(m["per_layer"], 1):
                if lay["spot"]:
                    self.assertLess(lay["spot"]["wide_mm"], self.cfg["too_wide_mm"], f"{job} pass {k}")

    def test_5_time_per_pass(self):
        s = sorted(self.seconds)
        print(f"\n    reading one pass on this computer, one thread: {s[0]:.1f} to {s[-1]:.1f} s "
              f"(median {s[len(s) // 2]:.1f} s) over {len(s)} recordings", end=" ")
        self.assertLess(s[-1], 20)


if __name__ == "__main__":
    unittest.main(verbosity=2)
