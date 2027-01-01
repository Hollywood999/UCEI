"""The rules of the AI controller, without pictures, GUI or machine:
limits and signs of the path shift, the lab's trigger-angle / Unclog rules,
the wording of a proposal, and how a recording is matched to a pass."""
import itertools
import json
import math
import os
import re
import sys
import time
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import ai_controller as ai
import common

DEFAULT = ai.load_settings(os.path.join(common.tmp_root(), "none.json"))[0]
# The rules below are tried with the angle limits of the recorded evening (20 to 39 degrees). Since version 2
# the limits of a job come from the operator's own starting angle (job_cfg(), see test_look_rules.py); what
# advise_angle() does with the limits it is given has not changed.
CFG = dict(DEFAULT, angle_min_deg=20, angle_max_deg=39)


class ShiftLimits(unittest.TestCase):
    def test_no_reading_no_move(self):
        for e in (None, (float("nan"), 0.0)):
            self.assertEqual(ai.plan_shift(e, (0, 0), CFG)["step"], (0.0, 0.0))

    def test_dead_band_and_threshold(self):
        self.assertEqual(ai.plan_shift((0.15, 0.10), (0, 0), CFG)["step"], (0.0, 0.0))     # 0.18 mm: centred
        self.assertEqual(ai.plan_shift((0.25, 0.10), (0, 0), CFG)["step"], (0.0, 0.0))     # 0.27 mm: under 0.3
        self.assertNotEqual(ai.plan_shift((0.30, 0.10), (0, 0), CFG)["step"], (0.0, 0.0))  # 0.32 mm: acts

    def test_gain(self):
        sx, sy = ai.plan_shift((0.4, -0.3), (0, 0), CFG)["step"]
        self.assertAlmostEqual(sx, 0.28)
        self.assertAlmostEqual(sy, -0.21)

    def test_step_limit(self):
        p = ai.plan_shift((-2.0, 1.0), (0, 0), CFG)
        self.assertAlmostEqual(math.hypot(*p["step"]), 0.5)
        self.assertLess(p["step"][0], 0)
        self.assertGreater(p["step"][1], 0)
        self.assertTrue(any("per pass" in t for t in p["limited"]))

    def test_total_limit_is_from_the_job_start(self):
        total = (0.0, 0.0)
        for _ in range(6):                       # the same large reading again and again
            p = ai.plan_shift((-3.0, 0.0), total, CFG)
            total = p["total"]
            self.assertLessEqual(math.hypot(*total), 1.0 + 1e-9)
        self.assertAlmostEqual(total[0], -1.0)
        self.assertEqual(p["step"], (0.0, 0.0))
        self.assertIn("total limit", " ".join(p["limited"]))
        # a reading that points back towards the start is still followed
        back = ai.plan_shift((0.6, 0.0), total, CFG)
        self.assertGreater(back["step"][0], 0)

    def test_every_move_brings_the_spray_nearer(self):
        vals = (-2.5, -0.9, -0.35, 0.0, 0.31, 0.8, 1.7)
        for ex, ey, tx, ty in itertools.product(vals, vals, (-0.9, 0.0, 0.6), (-0.5, 0.0, 0.8)):
            p = ai.plan_shift((ex, ey), (tx, ty), CFG)
            sx, sy = p["step"]
            self.assertLessEqual(math.hypot(sx, sy), CFG["max_step_mm"] + 1e-9)
            self.assertLessEqual(math.hypot(*p["total"]), max(CFG["max_total_mm"], math.hypot(tx, ty)) + 1e-9)
            if (sx, sy) != (0.0, 0.0):
                # e is the shift that would centre the spray, so after moving by s the remaining error is e - s
                self.assertLess(math.hypot(ex - sx, ey - sy), math.hypot(ex, ey))
                self.assertGreater(sx * ex + sy * ey, 0)          # never against the reading

    def test_bed_guard_refuses(self):
        p = ai.plan_shift((-0.9, 0.0), (0, 0), CFG, fits=lambda tx, ty: "X -0.5 to 10.0" if tx < 0 else None)
        self.assertEqual(p["step"], (0.0, 0.0))
        self.assertIn("leave the bed", p["why"])

    def test_words_carry_the_machine_signs(self):
        self.assertEqual(ai.direction_words(-0.4, 0.2), "0.40 mm left (X -0.40) and 0.20 mm up (Y +0.20)")
        self.assertEqual(ai.direction_words(0.4, -0.2), "0.40 mm right (X +0.40) and 0.20 mm down (Y -0.20)")
        self.assertEqual(ai.direction_words(0.0, 0.0), "0 mm")


def hist(*items):
    return [{"angle": a, "spot": s, "unclog_before": False} for a, s in items]


class LabRules(unittest.TestCase):
    """wet spot seen = not clogged; no wet spot = first raise the trigger
    angle, then Unclog; too much wet spot is bad too."""

    def test_seen_keeps(self):
        a = ai.advise_angle(hist((29, ai.SEEN)), CFG)
        self.assertEqual((a["action"], a["to"], a["warn"]), ("keep", 29, False))

    def test_no_spot_raises_by_two(self):
        a = ai.advise_angle(hist((29, ai.SEEN), (29, ai.NONE)), CFG)
        self.assertEqual((a["action"], a["to"], a["warn"]), ("raise", 31, True))

    def test_raise_then_unclog(self):
        h = hist((29, ai.SEEN), (29, ai.NONE), (31, ai.NONE), (33, ai.NONE))
        self.assertEqual(ai.advise_angle(h, CFG)["to"], 35)
        a = ai.advise_angle(h + hist((35, ai.NONE)), CFG)            # raised 6 degrees without a spot
        self.assertEqual((a["action"], a["to"]), ("unclog", 29))

    def test_upper_limit(self):
        a = ai.advise_angle(hist((38, ai.SEEN), (38, ai.NONE)), CFG)
        self.assertEqual((a["action"], a["to"]), ("raise", 39))
        a = ai.advise_angle(hist((38, ai.SEEN), (38, ai.NONE), (39, ai.NONE)), CFG)
        self.assertEqual(a["action"], "unclog")
        for start in range(20, 40):
            h = hist((start, ai.SEEN))
            ang = start
            for _ in range(8):
                h += hist((ang, ai.NONE))
                a = ai.advise_angle(h, CFG)
                if a["action"] != "raise":
                    break
                self.assertEqual(a["to"] - ang, 2 if ang + 2 <= min(39, start + 6) else min(39, start + 6) - ang)
                ang = a["to"]
                self.assertTrue(20 <= ang <= 39)
            self.assertEqual(a["action"], "unclog")

    def test_too_much_lowers(self):
        a = ai.advise_angle(hist((29, ai.TOO_MUCH)), CFG)
        self.assertEqual((a["action"], a["to"]), ("lower", 27))
        a = ai.advise_angle(hist((20, ai.TOO_MUCH)), CFG)
        self.assertEqual((a["action"], a["warn"]), ("keep", True))

    def test_cannot_tell_never_guesses(self):
        a = ai.advise_angle(hist((29, ai.SEEN), (29, ai.UNKNOWN)), CFG)
        self.assertEqual((a["action"], a["to"], a["warn"]), ("keep", 29, True))

    def test_returns_to_the_last_good_angle_after_unclog(self):
        h = hist((29, ai.SEEN), (29, ai.NONE), (31, ai.NONE), (33, ai.NONE), (35, ai.NONE))
        self.assertEqual(ai.advise_angle(h, CFG)["to"], 29)


def reading(centre=(0.0, 0.0), z=20.0, change=-1.0, sd=0.05, wide=2.0, how="tracker", cc=0.1, level=170, view=True,
            wide_z=5.0):
    spot = None if z is None else {"z": z, "change": change, "sd": sd, "width_mm": 2.4, "wide_mm": wide, "wide_z": wide_z,
                                    "level": level, "clipped": 0.0}
    return {"path": "x", "centre": centre, "centre_why": "" if centre else "glare", "centre_se": 0.05, "spot": spot,
            "spot_why": "" if spot else "glare", "view_clear": view, "pictures": (28, 28), "angle": 29.0, "how": how,
            "tip_shift": (0, 0, 1.0), "fit_rms_px": 1.0, "start_delay_s": 0.2, "cross_check_mm": cc, "seconds": 1.0}


def job(k=1, n=4, total=(0.0, 0.0), angle=29, history=(), known=()):
    return {"pass_no": k, "passes": n, "total": total, "angle": angle, "history": list(history),
            "known_changes": list(known), "unclog_before": False}


class Proposals(unittest.TestCase):
    def test_shift_text_has_numbers_and_signs(self):
        p = ai.build_proposal(reading(centre=(-0.6, 0.3)), job(), CFG)
        self.assertTrue(p["changes"])
        self.assertAlmostEqual(p["step"][0], -0.42)
        self.assertAlmostEqual(p["step"][1], 0.21)
        self.assertIn("0.42 mm left (X -0.42) and 0.21 mm up (Y +0.21)", p["wants"])
        self.assertIn("70 %", p["why"])
        self.assertEqual(p["warn"], "")
        text = " ".join(t for _, t in ai.proposal_lines(p))
        for word in ("Wet spot: seen", "Centre:", "View: clear", "28 of 28"):
            self.assertIn(word, text)

    def test_no_ink_is_never_just_continue(self):
        """Whatever else is read, a pass without confirmed ink carries a warning."""
        for centre, z, known, view in itertools.product(((0, 0), (-0.8, 0.2), None), (0.5, None), ((), (1.0,)), (True, False)):
            p = ai.build_proposal(reading(centre=centre, z=z, view=view), job(known=known, history=hist((29, ai.SEEN)) if known else ()), CFG)
            self.assertIn(p["spot"], (ai.NONE, ai.UNKNOWN))
            self.assertTrue(p["warn"], f"no warning for {centre} {z} {known}")
            self.assertIn("pump", p["warn"])
            rows = dict(ai.proposal_lines(p))
            self.assertIn("warn", rows)

    def test_no_ink_after_ink_proposes_the_angle(self):
        p = ai.build_proposal(reading(z=0.8), job(k=2, known=(1.0,), history=hist((29, ai.SEEN))), CFG)
        self.assertEqual(p["spot"], ai.NONE)
        self.assertEqual((p["angle_from"], p["angle_to"], p["unclog"]), (29, 31, False))
        self.assertIn("raise the trigger angle from 29 to 31 degrees", p["wants"].lower())

    def test_unclog_after_the_raises(self):
        h = hist((29, ai.SEEN), (29, ai.NONE), (31, ai.NONE), (33, ai.NONE))
        p = ai.build_proposal(reading(z=0.8), job(k=5, n=8, angle=35, known=(1.0,), history=h), CFG)
        self.assertTrue(p["unclog"])
        self.assertEqual(p["angle_to"], 29)
        self.assertTrue(p["wants"].startswith("Run Unclog before the next pass"))

    def test_same_colour_is_cannot_tell_not_a_clog(self):
        p = ai.build_proposal(reading(z=0.8), job(), CFG)            # nothing seen, and nothing ever seen before
        self.assertEqual(p["spot"], ai.UNKNOWN)
        self.assertEqual(p["angle_to"], 29)
        self.assertFalse(p["unclog"])
        self.assertIn("same colour", " ".join(p["saw"]))

    def test_too_dark_or_clipped_is_cannot_tell(self):
        for level in (12, 252):
            p = ai.build_proposal(reading(level=level), job(), CFG)
            self.assertEqual(p["spot"], ai.UNKNOWN)

    def test_too_much(self):
        p = ai.build_proposal(reading(wide=8.0, wide_z=40.0), job(), CFG)
        self.assertEqual(p["spot"], ai.TOO_MUCH)
        self.assertEqual(p["angle_to"], 27)
        # a wide patch that barely stands out of the noise (plate texture) is not "too much ink"
        p = ai.build_proposal(reading(wide=8.0, wide_z=8.0, z=1.0), job(known=(1.0,), history=hist((29, ai.SEEN))), CFG)
        self.assertEqual(p["spot"], ai.NONE)

    def test_doubtful_centre_is_shown_but_not_used(self):
        for kw in (dict(how="tracker", cc=None), dict(how="tracker", cc=0.9), dict(how="circle finder", cc=None)):
            p = ai.build_proposal(reading(centre=(-0.9, 0.0), **kw), job(), CFG)
            self.assertEqual(p["step"], (0.0, 0.0), kw)
            self.assertIn("not used to move the path", " ".join(p["saw"]))
            self.assertIn("0.90 mm off the middle", " ".join(p["saw"]))      # how far, but no direction to act on
            self.assertNotIn("0.90 mm left", " ".join(p["saw"]))
            self.assertEqual(tuple(p["centre"]), (-0.9, 0.0))                  # the reading itself is kept for the log
        p = ai.build_proposal(reading(centre=(-0.9, 0.0), how="tracker", cc=0.3), job(), CFG)
        self.assertNotEqual(p["step"], (0.0, 0.0))

    def test_last_pass_has_nothing_to_approve(self):
        p = ai.build_proposal(reading(centre=(-0.9, 0.0)), job(k=4, n=4), CFG)
        self.assertTrue(p["last"])
        self.assertFalse(p["changes"])
        self.assertEqual(p["step"], (0.0, 0.0))

    def test_bed_guard_in_the_proposal(self):
        p = ai.build_proposal(reading(centre=(-0.9, 0.0)), job(), CFG, fits=lambda tx, ty: "X -0.4 to 13.0, Y 95.0 to 105.0 mm")
        self.assertEqual(p["step"], (0.0, 0.0))
        self.assertIn("leave the bed", p["why"])


class Passes(unittest.TestCase):
    def test_split_and_shift(self):
        a, b, c = [(0, 0), (1, 0)], [(1, 1), (0, 1)], [(0, 2), (1, 2)]
        paths = [a, b, "DWELL", a, b, "DWELL", a, b]
        self.assertEqual(ai.split_passes(paths, 1), [[a, b], [a, b], [a, b]])
        iso = [a, "DWELL", b, "DWELL", a, "DWELL", b]              # a pattern with its own pause inside each pass
        self.assertEqual(ai.split_passes(iso, 2), [[a, "DWELL", b], [a, "DWELL", b]])
        moved = ai.shifted_paths([a, "DWELL", c], 0.25, -0.5)
        self.assertEqual(moved, [[(0.25, -0.5), (1.25, -0.5)], "DWELL", [(0.25, 1.5), (1.25, 1.5)]])
        self.assertEqual(a, [(0, 0), (1, 0)])                       # the original is untouched


class Matching(unittest.TestCase):
    def setUp(self):
        self.root = os.path.join(common.tmp_root(), f"match_{id(self)}")
        self.day = time.strftime("%Y-%m-%d")

    def make(self, name, start, gcode="G1 X1\n", run_file=None, final=True):
        d = os.path.join(self.root, self.day, name)
        os.makedirs(os.path.join(d, "frames"))
        with open(os.path.join(d, "frames.csv"), "w") as f:
            f.write("file,kind,epoch,trigger_angle\n")
        with open(os.path.join(d, "job.gcode"), "w") as f:
            f.write(gcode)
        meta = {"recorder_start_epoch": start}
        if run_file:
            meta["spray_log_run_file"] = run_file
        if final:
            meta["final_state"] = "operational"
        with open(os.path.join(d, "meta.json"), "w") as f:
            json.dump(meta, f)
        return d

    def test_time_window_and_job_file(self):
        now = time.time()
        old = self.make("10-00-00_raster", now - 500)
        mine = self.make("10-08-00_raster", now - 20, gcode="G1 X2\n")
        unclog = self.make("10-08-10_unclog", now - 12, gcode="M280 P0 S40\n")
        self.assertEqual(ai.match_recording(self.root, now - 25, now - 5, 8.0, None, "G1 X2\r\n")[0], mine)
        self.assertEqual(ai.match_recording(self.root, now - 25, now - 5, 8.0, None, None)[0], unclog)   # newest in the window
        path, words = ai.match_recording(self.root, now - 200, now - 100, 8.0, None, "G1 X2\n")
        self.assertIsNone(path)
        self.assertIn("no recording", words)
        self.assertTrue(ai.recording_finished(mine))
        self.assertNotEqual(old, mine)

    def test_a_folder_already_read_is_never_taken_again(self):
        """Version 2: the look ends a few seconds before pass 1 starts. When the recording of pass 1 is
        missing, the folder of the look (already read) must not be taken for it."""
        now = time.time()
        look = self.make("10-30-00_raster", now - 14, gcode="G4 S6\n")
        self.assertEqual(ai.match_recording(self.root, now - 8, now, 8.0, None, "G1 X2\n")[0], look)       # by time alone
        path, words = ai.match_recording(self.root, now - 8, now, 8.0, None, "G1 X2\n", exclude=(look,))
        self.assertIsNone(path)
        self.assertIn("no recording", words)
        run = f"/somewhere/SprayLogs/{self.day}/10-30-00.csv"
        named = self.make("10-30-20_raster", now - 6, run_file=run)
        self.assertIsNone(ai.match_recording(self.root, now - 8, now, 8.0, os.path.join("x", "SprayLogs", self.day, "10-30-00.csv"),
                                             None, exclude=(look, named))[0])

    def test_run_log_name_wins(self):
        now = time.time()
        a = self.make("11-00-00_raster", now - 30, run_file=f"/somewhere/SprayLogs/{self.day}/11-00-00.csv")
        self.make("11-00-20_raster", now - 10, run_file=f"/somewhere/SprayLogs/{self.day}/11-00-19.csv")
        got = ai.match_recording(self.root, now - 12, now, 2.0, os.path.join("x", "SprayLogs", self.day, "11-00-00.csv"), None)[0]
        self.assertEqual(got, a)

    def test_missing_folder_and_unfinished(self):
        path, words = ai.match_recording(os.path.join(self.root, "nope"), 0, 1, 8.0)
        self.assertIsNone(path)
        self.assertIn("does not exist", words)
        d = self.make("12-00-00_raster", time.time(), final=False)
        self.assertFalse(ai.recording_finished(d))


ON = {"pump": True}
VOLUME = re.compile(r"\u00b5|\bu[lL]\b|\bm[lL]\b|microlit|millilit|mm3|\bcc\b", re.IGNORECASE)


class Ink(unittest.TestCase):
    """The INK row counts passes. It never shows a volume: the program's pump volumes are known to be
    incorrect, so the AI controller reads none and works none out."""

    def test_wording(self):
        S, N, U = ai.SEEN, ai.NONE, ai.UNKNOWN
        self.assertEqual(ai.ink_line(ON, [S, S], 2, False),
                         "2 passes sprayed so far, the last one with a wet spot seen. Pass 3 spends ink again.")
        self.assertEqual(ai.ink_line(ON, [S], 1, False), "1 pass sprayed so far, with a wet spot seen. Pass 2 spends ink again.")
        self.assertEqual(ai.ink_line(ON, [S, S, N], 3, False),
                         "3 passes sprayed so far, the last 1 with no wet spot seen. Pass 4 spends ink again.")
        self.assertEqual(ai.ink_line(ON, [S, N, N], 3, False),
                         "3 passes sprayed so far, the last 2 with no wet spot seen. Pass 4 spends ink again.")
        self.assertIn("the last one with a faint wet spot.", ai.ink_line(ON, [S, ai.FAINT], 2, False))
        self.assertIn("the last one with too large a wet spot.", ai.ink_line(ON, [S, ai.TOO_MUCH], 2, False))
        last = ai.ink_line(ON, [S, S, N, N, N], 5, True)
        self.assertEqual(last, "5 passes sprayed so far, the last 3 with no wet spot seen.")
        self.assertEqual(ai.ink_line(None, [S], 1, False), "")

    def test_passes_that_could_not_be_judged(self):
        S, N, U = ai.SEEN, ai.NONE, ai.UNKNOWN
        self.assertEqual(ai.ink_line(ON, [U], 1, False),
                         "1 pass sprayed so far, with no wet spot confirmed (can't tell). Pass 2 spends ink again.")
        self.assertIn("2 passes sprayed so far, all with no wet spot confirmed (can't tell).", ai.ink_line(ON, [U, U], 2, False))
        self.assertIn("3 passes sprayed so far, the last 1 with no wet spot confirmed (can't tell).",
                      ai.ink_line(ON, [S, S, U], 3, False))
        self.assertIn("4 passes sprayed so far, the last 3 with no wet spot confirmed (2 with none seen, 1 can't tell).",
                      ai.ink_line(ON, [S, N, U, N], 4, False))
        self.assertEqual(ai.dry_run([S, N, U, N]), (3, 2))
        self.assertEqual(ai.dry_run([N, S]), (0, 0))
        self.assertEqual(ai.dry_run([]), (0, 0))

    def test_pump_switched_off(self):
        """The row names it and claims nothing about ink (the present program has no such switch)."""
        off = {"pump": False}
        self.assertEqual(ai.ink_line(off, [ai.UNKNOWN, ai.UNKNOWN], 2, False),
                         "2 passes run so far; the pump is switched off in the program for this job.")
        self.assertNotIn("spends ink", ai.ink_line(off, [ai.UNKNOWN], 1, False, True))
        self.assertIn("the pump is switched off", ai.ink_after_unclog(off, [ai.UNKNOWN], 1))
        self.assertEqual(ai.ink_summary(off, [ai.UNKNOWN], 1, 3),
                         "1 of 3 passes run; the pump is switched off in the program for this job.")

    def test_unclog(self):
        S, N = ai.SEEN, ai.NONE
        before = ai.ink_line(ON, [S, N, N, N, N], 5, False, True)
        self.assertEqual(before, "5 passes sprayed so far, the last 4 with no wet spot seen. Unclog has no pump move in its "
                                 "file; pass 6 after it spends ink again.")
        self.assertNotIn("Unclog", ai.ink_line(ON, [S, N], 2, False))
        after = ai.ink_after_unclog(ON, [S, N, N, N, N], 5)
        self.assertEqual(after, "5 passes sprayed so far, the last 4 with no wet spot seen. Unclog was run (no pump move in "
                                "its file). Pass 6 spends ink again.")

    def test_end_of_a_job(self):
        S, N = ai.SEEN, ai.NONE
        self.assertEqual(ai.ink_summary(ON, [S, S, N], 3, 5),
                         "3 of 5 passes sprayed, the last 1 with no wet spot seen. The 2 passes not run spent no ink.")
        self.assertEqual(ai.ink_summary(ON, [S, S, S, S, S], 5, 5), "5 of 5 passes sprayed, the last one with a wet spot seen.")
        self.assertEqual(ai.ink_summary(ON, [], 0, 3), "0 of 3 passes sprayed. The 3 passes not run spent no ink.")
        self.assertEqual(ai.ink_summary(ON, [S], 1, 1), "1 of 1 pass sprayed, with a wet spot seen.")
        # a pass that had begun and did not finish may have sprayed; it is not counted as sprayed or as not run
        cut = ai.ink_summary(dict(ON, cut=True), [S, S], 2, 4)
        self.assertEqual(cut, "2 of 4 passes sprayed, the last one with a wet spot seen. Pass 3 was cut short: it may have "
                              "spent part of its ink. The 1 pass not run spent no ink.")
        self.assertNotIn("not run", ai.ink_summary(dict(ON, cut=True), [S, S], 2, 3))
        # the job ended while the last pass's pictures were still being read
        self.assertEqual(ai.ink_summary(ON, [S], 2, 4), "2 of 4 passes sprayed, the last one not read. "
                                                        "The 2 passes not run spent no ink.")

    def test_no_volume_in_any_text(self):
        """No unit of volume, and no digit followed by one, in any INK row or card line."""
        S, N, U = ai.SEEN, ai.NONE, ai.UNKNOWN
        texts = []
        for spots in ([S], [S, N], [S, N, N], [U], [U, U], [S, U, N], [S, ai.FAINT], [S, ai.TOO_MUCH]):
            for ink in (ON, {"pump": False}):
                k = len(spots)
                texts += [ai.ink_line(ink, spots, k, False), ai.ink_line(ink, spots, k, True),
                          ai.ink_line(ink, spots, k, False, True), ai.ink_after_unclog(ink, spots, k),
                          ai.ink_summary(ink, spots, k, k + 2), ai.ink_summary(dict(ink, cut=True), spots, k, k + 2)]
        for z, known, history in ((1.0, (), ()), (0.8, (1.0,), hist((29, S))), (0.8, (1.0,), hist((29, S), (35, N), (35, N)))):
            p = ai.build_proposal(reading(z=z), dict(job(k=len(history) + 1, known=known, history=history), ink=ON), CFG)
            texts += [text for _, text in ai.proposal_lines(p)]
        self.assertGreater(len(texts), 90)
        for t in texts:
            self.assertIsNone(VOLUME.search(t), t)

    def test_the_program_reads_no_pump_or_syringe_amount(self):
        """Of everything the host knows about the pump and the syringe, the AI controller asks one thing:
        whether the pump is switched on. No setting, calculation, log column or unit of volume is named."""
        with open(ai.__file__, encoding="utf-8") as f:
            source = f.read()
        asked = set(re.findall(r"\bH\.(\w*(?:pump|syringe)\w*)", source, re.IGNORECASE))
        self.assertEqual(asked, {"PUMP_ENABLED_VAR"})
        for word in ("pump_params", "pump_ratios", "mm_per_ml", "pump_volume", "pump_flow", "pumpflow", "PUMP_FLOW",
                     "PUMP_ML", "PUMP_MODE", "syringe_", "SYRINGE", "\u00b5", "\\u00b5", "microlit", "millilit"):
            self.assertNotIn(word, source, word)
        self.assertIsNone(re.search(r"\b[um]L\b|_ml\b", source))
        for gone in ("gcode_pump_mm", "ul_words"):
            self.assertFalse(hasattr(ai, gone), gone)

    def test_the_card_has_the_row_right_after_the_warning(self):
        p = ai.build_proposal(reading(z=0.8), dict(job(k=2, known=(1.0,), history=hist((29, ai.SEEN))), ink=ON), CFG)
        self.assertEqual(p["spot"], ai.NONE)
        self.assertEqual([kind for kind, _ in ai.proposal_lines(p)][:3], ["head", "warn", "ink"])
        self.assertEqual(p["ink"], "2 passes sprayed so far, the last 1 with no wet spot seen. Pass 3 spends ink again.")
        p = ai.build_proposal(reading(centre=(0.0, 0.0)), dict(job(), ink=ON), CFG)
        self.assertEqual([kind for kind, _ in ai.proposal_lines(p)][:2], ["head", "ink"])
        self.assertIn("with a wet spot seen", p["ink"])
        p = ai.build_proposal(reading(centre=(0.0, 0.0)), job(), CFG)           # no `ink` given: no row
        self.assertNotIn("ink", [kind for kind, _ in ai.proposal_lines(p)])

    def test_dry_passes_before_unclog_is_proposed(self):
        """What the lab's order (raise the angle, then Unclog) can cost at worst when every raise is approved:
        with the standard settings four dry passes are run, each spraying a whole pass, before Unclog
        is proposed. This test only counts them; it changes no rule."""
        def dry_passes(start):
            history, angle, n = hist((start, ai.SEEN)), start, 0
            while True:
                history = history + hist((angle, ai.NONE))
                n += 1
                a = ai.advise_angle(history, CFG)
                if a["action"] == "unclog":
                    return n, [h["angle"] for h in history[1:]]
                self.assertEqual(a["action"], "raise")
                angle = a["to"]
        self.assertEqual(dry_passes(29), (4, [29, 31, 33, 35]))
        self.assertEqual(dry_passes(37), (2, [37, 39]))              # the upper limit of 39 degrees comes first


class Settings(unittest.TestCase):
    def test_damaged_config_is_ignored(self):
        p = os.path.join(common.tmp_root(), "bad_config.json")
        with open(p, "w") as f:
            f.write("{not json")
        cfg, note = ai.load_settings(p)
        self.assertEqual(cfg["gain"], 0.7)
        self.assertIn("could not be read", note)

    def test_defaults_are_the_agreed_numbers(self):
        self.assertEqual((CFG["gain"], CFG["dead_band_mm"], CFG["act_above_mm"], CFG["max_step_mm"], CFG["max_total_mm"]),
                         (0.7, 0.2, 0.3, 0.5, 1.0))
        # version 2: no fixed angle range any more; the AI stays within 6 degrees of the operator's start
        self.assertEqual((DEFAULT["angle_step_deg"], DEFAULT["angle_above_start_deg"], DEFAULT["angle_below_start_deg"],
                          DEFAULT["angle_min_deg"], DEFAULT["angle_max_deg"]), (2, 6, 6, None, None))
        self.assertEqual((DEFAULT["max_look_shift_mm"], DEFAULT["look_proven_mm"], DEFAULT["look_agree_mm"],
                          DEFAULT["opening_mm"], DEFAULT["opening_tol"], DEFAULT["aim_offset_mm"]),
                         (15.0, 2.0, 0.5, 12.3, 0.08, [0.0, 0.0]))


if __name__ == "__main__":
    unittest.main(verbosity=2)
