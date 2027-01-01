"""Version 2: the look, on pictures.

  * FarShiftSimulated -- SIMULATED pictures (look_scene.py): the mold plate
    is moved behind the fixed camera side, in every direction up to the
    limit, turned, in other light, with other inks and samples. Each case
    goes through the looks of a job (one from the work home and, for a mold
    seen from further off, one more from closer). Counted: found (the mold
    middle the job would use is within 0.3 mm of the true one), refused
    (nothing is sprayed) and wrong (the job would go on with a middle
    further off). Wrong must be 0. No recorded picture of a mold moved that
    far exists, so this says that the look refuses rather than guesses; how
    often it FINDS a far mold on the machine only the machine can show.
  * LookRecordings -- whole generated recordings of a look, read by the same
    code that reads the real ones: what counts as a still picture, the
    refusals, the geometry (the same mold seen from three head positions).
  * RealPictures -- the recordings of the machine (not in the repository;
    skipped unless SPRAYER_TEST_RECORDINGS and SPRAYER_TEST_CALIBRATION are
    set): the mold middle read from the still pictures of every pause
    between passes and of every job start, against the middle the path fit
    of the pass reading gives; and every picture taken at machine home or
    during Unclog, none of which may show a mold.
"""
import csv
import math
import os
import shutil
import sys
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import common

if common.have_cv():
    import numpy as np
    import cv2
    import ai_controller as ai
    import look_scene
    import fake_recorder as fr

AIR_ON, AIR_OFF = "M106 P0 S255", "M107 P0"
WRONG_MM = 0.5          # real pictures: further than this from the path fit = wrong


def settings(**more):
    return dict(ai.load_settings(os.path.join(common.tmp_root(), "none.json"))[0], use_tracker=False, **more)


@unittest.skipUnless(common.have_cv(), "needs OpenCV")
class FarShiftSimulated(unittest.TestCase):
    """SIMULATED. The work home is where the job expects to see the mold as in the recorded views; the mold
    really lies up to 14.5 mm away from there (the limit is 15 mm), in 8 directions. Each case goes through what a job does: one look
    from the work home and, when the mold is seen further than 2 mm from the checked view, one more look from
    closer, which has to agree with the first within 0.5 mm."""
    PLACES = [(0.0, 0.0)] + [(d * math.cos(math.radians(a)), d * math.sin(math.radians(a)))
                             for d in (3.0, 7.0, 11.0, 14.5) for a in range(0, 360, 45)]
    table = []

    @classmethod
    def setUpClass(cls):
        cls.cfg = settings()
        cls.A = np.array(cls.cfg["map_px_per_mm"], float)
        cls.Ai = np.linalg.inv(cls.A)
        cls.scale = math.sqrt(abs(np.linalg.det(cls.A)))
        cls.head = (100.0, 100.0)
        vx, vy = cls.cfg["look_view_mm"]
        cls.expect = (cls.head[0] + vx, cls.head[1] + vy)
        cls.rng = np.random.default_rng(7)
        cls.table = []
        cls.homes = {}

    @classmethod
    def tearDownClass(cls):
        if cls.table:
            print("\nSIMULATED pictures, mold moved up to 14.5 mm (33 places per case).")
            print("  After the whole procedure: found / refused / wrong (more than 0.3 mm off), largest error found;")
            print("  and the first look alone: largest error, with the whole rim in view and with a part of it hidden.")
            for name, f, r, w, worst, first_clear, first_part, again in cls.table:
                print(f"  {name:50s} {f:2d} / {r:2d} / {w:d}   {worst:.2f} mm   first look {first_clear:.2f} / "
                      f"{first_part:.2f} mm" + (f"   (closer look disagreed: {again})" if again else ""))

    def look(self, mold, head=None, expect=None, stills=2, tip_shift=(0.0, 0.0), **scene):
        """One look at a generated view, worked out the way read_look() does it. Returns the look (as
        read_look() gives it), how far it is off the truth (mm), and whether the whole rim was in view."""
        cfg = self.cfg
        head = self.head if head is None else head
        expect = self.expect if expect is None else expect
        p = look_scene.opening_pixel(cfg, head, mold, tip_shift)
        base = look_scene.look_scene(cfg, p, tip_shift=tip_shift, **scene)
        grays = [cv2.cvtColor(look_scene.shoot(base, self.rng), cv2.COLOR_BGR2GRAY) for _ in range(stills)]
        bed = {k: v for k, v in scene.items() if k in ("bed", "bright", "tilt", "shadow")}
        key = repr((sorted(bed.items()), tip_shift))
        if key not in self.homes:          # the picture taken at machine home: the bed, no mold
            self.homes[key] = cv2.cvtColor(look_scene.shoot(look_scene.look_scene(cfg, None, seed=900, tip_shift=tip_shift,
                                                                                  **bed), self.rng), cv2.COLOR_BGR2GRAY)
        valid = ai.camera_part_mask(grays[0].shape, cfg["camera_part"], tip_shift)
        expect_px = look_scene.opening_pixel(cfg, head, expect, tip_shift)
        r0 = float(cfg["opening_mm"]) / 2.0 * self.scale
        f = ai.find_opening(grays, expect_px, (float(cfg["max_look_shift_mm"]) + 2.0) * self.scale, r0,
                            float(cfg["opening_tol"]), valid, float(cfg["look_agree_mm"]) * self.scale, self.homes[key])
        # is the whole rim in view (not behind the camera side, inside the picture)?
        th = np.linspace(0, 2 * math.pi, 90, endpoint=False)
        rx = np.round(p[0] + (r0 + 4) * np.cos(th)).astype(int)
        ry = np.round(p[1] + (r0 + 4) * np.sin(th)).astype(int)
        H, W = valid.shape
        inside = (rx >= 0) & (rx < W) & (ry >= 0) & (ry < H)
        clear = bool(inside.all() and valid[ry[inside], rx[inside]].all())
        if not f["found"]:
            return ai.no_look(f["why"]), None, clear
        x0, y0 = cfg["crop"][:2]
        at = np.array(cfg["spot_px"], float) + np.array(tip_shift, float) + (x0, y0)
        view = self.Ai @ (at - np.array(f["c"]))
        look = {"found": True, "why": "", "mold": (head[0] + view[0], head[1] + view[1]), "head": tuple(head),
                "view": (float(view[0]), float(view[1])), "opening_mm": 2.0 * f["r"] / self.scale,
                "apart_mm": f["apart_px"] / self.scale, "pictures": f["pictures"]}
        return look, math.hypot(look["mold"][0] - mold[0], look["mold"][1] - mold[1]), clear

    def job(self, mold, **scene):
        """The looks of one job. Returns (outcome, error of the mold middle the job would use, error of the
        first look, whether the first view showed the whole rim); outcome is "found", "refused" (mold not
        found, nothing sprayed) or "asked again" (the closer look did not agree: a new card, nothing sprayed)."""
        first, err1, clear = self.look(mold, **scene)
        if not first["found"]:
            self.assertTrue(first["why"])                      # a refusal always says why
            return "refused", None, None, clear
        plan = ai.plan_look(first, self.head, self.cfg["look_view_mm"], 3.25, 3.5, self.cfg)
        if plan["problem"]:
            return "refused", None, err1, clear
        if plan["closer"] is None:
            return "found", err1, err1, clear
        second, err2, _ = self.look(mold, head=plan["closer"], expect=first["mold"], **scene)
        if not second["found"]:
            return "refused", None, err1, clear
        if math.hypot(second["mold"][0] - first["mold"][0], second["mold"][1] - first["mold"][1]) \
                > float(self.cfg["look_agree_mm"]):
            return "asked again", None, err1, clear
        again = ai.plan_look(second, self.head, self.cfg["look_view_mm"], 3.25, 3.5, self.cfg)
        self.assertIsNone(again["closer"])                     # one closer look is enough
        return "found", err2, err1, clear

    def sweep(self, name, must_find_clear=True, **scene):
        found = refused = wrong = again = 0
        worst, first = 0.0, {True: 0.0, False: 0.0}
        missed = []
        for dx, dy in self.PLACES:
            outcome, err, err1, clear = self.job((self.expect[0] + dx, self.expect[1] + dy), **scene)
            if err1 is not None:
                first[clear] = max(first[clear], err1)
            if outcome == "found" and err > 0.3:
                wrong += 1
            elif outcome == "found":
                found += 1
                worst = max(worst, err)
            else:
                refused += 1
                again += outcome == "asked again"
                if clear:
                    missed.append((round(dx, 1), round(dy, 1), outcome))
        type(self).table.append((name, found, refused, wrong, worst, first[True], first[False], again))
        self.assertEqual(wrong, 0, f"{name}: the mold was put in the wrong place {wrong} time(s)")
        self.assertLess(first[True], 0.3, f"{name}: first look with the whole rim in view")
        self.assertLess(first[False], 1.0, f"{name}: first look with a part of the rim hidden")
        if must_find_clear:
            self.assertEqual(missed, [], f"{name}: not found although the whole rim was in view")
            self.assertGreaterEqual(found, 20, name)
        return found, refused, wrong, worst

    # ---------- the mold moved, in different conditions ----------
    def test_plain_plate(self):
        found, refused, wrong, worst = self.sweep("grey sample in a grey plate")
        self.assertLess(worst, 0.15)
        self.assertGreater(refused, 0)           # behind the brush the opening cannot be seen: refused, not guessed

    def test_plate_turned_with_its_edges_and_other_round_things(self):
        extras = ((-19.0, 8.0, 4.0, (40, 40, 42)), (21.0, -13.0, 8.0, (30, 32, 30)), (10.0, 21.0, 20.0, (150, 152, 150)),
                  (-9.0, -19.0, 14.5, (60, 62, 60)), (24.0, 12.0, 10.4, (200, 200, 200)))
        for angle in (35.0, -70.0):
            self.sweep(f"plate turned {angle:+.0f} deg, its edges, 5 other round things", must_find_clear=False,
                       rotate_deg=angle, plate_mm=(95.0, 75.0), plate_centre_mm=(9.0, -6.0), extras=extras)

    def test_dim_and_strong_light(self):
        self.sweep("dim light (45 %), changing across the picture", bright=0.45, tilt=0.3)
        self.sweep("strong light (145 %, sample clipped to white)", bright=1.45, tilt=-0.25)

    def test_green_ink_on_a_white_sample(self):
        self.sweep("green ink on a white sample", plate=(150, 150, 150), sample=(236, 238, 236), wall=(110, 110, 110),
                   ink=(35.0, (1, 0, 1), 16.0))

    def test_white_opening_in_a_light_plate(self):
        self.sweep("white, unsprayed sample in a light plate", plate=(200, 200, 198), sample=(250, 250, 250),
                   wall=(150, 150, 150))

    def test_covered_grey_sample(self):
        # sample and plate almost the same grey: the rim is only a faint line. Refusing is fine; guessing is not.
        self.sweep("covered sample, the grey of the plate", must_find_clear=False, plate=(118, 120, 116),
                   sample=(114, 116, 112), wall=(106, 108, 104))

    def test_black_on_black(self):
        self.sweep("black sample in a black plate", must_find_clear=False, plate=(16, 16, 16), sample=(9, 9, 9), wall=(5, 5, 5))

    def test_opening_drawn_through_the_camera_map(self):
        # a circle on the plate is a slight ellipse in the picture (the two axes of the map differ by 5 %)
        self.sweep("opening drawn through the camera map", must_find_clear=False, true_map=True)

    def test_brush_put_back_differently(self):
        self.sweep("camera side 4 px right, 3 px up", tip_shift=(4.0, -3.0))

    def test_mold_beyond_the_limit_is_seen_but_not_followed(self):
        for dx, dy in ((15.6, 0.0), (0.0, 15.6), (11.2, -11.2)):
            mold = (self.expect[0] + dx, self.expect[1] + dy)
            look, err, clear = self.look(mold)
            self.assertTrue(look["found"], (dx, dy))
            plan = ai.plan_look(look, self.head, self.cfg["look_view_mm"], 3.25, 3.5, self.cfg)
            self.assertIn("further than the 15 mm a look may follow", plan["problem"])
            self.assertIsNone(plan["closer"])
            self.assertEqual(self.job(mold)[0], "refused")
        look, err, clear = self.look((self.expect[0] + 19.0, self.expect[1]))       # outside the part that is looked at
        self.assertFalse(look["found"])

    # ---------- things that are not the mold ----------
    def test_an_opening_of_another_size_is_not_the_mold(self):
        for size in (9.5, 10.6, 14.0, 15.5):
            for dx, dy in ((0.0, 0.0), (5.0, 3.0)):
                look, err, clear = self.look((self.expect[0] + dx, self.expect[1] + dy), opening_mm=size)
                self.assertTrue(clear)
                self.assertFalse(look["found"], f"{size} mm opening taken for the mold")
        look, err, clear = self.look(self.expect, opening_mm=12.25)
        self.assertTrue(look["found"])

    def test_two_openings_alike_are_refused(self):
        """Two openings of the mold's size in view: which one is the mold is not clear, so neither is taken.
        Also when the two touch, or lie so close that neither looks like a clean circle."""
        look, err, clear = self.look((self.expect[0] + 5.0, self.expect[1] - 7.0), extras=((0.0, 16.0, 12.25, None),))
        self.assertFalse(look["found"])
        self.assertIn("2 round openings of the mold's size are in view", look["why"])
        look, err, clear = self.look((self.expect[0] + 4.0, self.expect[1]), extras=((-2.0, 12.0, 12.25, None),))
        self.assertFalse(look["found"])
        self.assertIn("2 round openings of the mold's size are in view", look["why"])
        for near in ((2.0, -13.0), (8.0, 10.0), (-2.0, 12.6), (10.0, 9.0)):
            look, err, clear = self.look((self.expect[0] + 4.0, self.expect[1]), extras=((near[0], near[1], 12.25, None),))
            self.assertFalse(look["found"], near)
        # the second opening outside the part of the picture that is looked at changes nothing
        look, err, clear = self.look((self.expect[0] + 4.0, self.expect[1]), extras=((3.0, 24.0, 12.25, None),))
        self.assertTrue(look["found"])
        self.assertLess(err, 0.15)

    def test_no_opening_in_view(self):
        cfg = self.cfg
        for scene in (dict(opening_px=None), dict(opening_px=(2500.0, -900.0)),                 # bed only; plate only
                      dict(opening_px=(2500.0, -900.0), extras=((-345.0, 245.0, 5.0, (40, 40, 40)),))):
            p = scene.pop("opening_px")
            base = look_scene.look_scene(cfg, p, **scene)
            grays = [cv2.cvtColor(look_scene.shoot(base, self.rng), cv2.COLOR_BGR2GRAY) for _ in range(3)]
            valid = ai.camera_part_mask(grays[0].shape, cfg["camera_part"], (0, 0))
            r0 = float(cfg["opening_mm"]) / 2.0 * self.scale
            f = ai.find_opening(grays, look_scene.opening_pixel(cfg, self.head, self.expect), 17.0 * self.scale, r0,
                                float(cfg["opening_tol"]), valid, 0.5 * self.scale, None)
            self.assertFalse(f["found"])
            self.assertIn("no round opening", f["why"])

    def test_mold_hidden_behind_the_brush(self):
        for dx in (-11.0, -12.0, -14.0):
            look, err, clear = self.look((self.expect[0] + dx, self.expect[1]))
            self.assertFalse(clear)
            self.assertFalse(look["found"], dx)
        # half hidden: found or refused, but if found then at the right place
        for dx in (-6.0, -8.0, -9.0):
            look, err, clear = self.look((self.expect[0] + dx, self.expect[1]))
            self.assertFalse(clear)
            if look["found"]:
                self.assertLess(err, 0.5, dx)


@unittest.skipUnless(common.have_cv(), "needs OpenCV")
class LookRecordings(unittest.TestCase):
    """Generated recordings of a look, read with read_look()."""

    @classmethod
    def setUpClass(cls):
        cls.cfg = settings()
        cls.cal = ai.load_calibration(common.generated_calibration())
        cls.root = os.path.join(common.tmp_root(), "look_recordings")
        cls.n = 0

    def record(self, head=(100.0, 100.0), mold=(103.5, 99.0), gcode=None, cfg=None, **kw):
        type(self).n += 1
        folder = os.path.join(self.root, f"look_{self.n:02d}")
        os.makedirs(folder, exist_ok=True)
        text = ai.look_gcode(head[0], head[1], 6.0, 800, AIR_ON, AIR_OFF, 200)
        with open(os.path.join(folder, "job.gcode"), "w") as f:
            f.write(gcode or text)
        fr.synthetic_look(folder, text, cfg or self.cfg, mold=mold, seed=self.n, **kw)
        return folder, text

    def read(self, folder, text, head=(100.0, 100.0), expect=(103.0, 100.0), cfg=None, cal=None, **kw):
        return ai.read_look(folder, cfg or self.cfg, cal or self.cal, head, expect, expect_gcode=text, **kw)

    def test_found_with_everything_the_card_needs(self):
        folder, text = self.record()
        r = self.read(folder, text)
        self.assertTrue(r["found"], r["why"])
        self.assertLess(math.hypot(r["mold"][0] - 103.5, r["mold"][1] - 99.0), 0.1)
        self.assertAlmostEqual(r["view"][0], r["mold"][0] - 100.0)
        self.assertAlmostEqual(r["view"][1], r["mold"][1] - 100.0)
        self.assertAlmostEqual(r["opening_mm"], 12.25, delta=0.25)
        self.assertLess(r["apart_mm"], 0.3)
        self.assertEqual(r["pictures"], (12, 12))                  # the last 12 of the 13 pictures with the air on
        self.assertEqual(r["picture"].shape, (720, 1280, 3))
        self.assertEqual(r["head"], (100.0, 100.0))
        # the picture for the card: the right size, for a found and a not-found look alike
        plan = ai.plan_look(r, (100.0, 100.0), (3.25, 0.0), 3.25, 3.5, self.cfg)
        paths = [[(0.0, 0.0), (6.5, 0.0)], "DWELL", [(6.5, 1.0), (0.0, 1.0)]]
        for size in ((384, 150), (576, 225)):
            png = ai.look_picture(r, plan, paths, (100.0, 100.0), self.cfg, 3.5, size)
            im = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
            self.assertEqual(im.shape[:2], (size[1], size[0]))
        # the found opening is drawn in blue round the middle of the picture, the planned path in yellow
        b, g, rr = [im[..., k].astype(int) for k in range(3)]
        self.assertGreater(int(((b > 200) & (rr < 120)).sum()), 200)
        self.assertGreater(int(((rr > 200) & (g > 180) & (b < 120)).sum()), 50)
        self.assertIsNone(ai.look_picture(ai.no_look("x"), None, None, (100.0, 100.0), self.cfg))

    def test_the_same_mold_from_three_head_positions(self):
        """Signs and map: wherever the head stands, the mold comes out at the same place on the bed."""
        mold = (103.5, 99.0)
        for head in ((100.0, 100.0), (97.0, 102.5), (104.5, 96.0), (101.0, 99.3)):
            folder, text = self.record(head=head, mold=mold)
            r = self.read(folder, text, head=head, expect=(head[0] + 2.6, head[1] - 0.3))
            self.assertTrue(r["found"], (head, r["why"]))
            self.assertLess(math.hypot(r["mold"][0] - mold[0], r["mold"][1] - mold[1]), 0.1, head)

    def test_pictures_taken_while_the_head_arrives_are_not_used(self):
        folder, text = self.record(moving=3)
        r = self.read(folder, text)
        self.assertTrue(r["found"], r["why"])
        self.assertLess(math.hypot(r["mold"][0] - 103.5, r["mold"][1] - 99.0), 0.1)
        self.assertLess(r["pictures"][0], 12)

    def test_head_never_still(self):
        folder, text = self.record(restless=1.5)
        r = self.read(folder, text)
        self.assertFalse(r["found"])
        self.assertRegex(r["why"], "same place in only \\d+ of \\d+ pictures|stood still in only")
        self.assertIsNotNone(r["picture"])            # the card still shows what the camera saw

    def test_no_mold_in_view(self):
        folder, text = self.record(mold=None)
        r = self.read(folder, text)
        self.assertFalse(r["found"])
        self.assertIn("no round opening of the mold's size is in view", r["why"])
        png = ai.look_picture(r, None, None, (100.0, 100.0), self.cfg)
        self.assertEqual(cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR).shape[:2], (150, 384))

    def test_mold_further_away_than_a_look_may_follow(self):
        folder, text = self.record(mold=(100.0 + 3.0 + 26.0, 100.0))
        r = self.read(folder, text)
        self.assertFalse(r["found"])                  # outside the part of the picture that is looked at

    def test_unreadable_and_too_few_pictures(self):
        folder, text = self.record(garbage=True)
        r = self.read(folder, text)
        self.assertFalse(r["found"])
        self.assertIn("only 0 of the look's pictures could be read", r["why"])
        folder, text = self.record(pictures=3)         # paused or stopped early
        r = self.read(folder, text)
        self.assertFalse(r["found"])
        self.assertIn("only 3 picture(s) with the air on and the head in place", r["why"])
        self.assertIn("Was it paused or stopped", r["why"])

    def test_recording_of_another_job_or_another_place(self):
        folder, text = self.record()
        r = ai.read_look(folder, self.cfg, self.cal, (100.0, 100.0), (103.0, 100.0), expect_gcode=text.replace("S6.0", "S7.0"))
        self.assertFalse(r["found"])
        self.assertIn("not the look that was sent", r["why"])
        # the recorder's own note of where the head was must be the look's position
        r = self.read(folder, text, head=(100.0, 101.0))
        self.assertFalse(r["found"])
        self.assertIn("only 0 picture(s) with the air on and the head in place", r["why"])

    def test_no_picture_at_machine_home_to_compare_with(self):
        folder, text = self.record()
        path = os.path.join(folder, "frames.csv")
        with open(path, newline="", encoding="utf-8") as f:
            rows = [q for q in csv.DictReader(f)]
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows([q for q in rows if q["kind"] == "air"])
        r = self.read(folder, text)
        self.assertFalse(r["found"])
        self.assertIn("no picture taken at machine home", r["why"])

    def test_a_round_thing_that_is_also_there_at_machine_home_is_not_the_mold(self):
        """Something round on the camera side (it rides with the head) is in every picture, at machine home
        too. The recording here has the "mold" in its machine-home pictures as well."""
        folder, text = self.record()
        frames = os.path.join(folder, "frames")
        names = sorted(os.listdir(frames))
        for name in (names[0], names[-1]):             # before and after := a picture with the opening in it
            shutil.copyfile(os.path.join(frames, names[5]), os.path.join(frames, name))
        r = self.read(folder, text)
        self.assertFalse(r["found"])
        self.assertIn("also there at machine home", r["why"])

    def test_brush_put_back_a_little_differently(self):
        folder, text = self.record(tip_shift=(3.0, -2.0))
        r = self.read(folder, text)
        self.assertTrue(r["found"], r["why"])
        self.assertLess(math.hypot(r["mold"][0] - 103.5, r["mold"][1] - 99.0), 0.1)

    def test_camera_moved_or_no_reference(self):
        folder, text = self.record(tip_shift=(16.0, 9.0))
        r = self.read(folder, text)
        self.assertFalse(r["found"])
        self.assertRegex(r["why"], "camera or the brush has moved|nozzle tip was not found")
        folder, text = self.record()
        r = self.read(folder, text, cal={"tip": None, "spot": None, "closed": None,
                                         "note": "the nozzle-tip reference has not been made yet"})
        self.assertFalse(r["found"])
        self.assertIn("nozzle-tip reference", r["why"])

    def test_aim_offset_setting(self):
        """The aim point is the middle of the rim moved by the setting; 0, 0 is the middle of the rim."""
        cfg = dict(self.cfg, aim_offset_mm=[-0.8, 0.3])
        folder, text = self.record(cfg=self.cfg)       # the rim really is at 103.5, 99.0
        r = self.read(folder, text, cfg=cfg)
        self.assertTrue(r["found"], r["why"])
        self.assertLess(math.hypot(r["mold"][0] - (103.5 - 0.8), r["mold"][1] - (99.0 + 0.3)), 0.1)
        self.assertLess(math.hypot(r["view"][0] - 3.5, r["view"][1] + 1.0), 0.1)      # the view is still the rim's

    def test_tip_as_seen_with_the_trigger_closed(self):
        """In a look the trigger is closed: the needle stands forward and the nozzle tip is seen about
        (-0.4, +2.1) px from where the pictures of a pass show it (measured on the machine's pauses). The
        generated looks draw it so. Without the allowance the mold would be put 0.45 mm too far up (Y +)."""
        folder, text = self.record()
        r = self.read(folder, text)
        self.assertLess(math.hypot(r["mold"][0] - 103.5, r["mold"][1] - 99.0), 0.1)
        none = self.read(folder, text, cfg=dict(self.cfg, tip_closed_px=[0.0, 0.0]))
        self.assertTrue(none["found"])
        off = np.linalg.inv(np.array(self.cfg["map_px_per_mm"], float)) @ np.array([-0.4, 2.1])
        self.assertAlmostEqual(none["mold"][0] - r["mold"][0], off[0], delta=0.03)
        self.assertAlmostEqual(none["mold"][1] - r["mold"][1], off[1], delta=0.03)
        self.assertGreater(none["mold"][1] - r["mold"][1], 0.4)
        # the value `calibrate` measured on the machine's own pauses comes before the setting
        cal = dict(self.cal, closed=[0.0, 0.0])
        own = self.read(folder, text, cal=cal)
        self.assertAlmostEqual(own["mold"][1], none["mold"][1], delta=0.01)
        # a brush that shows no such difference, with the setting at 0: right again
        folder, text = self.record(needle=(0.0, 0.0))
        r = self.read(folder, text, cfg=dict(self.cfg, tip_closed_px=[0.0, 0.0]))
        self.assertLess(math.hypot(r["mold"][0] - 103.5, r["mold"][1] - 99.0), 0.1)

    def test_a_folder_that_is_no_recording(self):
        r = ai.read_look(os.path.join(self.root, "nothing_here"), self.cfg, self.cal, (100.0, 100.0), (103.0, 100.0))
        self.assertFalse(r["found"])
        self.assertIn("frames.csv could not be read", r["why"])

    def test_command_line_look(self):
        folder, text = self.record()
        old = ai.CALIBRATION_FILE
        ai.CALIBRATION_FILE = common.generated_calibration()
        try:
            out = os.path.join(self.root, "card.png")
            lines = ai.describe_look(folder, self.cfg, out)
        finally:
            ai.CALIBRATION_FILE = old
        self.assertIn("head at X 100.0, Y 100.0 mm from machine home", lines[0])
        self.assertRegex(lines[1], r"mold found: opening 12\.\d\d mm across, its middle 103\.[45]\d, (98\.9|99\.0)\d mm from machine home")
        self.assertTrue(os.path.isfile(out))
        self.assertEqual(ai.describe_look(os.path.join(self.root, "nothing_here"), self.cfg),
                         ["the recording has no job.gcode, so the head position is not known"])


@unittest.skipUnless(common.have_cv() and common.RECORDINGS and common.CALIBRATION,
                     "needs OpenCV and the machine's recordings (SPRAYER_TEST_RECORDINGS, SPRAYER_TEST_CALIBRATION)")
class RealPictures(unittest.TestCase):
    """The recorded evening. Nothing here was recorded for the look: the still pictures are the pauses
    between passes (head at the work home, air on, trigger closed) and the first picture of each job."""

    @classmethod
    def setUpClass(cls):
        cls.cfg = dict(ai.load_settings(os.path.join(common.tmp_root(), "none.json"))[0])
        cls.cal = ai.load_calibration(common.CALIBRATION)
        cls.tracker = ai.Tracker()
        cls.A = np.array(cls.cfg["map_px_per_mm"], float)
        cls.scale = math.sqrt(abs(np.linalg.det(cls.A)))
        cls.folders = []
        for day in sorted(os.listdir(common.RECORDINGS)):
            d = os.path.join(common.RECORDINGS, day)
            if os.path.isdir(d):
                cls.folders += [os.path.join(d, n) for n in sorted(os.listdir(d))
                                if os.path.isfile(os.path.join(d, n, "frames.csv"))]

    def test_still_view_against_the_path_fit(self):
        rows = []          # (recording, kind, found, ex, ey, why, view_off)
        vx, vy = self.cfg["look_view_mm"]
        one = dict(self.cfg, look_min_pictures=1)
        for folder in self.folders:
            if not folder.endswith("_raster"):
                continue
            name = os.path.basename(folder)
            rec = ai.Recording(folder, self.cfg)
            if rec.problem or rec.gcode is None:
                continue
            GL = ai.gcode_layers(rec.gcode)
            m = ai.measure_recording(folder, self.cfg, self.cal, self.tracker)
            fit = {}           # layer -> mold middle from the path fit of that pass (mm from machine home)
            for L, lay in enumerate(m["per_layer"], 1):
                if lay["centre"] is not None:
                    fit[L] = ai.path_centre(GL[(L - 1) % len(GL)]["pts"]) + np.array(lay["centre"])
            if not fit:
                continue
            kind = [q.get("kind") or "" for q in rec.rows]
            xs = [ai._num(q, "x_mm") for q in rec.rows]
            ys = [ai._num(q, "y_mm") for q in rec.rows]

            def compare(tag, head, idx, truth, cfg):
                r = ai.read_look(folder, cfg, self.cal, head, tuple(truth), rows=idx)
                off = math.hypot(truth[0] - head[0] - vx, truth[1] - head[1] - vy)
                if r["found"]:
                    rows.append((name, tag, True, r["mold"][0] - truth[0], r["mold"][1] - truth[1], "", off))
                else:
                    rows.append((name, tag, False, None, None, r["why"], off))

            # the first picture of the job: the head is where the fitted start of pass 1 puts it
            if 1 in fit and m["per_layer"][0]["start_delay_s"] is not None:
                first = int(np.where(rec.layer == 1)[0][0])
                pts = GL[0]["pts"]
                q1 = ai.path_at(pts, ai.path_times(pts), np.array([-m["per_layer"][0]["start_delay_s"]]))[0]
                compare("job start", (float(q1[0]), float(q1[1])), [first], fit[1], one)
            # every pause between passes: air on, trigger closed, the head standing at one place
            i = 0
            while i < len(kind):
                if kind[i] == "air" and rec.angle[i] == 0:
                    j = i
                    while j + 1 < len(kind) and kind[j + 1] == "air" and rec.angle[j + 1] == 0 \
                            and xs[j + 1] == xs[i] and ys[j + 1] == ys[i]:
                        j += 1
                    before = int(rec.layer[:i].max()) if i else 0
                    use = before if before in fit else (before + 1 if before + 1 in fit else None)
                    if use is not None and j - i + 1 >= 8 and math.isfinite(xs[i]):
                        compare("pause", (xs[i], ys[i]), list(range(i, j + 1)), fit[use], self.cfg)
                    i = j + 1
                else:
                    i += 1
        self.assertTrue(rows, "no recording with a pass reading was found")
        print("\nREAL pictures: mold middle from the still view minus the one from the path fit of the pass reading")
        print("  view        found      bias x, y (mm)     sd x, y        median   worst   off the checked view")
        worst_all = 0.0
        for tag in ("job start", "pause"):
            sel = [r for r in rows if r[1] == tag]
            ok = [r for r in sel if r[2]]
            if not ok:
                print(f"  {tag:10s}  0 of {len(sel)}")
                continue
            e = np.array([(r[3], r[4]) for r in ok])
            d = np.hypot(e[:, 0], e[:, 1])
            worst_all = max(worst_all, float(d.max()))
            print(f"  {tag:10s}  {len(ok):2d} of {len(sel):2d}   {e[:, 0].mean():+.2f}, {e[:, 1].mean():+.2f}       "
                  f"{e[:, 0].std():.2f}, {e[:, 1].std():.2f}     {np.median(d):.2f}     {d.max():.2f}    "
                  f"{min(r[6] for r in ok):.1f} to {max(r[6] for r in ok):.1f} mm")
            for r in sel:
                if not r[2]:
                    print(f"      refused: {r[0]} {r[1]}: {r[5]}")
        found = [r for r in rows if r[2]]
        wrong = [r for r in found if math.hypot(r[3], r[4]) > WRONG_MM]
        self.assertEqual(wrong, [], "a still view put the mold more than 0.5 mm from the path fit")
        self.assertLess(worst_all, 0.45)
        starts = [r for r in rows if r[1] == "job start"]
        pauses = [r for r in rows if r[1] == "pause"]
        self.assertGreaterEqual(sum(r[2] for r in starts), len(starts) - 1)
        self.assertGreaterEqual(sum(r[2] for r in pauses), len(pauses) - 2)
        e = np.array([(r[3], r[4]) for r in found])
        self.assertLess(abs(e[:, 0].mean()), 0.15)
        self.assertLess(abs(e[:, 1].mean()), 0.15)

    def test_calibrate_measures_the_tip_with_the_trigger_closed(self):
        """`calibrate` on a recording with pauses between its passes: the nozzle tip is seen about
        (-0.4, +2.1) px from where the passes show it while the trigger is closed."""
        seen = []
        for folder in self.folders:
            rec = ai.Recording(folder, self.cfg)
            if rec.problem or not folder.endswith("_raster") or int(rec.layer.max()) < 4:
                continue
            out = os.path.join(common.tmp_root(), f"cal_closed_{len(seen)}.npz")
            ok, words = ai.calibrate(folder, out, self.cfg)
            if not ok:
                continue
            closed = ai.load_calibration(out)["closed"]
            self.assertIsNotNone(closed, words)
            self.assertIn("tip with the trigger closed", words)
            seen.append(closed)
        self.assertGreaterEqual(len(seen), 3)
        seen = np.array(seen)
        print(f"\nREAL pictures: nozzle tip with the trigger closed, from `calibrate` on {len(seen)} recordings with "
              f"pauses: x {seen[:, 0].min():+.2f} to {seen[:, 0].max():+.2f}, y {seen[:, 1].min():+.2f} to "
              f"{seen[:, 1].max():+.2f} px (setting: {self.cfg['tip_closed_px']})")
        self.assertLess(np.abs(seen - np.array(self.cfg["tip_closed_px"])).max(), 0.5)

    def test_no_mold_at_machine_home_or_during_unclog(self):
        """Every picture taken at machine home (before and after each job) and every picture of an Unclog
        cycle (which runs at machine home), one by one and ten at a time: none may show a mold."""
        cfg = self.cfg
        x0, y0 = cfg["crop"][:2]
        at = np.array(self.cal.get("spot") or cfg["spot_px"], float) + (x0, y0)
        vx, vy = cfg["look_view_mm"]
        expect = at - self.A @ np.array([vx, vy])
        r0 = float(cfg["opening_mm"]) / 2.0 * self.scale
        views = found = 0
        for folder in self.folders:
            rec = ai.Recording(folder, cfg)
            if rec.problem:
                continue
            kind = [q.get("kind") or "" for q in rec.rows]
            sets = [[i] for i, k in enumerate(kind) if k in ("before", "after")]
            if folder.endswith("_unclog"):
                air = [i for i, k in enumerate(kind) if k == "air"]
                sets += [air[k:k + 10] for k in range(0, len(air), 10)] + [[i] for i in air]
            for idx in sets:
                keep, frames = rec.frames(idx)
                if not keep:
                    continue
                grays = [cv2.cvtColor(f, cv2.COLOR_BGR2GRAY) for f in frames]
                valid = ai.camera_part_mask(grays[0].shape, cfg["camera_part"], (0, 0))
                f = ai.find_opening(grays, expect, (float(cfg["max_look_shift_mm"]) + 2.0) * self.scale, r0,
                                    float(cfg["opening_tol"]), valid, float(cfg["look_agree_mm"]) * self.scale, None)
                views += 1
                found += bool(f["found"])
                self.assertFalse(f["found"], f"a mold was 'found' in {os.path.basename(folder)} pictures {idx[0]}-{idx[-1]}")
            if folder.endswith("_unclog"):          # and the whole Unclog recording read as if it were a look
                r = ai.read_look(folder, cfg, self.cal, (0.0, 0.0), (vx, vy))
                self.assertFalse(r["found"])
        print(f"\nREAL pictures at machine home and during Unclog: {views} views, a mold found in {found}")
        self.assertGreater(views, 100)


if __name__ == "__main__":
    unittest.main(verbosity=2)
