"""The AI controller switched on, at the real GUI, against the fake
OctoPrint server. A stand-in for the camera recorder writes a recording
folder for every job the fake printer runs, with generated pictures (no
camera pictures are needed). With "e0_mm" the generated machine reacts to
a shifted path as the real one does, so a shift applied with the wrong
sign would make the next reading worse and fail these tests.

Checked throughout: nothing is sent while a proposal waits; every pass is
one upload and one start through the controller's own code; the work home
is never changed; the whole, unshifted job file is put back at the end."""
import math
import os
import re
import sys
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import common

JOB = dict(shape="Circle", width=14, path="ZigZag", passes=3, spacing=1.5, feed=800, delay=0, plume=3.5, angle=29,
           work_home=(100, 100))
INK = 1.4
TOL = 0.15          # mm: how closely the circle finder reads the generated pictures
MM_PER_ML = 1000.0 / (math.pi * (14.5 / 2.0) ** 2)      # plunger travel per mL of the standard syringe (BD 10 mL, 14.5 mm)
UL = "\u00b5L"
GREY = "#555555"    # the colour of Stop job


def job(**changes):
    return dict(JOB, **changes)


def uploads(res):
    out = []
    for r in res["requests"]:
        if r["method"] == "POST" and r["path"] == "/api/files/local":
            f = r["files"]["file"]
            out.append({"n": r["n"], "name": f["filename"], "text": f["text"].replace("\r\n", "\n"), "status": r["status"],
                        "form": r["form"], "state": r["state_before"]})
    return out


def job_posts(res, command):
    return [r for r in res["requests"] if r["method"] == "POST" and r["path"] == "/api/job"
            and (r.get("json") or {}).get("command") == command]


def pass_uploads(res):
    """The job files sent for single passes: what lies between the Generate uploads and the file put back."""
    full = res["notes"]["full_file"].replace("\r\n", "\n")
    return [u for u in uploads(res) if u["name"] == "raster.gcode" and u["text"] != full]


def first_line_xy(text):
    m = re.search(r"^G1 X(-?[\d.]+) Y(-?[\d.]+)", text, re.M)
    return float(m.group(1)), float(m.group(2))


def shift_of(text, reference):
    a, b = first_line_xy(text), first_line_xy(reference)
    return a[0] - b[0], a[1] - b[1]


def angle_in(text):
    return [int(a) for a in re.findall(r"^M280 P0 S(\d+)", text, re.M) if a != "0"]


def dist(v):
    return math.hypot(v[0], v[1])


def pump_ul(text):
    """Microlitres a job file pushes: the travel of its pump (Z) moves. Worked out here on its own, not with
    the code under test."""
    z, travel = 0.0, 0.0
    for line in text.splitlines():
        m = re.match(r"(G92|G0|G1) .*?\bZ(-?[\d.]+)", line)
        if m and m.group(1) != "G92":
            travel += abs(float(m.group(2)) - z)
        if m:
            z = float(m.group(2))
    return travel / MM_PER_ML * 1000.0


def ul_in(text):
    return [float(v) for v in re.findall(r"([\d.]+) \u00b5L", text)]


@unittest.skipUnless(common.have_display() and common.have_cv(), "needs a display and OpenCV")
class Flow(unittest.TestCase):
    maxDiff = None

    def run_flow(self, plan, job_settings=None, answers=None, events=None, config=None, calibration=None, **kw):
        kw.setdefault("generate_first", True)
        opts = common.ai_opts(plan, job_settings or JOB, answers, events, config, calibration, **kw)
        for key in ("linger_s", "job_seconds"):
            if key in kw:
                opts[key] = kw[key]
        res = common.run_gui("ai_flow", opts)
        self.assertTrue(res["ok"], f"{res.get('error')}\n{res.get('stderr_tail', '')}")
        log = "\n".join(res.get("log", []))
        self.assertNotIn("Traceback", log)
        self.assertNotIn("[AI] error", log)
        for p in res.get("proposals", []):
            self.assertEqual(p.get("posts_while_waiting", []), [], "something was sent while a proposal waited")
        return res

    def common_end(self, res, full_back=True):
        n = res["notes"]
        self.assertEqual(n["work_home"], [100.0, 100.0])            # the saved work home is never touched
        self.assertEqual(n["switch_state"], "normal")
        self.assertEqual(n["phase"], "idle")
        if full_back:
            full = n["full_file"].replace("\r\n", "\n")
            self.assertEqual(n["file_at_end"].replace("\r\n", "\n"), full)       # on disk
            self.assertEqual(uploads(res)[-1]["text"], full)                     # and in OctoPrint
            self.assertEqual(uploads(res)[-1]["form"], {"select": "true", "print": "false"})
            self.assertTrue(n["last_generated_is_current"])

    # ---------- the normal course ----------
    def test_approve_every_proposal(self):
        e0 = (-0.9, 0.4)
        res = self.run_flow([dict(e0_mm=e0, ink=INK)], answers=["approve", "approve"], then_normal_job=True)
        P, n = res["proposals"], res["notes"]
        self.assertEqual(len(P), 2)
        truth = n["truth"]
        # what was seen matches what the generated machine did
        for p, t in zip(P, truth):
            self.assertEqual(p["spot"], "seen")
            self.assertLess(dist((p["centre"][0] - t[0], p["centre"][1] - t[1])), TOL)
            self.assertEqual(p["buttons"]["approve"][1], "normal")
            self.assertTrue(p["pressed"])
        # the first step: against the error, limited to 0.5 mm, to the left and up as the card says
        s1 = P[0]["step"]
        self.assertAlmostEqual(dist(s1), 0.5, places=3)
        self.assertLess(s1[0], 0)
        self.assertGreater(s1[1], 0)
        self.assertRegex(P[0]["wants"], r"Shift the next pass 0\.\d\d mm left \(X -0\.\d\d\) and 0\.\d\d mm up \(Y \+0\.\d\d\)\.")
        self.assertIn(f"{abs(s1[0]):.2f} mm left (X {s1[0]:+.2f})", P[0]["card"])
        self.assertIn("limited to 0.5 mm per pass", P[0]["card"])
        # the files really sent: pass 1 unshifted, pass 2 and 3 moved by exactly what was approved
        files = pass_uploads(res)
        self.assertEqual(len(files), 3)
        self.assertEqual(shift_of(files[0]["text"], n["full_file"]), (0.0, 0.0))
        for f, total in zip(files[1:], (P[0]["total"], P[1]["total"])):
            got = shift_of(f["text"], files[0]["text"])
            self.assertAlmostEqual(got[0], total[0], delta=0.0101)
            self.assertAlmostEqual(got[1], total[1], delta=0.0101)
        # the loop closes: each applied shift brings the spray nearer to the middle
        self.assertLess(dist(truth[1]), dist(truth[0]) - 0.4)
        self.assertLess(dist(truth[2]), dist(truth[1]) - 0.2)
        self.assertLess(dist(truth[2]), 0.2)
        self.assertLess(dist(n["last_card"]["centre"]), 0.2 + TOL)
        # one upload and one start per pass, each while the machine was idle
        self.assertEqual(len(job_posts(res, "start")), 3 + 1)
        self.assertTrue(all(f["state"] == "Operational" and f["status"] == 201 for f in files))
        # the record of it
        text = "\n".join(n["records"])
        self.assertEqual(text.count("YOU CHOSE: APPROVE"), 2)
        self.assertIn("JOB STARTED: 3 pass(es)", text)
        self.assertIn("JOB ENDED: all 3 pass(es) were run", text)
        self.assertIn("WANTS Shift the next pass", n["ai_log"])
        self.assertIn("YOU CHOSE: APPROVE", n["ai_log"])
        rows = n["run_rows"]
        self.assertEqual(len(rows), 3)
        self.assertEqual(sorted(r["comments"][:26] for r in rows),
                         [f"AI controller: pass {k} of 3" for k in (1, 2, 3)])
        self.assertTrue(all(r["num_passes"] == "1" and r["stop_reason"] == "completed" for r in rows))
        self.common_end(dict(res, requests=[r for r in res["requests"] if r["n"] < job_posts(res, "start")[-1]["n"] - 4]),
                        full_back=False)
        # afterwards, with the switch off, Start Print sends the whole job exactly as it always did
        self.assertEqual(n["normal_job_file"].replace("\r\n", "\n"), n["full_file"].replace("\r\n", "\n"))

    def test_run_unchanged(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["unchanged", "unchanged"])
        files = pass_uploads(res)
        self.assertEqual(len(files), 3)
        self.assertEqual(files[1]["text"], files[0]["text"])        # nothing moved, nothing changed
        self.assertEqual(files[2]["text"], files[0]["text"])
        self.assertEqual("\n".join(res["notes"]["records"]).count("YOU CHOSE: RUN UNCHANGED"), 2)
        self.assertEqual(len(job_posts(res, "start")), 3)
        self.common_end(res)

    def test_pass_delay_is_kept_between_passes(self):
        """In a whole job the controller waits the pass delay between passes. One job per pass: the next pass
        is not sent before that time has gone by since the last one ended, however fast the answer comes."""
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], job(passes=2, delay=6), answers=["approve"], think_s=0.3)
        files = pass_uploads(res)
        after = [r for r in res["requests"] if r["n"] > job_posts(res, "start")[0]["n"]]
        printing = next(k for k, r in enumerate(after) if r["state_before"] == "Printing")
        ended = next(r["t"] for r in after[printing:] if r["state_before"] == "Operational")     # pass 1 is over
        sent = next(r["t"] for r in res["requests"] if r["n"] == files[1]["n"])
        self.assertGreaterEqual(sent - ended, 5.0)
        self.assertLess(sent - ended, 9.0)
        self.common_end(res)

    def test_stop_job_during_the_pass_delay(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], job(passes=3, delay=8), answers=["approve"],
                            events={"stop_in_delay": True}, think_s=0.3)
        p = res["proposals"][0]
        self.assertIn("starts in", p["delay_status"])
        self.assertEqual(p["stop_enabled_in_delay"], "normal")
        self.assertEqual(len(pass_uploads(res)), 1)
        self.assertEqual(len(job_posts(res, "start")), 1)
        self.assertIn("you stopped it after pass 1", "\n".join(res["notes"]["records"]))
        self.common_end(res)

    def test_stop_at_a_proposal(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["stop"])
        self.assertEqual(len(pass_uploads(res)), 1)
        self.assertEqual(len(job_posts(res, "start")), 1)
        text = "\n".join(res["notes"]["records"])
        self.assertIn("YOU CHOSE: STOP", text)
        self.assertIn("you stopped it after pass 1; the remaining 2 pass(es) were not run", text)
        # the ink: what the one pass pushed, and what the two passes not run would have pushed
        one = pump_ul(pass_uploads(res)[0]["text"])
        end = next(r for r in res["notes"]["records"] if "JOB ENDED" in r)
        self.assertIn("in 1 of 3 passes (", end)
        self.assertIn("The 2 passes not run would have pushed", end)
        self.assertAlmostEqual(ul_in(end)[0], one, delta=0.06)
        self.assertAlmostEqual(ul_in(end)[1], 2 * one, delta=0.06)
        self.assertIn("The 2 passes not run would have pushed", res["notes"]["final_card"])    # and on the card
        self.common_end(res)

    # ---------- ink on the card ----------
    def test_ink_row_is_what_the_files_push(self):
        """Flow rate mode (mL/h). "So far" is the pump travel in the pass files really sent; "would push" is
        what the next file then really pushed; the controller's own run log has the same amounts."""
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve", "unchanged"])
        P, files = res["proposals"], pass_uploads(res)
        pushed = [pump_ul(f["text"]) for f in files]
        self.assertEqual(len(pushed), 3)
        self.assertGreater(min(pushed), 5.0)
        for i, p in enumerate(P):
            self.assertIn("INK  ", p["card"])
            self.assertIn("pushed by the pump so far in this job (pushed, not measured on the plate)", p["ink"])
            nums = ul_in(p["ink"])
            self.assertAlmostEqual(nums[0], sum(pushed[:i + 1]), delta=0.06)
            self.assertAlmostEqual(nums[1], pushed[i + 1], delta=0.06)
            self.assertIn(f"Pass {i + 2} would push", p["ink"])
            self.assertNotEqual(p["colours"]["approve"], GREY)          # ink seen: the usual buttons
            self.assertNotEqual(p["colours"]["unchanged"], GREY)
        logged = [float(r["pump_volume_ml"]) * 1000.0 for r in res["notes"]["run_rows"] if str(r.get("num_passes")) == "1"]
        self.assertEqual(len(logged), 3)
        for a, b in zip(logged, pushed):
            self.assertAlmostEqual(a, b, delta=0.01)
        end = next(r for r in res["notes"]["records"] if "JOB ENDED" in r)
        self.assertIn("in 3 of 3 passes (", end)
        self.assertAlmostEqual(ul_in(end)[0], sum(pushed), delta=0.06)
        self.assertNotIn("not run", end)
        self.assertIn("pushed by the pump in 3 of 3 passes (not measured on the plate)", res["notes"]["final_card"])
        self.common_end(res)

    def test_ink_row_in_ml_per_pass_mode(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], job(passes=2, pump_mode="mL/pass", pump_value=0.02),
                            answers=["approve"])
        p, files = res["proposals"][0], pass_uploads(res)
        self.assertEqual(len(files), 2)
        for f in files:
            self.assertAlmostEqual(pump_ul(f["text"]), 20.0, delta=0.02)
        self.assertIn(f"20.0 {UL} pushed by the pump so far in this job", p["ink"])
        self.assertIn(f"Pass 2 would push 20.0 {UL} more.", p["ink"])
        end = next(r for r in res["notes"]["records"] if "JOB ENDED" in r)
        self.assertIn(f"40.0 {UL} pushed by the pump in 2 of 2 passes (not measured on the plate)", end)
        self.common_end(res)

    def test_double_clicks_and_start_pressed_three_times(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve", "approve"],
                            events={"double_start": True, "double_click": True, "at_proposal_1": "start_again"})
        self.assertEqual(len(pass_uploads(res)), 3)
        self.assertEqual(len(job_posts(res, "start")), 3)
        self.assertEqual(res["proposals"][0]["posts_on_second_start"], 0)   # Start Print while a proposal waits: nothing sent
        self.assertEqual("\n".join(res["notes"]["records"]).count("YOU CHOSE"), 2)
        self.common_end(res)

    def test_total_limit_holds_over_a_long_job(self):
        res = self.run_flow([dict(e0_mm=(-3.0, 0.0), ink=INK)], job(passes=5), answers=["approve", "approve", "auto", "auto"])
        P = res["proposals"]
        self.assertEqual(len(P), 4)
        self.assertAlmostEqual(P[0]["total"][0], -0.5, places=2)
        self.assertAlmostEqual(P[1]["total"][0], -1.0, places=2)
        for p in P[2:]:                                             # the limit is used up: nothing more to approve
            self.assertEqual(p["step"], [0.0, 0.0])
            self.assertIn("total limit of 1 mm", p["why"])
            self.assertEqual(p["buttons"]["approve"][1], "disabled")
        files = pass_uploads(res)
        shifts = [shift_of(f["text"], files[0]["text"]) for f in files]
        self.assertTrue(all(dist(s) <= 1.0 + 0.011 for s in shifts), shifts)
        self.assertAlmostEqual(shifts[-1][0], -1.0, delta=0.011)
        self.common_end(res)

    def test_shift_that_would_leave_the_bed_is_refused(self):
        # the sprayed path reaches from the work home 10.5 mm to the right, to X = 199.9: another 0.5 mm would
        # cross the 200 mm bed limit
        res = self.run_flow([dict(e0_mm=(0.9, 0.0), ink=INK)], job(passes=2, work_home=(189.4, 100)), answers=["auto"])
        p = res["proposals"][0]
        self.assertGreater(p["centre"][0], 0.7)
        self.assertEqual(p["step"], [0.0, 0.0])
        self.assertIn("leave the bed", p["why"])
        self.assertEqual(p["answer"], "unchanged")
        files = pass_uploads(res)
        self.assertEqual(files[1]["text"], files[0]["text"])
        self.assertEqual(res["notes"]["work_home"], [189.4, 100.0])

    # ---------- stopping at any moment ----------
    def test_estop_in_the_middle_of_a_pass(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve"], events={"during_pass_2": "estop"})
        self.assertIn("M112", res["commands"])
        m112 = next(r["n"] for r in res["requests"] if r["method"] == "POST" and "M112" in str(r.get("json")))
        self.assertEqual([r for r in job_posts(res, "start") if r["n"] > m112], [])
        self.assertEqual([u for u in pass_uploads(res) if u["n"] > m112], [])
        self.assertEqual(len(job_posts(res, "start")), 2)
        self.assertIn("E-STOP was pressed", "\n".join(res["notes"]["records"]))
        self.assertIn("Passes run: 1 of 3", "\n".join(res["notes"]["records"]))
        # ink: pass 2 was cut short, so its amount is an upper bound; pass 3 was never run
        end = next(r for r in res["notes"]["records"] if "JOB ENDED" in r)
        one = pump_ul(pass_uploads(res)[0]["text"])
        self.assertIn("in 1 of 3 passes (", end)
        self.assertIn("plus at most", end)
        self.assertIn("The 1 pass not run would have pushed", end)
        for v in ul_in(end):
            self.assertAlmostEqual(v, one, delta=0.06)
        self.common_end(res)

    def test_estop_while_a_proposal_waits(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], events={"at_proposal_1": "estop"})
        p = res["proposals"][0]
        self.assertIn("M112", res["commands"])
        self.assertEqual(p["after_estop_buttons"], ["disabled"] * 3)
        self.assertEqual(p["uploads_after_estop_click"], 0)          # the card's buttons are dead after E-STOP
        self.assertEqual(len(job_posts(res, "start")), 1)
        self.assertIn("E-STOP was pressed", "\n".join(res["notes"]["records"]))
        self.common_end(res)

    def test_stop_print_in_the_middle_of_a_pass(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], events={"during_pass_1": "stop"})
        self.assertEqual(len(job_posts(res, "cancel")), 1)
        self.assertEqual(len(job_posts(res, "start")), 1)
        self.assertEqual(res["proposals"], [])
        self.assertIn("pass 1 ended early", "\n".join(res["notes"]["records"]))
        self.common_end(res)

    def test_pause_and_resume_in_a_pass(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], job(passes=2), answers=["approve"],
                            events={"during_pass_1": "pause_resume"})
        self.assertEqual(len(job_posts(res, "pause")), 2)
        self.assertEqual(len(res["proposals"]), 1)
        self.assertIn("JOB ENDED: all 2 pass(es) were run", "\n".join(res["notes"]["records"]))
        self.common_end(res)

    def test_window_closed_in_a_pass_and_at_a_proposal(self):
        for events in ({"during_pass_2": "close"}, {"at_proposal_1": "close"}):
            res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve"], events=events, linger_s=2.5)
            self.assertEqual(res["exit"], 0)
            self.assertEqual(res.get("posts_after_close"), [], events)   # a closed window sends nothing more

    # ---------- readings that cannot be had ----------
    def no_reading(self, res, words):
        p = res["proposals"][0]
        self.assertIsNone(p["centre"])
        self.assertEqual(p["spot"], "can't tell")
        self.assertEqual(p["step"], [0.0, 0.0])
        self.assertEqual((p["angle_from"], p["angle_to"], p["unclog"]), (29, 29, False))
        self.assertEqual(p["buttons"]["approve"][1], "disabled")     # nothing to approve
        self.assertIn("pump", p["warn"])                              # and never a silent "carry on"
        self.assertIn("WARNING", p["card"])
        self.assertRegex(p["card"], words)
        files = pass_uploads(res)
        self.assertEqual(files[1]["text"], files[0]["text"])
        self.common_end(res)

    def test_no_recording(self):
        res = self.run_flow([dict(mode="none")], job(passes=2), answers=["auto"], config={"recording_wait_s": 2.0})
        self.no_reading(res, "no recording")

    def test_unreadable_pictures(self):
        res = self.run_flow([dict(mode="garbage")], job(passes=2), answers=["auto"])
        self.no_reading(res, "only 0 of 18 pictures of the pass could be read")

    def test_wrong_folder(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], job(passes=2), answers=["auto"],
                            config={"recordings_dir": os.path.join(common.tmp_root(), "no_such_folder"), "recording_wait_s": 2.0})
        self.assertIn("Recordings folder not found", res["notes"]["card_on"])     # said when the switch is turned on
        self.no_reading(res, "does not exist|not found")

    def test_recording_of_another_job(self):
        res = self.run_flow([dict(mode="wrong", e_mm=(-0.9, 0.4), ink=INK)], job(passes=2), answers=["auto"],
                            config={"recording_wait_s": 2.0})
        self.no_reading(res, "not the pass that was sent")

    def test_recorder_still_writing(self):
        res = self.run_flow([dict(mode="unfinished", e0_mm=(-0.9, 0.4), ink=INK)], job(passes=2), answers=["auto"],
                            config={"recording_wait_s": 2.0})
        p = res["proposals"][0]
        self.assertIn("had not finished", p["card"])
        self.common_end(res)

    # ---------- OctoPrint in trouble ----------
    def test_upload_refused(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve"],
                            events={"fail_at_proposal_1": ["POST", "/api/files/local", 500, 1]}, config={"start_timeout_s": 4.0})
        self.assertEqual(len(job_posts(res, "start")), 1)            # pass 2 never started
        self.assertIn("pass 2 did not start within 4 s", "\n".join(res["notes"]["records"]))
        self.common_end(res)

    def test_start_refused(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve"],
                            events={"fail_at_proposal_1": ["POST", "/api/job", 409, 1]}, config={"start_timeout_s": 4.0})
        self.assertEqual(len([r for r in job_posts(res, "start") if r["status"] == 204]), 1)
        self.assertIn("pass 2 did not start within 4 s", "\n".join(res["notes"]["records"]))
        self.common_end(res)

    def test_setting_changed_while_a_proposal_waits(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve"], events={"at_proposal_1": "change_setting"})
        self.assertEqual(len(job_posts(res, "start")), 1)
        self.assertIn("a setting was changed", "\n".join(res["notes"]["records"]))
        self.assertEqual(res["notes"]["work_home"], [100.0, 100.0])

    # ---------- ink: the lab's rules ----------
    def test_no_ink_raises_the_angle_then_unclog(self):
        plan = [dict(e_mm=(0.0, 0.0), ink=INK), dict(e_mm=(0.0, 0.0), ink=0), dict(e_mm=(0.0, 0.0), ink=0),
                dict(e_mm=(0.0, 0.0), ink=INK)]
        # (generated pictures have no real ink: "nothing there" is taken a little more readily than on the machine)
        res = self.run_flow(plan, job(passes=5), answers=["auto"] * 4, config={"max_raise_deg": 2, "spot_gone_z": 4.6})
        P = res["proposals"]
        self.assertEqual([p["spot"] for p in P], ["seen", "none", "none", "seen"])
        self.assertEqual(P[0]["buttons"]["approve"][1], "disabled")              # all well: nothing to approve
        # pass 2 without ink: first raise the trigger angle by 2 degrees, with a warning
        self.assertEqual((P[1]["angle_from"], P[1]["angle_to"], P[1]["unclog"]), (29, 31, False))
        self.assertIn("Raise the trigger angle from 29 to 31 degrees", P[1]["wants"])
        self.assertIn("pump", P[1]["warn"])
        # pass 3 at 31 degrees still without ink: Unclog, then back to 29
        self.assertEqual(P[2]["angle_from"], 31)
        self.assertTrue(P[2]["unclog"])
        self.assertEqual(P[2]["buttons"]["approve"][0], "Approve: run Unclog")
        self.assertIn("Run Unclog before the next pass", P[2]["wants"])
        self.assertIn("Unclog finished", P[2]["after_unclog_card"]["card"])
        files = pass_uploads(res)
        self.assertEqual([set(angle_in(f["text"])) for f in files], [{29}, {29}, {31}, {29}, {29}])
        # Unclog went through the controller's own Unclog: its file, between pass 3 and pass 4
        unclog = [u for u in uploads(res) if u["name"] != "raster.gcode" and not u["name"].startswith("PREVIEW")]
        self.assertEqual(len(unclog), 1)
        self.assertTrue(files[2]["n"] < unclog[0]["n"] < files[3]["n"])
        self.assertEqual(len(job_posts(res, "start")), 5 + 1)
        self.assertEqual(res["notes"]["angle_box"], "29")
        # the ink row: a dry pass is called one, with what it pushed; Unclog itself moves no pump
        one = pump_ul(files[0]["text"])
        self.assertIn("not measured on the plate", P[0]["ink"])
        for i in (1, 2):
            self.assertIn("of this pass left no wet spot", P[i]["ink"])
            self.assertAlmostEqual(ul_in(P[i]["ink"])[0], (i + 1) * one, delta=0.06)
            self.assertAlmostEqual(ul_in(P[i]["ink"])[1], one, delta=0.06)
        self.assertIn("Pass 3 would push", P[1]["ink"])
        self.assertNotIn("Unclog", P[1]["ink"])
        self.assertIn("Unclog pushes none (no pump move in its file). Pass 4 after it would push", P[2]["ink"])
        self.assertEqual(pump_ul(unclog[0]["text"]), 0.0)                       # the file that was really sent
        self.assertNotRegex(unclog[0]["text"], r"(?m)^G[01]\b.*\bZ")
        after = P[2]["after_unclog_card"]
        self.assertIn("Unclog pushed none (no pump move in its file). Pass 4 would push", after["ink"])
        self.assertIn("INK  ", after["card"])
        self.assertAlmostEqual(ul_in(after["ink"])[0], 3 * one, delta=0.06)
        # with no ink seen, no button that spends ink looks like the one to press: all three are the same grey
        self.assertNotEqual(P[0]["colours"]["unchanged"], GREY)
        for card in (P[1], P[2], after):
            self.assertEqual([card["colours"][b] for b in ("approve", "unchanged", "stop")], [GREY] * 3)
        self.assertNotEqual(P[3]["colours"]["unchanged"], GREY)                  # the wet spot is back
        self.common_end(res)

    def test_ink_never_seen_is_cannot_tell(self):
        """An ink that does not show on the plate (same colour), or a brush that never sprayed: the pictures
        cannot tell which, so no angle change and no Unclog are proposed on a guess, but the warning is there."""
        res = self.run_flow([dict(e_mm=(0.0, 0.0), ink=0)], job(passes=2), answers=["auto"])
        p = res["proposals"][0]
        self.assertEqual(p["spot"], "can't tell")
        self.assertEqual((p["angle_to"], p["unclog"]), (29, False))
        self.assertIn("same colour", p["card"])
        self.assertIn("pump", p["warn"])
        self.assertEqual(p["buttons"]["approve"][1], "disabled")
        self.assertIn("could not be seen to land", p["ink"])
        self.assertEqual([p["colours"][b] for b in ("approve", "unchanged", "stop")], [GREY] * 3)

    def test_black_on_black(self):
        look = dict(plate=(16, 16, 16), mask=(9, 9, 9))
        res = self.run_flow([dict(e_mm=(0.4, 0.3), ink=INK, **look)], job(passes=2), answers=["auto"],
                            calibration=common.generated_calibration(**look))
        p = res["proposals"][0]
        self.assertEqual(p["spot"], "can't tell")
        self.assertIn("too dark", p["card"])
        self.assertIn("pump", p["warn"])
        self.assertEqual((p["angle_to"], p["unclog"]), (29, False))
        self.assertIn("could not be seen to land", p["ink"])
        self.assertEqual(p["colours"]["unchanged"], GREY)            # "Run unchanged" is not the one that stands out

    def test_green_on_white(self):
        look = dict(plate=(236, 238, 236), mask=(150, 150, 150))
        res = self.run_flow([dict(e0_mm=(0.6, -0.5), ink=2.5, ink_channels=(1, 0, 1), **look)], job(passes=2),
                            answers=["approve"], calibration=common.generated_calibration(**look))
        p = res["proposals"][0]
        self.assertEqual(p["spot"], "seen")
        self.assertLess(dist((p["centre"][0] - 0.6, p["centre"][1] + 0.5)), TOL)
        self.assertRegex(p["wants"], r"right \(X \+0\.\d\d\) and 0\.\d\d mm down \(Y -0\.\d\d\)")
        t = res["notes"]["truth"]
        self.assertLess(dist(t[1]), dist(t[0]) - 0.4)

    def test_too_much_ink_lowers_the_angle(self):
        res = self.run_flow([dict(e_mm=(0.0, 0.0), ink=3.0, wide_px=16.0), dict(e_mm=(0.0, 0.0), ink=INK)], job(passes=2),
                            answers=["approve"])
        p = res["proposals"][0]
        self.assertEqual(p["spot"], "too much")
        self.assertEqual((p["angle_from"], p["angle_to"]), (29, 27))
        self.assertIn("Lower the trigger angle from 29 to 27 degrees", p["wants"])
        files = [u for u in uploads(res) if u["name"] == "raster.gcode"]
        # Generate, pass 1 at 29, pass 2 at 27, and the whole job put back as the angle box now says (27)
        self.assertEqual([set(angle_in(f["text"])) for f in files], [{29}, {29}, {27}, {27}])
        self.assertEqual(res["notes"]["angle_box"], "27")
        self.assertIn("The trigger angle is now 27 degrees (it was 29)", "\n".join(res["notes"]["records"]))

    def test_brush_put_back_differently(self):
        """Nozzle tip 6 px to the side of where the reference has it: the landing place is taken to have moved
        with it, so the reading stays right without a new reference."""
        res = self.run_flow([dict(e_mm=(-0.6, 0.3), ink=INK, tip_shift=(6.0, -2.0))], job(passes=2), answers=["auto"])
        p = res["proposals"][0]
        self.assertEqual(p["spot"], "seen")
        self.assertLess(dist((p["centre"][0] + 0.6, p["centre"][1] - 0.3)), TOL)


if __name__ == "__main__":
    unittest.main(verbosity=2)
