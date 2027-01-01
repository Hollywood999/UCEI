"""The AI controller switched on, at the real GUI, against the fake
OctoPrint server. A stand-in for the camera recorder writes a recording
folder for every job the fake printer runs, with generated pictures (no
camera pictures are needed). With "e0_mm" the generated machine reacts to
a shifted path as the real one does, so a shift applied with the wrong
sign would make the next reading worse and fail these tests.

Checked throughout: nothing is sent while a proposal waits; every pass is
one upload and one start through the controller's own code; the work home
is never changed; the whole, unshifted job file is put back at the end.

Since version 2 every job begins with a look for the mold (see
test_look_flow.py). In the tests here that look finds the simulated mold
where the stand-in recorder puts it by default (3.5 mm right of and 1.0 mm
below the work home), the Confirm button is pressed, and the passes then
go as they did in version 1, counted from the confirmed middle. Checked
in every run besides: nothing is sent while a look card waits, every look
file sent cannot spend ink, and no pass is sent before a Confirm."""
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
import ai_controller as ai

JOB = dict(shape="Circle", width=14, path="ZigZag", passes=3, spacing=1.5, feed=800, delay=0, plume=3.5, angle=29,
           work_home=(100, 100))
INK = 1.4
TOL = 0.15          # mm: how closely the circle finder reads the generated pictures
# no unit of volume may appear in anything the AI controller shows or writes: the program's pump volumes are
# known to be incorrect, so it counts passes and shows no amount
VOLUME = re.compile(r"\u00b5|\bu[lL]\b|\bm[lL]\b|microlit|millilit|mm3", re.IGNORECASE)
PUMP_MOVE = r"(?m)^G[01]\b[^;\n]*\bZ"       # the pump is the Z axis of the job files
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


def job_file(name):
    """An upload that is a job file (a path file of the program), not a preview and not Unclog."""
    return name.endswith(".gcode") and not name.startswith("PREVIEW") and name != "unclog.gcode"


def is_look(text):
    return not ai.gcode_layers(text) and ai.look_file_problem(text) == ""


def look_uploads(res):
    """The job files sent for looks (version 2)."""
    return [u for u in uploads(res) if job_file(u["name"]) and is_look(u["text"])]


def pass_uploads(res):
    """The job files sent for single passes: what lies between the Generate uploads and the file put back,
    without the looks."""
    full = (res["notes"].get("full_file") or "").replace("\r\n", "\n")
    return [u for u in uploads(res) if job_file(u["name"]) and u["text"] != full and not is_look(u["text"])
            and ai.gcode_layers(u["text"])]


def spray_starts(res):
    """The starts of jobs that are not looks (passes, Unclog, a whole job)."""
    files = uploads(res)
    out = []
    for s in job_posts(res, "start"):
        before = [u for u in files if u["n"] < s["n"]]
        if not (before and job_file(before[-1]["name"]) and is_look(before[-1]["text"])):
            out.append(s)
    return out


def position(res, n):
    """Where in the list of requests the request numbered n is."""
    return next(i for i, r in enumerate(res["requests"]) if r["n"] == n)


def sprayed_middle(text):
    """Middle of the sprayed shape of a job file, from its moves alone: the box round every spray move
    (G1), each taken with the point it starts from. Millimetres from machine home."""
    x = y = None
    xs, ys = [], []
    for line in text.splitlines():
        m = re.match(r"(G0|G1)\b(.*)", line)
        if not m:
            continue
        mx, my = re.search(r"X(-?[\d.]+)", m.group(2)), re.search(r"Y(-?[\d.]+)", m.group(2))
        nx, ny = (float(mx.group(1)) if mx else x), (float(my.group(1)) if my else y)
        if m.group(1) == "G1" and (mx or my):
            if x is not None:
                xs.append(x)
                ys.append(y)
            xs.append(nx)
            ys.append(ny)
        x, y = nx, ny
    return (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0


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


def ai_texts(res):
    """Everything the AI controller showed or wrote in a run: cards, status lines, the list of past proposals,
    its own log file, its lines in the program's log and its notes in the run log."""
    out = []
    for p in res.get("proposals", []):
        for card in (p, p.get("after_unclog_card") or {}):
            out += [str(card.get(k) or "") for k in ("card", "ink", "status", "warn", "wants", "why")]
            out += [str(b[0]) for b in (card.get("buttons") or {}).values()]
    for lk in res.get("looks", []):
        for card in [lk] + list(lk.get("after") or []):
            out += [str(card.get(k) or "") for k in ("card", "status")]
            out += [str(b[0]) for b in (card.get("buttons") or {}).values()]
    n = res.get("notes", {})
    out += list(n.get("records") or []) + [str(n.get("final_card") or ""), str(n.get("final_status") or "")]
    out += [str(n.get(k) or "") for k in ("status_on", "card_on", "pass1_card")]
    for r in [n.get("refused") or {}] + list(n.get("refusals") or []):
        out += [str(r.get("status") or ""), str(r.get("card") or "")]
    out += [line for line in str(n.get("ai_log") or "").splitlines() if " recording " not in line]
    out += [line for line in res.get("log", []) if "[AI]" in line]
    out += [str(row.get("comments") or "") for row in n.get("run_rows") or []]
    return out


# "home" alone says nothing on a machine with two of them: every text names the work home or machine home
BARE_HOME = re.compile(r"(?<!work )(?<!machine )\bhome\b(?![- ]switch)", re.IGNORECASE)


class FlowBase:
    """What every GUI run with the AI controller on is checked for (also used by test_look_flow.py)."""
    maxDiff = None

    def run_flow(self, plan, job_settings=None, answers=None, events=None, config=None, calibration=None, **kw):
        kw.setdefault("generate_first", True)
        opts = common.ai_opts(plan, job_settings or JOB, answers, events, config, calibration, **kw)
        for key in ("linger_s", "job_seconds", "time_limit"):
            if key in kw:
                opts[key] = kw[key]
        res = common.run_gui("ai_flow", opts, show=bool(kw.get("show")))
        self.assertTrue(res["ok"], f"{res.get('error')}\n{res.get('stderr_tail', '')}")
        log = "\n".join(res.get("log", []))
        self.assertNotIn("Traceback", log)
        self.assertNotIn("[AI] error", log)
        for p in res.get("proposals", []):
            self.assertEqual(p.get("posts_while_waiting", []), [], "something was sent while a proposal waited")
        for text in ai_texts(res):
            self.assertIsNone(VOLUME.search(text), text)            # in every run: no volume is shown or written
            words = re.sub(r"\S*[\\/]\S*", "", text)               # (folder names are not the program's words)
            self.assertIsNone(BARE_HOME.search(words), text)         # ... and never "home" without saying which
        self.check_looks(res)
        return res

    def check_looks(self, res):
        """Version 2, in every run: nothing is sent while a look card waits; a look file cannot spend ink;
        a look is no spray run in the run log; no pass is sent before a look was confirmed."""
        cards = res.get("looks", [])
        for lk in cards:
            self.assertEqual(lk.get("posts_while_waiting", []), [], "something was sent while a look card waited")
        files = look_uploads(res)
        for u in files:
            lines = u["text"].splitlines()
            self.assertEqual(ai.look_file_problem(u["text"]), "")
            self.assertFalse(any(re.search(r"\bZ", ln) for ln in lines), "a look file with a pump (Z) word")
            self.assertEqual({ln for ln in lines if ln.startswith("M280")}, {"M280 P0 S0"})     # trigger closed throughout
            self.assertFalse(any(ln.split()[0] in ("G1", "G2", "G3") for ln in lines if ln.strip()), "a spray-speed move")
            self.assertEqual([ln for ln in lines if ln[:4] in ("M106", "M107")][-1], "M107 P0")      # air off at the end
            self.assertEqual((lines[6], lines[-1]), ("G28 X Y", "G28 X Y"))                         # machine home first and last
            travel = [ln for ln in lines if ln.startswith("G0")]
            self.assertEqual(len(travel), 1)
            x, y = (float(v) for v in re.match(r"G0 X(-?[\d.]+) Y(-?[\d.]+) F800$", travel[0]).groups())
            self.assertTrue(0.0 <= x <= 200.0 and 0.0 <= y <= 200.0, travel[0])
            self.assertEqual(u["state"], "Operational")
        rows = (res.get("notes") or {}).get("run_rows") or []
        look_rows = [r for r in rows if "AI controller: LOOK" in str(r.get("comments"))]
        for r in look_rows:
            self.assertEqual((str(r["num_passes"]), str(r["servo_angle"])), ("0", "0"), r)
            self.assertIn("not a spray run", r["comments"])
        passes = pass_uploads(res) if (res.get("notes") or {}).get("full_file") else []
        if passes:
            self.assertTrue(files, "a pass was sent without a look before it")
            confirmed = [lk for lk in cards if (lk.get("answer") == "confirm" and lk.get("pressed"))
                         or (lk.get("then") == "confirm" and lk.get("then_pressed"))]
            self.assertTrue(confirmed, "a pass was sent although Confirm was never pressed")
            first = position(res, passes[0]["n"])
            self.assertGreaterEqual(first, confirmed[0]["n_requests"], "a pass was sent before its look card")
            self.assertLess(files[0]["n"], passes[0]["n"])
            self.assertTrue(all(ai.gcode_layers(p["text"]) for p in passes))
        return files

    def common_end(self, res, full_back=True, work_home=(100.0, 100.0)):
        n = res["notes"]
        self.assertEqual(n["work_home"], list(work_home))           # the saved work home is never touched
        self.assertEqual(n["switch_state"], "normal")
        self.assertEqual(n["phase"], "idle")
        if full_back:
            full = n["full_file"].replace("\r\n", "\n")
            self.assertEqual(n["file_at_end"].replace("\r\n", "\n"), full)       # on disk
            self.assertEqual(uploads(res)[-1]["text"], full)                     # and in OctoPrint
            self.assertEqual(uploads(res)[-1]["form"], {"select": "true", "print": "false"})
            self.assertTrue(n["last_generated_is_current"])


@unittest.skipUnless(common.have_display() and common.have_cv(), "needs a display and OpenCV")
class Flow(FlowBase, unittest.TestCase):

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
        # the files really sent: pass 1 where the look put the job (version 2; the simulated mold lies 3.5 mm
        # right of and 1.0 mm below the work home, the middle of this job's circle 5.25 mm right of it), pass 2
        # and 3 moved from there by exactly what was approved
        files = pass_uploads(res)
        self.assertEqual(len(files), 3)
        self.assertEqual(len(look_uploads(res)), 1)
        base = shift_of(files[0]["text"], n["full_file"])
        self.assertAlmostEqual(base[0], n["base"][0], delta=0.0101)
        self.assertAlmostEqual(base[1], n["base"][1], delta=0.0101)
        self.assertLess(dist((base[0] + 1.75, base[1] + 1.0)), TOL)
        for f, total in zip(files[1:], (P[0]["total"], P[1]["total"])):
            got = shift_of(f["text"], files[0]["text"])
            self.assertAlmostEqual(got[0], total[0], delta=0.0101)
            self.assertAlmostEqual(got[1], total[1], delta=0.0101)
        # the loop closes: each applied shift brings the spray nearer to the middle
        self.assertLess(dist(truth[1]), dist(truth[0]) - 0.4)
        self.assertLess(dist(truth[2]), dist(truth[1]) - 0.2)
        # (70 % of what was read is corrected, and the reading of these pictures is good to TOL)
        left = 0.3 * dist(truth[1]) + 0.7 * TOL
        self.assertLess(dist(truth[2]), left)
        self.assertLess(dist(n["last_card"]["centre"]), left + TOL)
        # one upload and one start per pass, each while the machine was idle
        self.assertEqual(len(spray_starts(res)), 3 + 1)
        self.assertEqual(len(job_posts(res, "start")), 1 + 3 + 1)      # the look, the passes, the normal job
        self.assertTrue(all(f["state"] == "Operational" and f["status"] == 201 for f in files))
        # the record of it
        text = "\n".join(n["records"])
        self.assertEqual(text.count("YOU CHOSE: APPROVE"), 2)
        self.assertIn("JOB STARTED: 3 pass(es)", text)
        self.assertIn("JOB ENDED: all 3 pass(es) were run", text)
        self.assertIn("WANTS Shift the next pass", n["ai_log"])
        self.assertIn("YOU CHOSE: APPROVE", n["ai_log"])
        self.assertEqual(len(n["run_rows"]), 4)                        # the look has a row of its own
        rows = [r for r in n["run_rows"] if "AI controller: LOOK" not in r["comments"]]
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
        self.assertEqual(len(spray_starts(res)), 3)
        self.common_end(res)

    def test_pass_delay_is_kept_between_passes(self):
        """In a whole job the controller waits the pass delay between passes. One job per pass: the next pass
        is not sent before that time has gone by since the last one ended, however fast the answer comes."""
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], job(passes=2, delay=6), answers=["approve"], think_s=0.3)
        files = pass_uploads(res)
        after = [r for r in res["requests"] if r["n"] > spray_starts(res)[0]["n"]]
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
        self.assertEqual(len(spray_starts(res)), 1)
        self.assertIn("you stopped it after pass 1", "\n".join(res["notes"]["records"]))
        self.common_end(res)

    def test_stop_at_a_proposal(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["stop"])
        self.assertEqual(len(pass_uploads(res)), 1)
        self.assertEqual(len(spray_starts(res)), 1)
        text = "\n".join(res["notes"]["records"])
        self.assertIn("YOU CHOSE: STOP", text)
        self.assertIn("you stopped it after pass 1; the remaining 2 pass(es) were not run", text)
        # the ink: one pass sprayed, the two that were not run spent none
        end = next(r for r in res["notes"]["records"] if "JOB ENDED" in r)
        self.assertIn("Ink: 1 of 3 passes sprayed, with a wet spot seen. The 2 passes not run spent no ink.", end)
        self.assertIn("The 2 passes not run spent no ink.", res["notes"]["final_card"])        # and on the card
        self.common_end(res)

    # ---------- ink on the card ----------
    def test_ink_row_counts_the_passes(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve", "unchanged"])
        P = res["proposals"]
        self.assertEqual(len(pass_uploads(res)), 3)
        for i, p in enumerate(P):
            self.assertIn("INK  ", p["card"])
            self.assertIn(p["ink"], p["card"].replace("\n", " "))
            self.assertNotEqual(p["colours"]["approve"], GREY)          # ink seen: the usual buttons
            self.assertNotEqual(p["colours"]["unchanged"], GREY)
        self.assertEqual(P[0]["ink"], "1 pass sprayed so far, with a wet spot seen. Pass 2 spends ink again.")
        self.assertEqual(P[1]["ink"], "2 passes sprayed so far, the last one with a wet spot seen. Pass 3 spends ink again.")
        self.assertEqual(len(P), 2)                                     # the last pass has nothing to answer
        end = next(r for r in res["notes"]["records"] if "JOB ENDED" in r)
        self.assertIn("Ink: 3 of 3 passes sprayed, the last one with a wet spot seen.", end)
        self.assertNotIn("not run", end)
        self.assertIn("3 of 3 passes sprayed, the last one with a wet spot seen.", res["notes"]["final_card"].replace("\n", " "))
        # the run log of the program still gets one row per pass from the program itself; the AI's note in it
        # names the pass, the path centre and the trigger, and nothing of the pump
        notes = [str(r.get("comments") or "") for r in res["notes"]["run_rows"] if str(r.get("num_passes")) == "1"]
        self.assertEqual(len(notes), 3)
        for note in notes:
            self.assertIn("AI controller: pass", note)
            self.assertNotIn("pump", note.lower())
        self.common_end(res)

    def test_ink_row_is_the_same_in_both_pump_modes(self):
        """The card counts passes whatever the pump is set to: nothing of the pump settings reaches it."""
        rows = []
        for mode, value in (("mL/h", 5), ("mL/pass", 0.02)):
            res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], job(passes=2, pump_mode=mode, pump_value=value),
                                answers=["approve"])
            files = pass_uploads(res)
            self.assertEqual(len(files), 2)
            for f in files:
                self.assertRegex(f["text"], PUMP_MOVE)                  # the program still drives the pump as it did
            end = next(r for r in res["notes"]["records"] if "JOB ENDED" in r)
            rows.append((res["proposals"][0]["ink"], end[end.index("Ink:"):]))
            self.common_end(res)
        self.assertEqual(rows[0], rows[1])
        self.assertEqual(rows[0][0], "1 pass sprayed so far, with a wet spot seen. Pass 2 spends ink again.")
        self.assertTrue(rows[0][1].startswith("Ink: 2 of 2 passes sprayed, the last one with a wet spot seen."))

    def test_ink_row_with_the_pump_switched_off(self):
        """The present program has no switch for the pump; the test sets its variable directly. The row then
        names it and says nothing about ink."""
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], job(passes=2, pump_on=False), answers=["unchanged"])
        self.assertEqual(len(pass_uploads(res)), 2)
        self.assertEqual(res["proposals"][0]["ink"], "1 pass run so far; the pump is switched off in the program for this job.")
        end = next(r for r in res["notes"]["records"] if "JOB ENDED" in r)
        self.assertIn("Ink: 2 of 2 passes run; the pump is switched off in the program for this job.", end)
        self.common_end(res)

    def test_double_clicks_and_start_pressed_three_times(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve", "approve"],
                            events={"double_start": True, "double_click": True, "at_proposal_1": "start_again"})
        self.assertEqual(len(pass_uploads(res)), 3)
        self.assertEqual(len(look_uploads(res)), 1)                         # one look, however often Start was pressed
        self.assertEqual(len(job_posts(res, "start")), 1 + 3)
        self.assertEqual(res["proposals"][0]["posts_on_second_start"], 0)   # Start Print while a proposal waits: nothing sent
        text = "\n".join(res["notes"]["records"])
        self.assertEqual(text.count("JOB STARTED"), 1)
        self.assertEqual(text.count("YOU CHOSE: CONFIRM"), 1)               # the look card was double-clicked too
        self.assertEqual(text.count("YOU CHOSE"), 3)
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
        # the sprayed path reaches from the work home 10.5 mm to the right, to X = 199.8, and the simulated mold
        # lies where the job expects it (the look moves nothing; for a shape this wide the mold is seen far
        # enough from the checked view that a second look is taken): another 0.5 mm would cross the 200 mm bed limit
        res = self.run_flow([dict(e0_mm=(0.9, 0.0), ink=INK)], job(passes=2, work_home=(189.3, 100)), answers=["auto"],
                            look=[dict(view=(5.25, 0.0)), {}])
        self.assertEqual(len(look_uploads(res)), 2)
        self.assertLess(dist(res["notes"]["base"]), TOL)
        p = res["proposals"][0]
        self.assertGreater(p["centre"][0], 0.7)
        self.assertEqual(p["step"], [0.0, 0.0])
        self.assertIn("leave the bed", p["why"])
        self.assertEqual(p["answer"], "unchanged")
        files = pass_uploads(res)
        self.assertEqual(files[1]["text"], files[0]["text"])
        self.assertAlmostEqual(max(float(x) for x in re.findall(r"^G1 X(-?[\d.]+)", files[0]["text"], re.M)), 199.8, delta=TOL)
        self.assertEqual(res["notes"]["work_home"], [189.3, 100.0])

    # ---------- stopping at any moment ----------
    def test_estop_in_the_middle_of_a_pass(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve"], events={"during_pass_2": "estop"})
        self.assertIn("M112", res["commands"])
        m112 = next(r["n"] for r in res["requests"] if r["method"] == "POST" and "M112" in str(r.get("json")))
        self.assertEqual([r for r in job_posts(res, "start") if r["n"] > m112], [])
        self.assertEqual([u for u in pass_uploads(res) if u["n"] > m112], [])
        self.assertEqual(len(spray_starts(res)), 2)
        self.assertIn("E-STOP was pressed", "\n".join(res["notes"]["records"]))
        self.assertIn("Passes run: 1 of 3", "\n".join(res["notes"]["records"]))
        # ink: pass 2 was cut short, so it may have sprayed; pass 3 was never run
        end = next(r for r in res["notes"]["records"] if "JOB ENDED" in r)
        self.assertIn("Ink: 1 of 3 passes sprayed, with a wet spot seen. Pass 2 was cut short: it may have spent part "
                      "of its ink. The 1 pass not run spent no ink.", end)
        self.common_end(res)

    def test_estop_while_a_proposal_waits(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], events={"at_proposal_1": "estop"})
        p = res["proposals"][0]
        self.assertIn("M112", res["commands"])
        self.assertEqual(p["after_estop_buttons"], ["disabled"] * 3)
        self.assertEqual(p["uploads_after_estop_click"], 0)          # the card's buttons are dead after E-STOP
        self.assertEqual(len(spray_starts(res)), 1)
        self.assertIn("E-STOP was pressed", "\n".join(res["notes"]["records"]))
        self.common_end(res)

    def test_stop_print_in_the_middle_of_a_pass(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], events={"during_pass_1": "stop"})
        self.assertEqual(len(job_posts(res, "cancel")), 1)
        self.assertEqual(len(spray_starts(res)), 1)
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

    # (cfg_for_passes: set once the look is over, so that the look itself has the usual time)
    def test_no_recording(self):
        res = self.run_flow([dict(mode="none")], job(passes=2), answers=["auto"], cfg_for_passes={"recording_wait_s": 2.0})
        self.no_reading(res, "no recording")

    def test_unreadable_pictures(self):
        res = self.run_flow([dict(mode="garbage")], job(passes=2), answers=["auto"])
        self.no_reading(res, "only 0 of 18 pictures of the pass could be read")

    def test_wrong_folder(self):
        """Version 2: without the recordings the look finds no mold, so no pass is sprayed at all."""
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], job(passes=2), looks=["confirm", "stop"],
                            config={"recordings_dir": os.path.join(common.tmp_root(), "no_such_folder"), "recording_wait_s": 2.0})
        self.assertIn("Recordings folder not found", res["notes"]["card_on"])     # said when the switch is turned on
        lk = res["looks"][0]
        self.assertFalse(lk["found"])
        self.assertRegex(lk["card"], "Mold not found")
        self.assertRegex(lk["card"].replace("\n", " "), "does not exist|not found")
        self.assertEqual(lk["buttons"]["approve"][1], "disabled")
        self.assertFalse(lk["pressed"])
        self.assertEqual(lk["posts_after_dead_button"], 0)
        self.assertEqual(pass_uploads(res), [])
        self.assertEqual(spray_starts(res), [])
        self.assertEqual(res["proposals"], [])
        self.common_end(res)

    def test_recording_of_another_job(self):
        res = self.run_flow([dict(mode="wrong", e_mm=(-0.9, 0.4), ink=INK)], job(passes=2), answers=["auto"],
                            cfg_for_passes={"recording_wait_s": 2.0})
        self.no_reading(res, "not the pass that was sent")

    def test_recorder_still_writing(self):
        res = self.run_flow([dict(mode="unfinished", e0_mm=(-0.9, 0.4), ink=INK)], job(passes=2), answers=["auto"],
                            cfg_for_passes={"recording_wait_s": 2.0})
        p = res["proposals"][0]
        self.assertIn("had not finished", p["card"])
        self.common_end(res)

    # ---------- OctoPrint in trouble ----------
    def test_upload_refused(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve"],
                            events={"fail_at_proposal_1": ["POST", "/api/files/local", 500, 1]},
                            cfg_for_passes={"start_timeout_s": 8.0})
        self.assertEqual(len(spray_starts(res)), 1)                  # pass 2 never started
        self.assertIn("pass 2 did not start within 8 s", "\n".join(res["notes"]["records"]))
        self.common_end(res)

    def test_start_refused(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve"],
                            events={"fail_at_proposal_1": ["POST", "/api/job", 409, 1]},
                            cfg_for_passes={"start_timeout_s": 8.0})
        self.assertEqual(len([r for r in spray_starts(res) if r["status"] == 204]), 1)
        self.assertIn("pass 2 did not start within 8 s", "\n".join(res["notes"]["records"]))
        self.common_end(res)

    def test_setting_changed_while_a_proposal_waits(self):
        res = self.run_flow([dict(e0_mm=(-0.9, 0.4), ink=INK)], answers=["approve"], events={"at_proposal_1": "change_setting"})
        self.assertEqual(len(spray_starts(res)), 1)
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
        self.assertEqual(len(spray_starts(res)), 5 + 1)
        self.assertEqual(res["notes"]["angle_box"], "29")
        # the ink row counts the dry passes; Unclog itself moves no pump
        self.assertEqual(P[0]["ink"], "1 pass sprayed so far, with a wet spot seen. Pass 2 spends ink again.")
        self.assertEqual(P[1]["ink"], "2 passes sprayed so far, the last 1 with no wet spot seen. Pass 3 spends ink again.")
        self.assertEqual(P[2]["ink"], "3 passes sprayed so far, the last 2 with no wet spot seen. Unclog has no pump move "
                                      "in its file; pass 4 after it spends ink again.")
        self.assertNotRegex(unclog[0]["text"], PUMP_MOVE)                       # true of the file that was really sent
        for f in files:
            self.assertRegex(f["text"], PUMP_MOVE)                              # (a pass file has pump moves)
        after = P[2]["after_unclog_card"]
        self.assertEqual(after["ink"], "3 passes sprayed so far, the last 2 with no wet spot seen. Unclog was run (no pump "
                                       "move in its file). Pass 4 spends ink again.")
        self.assertIn("INK  ", after["card"])
        self.assertIn("4 passes sprayed so far, the last one with a wet spot seen.", P[3]["ink"])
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
        self.assertEqual(p["ink"], "1 pass sprayed so far, with no wet spot confirmed (can't tell). Pass 2 spends ink again.")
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
        self.assertEqual(p["ink"], "1 pass sprayed so far, with no wet spot confirmed (can't tell). Pass 2 spends ink again.")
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
        files = [u for u in uploads(res) if u["name"] == "raster.gcode" and not is_look(u["text"])]
        # Generate, pass 1 at 29, pass 2 at 27; then (version 2) the operator's own starting angle goes back
        # into the Trigger box and the whole job is put back with it
        self.assertEqual([set(angle_in(f["text"])) for f in files], [{29}, {29}, {27}, {29}])
        self.assertEqual(res["notes"]["angle_box"], "29")
        said = "Trigger angle last in use: 27 degrees. The Trigger box is back at your starting angle, 29 degrees."
        self.assertIn(said, "\n".join(res["notes"]["records"]))
        self.assertIn(said, res["notes"]["final_card"].replace("\n", " "))
        self.assertEqual(res["notes"]["limits"], [23.0, 35.0])       # 6 degrees either side of the operator's start
        self.common_end(res)

    def test_brush_put_back_differently(self):
        """Nozzle tip 6 px to the side of where the reference has it: the landing place is taken to have moved
        with it, so the reading stays right without a new reference."""
        res = self.run_flow([dict(e_mm=(-0.6, 0.3), ink=INK, tip_shift=(6.0, -2.0))], job(passes=2), answers=["auto"])
        p = res["proposals"][0]
        self.assertEqual(p["spot"], "seen")
        self.assertLess(dist((p["centre"][0] + 0.6, p["centre"][1] - 0.3)), TOL)


if __name__ == "__main__":
    unittest.main(verbosity=2)
