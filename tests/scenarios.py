"""What the tests do at the GUI. Each scenario is a generator run on the
controller's own event loop (see gui_harness.py): `yield seconds` waits,
`yield ctx.until(condition, timeout, what)` waits for something to happen.
Buttons are pressed with ctx.press(), which does nothing on a greyed-out
button, as a real click would."""
import os
import time


def started(ctx):
    """The GUI is up, has found the (fake) printer and is idle."""
    return ctx.until(lambda: ctx.idle() and "G28 X Y" in ctx.fake.commands, 40, "start-up: printer idle and homed")


def posts(ctx, path=None):
    return [r for r in ctx.fake.requests if r["method"] == "POST" and (path is None or r["path"] == path)]


def run_over(ctx):
    return ctx.until(lambda: ctx.idle() and (ctx.fake.job is None or not ctx.fake.job["active"]), 40, "the run to be over")


def seen_progress(ctx, frac):
    """The GUI has polled the held job's position (so what it does next does not depend on timing)."""
    def cond():
        j = ctx.fake.job
        p = ctx.g("_run_evidence").get("last_known_progress") or {}
        return bool(j) and p.get("filepos") == int(round(frac * len(ctx.fake.files[j["name"]]))) and ctx.state() == "Printing"
    return ctx.until(cond, 30, f"the GUI to see the job at {frac:.0%}")


def smoke(ctx):
    yield started(ctx)
    ctx.note("tabs", list(ctx.g("tabview")._tab_dict.keys()))
    ctx.note("ai_module", ctx.g("ai_controller") is not None)
    ai = ctx.ai
    ctx.note("ai_available", None if ai is None else ai.available)
    ctx.note("switch_state", None if ai is None else str(ai.switch.cget("state")))
    ctx.note("status", None if ai is None else ai.status_var.get())
    ctx.note("card", None if ai is None else ai.card.get("1.0", "end").strip())
    # a normal one-pass job still runs
    ctx.setup_job(shape="Circle", width=12, path="ZigZag", passes=1, work_home=(100, 100), angle=29)
    ctx.press(ctx.g("generate_button"))          # Start Print is greyed out until a job has been generated
    yield ctx.until(lambda: len(posts(ctx, "/api/files/local")) >= 2, 20, "Generate")
    yield 0.3
    ctx.press(ctx.g("start_print_button"))
    yield ctx.until(lambda: ctx.state() == "Printing", 20, "the job to start")
    yield run_over(ctx)
    ctx.note("starts", sum(1 for r in posts(ctx, "/api/job") if r["json"] == {"command": "start"}))


def baseline(ctx):
    """The same session for the original and the new controller, AI switch
    never touched: generate a range of jobs, then Start, Pause/Resume, Stop,
    E-STOP and Unclog. The fake printer is held at fixed positions so that
    nothing depends on timing."""
    G = ctx.G
    yield started(ctx)
    files = {}
    for i, job in enumerate(ctx.opts["jobs"]):
        before = len(posts(ctx, "/api/files/local"))
        ctx.setup_job(**job)
        ctx.press(G["generate_button"])
        if G["path_file"] and len(ctx.boxes) == ctx.out.get("_boxes_seen", 0):
            yield ctx.until(lambda: len(posts(ctx, "/api/files/local")) >= before + 2, 20, f"job {i}: preview and file uploaded")
            files[str(i)] = ctx.job_file().decode("latin-1")
        else:
            files[str(i)] = None                     # the controller refused this job (it said why in a box)
        ctx.out["_boxes_seen"] = len(ctx.boxes)
        yield 0.05
    ctx.note("files", files)

    ctx.setup_job(**ctx.opts["run_job"])
    # 1. start, runs to the end
    ctx.press(G["start_print_button"])
    yield ctx.until(lambda: ctx.state() == "Printing", 20, "run 1 to start")
    yield run_over(ctx)
    yield 0.6
    # 2. start, pause at 40 %, resume, runs to the end
    ctx.fake.hold_at = 0.4
    ctx.press(G["start_print_button"])
    yield seen_progress(ctx, 0.4)
    ctx.press(G["pause_print_button"])
    yield ctx.until(lambda: ctx.state() == "Paused", 20, "the pause")
    yield 0.8
    ctx.press(G["resume_print_button"])
    yield ctx.until(lambda: ctx.state() == "Printing", 20, "the resume")
    ctx.fake.release()
    yield run_over(ctx)
    yield 0.6
    # 3. start, Stop Print at 30 %
    ctx.fake.hold_at = 0.3
    ctx.press(G["start_print_button"])
    yield seen_progress(ctx, 0.3)
    ctx.press(G["stop_print_button"])
    ctx.fake.hold_at = None
    yield run_over(ctx)
    yield 1.0
    # 4. start, E-STOP at 30 %; the controller resets the board by itself
    ctx.fake.hold_at = 0.3
    ctx.press(G["start_print_button"])
    yield seen_progress(ctx, 0.3)
    ctx.press(G["estop_button"])
    ctx.fake.hold_at = None
    yield ctx.until(lambda: "M112" in ctx.fake.commands, 10, "M112")
    yield ctx.until(lambda: ctx.idle() and not G["_reset_in_progress"], 40, "the reset after E-STOP")
    yield 1.0
    # 5. Unclog
    ctx.press(G["unclog_button"])
    yield ctx.until(lambda: ctx.state() == "Printing" and G["_unclog_active"], 20, "Unclog to start")
    yield run_over(ctx)
    yield 1.0
    ctx.note("ai_tab", "AI" in G["tabview"]._tab_dict)


def pass_files(ctx):
    """For each job: the whole file as the controller writes it, and the file
    the AI controller writes for each single pass (path not shifted), to be
    compared by the test. Nothing is started."""
    import ai_controller as mod
    G, ai = ctx.G, ctx.ai
    yield started(ctx)
    out = []
    for i, job in enumerate(ctx.opts["jobs"]):
        before = len(posts(ctx, "/api/files/local"))
        ctx.setup_job(**job)
        ctx.press(G["generate_button"])
        yield ctx.until(lambda: len(posts(ctx, "/api/files/local")) >= before + 2, 20, f"job {i}: Generate")
        full = ctx.job_file().decode("latin-1")
        ends = list(G["_pass_end_bytes"])
        passes = mod.split_passes(list(G["original_paths"]), G["_dwells_per_pass"](G["original_paths"]))
        texts = []
        for one in passes:
            assert ai._write_pass(mod.shifted_paths(one, 0.0, 0.0))
            texts.append(ctx.job_file().decode("latin-1"))
        moved = []
        assert ai._write_pass(mod.shifted_paths(passes[-1], -0.37, 0.21))
        moved = ctx.job_file().decode("latin-1")
        assert G["write_gcode"](G["path_file"], G["original_paths"])       # as it was
        again = ctx.job_file().decode("latin-1")
        out.append({"job": job, "full": full, "pass_ends": ends, "passes": texts, "moved_last": moved, "again": again,
                    "n": int(G["NUM_PASSES"])})
        yield 0.05
    ctx.note("jobs", out)


def card_text(ai):
    return ai.card.get("1.0", "end").strip()


def proposal_snapshot(ctx):
    ai = ctx.ai
    p = dict(ai.pending or {})
    keep = {k: p.get(k) for k in ("pass_no", "passes", "last", "spot", "saw", "wants", "why", "warn", "step", "total",
                                  "angle_from", "angle_to", "unclog", "changes", "centre", "after_unclog", "seconds",
                                  "ink")}
    keep.update(card=card_text(ai), status=ai.status_var.get(), t=time.time(), n_requests=len(ctx.fake.requests),
                colours={"approve": ai.approve_button.cget("fg_color"), "unchanged": ai.unchanged_button.cget("fg_color"),
                         "stop": ai.stop_button.cget("fg_color")},
                buttons={"approve": [ai.approve_button.cget("text"), str(ai.approve_button.cget("state"))],
                         "unchanged": [ai.unchanged_button.cget("text"), str(ai.unchanged_button.cget("state"))],
                         "stop": [ai.stop_button.cget("text"), str(ai.stop_button.cget("state"))]},
                angle_box=ctx.g("servoDegreetb").get(), work_home=[ctx.g("WORK_HOME_X"), ctx.g("WORK_HOME_Y")],
                state=ctx.state())
    return keep


LOOK_RUNNING = ("look_starting", "look", "look_reading")


def look_snapshot(ctx):
    """The card of a look as it waits (version 2)."""
    ai = ctx.ai
    p = dict(ai.pending or {})
    res, plan = dict(p.get("res") or {}), p.get("plan")
    keep = {k: res.get(k) for k in ("found", "why", "mold", "head", "view", "opening_mm", "apart_mm", "pictures", "path",
                                    "seconds")}
    keep.update(n=p.get("n"), ok=p.get("ok"), second_of=p.get("second_of"), home=p.get("home"),
                plan=None if plan is None else {k: plan.get(k) for k in ("shift", "dist", "from_home", "problem", "closer",
                                                                         "view_off", "fit", "margin")},
                has_picture=bool(p.get("png")), picture_bytes=len(p.get("png") or b""),
                picture_on_card=ai._photo is not None and ai.picture.winfo_manager() == "grid",
                picture_size=None if ai._photo is None else [ai._photo.width(), ai._photo.height()],
                on_screen=bool(ai.card._textbox.winfo_viewable()), fits=ai._card_fits(),
                history_hidden=ai.history.winfo_manager() == "")
    keep.update(look_state(ctx))
    keep.update(t=time.time(), n_requests=len(ctx.fake.requests))
    return keep


def look_state(ctx):
    """What the card, the buttons and the status line say right now."""
    ai = ctx.ai
    return dict(card=card_text(ai), status=ai.status_var.get(),
                colours={"approve": ai.approve_button.cget("fg_color"), "unchanged": ai.unchanged_button.cget("fg_color"),
                         "stop": ai.stop_button.cget("fg_color")},
                buttons={"approve": [ai.approve_button.cget("text"), str(ai.approve_button.cget("state"))],
                         "unchanged": [ai.unchanged_button.cget("text"), str(ai.unchanged_button.cget("state"))],
                         "stop": [ai.stop_button.cget("text"), str(ai.stop_button.cget("state"))]},
                angle_box=ctx.g("servoDegreetb").get(), work_home=[ctx.g("WORK_HOME_X"), ctx.g("WORK_HOME_Y")],
                state=ctx.state(), phase=ai.phase)


def run_looks(ctx, looks, handled):
    """From Start Print (or an answer on a look card) until the next look
    card waits, pass 1 has been sent, or the job is over. An event
    "during_look_<n>" happens while look n runs."""
    G, ai, events = ctx.G, ctx.ai, ctx.opts["flow"].get("events", {})
    while ai.job is not None and ai.phase in LOOK_RUNNING:
        n = ai.job["looks"]
        ev = events.get(f"during_look_{n}")
        if ev and n not in handled:
            handled.add(n)
            ctx.fake.hold_at = 0.4
            yield ctx.until(lambda: ctx.state() == "Printing" and (ctx.fake.progress() or 0) >= 0.39, 60, f"look {n} at 40 %")
            ctx.note(f"phase_during_look_{n}", ai.phase)
            ctx.note(f"status_during_look_{n}", ai.status_var.get())
            if ev == "estop":
                ctx.press(G["estop_button"])
            elif ev == "stop":
                ctx.press(G["stop_print_button"])
            elif ev == "pause_resume":
                ctx.press(G["pause_print_button"])
                yield ctx.until(lambda: ctx.state() == "Paused", 30, "the pause")
                yield 0.5
                ctx.press(G["resume_print_button"])
                yield ctx.until(lambda: ctx.state() == "Printing", 30, "the resume")
            elif ev == "close":
                ctx.note("closed_during", ai.phase)
                return
            ctx.fake.hold_at = None
            ctx.fake.release()
        yield ctx.until(lambda: ai.job is None or ai.phase not in LOOK_RUNNING or ai.job["looks"] != n, 150,
                        f"look {n} to be read")


def look_cards(ctx):
    """Every look of a job with its card, until pass 1 has been sent or the
    job is over. opts["flow"]:
        looks   what to press on each look card: "confirm", "again", "stop"
        events  "during_look_<n>": "estop" | "stop" | "pause_resume" | "close"
                "at_look_<card>": a list of things done while that card waits, each one of
                    {"angle": text}      typed into the program's Trigger box
                    {"home": [x, y]}     the work home set (as Set Work Home does)
                    "change_setting"     another setting changed (the feed rate)
                    "start_again"        Start Print pressed once more
                    "estop" | "close"
    Returns True when the scenario is over (window closed)."""
    G, ai, flow = ctx.G, ctx.ai, ctx.opts["flow"]
    events = flow.get("events", {})
    shots = dict(flow.get("shots", {}))
    answers = list(flow.get("looks", []))
    looks, handled = [], set()
    ctx.out["looks"] = looks
    while True:
        yield from run_looks(ctx, looks, handled)
        if ctx.out.get("notes", {}).get("closed_during"):
            return True
        if ai.job is None or ai.phase != "look_card":
            return False
        snap = look_snapshot(ctx)
        looks.append(snap)
        k = len(looks)
        if f"look{k}" in shots:
            yield 0.5
            ctx.shot(shots[f"look{k}"])
        yield float(flow.get("think_s", 0.8))       # nothing may be sent while the card waits
        snap["posts_while_waiting"] = [r["path"] for r in ctx.fake.requests[snap["n_requests"]:] if r["method"] == "POST"]
        for act in events.get(f"at_look_{k}", []):
            if act == "estop":
                ctx.press(G["estop_button"])
                yield ctx.until(lambda: ai.job is None, 15, "the job to end on E-STOP")
                snap["after_estop_buttons"] = [str(b.cget("state")) for b in (ai.approve_button, ai.unchanged_button, ai.stop_button)]
                n = len(posts(ctx, "/api/files/local"))
                ai._on_approve()                    # even a call straight to the handler must do nothing now
                ai._on_unchanged()
                yield 0.5
                snap["uploads_after_estop_click"] = len(posts(ctx, "/api/files/local")) - n
                yield ctx.until(lambda: ctx.idle() and not G["_reset_in_progress"], 60, "the reset after E-STOP")
                return False
            if act == "close":
                ctx.note("closed_during", ai.phase)
                return True
            if act == "change_setting":
                ctx.type_into(G["feedratetb"], 150)
                G["setFeedrate"]()
            elif act == "start_again":
                n = len(posts(ctx))
                ctx.press(G["start_print_button"])
                yield 0.5
                snap["posts_on_second_start"] = len(posts(ctx)) - n
            elif isinstance(act, dict) and "angle" in act:
                ctx.type_into(G["servoDegreetb"], act["angle"])
            elif isinstance(act, dict) and "home" in act:
                G["set_work_home"](float(act["home"][0]), float(act["home"][1]), " (test)")
            yield 0.7                               # the card follows within a tick of the clock
            snap.setdefault("after", []).append(dict(look_state(ctx), act=act))
            if f"look{k}_after" in shots:
                ctx.shot(shots[f"look{k}_after"])
        answer = answers.pop(0) if answers else "confirm"
        snap["answer"] = answer
        button = {"confirm": ai.approve_button, "again": ai.unchanged_button, "stop": ai.stop_button}[answer]
        n_posts = len(posts(ctx))
        snap["pressed"] = ctx.press(button)
        if events.get("double_click"):
            ctx.press(button)
            button.invoke()
        if not snap["pressed"]:
            # a greyed-out button: even a call straight to its handler sends nothing
            ai._on_approve() if answer == "confirm" else None
            yield 0.6
            snap["posts_after_dead_button"] = len(posts(ctx)) - n_posts
            snap["phase_after_dead_button"] = ai.phase
            nxt = answers.pop(0) if answers else "stop"
            snap["then"] = nxt
            snap["then_pressed"] = ctx.press({"confirm": ai.approve_button, "again": ai.unchanged_button,
                                              "stop": ai.stop_button}[nxt])


def ai_done(ctx):
    ai = ctx.ai
    return ai.job is None and ai.restore is None and ctx.idle()


def wrap_up(ctx):
    ai, G = ctx.ai, ctx.G
    ctx.note("records", list(ai.records))
    ctx.note("final_status", ai.status_var.get())
    ctx.note("final_card", card_text(ai))
    ctx.note("angle_box", G["servoDegreetb"].get())
    ctx.note("work_home", [G["WORK_HOME_X"], G["WORK_HOME_Y"]])
    ctx.note("last_generated_is_current", G["_last_generated_params"] == G["_current_gen_snapshot"]())
    ctx.note("switch_state", str(ai.switch.cget("state")))
    ctx.note("phase", ai.phase)
    last = ai.pending or {}
    ctx.note("last_card", {k: last.get(k) for k in ("pass_no", "spot", "centre", "last", "warn", "wants")})
    try:
        ctx.note("file_at_end", ctx.job_file().decode("latin-1"))
    except OSError:
        ctx.note("file_at_end", None)
    day = time.strftime("%Y-%m-%d")
    try:
        with open(os.path.join(G["SPRAY_LOG_DIR"], day, "ai_controller.log"), encoding="utf-8") as f:
            ctx.note("ai_log", f.read())
    except OSError:
        ctx.note("ai_log", None)
    ctx.note("run_rows", [row for _, row in G["read_run_records"]()])
    if ctx.recorder is not None:
        ctx.note("recordings", list(ctx.recorder.folders))
        ctx.note("truth", list(ctx.recorder.truth))
        ctx.note("look_truth", list(ctx.recorder.looks))
        ctx.note("sim_mold", None if ctx.recorder.mold is None else list(ctx.recorder.mold))


def ai_flow(ctx):
    """A job with the AI controller on. opts["flow"]:
        job      the settings (as for setup_job)
        looks    what to press on each look card (see look_cards); "confirm" when the list runs out
        answers  what to press on each card: "approve", "unchanged", "stop",
                 "auto" (approve when there is something to approve, else unchanged)
        refusals settings with which Start Print is pressed first and must be refused, each
                 {"angle": text} (the Trigger box) and/or {"air": False} (Auto Air); put right again afterwards
        events   things that happen at given moments, see below and look_cards
    """
    G, ai, flow = ctx.G, ctx.ai, ctx.opts["flow"]
    events = flow.get("events", {})
    yield started(ctx)
    ctx.setup_job(**flow["job"])
    if flow.get("generate_first"):
        ctx.press(G["generate_button"])
        yield ctx.until(lambda: len(posts(ctx, "/api/files/local")) >= 2, 20, "Generate")
        ctx.note("full_file", ctx.job_file().decode("latin-1"))
    G["tabview"].set("AI")
    ai.switch.toggle()
    yield 0.2
    ctx.shot("02_on_waiting")
    ctx.note("status_on", ai.status_var.get())
    ctx.note("card_on", card_text(ai))
    if flow.get("air_off"):
        G["AIR_CUT_VAR"].set(False)
    shots = dict(flow.get("shots", {}))
    refusals = []
    for bad in flow.get("refusals", []):        # Start Print with something the AI controller must refuse
        if "angle" in bad:
            ctx.type_into(G["servoDegreetb"], bad["angle"])
        if "air" in bad:
            G["AIR_CUT_VAR"].set(bool(bad["air"]))
        n0, b0 = len(ctx.fake.requests), len(ctx.boxes)
        ctx.press(G["start_print_button"])
        yield 0.8
        refusals.append({"what": bad, "job": ai.job is not None, "status": ai.status_var.get(), "card": card_text(ai),
                         "posts": [r["path"] for r in ctx.fake.requests[n0:] if r["method"] == "POST"],
                         "boxes": len(ctx.boxes) - b0, "tab": G["tabview"].get(), "phase": ai.phase,
                         "file_is_whole_job": ctx.job_file().decode("latin-1") == ctx.out["notes"].get("full_file")})
        if "refusal" in shots and len(refusals) == 1:
            ctx.shot(shots["refusal"])
        ctx.type_into(G["servoDegreetb"], flow["job"].get("angle", 29))     # as it was
        G["AIR_CUT_VAR"].set(True)
        ctx.note("refusals", refusals)
    n_before_start = len(ctx.fake.requests)
    ctx.press(G["start_print_button"])
    if events.get("double_start"):
        ctx.press(G["start_print_button"])
        G["start_print"]()                      # and once more, as fast as a call can be
    proposals = []
    answers = list(flow.get("answers", []))
    if ai.job is None:                           # the job was refused (no angle, Auto Air off, ...)
        yield 0.8
        ctx.note("refused", {"status": ai.status_var.get(), "card": card_text(ai),
                             "posts": [r["path"] for r in ctx.fake.requests[n_before_start:] if r["method"] == "POST"]})
        if "refused" in shots:
            ctx.shot(shots["refused"])
    closed = yield from look_cards(ctx)          # version 2: the look(s) before pass 1
    if closed:
        wrap_up(ctx)
        return
    ai.cfg.update(flow.get("cfg_for_passes") or {})      # e.g. a short wait for the recording of a pass only
    if ai.job is not None:
        ctx.note("base", list(ai.job["base"]))
        ctx.note("mold_confirmed", None if ai.job["mold"] is None else list(ai.job["mold"]))
        ctx.note("angle_start", ai.job["angle_start"])
        ctx.note("limits", [ai.job["cfg"]["angle_min_deg"], ai.job["cfg"]["angle_max_deg"]])
        ctx.note("pass1_card", card_text(ai))
        if "pass1" in shots:
            yield 0.3
            ctx.shot(shots["pass1"])
    while ai.job is not None:
        k = len(proposals) + 1
        ev = events.get(f"during_pass_{k}")
        if ev:
            ctx.fake.hold_at = 0.4
            yield ctx.until(lambda: ctx.state() == "Printing" and (ctx.fake.progress() or 0) >= 0.39, 40, f"pass {k} at 40 %")
            if ev == "estop":
                ctx.press(G["estop_button"])
            elif ev == "stop":
                ctx.press(G["stop_print_button"])
            elif ev == "pause_resume":
                ctx.press(G["pause_print_button"])
                yield ctx.until(lambda: ctx.state() == "Paused", 20, "the pause")
                yield 0.5
                ctx.press(G["resume_print_button"])
                yield ctx.until(lambda: ctx.state() == "Printing", 20, "the resume")
            elif ev == "close":
                ctx.note("closed_during", ai.phase)
                wrap_up(ctx)
                return
            ctx.fake.hold_at = None
            ctx.fake.release()
        yield ctx.until(lambda: ai.phase == "proposal" or ai.job is None, 90, f"the proposal after pass {k}")
        if ai.job is None:
            break
        snap = proposal_snapshot(ctx)
        proposals.append(snap)
        ctx.out["proposals"] = proposals
        if str(k) in shots:
            yield 0.4
            ctx.shot(shots[str(k)])
        # nothing may be sent while the card waits
        yield float(flow.get("think_s", 0.8))
        snap["posts_while_waiting"] = [r["path"] for r in ctx.fake.requests[snap["n_requests"]:] if r["method"] == "POST"]
        ev = events.get(f"at_proposal_{k}")
        if ev == "estop":
            ctx.press(G["estop_button"])
            yield ctx.until(lambda: ai.job is None, 10, "the job to end on E-STOP")
            snap["after_estop_buttons"] = [str(b.cget("state")) for b in (ai.approve_button, ai.unchanged_button, ai.stop_button)]
            n = len(posts(ctx, "/api/files/local"))
            ai._on_approve()                    # even a call straight to the handler must do nothing now
            ai._on_unchanged()
            yield 0.5
            snap["uploads_after_estop_click"] = len(posts(ctx, "/api/files/local")) - n
            yield ctx.until(lambda: ctx.idle() and not G["_reset_in_progress"], 40, "the reset after E-STOP")
            break
        if ev == "close":
            ctx.note("closed_during", ai.phase)
            wrap_up(ctx)
            return
        inject = events.get(f"fail_at_proposal_{k}")
        if inject:                               # the next such request to the fake OctoPrint fails
            ctx.fake.fail[(inject[0], inject[1])] = [int(inject[2]), int(inject[3])]
        if ev == "change_setting":
            ctx.type_into(G["feedratetb"], 150)
            G["setFeedrate"]()
        if ev == "hand_unclog":
            ctx.press(G["unclog_button"])
            yield ctx.until(lambda: G["_unclog_active"], 20, "Unclog by hand")
            yield run_over(ctx)
            yield 0.5
        if ev == "start_again":
            n = len(posts(ctx))
            ctx.press(G["start_print_button"])
            yield 0.5
            snap["posts_on_second_start"] = len(posts(ctx)) - n
        answer = answers.pop(0) if answers else "auto"
        if answer == "auto":
            answer = "approve" if snap["buttons"]["approve"][1] == "normal" else "unchanged"
        snap["answer"] = answer
        button = {"approve": ai.approve_button, "unchanged": ai.unchanged_button, "stop": ai.stop_button}[answer]
        snap["pressed"] = ctx.press(button)
        if events.get("double_click"):
            ctx.press(button)
            button.invoke()
        if events.get("stop_in_delay"):
            yield ctx.until(lambda: ai.phase == "delay" or ai.job is None, 10, "the pass delay")
            snap["delay_status"] = ai.status_var.get()
            snap["stop_enabled_in_delay"] = str(ai.stop_button.cget("state"))
            yield 0.5
            ctx.press(ai.stop_button)
            break
        if snap.get("unclog") and answer == "approve":
            yield ctx.until(lambda: ai.phase == "proposal" and (ai.pending or {}).get("after_unclog") or ai.job is None, 60,
                            "the card after Unclog")
            if ai.job is None:
                break
            after = proposal_snapshot(ctx)
            snap["after_unclog_card"] = after
            if "unclog" in shots:
                yield 0.4
                ctx.shot(shots["unclog"])
            ctx.press(ai.approve_button)
        if answer == "stop":
            break
    yield ctx.until(lambda: ai_done(ctx), 90, "the job to end and the full file to be put back")
    ctx.out["proposals"] = proposals
    if "end" in shots:
        yield 0.4
        ctx.shot(shots["end"])
    yield 1.0
    wrap_up(ctx)
    if flow.get("then_normal_job"):
        # AI off again: Start Print must run the whole job as it always did
        ai.switch.toggle()
        n = len(posts(ctx, "/api/files/local"))
        ctx.press(G["start_print_button"])
        yield ctx.until(lambda: len(posts(ctx, "/api/files/local")) > n and ctx.state() == "Printing", 30, "the normal job")
        yield run_over(ctx)
        ctx.note("normal_job_file", posts(ctx, "/api/files/local")[-1]["files"]["file"]["text"])


def look(ctx):
    """Pictures of the panel while it is off (only with --show)."""
    yield started(ctx)
    ctx.g("tabview").set("AI")
    yield 0.6
    ctx.shot(ctx.opts.get("shot", "01_off"))
    yield 0.2
