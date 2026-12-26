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


def ai_flow(ctx):
    """A job with the AI controller on. opts["flow"]:
        job      the settings (as for setup_job)
        answers  what to press on each card: "approve", "unchanged", "stop",
                 "auto" (approve when there is something to approve, else unchanged)
        events   things that happen at given moments, see below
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
    ctx.press(G["start_print_button"])
    if events.get("double_start"):
        ctx.press(G["start_print_button"])
        G["start_print"]()                      # and once more, as fast as a call can be
    proposals = []
    answers = list(flow.get("answers", []))
    shots = dict(flow.get("shots", {}))
    while True:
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
