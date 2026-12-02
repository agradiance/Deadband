"""
Deadband experiment dashboard (FastHTML + MonsterUI).

    python main.py                         connect to the robot at 192.168.4.1:80
    python main.py --robot 127.0.0.1 --robot-port 8080    (fake_robot.py)

Then open http://localhost:5001 in your browser.

The app is the robot's WiFi client, so close the Processing DigitalTwin while it
runs (the robot accepts one client at a time). Every line from the robot is saved
to ../data/session_YYYYMMDD_HHMMSS.csv as it arrives.
"""

import argparse
import os
from datetime import datetime
from pathlib import Path

from fasthtml.common import *
from monsterui.all import *
from starlette.responses import Response, FileResponse

import analysis as an
from assets import HERE, STATIC_DIR, theme_headers, fasthtml_default_scripts, load_mapping, localize
from robot_link import get_link

# ----------------------------------------------------------------------------- headers
_mapping = load_mapping()
if _mapping:
    _hdrs, _missing = localize([Meta(charset="utf-8"),
                                Meta(name="viewport", content="width=device-width, initial-scale=1")]
                               + fasthtml_default_scripts() + theme_headers(), _mapping)
    OFFLINE_READY = not _missing
    app, rt = fast_app(hdrs=_hdrs, default_hdrs=False, static_path=str(HERE), live=False)
else:
    _missing = ["(fetch_assets.py has not been run)"]
    OFFLINE_READY = False
    app, rt = fast_app(hdrs=theme_headers(), static_path=str(HERE), live=False)

SELECTED = {"test": None}     # None = follow the current test

PHASE_TEXT = {
    "idle": "Not started: press the robot's button to start test 1",
    "waiting": "Waiting for the button",
    "running": "Test running",
    "done": "Experiment complete",
}


def poll(id_, url, every, *content, **kw):
    """A panel that refreshes itself from `url` every `every`."""
    return Div(*content, id=id_, hx_get=url, hx_trigger=f"every {every}", hx_swap="outerHTML", **kw)


def fmt(x, nd=1):
    return "–" if x is None else (f"{x:.{nd}f}" if isinstance(x, float) else str(x))


# ----------------------------------------------------------------------------- panels
def status_panel():
    L = get_link()
    st = L.status()
    if st["connected"]:
        age = st["age"]
        conn = DivLAligned(Label("Connected", cls=LabelT.primary),
                           Span(f"{st['host']}:{st['port']}"),
                           Span(f"last data {fmt(age)} s ago" if age is not None else "no data yet",
                                cls=TextT.muted))
    elif not st["enabled"]:
        conn = DivLAligned(Label("Disconnected", cls=LabelT.secondary), Span("(paused by you)", cls=TextT.muted))
    else:
        conn = DivLAligned(Label("Not connected", cls=LabelT.destructive),
                           Span(f"trying {st['host']}:{st['port']}…"),
                           Span(f"{st['last_error']}. Is the laptop on the 'myAP' WiFi?", cls=TextT.muted))
    toggle = Button("Disconnect" if st["enabled"] else "Connect", cls=ButtonT.secondary,
                    hx_post="/link/off" if st["enabled"] else "/link/on", hx_swap="none")

    r = st["last_row"]
    total = st["total_tests"] or 17
    if r is not None and st["phase"] == "running":
        now = DivVStacked(
            H3(f"Test {r.test}/{total}: {an.CASE_NAMES.get(r.case, r.case)}"),
            P(f"Config {r.config} ({an.CONFIG_NAMES.get(r.config, '')}) · "
              f"{'fine' if r.stage else 'coarse'} sweep · PWM {r.pwm} · trial {r.trial} · sample {r.sample}"),
            cls="items-start")
    elif st["phase"] == "waiting":
        now = DivVStacked(H3("Waiting for the button"), P(f"Next: {st['next_label']}"), cls="items-start")
    else:
        now = H3(PHASE_TEXT[st["phase"]])

    flip = Alert(H4("FLIP THE ROBOT onto the ground, then press the button"), cls=AlertT.warning) \
        if st["flip"] else ""
    done = Alert(H4("Experiment complete: export your data below"), cls=AlertT.success) \
        if st["phase"] == "done" else ""

    return poll("status", "/p/status", "1s",
        Card(
            DivFullySpaced(conn, toggle),
            Divider(),
            flip, done,
            now,
            DivLAligned(Progress(value=str(st["tests_done"]), max=str(total), cls="flex-1"),
                        Span(f"{st['tests_done']}/{total} tests done", cls=TextT.muted)),
            P(f"{st['n_rows']:,} rows received · connection drops: {st['drops']} · saving to ",
              CodeSpan(Path(st['session']).name), cls=TextPresets.muted_sm),
        ))


def controls_panel():
    return Card(
        DivLAligned(Button("Start next test", disabled=True), Button("Abort test", disabled=True),
                    Button("STOP MOTORS", cls=ButtonT.destructive, disabled=True)),
        P("Remote control needs the Phase 2 firmware change (the robot does not read commands yet). "
          "Use the robot's button for now.", cls=TextPresets.muted_sm),
        header=H4("Controls"))


def live_panel():
    rows = get_link().current_trial()
    if rows:
        l0, r0 = rows[0].left_count, rows[0].right_count
        r = rows[0]
        title = f"Current trial: test {r.test}, config {r.config}, PWM {r.pwm}, trial {r.trial}"
        series = [
            {"name": f"left (cmd {r.left_cmd})", "data": [[x.t_ms, x.left_count - l0] for x in rows]},
            {"name": f"right (cmd {r.right_cmd})", "data": [[x.t_ms, x.right_count - r0] for x in rows]},
        ]
        chart = ApexChart(opts={
            "chart": {"type": "line", "height": 260, "animations": {"enabled": False},
                      "toolbar": {"show": False}, "zoom": {"enabled": False}},
            "series": series,
            "stroke": {"width": 2},
            "xaxis": {"type": "numeric", "min": 0, "max": 1000, "title": {"text": "time since PWM applied (ms)"}},
            "yaxis": {"title": {"text": "encoder counts moved"}},
            "legend": {"position": "top"},
        })
    else:
        title, chart = "Current trial", P("No data yet.", cls=TextT.muted)
    return poll("live", "/p/live", "1s", Card(chart, header=H4(title)))


def _test_to_show():
    L = get_link()
    if SELECTED["test"] is not None:
        return SELECTED["test"]
    st = L.status()
    return st["last_row"].test if st["last_row"] else None


def testchart_panel():
    L = get_link()
    test = _test_to_show()
    tests = L.tests_seen()
    picker = DivLAligned(
        Span("Show test:", cls=TextT.muted),
        Button("Follow current", cls=ButtonT.primary if SELECTED["test"] is None else ButtonT.ghost,
               hx_post="/select/0", hx_swap="none"),
        *[Button(str(t), cls=(ButtonT.primary if SELECTED["test"] == t else ButtonT.ghost, ButtonT.xs),
                 hx_post=f"/select/{t}", hx_swap="none") for t in tests],
        cls="flex-wrap gap-1")
    if test is None:
        body = P("No data yet.", cls=TextT.muted)
    else:
        sums = [s for s in L.trial_summaries(test) if s.complete]
        series = {}
        for s in sums:
            for w in (0, 1):
                if s.driven[w]:
                    name = f"config {s.config} {an.WHEELS[w]} ({'moving' if s.moving[w] else 'still'})"
                    series.setdefault(name, []).append([s.pwm, round(s.late_speed[w], 1)])
        res = [r for r in an.wheel_results(sums)]
        notes = [P(f"Config {r.config} {r.wheel}: still ≤ {fmt(r.last_none)}, all moving ≥ {fmt(r.first_all)}, "
                   f"50 % point ≈ PWM {fmt(r.threshold_50)}"
                   + (f"; fitted line {r.slope:.1f} counts/s per PWM, zero speed at PWM {r.zero_speed_pwm:.1f}"
                      if r.slope is not None else ""), cls=TextPresets.muted_sm) for r in res]
        body = Div(
            ApexChart(opts={
                "chart": {"type": "scatter", "height": 300, "animations": {"enabled": False},
                          "toolbar": {"show": False}, "zoom": {"enabled": False}},
                "series": [{"name": k, "data": v} for k, v in sorted(series.items())],
                "xaxis": {"type": "numeric", "title": {"text": "requested PWM"}, "tickAmount": 10},
                "yaxis": {"title": {"text": "late-half speed (counts/s)"}},
                "markers": {"size": 4},
                "legend": {"position": "top"},
            }),
            *notes)
    title = f"Test {test}: speed vs PWM (every trial)" if test is not None else "Speed vs PWM"
    return poll("testchart", "/p/testchart", "2s", Card(picker, body, header=H4(title)))


def results_panel():
    res = an.wheel_results(get_link().trial_summaries())
    if not res:
        body = P("Results appear here as trials complete.", cls=TextT.muted)
    else:
        hdr = ["Test", "Case", "Config", "Wheel", "Still ≤", "All moving ≥", "50 % PWM",
               "counts/s per PWM", "Zero-speed PWM", "Trials", "CSV"]
        rows = [{
            "Test": str(r.test), "Case": r.case_name, "Config": f"{r.config} {r.config_name}",
            "Wheel": r.wheel, "Still ≤": fmt(r.last_none), "All moving ≥": fmt(r.first_all),
            "50 % PWM": fmt(r.threshold_50), "counts/s per PWM": fmt(r.slope),
            "Zero-speed PWM": fmt(r.zero_speed_pwm), "Trials": str(r.n_trials),
            "CSV": A("download", href=f"/export/test/{r.test}", cls=AT.primary),
        } for r in res]
        body = Div(TableFromDicts(hdr, rows, cls=(TableT.striped, TableT.sm)), cls="overflow-x-auto")
    return poll("results", "/p/results", "3s",
                Card(body, header=DivFullySpaced(H4("Results per wheel"),
                                                 Span("live estimate: same moving rule as the robot (≥ 3 counts in the last 0.5 s)",
                                                      cls=TextPresets.muted_sm))))


def log_panel():
    L = get_link()
    msgs = L.messages_list(40)
    recent = L.recent_lines(15)
    return poll("log", "/p/log", "1s", Grid(
        Card(Pre("\n".join(f"{t}  {m}" for t, m in reversed(msgs)) or "(none yet)",
                 cls="text-xs max-h-72 overflow-y-auto whitespace-pre-wrap"),
             header=H4("Messages from the robot")),
        Card(Pre("\n".join(reversed(recent)) or "(none yet)", cls="text-xs max-h-72 overflow-y-auto"),
             header=H4("Latest raw rows")),
        cols=2))


def export_panel():
    return Card(
        DivLAligned(
            A(Button("Full raw CSV (session file)", cls=ButtonT.primary), href="/export/raw"),
            A(Button("Results summary CSV", cls=ButtonT.secondary), href="/export/summary"),
        ),
        P("The raw CSV is exactly what the robot sent (plus dashboard notes as '#' lines): use it as your "
          "original data. Per-test CSVs are in the results table.", cls=TextPresets.muted_sm),
        header=H4("Export"))


# ----------------------------------------------------------------------------- routes
@rt("/")
def get():
    get_link()   # start the robot link on first visit
    warn = "" if OFFLINE_READY else Alert(
        "Page assets are loaded from the internet. On the robot's 'myAP' WiFi the page will be "
        "unstyled: run  python fetch_assets.py  once while online.", cls=AlertT.warning)
    return Title("Deadband dashboard"), Container(
        DivFullySpaced(H2("Deadband experiment"), Subtitle("Motor deadband characterisation")),
        warn,
        Grid(Div(status_panel(), cls="col-span-2"), controls_panel(), cols=3),
        live_panel(),
        testchart_panel(),
        results_panel(),
        log_panel(),
        export_panel(),
        cls="space-y-4 py-6")


@rt("/p/status")
def get(): return status_panel()

@rt("/p/live")
def get(): return live_panel()

@rt("/p/testchart")
def get(): return testchart_panel()

@rt("/p/results")
def get(): return results_panel()

@rt("/p/log")
def get(): return log_panel()


@rt("/link/{state}")
def post(state: str):
    get_link().set_enabled(state == "on")
    return ""


@rt("/select/{n}")
def post(n: int):
    SELECTED["test"] = None if n == 0 else n
    return ""


@rt("/export/raw")
def get():
    path = Path(get_link().status()["session"])
    if not path.exists():
        return Response("No data received yet.", media_type="text/plain")
    return FileResponse(path, media_type="text/csv", filename=path.name)


@rt("/export/summary")
def get():
    csv = an.summary_csv(an.wheel_results(get_link().trial_summaries()))
    name = f"deadband_summary_{datetime.now():%Y%m%d_%H%M%S}.csv"
    return Response(csv, media_type="text/csv",
                    headers={"Content-Disposition": f'attachment; filename="{name}"'})


@rt("/export/test/{n}")
def get(n: int):
    name = f"deadband_test{n:02d}_{datetime.now():%Y%m%d_%H%M%S}.csv"
    return Response(get_link().test_csv(n), media_type="text/csv",
                    headers={"Content-Disposition": f'attachment; filename="{name}"'})


# ----------------------------------------------------------------------------- run
if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Deadband experiment dashboard")
    ap.add_argument("--robot", default="192.168.4.1", help="robot IP (default 192.168.4.1)")
    ap.add_argument("--robot-port", type=int, default=80, help="robot TCP port (default 80)")
    ap.add_argument("--port", type=int, default=5001, help="dashboard web port (default 5001)")
    args = ap.parse_args()
    os.environ["ROBOT_HOST"] = args.robot
    os.environ["ROBOT_PORT"] = str(args.robot_port)
    print(f"Dashboard: http://localhost:{args.port}   robot: {args.robot}:{args.robot_port}")
    if not OFFLINE_READY:
        print("Note: page assets not downloaded - run 'python fetch_assets.py' while online.")
    serve(port=args.port, host="127.0.0.1", reload=False)
