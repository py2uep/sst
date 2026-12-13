#!/usr/bin/env python3
"""
Web panel v4 for seestar_tracker_v4.py — satellite tracking with the ZWO SeeStar S50.

The panel uses the tracker as a library: the same control loop, analysis and
output files as the command line. It adds, in the browser:
  * satellite choice: 10 bright presets, any NORAD number, or a pasted TLE;
  * pass list with visibility (satellite sunlit, sky dark);
  * every command-line parameter, as a form built from the tracker's parser;
  * connection, camera live view (RTSP address for ffplay/VLC), plan, start
    (real time or simulation) and a STOP button;
  * live status, error chart and the offset keys (arrows, < > / ; z);
  * the summary, plot and files of each run.

Tracking runs in a thread on the server: closing or reloading the page does
not stop it (the dur_sec watchdog stops the mount if the PC itself fails).

Install:  pip install flask seestarpy skyfield numpy matplotlib
Run:      python seestar_tracker_panel_v4.py              # http://127.0.0.1:5050
          python seestar_tracker_panel_v4.py --host 0.0.0.0   # reachable from the LAN (no password!)
Keep seestar_tracker_v4.py in the same folder. Do not run seestar_panel or the
official app's movement controls at the same time: they compete for the mount.
"""

import argparse
import contextlib
import hashlib
import io
import json
import logging
import math
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
from flask import Flask, Response, abort, jsonify, request, send_from_directory

try:
    import seestar_tracker_v4 as tk
except ImportError as _exc:
    sys.exit(f"Cannot import seestar_tracker_v4.py ({_exc}). Put it in the same folder as this panel.")

if getattr(tk, "TRACKER_API", 0) < 4:
    sys.exit(f"\n{tk.__file__}\nis an older version of the tracker. Replace it with the seestar_tracker_v4.py "
             "delivered with this panel (same folder), then start the panel again.")

# ----------------------------------------------------------------------
# Preset satellites (edit freely). Brightness = typical, from KeepTrack /
# space.com lists (Nov 2026). The name shown after loading comes from the TLE.
# ----------------------------------------------------------------------
PRESETS = [
    {"norad": 25544, "name": "ISS", "mag": "up to −4"},
    {"norad": 48274, "name": "Tiangong (CSS)", "mag": "up to −2"},
    {"norad": 20580, "name": "Hubble Space Telescope", "mag": "up to 1.5"},
    {"norad": 53807, "name": "BlueWalker 3", "mag": "peak ~0.4"},
    {"norad": 22803, "name": "SL-16 R/B (Zenit stage)", "mag": "~2, flashing"},
    {"norad": 25994, "name": "Terra", "mag": "~2–3"},
    {"norad": 27424, "name": "Aqua", "mag": "~2–3"},
    {"norad": 27386, "name": "Envisat", "mag": "~2.5–3.5"},
    {"norad": 39084, "name": "Landsat 8", "mag": "~3–4.5"},
    {"norad": 49260, "name": "Landsat 9", "mag": "~3–4.5"},
]

SETTINGS_FILE = Path("tracker_panel_settings.json")
# Options handled by the panel itself, not shown in the parameter form.
PANEL_SKIP = {"help", "norad", "tle_file", "list", "pass_index", "mode", "real_time", "auto",
              "do", "open_arm"}
# Mount actions offered by the panel; reboot and shutdown need the typed word.
MOUNT_CONFIRM = {"reboot": "REBOOT", "shutdown": "SHUTDOWN"}


# ----------------------------------------------------------------------
# Terminal output → browser log
# ----------------------------------------------------------------------
class LogTee(io.TextIOBase):
    """Copies everything printed to the terminal into a ring buffer for the page."""

    def __init__(self, orig, size=1500):
        self.orig = orig
        self.lock = threading.Lock()
        self.lines = deque(maxlen=size)
        self.next_id = 1
        self.partial = ""

    def write(self, s):
        self.orig.write(s)
        with self.lock:
            self.partial += s.replace("\r", "\n")
            while "\n" in self.partial:
                line, self.partial = self.partial.split("\n", 1)
                if line.strip():
                    self.lines.append((self.next_id, time.time(), line.rstrip()))
                    self.next_id += 1
        return len(s)

    def flush(self):
        self.orig.flush()

    def since(self, last_id):
        with self.lock:
            return [{"id": i, "t": t, "text": x} for i, t, x in self.lines if i > last_id]


LOG = None


def log(text):
    print(text, flush=True)


# ----------------------------------------------------------------------
# Session state
# ----------------------------------------------------------------------
class Session:
    def __init__(self):
        self.lock = threading.RLock()
        self.form = {}
        self.sat_choice = {"norad": 25544, "tle_text": ""}
        self.sat = None
        self.sat_info = None
        self.ts = None
        self.passes = []
        self.raw = None
        self.conn = None
        self.info = None
        self.events = None
        self.reader = None
        self.link = None
        self.mount = None
        self.limits = None
        self.camera = None
        self.plan = None
        self.running = False
        self.phase = "idle"
        self.message = ""
        self.error = ""
        self.offsets = None
        self.target = None
        self.t0 = None
        self.t_go = None
        self.observer = None
        self.outdir = None
        self.result = None
        self.prompt = None
        self.prompt_answer = None
        self.prompt_event = threading.Event()
        self.prompt_seq = 0
        self.worker = None
        self.mount_status = None
        self.mount_busy = None
        self.ip = None
        self.ip_how = ""


S = Session()
EPH = {"eph": None, "error": None, "lock": threading.Lock()}
app = Flask(__name__)


def jerr(msg, code=400):
    return jsonify({"ok": False, "error": msg}), code


def parser_meta():
    ap = tk.build_parser()
    groups = []
    for g in ap._action_groups:
        items = []
        for a in g._group_actions:
            if a.dest in PANEL_SKIP or not a.option_strings:
                continue
            flag = isinstance(a, argparse._StoreTrueAction)
            items.append({
                "dest": a.dest, "opt": a.option_strings[0], "help": (a.help or "").replace("%%", "%"),
                "default": None if flag else a.default, "flag": flag,
                "choices": list(a.choices) if a.choices else None,
                "type": (a.type.__name__ if a.type else "str") if not flag else "bool",
            })
        if items:
            groups.append({"title": g.title, "items": items})
    return groups


def build_args(form, norad=None, tle_file=None):
    """Form values → argv → the tracker's own parser (same types and checks as the CLI)."""
    ap = tk.build_parser()
    argv = []
    for a in ap._actions:
        if a.dest in PANEL_SKIP or not a.option_strings or a.dest not in form:
            continue
        v = form[a.dest]
        if isinstance(a, argparse._StoreTrueAction):
            if v in (True, "true", "on", "1", 1):
                argv.append(a.option_strings[0])
            continue
        v = "" if v is None else str(v).strip()
        if v == "" or (a.default is not None and v == str(a.default)):
            continue
        argv += [a.option_strings[0], v]
    if norad is not None:
        argv += ["--norad", str(norad)]
    if tle_file:
        argv += ["--tle-file", str(tle_file)]
    err = io.StringIO()
    try:
        with contextlib.redirect_stderr(err):
            args = tk.parse_args(argv)
    except SystemExit:
        msg = err.getvalue().strip().splitlines()
        raise ValueError(msg[-1] if msg else "invalid parameters")
    args.auto = False
    args.mode = "ask"
    return args


def load_settings():
    if SETTINGS_FILE.exists():
        try:
            d = json.loads(SETTINGS_FILE.read_text())
            S.form = d.get("form", {})
            S.sat_choice = d.get("sat", S.sat_choice)
        except Exception:  # noqa: BLE001
            pass


def save_settings():
    try:
        SETTINGS_FILE.write_text(json.dumps({"form": S.form, "sat": S.sat_choice}, indent=2))
    except Exception as exc:  # noqa: BLE001
        log(f"  ⚠ could not save the panel settings: {exc}")


def tle_file_for(text):
    """Saves a pasted TLE (2 or 3 lines) and returns (path, norad)."""
    lines = [ln.rstrip() for ln in text.strip().splitlines() if ln.strip()]
    l1 = next((ln for ln in lines if ln.startswith("1 ")), None)
    l2 = next((ln for ln in lines if ln.startswith("2 ")), None)
    if not l1 or not l2:
        raise ValueError("paste the two TLE lines (starting with '1 ' and '2 '), optionally with a name line")
    name = next((ln for ln in lines if not ln.startswith(("1 ", "2 "))), "CUSTOM")
    norad = int(l1[2:7])
    h = hashlib.sha1((l1 + l2).encode()).hexdigest()[:8]
    path = Path(f"tle_custom_{norad}_{h}.txt")
    path.write_text(f"{name}\n{l1}\n{l2}\n")
    return path, norad


def current_args():
    ch = S.sat_choice
    if ch.get("tle_text"):
        path, norad = tle_file_for(ch["tle_text"])
        args = build_args(S.form, norad=norad, tle_file=path)
    else:
        args = build_args(S.form, norad=int(ch.get("norad") or 25544))
    if S.ip and S.raw is not None:          # connected: the address actually in use
        args.ip = S.ip
    return args


def timescale():
    if S.ts is None:
        from skyfield.api import load
        S.ts = load.timescale(builtin=True)
    return S.ts


def observer_for(args):
    from skyfield.api import wgs84
    return wgs84.latlon(args.lat, args.lon, elevation_m=args.altitude_m)


def ephemeris():
    with EPH["lock"]:
        if EPH["eph"] is None and EPH["error"] is None:
            try:
                from skyfield.api import load
                log("Loading the planetary ephemeris (de421.bsp, ~17 MB the first time) for visibility...")
                EPH["eph"] = load("de421.bsp")
            except Exception as exc:  # noqa: BLE001
                EPH["error"] = str(exc)
                log(f"  ⚠ ephemeris unavailable ({exc}): visibility not computed.")
        return EPH["eph"]


def visibility(sat, observer, ts, p, eph):
    """Share of the pass with the satellite sunlit while the sky is dark (Sun < −6°)."""
    n = 30
    jd = np.linspace(p["rise"].tt, p["set"].tt, n)
    t = ts.tt_jd(jd)
    sunlit = np.asarray(sat.at(t).is_sunlit(eph))
    sun_alt = (eph["earth"] + observer).at(t).observe(eph["sun"]).apparent().altaz()[0].degrees
    dark = sun_alt < -6
    vis = sunlit & dark
    sun_culm = float((eph["earth"] + observer).at(p["culm"]).observe(eph["sun"]).apparent().altaz()[0].degrees)
    if vis.any():
        label = f"visible {vis.mean() * 100:.0f}%"
    elif sunlit.any() and not dark.any():
        label = "daylight"
    elif dark.any():
        label = "in shadow"
    else:
        label = "daylight"
    return {"label": label, "visible_frac": float(vis.mean()), "sunlit_frac": float(sunlit.mean()),
            "sun_alt_culm": sun_culm}


def make_prompt(text):
    """PROMPT_HOOK for the tracker: shows the question in the page and waits for the answer."""
    with S.lock:
        S.prompt_seq += 1
        S.prompt = {"id": S.prompt_seq, "text": text.strip()}
        S.prompt_answer = None
        S.prompt_event.clear()
    log(f"  ? {text.strip()} (answer in the panel)")
    deadline = time.time() + 300
    while time.time() < deadline and not tk.STOP.is_set():
        if S.prompt_event.wait(0.2):
            break
    with S.lock:
        ans = S.prompt_answer if S.prompt_answer is not None else "n"
        S.prompt = None
    log(f"    → {ans}")
    return ans


# ----------------------------------------------------------------------
# API
# ----------------------------------------------------------------------
@app.get("/")
def index():
    return Response(PAGE, mimetype="text/html")


@app.get("/api/meta")
def api_meta():
    defaults = vars(tk.parse_args([]))
    return jsonify({"ok": True, "groups": parser_meta(), "presets": PRESETS, "form": S.form,
                    "defaults": {k: v for k, v in defaults.items() if k not in PANEL_SKIP},
                    "sat": S.sat_choice, "connected": S.reader is not None,
                    "keys": {"alt_step": tk.ALT_STEP, "az_step": tk.AZ_STEP,
                             "t_step": tk.T_STEP_INITIAL, "t_incr": tk.T_STEP_INCR}})


@app.post("/api/settings")
def api_settings():
    d = request.get_json(force=True)
    with S.lock:
        if "form" in d:
            S.form = d["form"]
        if "sat" in d:
            S.sat_choice = d["sat"]
    try:
        build_args(S.form)
    except ValueError as exc:
        return jerr(str(exc))
    save_settings()
    return jsonify({"ok": True})


@app.post("/api/satellite")
def api_satellite():
    d = request.get_json(force=True)
    with S.lock:
        if S.running:
            return jerr("tracking is running")
        S.form = d.get("form", S.form)
        S.sat_choice = {"norad": d.get("norad") or S.sat_choice.get("norad"), "tle_text": d.get("tle_text", "")}
    try:
        args = current_args()
    except ValueError as exc:
        return jerr(str(exc))
    if d.get("refresh") and not args.tle_file:
        args.tle_max_age_h = 0.0
    ts = timescale()
    try:
        sat = tk.load_satellite(args, ts)
    except SystemExit as exc:
        return jerr(str(exc))
    except Exception as exc:  # noqa: BLE001
        return jerr(f"TLE error: {exc}")
    age = float(ts.now() - sat.epoch)
    with S.lock:
        S.sat = sat
        S.sat_info = {"name": sat.name, "norad": int(sat.model.satnum),
                      "epoch": sat.epoch.utc_strftime("%Y-%m-%d %H:%M UTC"), "age_days": age,
                      "source": str(args.tle_file) if args.tle_file else "Celestrak"}
        S.passes = []
        S.plan = None
    save_settings()
    return jsonify({"ok": True, "sat": S.sat_info})


@app.post("/api/passes")
def api_passes():
    d = request.get_json(force=True)
    with S.lock:
        S.form = d.get("form", S.form)
    if S.sat is None:
        return jerr("load a satellite first")
    try:
        args = current_args()
    except ValueError as exc:
        return jerr(str(exc))
    ts = timescale()
    observer = observer_for(args)
    passes = tk.find_passes(S.sat, observer, ts, args)
    cands = [p for p in passes if args.culm_min <= p["culm_alt"] <= args.culm_max]
    eph = ephemeris() if d.get("visibility", True) else None
    out = []
    for i, p in enumerate(cands):
        need = p["vmax"] * args.scale
        row = {"index": i, "rise": tk.local(p["rise"].utc_datetime()),
               "rise_unix": p["rise"].utc_datetime().timestamp(), "culm_alt": p["culm_alt"],
               "duration_min": p["dur_s"] / 60, "az_rise": p["az_rise"], "az_set": p["az_set"],
               "vmax": p["vmax"], "steps": need, "in_progress": p.get("in_progress", False), "static": p.get("static", False),
               "over_vmax": need > args.vmax}
        if eph is not None:
            try:
                row["visibility"] = visibility(S.sat, observer, ts, p, eph)
            except Exception as exc:  # noqa: BLE001
                row["visibility"] = {"label": f"error: {exc}"}
        out.append(row)
    with S.lock:
        S.passes = cands
        S.plan = None
    save_settings()
    return jsonify({"ok": True, "passes": out, "total": len(passes),
                    "hint": "" if cands else tk.no_pass_hint(passes, args).strip()})


@app.post("/api/connect")
def api_connect():
    d = request.get_json(force=True)
    with S.lock:
        if S.running:
            return jerr("tracking is running")
        S.form = d.get("form", S.form)
    try:
        args = current_args()
    except ValueError as exc:
        return jerr(str(exc))
    disconnect()
    pem = Path(args.pem).expanduser()
    if not pem.is_file():
        return jerr(f"PEM file not found: {pem}")
    try:
        #from seestarpy import auth, connection as conn, raw
        from seestar_link_v4 import auth, connection as conn, raw
        auth.set_key_path(str(pem))
        tk.resolve_ip(args, conn)
        conn.DEFAULT_IP = args.ip
        conn.VERBOSE_LEVEL = 0
        S.ip = args.ip
        S.ip_how = ("discovered on the network" if str(S.form.get("ip", "auto")).strip().lower() in ("", "auto")
                    or args.ip != str(S.form.get("ip", "")).strip() else "from the ip parameter")
        info = tk.prepare_mount(raw, args, interactive=False)
        events = tk.EventLog()
        try:
            tk.attach_events(conn._get_connection(args.ip), events, "commands")
        except Exception as exc:  # noqa: BLE001
            log(f"  ⚠ could not register events on the command connection: {exc}")
        read_fn, link = tk.make_read_fn(raw, conn, args, events)
        reader = tk.Reader(read_fn, args.read_stamp)
        reader.start()
        if not reader.wait_new(5.0):
            reader.stop_event.set()
            return jerr("no position readings")
    except (SystemExit, tk.MountNotReady) as exc:
        return jerr(str(exc))
    except Exception as exc:  # noqa: BLE001
        return jerr(f"connection failed: {exc}")
    with S.lock:
        S.raw, S.conn, S.info, S.events, S.reader, S.link = raw, conn, info, events, reader, link
        S.mount = tk.Mount(raw, args)
        S.limits = tk.AzLimits(args.limits, use=not args.ignore_limits)
        S.phase = "connected"
        S.error = ""
        S.mount_status = info.get("status")
        read_wheel()
    r = reader.latest()
    save_settings()
    return jsonify({"ok": True, "info": {k: info.get(k) for k in ("model", "firmware")}, "link": link,
                    "alt": r["alt"], "az": r["az"], "limits": S.limits.describe(),
                    "mount_status": S.mount_status, "ip": S.ip, "ip_how": S.ip_how})


def disconnect():
    with S.lock:
        if S.reader is not None:
            S.reader.stop_event.set()
        S.reader = None
        S.raw = None
        S.mount = None
        S.plan = None
        S.camera = None
        if S.phase in ("connected", "done", "error"):
            S.phase = "idle"


@app.post("/api/disconnect")
def api_disconnect():
    if S.running:
        return jerr("tracking is running")
    disconnect()
    return jsonify({"ok": True})


@app.post("/api/camera")
def api_camera():
    d = request.get_json(force=True)
    if S.raw is None:
        return jerr("connect first")
    with S.lock:
        S.form = d.get("form", S.form)
    try:
        args = current_args()
    except ValueError as exc:
        return jerr(str(exc))
    cam = tk.setup_camera(S.raw, args)
    tk.ensure_tracking_off(S.raw, "after starting the live view")
    with S.lock:
        S.camera = cam
    save_settings()
    return jsonify({"ok": True, "camera": cam,
                    "ffplay": f"ffplay -rtsp_transport tcp -fflags nobuffer -flags low_delay {cam['rtsp']}"})


def mount_worker(action, args, power, raw):
    try:
        if action in ("reboot", "shutdown"):
            disconnect()                        # the connections die with the SeeStar
            S.mount_status = None
            if action == "reboot":
                tk.reboot(raw, args.ip)
                log("Reboot finished: press Connect again.")
            else:
                tk.shutdown(raw)
                log("SeeStar shut down. Turn it on with its power button.")
        else:
            st = tk.run_mount_action(raw, args, action, power=power)
            if st is not None:
                S.mount_status = st
                if action != "status":
                    tk.print_mount_status(st)
    except Exception as exc:  # noqa: BLE001
        log(f"⚠ {action}: {exc}")
    finally:
        S.mount_busy = None


@app.post("/api/mount")
def api_mount():
    d = request.get_json(force=True)
    action = str(d.get("action", ""))
    if action not in tk.MOUNT_ACTIONS:
        return jerr(f"unknown mount action: {action}")
    with S.lock:
        if S.raw is None:
            return jerr("connect first")
        if S.running and action != "status":
            return jerr("tracking is running")
        if S.mount_busy:
            return jerr(f"mount action in progress: {S.mount_busy}")
        word = MOUNT_CONFIRM.get(action)
        if word and str(d.get("confirm_text", "")).strip().upper() != word:
            return jerr(f"type {word} to confirm")
        if d.get("form"):
            S.form = d["form"]
        try:
            args = current_args()
        except ValueError as exc:
            return jerr(str(exc))
        power = None
        if action == "heater":
            try:
                power = int(d.get("power"))
            except (TypeError, ValueError):
                return jerr("heater power: 0–100")
            if not 0 <= power <= 100:
                return jerr("heater power: 0–100")
        S.mount_busy = action
        S.plan = None if action in ("open-arm", "close-arm") else S.plan   # the mount moved
    log(f"\n— mount: {action}" + (f" {power}%" if power is not None else ""))
    threading.Thread(target=mount_worker, args=(action, args, power, S.raw), daemon=True,
                     name="mount-" + action).start()
    return jsonify({"ok": True})


# ----------------------------------------------------------------------
# Manual pointing: goto Alt/Az, joystick, filter wheel, coordinates
# ----------------------------------------------------------------------
WHEEL_NAMES = {0: "Dark (shutter closed)", 1: "Open / IR-cut (400–700 nm)", 2: "LP / narrow (Ha + OIII)"}
JOG_DUR = 1          # s: each joystick command expires by itself if the page stops sending
P = {"last_jog": 0.0, "jogging": False, "equ": None, "equ_t": 0.0, "wheel": None}


def manual_block():
    if S.reader is None or S.mount is None or S.raw is None:
        return "connect first"
    if S.running:
        return "tracking is running"
    if S.mount_busy:
        return f"mount action in progress: {S.mount_busy}"
    return None


def read_wheel():
    try:
        res = tk._result(S.raw.get_wheel_position())
        if isinstance(res, dict):
            res = res.get("pos", res.get("position"))
        P["wheel"] = int(res) if res is not None else None
    except Exception:  # noqa: BLE001
        P["wheel"] = None
    return P["wheel"]


def read_equ(max_age=2.0):
    """RA/Dec from the mount, cached (it is read on the command connection)."""
    if S.raw is None or S.running or time.time() - P["equ_t"] < max_age:
        return P["equ"]
    P["equ_t"] = time.time()
    try:
        res = tk._result(S.raw.scope_get_equ_coord())
        if isinstance(res, list) and len(res) >= 2:
            res = {"ra": res[0], "dec": res[1]}
        P["equ"] = {"ra": float(res["ra"]), "dec": float(res["dec"])} if isinstance(res, dict) else None
    except Exception:  # noqa: BLE001
        P["equ"] = None
    return P["equ"]


def goto_worker(alt, az, args, label):
    try:
        tk.STOP.clear()
        log(f"\n— goto {label}: Alt {alt:.3f}°, Az {az:.3f}°")
        tk.ensure_tracking_off(S.raw, "before the goto")
        r = tk.goto(S.mount, S.reader, alt, az, args, S.limits)
        log(f"Goto done: Alt {r['alt']:.3f}°, Az {r['az']:.3f}°")
    except tk.Stopped:
        log("Goto stopped.")
    except Exception as exc:  # noqa: BLE001
        log(f"⚠ goto: {exc}")
    finally:
        S.mount_busy = None


@app.post("/api/goto")
def api_goto():
    d = request.get_json(force=True)
    with S.lock:
        err = manual_block()
        if err:
            return jerr(err)
        if d.get("form"):
            S.form = d["form"]
        try:
            args = current_args()
        except ValueError as exc:
            return jerr(str(exc))
        if d.get("target") == "satellite":
            if S.sat is None:
                return jerr("load a satellite first")
            alt, az, dist = tk.sat_altaz_now(S.sat, observer_for(args), timescale())
            label = f"{S.sat.name} now ({dist:.0f} km)"
        else:
            try:
                alt, az = float(d.get("alt")), float(d.get("az"))
            except (TypeError, ValueError):
                return jerr("Alt and Az must be numbers (degrees)")
            label = "position"
        az %= 360.0
        if not args.alt_lim_min <= alt <= args.alt_lim_max:
            return jerr(f"Alt {alt:.2f}° is outside --alt-lim-min/--alt-lim-max "
                        f"({args.alt_lim_min:g}…{args.alt_lim_max:g}°)")
        if S.mount_status and S.mount_status.get("arm_closed"):
            return jerr("the arm is closed: use 'Open arm' first")
        S.mount_busy = "goto"
        S.plan = None                                   # the mount will move
    threading.Thread(target=goto_worker, args=(alt, az, args, label), daemon=True, name="goto").start()
    return jsonify({"ok": True, "alt": alt, "az": az})


@app.post("/api/jog")
def api_jog():
    d = request.get_json(force=True)
    try:
        speed = int(float(d.get("speed", 0)))
        angle = int(round(float(d.get("angle", 0)))) % 360
    except (TypeError, ValueError):
        return jerr("bad joystick values")
    if speed <= 0:                                       # release: always honoured
        if P["jogging"] and S.raw is not None:
            P["jogging"] = False
            try:
                S.raw.scope_speed_move(angle=0, speed=0, dur_sec=1)
            except Exception as exc:  # noqa: BLE001
                log(f"  ⚠ joystick stop failed: {exc}")
        return jsonify({"ok": True})
    err = manual_block()
    if err:
        return jerr(err)
    now = time.time()
    if now - P["last_jog"] < 0.12:                       # the page sends ~4/s; ignore bursts
        return jsonify({"ok": True, "skipped": True})
    P["last_jog"] = now
    speed = max(1, min(speed, 1500, int(current_args().vmax)))
    try:
        S.raw.scope_speed_move(angle=angle, speed=speed, dur_sec=JOG_DUR)
        P["jogging"] = True
        S.plan = None
    except Exception as exc:  # noqa: BLE001
        return jerr(f"joystick: {exc}")
    return jsonify({"ok": True})


@app.post("/api/wheel")
def api_wheel():
    d = request.get_json(force=True)
    with S.lock:
        err = manual_block() if S.running or S.raw is None else None
        if err:
            return jerr(err)
        if "pos" in d:
            try:
                pos = int(d["pos"])
            except (TypeError, ValueError):
                return jerr("filter position: 0, 1 or 2")
            if pos not in WHEEL_NAMES:
                return jerr("filter position: 0, 1 or 2")
            r = S.raw.set_wheel_position(pos)
            if not tk.rpc_ok(r):
                return jerr(f"set_wheel_position → {r}")
            log(f"Filter wheel → {pos} · {WHEEL_NAMES[pos]}")
            time.sleep(1.5)                             # the wheel takes about a second
        pos = read_wheel()
    return jsonify({"ok": True, "pos": pos, "name": WHEEL_NAMES.get(pos, "unknown")})


@app.post("/api/location")
def api_location():
    """Sets the SeeStar site coordinates (set_user_location)."""
    d = request.get_json(force=True)
    with S.lock:
        if S.raw is None:
            return jerr("connect first")
        if S.running:
            return jerr("tracking is running")
        try:
            lat, lon = float(d.get("lat")), float(d.get("lon"))
        except (TypeError, ValueError):
            return jerr("latitude and longitude must be numbers (degrees)")
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            return jerr("latitude −90…90°, longitude −180…180°")
        tk.sync_location(S.raw, lat, lon)
        try:
            S.mount_status = tk.read_mount_status(S.raw, current_args())
        except Exception as exc:  # noqa: BLE001
            log(f"  ⚠ could not refresh the mount status: {exc}")
    return jsonify({"ok": True})


@app.post("/api/plan")
def api_plan():
    d = request.get_json(force=True)
    with S.lock:
        if S.running:
            return jerr("tracking is running")
        S.form = d.get("form", S.form)
    if S.reader is None:
        return jerr("connect first")
    if S.sat is None or not S.passes:
        return jerr("load a satellite and list the passes first")
    if S.mount_busy:
        return jerr(f"mount action in progress: {S.mount_busy}")
    try:
        if tk._mount_state(S.raw).get("close"):
            return jerr("the arm is closed: use 'Open arm' first")
    except Exception as exc:  # noqa: BLE001
        log(f"  ⚠ could not read the arm state: {exc}")
    try:
        args = current_args()
        idx = int(d.get("pass_index", 0))
        p = S.passes[idx]
    except (ValueError, IndexError) as exc:
        return jerr(f"invalid choice: {exc}")
    mode = d.get("mode", "simulation")
    args.real_time = mode == "real"
    ts = timescale()
    observer = observer_for(args)
    t_a, t_b = tk.segment_times(p, args, ts)
    if t_b.utc_datetime().timestamp() < time.time() + 30 and args.real_time:
        return jerr("this segment has already ended: list the passes again")
    prof = tk.build_profile(S.sat, observer, ts, t_a, t_b, args.profile_step)
    warnings = []
    if p.get("static"):
        warnings.append("stationary / always-up satellite: the mount barely moves; "
                        "'Point at satellite now' (block 4) is often enough")
    need = float(prof["speed"].max()) * args.scale
    if prof["alt"].min() < args.alt_lim_min or prof["alt"].max() > args.alt_lim_max:
        return jerr("the segment leaves the altitude limits")
    if need > tk.TESTED_SPEED:
        warnings.append(f"needs {need:.0f} steps/s, above the tested {tk.TESTED_SPEED}"
                        + (f"; commands will be capped at --vmax {args.vmax}" if need > args.vmax else ""))
    here = S.reader.latest()
    if args.real_time:
        az_off = 0.0
    elif args.az_offset.strip().lower() == "auto":
        az_off = here["az"] - float(prof["az"][0])
    else:
        try:
            az_off = float(args.az_offset)
        except ValueError:
            return jerr("--az-offset must be a number or 'auto'")
    target = tk.Target(prof, az_off)
    limits = tk.AzLimits(args.limits, use=not args.ignore_limits)
    S.limits = limits
    vdeg = min(args.vmax, args.vmax_goto) / args.scale
    entry = None
    tau_start = 0.0
    if args.real_time:
        age = float(ts.now() - S.sat.epoch)
        if age > 2:
            warnings.append(f"TLE {age:.1f} days old: the predicted position may be far off")
        warnings.append("real time requires the mount's Alt/Az to be referenced to the sky (plate solve)")
        try:
            tau_start, entry, wait = tk.real_time_entry(args, target, S.reader, t_a.utc_datetime().timestamp())
        except RuntimeError as exc:
            return jerr(str(exc))
    alt0, az0 = target.pos(tau_start)
    d_alt = alt0 - here["alt"]
    d_go, why = tk.plan_az_path(here["az"], az0, limits)
    if d_go is None:
        return jerr(why + " Choose another pass, use --az-offset, or delete the limits file if the "
                          "mount's reference has changed.")
    if why:
        warnings.append(why)
    if abs(d_go) > 90:
        warnings.append("large azimuth turn: check that nothing (cables, support) blocks the base rotation")
    hit = None
    taus = np.arange(0.0, target.duration, 1.0)
    for ta, tb in zip(taus, taus[1:]):
        za, zb = target.pos(ta)[1], target.pos(tb)[1]
        Lx = limits.crosses(za % 360, zb - za, margin=0.0)
        if Lx is not None:
            hit = (ta, Lx)
            break
    if hit:
        warnings.append(f"the trajectory reaches the Az hard stop at {hit[1]:.1f}° at τ ≈ {hit[0]:.0f} s"
                        + ("" if args.ignore_limits else " — tracking will be refused unless you tick "
                           "'ignore limits'"))
    with S.lock:
        S.plan = {"args": args, "pass": p, "t_a": t_a, "prof": prof, "target": target, "az_off": az_off,
                  "mode": mode, "hit": hit}
    save_settings()
    return jsonify({"ok": True, "plan": {
        "segment": f"{tk.local(t_a.utc_datetime())} → {tk.local(t_b.utc_datetime())} ({prof['tau'][-1]:.0f} s)",
        "alt_range": (f"Alt {prof['alt'].min():.2f}–{prof['alt'].max():.2f}° · "
                      f"Az {(prof['az'][0] + az_off) % 360:.2f}° → {(prof['az'][-1] + az_off) % 360:.2f}°"),
        "max_rate": f"{prof['speed'].max():.2f}°/s ({need:.0f} steps/s)",
        "current": f"Alt {here['alt']:.2f}° · Az {here['az'] % 360:.2f}°",
        "start": f"Alt {alt0:.2f}° · Az {az0 % 360:.2f}°" + (f" (Az shift {az_off:+.2f}°)" if az_off else ""),
        "move": f"Alt {d_alt:+.2f}° · Az {d_go:+.2f}° · ~{math.hypot(d_alt, d_go) / vdeg:.0f} s",
        "entry": entry, "mode": mode, "warnings": warnings, "limits": limits.describe()}})


@app.post("/api/start")
def api_start():
    d = request.get_json(force=True)
    with S.lock:
        if S.running:
            return jerr("tracking is already running")
        if S.plan is None or S.reader is None:
            return jerr("make a plan first")
        if S.mount_busy:
            return jerr(f"mount action in progress: {S.mount_busy}")
        if not d.get("confirm"):
            return jerr("confirm that the area is clear and the official app is closed")
        if S.plan["hit"] and not S.plan["args"].ignore_limits:
            return jerr("the trajectory crosses a known azimuth hard stop")
        S.running = True
        S.phase = "starting"
        S.error = ""
        S.result = None
        S.offsets = None
        S.target = None
        tk.STOP.clear()
        S.worker = threading.Thread(target=run_worker, daemon=True, name="tracking")
        S.worker.start()
    return jsonify({"ok": True})


@app.post("/api/stop")
def api_stop():
    tk.STOP.set()
    S.prompt_event.set()
    m = S.mount
    if m is not None:
        try:
            m.stop()
        except Exception as exc:  # noqa: BLE001
            log(f"  ⚠ stop command failed: {exc}")
    log("■ STOP requested from the panel.")
    return jsonify({"ok": True})


@app.post("/api/offset")
def api_offset():
    d = request.get_json(force=True)
    off = S.offsets
    if off is None or S.phase not in ("countdown", "tracking", "pre-positioning", "starting"):
        return jerr("offsets work during the countdown and the tracking")
    what = off.apply(str(d.get("key", "")))
    if what is None:
        return jerr("unknown key")
    t_now = time.time()
    tau_txt = f"τ {t_now - S.t0:7.1f} s" if S.t0 is not None and S.phase == "tracking" else "before the start"
    stamp = time.strftime("%H:%M:%S", time.localtime(t_now)) + f".{int(t_now % 1 * 1000):03d}"
    line = f"⌨ {stamp} · {tau_txt} · {what} → {off.describe()}"
    log("  " + line)
    if S.mount is not None:
        S.mount.note("# adjustment: " + line)
    a, z, t = off.get()
    return jsonify({"ok": True, "what": what, "off": {"alt": a, "az": z, "t": t, "step_t": off.step_t}})


@app.post("/api/answer")
def api_answer():
    d = request.get_json(force=True)
    with S.lock:
        if S.prompt is None or int(d.get("id", -1)) != S.prompt["id"]:
            return jerr("no pending question")
        S.prompt_answer = "y" if d.get("answer") in ("y", "yes", True) else "n"
    S.prompt_event.set()
    return jsonify({"ok": True})


@app.get("/api/result")
def api_result():
    return jsonify({"ok": True, "result": S.result})


@app.get("/files/<path:name>")
def files(name):
    if S.outdir is None:
        log(f"⚠ /files/{name}: no run folder yet")
        abort(404)
    folder = Path(S.outdir)
    if not (folder / name).is_file():
        log(f"⚠ /files/{name}: not found in {folder}")
        abort(404)
    resp = send_from_directory(folder, name, max_age=0)
    resp.headers["Cache-Control"] = "no-store"
    return resp


def status_snapshot():
    now = time.time()
    st = {"phase": S.phase, "running": S.running, "connected": S.reader is not None,
          "message": S.message, "error": S.error, "prompt": S.prompt, "result": (f"{S.result['outdir']}|{S.result.get('png_mtime')}|{len(S.result['files'])}"
                     if S.result else None),
          "camera": S.camera, "sat": S.sat_info, "mount_busy": S.mount_busy,
          "mount_status": S.mount_status,
          "ip": S.ip if S.raw is not None else None, "ip_how": S.ip_how}
    if S.reader is not None and not S.running and len(S.reader.rows) > 20000:
        with S.reader.lock:                     # idle for a long time: keep memory bounded
            S.reader.rows = S.reader.rows[-1000:]
    r = S.reader.latest() if S.reader is not None else None
    if r is not None:
        st["mount"] = {"alt": r["alt"], "az": r["az"], "age": now - r["t"]}
    if S.mount is not None:
        st["cmd"] = S.mount.n
    if S.reader is not None:
        st["equ"] = read_equ()
        st["wheel"] = {"pos": P["wheel"], "name": WHEEL_NAMES.get(P["wheel"], "unknown")}
    off = S.offsets
    if off is not None:
        a, z, t = off.get()
        st["off"] = {"alt": a, "az": z, "t": t, "step_t": off.step_t}
    tgt = S.target
    if S.phase == "countdown" and S.t_go is not None:
        st["countdown"] = max(0.0, S.t_go - now)
        try:
            s_alt, s_az, dist = tk.sat_altaz_now(S.sat, S.observer, timescale())
            st["sat_now"] = {"alt": s_alt, "az": s_az, "dist": dist}
        except Exception:  # noqa: BLE001
            pass
    if S.phase == "tracking" and tgt is not None and S.t0 is not None and off is not None:
        tau = now - S.t0
        o = off.get()
        # The table rows (satellite, target, mount, diff) are all taken at the instant of the
        # latest mount reading, so that mount − target in the table is exactly the diff shown.
        has_r = r is not None and "tau" in r and r.get("alt") is not None
        tau_r = r["tau"] if has_r else tau
        a_e, z_e = tgt.ephemeris(tau_r, o)          # pure ephemeris (no position offsets)
        a_t, z_t = tgt.pos(tau_r, o)                # mount target = satellite + offsets
        st["track"] = {"tau": tau, "remaining": max(0.0, tgt.duration - tau), "duration": tgt.duration,
                       "calc_time": tk.fmt_calc(tgt.calc_time(tau_r, o)),
                       "sat_alt": a_e, "sat_az": z_e % 360, "target_alt": a_t, "target_az": z_t % 360,
                       "off_alt": o[0], "off_az": o[1], "off_t": o[2],
                       "sky_az": o[1] * math.cos(math.radians(a_e))}
        if has_r:
            d_alt = r["alt"] - a_t
            d_az = tk.wrap180(r["az"] - z_t)
            st["track"].update(m_alt=r["alt"], m_az=r["az"] % 360, d_alt=d_alt, d_az=d_az,
                               d_az_sky=d_az * math.cos(math.radians(r["alt"])))
        if r is not None and "e_sky" in r:
            st["track"]["err"] = r["e_sky"] * 60
            st["track"]["err_tau"] = r["tau"]
    return st


@app.get("/api/stream")
def api_stream():
    last = int(request.args.get("since", 0))

    def gen():
        nonlocal last
        while True:
            lines = LOG.since(last) if LOG is not None else []
            if lines:
                last = lines[-1]["id"]
            try:
                st = status_snapshot()
            except Exception as exc:  # noqa: BLE001
                st = {"phase": S.phase, "error": f"status: {exc}"}
            yield f"data: {json.dumps({'status': st, 'logs': lines[-300:]}, default=str)}\n\n"
            time.sleep(0.5)

    return Response(gen(), mimetype="text/event-stream",
                    headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})


# ----------------------------------------------------------------------
# Tracking worker
# ----------------------------------------------------------------------
def run_worker():
    plan = S.plan
    args, p, prof, t_a = plan["args"], plan["pass"], plan["prof"], plan["t_a"]
    mount, reader, raw = S.mount, S.reader, S.raw
    camera = S.camera or {"mode": args.camera_mode, "rtsp": f"rtsp://{args.ip}:{tk.RTSP_PORT}/stream",
                          "ok": None}
    tk.PROMPT_HOOK = make_prompt
    S.observer = observer_for(args)
    mount.args = args
    mount.show = not args.hide_commands
    target = tk.Target(prof, plan["az_off"])
    aborted = None
    commands = []
    try:
        tau_start = 0.0
        t_rise = t_a.utc_datetime().timestamp()
        if args.real_time:
            tau_start, msg, _ = tk.real_time_entry(args, target, reader, t_rise)
            log("  " + msg)
        alt_s, az_s = target.pos(tau_start)
        outdir = Path(args.output or time.strftime("track3_%Y%m%d_%H%M%S"))
        outdir = outdir.expanduser().resolve()      # absolute: /files/ does not depend on the cwd
        outdir.mkdir(parents=True, exist_ok=True)
        S.outdir = str(outdir)
        if mount.log:
            mount.log.close()
        mount.open_log(outdir / "live_commands.log")
        mount.n = 0                             # command counter per run
        with reader.lock:
            rows_from = len(reader.rows)        # readings of this run start here
        offsets = tk.Offsets()
        atarget = tk.AdjustedTarget(target, offsets, t_calc0=t_rise)
        S.offsets, S.target = offsets, atarget
        S.phase = "pre-positioning"
        log("\nMoving to the " + ("start of the segment" if tau_start == 0 else f"entry point (τ = {tau_start:.0f} s)")
            + f": Alt {alt_s:.2f}°, Az {az_s % 360:.2f}°...")
        tk.goto(mount, reader, alt_s, az_s, args, S.limits)
        tk.ensure_tracking_off(raw, "before tracking")
        if args.real_time:
            t0 = t_rise
            S.t_go = t0 + tau_start - args.lead
            if S.t_go < time.time() + 0.5:
                raise RuntimeError("pre-positioning took longer than planned: the entry point has already "
                                   "passed. Plan again (or raise --real-margin).")
            S.phase = "countdown"
            log(f"Tracking starts at {time.strftime('%H:%M:%S', time.localtime(S.t_go + args.lead))}.")
            while time.time() < S.t_go:
                tk.interruptible_sleep(min(0.1, max(0.0, S.t_go - time.time())))
        else:
            t0 = time.time() + 3.0
            log("Simulation: tracking starts in 3 s...")
        S.t0 = t0
        reader.target, reader.t0 = atarget, t0
        mount.t0 = t0
        n_before_track = mount.n
        while time.time() < t0 + tau_start - args.lead - 0.05:
            tk.interruptible_sleep(0.05)
        S.phase = "tracking"
        log(("Tracking in REAL TIME" if args.real_time else "Tracking (simulation)")
            + f" {atarget.duration - tau_start:.0f} s...")
        commands, aborted = tk.track(mount, reader, atarget, args, t0, S.limits, tau_start=tau_start, status=None)
        if aborted:
            log(f"\n⚠ Interrupted: {aborted}")
        S.phase = "analysis"
        if args.camera_stop_at_end and camera.get("ok") is not None:
            try:
                raw.iscope_stop_view("ContinuousExposure")
                log("Camera: live view turned off.")
            except Exception as exc:  # noqa: BLE001
                log(f"  ⚠ could not turn the live view off: {exc}")
        text, m = tk.save_results(outdir, args, {
            "sat": S.sat, "pass_info": p, "prof": prof, "az_off": plan["az_off"],
            "readings": reader.snapshot()[rows_from:], "commands": commands, "target": atarget, "t0": t0,
            "events": S.events.unique(), "info": S.info, "link": S.link, "camera": camera,
            "aborted": aborted, "n_before_track": n_before_track, "n_session": mount.n,
            "offsets": offsets})
        log("\n" + text)
        log(f"\nFiles in: {outdir.resolve()}")
        if args.park_at_end:
            S.phase = "parking"
            tk.park_at_end(raw, camera)
        try:
            S.mount_status = tk.read_mount_status(raw, args)
        except Exception:  # noqa: BLE001
            pass
        files_ = sorted(x.name for x in outdir.iterdir() if x.is_file())
        plot_info = m.get("plot") or {"ok": "tracking.png" in files_, "why": ""}
        if not plot_info.get("ok"):
            log(f"⚠ No tracking.png: {plot_info.get('why') or 'unknown reason'}")
        S.result = {"text": text, "outdir": str(outdir), "files": files_, "plot": plot_info,
                    "png_mtime": (outdir / "tracking.png").stat().st_mtime if "tracking.png" in files_ else None,
                    "rms": m.get("total_rms"), "p95": m.get("total_p95"), "aborted": aborted}
        S.phase = "done"
    except tk.Stopped as exc:
        S.error = str(exc)
        S.phase = "error"
        log(f"■ {exc}")
    except Exception as exc:  # noqa: BLE001
        S.error = str(exc)
        S.phase = "error"
        log(f"⚠ {exc}")
        try:
            mount.stop()
        except Exception:  # noqa: BLE001
            pass
    finally:
        tk.PROMPT_HOOK = None
        reader.target = None
        reader.t0 = None
        mount.t0 = None
        S.t_go = None
        S.running = False


# ----------------------------------------------------------------------
# Page
# ----------------------------------------------------------------------
PAGE = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>SeeStar Satellite Tracker</title>
<style>
:root{--bg:#111418;--card:#1a1f26;--line:#2c333d;--ink:#e6e9ee;--quiet:#9aa4b2;--acc:#4ea1ff;--ok:#3ecf8e;--warn:#f5b041;--bad:#ff5c5c}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.45 system-ui,Segoe UI,Roboto,sans-serif}
header{position:sticky;top:0;z-index:5;display:flex;gap:16px;align-items:center;padding:10px 16px;background:#0c0f12;border-bottom:1px solid var(--line)}
header h1{font-size:18px;margin:0;font-weight:600}#phase{padding:2px 10px;border-radius:12px;background:var(--line);font-size:14px}
#stop{margin-left:auto;background:var(--bad);color:#fff;border:0;border-radius:8px;font-weight:700;font-size:16px;padding:10px 28px;cursor:pointer}
main{display:grid;grid-template-columns:minmax(360px,1fr) minmax(360px,1fr);gap:14px;padding:14px;max-width:1500px;margin:auto}
@media(max-width:900px){main{grid-template-columns:1fr}}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px 14px}
.card h2{font-size:16px;margin:0 0 10px;font-weight:600;color:var(--acc)}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin:6px 0}
button{background:#25303c;color:var(--ink);border:1px solid var(--line);border-radius:6px;padding:6px 12px;cursor:pointer;font:inherit;font-size:15px}
button.primary{background:var(--acc);color:#05121f;border:0;font-weight:600}button:disabled{opacity:.45;cursor:default}
input,select,textarea{background:#0f1317;color:var(--ink);border:1px solid var(--line);border-radius:5px;padding:5px 7px;font:inherit}
textarea{width:100%;font:14px ui-monospace,monospace}
table{border-collapse:collapse;width:100%;font-size:14px}th,td{padding:4px 6px;border-bottom:1px solid var(--line);text-align:left;white-space:nowrap}
tr.sel{background:#1f3550}tr.pass{cursor:pointer}.quiet{color:var(--quiet)}.warn{color:var(--warn)}.bad{color:var(--bad)}.ok{color:var(--ok)}
details{border-top:1px solid var(--line);padding:6px 0}summary{cursor:pointer;color:var(--quiet);font-weight:600}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(210px,1fr));gap:6px 12px;margin-top:6px}
.grid label{display:flex;flex-direction:column;font-size:14px;color:var(--quiet)}.grid label input,.grid label select{margin-top:2px;color:var(--ink)}
.grid label.flag{flex-direction:row;align-items:center;gap:6px}
.kv{display:grid;grid-template-columns:auto 1fr;gap:3px 14px;font-size:15px}.kv b{color:var(--quiet);font-weight:500}
#log{height:300px;overflow:auto;background:#0b0e11;border-radius:6px;padding:8px;font:14px/1.4 ui-monospace,monospace;white-space:pre-wrap}
.big{font-size:22px;font-variant-numeric:tabular-nums}.keys button{min-width:46px;font-size:16px}
#chart{width:100%;flex:1;min-height:230px;background:#0b0e11;border-radius:6px;margin:6px 0}
.frow{display:grid;grid-template-columns:176px 1fr;gap:12px;margin-top:12px;align-items:stretch}
.fbox,.cbox{border:1px solid var(--line);border-radius:8px;padding:8px;font-size:14px}
.fbox{text-align:center}.fbox svg{display:block;margin:6px auto 4px}.cbox{display:flex;flex-direction:column}
.fcap input{width:62px;padding:2px 4px;font-size:14px;margin-top:2px}
#fstate,#fmargin,.lgd,#livecap{font-size:14px;font-variant-numeric:tabular-nums}#livecap{font-size:15px}
code{background:#0b0e11;padding:2px 5px;border-radius:4px;font-size:14px}
#modal{position:fixed;inset:0;background:#000a;display:none;align-items:center;justify-content:center;z-index:9}
#modal .card{max-width:520px}
.span2{grid-column:1/-1}
h3{font-size:15px;margin:12px 0 4px;color:var(--quiet);font-weight:600;border-top:1px solid var(--line);padding-top:8px}
button.danger{border-color:#6b2a2a;color:#ffb3b3}
button.on{background:#1f3550;border-color:var(--acc)}
#joy{width:200px;height:200px;touch-action:none;cursor:crosshair;border-radius:50%;background:#0b0e11;flex:none}
.pointing{display:flex;gap:14px;flex-wrap:wrap;align-items:flex-start}
.pointing .col{flex:1;min-width:220px}
#pos .big{font-size:18px}
#run,#run label,#run .warn,#run .kv,#run #planinfo{font-size:15px}
#live,#live .big,#livecap,#livetab{font-size:15px}#live .big{font-weight:700}
.lv2{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin:10px 0 12px}
.lbox{border:1px solid var(--line);border-radius:8px;padding:8px 10px;text-align:center;font-size:15px;font-variant-numeric:tabular-nums}
.lbox .l{font-size:14px;color:var(--quiet)}.lv{font-weight:700;color:#fff}
#livetab table{table-layout:fixed;font-size:15px;font-variant-numeric:tabular-nums}
#livetab th{font-size:14px;font-weight:600;color:var(--quiet);text-align:right}
#livetab td{text-align:right}#livetab td:first-child,#livetab th:first-child{text-align:left}
#livetab .sep{border-left:1px solid var(--line)}#livetab tr.diff td{font-weight:700}
#livetab .sm{font-size:14px;font-weight:400;color:var(--quiet)}
#livesky{margin-top:12px}.lv.warn{color:var(--warn)}
#ipinfo{margin-bottom:8px}#ipinfo .ip{font-weight:700;font-variant-numeric:tabular-nums}
#run .warn{margin-top:2px}
</style></head><body>
<header><h1>SeeStar S50 · Satellite Tracker v4</h1><span id="phase">idle</span><span id="hdrmsg" class="quiet"></span>
<button id="stop" onclick="stopAll()" title="Sends speed 0 and stops pre-positioning, countdown or tracking">■ STOP</button></header>
<main>
<div>
 <section class="card"><h2>1 · Satellite</h2>
  <div class="row"><select id="preset"></select>
   <input id="norad" type="number" placeholder="NORAD" style="width:110px">
   <button onclick="loadSat(false)">Load TLE</button><button onclick="loadSat(true)" title="Download again from Celestrak">Refresh</button></div>
  <details><summary>Paste a TLE instead</summary>
   <textarea id="tle" rows="3" placeholder="Optional name line&#10;1 25544U ...&#10;2 25544 ..."></textarea>
   <div class="quiet">When this box has a TLE, it is used instead of the NORAD number.</div></details>
  <div id="satinfo" class="quiet">No satellite loaded.</div>
 </section>

 <section class="card" style="margin-top:14px"><h2>2 · Passes</h2>
  <div class="row"><button class="primary" onclick="listPasses()">List passes</button>
   <label class="quiet"><input type="checkbox" id="vis" checked> visibility (sunlit, dark sky)</label></div>
  <div style="overflow:auto"><table id="passes"><thead><tr><th>#</th><th>rise (local)</th><th>culm.</th><th>dur.</th><th>Az rise→set</th><th>v max</th><th>steps/s</th><th>visibility</th></tr></thead><tbody></tbody></table></div>
 </section>

 <section class="card" style="margin-top:14px"><h2>3 · Parameters</h2>
  <div class="quiet">Defaults are the tested settings. Saved automatically when used.</div>
  <div id="params"></div>
  <div class="row"><button onclick="resetDefaults()">Restore defaults</button></div>
 </section>
</div>

<div>
 <section class="card"><h2>4 · Connection and camera</h2>
  <div id="ipinfo" class="kv"><b>SeeStar IP</b><span class="quiet">not connected</span></div>
  <div class="row"><button class="primary" onclick="connect()">Connect</button><button onclick="disconnect()">Disconnect</button>
   <button onclick="camera()">Set up camera</button></div>
  <div id="conninfo" class="quiet">Not connected.</div>
  <div id="caminfo" class="quiet"></div>
  <h3>Pointing</h3>
  <div id="pos" class="kv"><b>position</b><span class="quiet">not connected</span></div>
  <div class="pointing">
   <canvas id="joy" title="Joystick: press and drag; speed grows with the distance from the centre. Release = stop."></canvas>
   <div class="col">
    <div class="row pbtn">Alt <input id="galt" type="number" step="0.01" style="width:80px">°
     Az <input id="gaz" type="number" step="0.01" style="width:90px">°</div>
    <div class="row pbtn"><button class="primary" onclick="gotoPos()">Go to</button>
     <button onclick="fillCurrent()" title="Copy the current position into the boxes">Current</button>
     <button onclick="gotoSat()" title="Goto the loaded satellite's position now (geostationary: then just watch)">Point at satellite now</button></div>
    <div class="row pbtn">Joystick max <select id="jmax">
     <option value="60">60 steps/s · 0.25°/s</option><option value="240">240 · 1°/s</option>
     <option value="600" selected>600 · 2.5°/s</option><option value="1200">1200 · 5°/s</option><option value="1500">1500 · 6.25°/s</option></select></div>
    <div id="joyinfo" class="quiet">Drag on the pad: right = Az+, up = Alt+. The speed grows with the square of the distance from the centre.</div>
   </div>
  </div>
  <div class="row wbtn">Filter <button data-pos="0" onclick="wheel(0)">Dark</button><button data-pos="1" onclick="wheel(1)">Open / IR-cut</button>
   <button data-pos="2" onclick="wheel(2)">LP (Ha+OIII)</button><span id="wheelinfo" class="quiet"></span></div>
  <div class="row lbtn">SeeStar site lat <input id="slat" type="number" step="0.0001" style="width:100px">°
   lon <input id="slon" type="number" step="0.0001" style="width:100px">°
   <button onclick="setLocation()">Set on SeeStar</button>
   <button onclick="locFromParams()" title="Copy --lat/--lon from the parameters">← parameters</button>
   <button onclick="locToParams()" title="Copy these values into --lat/--lon">→ parameters</button></div>
  <h3>Mount</h3>
  <div id="mstatus" class="kv quiet">Connect to read the mount status.</div>
  <div id="mwarn"></div>
  <div class="row mbtn"><button onclick="mount('status')">Refresh</button>
   <button onclick="mount('open-arm')">Open arm</button><button onclick="mount('close-arm')">Close arm (park)</button>
   <button onclick="mount('tracking-off')" title="Sidereal tracking must be off while the tracker drives the axes">Sidereal tracking off</button></div>
  <div class="row mbtn"><button onclick="mount('sync-time')">Set SeeStar clock from PC</button>
   <button onclick="mount('sync-location')" title="Uses --lat / --lon from the parameters">Set SeeStar location</button>
   <button onclick="mount('auto-off-disable')">Disable auto power-off</button></div>
  <div class="row mbtn">Dew heater <input id="heatpw" type="number" min="0" max="100" value="0" style="width:70px">%
   <button onclick="mount('heater')">Set</button>
   <span style="flex:1"></span><button class="danger" onclick="mountDanger('reboot')">Reboot</button>
   <button class="danger" onclick="mountDanger('shutdown')">Shut down</button></div>
 </section>

 <section class="card" id="run" style="margin-top:14px"><h2>5 · Run</h2>
  <div class="row"><label><input type="radio" name="mode" value="simulation" checked> Simulation</label>
   <label><input type="radio" name="mode" value="real"> Real time</label>
   <button onclick="plan()">Plan</button></div>
  <div id="planinfo" class="quiet">Select a pass, then Plan.</div>
  <div class="row"><label><input type="checkbox" id="confirm"> Area clear, SeeStar safely supported, official app not moving the mount</label></div>
  <div class="row"><button class="primary" id="startbtn" onclick="start()">Start</button></div>
 </section>

 <section class="card" style="margin-top:14px"><h2>6 · Live</h2>
  <div class="kv" id="live"><b>status</b><span>—</span></div>
  <div id="livetrack"></div>
  <div class="frow">
   <div class="fbox">
    <div class="quiet fcap">virtual frame<br><input id="fovalt" type="number" step="0.01" min="0.1" value="1.28" title="Field along Alt (image vertical), degrees">° ×
     <input id="fovaz" type="number" step="0.01" min="0.1" value="0.72" title="Field along Az on the sky (image horizontal), degrees">°</div>
    <svg id="frame" viewBox="0 0 150 267" width="150" height="267" role="img" aria-label="Virtual field of view with the satellite position">
     <rect x="1" y="1" width="148" height="265" rx="3" fill="#0b0e11" stroke="#9aa4b2" stroke-width="1.2"/>
     <rect x="38.5" y="67.5" width="73" height="132" fill="none" stroke="#2c333d" stroke-dasharray="4 3"/>
     <line x1="75" y1="6" x2="75" y2="261" stroke="#2c333d"/><line x1="6" y1="133.5" x2="144" y2="133.5" stroke="#2c333d"/>
     <text x="75" y="18" text-anchor="middle" font-size="14" fill="#9aa4b2">Alt+</text>
     <text x="143" y="128" text-anchor="end" font-size="14" fill="#9aa4b2">Az+</text>
     <g id="ftrail"></g>
     <circle id="fdot" cx="75" cy="133.5" r="6" fill="#3a4a5c" stroke="#fff" stroke-width="1.5"/>
    </svg>
    <div id="fstate" class="quiet">—</div>
    <div id="fmargin" class="quiet"></div>
   </div>
   <div class="cbox">
    <div id="livecap"><span class="quiet">Sky error:</span> <span class="lv" id="skyv">—</span>
     <span class="quiet" id="halfinfo"></span></div>
    <canvas id="chart"></canvas>
    <div class="quiet lgd"><span style="color:#c39bff">━ Alt</span> &nbsp; <span style="color:#4ea1ff">━ Az (sky)</span> &nbsp;
     fraction of the half frame · dashed = edge of the frame</div>
   </div>
  </div>
 </section>

 <section class="card" style="margin-top:14px"><h2>7 · Offsets</h2>
  <div class="row keys"><button onclick="key('up')">↑</button><button onclick="key('down')">↓</button>
   <button onclick="key('left')">←</button><button onclick="key('right')">→</button>
   <button onclick="key('<')">&lt;</button><button onclick="key('>')">&gt;</button>
   <button onclick="key(';')" title="smaller Δt step">;</button><button onclick="key('/')" title="larger Δt step">/</button>
   <button onclick="key('z')">z</button></div>
  <div id="offinfo" class="quiet"></div>
  <div class="quiet" id="keyhelp"></div>
 </section>

 <section class="card" style="margin-top:14px"><h2>8 · Result</h2><div id="result" class="quiet">No run yet.</div></section>
</div>

<section class="card span2"><h2>Log</h2><div id="log"></div></section>
</main>
<div id="modal"><div class="card"><h2>Question from the tracker</h2><p id="qtext"></p>
 <div class="row"><button class="primary" onclick="answer('y')">Yes</button><button onclick="answer('n')">No</button></div></div></div>
<script>
let META=null, PASSES=[], SEL=null, PROMPT=null, ERR=[], LASTPHASE="";
const $=id=>document.getElementById(id);
const fmt=(x,d=2)=>(x===null||x===undefined||isNaN(x))?"—":Number(x).toFixed(d);
async function api(path,body){
  const r=await fetch(path,{method:body===undefined?"GET":"POST",headers:{"Content-Type":"application/json"},body:body===undefined?undefined:JSON.stringify(body)});
  const j=await r.json().catch(()=>({ok:false,error:"bad response"}));
  if(!j.ok) alert(j.error||"error"); return j;
}
function formValues(){
  const f={};
  document.querySelectorAll("[data-dest]").forEach(el=>{f[el.dataset.dest]=el.type==="checkbox"?el.checked:el.value;});
  return f;
}
function buildForm(){
  const box=$("params"); box.innerHTML="";
  META.groups.forEach(g=>{
    const d=document.createElement("details"); if(["control","camera"].includes(g.title)) d.open=true;
    d.innerHTML=`<summary>${g.title}</summary>`; const grid=document.createElement("div"); grid.className="grid";
    g.items.forEach(it=>{
      const saved=META.form[it.dest]; const lab=document.createElement("label"); lab.title=it.help;
      if(it.flag){lab.className="flag"; lab.innerHTML=`<input type="checkbox" data-dest="${it.dest}"> ${it.opt}`;
        lab.querySelector("input").checked=saved===true||saved==="true";}
      else if(it.choices){lab.innerHTML=`${it.opt}<select data-dest="${it.dest}">${it.choices.map(c=>`<option>${c}</option>`).join("")}</select>`;
        lab.querySelector("select").value=(saved!==undefined&&saved!=="")?saved:it.default;}
      else{lab.innerHTML=`${it.opt}<input data-dest="${it.dest}" placeholder="${it.default===null?"":it.default}">`;
        const v=(saved!==undefined)?saved:(it.default===null?"":it.default); lab.querySelector("input").value=v;}
      grid.appendChild(lab);
    });
    d.appendChild(grid); box.appendChild(d);
  });
}
function resetDefaults(){ META.form={}; buildForm(); api("/api/settings",{form:formValues()}); }
function satChoice(){return {norad:$("norad").value||$("preset").value, tle_text:$("tle").value.trim()};}
async function loadSat(refresh){
  const c=satChoice(); $("satinfo").textContent="Loading…";
  const j=await api("/api/satellite",{...c,refresh,form:formValues()});
  if(j.ok){const s=j.sat; $("satinfo").innerHTML=`<b>${s.name}</b> · NORAD ${s.norad} · TLE ${s.epoch} (<span class="${s.age_days>2?'warn':''}">${s.age_days.toFixed(1)} days</span>) · ${s.source}`;
    $("passes").querySelector("tbody").innerHTML=""; PASSES=[]; SEL=null;} else $("satinfo").textContent="Not loaded.";
}
async function listPasses(){
  const tb=$("passes").querySelector("tbody"); tb.innerHTML=`<tr><td colspan=8 class="quiet">Computing…</td></tr>`;
  const j=await api("/api/passes",{form:formValues(),visibility:$("vis").checked});
  tb.innerHTML=""; if(!j.ok) return; PASSES=j.passes; SEL=PASSES.length?0:null;
  if(!PASSES.length) tb.innerHTML=`<tr><td colspan=8 class="quiet">No pass matches the criteria (${j.total} passes found). ${j.hint||""}</td></tr>`;
  PASSES.forEach(p=>{
    const tr=document.createElement("tr"); tr.className="pass"+(p.index===SEL?" sel":"");
    const v=p.visibility?p.visibility.label:"—"; const vc=v.startsWith("visible")?"ok":"quiet";
    tr.innerHTML=`<td>${p.index}</td><td>${p.rise}${p.static?' <span class="ok">STATIONARY / ALWAYS UP</span>':p.in_progress?' <span class="warn">IN PROGRESS</span>':''}</td><td>${fmt(p.culm_alt,1)}°</td><td>${fmt(p.duration_min,1)} min</td>`+
      `<td>${fmt(p.az_rise,1)}→${fmt(p.az_set,1)}°</td><td>${fmt(p.vmax,2)}°/s</td><td class="${p.over_vmax?'bad':''}">${fmt(p.steps,0)}</td><td class="${vc}">${v}</td>`;
    tr.onclick=()=>{SEL=p.index; document.querySelectorAll("tr.pass").forEach(x=>x.classList.remove("sel")); tr.classList.add("sel");};
    tb.appendChild(tr);
  });
}
async function connect(){ $("conninfo").textContent="Connecting…";
  const j=await api("/api/connect",{form:formValues()});
  if(j.ok) $("conninfo").innerHTML=`${j.info.model||"SeeStar"} · fw ${j.info.firmware} · read connection ${j.link} · mount Alt ${fmt(j.alt)}° Az ${fmt(j.az)}°<br>Hard stops: ${j.limits}`;
  else $("conninfo").textContent="Not connected."; }
async function disconnect(){ const j=await api("/api/disconnect",{}); if(j.ok){$("conninfo").textContent="Not connected."; $("caminfo").textContent="";} }
async function camera(){ $("caminfo").textContent="Setting up the camera…";
  const j=await api("/api/camera",{form:formValues()}); if(!j.ok){$("caminfo").textContent="";return;}
  const c=j.camera; $("caminfo").innerHTML=`Camera: ${c.mode} · ${c.manual_exp?"manual":"automatic"} exposure/gain${c.ok===false?' · <span class="warn">setup reported errors (see log)</span>':''}<br>`+
   `RTSP: <code>${c.rtsp}</code> <button onclick="copy('${c.rtsp}')">copy</button><br>ffplay: <code>${j.ffplay}</code> <button onclick="copy('${j.ffplay}')">copy</button>`; }
async function mount(a,extra){ const b={action:a,form:formValues(),...(extra||{})}; if(a==="heater") b.power=$("heatpw").value;
  await api("/api/mount",b); }
async function mountDanger(a){ const w=a==="reboot"?"REBOOT":"SHUTDOWN";
  const msg=a==="reboot"?"The SeeStar restarts (about 1–2 min); press Connect afterwards.":"The SeeStar turns off and will not restart by itself.";
  const t=prompt(`${msg}\nType ${w} to confirm:`); if(t===null) return; await mount(a,{confirm_text:t}); }
function showMount(s){
  const m=s.mount_status, busy=s.mount_busy;
  document.querySelectorAll(".mbtn button").forEach(b=>b.disabled=!s.connected||!!busy||(s.running&&b.textContent!=="Refresh"));
  if(!m){ if(!s.connected) $("mstatus").innerHTML=busy?`<span>${busy}…</span>`:"Connect to read the mount status."; $("mwarn").innerHTML=""; return; }
  const yn=(v,a,b)=>v===null||v===undefined?"?":(v?a:b);
  const cd=m.clock_diff;
  const rows=[["arm",m.arm_closed?'<span class="warn">CLOSED</span>':'<span class="ok">open</span>'],
    ["mode",yn(m.equ_mode,'<span class="bad">EQ</span>',"Alt/Az")+" · sidereal tracking "+yn(m.tracking,'<span class="warn">on</span>',"off")+(m.move_type&&m.move_type!=="none"?` · moving (${m.move_type})`:"")],
    ["battery",`${fmt(m.battery,0)}% · ${m.charger||"?"}`],["temperature",`CPU ${fmt(m.temp,1)} °C · battery ${fmt(m.battery_temp,0)} °C`],
    ["base tilt",`${fmt(m.tilt,2)}° · compass ${fmt(m.compass,1)}°`],["location",`${fmt(m.lat,4)}, ${fmt(m.lon,4)}`],
    ["clock",cd===null||cd===undefined?"?":`${cd>=0?"+":""}${fmt(cd,1)} s from the PC`],
    ["dew heater",yn(m.heater,"on","off")+" · auto power-off "+yn(m.auto_power_off,"on","off")]];
  if(busy) rows.unshift(["action",`<span class="warn">${busy}…</span>`]);
  $("mstatus").innerHTML=rows.map(r=>`<b>${r[0]}</b><span>${r[1]}</span>`).join("");
  $("mwarn").innerHTML=(m.warnings||[]).map(w=>`<div class="warn">⚠ ${w}</div>`).join("");
}
// ---- pointing ----
function hms(h){ if(h===null||h===undefined) return "—"; h=((h%24)+24)%24; const t=Math.round(h*3600); return `${Math.floor(t/3600)}h${String(Math.floor(t%3600/60)).padStart(2,"0")}m${String(t%60).padStart(2,"0")}s`; }
function dms(d){ if(d===null||d===undefined) return "—"; const sg=d<0?"−":"+"; const t=Math.round(Math.abs(d)*3600); return `${sg}${Math.floor(t/3600)}°${String(Math.floor(t%3600/60)).padStart(2,"0")}′${String(t%60).padStart(2,"0")}″`; }
let LASTPOS=null, LOCFILLED=false;
function fillCurrent(){ if(!LASTPOS) return; $("galt").value=LASTPOS.alt.toFixed(2); $("gaz").value=(((LASTPOS.az%360)+360)%360).toFixed(2); }
async function gotoPos(){ const a=parseFloat($("galt").value), z=parseFloat($("gaz").value);
  if(isNaN(a)||isNaN(z)){alert("type Alt and Az in degrees");return;} await api("/api/goto",{alt:a,az:z,form:formValues()}); }
async function gotoSat(){ await api("/api/goto",{target:"satellite",form:formValues()}); }
async function wheel(p){ $("wheelinfo").textContent=" moving…"; const j=await api("/api/wheel",{pos:p}); if(j.ok) $("wheelinfo").textContent=" "+j.name; }
async function setLocation(){ const la=parseFloat($("slat").value), lo=parseFloat($("slon").value);
  if(isNaN(la)||isNaN(lo)){alert("type latitude and longitude in degrees");return;}
  if(!confirm(`Set the SeeStar site to ${la}, ${lo}?`)) return; await api("/api/location",{lat:la,lon:lo}); }
function paramEl(d){ return document.querySelector(`[data-dest=${d}]`); }
function locFromParams(){ $("slat").value=paramEl("lat").value; $("slon").value=paramEl("lon").value; }
function locToParams(){ if($("slat").value==="") return; paramEl("lat").value=$("slat").value; paramEl("lon").value=$("slon").value;
  $("joyinfo").textContent="--lat/--lon updated in the parameters (used from the next action)."; }
const JOY={active:false,x:0,y:0,timer:null,enabled:false};
function joyDraw(){ const c=$("joy"), d=devicePixelRatio, w=c.width=c.clientWidth*d, h=c.height=c.clientHeight*d, x=c.getContext("2d"), r=w/2;
  x.clearRect(0,0,w,h); x.strokeStyle="#2c333d"; x.lineWidth=d;
  [0.33,0.66,0.98].forEach(f=>{x.beginPath(); x.arc(r,r,r*f,0,7); x.stroke();});
  x.beginPath(); x.moveTo(r,4*d); x.lineTo(r,h-4*d); x.moveTo(4*d,r); x.lineTo(w-4*d,r); x.stroke();
  x.fillStyle="#9aa4b2"; x.font=`${14*d}px sans-serif`; x.textAlign="center";
  x.fillText("Alt+",r,16*d); x.fillText("Alt−",r,h-8*d); x.textAlign="right"; x.fillText("Az+",w-8*d,r-6*d); x.textAlign="left"; x.fillText("Az−",8*d,r-6*d);
  const kx=r+JOY.x*r*0.98, ky=r-JOY.y*r*0.98;
  x.fillStyle=JOY.enabled?(JOY.active?"#4ea1ff":"#3a4a5c"):"#252b33"; x.beginPath(); x.arc(kx,ky,16*d,0,7); x.fill(); }
function joyVec(ev){ const c=$("joy"), b=c.getBoundingClientRect(), r=b.width/2;
  let dx=(ev.clientX-b.left-r)/r, dy=-(ev.clientY-b.top-r)/r; const m=Math.hypot(dx,dy); if(m>1){dx/=m;dy/=m;} JOY.x=dx; JOY.y=dy; }
function joyCmd(){ const m=Math.min(1,Math.hypot(JOY.x,JOY.y)); const sp=Math.round(parseInt($("jmax").value)*m*m);
  const ang=(Math.atan2(JOY.y,JOY.x)*180/Math.PI+360)%360; return {angle:Math.round(ang),speed:m<0.06?0:Math.max(1,sp)}; }
async function joySend(){ const c=joyCmd(); $("joyinfo").textContent=c.speed?`angle ${c.angle}° · ${c.speed} steps/s (${(c.speed/240).toFixed(2)}°/s)`:"centre: stopped";
  if(c.speed===0){ await fetch("/api/jog",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({speed:0})}); return; }
  const r=await fetch("/api/jog",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(c)}); const j=await r.json().catch(()=>({}));
  if(!j.ok){ joyEnd(); $("joyinfo").textContent="⚠ "+(j.error||"joystick refused"); } }
function joyEnd(){ if(!JOY.active) return; JOY.active=false; clearInterval(JOY.timer); JOY.timer=null; JOY.x=JOY.y=0; joyDraw();
  fetch("/api/jog",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({speed:0})}); $("joyinfo").textContent="released: stopped"; }
function joySetup(){ const c=$("joy");
  c.addEventListener("pointerdown",ev=>{ if(!JOY.enabled) return; c.setPointerCapture(ev.pointerId); JOY.active=true; joyVec(ev); joyDraw(); joySend(); JOY.timer=setInterval(joySend,250); });
  c.addEventListener("pointermove",ev=>{ if(!JOY.active) return; joyVec(ev); joyDraw(); });
  ["pointerup","pointercancel","lostpointercapture"].forEach(e=>c.addEventListener(e,joyEnd));
  window.addEventListener("blur",joyEnd); document.addEventListener("visibilitychange",()=>{ if(document.hidden) joyEnd(); });
  joyDraw(); }
function showPointing(s){
  const free=s.connected&&!s.running&&!s.mount_busy;
  document.querySelectorAll(".pbtn button,.pbtn input,.pbtn select").forEach(b=>b.disabled=!free);
  document.querySelectorAll(".wbtn button").forEach(b=>{b.disabled=!s.connected||s.running; b.classList.toggle("on",!!(s.wheel&&String(s.wheel.pos)===b.dataset.pos));});
  document.querySelectorAll(".lbtn button").forEach(b=>b.disabled=!s.connected||s.running);
  if(JOY.enabled!==free){ JOY.enabled=free; if(!free) joyEnd(); joyDraw(); }
  if(s.wheel&&!$("wheelinfo").textContent.includes("moving")) $("wheelinfo").textContent=" "+s.wheel.name;
  const m=s.mount_status; if(m&&!LOCFILLED&&m.lat!==null&&m.lat!==undefined){ $("slat").value=m.lat.toFixed(4); $("slon").value=m.lon.toFixed(4); LOCFILLED=true; }
  if(!s.mount){ $("pos").innerHTML='<b>position</b><span class="quiet">not connected</span>'; LASTPOS=null; return; }
  LASTPOS=s.mount; const e=s.equ;
  $("pos").innerHTML=`<b>Alt / Az</b><span class="big">${fmt(s.mount.alt,3)}° · ${fmt(((s.mount.az%360)+360)%360,3)}°</span>`+
    `<b>RA / Dec</b><span>${e?hms(e.ra)+" · "+dms(e.dec):'<span class="quiet">—</span>'}</span>`+
    (s.mount_busy?`<b>busy</b><span class="warn">${s.mount_busy}…</span>`:"");
}
function copy(t){ if(navigator.clipboard) navigator.clipboard.writeText(t); else prompt("Copy:",t); }
function mode(){return document.querySelector("input[name=mode]:checked").value;}
async function plan(){ if(SEL===null){alert("list the passes and select one");return;}
  $("planinfo").textContent="Planning…"; const j=await api("/api/plan",{form:formValues(),pass_index:SEL,mode:mode()});
  if(!j.ok){$("planinfo").textContent="No plan.";return;} const p=j.plan;
  $("planinfo").innerHTML=`<div class="kv"><b>mode</b><span>${p.mode}</span><b>segment</b><span>${p.segment}</span><b>range</b><span>${p.alt_range}</span><b>max rate</b><span>${p.max_rate}</span>`+
   `<b>mount now</b><span>${p.current}</span><b>start point</b><span>${p.start}</span><b>pre-positioning</b><span>${p.move}</span>`+(p.entry?`<b>timing</b><span>${p.entry}</span>`:"")+`<b>hard stops</b><span>${p.limits}</span></div>`+
   p.warnings.map(w=>`<div class="warn">⚠ ${w}</div>`).join(""); }
async function start(){ const j=await api("/api/start",{confirm:$("confirm").checked}); if(j.ok){ERR=[]; TRAIL=[]; $("result").textContent="Running…";} }
async function stopAll(){ await fetch("/api/stop",{method:"POST"}); }
async function key(k){ await fetch("/api/offset",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({key:k})}); }
async function answer(a){ if(!PROMPT) return; await api("/api/answer",{id:PROMPT.id,answer:a}); $("modal").style.display="none"; PROMPT=null; }
document.addEventListener("keydown",e=>{
  const tag=(e.target.tagName||"").toLowerCase(); if(["input","textarea","select"].includes(tag)) return;
  const map={ArrowUp:"up",ArrowDown:"down",ArrowLeft:"left",ArrowRight:"right","<":"<",">":">","/":"/",";":";",z:"z",Z:"z"};
  const k=map[e.key]; if(!k) return; if(!["countdown","tracking","pre-positioning"].includes(LASTPHASE)) return;
  e.preventDefault(); key(k);
});
function drawChart(){
  const c=$("chart"), w=c.width=c.clientWidth*devicePixelRatio, h=c.height=c.clientHeight*devicePixelRatio, x=c.getContext("2d");
  const d=devicePixelRatio; x.clearRect(0,0,w,h);
  const hf=half(), Ymax=1.5;
  const Y=v=>h-8*d-Math.min(v,Ymax)/Ymax*(h-16*d);
  x.font=`${14*d}px sans-serif`; x.fillStyle="#9aa4b2";
  x.strokeStyle="#9aa4b2"; x.setLineDash([5*d,4*d]); x.beginPath(); x.moveTo(34*d,Y(1)); x.lineTo(w,Y(1)); x.stroke();
  x.strokeStyle="#2c333d"; x.beginPath(); x.moveTo(34*d,Y(0.5)); x.lineTo(w,Y(0.5)); x.stroke(); x.setLineDash([]);
  x.fillText("1",4*d,Y(1)+5*d); x.fillText("0.5",4*d,Y(0.5)+5*d); x.fillText("0",4*d,h-4*d);
  if(ERR.length<2) return;
  const t0=ERR[0][0], t1=ERR[ERR.length-1][0], X=t=>(t-t0)/Math.max(1,t1-t0)*(w-44*d)+38*d;
  [[2,hf.a,"#c39bff"],[3,hf.z,"#4ea1ff"]].forEach(([k,hh,col])=>{ x.strokeStyle=col; x.lineWidth=1.6*d; x.beginPath();
    ERR.forEach((p,i)=>{ const v=Math.abs(p[k])/hh; i?x.lineTo(X(p[0]),Y(v)):x.moveTo(X(p[0]),Y(v)); }); x.stroke(); });
}
// Virtual frame. The S50 image is portrait in Alt/Az: the long side along Alt, the short along Az.
// Colours per axis, as a fraction of the half frame on that axis: < 0.5 green, < 1 yellow, ≥ 1 red (outside).
const FOV={alt:1.28, az:0.72};
try{ const f=JSON.parse(localStorage.getItem("tracker_fov")||"null"); if(f&&f.alt>0&&f.az>0){FOV.alt=f.alt;FOV.az=f.az;} }catch(e){}
function fovSetup(){ $("fovalt").value=FOV.alt; $("fovaz").value=FOV.az;
  ["fovalt","fovaz"].forEach(id=>$(id).addEventListener("change",()=>{ const a=parseFloat($("fovalt").value), z=parseFloat($("fovaz").value);
    if(a>0&&z>0){FOV.alt=a;FOV.az=z; try{localStorage.setItem("tracker_fov",JSON.stringify(FOV));}catch(e){} drawChart(); } })); }
const half=()=>({a:FOV.alt/2, z:FOV.az/2});
function frac(v,h){ return v===undefined||v===null||isNaN(v)?null:Math.abs(v)/h; }
function fcls(r){ return r===null?"":r<0.5?"ok":r<1?"warn":"bad"; }
function fcol(r){ return r===null?"#3a4a5c":r<0.5?"#3ecf8e":r<1?"#f5b041":"#ff5c5c"; }
function sg(v,d){ return v===undefined||v===null||isNaN(v)?"—":(v>=0?"+":"−")+Math.abs(v).toFixed(d); }
function dcls(v,axis){ const h=half(); return fcls(frac(v,axis==="alt"?h.a:h.z)); }
let TRAIL=[];
function showFrame(t){
  const h=half(), dot=$("fdot");
  $("halfinfo").textContent=`· half frame: Alt ${(h.a*60).toFixed(1)}′ · Az ${(h.z*60).toFixed(1)}′`;
  if(!t||t.m_alt===undefined){ dot.setAttribute("fill","#3a4a5c"); if(!t){ $("fstate").textContent="—"; $("fmargin").textContent=""; } return; }
  const fa=frac(t.d_alt,h.a), fz=frac(t.d_az_sky,h.z), worst=Math.max(fa,fz);
  // the satellite sits at −diff in the image: a mount ahead in Az leaves it behind
  const cx=Math.max(4,Math.min(146,75-(t.d_az_sky/h.z)*74)), cy=Math.max(4,Math.min(263,133.5+(t.d_alt/h.a)*132.5));
  if(!TRAIL.length||TRAIL[TRAIL.length-1][2]!==t.err_tau){ TRAIL.push([cx,cy,t.err_tau]); if(TRAIL.length>12) TRAIL.shift(); }
  $("ftrail").innerHTML=TRAIL.slice(0,-1).map((p,i)=>`<circle cx="${p[0].toFixed(1)}" cy="${p[1].toFixed(1)}" r="2.5" fill="#4ea1ff" opacity="${((i+1)/TRAIL.length*0.6).toFixed(2)}"/>`).join("");
  dot.setAttribute("cx",cx.toFixed(1)); dot.setAttribute("cy",cy.toFixed(1)); dot.setAttribute("fill",fcol(worst));
  $("fstate").innerHTML=`<span class="${fcls(worst)}">${worst<1?"in frame":"out of frame"}</span>`;
  $("fmargin").innerHTML=`margin<br>Alt ${fmt(h.a-Math.abs(t.d_alt),2)}° · Az ${fmt(h.z-Math.abs(t.d_az_sky),2)}°`;
}
function liveTable(t){
  const m=t.m_alt!==undefined;
  const boxes=`<div class="lv2">
    <div class="lbox"><div class="l">calculation time + Δt (${sg(t.off_t,1)} s)</div><div class="lv">${t.calc_time}</div></div>
    <div class="lbox"><div class="l">τ [s] · remaining | total</div><div><span class="lv">${fmt(t.remaining,1)}</span> <span class="quiet">| ${fmt(t.duration,0)}</span></div></div></div>`;
  const tab=`<div id="livetab"><table>
    <colgroup><col style="width:30%"><col><col style="width:13%"><col style="width:22%"><col style="width:13%"></colgroup>
    <tr><th></th><th class="sep">Alt [°]</th><th>Δ°</th><th class="sep">Az [°]</th><th>Δ°</th></tr>
    <tr><td>satellite <span class="sm">(s)</span></td><td class="sep">${fmt(t.sat_alt,3)}</td><td></td><td class="sep">${fmt(t.sat_az,3)}</td><td></td></tr>
    <tr><td>mount target <span class="sm">(s + Δ)</span></td><td class="sep">${fmt(t.target_alt,3)}</td><td>${sg(t.off_alt,2)}</td><td class="sep">${fmt(t.target_az,3)}</td><td>${sg(t.off_az,2)}</td></tr>
    <tr><td>mount <span class="sm">(m)</span></td><td class="sep">${m?fmt(t.m_alt,3):"—"}</td><td></td><td class="sep">${m?fmt(t.m_az,3):"—"}</td><td></td></tr>
    <tr class="diff"><td>diff <span class="sm">(m − target)</span></td><td class="sep"></td><td class="${dcls(t.d_alt,'alt')}">${m?sg(t.d_alt,2):"—"}</td>
      <td class="sep ${dcls(t.d_az_sky,'az')}">${m?sg(t.d_az_sky,2):"—"} <span class="sm">· cos(Alt)</span></td><td class="${dcls(t.d_az_sky,'az')}">${m?sg(t.d_az,2):"—"}</td></tr>
  </table></div>`;
  return boxes+tab;
}
function showLive(s){
  $("phase").textContent=s.phase; LASTPHASE=s.phase; $("hdrmsg").textContent=s.error?("⚠ "+s.error):"";
  const rows=[["status",s.phase+(s.running?" (running)":"")]];
  if(s.mount) rows.push(["mount",`Alt ${fmt(s.mount.alt,3)}° · Az ${fmt(s.mount.az,3)}°`]);
  if(s.cmd!==undefined) rows.push(["commands",s.cmd]);
  if(s.countdown!==undefined){ const r=Math.round(s.countdown); rows.push(["countdown",`<span class="big">${Math.floor(r/60)}:${String(r%60).padStart(2,"0")}</span>`]);
    if(s.sat_now) rows.push(["satellite now",`Alt ${fmt(s.sat_now.alt)}° · Az ${fmt(s.sat_now.az)}° · ${fmt(s.sat_now.dist,0)} km`]); }
  if(s.track){ rows.length=0; rows.push(["status",`${s.phase}${s.running?" (running)":""} · cmd #${s.cmd??"—"}`]);
    const t=s.track; if(t.err!==undefined&&t.m_alt!==undefined&&(!ERR.length||t.err_tau>ERR[ERR.length-1][0])) ERR.push([t.err_tau,t.err,t.d_alt,t.d_az_sky]); }
  if(s.track){ showFrame(s.track); if(s.track.err!==undefined) $("skyv").textContent=fmt(s.track.err,1)+"′"; }
  $("live").innerHTML=rows.map(r=>`<b>${r[0]}</b><span>${r[1]}</span>`).join("");
  $("livetrack").innerHTML=s.track?liveTable(s.track):"";
  if(s.off) $("offinfo").innerHTML=`Alt ${s.off.alt>=0?"+":""}${fmt(s.off.alt)}° · Az ${s.off.az>=0?"+":""}${fmt(s.off.az)}°`+
    (s.track?` (sky ${fmt(s.track.sky_az)}°)`:"")+` · Δt ${s.off.t>=0?"+":""}${fmt(s.off.t,1)} s · Δt step ${fmt(s.off.step_t,1)} s`;
  if(s.prompt&&(!PROMPT||PROMPT.id!==s.prompt.id)){PROMPT=s.prompt; $("qtext").textContent=s.prompt.text; $("modal").style.display="flex";}
  if(!s.prompt&&PROMPT){PROMPT=null; $("modal").style.display="none";}
  $("startbtn").disabled=s.running||!!s.mount_busy;
  showMount(s);
  showPointing(s);
  $("ipinfo").innerHTML=s.ip?`<b>SeeStar IP</b><span><span class="ip">${s.ip}</span> <span class="quiet">· ${s.ip_how} · RTSP rtsp://${s.ip}:4554/stream</span></span>`
    :'<b>SeeStar IP</b><span class="quiet">not connected</span>';
  if(s.connected&&$("conninfo").textContent==="Not connected.") $("conninfo").textContent="Connected.";
  if(!s.connected&&$("conninfo").textContent!=="Not connected."&&!s.mount_busy) { $("conninfo").textContent="Not connected."; $("caminfo").textContent=""; }
  drawChart();
}
let RESULT_SHOWN=null;
async function showResult(){
  const j=await api("/api/result"); if(!j.ok||!j.result) return; const r=j.result;
  $("result").innerHTML=`<div>${r.aborted?'<span class="warn">⚠ '+r.aborted+'</span>':'<span class="ok">Completed</span>'} · rms ${fmt(r.rms,3)}° · p95 ${fmt(r.p95,3)}°</div>`+
    `<div class="quiet">${r.outdir}</div><div class="row">${r.files.map(f=>`<a href="/files/${f}?t=${Date.now()}" target="_blank" style="color:var(--acc)">${f}</a>`).join(" · ")}</div>`+
    (r.files.includes("tracking.png")
      ?`<img id="resimg" src="/files/tracking.png?t=${r.png_mtime||Date.now()}" alt="tracking.png" style="width:100%;border-radius:6px;margin-top:6px;background:#fff"
          onerror="this.replaceWith(Object.assign(document.createElement('div'),{className:'warn',textContent:'⚠ tracking.png exists but the browser could not load it: open the link above; the panel log says why.'}))">`
      :`<div class="warn">⚠ No plot: ${(r.plot&&r.plot.why)||"tracking.png was not created"}</div>`)+
    `<details><summary>summary.txt</summary><pre style="white-space:pre-wrap;font-size:14px">${r.text.replace(/</g,"&lt;")}</pre></details>`;
}
function startStream(){
  const es=new EventSource("/api/stream"); const logEl=$("log");
  es.onmessage=ev=>{ const d=JSON.parse(ev.data);
    if(d.logs&&d.logs.length){ const atEnd=logEl.scrollTop+logEl.clientHeight>=logEl.scrollHeight-20;
      d.logs.forEach(l=>{const div=document.createElement("div"); div.textContent=l.text; if(l.text.includes("⚠")) div.className="warn"; logEl.appendChild(div);});
      while(logEl.childNodes.length>800) logEl.removeChild(logEl.firstChild); if(atEnd) logEl.scrollTop=logEl.scrollHeight; }
    showLive(d.status);
    if(d.status.result&&d.status.result!==RESULT_SHOWN&&!d.status.running){RESULT_SHOWN=d.status.result; showResult();}
  };
  es.onerror=()=>{$("hdrmsg").textContent="⚠ connection to the panel lost — retrying (tracking continues on the server)";};
}
(async()=>{
  META=await api("/api/meta");
  const sel=$("preset"); META.presets.forEach(p=>{const o=document.createElement("option"); o.value=p.norad; o.textContent=`${p.name} · ${p.norad} · mag ${p.mag}`; sel.appendChild(o);});
  const o=document.createElement("option"); o.value=""; o.textContent="Other (type the NORAD number)"; sel.appendChild(o);
  sel.onchange=()=>{$("norad").value=sel.value;};
  const s=META.sat||{}; if(s.norad){ if([...sel.options].some(x=>x.value==String(s.norad))) sel.value=String(s.norad); else sel.value=""; $("norad").value=s.norad; } else $("norad").value=sel.value;
  if(s.tle_text) $("tle").value=s.tle_text;
  const k=META.keys; $("keyhelp").textContent=`Keyboard (page focused): arrows = Alt/Az ±${k.alt_step}° · < > = Δt ± step (initial ${k.t_step} s) · ; / = step ∓/± ${k.t_incr} s · z = reset`;
  buildForm(); joySetup(); fovSetup(); startStream();
})();
</script></body></html>
"""


def main():
    global LOG
    ap = argparse.ArgumentParser(description="Web panel v4 for seestar_tracker_v4")
    ap.add_argument("--host", default="127.0.0.1",
                    help="Interface to listen on (0.0.0.0 = reachable from the LAN, no password)")
    ap.add_argument("--port", type=int, default=5050)
    a = ap.parse_args()
    LOG = LogTee(sys.stdout)
    sys.stdout = LOG
    logging.getLogger("werkzeug").setLevel(logging.WARNING)
    load_settings()
    if a.host not in ("127.0.0.1", "localhost"):
        log(f"⚠ Listening on {a.host}: anyone on this network can move the mount. There is no password.")
    log(f"SeeStar tracker panel: http://{'127.0.0.1' if a.host in ('0.0.0.0', '') else a.host}:{a.port}")
    app.run(host=a.host, port=a.port, threaded=True, use_reloader=False)


if __name__ == "__main__":
    main()
