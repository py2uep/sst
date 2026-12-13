#!/usr/bin/env python3
"""
Satellite tracking with the ZWO SeeStar S50 — version 3.

Modes (chosen after the safety confirmation, or with --mode):
  * real time: moves the mount to where the satellite starts the segment (the
    rise, or the start of --window), shows a countdown with the satellite's
    current Alt/Az and starts at the true time. If the pass has already
    begun, it joins the pass in progress. Requires a mount referenced to the
    sky.
  * simulation: the shape of the pass, starting 3 s after pre-positioning.

v3 (over v2e): automatic SeeStar address, mount setup and maintenance (--do), always-up
    satellites (geostationary), and the web panel seestar_tracker_panel_v3.py.
v2e (over v2d): live keyboard adjustments (simulation and real time).
  During the countdown and the tracking:
    Up / Down      altitude offset  +/- ALT_STEP (0.1 deg)
    Right / Left   azimuth offset   +/- AZ_STEP  (0.1 deg, in degrees of the
                   mount's azimuth axis, no cos(alt) correction)
    > / <          time offset      +/- current step (initial T_STEP_INITIAL = 0.5 s):
                   the satellite is computed at tau + dt (dt > 0 computes ahead)
    / / ;          increase / decrease the time-offset step by T_STEP_INCR (0.5 s)
    z              reset the three offsets
  Offsets start at 0. Control, abort and statistics use the corrected target
  (where the mount should be); the error against the pure ephemeris is saved
  too. Every adjustment goes to the screen, to live_commands.log and to
  adjustments.csv; readings.csv and commands.csv carry the columns off_alt,
  off_az, off_t and calc_time.
  The status line shows the date/time used for the satellite calculation (real
  time: now + dt; simulation: the pass time for tau + dt), the satellite Alt/Az
  at that instant, the target with offsets, the mount and the error.
  All names (options, files, columns, messages) are in English since v2e.
  Camera: before pre-positioning, the script puts the camera in live view
  (--camera-mode, default scenery: no sidereal tracking), sets automatic
  exposure and gain (or manual values with --exposure-ms / --gain), and prints
  the RTSP address of the live video (rtsp://<ip>:4554/stream) to open in VLC
  or ffplay. Sidereal tracking is checked and turned off again after starting
  the view and before tracking, in case the camera mode turned it on.
  Mount setup: at connection the script prints a status report (arm open or
  closed, EQ/Alt-Az mode, battery and charger, temperatures, base tilt,
  compass, the SeeStar clock and location against the PC and --lat/--lon) with
  warnings. A closed arm is opened on request (--open-arm ask|yes|no) instead of
  stopping the script; --sync-time / --sync-location copy the PC clock and the
  observer to the SeeStar; --dew-heater sets the heater; --park-at-end closes
  the arm after the run. Maintenance actions run alone and exit:
      python seestar_tracker_v4.py --do status
      python seestar_tracker_v4.py --do sync-time sync-location open-arm
      python seestar_tracker_v4.py --do close-arm | reboot | shutdown

v2d (over v2c): azimuth hard stops.
  The S50 azimuth has limited rotation (cable stop). The firmware's own GoTo
  unwinds the other way; with scope_speed_move the base simply STOPS at the
  stop and the firmware emits an "Alert" event.
  * Pre-positioning one axis at a time (altitude, then azimuth, then a fine
    step). If the azimuth stalls, the stop is recorded and the script offers
    the long way around.
  * Stops recorded in --limits (default seestar_az_limits.json) and reused:
    the pre-positioning path avoids known stops, and tracking is refused if
    the pass crosses one.
  * Hard stop during tracking: aborts at once (azimuth stalled with a command
    in force) and records the stop.
  * Firmware events other than PiStatus are shown on screen immediately.
  The limits file is valid while the mount's azimuth reference does not
  change (a power cycle or an alignment may change it): delete it then, or
  use --ignore-limits.

v2c (over v2b):
  * pre-positioning goes to the satellite's real Alt AND Az at the start of
    the segment (--az-offset 0 is the default; "auto" restores the old
    behaviour, which started the segment at the mount's current azimuth);
  * pre-positioning at --vmax-goto (default 1200 steps/s), with a warning
    about the azimuth turn and the estimated time;
  * the integral term is frozen only with an error above --integration-error
    (default 0.25 deg): in v2b it froze above 3' and did not compensate small
    continuous losses, leaving a steady-state error;
  * summary with executed / commanded by off-axis angle (investigation of the
    loss in oblique motion).

v2b (over v2): detector of "hiccups" (short firmware speed drops, < 50 % for
>= 0.25 s) separate from stalls; logging of spontaneous firmware events
(PiStatus etc.) on both connections, correlated with the hiccups; faster
recovery when the error exceeds --recovery-error (the rate limit rises to
--dv-max-recovery).

Rewritten from the tests (Test 1, virtual tracking v1 and D3/D4/D5):
  * a new command replaces the previous one; resending a command (identical
    or with small angle/speed changes) does not lose motion;
  * a position read takes ~130–250 ms, with spikes of 1 s or more (Wi-Fi);
  * in v1, reads and commands shared one connection: a read spike held back
    the next command and, when the gap exceeded dur_sec, the mount STOPPED.
    From then on the correction entered an oscillating regime, with large
    command changes between cycles and loss of motion.

What changed in v2:
  1. Reads on a SECOND TCP connection, in their own thread. Commands never
     wait for a read. (--single-connection restores the old scheme.)
  2. dur_sec default 3 s: slack for communication spikes.
  3. Rate limit between commands: the prediction (feedforward) passes in
     full; the correction may change the speed by at most --dv-max deg/s per
     command (default 0.1), which prevents the oscillating regime without
     delaying the recovery after a stall.
  3b. Readings with an RTT far above normal (Wi-Fi spike) are logged but not
     used for correction: it is unknown when the position was measured.
  4. The PI correction uses only recent readings, integrates each reading
     once and has anti-windup.
  5. Stall diagnostics: the summary lists each stall with its time, duration
     and probable cause (gap between commands, missing readings).

Satellite profile: SGP4 (skyfield) every --profile-step s (default 0.05 s),
linearly interpolated; rates by central differences. The pass list uses a 1 s
step only to estimate the maximum rate.

Install:  pip install seestarpy skyfield numpy matplotlib
Usage:
    python seestar_tracker_v4.py --list
    python seestar_tracker_v4.py --window 120
    python seestar_tracker_v4.py                    # whole pass
    python seestar_tracker_v4.py --real-time        # true time (mount referenced to the sky)
    python seestar_tracker_v4.py --do status        # mount report only
"""

import argparse
import atexit
import collections
import contextlib
import csv
import io
import json
import math
import os
import select
import socket
import sys
import threading
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

import numpy as np


STEPS_PER_DEGREE = 240.0
API_MAX_SPEED = 1500
TESTED_SPEED = 1500
CELESTRAK_URL = "https://celestrak.org/NORAD/elements/gp.php?CATNR={norad}&FORMAT=tle"
BAURU = (-22.3147, -49.0606, 526.0)
FOV_HALF_SHORT = 0.36
FOV_HALF_LONG = 0.64
RTSP_PORT = 4554                 # telephoto live video (4555 = wide camera, S30 Pro)
AUTO_EXP_MS = -999000.0          # isp_exp_ms value meaning "automatic exposure"
AUTO_GAIN = -9990.0              # isp_gain value meaning "automatic gain"
# Firmware events that are logged but not printed (frequent and expected).
TRACKER_API = 4                  # interface version used by seestar_tracker_panel_v3.py
MOUNT_ACTIONS = ["status", "open-arm", "close-arm", "tracking-off", "sync-time", "sync-location",
                 "heater", "auto-off-disable", "reboot", "shutdown"]
ARM_TIMEOUT = 90.0               # s to wait for the arm to open or close
JSONRPC_PORT = 4700              # SeeStar command port (used to wait for a reboot)
QUIET_EVENTS = {"PiStatus", "View", "ContinuousExposure", "Exposure", "AutoExposure",
                "WheelMove", "Annotate", "SetPreview", "BatchStack", "Stack"}

# Live keyboard adjustments (v2e) — change the steps here.
ALT_STEP = 0.1           # deg per press of Up / Down
AZ_STEP = 0.1            # deg per press of Right / Left (degrees of the mount's azimuth axis)
T_STEP_INITIAL = 0.5     # s per press of > / < (initial time-offset step)
T_STEP_INCR = 0.5        # s added to / removed from the time-offset step by / and ;
T_STEP_MIN = 0.5         # smallest time-offset step (s)

PRINT_LOCK = threading.Lock()


def say(text, end="\n"):
    """Locked print: the keyboard, the reader and the control loop all write to the screen."""
    with PRINT_LOCK:
        print(text, end=end, flush=True)


# ======================================================================
# Arguments
# ======================================================================

def build_parser():
    """The command-line parser. The web panel reads it to build its parameter form."""
    ap = argparse.ArgumentParser(description="Satellite tracking — SeeStar S50 (v3)")
    g = ap.add_argument_group("equipment")
    g.add_argument("--ip", default=os.environ.get("SEESTAR_IP", "auto"),
                   help="SeeStar address, or 'auto' = the one seestarpy finds on the network "
                        "(default: $SEESTAR_IP or auto)")
    g.add_argument("--pem", default=os.environ.get(
        "SEESTAR_PEM", str(Path.home() / "python" / "seestar" / "seestar.pem")),
        help="seestarpy authentication key (default: $SEESTAR_PEM or ~/python/seestar/seestar.pem)")
    g.add_argument("--single-connection", action="store_true",
                   help="Reads and commands on the same connection (v1 scheme)")
    g = ap.add_argument_group("satellite and observer")
    g.add_argument("--norad", type=int, default=25544, help="NORAD number (25544 = ISS)")
    g.add_argument("--tle-file", help="Local TLE file")
    g.add_argument("--tle-max-age-h", type=float, default=6.0,
                   help="Download the TLE again when the cached file is older than this (h)")
    g.add_argument("--lat", type=float, default=BAURU[0], help="Observer latitude (deg)")
    g.add_argument("--lon", type=float, default=BAURU[1], help="Observer longitude (deg)")
    g.add_argument("--altitude-m", type=float, default=BAURU[2], help="Observer altitude (m)")
    g = ap.add_argument_group("pass")
    g.add_argument("--start", help="Search from this UTC date/time (YYYY-MM-DDTHH:MM)")
    g.add_argument("--days", type=float, default=2.0, help="Search window (days)")
    g.add_argument("--alt-min", type=float, default=10.0, help="Pass starts/ends at this altitude (deg)")
    g.add_argument("--culm-min", type=float, default=20.0, help="Minimum culmination (deg)")
    g.add_argument("--culm-max", type=float, default=85.0, help="Maximum culmination (deg)")
    g.add_argument("--pass", dest="pass_index", type=int, help="Pass number from the list (no question)")
    g.add_argument("--window", type=float, default=0.0,
                   help="Only N s around culmination (0 = whole pass)")
    g.add_argument("--static-duration", type=float, default=1800.0,
                   help="Satellite that stays above --alt-min (geostationary, or already up): "
                        "length of the segment offered, from --start/now (s)")
    g.add_argument("--profile-step", type=float, default=0.05, help="SGP4 profile step (s)")
    g.add_argument("--list", action="store_true", help="Only list the passes")
    g = ap.add_argument_group("control")
    g.add_argument("--period", type=float, default=2, help="Interval between commands (s)")
    g.add_argument("--dur", type=int, default=3, help="dur_sec of each command (watchdog, s)")
    g.add_argument("--lead", type=float, default=0.35, help="How early each command is sent (s)")
    g.add_argument("--kp", type=float, default=0.6, help="Proportional gain (1/s)")
    g.add_argument("--ki", type=float, default=0.05, help="Integral gain (1/s²)")
    g.add_argument("--vfb-max", type=float, default=0.5, help="Correction limit (deg/s)")
    g.add_argument("--dv-max", type=float, default=0.1,
                   help="Maximum change of the correction between commands (deg/s per command, per axis)")
    g.add_argument("--integration-error", type=float, default=0.25,
                   help="Above this error (deg, per axis) the integral does not accumulate (stalls, hiccups)")
    g.add_argument("--recovery-error", type=float, default=0.05,
                   help="Above this error (deg, per axis) the correction may change faster")
    g.add_argument("--dv-max-recovery", type=float, default=0.3,
                   help="Maximum change of the correction during recovery (deg/s per command)")
    g.add_argument("--max-age", type=float, default=0.8,
                   help="Readings older than this (s) are not used for correction")
    g.add_argument("--vmax", type=int, default=1200, help="Maximum speed (steps/s)")
    g.add_argument("--scale", type=float, default=STEPS_PER_DEGREE, help="Steps per degree (both axes)")
    g.add_argument("--scale-az", type=float, help="Steps per degree, azimuth (default: --scale)")
    g.add_argument("--scale-alt", type=float, help="Steps per degree, altitude (default: --scale)")
    g.add_argument("--read-stamp", type=float, default=0.5,
                   help="Reading timestamp within the round trip: 0 = send, 0.5 = middle, 1 = reply")
    g.add_argument("--az-offset", default="0",
                   help="Azimuth shift of the trajectory (deg). 0 = the satellite's real azimuth (default); "
                        "'auto' = the segment starts at the mount's current azimuth (only the altitude is "
                        "pre-positioned)")
    g.add_argument("--vmax-goto", type=int, default=1200,
                   help="Pre-positioning speed (steps/s)")
    g.add_argument("--hide-commands", action="store_true",
                   help="Do not print each command sent (live_commands.log is always written)")
    g.add_argument("--mode", choices=["ask", "real", "simulation"], default="ask",
                   help="Real time or simulation (default: ask after the safety confirmation)")
    g.add_argument("--real-time", action="store_true", help="Shortcut for --mode real")
    g.add_argument("--real-margin", type=float, default=15.0,
                   help="Real time: slack (s) between the end of pre-positioning and the start of tracking")
    g = ap.add_argument_group("camera")
    g.add_argument("--camera-mode", default="scenery",
                   help="Live-view mode started before pre-positioning (scenery, star, sun, moon...); "
                        "'none' = leave the camera as it is")
    g.add_argument("--ae-brightness", type=float, default=50.0,
                   help="Automatic exposure: target image brightness (%%)")
    g.add_argument("--exposure-ms", type=float,
                   help="Manual exposure (ms) instead of automatic")
    g.add_argument("--gain", type=float, help="Manual gain instead of automatic")
    g.add_argument("--rtsp-quality", choices=["keep", "HighQuality", "Smooth"], default="keep",
                   help="RTSP video quality (Smooth = lighter on Wi-Fi); keep = do not change")
    g.add_argument("--camera-stop-at-end", action="store_true",
                   help="Turn the live view off when tracking ends (default: leave it on)")
    g = ap.add_argument_group("mount setup")
    g.add_argument("--open-arm", choices=["ask", "yes", "no"], default="ask",
                   help="If the arm is closed at connection: ask (default; --auto = yes), open it, or stop")
    g.add_argument("--park-at-end", action="store_true",
                   help="Close the arm (park) after the run and the analysis")
    g.add_argument("--sync-time", action="store_true",
                   help="Copy the PC clock and time zone to the SeeStar at connection")
    g.add_argument("--sync-location", action="store_true",
                   help="Copy --lat/--lon to the SeeStar at connection")
    g.add_argument("--dew-heater", type=int,
                   help="Dew heater power at connection (0 = off, 1–100 %%); default: leave it as it is")
    g.add_argument("--min-battery", type=float, default=20.0,
                   help="Warn (and ask) below this battery level when not charging (%%)")
    g.add_argument("--max-tilt", type=float, default=1.0,
                   help="Warn when the base tilt from the level sensor exceeds this (deg)")
    g.add_argument("--clock-tolerance", type=float, default=2.0,
                   help="Warn when the SeeStar clock differs from the PC by more than this (s)")
    g.add_argument("--do", nargs="+", metavar="ACTION", choices=MOUNT_ACTIONS,
                   help="Only run these mount actions, in order, and exit: " + ", ".join(MOUNT_ACTIONS))
    g = ap.add_argument_group("diagnostics")
    g.add_argument("--hiccup-frac", type=float, default=0.5,
                   help="Hiccup: mount below this fraction of the reference speed")
    g.add_argument("--hiccup-min", type=float, default=0.25, help="Minimum hiccup duration (s)")
    g = ap.add_argument_group("azimuth hard stops")
    g.add_argument("--limits", default="seestar_az_limits.json",
                   help="File where azimuth hard stops are recorded and read")
    g.add_argument("--ignore-limits", action="store_true",
                   help="Do not use recorded stops for planning (detection continues)")
    g.add_argument("--stop-time", type=float, default=1.5,
                   help="Azimuth stalled for this long (s) with a command in force = hard stop")
    g = ap.add_argument_group("safety")
    g.add_argument("--alt-lim-min", type=float, default=0.0, help="Lowest allowed altitude (deg)")
    g.add_argument("--alt-lim-max", type=float, default=85.0, help="Highest allowed altitude (deg)")
    g.add_argument("--abort-error", type=float, default=3.0,
                   help="Abort when the sky error exceeds this (deg) after tau = 10 s")
    g = ap.add_argument_group("general")
    g.add_argument("--auto", action="store_true", help="No questions: first pass, default answers")
    g.add_argument("--output", help="Output folder (default: track3_YYYYMMDD_HHMMSS)")
    return ap


def parse_args(argv=None):
    ap = build_parser()
    a = ap.parse_args(argv)
    if not 1 <= a.vmax <= API_MAX_SPEED:
        ap.error(f"--vmax must be between 1 and {API_MAX_SPEED}")
    if not 1 <= a.dur <= 10:
        ap.error("--dur must be between 1 and 10")
    if a.dur <= a.period + a.lead:
        ap.error("--dur must be greater than period + lead")
    a.scale_az = a.scale_az or a.scale
    a.scale_alt = a.scale_alt or a.scale
    return a


# Hooks for the web panel. PROMPT_HOOK(prompt) -> answer replaces input();
# STOP interrupts pre-positioning, countdown and tracking from another thread.
PROMPT_HOOK = None
STOP = threading.Event()


class Stopped(RuntimeError):
    """Raised when STOP is set during pre-positioning or the countdown."""


def interruptible_sleep(seconds):
    if STOP.wait(seconds):
        raise Stopped("stopped by the operator")


def ask(prompt):
    if PROMPT_HOOK is not None:
        return str(PROMPT_HOOK(prompt)).strip().lower()
    try:
        return input(prompt).strip().lower()
    except EOFError:
        return "q"


def wrap180(x):
    return (x + 180.0) % 360.0 - 180.0


def local(dt):
    return dt.astimezone().strftime("%d/%m %H:%M:%S")


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


# ======================================================================
# Satellite and profile
# ======================================================================

def load_satellite(args, ts):
    from skyfield.api import load
    from skyfield.iokit import parse_tle_file
    if args.tle_file:
        path = Path(args.tle_file).expanduser()
    else:
        path = Path(f"tle_{args.norad}.txt")
        age_h = (time.time() - path.stat().st_mtime) / 3600 if path.exists() else None
        if age_h is None or age_h > args.tle_max_age_h:
            print(f"Downloading TLE from Celestrak (NORAD {args.norad})...")
            try:
                tmp = path.with_suffix(".tmp")
                load.download(CELESTRAK_URL.format(norad=args.norad), filename=str(tmp))
                if b"No GP data" in tmp.read_bytes() or tmp.stat().st_size < 100:
                    raise RuntimeError(tmp.read_text(errors="replace").strip()[:200])
                tmp.replace(path)
            except Exception as exc:  # noqa: BLE001
                if not path.exists():
                    raise SystemExit(f"TLE download failed: {exc}")
                print(f"  ⚠ download failed ({exc}); using the {age_h:.1f} h old cache.")
        else:
            print(f"Cached TLE: {path} ({age_h:.1f} h)")
    with open(path, "rb") as f:
        sats = list(parse_tle_file(f, ts))
    if not sats:
        raise SystemExit(f"No valid TLE in {path}")
    sat = sats[0]
    print(f"Satellite: {sat.name} · TLE {sat.epoch.utc_strftime('%Y-%m-%d %H:%M')} UTC "
          f"({ts.now() - sat.epoch:.1f} days)")
    return sat


def build_profile(sat, observer, ts, t_a, t_b, step):
    n = int(round((t_b - t_a) * 86400 / step)) + 1
    jd = t_a.tt + np.arange(n) * step / 86400.0
    alt, az, dist = (sat - observer).at(ts.tt_jd(jd)).altaz()
    tau = np.arange(n) * step
    alt_d = alt.degrees
    az_d = np.degrees(np.unwrap(np.radians(az.degrees)))
    valt = np.gradient(alt_d, tau)
    vaz = np.gradient(az_d, tau)
    return {"tau": tau, "alt": alt_d, "az": az_d, "valt": valt, "vaz": vaz,
            "speed": np.hypot(valt, vaz), "dist_km": dist.km}


LONG_SEGMENT_S = 3 * 3600        # a visible stretch longer than this is listed as "stationary"


def find_passes(sat, observer, ts, args):
    """Visible stretches above --alt-min. Besides rise→set passes it returns:
    · a stretch already in progress at the start of the search (its rise is earlier);
    · a stretch still in progress at the end of the search;
    · a satellite that never rises or sets (geostationary): one "stationary" segment of
      --static-duration seconds from --start/now.
    Very long stretches (> 3 h) are also offered as a stationary segment."""
    now = datetime.now(timezone.utc)
    start = (datetime.fromisoformat(args.start).replace(tzinfo=timezone.utc)
             if args.start else now)
    # Starts 20 min earlier to include a pass already in progress (its rise is
    # in the past); passes that have already ended are dropped below.
    t0, t1 = ts.from_datetime(start - timedelta(minutes=20)), ts.from_datetime(start + timedelta(days=args.days))
    times, events = sat.find_events(observer, t0, t1, altitude_degrees=args.alt_min)
    diff = sat - observer
    alt_at = lambda t: float(diff.at(t).altaz()[0].degrees)  # noqa: E731

    segs, cur = [], None
    if alt_at(t0) >= args.alt_min:
        cur = {"rise": t0, "open_start": True}
    for t, e in zip(times, events):
        if e == 0:
            cur = {"rise": t, "open_start": False}
        elif e == 2 and cur is not None:
            cur["set"] = t
            segs.append(cur)
            cur = None
    if cur is not None:                       # still up at the end of the search
        cur["set"], cur["open_end"] = t1, True
        segs.append(cur)

    passes = []
    for sg in segs:
        if sg["set"].utc_datetime() <= start:
            continue
        long_ = (sg["set"].tt - sg["rise"].tt) * 86400 > LONG_SEGMENT_S
        if sg.get("open_start") or sg.get("open_end") or long_:
            # No usable rise (or set): offer --static-duration seconds from start/now,
            # clipped to the visible stretch.
            a = max(sg["rise"].tt, ts.from_datetime(max(start, now) if not args.start else start).tt)
            b = min(sg["set"].tt, a + args.static_duration / 86400)
            if (b - a) * 86400 < 30:
                continue
            p = {"rise": ts.tt_jd(a), "set": ts.tt_jd(b), "static": True}
        else:
            p = {"rise": sg["rise"], "set": sg["set"], "static": False}
        pr = build_profile(sat, observer, ts, p["rise"], p["set"], 1.0)   # for the list and culmination
        i = int(np.argmax(pr["alt"]))
        p.update(culm=ts.tt_jd(p["rise"].tt + pr["tau"][i] / 86400), culm_alt=float(pr["alt"][i]),
                 dur_s=float(pr["tau"][-1]), vmax=float(pr["speed"].max()),
                 az_rise=float(pr["az"][0] % 360), az_set=float(pr["az"][-1] % 360))
        p["in_progress"] = p["rise"].utc_datetime() <= now < p["set"].utc_datetime()
        passes.append(p)
    return passes


def no_pass_hint(passes, args):
    if not passes:
        return (f" The satellite never gets above --alt-min {args.alt_min:g}° from here in "
                f"{args.days:g} days (or the TLE is wrong).")
    best = max(p["culm_alt"] for p in passes)
    return (f" {len(passes)} found, highest {best:.1f}°: outside --culm-min {args.culm_min:g}° / "
            f"--culm-max {args.culm_max:g}°.")


def segment_times(p, args, ts):
    """Start/end of the stretch to track: the whole pass, or --window s around culmination.
    A stationary segment ignores --window (its length is --static-duration)."""
    t_a, t_b = p["rise"], p["set"]
    if args.window > 0 and not p.get("static"):
        h = args.window / 2 / 86400
        t_a, t_b = ts.tt_jd(max(t_a.tt, p["culm"].tt - h)), ts.tt_jd(min(t_b.tt, p["culm"].tt + h))
    return t_a, t_b


class Target:
    def __init__(self, prof, az_offset):
        self.p = prof
        self.off = az_offset
        self.duration = float(prof["tau"][-1])

    def _i(self, k, tau):
        return float(np.interp(tau, self.p["tau"], self.p[k]))

    def pos(self, tau):
        return self._i("alt", tau), self._i("az", tau) + self.off

    def rate(self, tau):
        if tau < 0 or tau > self.duration:
            return 0.0, 0.0
        return self._i("valt", tau), self._i("vaz", tau)


def fmt_calc(ts_unix):
    """Local date/time with tenths of a second."""
    d = datetime.fromtimestamp(ts_unix)
    return d.strftime("%d/%m %H:%M:%S") + f".{int(ts_unix * 10) % 10}"


class Offsets:
    """Offsets adjustable live. Keeps the history for the analysis."""

    def __init__(self):
        self.lock = threading.Lock()
        self.alt = 0.0
        self.az = 0.0
        self.t = 0.0
        self.step_t = T_STEP_INITIAL
        self.history = [{"t": 0.0, "key": "start", "off_alt": 0.0, "off_az": 0.0,
                         "off_t": 0.0, "step_t": self.step_t}]

    def get(self):
        with self.lock:
            return self.alt, self.az, self.t

    def at(self, t_abs):
        """Offsets in force at instant t_abs (for the analysis)."""
        h = self.history[0]
        for e in self.history:
            if e["t"] <= t_abs:
                h = e
            else:
                break
        return h["off_alt"], h["off_az"], h["off_t"]

    def apply(self, key):
        """Applies one key. Returns a description of the adjustment, or None."""
        with self.lock:
            if key == "up":
                self.alt += ALT_STEP
                what = f"↑ Alt +{ALT_STEP:g}°"
            elif key == "down":
                self.alt -= ALT_STEP
                what = f"↓ Alt −{ALT_STEP:g}°"
            elif key == "right":
                self.az += AZ_STEP
                what = f"→ Az +{AZ_STEP:g}°"
            elif key == "left":
                self.az -= AZ_STEP
                what = f"← Az −{AZ_STEP:g}°"
            elif key == ">":
                self.t += self.step_t
                what = f"> Δt +{self.step_t:g} s"
            elif key == "<":
                self.t -= self.step_t
                what = f"< Δt −{self.step_t:g} s"
            elif key == "/":
                self.step_t += T_STEP_INCR
                what = f"/ Δt step → {self.step_t:g} s"
            elif key == ";":
                self.step_t = max(T_STEP_MIN, self.step_t - T_STEP_INCR)
                what = f"; Δt step → {self.step_t:g} s"
            elif key == "z":
                self.alt = self.az = self.t = 0.0
                what = "z offsets reset"
            else:
                return None
            # rounding avoids accumulating 0.30000000000000004
            self.alt, self.az, self.t = round(self.alt, 6), round(self.az, 6), round(self.t, 6)
            self.history.append({"t": time.time(), "key": what, "off_alt": self.alt,
                                 "off_az": self.az, "off_t": self.t, "step_t": self.step_t})
            return what

    def describe(self):
        with self.lock:
            return (f"offsets Alt {self.alt:+.2f}° Az {self.az:+.2f}° Δt {self.t:+.1f} s "
                    f"(Δt step {self.step_t:g} s)")

    def adjustments(self):
        return self.history[1:]


class AdjustedTarget:
    """Effective target = ephemeris at tau + dt, plus the Alt and Az offsets."""

    def __init__(self, base, offsets, t_calc0):
        self.base = base
        self.offsets = offsets
        self.p = base.p
        self.off = base.off
        self.duration = base.duration
        self.t_calc0 = t_calc0          # pass time (unix) that corresponds to tau = 0

    def pos(self, tau, off=None):
        oa, oz, ot = off if off is not None else self.offsets.get()
        a, z = self.base.pos(tau + ot)
        return a + oa, z + oz

    def rate(self, tau, off=None):
        ot = (off if off is not None else self.offsets.get())[2]
        return self.base.rate(tau + ot)

    def ephemeris(self, tau, off=None):
        """Pure ephemeris at the calculation instant (tau + dt), without position offsets."""
        ot = (off if off is not None else self.offsets.get())[2]
        return self.base.pos(tau + ot)

    def calc_time(self, tau, off=None):
        ot = (off if off is not None else self.offsets.get())[2]
        return self.t_calc0 + tau + ot


class Keyboard(threading.Thread):
    """Reads keys without Enter (cbreak mode). Ctrl+C keeps working."""

    KEYS = {"\x1b[A": "up", "\x1b[B": "down", "\x1b[C": "right", "\x1b[D": "left",
            "\x1bOA": "up", "\x1bOB": "down", "\x1bOC": "right", "\x1bOD": "left",
            ">": ">", "<": "<", "/": "/", ";": ";", "z": "z", "Z": "z"}

    def __init__(self, offsets, on_change):
        super().__init__(daemon=True, name="keyboard")
        self.offsets = offsets
        self.on_change = on_change
        self.stop_event = threading.Event()
        self.fd = None
        self.old = None

    def enable(self):
        if not sys.stdin.isatty():
            say("  ⚠ input is not a terminal: keyboard adjustments disabled.")
            return False
        try:
            import termios
            import tty
        except ImportError:          # Windows: no termios
            say("  ⚠ live keys need Linux or macOS; on Windows use the web panel for offsets.")
            return False
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        atexit.register(self.restore)
        self.start()
        return True

    def restore(self):
        self.stop_event.set()
        if self.fd is not None and self.old is not None:
            import termios
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
            except Exception:  # noqa: BLE001
                pass
            self.old = None

    def run(self):
        buf = ""
        while not self.stop_event.is_set():
            try:
                ready, _, _ = select.select([self.fd], [], [], 0.1)
            except (OSError, ValueError):
                return
            if not ready:
                if buf.startswith("\x1b"):     # lone Esc or incomplete sequence: discard
                    buf = ""
                continue
            try:
                buf += os.read(self.fd, 32).decode(errors="ignore")
            except OSError:
                return
            while buf:
                if buf[0] == "\x1b":
                    if len(buf) < 3:
                        break           # incomplete sequence: wait for the rest
                    key = self.KEYS.get(buf[:3])
                    buf = buf[3:]
                else:
                    key = self.KEYS.get(buf[0])
                    buf = buf[1:]
                if key:
                    what = self.offsets.apply(key)
                    if what:
                        self.on_change(what)


# ======================================================================
# Communication
# ======================================================================

def parse_coords(resp):
    if not isinstance(resp, dict):
        raise RuntimeError(f"unexpected response: {resp!r}")
    if resp.get("code") not in (0, None):
        raise RuntimeError(f"code={resp.get('code')} {resp.get('error')}")
    res = resp.get("result")
    if isinstance(res, dict):
        return float(res["alt"]), float(res["az"])
    if isinstance(res, (list, tuple)) and len(res) >= 2:
        return float(res[0]), float(res[1])
    raise RuntimeError(f"unexpected format: {res!r}")


class EventLog:
    """Spontaneous firmware events (frames that are not replies to a command)."""

    def __init__(self):
        self.rows = []
        self.lock = threading.Lock()

    def handler(self, connection):
        def on_frame(frame):
            if not isinstance(frame, dict):
                return
            name = frame.get("Event") or frame.get("event") or frame.get("method") or "?"
            if str(name) not in QUIET_EVENTS:
                say(f"\n  ⚠ firmware event ({connection}): "
                    f"{json.dumps(frame, default=str, ensure_ascii=False)[:300]}")
            with self.lock:
                self.rows.append({"t": time.time(), "connection": connection, "event": str(name),
                                  "state": frame.get("state"),
                                  "json": json.dumps(frame, default=str, ensure_ascii=False)[:400]})
        return on_frame

    def snapshot(self):
        with self.lock:
            return list(self.rows)

    def unique(self, window=1.0):
        """The same event arrives on both connections: keep the first copy."""
        out, last = [], {}
        for e in sorted(self.snapshot(), key=lambda x: x["t"]):
            key = (e["event"], e["json"])
            prev = last.get(key)
            if prev is not None and e["t"] - prev["t"] <= window and e["connection"] != prev["connection"]:
                continue
            last[key] = e
            out.append(e)
        return out


def attach_events(connection, events, name):
    if hasattr(connection, "add_event_handler"):
        connection.add_event_handler(events.handler(name))
        return True
    return False


class Reader(threading.Thread):
    """Reads the position continuously and keeps the latest reading."""

    def __init__(self, read_fn, t_frac):
        super().__init__(daemon=True, name="reader")
        self.read_fn = read_fn
        self.t_frac = t_frac
        self.rows = []
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.new_reading = threading.Event()
        self.errors = 0
        self.t0 = None              # instant tau = 0 (set when tracking starts)
        self.target = None

    def run(self):
        while not self.stop_event.is_set():
            ts = time.time()
            try:
                alt, az = self.read_fn()
            except Exception as exc:  # noqa: BLE001
                self.errors += 1
                with self.lock:
                    self.rows.append({"t_send": ts, "t_recv": time.time(), "t": ts,
                                      "alt": None, "az": None, "error": str(exc)[:120]})
                time.sleep(0.1)
                continue
            tr = time.time()
            rtt = tr - ts
            # With an RTT far above normal it is unknown when the position was
            # measured: the timestamp may be off by half the RTT. Such a
            # reading is logged but not used for correction or statistics.
            self._rtts = (getattr(self, "_rtts", []) + [rtt])[-20:]
            med = float(np.median(self._rtts))
            ok = rtt <= max(0.35, 2.0 * med)
            row = {"t_send": ts, "t_recv": tr, "t": ts + self.t_frac * rtt,
                   "alt": alt, "az": az, "error": "", "reliable": ok}
            if self.t0 is not None and self.target is not None:
                tau = row["t"] - self.t0
                off = self.target.offsets.get()
                a_t, z_t = self.target.pos(tau, off)
                a_e, z_e = self.target.ephemeris(tau, off)
                row.update(tau=tau, alt_target=a_t, az_target=z_t % 360,
                           e_alt=a_t - alt, e_az=wrap180(z_t - az),
                           alt_ephem=a_e, az_ephem=z_e % 360,
                           off_alt=off[0], off_az=off[1], off_t=off[2],
                           calc_time=fmt_calc(self.target.calc_time(tau, off)))
                row["e_sky"] = math.hypot(row["e_alt"], row["e_az"] * math.cos(math.radians(alt)))
                row["e_sky_ephem"] = math.hypot(a_e - alt, wrap180(z_e - az) * math.cos(math.radians(alt)))
            with self.lock:
                self.rows.append(row)
            self.new_reading.set()

    def recent(self, seconds):
        now = time.time()
        with self.lock:
            return [r for r in self.rows[-60:] if r["alt"] is not None and r.get("reliable")
                    and now - r["t"] <= seconds]

    def latest(self, reliable=True):
        with self.lock:
            for r in reversed(self.rows):
                if r["alt"] is not None and (r.get("reliable") or not reliable):
                    return r
        return None

    def snapshot(self):
        with self.lock:
            return list(self.rows)

    def wait_new(self, timeout=3.0):
        self.new_reading.clear()
        return self.new_reading.wait(timeout)


class Mount:
    """Every motion command goes through move(): this is where each command sent
    to the SeeStar is counted, printed and logged with a date/time stamp."""

    def __init__(self, raw, args):
        self.raw = raw
        self.args = args
        self.n = 0                  # number of commands sent in this session
        self.t0 = None              # tau = 0 of the tracking (set when it starts)
        self.show = not getattr(args, "hide_commands", False)
        self.log = None             # live_commands.log file

    def open_log(self, path):
        self.log = open(path, "a", buffering=1, encoding="utf-8")
        self.log.write("# n · local date/time · tau (s) · command · code · call duration\n")

    def move(self, angle, speed, dur):
        t_call = time.time()
        code, err = None, ""
        try:
            r = self.raw.scope_speed_move(angle=int(angle), speed=int(speed), dur_sec=int(dur))
            code = r.get("code") if isinstance(r, dict) else None
        except Exception as exc:  # noqa: BLE001
            err = str(exc)[:120]
        t_ret = time.time()
        self.n += 1
        # ---- log line for each command (date/time stamp + counter) ----
        stamp = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t_call)) + f".{int(t_call % 1 * 1000):03d}"
        tau = f"τ {t_call - self.t0:8.2f} s" if self.t0 is not None else "τ      —   "
        line = (f"#{self.n:5d}  {stamp}  {tau}  scope_speed_move angle={int(angle):3d} speed={int(speed):4d} "
                f"dur={int(dur)} → code {code}{' ERROR ' + err if err else ''} ({(t_ret - t_call) * 1000:.0f} ms)")
        if self.show:
            say("  " + line)            # one line per command; the status line follows below it
        if self.log:
            with PRINT_LOCK:
                self.log.write(line + "\n")
        return t_call, t_ret, code, err

    def stop(self):
        self.move(0, 0, 1)

    def note(self, text):
        """Writes an operator adjustment to the live log."""
        if self.log:
            with PRINT_LOCK:
                self.log.write(text + "\n")


def make_read_fn(raw, conn_mod, args, events):
    """Reads on a connection of its own; falls back to a single connection on failure."""
    if not args.single_connection:
        try:
            c = conn_mod._Connection(args.ip)
            attach_events(c, events, "read")
            alt, az = parse_coords(c.send({"method": "scope_get_horiz_coord"}, quiet=True))
            print(f"  Separate read connection OK (Alt {alt:.3f}°, Az {az:.3f}°).")
            return lambda: parse_coords(c.send({"method": "scope_get_horiz_coord"}, quiet=True)), "dual"
        except Exception as exc:  # noqa: BLE001
            print(f"  ⚠ second connection failed ({exc}); using a single connection.")
    return lambda: parse_coords(raw.scope_get_horiz_coord()), "single"


# ----------------------------------------------------------------------
# Mount setup: status report, arm, clock, location, heater, reboot, shutdown
# ----------------------------------------------------------------------
class MountNotReady(RuntimeError):
    """The mount cannot track as it is (closed arm, EQ mode...)."""


def _result(resp):
    return resp.get("result") if isinstance(resp, dict) else None


def _num(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def _parse_device_clock(res):
    """pi_get_time result → unix time, or None. Accepts a dict (year, mon, day, hour, min,
    sec, time_zone), a one-item list of it, or a date string."""
    if isinstance(res, list) and res:
        res = res[0]
    try:
        if isinstance(res, dict):
            from zoneinfo import ZoneInfo
            tzname = res.get("time_zone")
            try:
                tz = ZoneInfo(tzname) if tzname else None
            except Exception:  # noqa: BLE001
                tz = None
            dt = datetime(int(res["year"]), int(res["mon"]), int(res["day"]),
                          int(res["hour"]), int(res["min"]), int(float(res["sec"])))
            dt = dt.replace(tzinfo=tz) if tz else dt.astimezone()
            return dt.timestamp(), tzname
        if isinstance(res, str):
            return datetime.fromisoformat(res).timestamp(), None
    except Exception:  # noqa: BLE001
        pass
    return None, None


def read_mount_status(raw, args=None):
    """One status report of the SeeStar. Fields that a firmware does not report stay None.
    Never includes the Wi-Fi data (get_device_state also returns the AP password)."""
    keys = ["device", "mount", "pi_status", "balance_sensor", "compass_sensor", "location_lon_lat", "setting"]
    res = _result(raw.get_device_state(keys=keys)) or {}
    dev, mnt = res.get("device") or {}, res.get("mount") or {}
    pi, st = res.get("pi_status") or {}, res.get("setting") or {}
    bal = (res.get("balance_sensor") or {}).get("data") or {}
    cmp_ = (res.get("compass_sensor") or {}).get("data") or {}
    s = {
        "t": time.time(),
        "model": dev.get("product_model"), "firmware": dev.get("firmware_ver_string"),
        "arm_closed": mnt.get("close"), "equ_mode": mnt.get("equ_mode"),
        "tracking": mnt.get("tracking"), "move_type": mnt.get("move_type"),
        "battery": _num(pi.get("battery_capacity")), "charger": pi.get("charger_status"),
        "charge_online": pi.get("charge_online"), "temp": _num(pi.get("temp")),
        "battery_temp": _num(pi.get("battery_temp")), "overtemp": pi.get("is_overtemp"),
        "battery_overtemp": pi.get("battery_overtemp"),
        "heater": st.get("heater_enable"), "auto_power_off": st.get("auto_power_off"),
        "compass": _num(cmp_.get("direction")), "compass_cali": cmp_.get("cali"),
        "tilt": _num(bal.get("angle")),
    }
    if s["tilt"] is None:
        bx, by, bz = (_num(bal.get(k)) for k in ("x", "y", "z"))
        if None not in (bx, by, bz) and (bx * bx + by * by + bz * bz) > 0:
            g = math.sqrt(bx * bx + by * by + bz * bz)
            s["tilt"] = math.degrees(math.acos(max(-1.0, min(1.0, bz / g))))
    loc = res.get("location_lon_lat")
    if isinstance(loc, (list, tuple)) and len(loc) >= 2:
        s["lon"], s["lat"] = _num(loc[0]), _num(loc[1])
    else:
        s["lon"] = s["lat"] = None
    s["clock_diff"] = s["clock_tz"] = None
    try:
        t_send = time.time()
        r = raw.pi_get_time()
        t_dev, tzname = _parse_device_clock(_result(r))
        if t_dev is not None:
            s["clock_diff"] = t_dev - (t_send + time.time()) / 2   # + = SeeStar ahead
            s["clock_tz"] = tzname
    except Exception:  # noqa: BLE001
        pass
    s["warnings"] = mount_warnings(s, args)
    return s


def mount_warnings(s, args=None):
    w = []
    if s.get("arm_closed"):
        w.append("The arm is closed (parked): open it before tracking.")
    if s.get("equ_mode"):
        w.append("The mount is in EQ mode: satellite tracking needs Alt/Az mode "
                 "(set it from the app on a level base).")
    if s.get("move_type") not in (None, "none"):
        w.append(f"The mount is moving ({s['move_type']}).")
    min_batt = getattr(args, "min_battery", 20.0)
    if s.get("battery") is not None and s["battery"] < min_batt and not s.get("charge_online"):
        w.append(f"Battery {s['battery']:.0f}% and not charging.")
    if s.get("overtemp") or s.get("battery_overtemp"):
        w.append("Over-temperature reported by the SeeStar.")
    max_tilt = getattr(args, "max_tilt", 1.0)
    if s.get("tilt") is not None and s["tilt"] > max_tilt:
        w.append(f"Base tilt {s['tilt']:.2f}° (> {max_tilt:g}°): level the tripod; pointing errors grow with tilt.")
    if args is not None and s.get("lat") is not None and s.get("lon") is not None:
        if abs(s["lat"] - args.lat) > 0.05 or abs(wrap180(s["lon"] - args.lon)) > 0.05:
            w.append(f"SeeStar location {s['lat']:.3f}, {s['lon']:.3f} differs from --lat/--lon "
                     f"{args.lat:.3f}, {args.lon:.3f} (use sync-location). The tracker uses --lat/--lon.")
    tol = getattr(args, "clock_tolerance", 2.0)
    if s.get("clock_diff") is not None and abs(s["clock_diff"]) > tol:
        w.append(f"SeeStar clock {s['clock_diff']:+.1f} s from the PC (use sync-time). "
                 "Tracking uses the PC clock; keep the PC on NTP.")
    if s.get("auto_power_off"):
        w.append("Auto power-off is on (~15 min of inactivity). If you wait long for a pass, "
                 "turn it off (auto-off-disable).")
    return w


def print_mount_status(s):
    yn = lambda v, a="yes", b="no": "?" if v is None else (a if v else b)  # noqa: E731
    f = lambda v, fmt, unit="": "?" if v is None else format(v, fmt) + unit  # noqa: E731
    print(f"\nMount: {s.get('model')} · firmware {s.get('firmware')}")
    print(f"  arm {yn(s.get('arm_closed'), 'CLOSED', 'open')} · mode {yn(s.get('equ_mode'), 'EQ', 'Alt/Az')} · "
          f"sidereal tracking {yn(s.get('tracking'), 'on', 'off')} · moving: {s.get('move_type')}")
    print(f"  battery {f(s.get('battery'), '.0f', '%')} ({s.get('charger')}) · CPU {f(s.get('temp'), '.1f', ' °C')} · "
          f"battery {f(s.get('battery_temp'), '.0f', ' °C')} · dew heater {yn(s.get('heater'), 'on', 'off')}")
    print(f"  base tilt {f(s.get('tilt'), '.2f', '°')} · compass {f(s.get('compass'), '.1f', '°')} "
          f"(cali {s.get('compass_cali')}) · location {f(s.get('lat'), '.4f')}, {f(s.get('lon'), '.4f')}")
    cd = s.get("clock_diff")
    print("  clock: " + ("?" if cd is None else f"{cd:+.1f} s from the PC") +
          (f" ({s['clock_tz']})" if s.get("clock_tz") else ""))
    for w in s.get("warnings") or []:
        print(f"  ⚠ {w}")


def _mount_state(raw):
    return (_result(raw.get_device_state(keys=["mount"])) or {}).get("mount") or {}


def _wait_mount(raw, closed, timeout=ARM_TIMEOUT):
    """Waits until the arm reports open/closed and stops moving. STOP aborts the wait."""
    t_end = time.time() + timeout
    time.sleep(1.0)
    while time.time() < t_end:
        if STOP.is_set():
            raise Stopped("stopped by the operator while the arm was moving")
        try:
            m = _mount_state(raw)
            if bool(m.get("close")) == closed and m.get("move_type") in (None, "none"):
                return m
        except Exception:  # noqa: BLE001
            pass
        time.sleep(1.0)
    raise MountNotReady(f"the arm did not {'close' if closed else 'open'} within {timeout:.0f} s")


def open_arm(raw):
    m = _mount_state(raw)
    if not m.get("close"):
        print("Arm: already open.")
        return m
    print("Arm: opening (scope_move_to_horizon)...")
    r = raw.scope_move_to_horizon()
    if not rpc_ok(r):
        raise MountNotReady(f"open arm → {r}")
    m = _wait_mount(raw, closed=False)
    print("Arm: open.")
    return m


def close_arm(raw):
    m = _mount_state(raw)
    if m.get("close"):
        print("Arm: already closed.")
        return m
    print("Arm: closing (scope_park)...")
    r = raw.scope_park(set_eq_mode=bool(m.get("equ_mode")))   # keeps the current mode, like the app
    if not rpc_ok(r):
        raise MountNotReady(f"close arm → {r}")
    m = _wait_mount(raw, closed=True)
    print("Arm: closed.")
    return m


def sync_time(raw):
    with contextlib.redirect_stdout(io.StringIO()):      # seestarpy prints the time it sends
        r = raw.pi_set_time()
    print("SeeStar clock set from the PC." if rpc_ok(r) else f"  ⚠ pi_set_time → {r}")
    return r


def sync_location(raw, lat, lon):
    r = raw.set_user_location(lat, lon)
    print(f"SeeStar location set to {lat:.5f}, {lon:.5f}." if rpc_ok(r) else f"  ⚠ set_user_location → {r}")
    return r


def set_heater(raw, power):
    power = int(clamp(power, 0, 100))
    r = raw.pi_output_set2(is_dew_on=power > 0, dew_heater_power=power)
    print((f"Dew heater: {power}%." if power else "Dew heater: off.") if rpc_ok(r) else f"  ⚠ heater → {r}")
    return r


def _port_open(ip, port=JSONRPC_PORT, timeout=1.0):
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except OSError:
        return False


def reboot(raw, ip, wait=True, timeout=240.0):
    """Reboots the SeeStar. Existing connections become invalid: reconnect afterwards."""
    print("SeeStar: rebooting...")
    try:
        raw.pi_reboot()
    except Exception as exc:  # noqa: BLE001  (the link may drop before the reply)
        print(f"  (reply lost: {exc})")
    if not wait:
        return None
    t0 = time.time()
    down = False
    while time.time() - t0 < timeout:
        if STOP.is_set():
            return None
        up = _port_open(ip)
        if not up:
            down = True
        elif down and time.time() - t0 > 10:
            print(f"SeeStar: answering again after {time.time() - t0:.0f} s (give it a few more seconds).")
            return time.time() - t0
        time.sleep(2.0)
    print(f"  ⚠ no answer within {timeout:.0f} s" + ("" if down else " (it may not have rebooted)") + ".")
    return None


def shutdown(raw):
    print("SeeStar: shutting down (it will not restart by itself)...")
    try:
        return raw.pi_shutdown(force=True)
    except Exception as exc:  # noqa: BLE001
        print(f"  (reply lost: {exc})")
        return None


def run_mount_action(raw, args, action, power=None):
    """One maintenance action by name (see MOUNT_ACTIONS). Returns the status after it."""
    if action == "status":
        pass
    elif action == "open-arm":
        open_arm(raw)
        ensure_tracking_off(raw, "after opening the arm")
    elif action == "close-arm":
        close_arm(raw)
    elif action == "tracking-off":
        ensure_tracking_off(raw, "on request")
    elif action == "sync-time":
        sync_time(raw)
    elif action == "sync-location":
        sync_location(raw, args.lat, args.lon)
    elif action == "heater":
        p = power if power is not None else args.dew_heater
        if p is None:
            raise ValueError("heater: give the power (--dew-heater 0–100)")
        set_heater(raw, p)
    elif action == "auto-off-disable":
        r = raw.set_setting(auto_power_off=False)
        print("Auto power-off: disabled." if rpc_ok(r) else f"  ⚠ auto_power_off → {r}")
    elif action == "reboot":
        reboot(raw, args.ip)
        return None
    elif action == "shutdown":
        shutdown(raw)
        return None
    else:
        raise ValueError(f"unknown mount action: {action}")
    return read_mount_status(raw, args)


def prepare_mount(raw, args, interactive=True):
    """Status report and setup before tracking. Applies --sync-time, --sync-location and
    --dew-heater, turns sidereal tracking off, and opens a closed arm per --open-arm.
    interactive=False (panel): never asks; a closed arm is only reported."""
    s = read_mount_status(raw, args)
    print_mount_status(s)
    if args.sync_time:
        sync_time(raw)
    if args.sync_location:
        sync_location(raw, args.lat, args.lon)
    if args.dew_heater is not None:
        set_heater(raw, args.dew_heater)
    if s.get("equ_mode"):
        raise MountNotReady("Mount in EQ mode: tracking requires Alt/Az.")
    if s.get("arm_closed") and interactive:
        choice = "yes" if (args.open_arm == "ask" and args.auto) else args.open_arm
        if choice == "ask":
            choice = "yes" if ask("The arm is closed. Open it now? [Y/n] ") in ("", "y", "yes") else "no"
        if choice != "yes":
            raise MountNotReady("The arm is closed. Open it first (--open-arm yes, or --do open-arm).")
        open_arm(raw)
    batt = s.get("battery")
    if (interactive and not args.auto and batt is not None and batt < args.min_battery
            and not s.get("charge_online")):
        if ask(f"Battery {batt:.0f}%. Continue anyway? [y/N] ") != "y":
            raise MountNotReady("Low battery.")
    if s.get("tracking") and not s.get("arm_closed"):
        ensure_tracking_off(raw, "at connection")
    if args.sync_time or args.sync_location or s.get("arm_closed"):
        s = read_mount_status(raw, args)            # refreshed after the changes
    return {"model": s.get("model"), "firmware": s.get("firmware"), "status": s}


def preflight(raw, args=None):
    """Kept for older callers: prepare_mount without questions; fails on a closed arm."""
    if args is None:
        args = parse_args([])
    info = prepare_mount(raw, args, interactive=False)
    if info["status"].get("arm_closed"):
        raise MountNotReady("The arm is closed. Open it first.")
    return info


def rpc_ok(resp):
    return isinstance(resp, dict) and resp.get("code") in (0, None) and "error" not in resp


def ensure_tracking_off(raw, when):
    """Turns sidereal tracking off if a camera mode (or the app) turned it on."""
    try:
        r = raw.get_device_state(keys=["mount"])
        mount = ((r or {}).get("result") or {}).get("mount") or {}
    except Exception as exc:  # noqa: BLE001
        print(f"  ⚠ could not read the mount state {when}: {exc}")
        return
    if mount.get("tracking"):
        print(f"  Sidereal tracking was on {when} — turning it off.")
        raw.scope_set_track_state(False)
        time.sleep(1.0)


def setup_camera(raw, args):
    """Live view + automatic (or manual) exposure and gain. Returns a summary dict.
    Failures are reported and do not stop the tracking."""
    info = {"mode": args.camera_mode, "rtsp": f"rtsp://{args.ip}:{RTSP_PORT}/stream", "ok": True}
    if args.camera_mode.lower() == "none":
        info["ok"] = None
        print("Camera: left as it is (--camera-mode none).")
        print(f"  ▶ Live video (RTSP, while the camera is in a view mode): {info['rtsp']}")
        return info
    manual = args.exposure_ms is not None or args.gain is not None
    settings = {
        "manual_exp": manual,
        "isp_exp_ms": float(args.exposure_ms) if args.exposure_ms is not None else AUTO_EXP_MS,
        "isp_gain": float(args.gain) if args.gain is not None else AUTO_GAIN,
        "ae_bri_percent": float(args.ae_brightness),
    }
    print(f"\nCamera: live view '{args.camera_mode}', "
          + ("manual exposure/gain" if manual else f"automatic exposure and gain "
             f"(brightness {args.ae_brightness:g}%)") + "...")
    for key, value in settings.items():          # one key per call: a rejected key does not block the others
        try:
            r = raw.set_setting(**{key: value})
            if not rpc_ok(r):
                info["ok"] = False
                print(f"  ⚠ set_setting {key}={value} → {r}")
        except Exception as exc:  # noqa: BLE001
            info["ok"] = False
            print(f"  ⚠ set_setting {key}={value} failed: {exc}")
    if args.rtsp_quality != "keep":
        try:
            prev = ((raw.get_setting() or {}).get("result") or {}).get("preview")
            if isinstance(prev, dict):
                r = raw.set_setting(preview={**prev, "rtsp_quality": args.rtsp_quality})
                if not rpc_ok(r):
                    print(f"  ⚠ RTSP quality not changed: {r}")
            else:
                print("  ⚠ this firmware has no 'preview' setting: RTSP quality not changed.")
        except Exception as exc:  # noqa: BLE001
            print(f"  ⚠ RTSP quality not changed: {exc}")
    try:
        r = raw.iscope_start_view(mode=args.camera_mode)
        if not rpc_ok(r):
            info["ok"] = False
            print(f"  ⚠ iscope_start_view(mode='{args.camera_mode}') → {r}")
    except Exception as exc:  # noqa: BLE001
        info["ok"] = False
        print(f"  ⚠ iscope_start_view(mode='{args.camera_mode}') failed: {exc}")
    time.sleep(2.0)
    try:
        st = (raw.get_setting() or {}).get("result") or {}
        exp = st.get("isp_exp_ms")
        gain = st.get("isp_gain")
        info.update(manual_exp=st.get("manual_exp"), isp_exp_ms=exp, isp_gain=gain,
                    ae_bri_percent=st.get("ae_bri_percent"), preview=st.get("preview"))
        print(f"  Exposure: {'manual ' + format(exp, 'g') + ' ms' if st.get('manual_exp') else 'automatic'} · "
              f"gain: {'automatic' if gain is not None and gain <= AUTO_GAIN + 1 else gain} · "
              f"brightness target {st.get('ae_bri_percent')}%"
              + (f" · RTSP {st['preview'].get('rtsp_quality')} "
                 f"{st['preview'].get('rtsp_width')}×{st['preview'].get('rtsp_height')}"
                 if isinstance(st.get("preview"), dict) else ""))
    except Exception as exc:  # noqa: BLE001
        print(f"  ⚠ could not read the camera settings back: {exc}")
    try:
        v = (((raw.get_view_state() or {}).get("result") or {}).get("View")) or {}
        info["view"] = {k: v.get(k) for k in ("state", "mode", "stage")}
        print(f"  View: mode {v.get('mode')} · stage {v.get('stage')} · state {v.get('state')}")
    except Exception as exc:  # noqa: BLE001
        print(f"  ⚠ could not read the view state: {exc}")
    print(f"  ▶ Live video (RTSP): {info['rtsp']}")
    print(f"    VLC: Media → Open Network Stream → paste the address · or: "
          f"ffplay -rtsp_transport tcp -fflags nobuffer -flags low_delay {info['rtsp']}")
    print("    Do not move the mount from the official app while the script is running.")
    return info


class AzLimits:
    """Azimuth hard stops in the frame reported by the mount (0–360 deg).

    'down': azimuth where the base stopped while turning in the decreasing
    direction; 'up': the same for the increasing direction. If the mechanical
    range exceeds 360 deg, the check is conservative (it may refuse a possible
    path)."""

    def __init__(self, path, use=True):
        self.path = Path(path)
        self.use = use
        self.data = {}
        if self.path.exists():
            try:
                self.data = json.loads(self.path.read_text())
            except Exception:  # noqa: BLE001
                self.data = {}
            # files written by v2d use the Portuguese keys
            for old, new in (("desce", "down"), ("sobe", "up")):
                if old in self.data and new not in self.data:
                    self.data[new] = self.data.pop(old)
            for v in self.data.values():
                if "quando" in v and "when" not in v:
                    v["when"] = v.pop("quando")

    def describe(self):
        if not self.data:
            return "no hard stop recorded"
        return " · ".join(f"{k}: {v['az']:.1f}° ({v.get('when', '?')})" for k, v in self.data.items())

    def record(self, direction, az):
        key = "down" if direction < 0 else "up"
        self.data[key] = {"az": round(az % 360, 3), "when": time.strftime("%Y-%m-%d %H:%M")}
        try:
            self.path.write_text(json.dumps(self.data, indent=2, ensure_ascii=False))
        except Exception as exc:  # noqa: BLE001
            print(f"  ⚠ could not write {self.path}: {exc}")
        print(f"  Hard stop recorded: the base stops at Az {az % 360:.1f}° turning in the "
              f"{'decreasing' if direction < 0 else 'increasing'} direction ({self.path}).")

    def crosses(self, a, d, margin=0.3):
        """Does a move from a by d degrees (signed) hit a known stop?
        Returns the stop azimuth or None."""
        if not self.use or abs(d) < 1e-9:
            return None
        key = "down" if d < 0 else "up"
        if key not in self.data:
            return None
        L = self.data[key]["az"]
        dist = ((a - L) if d < 0 else (L - a)) % 360.0     # distance left to the stop
        if dist > 360 - margin:                            # already against it
            dist = 0.0
        return L if dist <= abs(d) + margin else None


def plan_az_path(a, target, limits):
    """Chooses the azimuth path from a to target. Returns (delta, notice) or
    (None, reason) if both paths cross known stops."""
    d = wrap180(target - a)
    L = limits.crosses(a, d)
    if L is None:
        return d, ""
    d2 = d - 360.0 * (1 if d > 0 else -1)
    L2 = limits.crosses(a, d2)
    if L2 is not None:
        return None, (f"Az {target % 360:.1f}° is unreachable: the short path ({d:+.0f}°) crosses the stop "
                      f"at {L:.1f}° and the long one ({d2:+.0f}°) the stop at {L2:.1f}°.")
    return d2, (f"The short path ({d:+.1f}°) crosses the stop at {L:.1f}°: going the other way ({d2:+.1f}°).")


def _move_axis(mount, reader, axis, delta, args, limits, tol, allow_other_way=True):
    """Moves one axis by `delta` degrees (signed, path chosen by the caller), in
    segments, following the real progress. Detects hard stops."""
    vmax = min(args.vmax, args.vmax_goto)
    vdeg = vmax / args.scale
    key = "az" if axis == "az" else "alt"
    reader.wait_new()
    reader.wait_new()
    last = reader.latest()[key]
    done = 0.0
    tried_other = False
    for _ in range(60):
        rem = delta - done
        if abs(rem) < tol:
            return True
        dur = min(10, max(1, math.ceil(abs(rem) / vdeg)))
        speed = max(1, min(vmax, round(abs(rem) * args.scale / dur)))
        angle = (0 if rem > 0 else 180) if axis == "az" else (90 if rem > 0 else 270)
        expected = speed / args.scale * dur
        mount.move(angle, speed, dur)
        try:
            interruptible_sleep(dur + 0.9)
        except Stopped:
            mount.stop()
            raise
        reader.wait_new()
        reader.wait_new()
        r = reader.latest()
        now = r[key]
        step = wrap180(now - last) if axis == "az" else now - last
        last = now
        done += step
        print(f"    Alt {r['alt']:8.3f}°  Az {r['az']:8.3f}°  · {axis.upper()} remaining {delta - done:+8.3f}°")
        if expected > 0.5 and abs(step) < 0.1 * expected:
            if axis != "az":
                print(f"  ⚠ the altitude did not move (expected {expected:.1f}°): altitude limit?")
                return False
            direction = 1 if rem > 0 else -1
            limits.record(direction, now)
            rem = delta - done
            other = rem - 360.0 * (1 if rem > 0 else -1)
            if tried_other or not allow_other_way:
                print("  ⚠ azimuth blocked the other way too.")
                return False
            t_est = abs(other) / vdeg
            print(f"  Azimuth blocked. The other way is {other:+.1f}° (~{t_est:.0f} s).")
            if not args.auto and ask("  Go the other way? [Y/n] ") not in ("", "y"):
                return False
            delta = done + other
            tried_other = True
    return False


def goto(mount, reader, alt_t, az_t, args, limits, tol=0.05):
    """Pre-positioning: altitude, then azimuth (avoiding stops), then a fine step."""
    r = reader.latest()
    print("  Altitude...")
    if not _move_axis(mount, reader, "alt", alt_t - r["alt"], args, limits, tol=0.2):
        raise RuntimeError("Pre-positioning failed in altitude.")
    r = reader.latest()
    d, why = plan_az_path(r["az"], az_t, limits)
    if d is None:
        raise RuntimeError(why)
    if why:
        print("  " + why)
    print("  Azimuth...")
    if not _move_axis(mount, reader, "az", d, args, limits, tol=0.2):
        raise RuntimeError("Pre-positioning failed in azimuth (hard stop?).")
    # Combined fine step, with small moves.
    for _ in range(10):
        reader.wait_new()
        reader.wait_new()
        r = reader.latest()
        ea, ez = alt_t - r["alt"], wrap180(az_t - r["az"])
        dist = math.hypot(ea, ez)
        print(f"    Alt {r['alt']:8.3f}°  Az {r['az']:8.3f}°  · distance {dist:.3f}°")
        if dist < tol:
            return r
        speed = max(1, min(120, round(dist * args.scale)))
        mount.move(round(math.degrees(math.atan2(ea, ez))) % 360, speed, 1)
        try:
            interruptible_sleep(1.9)
        except Stopped:
            mount.stop()
            raise
    raise RuntimeError("Pre-positioning did not converge in the fine step.")


# ======================================================================
# Tracking
# ======================================================================

def track(mount, reader, target, args, t0, limits=None, tau_start=0.0, status=None):
    T, L = args.period, args.lead
    last_status = 0.0
    t_end = t0 + target.duration
    commands = []
    aborted = None
    i_alt = i_az = 0.0
    i_lim = (args.vfb_max / 2 / args.ki) if args.ki > 0 else 0.0
    last_integrated = None
    prev = None                 # (vff_alt, vff_az, v_alt, v_az) of the previous command
    next_cmd = t0 + tau_start - L

    try:
        while next_cmd <= t_end - L + 1e-9:
            if STOP.is_set():
                aborted = "stopped by the operator"
                break
            while time.time() < next_cmd and not STOP.is_set():
                if (status is not None and not mount.show
                        and time.time() - last_status >= 1.0):   # no command lines: status in place
                    last_status = time.time()
                    status(time.time() - t0, reader.latest(), newline=False)
                time.sleep(0.002)
            if STOP.is_set():
                aborted = "stopped by the operator"
                break
            tc = time.time()
            r = reader.latest()

            # Safety, with the most recent reading.
            if r is not None and "tau" in r:
                if not args.alt_lim_min - 1 <= r["alt"] <= args.alt_lim_max + 1:
                    aborted = f"altitude {r['alt']:.2f}° outside the limits"
                    break
                if r["tau"] > 10 and r["e_sky"] > args.abort_error:
                    aborted = f"error {r['e_sky']:.2f}° above {args.abort_error}°"
                    break

            # Hard stop: azimuth stalled for stop_time s with significant
            # azimuth commands in force during all that time.
            if commands and r is not None and r.get("tau", -1) > 1.0:
                recent_cmd = [c for c in commands if tc - c["t_call"] <= args.stop_time + args.lead]
                span_ok = commands[0]["t_call"] <= tc - args.stop_time - args.lead
                if span_ok and recent_cmd and all(abs(c["v_az"]) * args.scale_az >= 30 for c in recent_cmd):
                    rr = reader.recent(args.stop_time)
                    if len(rr) >= 4 and rr[-1]["t"] - rr[0]["t"] >= 0.8 * args.stop_time:
                        moved = abs(wrap180(rr[-1]["az"] - rr[0]["az"]))
                        if moved < 0.03:
                            direction = 1 if recent_cmd[-1]["v_az"] > 0 else -1
                            if limits is not None:
                                limits.record(direction, rr[-1]["az"])
                            aborted = (f"azimuth hard stop at {rr[-1]['az'] % 360:.1f}° (base stalled for "
                                       f"{args.stop_time:.1f} s with a command in force)")
                            break

            tau_applied = tc - t0 + L + T / 2
            off = target.offsets.get()
            vff_alt, vff_az = target.rate(tau_applied, off)
            fresh = (r is not None and "tau" in r and r["tau"] >= -1.0
                     and tc - r["t"] <= args.max_age)
            vfb_alt = vfb_az = 0.0
            if fresh:
                if args.ki > 0 and r["tau"] >= 0 and r["t"] != last_integrated:
                    dt_i = min(T, r["t"] - last_integrated) if last_integrated else T
                    # Conditional integration: a large error (stall, hiccup) is
                    # handled by the P term; integrating it would leave a
                    # residual push for several seconds after the recovery.
                    if abs(r["e_alt"]) <= args.integration_error:
                        i_alt = clamp(i_alt + r["e_alt"] * dt_i, -i_lim, i_lim)
                    if abs(r["e_az"] * math.cos(math.radians(r["alt"]))) <= args.integration_error:
                        i_az = clamp(i_az + r["e_az"] * dt_i, -i_lim, i_lim)
                    last_integrated = r["t"]
                vfb_alt = clamp(args.kp * r["e_alt"] + args.ki * i_alt, -args.vfb_max, args.vfb_max)
                vfb_az = clamp(args.kp * r["e_az"] + args.ki * i_az, -args.vfb_max, args.vfb_max)
            v_alt, v_az = vff_alt + vfb_alt, vff_az + vfb_az

            # Rate limit: the prediction changes freely; the correction by at
            # most dv_max per command. Prevents the oscillating regime of v1.
            limited = False
            # Large error (after a hiccup or a stall): faster recovery.
            dv_alt = dv_az = args.dv_max
            if fresh:
                if abs(r["e_alt"]) > args.recovery_error:
                    dv_alt = args.dv_max_recovery
                if abs(r["e_az"] * math.cos(math.radians(r["alt"]))) > args.recovery_error:
                    dv_az = args.dv_max_recovery
            if prev is not None:
                p_ff_alt, p_ff_az, p_alt, p_az = prev
                lo_alt = p_alt + (vff_alt - p_ff_alt) - dv_alt
                hi_alt = p_alt + (vff_alt - p_ff_alt) + dv_alt
                lo_az = p_az + (vff_az - p_ff_az) - dv_az
                hi_az = p_az + (vff_az - p_ff_az) + dv_az
                nv_alt, nv_az = clamp(v_alt, lo_alt, hi_alt), clamp(v_az, lo_az, hi_az)
                limited = (nv_alt != v_alt) or (nv_az != v_az)
                v_alt, v_az = nv_alt, nv_az
            prev = (vff_alt, vff_az, v_alt, v_az)

            st_alt, st_az = v_alt * args.scale_alt, v_az * args.scale_az
            steps = math.hypot(st_alt, st_az)
            speed = int(round(steps))
            saturated = speed > args.vmax
            speed = min(speed, args.vmax)
            angle = round(math.degrees(math.atan2(st_alt, st_az))) % 360 if speed > 0 else 0
            t_call, t_ret, code, err = mount.move(angle, speed, args.dur if speed > 0 else 1)
            commands.append({
                "t_call": t_call, "t_ret": t_ret, "tau": t_call - t0, "tau_applied": tau_applied,
                "vff_alt": vff_alt, "vff_az": vff_az, "vfb_alt": vfb_alt, "vfb_az": vfb_az,
                "v_alt": v_alt, "v_az": v_az, "i_alt": i_alt, "i_az": i_az,
                "n_session": mount.n,
                "fresh_reading": fresh, "reading_age": (tc - r["t"]) if r else None,
                "limited": limited, "recovery": max(dv_alt, dv_az) > args.dv_max,
                "steps_exact": steps, "speed": speed, "angle": angle,
                "saturated": saturated, "code": code, "error": err,
                "off_alt": off[0], "off_az": off[1], "off_t": off[2],
                "tau_calc": tau_applied + off[2],
                "calc_time": fmt_calc(target.calc_time(tau_applied, off)),
            })
            if err:
                say(f"  ⚠ τ={t_call - t0:.1f} s: command failed ({err})")
            if status is not None and mount.show and time.time() - last_status >= 0.9:
                last_status = time.time()
                status(time.time() - t0, reader.latest(), newline=True)

            next_cmd += T
            now = time.time()
            while next_cmd <= now:
                next_cmd += T
            if next_cmd < tc + T / 2:
                next_cmd = tc + T
    except KeyboardInterrupt:
        aborted = "interrupted by the user (Ctrl+C)"
    finally:
        mount.stop()
    time.sleep(2.0)             # records the stop
    return commands, aborted


# ======================================================================
# Analysis
# ======================================================================

def find_stalls(readings, commands, target, args, t0, frac=0.3, min_dur=0.4, win=0.4):
    """Segments >= min_dur where the mount moved at < frac of the reference speed
    (the target's sky speed), measured over windows of win s."""
    rows = [r for r in readings if r.get("alt") is not None and "tau" in r and r.get("reliable")]
    if len(rows) < 10 or not commands:
        return []
    t = np.array([r["t"] for r in rows])
    az = np.degrees(np.unwrap(np.radians([r["az"] for r in rows])))
    alt = np.array([r["alt"] for r in rows])
    tc = np.array([c["t_call"] for c in commands])
    stalls, cur = [], None
    step = 0.05
    for x in np.arange(t[0] + win, t[-1] - win, step):
        if x < t0 + 0.5 or x > t0 + target.duration - 0.5:   # ignore start and end
            continue
        i = np.searchsorted(tc + args.lead, x) - 1
        if i < 0:
            continue
        da = (np.interp(x + win / 2, t, alt) - np.interp(x - win / 2, t, alt)) / win
        dz = (np.interp(x + win / 2, t, az) - np.interp(x - win / 2, t, az)) / win
        vm = math.hypot(da, dz * math.cos(math.radians(float(np.interp(x, t, alt)))))
        # Reference: the target speed on the sky. (The commanded speed is above
        # it on purpose during recovery; using it creates false hiccups.)
        va_t, vz_t = (target.rate(x - t0, target.offsets.at(x)) if hasattr(target, "offsets")
                      else target.rate(x - t0))
        ref = math.hypot(va_t, vz_t * math.cos(math.radians(float(np.interp(x, t, alt)))))
        stalled = ref > 0.05 and vm < frac * ref
        if stalled and cur is None:
            cur = [x, x]
        elif stalled:
            cur[1] = x
        elif cur is not None:
            stalls.append(cur)
            cur = None
    if cur is not None:
        stalls.append(cur)
    merged = []
    for a, b in stalls:                      # merge drops separated by < 0.3 s
        if merged and a - merged[-1][1] < 0.3:
            merged[-1][1] = b
        else:
            merged.append([a, b])
    stalls = merged

    out = []
    rt = np.array([r["t_send"] for r in readings])
    for a, b in stalls:
        if b - a + win < min_dur - 1e-9:
            continue
        before = tc[tc <= a]
        gap_cmd = a - before[-1] if len(before) else None
        prev_gap = (before[-1] - before[-2]) if len(before) >= 2 else None
        rd = rt[(rt > a - 1.0) & (rt < b)]
        gap_rd = float(np.max(np.diff(rd))) if len(rd) > 1 else None
        i = len(before) - 1
        cause = []
        if gap_cmd is not None and gap_cmd > args.dur:
            cause.append(f"last command {gap_cmd:.1f} s earlier (> dur {args.dur} s): expired")
        if prev_gap is not None and prev_gap > 1.5 * args.period:
            cause.append(f"gap between commands of {prev_gap:.2f} s")
        if i >= 0 and commands[i]["speed"] == 0:
            cause.append("command with speed 0")
        if i >= 0 and (commands[i]["t_ret"] - commands[i]["t_call"]) > 0.5:
            cause.append(f"command call took {commands[i]['t_ret'] - commands[i]['t_call']:.2f} s")
        if gap_rd is not None and gap_rd > 0.8:
            cause.append(f"reading pause of {gap_rd:.1f} s")
        out.append({"start_tau": a - t0, "duration_s": b - a + win, "t_abs": a,
                    "cause": "; ".join(cause) or "command in force and no communication failure"})
    return out


def off_axis_table(readings, commands, args):
    """Loss on the main axis as the command angle moves away from 0/90/180/270 deg."""
    rows = [r for r in readings if r.get("alt") is not None and r.get("reliable")]
    if len(rows) < 5 or len(commands) < 5:
        return []
    t = np.array([r["t"] for r in rows])
    arr = {"az": np.degrees(np.unwrap(np.radians([r["az"] for r in rows]))),
           "alt": np.array([r["alt"] for r in rows])}
    acc = {}
    edges = [(0, 1), (1, 3), (3, 6), (6, 10), (10, 20), (20, 35), (35, 46)]
    for i, c in enumerate(commands[:-1]):
        if c["speed"] == 0:
            continue
        t1, t2 = c["t_call"] + args.lead, commands[i + 1]["t_call"] + args.lead
        if t1 < t[0] or t2 > t[-1] or t2 - t1 > args.dur:
            continue
        a = math.radians(c["angle"])
        st = {"az": c["speed"] * math.cos(a), "alt": c["speed"] * math.sin(a)}
        main = "az" if abs(st["az"]) >= abs(st["alt"]) else "alt"
        minor = abs(st["alt" if main == "az" else "az"])
        off = min(abs(((c["angle"] - k) + 180) % 360 - 180) for k in (0, 90, 180, 270))
        if abs(st[main]) < 20:
            continue
        for lo, hi in edges:
            if lo <= off < hi:
                d = float(np.interp(t2, t, arr[main]) - np.interp(t1, t, arr[main]))
                s = acc.setdefault((lo, hi), [0.0, 0.0, 0, []])
                s[0] += abs(st[main]) / args.scale * (t2 - t1)
                s[1] += d * (1 if st[main] > 0 else -1)
                s[2] += 1
                s[3].append(minor)
                break
    return [{"band": f"{lo}–{hi}", "n": v[2], "ratio": v[1] / v[0], "minor_median": float(np.median(v[3]))}
            for (lo, hi), v in sorted(acc.items()) if v[2] >= 5 and v[0] > 0]


def measured_scales(readings, commands, args):
    rows = [r for r in readings if r.get("alt") is not None and r.get("reliable")]
    if len(rows) < 5 or not commands:
        return {}
    t = np.array([r["t"] for r in rows])
    alt = np.array([r["alt"] for r in rows])
    az = np.degrees(np.unwrap(np.radians([r["az"] for r in rows])))
    acc = {}
    for i, c in enumerate(commands[:-1]):
        if c["speed"] == 0:
            continue
        t1 = c["t_call"] + args.lead
        t2 = commands[i + 1]["t_call"] + args.lead
        if t1 < t[0] or t2 > t[-1] or t2 - t1 > args.dur:
            continue
        a = math.radians(c["angle"])
        for ax, st, arr in (("az", c["speed"] * math.cos(a), az), ("alt", c["speed"] * math.sin(a), alt)):
            if abs(st) < 20:
                continue
            d = float(np.interp(t2, t, arr) - np.interp(t1, t, arr))
            s = acc.setdefault(f"{ax}{'+' if st > 0 else '-'}", [0.0, 0.0])
            s[0] += st * (t2 - t1)
            s[1] += d
    return {k: v[0] / v[1] for k, v in acc.items() if abs(v[1]) > 0.5}


def correlate_events(events, hiccups, t0, duration, before=2.0, after=1.0):
    """For each event type: how many hiccups have that event from `before` s
    before to `after` s after their start, against the number expected by chance."""
    evs = [e for e in events if t0 <= e["t"] <= t0 + duration]
    if not evs:
        return [], {}
    counts = collections.Counter(e["event"] for e in evs)
    out = []
    for name, n in counts.items():
        times = np.array([e["t"] for e in evs if e["event"] == name])
        hits = sum(1 for h in hiccups
                   if np.any((times >= h["t_abs"] - before) & (times <= h["t_abs"] + after)))
        rate = n / duration
        expected = len(hiccups) * (1 - math.exp(-rate * (before + after)))
        intervals = np.diff(np.sort(times))
        out.append({"event": name, "n": n, "median_interval_s": float(np.median(intervals)) if len(intervals) else None,
                    "hiccups_with_event": hits, "expected_by_chance": expected})
    out.sort(key=lambda x: (x["hiccups_with_event"] - x["expected_by_chance"]), reverse=True)
    return out, dict(counts)


def analyze(readings, commands, target, args, t0, events=None):
    m, L = {}, []
    tr = [r for r in readings if r.get("alt") is not None and "tau" in r and r.get("reliable")
          and 0 <= r["tau"] <= target.duration]
    m["readings_dropped_rtt"] = sum(1 for r in readings if r.get("alt") is not None
                                    and not r.get("reliable"))
    if len(tr) < 5:
        return {"error": "too few readings"}, ["Too few readings during tracking."]

    def stats(rows, label):
        e = np.array([r["e_sky"] for r in rows])
        m.update({
            f"{label}_n": len(rows),
            f"{label}_rms": float(np.sqrt(np.mean(e ** 2))),
            f"{label}_p95": float(np.percentile(e, 95)),
            f"{label}_max": float(e.max()),
            f"{label}_bias_alt": float(np.mean([r["e_alt"] for r in rows])),
            f"{label}_bias_az_sky": float(np.mean([r["e_az"] * math.cos(math.radians(r["alt"])) for r in rows])),
            f"{label}_frac_half_height": float(np.mean(e < FOV_HALF_SHORT)),
            f"{label}_frac_half_width": float(np.mean(e < FOV_HALF_LONG)),
        })

    stats(tr, "total")
    if any("e_sky_ephem" in r for r in tr):
        ee = np.array([r["e_sky_ephem"] for r in tr if "e_sky_ephem" in r])
        m["ephemeris_rms"] = float(np.sqrt(np.mean(ee ** 2)))
        m["ephemeris_p95"] = float(np.percentile(ee, 95))
    steady = [r for r in tr if r["tau"] >= 10]
    if len(steady) >= 5:
        stats(steady, "steady")

    rs = np.array([r["t_send"] for r in readings])
    rtt = np.array([r["t_recv"] - r["t_send"] for r in readings if r.get("alt") is not None])
    m["readings_with_error"] = sum(1 for r in readings if r.get("alt") is None)
    m["rtt_median_ms"] = float(np.median(rtt) * 1000)
    m["rtt_max_ms"] = float(rtt.max() * 1000)
    m["longest_reading_pause_s"] = float(np.diff(rs).max()) if len(rs) > 1 else None
    m["reading_rate_hz"] = (len(tr) - 1) / (tr[-1]["tau"] - tr[0]["tau"])
    if commands:
        tc = np.array([c["t_call"] for c in commands])
        calls = np.array([c["t_ret"] - c["t_call"] for c in commands])
        m["commands"] = len(commands)
        m["max_command_interval_s"] = float(np.diff(tc).max()) if len(tc) > 1 else None
        m["call_median_ms"] = float(np.median(calls) * 1000)
        m["call_max_ms"] = float(calls.max() * 1000)
        m["without_fresh_reading"] = sum(1 for c in commands if not c["fresh_reading"] and c["tau"] >= 0)
        m["limited"] = sum(1 for c in commands if c["limited"])
        m["saturated"] = sum(1 for c in commands if c["saturated"])
        m["command_failures"] = sum(1 for c in commands if c["error"] or c["code"] not in (0, None))
        m["speed_max"] = max(c["speed"] for c in commands)

    stalls = find_stalls(readings, commands, target, args, t0)
    hic_all = find_stalls(readings, commands, target, args, t0,
                          frac=args.hiccup_frac, min_dur=args.hiccup_min, win=0.3)
    # Hiccup = a short drop that is not one of the stalls.
    hiccups = [h for h in hic_all
               if not any(s["t_abs"] - 0.5 <= h["t_abs"] <= s["t_abs"] + s["duration_s"] for s in stalls)]
    m["stalls"] = stalls
    m["hiccups"] = hiccups
    m["recovery_commands"] = sum(1 for c in commands if c.get("recovery"))
    corr, counts = correlate_events(events or [], stalls + hiccups, t0, target.duration)
    m["events_by_type"] = counts
    m["event_correlation"] = corr
    m["measured_scale"] = measured_scales(readings, commands, args)

    L.append(f"Readings: {m['total_n']} during tracking ({m['reading_rate_hz']:.1f} Hz) · "
             f"median RTT {m['rtt_median_ms']:.0f} ms, max {m['rtt_max_ms']:.0f} ms · "
             f"longest pause {m['longest_reading_pause_s']:.2f} s · with error {m['readings_with_error']} · "
             f"dropped for high RTT {m['readings_dropped_rtt']}")
    L.append(f"Commands: {m.get('commands')} · longest interval {m.get('max_command_interval_s', 0):.2f} s "
             f"(dur {args.dur} s) · median call {m.get('call_median_ms', 0):.0f} ms, "
             f"max {m.get('call_max_ms', 0):.0f} ms · failures {m.get('command_failures')}")
    L.append(f"  feedforward only (no recent reading): {m.get('without_fresh_reading')} · correction "
             f"limited by --dv-max: {m.get('limited')} · saturated: {m.get('saturated')} · "
             f"max speed {m.get('speed_max')}")
    for label, title in (("total", "Whole pass"), ("steady", "Steady state (τ ≥ 10 s)")):
        if f"{label}_rms" not in m:
            continue
        L.append(f"\n{title}:")
        L.append(f"  sky error: rms {m[f'{label}_rms']:.3f}° · p95 {m[f'{label}_p95']:.3f}° · "
                 f"max {m[f'{label}_max']:.3f}°")
        L.append(f"  bias: Alt {m[f'{label}_bias_alt'] * 60:+.1f}′ · Az×cos(alt) "
                 f"{m[f'{label}_bias_az_sky'] * 60:+.1f}′")
        L.append(f"  within {FOV_HALF_SHORT}°: {m[f'{label}_frac_half_height'] * 100:.0f}% · "
                 f"within {FOV_HALF_LONG}°: {m[f'{label}_frac_half_width'] * 100:.0f}%")

    adj = target.offsets.adjustments() if hasattr(target, "offsets") else []
    m["adjustments"] = adj
    if adj:
        oa, oz, ot = target.offsets.get()
        L.append(f"\nOperator adjustments: {len(adj)} · final offsets Alt {oa:+.2f}° Az {oz:+.2f}° "
                 f"Δt {ot:+.1f} s")
        L.append(f"  error against the pure ephemeris (no offsets): rms {m.get('ephemeris_rms', 0):.3f}° · "
                 f"p95 {m.get('ephemeris_p95', 0):.3f}°  (the statistics above use the target with offsets)")
        for a in adj[:20]:
            L.append(f"  τ {a['t'] - t0:7.1f} s · {a['key']:<24} → Alt {a['off_alt']:+.2f}° "
                     f"Az {a['off_az']:+.2f}° Δt {a['off_t']:+.1f} s")
        if len(adj) > 20:
            L.append(f"  … {len(adj) - 20} more (see adjustments.csv)")
    else:
        L.append("\nOperator adjustments: none (offsets at 0).")

    L.append(f"\nStalls (mount < 30% of the target speed for ≥ 0.4 s): {len(stalls)}")
    for s in stalls[:25]:
        L.append(f"  τ {s['start_tau']:7.1f} s · {s['duration_s']:.1f} s · {s['cause']}")
    if len(stalls) > 25:
        L.append(f"  … {len(stalls) - 25} more (see metrics.json)")

    L.append(f"\nHiccups (mount < {args.hiccup_frac:.0%} of the target speed for ≥ {args.hiccup_min} s, "
             f"outside stalls): {len(hiccups)}")
    for h in hiccups[:25]:
        L.append(f"  τ {h['start_tau']:7.1f} s · {h['duration_s']:.2f} s · {h['cause']}")
    ht = [h["start_tau"] for h in hiccups]
    if len(ht) >= 2:
        iv = np.diff(ht)
        L.append("  intervals between hiccups: " + ", ".join(f"{x:.1f}" for x in iv[:20])
                 + f" s (median {np.median(iv):.1f} s)")
    L.append(f"Commands in recovery mode (error > {args.recovery_error}°): {m['recovery_commands']}")

    if counts:
        L.append("\nSpontaneous firmware events during tracking: "
                 + ", ".join(f"{k} ×{v}" for k, v in sorted(counts.items(), key=lambda x: -x[1])))
        if stalls or hiccups:
            L.append("  Coincidence with stalls/hiccups (event from 2 s before to 1 s after the start):")
            for c in corr[:8]:
                flag = "  ← suspect" if (c["hiccups_with_event"] >= 2 and
                                         c["hiccups_with_event"] >= 2 * c["expected_by_chance"] + 1) else ""
                iv = f", every ~{c['median_interval_s']:.1f} s" if c["median_interval_s"] else ""
                L.append(f"    {c['event']}: {c['hiccups_with_event']} of {len(stalls) + len(hiccups)} "
                         f"(by chance ≈ {c['expected_by_chance']:.1f}) · {c['n']} events{iv}{flag}")
    elif events is not None:
        L.append("\nNo spontaneous firmware event received during tracking.")

    oa = off_axis_table(readings, commands, args)
    m["loss_by_angle"] = oa
    if oa:
        L.append("\nExecuted ÷ commanded on the main axis, by command angle away from a pure axis:")
        for row in oa:
            L.append(f"  {row['band']:>7}°  n={row['n']:3d}  {row['ratio']:.3f}  "
                     f"(median minor component {row['minor_median']:.0f} steps/s)")

    sc = m["measured_scale"]
    if sc:
        L.append("\nExecuted ÷ commanded, in steps/° (per axis and direction): "
                 + " · ".join(f"{k} {v:.1f}" for k, v in sorted(sc.items())))
        L.append("  ~240 = the mount executes what was commanded; far above = loss of motion.")
    L.append(f"\nReading timestamp: fraction {args.read_stamp} of the round trip (verifiable only on the sky).")
    return m, L


def plot(outdir, readings, commands, target, stalls, title, t0, hiccups=(), events=()):
    """tracking.png. Returns (True, "") or (False, reason); never raises."""
    try:
        import matplotlib
        matplotlib.use("Agg")                 # no window: also works from the panel's worker thread
        import matplotlib.pyplot as plt
    except ImportError:
        return False, "matplotlib is not installed in this Python (pip install matplotlib)"
    except Exception as exc:  # noqa: BLE001
        return False, f"matplotlib could not start: {exc}"
    try:
        _plot(plt, outdir, readings, commands, target, stalls, title, t0, hiccups, events)
    except Exception as exc:  # noqa: BLE001
        plt.close("all")
        return False, f"plot failed: {type(exc).__name__}: {exc}"
    png = outdir / "tracking.png"
    if not png.is_file() or png.stat().st_size == 0:
        return False, f"plot not written to {png}"
    return True, ""


def _plot(plt, outdir, readings, commands, target, stalls, title, t0, hiccups, events):
    rows = [r for r in readings if r.get("alt") is not None and "tau" in r and r.get("reliable")]
    if not rows:
        raise ValueError("no reliable readings during the segment")
    tau = [r["tau"] for r in rows]
    fig, ax = plt.subplots(5, 1, figsize=(10, 13), sharex=True,
                           gridspec_kw={"height_ratios": [3, 3, 3, 2, 1.6]})
    ax[0].plot(target.p["tau"], target.p["alt"], "-", color="0.6", lw=2, label="target")
    if any(r.get("off_alt") or r.get("off_t") for r in rows):
        ax[0].plot(tau, [r["alt_target"] for r in rows], "-", color="tab:green", lw=1,
                   label="target with offsets")
    ax[0].plot(tau, [r["alt"] for r in rows], ".", ms=2.5, label="mount")
    ax[0].set_ylabel("Alt (°)")
    ax[0].legend()
    az_t = target.p["az"] + target.off
    az_r = np.degrees(np.unwrap(np.radians([r["az"] for r in rows])))
    if len(az_r):
        az_r = az_r + 360 * round((float(np.interp(tau[0], target.p["tau"], az_t)) - az_r[0]) / 360)
    ax[1].plot(target.p["tau"], az_t, "-", color="0.6", lw=2)
    ax[1].plot(tau, az_r, ".", ms=2.5)
    ax[1].set_ylabel("mount Az (°)")
    ax[2].plot(tau, [r["e_alt"] * 60 for r in rows], ".", ms=2.5, label="Alt")
    ax[2].plot(tau, [r["e_az"] * math.cos(math.radians(r["alt"])) * 60 for r in rows], ".", ms=2.5,
               label="Az×cos(alt)")
    ax[2].plot(tau, [r["e_sky"] * 60 for r in rows], "-", lw=0.7, color="k", label="total")
    for y in (FOV_HALF_SHORT * 60, -FOV_HALF_SHORT * 60):
        ax[2].axhline(y, color="tab:red", ls="--", lw=0.8)
    ax[2].set_ylabel("error (′)")
    ax[2].legend()
    ax[3].plot([c["tau"] for c in commands], [c["speed"] for c in commands], ".-", ms=2.5, lw=0.8)
    ax[3].set_ylabel("speed (steps/s)")
    evs = [e for e in events if t0 - 2 <= e["t"] <= t0 + target.duration + 2]
    names = [n for n, _ in collections.Counter(e["event"] for e in evs).most_common(8)]
    for k, n in enumerate(names):
        tt = [e["t"] - t0 for e in evs if e["event"] == n]
        ax[4].plot(tt, [k] * len(tt), "|", ms=10)
    ax[4].set_yticks(range(len(names)))
    ax[4].set_yticklabels(names, fontsize=8)
    ax[4].set_ylim(-0.7, max(len(names), 1) - 0.3)
    ax[4].set_xlabel("τ (s) — orange: stalls · yellow: hiccups · bottom: firmware events")
    for s, color in [(s, "tab:orange") for s in stalls] + [(h, "gold") for h in hiccups]:
        for a in ax:
            a.axvspan(s["start_tau"], s["start_tau"] + s["duration_s"], color=color,
                      alpha=0.35, lw=0)
    for a in ax:
        a.grid(alpha=0.3)
    ax[0].set_title(title)
    fig.tight_layout()
    fig.savefig(outdir / "tracking.png", dpi=110)
    plt.close(fig)


def write_csv(path, rows, cols):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow(r)


# ======================================================================
# Main
# ======================================================================

def fmt_hms(sec):
    sec = max(0, int(round(sec)))
    h, rem = divmod(sec, 3600)
    m, s_ = divmod(rem, 60)
    return f"{h:d}:{m:02d}:{s_:02d}" if h else f"{m:02d}:{s_:02d}"


def sat_altaz_now(sat, observer, ts):
    alt, az, dist = (sat - observer).at(ts.now()).altaz()
    return alt.degrees, az.degrees, dist.km


def choose_mode(args):
    if args.real_time or args.mode == "real":
        return "real"
    if args.mode == "simulation":
        return "simulation"
    print("\nMode:")
    print("  [1] Real time — moves to the real start of the pass, counts down and tracks at the")
    print("      true time (the mount must be referenced to the sky)")
    print("  [2] Simulation — same trajectory, starting 3 s after pre-positioning")
    while True:
        a = ask("Choose [1/2, Enter = 2, q = quit]: ")
        if a in ("", "2", "s", "sim", "simulation"):
            return "simulation"
        if a in ("1", "r", "real"):
            return "real"
        if a == "q":
            return None


def countdown(t_start, sat, observer, ts, reader, start_alt, start_az, offsets=None):
    """Countdown to t_start, with the current position of the satellite and of the mount."""
    print(f"\nTracking starts at {time.strftime('%H:%M:%S', time.localtime(t_start))} "
          f"(start point: Alt {start_alt:.2f}°, Az {start_az % 360:.2f}°). Ctrl+C cancels.")
    last = 0.0
    while True:
        if STOP.is_set():
            raise Stopped("stopped by the operator")
        rem = t_start - time.time()
        if rem <= 0:
            break
        if time.time() - last >= 1.0:
            last = time.time()
            s_alt, s_az, dist = sat_altaz_now(sat, observer, ts)
            r = reader.latest()
            mnt = f"mount Alt {r['alt']:+6.2f}° Az {r['az'] % 360:6.2f}°" if r else "mount —"
            state = "below the horizon" if s_alt < 0 else "above the horizon"
            offs = f" · {offsets.describe()}" if offsets is not None else ""
            say(f"\r  ⏳ {fmt_hms(rem):>8} · satellite Alt {s_alt:+6.2f}° Az {s_az:6.2f}° "
                f"({dist:6.0f} km, {state}) · {mnt}{offs}   ", end="")
        time.sleep(min(0.2, max(0.005, rem - 0.02)))
    print()


def real_time_entry(args, target, reader, t_rise, auto=False):
    """Real time: when to start. Returns (tau_start, message, wait_s). tau_start > 0
    means joining a pass in progress. Raises RuntimeError when it is too late."""
    now = time.time()
    if now >= t_rise + target.duration - 10:
        raise RuntimeError("This segment of the pass has already ended (or less than 10 s remain). "
                           "Choose another.")
    r = reader.latest()
    vdeg = min(args.vmax, args.vmax_goto) / args.scale
    a0, z0 = target.pos(0.0)
    need = math.hypot(a0 - r["alt"], wrap180(z0 - r["az"])) / vdeg + args.real_margin + 10
    if t_rise - now >= need:
        wait = t_rise - now
        return 0.0, f"Segment starts at {time.strftime('%H:%M:%S', time.localtime(t_rise))} (in {fmt_hms(wait)}).", wait
    tau_start = 0.0
    for _ in range(5):          # stable entry point (the pre-positioning depends on it)
        tau_start = (time.time() - t_rise) + need
        a1, z1 = target.pos(tau_start)
        need = math.hypot(a1 - r["alt"], wrap180(z1 - r["az"])) / vdeg + args.real_margin + 10
    tau_start = max(0.0, (time.time() - t_rise) + need)
    if tau_start > target.duration - 15:
        raise RuntimeError("Not enough time to reach the satellite before the end of the segment.")
    msg = (f"The pass {'has already begun' if now > t_rise else 'starts before pre-positioning ends'}: "
           f"joining it at τ = {tau_start:.0f} s (at "
           f"{time.strftime('%H:%M:%S', time.localtime(t_rise + tau_start))}).")
    return tau_start, msg, 0.0


def mount_summary_line(s):
    if not s:
        return "Mount: status not read"
    f = lambda v, fmt, unit="": "?" if v is None else format(v, fmt) + unit  # noqa: E731
    cd = s.get("clock_diff")
    return (f"Mount at connection: battery {f(s.get('battery'), '.0f', '%')} ({s.get('charger')}) · "
            f"CPU {f(s.get('temp'), '.1f', ' °C')} · tilt {f(s.get('tilt'), '.2f', '°')} · "
            f"SeeStar clock {'?' if cd is None else format(cd, '+.1f') + ' s'} from the PC"
            + (f" · {len(s['warnings'])} warning(s)" if s.get("warnings") else ""))


def park_at_end(raw, camera=None):
    """--park-at-end: live view off (closing the arm with it on is pointless) and arm closed."""
    try:
        if camera and camera.get("ok") is not None:
            raw.iscope_stop_view("ContinuousExposure")
        close_arm(raw)
    except Exception as exc:  # noqa: BLE001
        print(f"  ⚠ could not close the arm: {exc}")


def save_results(outdir, args, run):
    """Analysis, summary and files of one run. `run` holds: sat, pass_info, prof,
    az_off, readings, commands, target (AdjustedTarget), t0, events, info, link,
    camera, aborted, n_before_track, n_session, offsets. Returns (summary text, metrics)."""
    target, t0, commands = run["target"], run["t0"], run["commands"]
    readings, ev_rows, p, sat = run["readings"], run["events"], run["pass_info"], run["sat"]
    prof, az_off, camera, aborted = run["prof"], run["az_off"], run["camera"], run["aborted"]
    n_before_track, n_session, info, link = run["n_before_track"], run["n_session"], run["info"], run["link"]
    m, lines = analyze(readings, commands, target, args, t0, ev_rows)
    n_track = n_session - n_before_track
    m["session_commands"] = n_session
    m["prepositioning_commands"] = n_before_track
    lines.insert(0, f"Commands sent to the SeeStar in this session: {n_session} "
                    f"(pre-positioning {n_before_track}, tracking {n_track})")
    evs = sorted(m.get("hiccups", []) + m.get("stalls", []), key=lambda e: e["t_abs"])
    if evs and commands:
        e0 = evs[0]
        prior = [c for c in commands if c["t_call"] <= e0["t_abs"]]
        n_at = prior[-1]["n_session"] if prior else n_before_track
        m["first_event"] = {"tau": e0["start_tau"], "session_command": n_at,
                            "tracking_command": n_at - n_before_track}
        lines.insert(1, f"First hiccup/stall: τ {e0['start_tau']:.1f} s, at command #{n_at} of the session "
                        f"(#{n_at - n_before_track} of the tracking, "
                        f"{e0['t_abs'] - commands[0]['t_call']:.1f} s after the first tracking command)")
    header = [
        "TRACKING v3 — " + ("real-time satellite" if args.real_time else "virtual satellite"),
        f"{time.strftime('%Y-%m-%d %H:%M:%S %z')} · SeeStar {args.ip} · {info.get('model')} "
        f"fw {info.get('firmware')} · read connection: {link}",
        f"Satellite: {sat.name} (NORAD {args.norad}) · TLE {sat.epoch.utc_strftime('%Y-%m-%d %H:%M')} UTC",
        f"Pass: {local(p['rise'].utc_datetime())}, culmination {p['culm_alt']:.1f}° · "
        f"segment of {target.duration:.0f} s · profile every {args.profile_step} s",
        f"Control: period {args.period} s · dur {args.dur} s · lead {args.lead} s · kp {args.kp} · "
        f"ki {args.ki} · vfb_max {args.vfb_max} · dv_max {args.dv_max} (recovery "
        f"{args.dv_max_recovery} above {args.recovery_error}°) · integral up to {args.integration_error}° · "
        f"max_age {args.max_age} · "
        f"scale Alt {args.scale_alt:g} / Az {args.scale_az:g}",
        (f"Camera: {args.camera_mode} · "
         + ("manual exposure/gain" if camera.get("manual_exp") else "automatic exposure/gain")
         + f" · RTSP {camera['rtsp']}" + ("" if camera.get("ok") is not False else " · ⚠ setup reported errors")
         if camera.get("ok") is not None else "Camera: not changed (--camera-mode none)"),
        mount_summary_line(info.get("status")),
        ("⚠ Interrupted: " + aborted) if aborted else "Completed.",
        "",
    ]
    m.update({"interrupted": aborted, "config": vars(args), "az_offset": az_off,
              "read_connection": link, "satellite": sat.name, "culmination": p["culm_alt"],
              "camera": camera, "mount_status": info.get("status")})

    write_csv(outdir / "profile.csv",
              [{"tau": f"{t:.2f}", "alt": f"{a:.5f}", "az_mount": f"{(z + az_off) % 360:.5f}",
                "valt": f"{va:.5f}", "vaz": f"{vz:.5f}"}
               for t, a, z, va, vz in zip(prof["tau"], prof["alt"], prof["az"], prof["valt"], prof["vaz"])],
              ["tau", "alt", "az_mount", "valt", "vaz"])
    write_csv(outdir / "readings.csv", readings,
              ["t_send", "t_recv", "t", "tau", "alt", "az", "alt_target", "az_target", "e_alt", "e_az",
               "e_sky", "alt_ephem", "az_ephem", "e_sky_ephem", "off_alt", "off_az", "off_t", "calc_time",
               "reliable", "error"])
    write_csv(outdir / "commands.csv", commands,
              ["t_call", "t_ret", "tau", "tau_applied", "vff_alt", "vff_az", "vfb_alt", "vfb_az", "v_alt",
               "v_az", "i_alt", "i_az", "n_session", "fresh_reading", "reading_age", "limited", "recovery",
               "steps_exact",
               "speed", "angle", "saturated", "code", "error",
               "off_alt", "off_az", "off_t", "tau_calc", "calc_time"])
    write_csv(outdir / "adjustments.csv",
              [{**a, "tau": f"{a['t'] - t0:.2f}",
                "time": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(a["t"]))}
               for a in run["offsets"].adjustments()],
              ["time", "tau", "key", "off_alt", "off_az", "off_t", "step_t"])
    write_csv(outdir / "events.csv",
              [{**e, "tau": f"{e['t'] - t0:.3f}"} for e in ev_rows],
              ["t", "tau", "connection", "event", "state", "json"])
    with open(outdir / "metrics.json", "w") as f:
        json.dump(m, f, indent=2, ensure_ascii=False, default=str)
    plotted, why = plot(outdir, readings, commands, target, m.get("stalls", []),
                        f"{sat.name} — culmination {p['culm_alt']:.0f}°, {target.duration:.0f} s (v3)", t0,
                        m.get("hiccups", []), ev_rows)
    m["plot"] = {"ok": plotted, "why": why}
    lines.append("\nPlot: tracking.png" if plotted else f"\n⚠ No plot: {why}")
    text = "\n".join(header + lines)
    (outdir / "summary.txt").write_text(text + "\n")
    return text, m


def resolve_ip(args, conn):
    """Turns --ip auto into the address seestarpy discovered (UDP broadcast at import).
    An explicit --ip that does not answer is replaced by the discovered one, with a warning."""
    found = list(dict.fromkeys((getattr(conn, "AVAILABLE_IPS", None) or {}).values()))
    wanted = str(args.ip).strip()
    if wanted.lower() == "auto":
        if not found:
            raise SystemExit("No SeeStar answered the network discovery. Check that the PC and the SeeStar "
                             "are on the same Wi-Fi (guest networks often block it), or give --ip.")
        args.ip = found[0]
        print(f"SeeStar address: {args.ip} (discovered)"
              + (f"; others found: {', '.join(found[1:])} (choose with --ip)" if len(found) > 1 else ""))
    elif found and wanted not in found:
        if _port_open(wanted, timeout=2.0):
            print(f"  note: --ip {wanted} answers, but discovery found {', '.join(found)}.")
        else:
            print(f"  ⚠ --ip {wanted} does not answer on port {JSONRPC_PORT}; "
                  f"using the discovered {found[0]} instead.")
            args.ip = found[0]
    return args.ip


def connect_seestar(args):
    """Loads the key and points seestarpy at --ip. Returns (raw, connection module)."""
    pem = Path(args.pem).expanduser()
    if not pem.is_file():
        raise SystemExit(f"PEM file not found: {pem}")
    #from seestarpy import auth, connection as conn, raw
    from seestar_link import auth, connection as conn, raw
    auth.set_key_path(str(pem))
    resolve_ip(args, conn)
    conn.DEFAULT_IP = args.ip
    conn.VERBOSE_LEVEL = 0
    return raw, conn


def do_actions(args):
    """--do: maintenance actions only, then exit."""
    raw, _ = connect_seestar(args)
    if any(a in ("reboot", "shutdown") for a in args.do) and not args.auto:
        word = "shutdown" if "shutdown" in args.do else "reboot"
        if ask(f"Type '{word}' to confirm: ") != word:
            raise SystemExit("Not confirmed.")
    for action in args.do:
        print(f"\n— {action}")
        try:
            s = run_mount_action(raw, args, action)
        except (MountNotReady, ValueError) as exc:
            raise SystemExit(str(exc))
        if s is not None and (action == "status" or action == args.do[-1]):
            print_mount_status(s)


def main():
    args = parse_args()
    if args.do:
        return do_actions(args)
    from skyfield.api import load, wgs84
    ts = load.timescale(builtin=True)
    observer = wgs84.latlon(args.lat, args.lon, elevation_m=args.altitude_m)
    sat = load_satellite(args, ts)

    passes = find_passes(sat, observer, ts, args)
    cands = [p for p in passes if args.culm_min <= p["culm_alt"] <= args.culm_max]
    print(f"\n{len(passes)} passes; {len(cands)} with culmination between {args.culm_min:g}° and "
          f"{args.culm_max:g}°:\n")
    print("  #  rise (local)      culm.  duration  Az rise→set    v max    steps/s")
    for i, p in enumerate(cands):
        need = p["vmax"] * args.scale
        flag = "  ⚠ > vmax" if need > args.vmax else ("  (above tested)" if need > TESTED_SPEED else "")
        print(f"  {i:<2} {local(p['rise'].utc_datetime())}  {p['culm_alt']:5.1f}°  "
              f"{p['dur_s'] / 60:5.1f} min  {p['az_rise']:5.1f}→{p['az_set']:5.1f}°  "
              f"{p['vmax']:5.2f}°/s  {need:6.0f}{flag}" + ("  ← STATIONARY / ALWAYS UP" if p.get("static")
                                                          else "  ← IN PROGRESS" if p.get("in_progress") else ""))
    if args.list or not cands:
        if not cands:
            print("\nNo pass matches the criteria." + no_pass_hint(passes, args))
        return

    if args.pass_index is not None:
        idx = args.pass_index
    elif args.auto:
        idx = 0
    else:
        ans = ask(f"\nPass [0–{len(cands) - 1}, Enter = 0, q = quit]: ")
        if ans == "q":
            return
        idx = int(ans) if ans else 0
    p = cands[idx]
    t_a, t_b = segment_times(p, args, ts)
    prof = build_profile(sat, observer, ts, t_a, t_b, args.profile_step)
    need = float(prof["speed"].max()) * args.scale
    print(f"\nSegment: {local(t_a.utc_datetime())} → {local(t_b.utc_datetime())} "
          f"({prof['tau'][-1]:.0f} s) · Alt {prof['alt'].min():.1f}–{prof['alt'].max():.1f}° · "
          f"max rate {prof['speed'].max():.2f}°/s ({need:.0f} steps/s) · profile every "
          f"{args.profile_step} s ({len(prof['tau'])} points)")
    if prof["alt"].min() < args.alt_lim_min or prof["alt"].max() > args.alt_lim_max:
        raise SystemExit("The segment leaves the altitude limits.")
    if need > TESTED_SPEED and not args.auto:
        if ask(f"  ⚠ above {TESTED_SPEED} steps/s (not validated). Continue? [y/N] ") != "y":
            return

    raw, conn = connect_seestar(args)
    try:
        info = prepare_mount(raw, args, interactive=True)
    except MountNotReady as exc:
        raise SystemExit(str(exc))
    events = EventLog()
    try:
        attach_events(conn._get_connection(args.ip), events, "commands")
    except Exception as exc:  # noqa: BLE001
        print(f"  ⚠ could not register events on the command connection: {exc}")
    read_fn, link = make_read_fn(raw, conn, args, events)
    reader = Reader(read_fn, args.read_stamp)
    reader.start()
    mount = Mount(raw, args)
    if not reader.wait_new(5.0):
        raise SystemExit("No position readings.")
    here = reader.latest()
    camera = setup_camera(raw, args)
    ensure_tracking_off(raw, "after starting the live view")

    if args.real_time:
        az_off = 0.0
    elif args.az_offset.strip().lower() == "auto":
        az_off = here["az"] - float(prof["az"][0])
    else:
        try:
            az_off = float(args.az_offset)
        except ValueError:
            raise SystemExit("--az-offset must be a number or 'auto'.")
    target = Target(prof, az_off)
    alt0, az0 = target.pos(0.0)
    d_alt, d_az = alt0 - here["alt"], wrap180(az0 - here["az"])
    t_goto = math.hypot(d_alt, d_az) / (min(args.vmax, args.vmax_goto) / args.scale)
    print(f"Current position: Alt {here['alt']:.3f}°, Az {here['az']:.3f}°")
    print(f"Satellite start: Alt {alt0:.3f}°, Az {az0 % 360:.3f}°"
          + (f" (Az shift {az_off:+.3f}°)" if az_off else " (real azimuth)"))
    print(f"Pre-positioning: Alt {d_alt:+.1f}°, Az {d_az:+.1f}° · ~{t_goto:.0f} s at "
          f"{min(args.vmax, args.vmax_goto)} steps/s")
    if abs(d_az) > 90:
        print("  ⚠ large azimuth turn: check that nothing (cables, support) blocks the base rotation.")
    limits = AzLimits(args.limits, use=not args.ignore_limits)
    print(f"Azimuth hard stops: {limits.describe()}"
          + (" (ignored for planning)" if args.ignore_limits and limits.data else ""))
    d_go, why = plan_az_path(here["az"], az0, limits)
    if d_go is None:
        print("  ⚠ " + why)
        print("    Choose another pass, use --az-offset, or delete the limits file if the mount's "
              "reference has changed.")
        reader.stop_event.set()
        return
    if why:
        print("  " + why)
        t_goto = math.hypot(d_alt, d_go) / (min(args.vmax, args.vmax_goto) / args.scale)
        print(f"  Pre-positioning the other way: ~{t_goto:.0f} s")
    # Does the pass cross a known hard stop?
    hit = None
    taus = np.arange(0.0, target.duration, 1.0)
    for ta, tb in zip(taus, taus[1:]):
        za, zb = target.pos(ta)[1], target.pos(tb)[1]
        Lx = limits.crosses(za % 360, zb - za, margin=0.0)
        if Lx is not None:
            hit = (ta, Lx)
            break
    if hit:
        print(f"  ⚠ the trajectory reaches the Az hard stop at {hit[1]:.1f}° at τ ≈ {hit[0]:.0f} s.")
        if args.real_time:
            print("    In real time there is no way around it: choose another pass or delete the limits "
                  "file if the mount's reference has changed.")
        else:
            print("    Use --az-offset (e.g. 'auto' or a value) to shift the trajectory, or another pass.")
        if not args.ignore_limits and (args.auto or ask("    Continue anyway? [y/N] ") != "y"):
            reader.stop_event.set()
            return
    print("\nCheck: clear area, SeeStar safely supported, official app closed.")
    if ask("Type 'yes' to pre-position and track: ") != "yes":
        reader.stop_event.set()
        return

    mode = choose_mode(args)
    if mode is None:
        reader.stop_event.set()
        return
    args.real_time = (mode == "real")
    tau_start = 0.0
    if args.real_time:
        if az_off != 0.0:
            print(f"  Real time: the azimuth shift ({az_off:+.2f}°) was reset to 0.")
            az_off = 0.0
            target = Target(prof, 0.0)
        age_d = ts.now() - sat.epoch
        if age_d > 2:
            print(f"  ⚠ ****** TLE {age_d:.1f} days old ******: the predicted position may be far off. "
                  "Delete tle_*.txt to download a new one.")
        print("  ⚠ Real time requires the mount's Alt/Az to be referenced to the sky (plate solve).")
        try:
            tau_start, msg, wait = real_time_entry(args, target, reader, t_a.utc_datetime().timestamp())
        except RuntimeError as exc:
            print(f"  ⚠ {exc}")
            reader.stop_event.set()
            return
        print("  " + msg)
        if wait > 1800 and not args.auto:
            if ask(f"  {fmt_hms(wait)} to go. Pre-position now and wait? [Y/n] ") not in ("", "y"):
                reader.stop_event.set()
                return
    alt_s, az_s = target.pos(tau_start)
    d_go2, why2 = plan_az_path(reader.latest()["az"], az_s, limits)
    if d_go2 is None:
        print("  ⚠ " + why2)
        reader.stop_event.set()
        return

    outdir = Path(args.output or time.strftime("track3_%Y%m%d_%H%M%S"))
    outdir.mkdir(parents=True, exist_ok=True)
    mount.open_log(outdir / "live_commands.log")
    try:
        print("\nMoving to the " + ("start of the segment" if tau_start == 0 else f"entry point (τ = {tau_start:.0f} s)")
              + f": Alt {alt_s:.2f}°, Az {az_s % 360:.2f}°...")
        goto(mount, reader, alt_s, az_s, args, limits)
        ensure_tracking_off(raw, "before tracking")
    except KeyboardInterrupt:
        mount.stop()
        reader.stop_event.set()
        raise SystemExit("Interrupted.")
    except RuntimeError as exc:
        mount.stop()
        reader.stop_event.set()
        raise SystemExit(f"⚠ {exc}")

    # Effective target (ephemeris at tau + dt, plus offsets) and keyboard.
    offsets = Offsets()
    base_target = target
    target = AdjustedTarget(base_target, offsets, t_calc0=t_a.utc_datetime().timestamp())
    t0_holder = {"t0": None}

    def on_key(what):
        t_now = time.time()
        tau_txt = (f"τ {t_now - t0_holder['t0']:7.1f} s" if t0_holder["t0"] is not None else "before the start")
        stamp = time.strftime("%H:%M:%S", time.localtime(t_now)) + f".{int(t_now % 1 * 1000):03d}"
        line = f"⌨ {stamp} · {tau_txt} · {what} → {offsets.describe()}"
        say("\n  " + line)
        mount.note("# adjustment: " + line)

    kb = Keyboard(offsets, on_key)
    say("\nLive adjustments: ↑/↓ Alt ±%g° · →/← Az ±%g° · >/< Δt ± step (initial %g s) · "
        "/ and ; Δt step ±%g s · z resets" % (ALT_STEP, AZ_STEP, T_STEP_INITIAL, T_STEP_INCR))
    kb.enable()

    def status(tau, r, newline=True):
        off = offsets.get()
        a_e, z_e = target.ephemeris(tau, off)
        a_t, z_t = target.pos(tau, off)
        calc = fmt_calc(target.calc_time(tau, off))
        sky_az = off[1] * math.cos(math.radians(a_e))
        txt = (f"τ {tau:6.1f}/{target.duration:.0f} s · cmd #{mount.n} · calc {calc} (Δt {off[2]:+.1f} s) · "
               f"satellite Alt {a_e:+6.2f}° Az {z_e % 360:6.2f}°")
        if off[0] or off[1]:
            txt += (f" · target Alt {a_t:+6.2f}° Az {z_t % 360:6.2f}° (off Alt {off[0]:+.2f}° "
                    f"Az {off[1]:+.2f}°, sky {sky_az:+.2f}°)")
        if r is not None and "e_sky" in r:
            txt += f" · mount Alt {r['alt']:+6.2f}° Az {r['az'] % 360:6.2f}° · error {r['e_sky'] * 60:5.1f}′"
        if newline:
            say("    " + txt)
        else:
            say("\r  " + txt + "   ", end="")

    try:
        if args.real_time:
            t0 = t_a.utc_datetime().timestamp()
            t_go = t0 + tau_start
            if t_go < time.time() + args.lead + 0.5:
                mount.stop()
                reader.stop_event.set()
                raise SystemExit("⚠ Pre-positioning took longer than planned: the entry point has already passed. "
                                 "Run again (or raise --real-margin).")
            try:
                countdown(t_go - args.lead, sat, observer, ts, reader, alt_s, az_s, offsets)
            except KeyboardInterrupt:
                mount.stop()
                reader.stop_event.set()
                raise SystemExit("\nCancelled during the countdown.")
        else:
            t0 = time.time() + 3.0
            say("Simulation: tracking starts in 3 s...")
        t0_holder["t0"] = t0
        reader.target, reader.t0 = target, t0
        mount.t0 = t0
        n_before_track = mount.n
        while time.time() < t0 + tau_start - args.lead - 0.05:
            time.sleep(0.05)

        say(("Tracking in REAL TIME" if args.real_time else "Tracking (simulation)")
            + f" {target.duration - tau_start:.0f} s (Ctrl+C to stop)...")
        commands, aborted = track(mount, reader, target, args, t0, limits, tau_start=tau_start, status=status)
    finally:
        kb.restore()
    print()
    reader.stop_event.set()
    reader.join(timeout=3)
    if args.camera_stop_at_end and camera.get("ok") is not None:
        try:
            raw.iscope_stop_view("ContinuousExposure")
            print("Camera: live view turned off.")
        except Exception as exc:  # noqa: BLE001
            print(f"  ⚠ could not turn the live view off: {exc}")
    if aborted:
        print(f"\n⚠ Interrupted: {aborted}")

    text, _ = save_results(outdir, args, {
        "sat": sat, "pass_info": p, "prof": prof, "az_off": az_off, "readings": reader.snapshot(),
        "commands": commands, "target": target, "t0": t0, "events": events.unique(), "info": info,
        "link": link, "camera": camera, "aborted": aborted, "n_before_track": n_before_track,
        "n_session": mount.n, "offsets": offsets})
    print("\n" + text)
    print(f"\nFiles in: {outdir.resolve()}")
    if args.park_at_end:
        park_at_end(raw, camera)


if __name__ == "__main__":
    main()
