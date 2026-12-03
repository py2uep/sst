> [!WARNING]
> **Not compatible with the latest Seestar firmware (app v3.5.0, November 30, 2026).**
>
> SeeStar Tracker was developed and tested on **firmware 9.75** (Seestar app v3.4.x) with **seestarpy 0.8.0**.
> The firmware shipped with Seestar app **v3.5.0** changes how the telescope accepts commands
> (they now appear to require encryption), and seestarpy 0.8.0 can no longer control the mount.
>
> **If you want to use this tracker, do not update your Seestar beyond firmware 9.75** until
> seestarpy adds support for the new firmware. This notice will be updated when that happens.
>
># SeeStar Tracker

**Satellite tracking with a ZWO Seestar S50**
by D. Quintão · PY2UEP · Bauru, Brazil

The Seestar S50 is a smart telescope built for stars and galaxies, which barely move across the sky. A satellite in low orbit crosses the whole sky in a few minutes, at up to 1° per second. The Seestar was never designed for this.

SeeStar Tracker is a Python program that takes control of the Seestar mount over Wi-Fi and makes it follow a satellite (the ISS, Tiangong, Hubble, Starlink, geostationary satellites...) with **continuous motion**. The camera keeps the satellite in the field while the stars streak past.

It comes in two parts:

| File | What it is |
| --- | --- |
| `seestar_tracker_v3.py` | The tracker: command line, control loop, analysis and output files |
| `seestar_tracker_panel_v3.py` | A web panel (Flask) that drives the same tracker from a browser |

---

<div align="center">

[![Seestar S50 tracking a satellite](https://img.youtube.com/vi/EcFdEqEWZTo/hqdefault.jpg)](https://www.youtube.com/shorts/EcFdEqEWZTo)

</div>

## How it works

1. **Orbit.** The satellite's orbital elements (TLE) come from Celestrak. Skyfield (SGP4) turns them into an Alt/Az path for your site, sampled every 0.05 s.
2. **Pre-positioning.** Before the pass, the mount goes to the start point, avoiding the azimuth hard stops it has recorded.
3. **Continuous motion.** Instead of jumping from point to point with gotos, the tracker drives both axes with `scope_speed_move` at continuously adjusted speeds. Every `--period` seconds (2 s by default) it sends a new command:
   - **feed-forward:** the satellite's own rate;
   - **feedback:** a PI correction from the latest mount position, rate-limited;
   - **recovery:** a faster mode if the error grows.
4. **Two connections.** Positions are read on a second TCP connection, so readings never wait behind motion commands.
5. **Live offsets.** Keys (terminal) or buttons (panel) shift the aim in Alt, Az and time during the pass, to compensate for latency or orbit differences.
6. **Analysis.** After the pass, the tracker writes a summary, CSV files and a plot of the tracking error.

### About the hiccups

The Seestar firmware briefly stops an axis after a random period of continuous motion. The tracker detects these stalls and recovers. They show up as small jumps in the image. A command period of 2 s gave the best results in the tests.

---

## Requirements

- A ZWO Seestar S50 (tested with firmware 9.75), on the same Wi-Fi network as the computer
- Python 3.10 or newer (Linux, macOS or Windows; the live terminal keys need Linux or macOS)
- The seestarpy authentication key, `seestar.pem` (**never** commit it)
- Internet access the first time, for the TLEs and the `de421.bsp` ephemeris (~17 MB, downloaded once)

```bash
python3 -m venv .venv
source .venv/bin/activate            # Windows: .venv\Scripts\activate
pip install seestarpy==0.8.0 skyfield numpy matplotlib flask
```

Put `seestar_tracker_v3.py`, `seestar_tracker_panel_v3.py` and `seestar.pem` in the same folder.

---

## Quick start

### Command line

```bash
# Mount report only (nothing moves)
python seestar_tracker_v3.py --do status

# List the ISS passes for the next days
python seestar_tracker_v3.py --norad 25544 --lat -22.315 --lon -49.061 --list

# Track a pass in real time
python seestar_tracker_v3.py --norad 25544 --lat -22.315 --lon -49.061 --real-time
```

The tracker asks which pass to use and confirms before moving. It then waits for the pass, pre-positions the mount and tracks. `--mode simulation` runs the whole session against the current time without waiting for the real pass.

### Web panel

```bash
python seestar_tracker_panel_v3.py        # open http://127.0.0.1:5050
```

The panel has eight blocks:

1. **Satellite:** 10 presets, a NORAD number, or a pasted TLE.
2. **Passes:** the pass list, with optional visibility (sunlit satellite, dark sky).
3. **Parameters:** every command-line option, saved between sessions.
4. **Connection and camera:**
   - the SeeStar IP and the RTSP address;
   - mount status and maintenance;
   - goto Alt/Az and a mouse joystick;
   - filter wheel and site coordinates.
5. **Run:** plan, confirm, start.
6. **Live:**
   - satellite, mount target (satellite + offsets), mount and diff, in Alt and Az;
   - a virtual frame showing where the satellite sits in the field of view;
   - a per-axis error chart.
7. **Offsets:** the same adjustments as the terminal keys.
8. **Result:** the summary, the plot and the output files.

A sticky **STOP** button halts any motion. Tracking runs on the server, so closing the page does not stop it.

`--host 0.0.0.0` opens the panel to your network (for a phone, say). There is **no password**: anyone on the Wi-Fi could move the mount.

### Live video

The tracker sets the camera to scenery mode with auto exposure and prints the stream address:

```bash
ffplay -fflags nobuffer -flags low_delay rtsp://<seestar-ip>:4554/stream
```
You can also use the SeeStar app on your smartphone to record videos. Just go to Scenery Mode, select Video, and hit Record. Be sure to adjust the gain and exposure time.
---

## Live offsets

| Key (terminal) | Effect |
| --- | --- |
| ↑ / ↓ | Alt offset ±0.1° |
| → / ← | Az offset ±0.1° (mount degrees) |
| > / < | Time offset Δt ± step (computes the satellite position ahead or behind) |
| / / ; | Δt step ±0.5 s (initial step 0.5 s) |
| z | Reset all offsets to zero |

Positive offsets add to the mount angle: the mount target is *satellite + offset*. The satellite position itself is never altered, so it can be compared with independent sources. Every key press is logged in `adjustments.csv`.

---

## Main options

| Option | Default | Meaning |
| --- | --- | --- |
| `--ip` | `auto` | SeeStar address; `auto` uses the one found on the network |
| `--norad` | 25544 | Satellite NORAD number |
| `--lat`, `--lon` | Bauru | Observer site (degrees); set your own |
| `--start`, `--days` | now, 2 | Pass search window (UTC start, days) |
| `--alt-min` | 10 | Pass starts and ends at this altitude (°) |
| `--window` | 0 | Track only N s around culmination (0 = whole pass) |
| `--static-duration` | 1800 | Segment length for always-up / geostationary satellites (s) |
| `--period` | 2 | Interval between motion commands (s) |
| `--real-time` / `--mode` | ask | Real pass or simulation |
| `--camera-mode` | scenery | Camera view mode (`none` leaves the camera alone) |
| `--open-arm` | ask | What to do if the arm is closed |
| `--park-at-end` | off | Close the arm after the run |
| `--do ACTION …` | — | Maintenance only: `status`, `open-arm`, `close-arm`, `sync-time`, `sync-location`, `heater`, `reboot`, `shutdown`... |

`python seestar_tracker_v3.py --help` lists all options.

---

## Output files

Each run writes a folder `track3_YYYYMMDD_HHMMSS/`:

| File | Content |
| --- | --- |
| `summary.txt` | Pass, settings, error statistics, stalls and hiccups |
| `metrics.json` | The same, machine-readable, plus the mount status |
| `readings.csv` | Every mount reading with the target and the errors |
| `commands.csv` | Every motion command sent |
| `profile.csv` | The computed satellite path |
| `events.csv` | Events reported by the Seestar |
| `adjustments.csv` | Live offset changes |
| `live_commands.log` | Raw command log |
| `tracking.png` | Error plot (needs matplotlib) |

---

## Known limitations

- **Firmware stalls.** The axis stalls described above cannot be avoided, only recovered from.
- **Reported Alt/Az.** The tracker trusts the Alt/Az reported by the mount. A levelling or north error appears in the image and must be corrected with the offsets.
- **Fast passes.** Passes faster than about 1.2°/s exceed the speeds tested.
- **Azimuth hard stops.** A pass that crosses a recorded hard stop needs the long way round.
- **Shared mount.** Do not move the mount from the official app while the tracker runs. Viewing the camera from the app is fine.

---

## Tools and credits

- [Python](https://www.python.org/)
- [seestarpy](https://pypi.org/project/seestarpy/): Seestar control (GPL-3.0)
- [Skyfield](https://rhodesmill.org/skyfield/): SGP4 orbit propagation (MIT)
- [Celestrak](https://celestrak.org/): orbital elements
- [Heavens-Above](https://www.heavens-above.com/): pass planning
- [Flask](https://flask.palletsprojects.com/), NumPy, Matplotlib
- Developed with the help of Claude AI (Anthropic)

---

## License

Copyright (C) 2026 D. Quintão, PY2UEP

This program is free software: you can redistribute it and/or modify it under the terms of the **GNU General Public License v3.0 or later**. See [`LICENSE`](LICENSE).

The tracker depends on seestarpy, which is GPL-3.0. Use at your own risk: the program moves real hardware.
